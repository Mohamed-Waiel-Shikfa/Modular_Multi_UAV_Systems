"""Visualisation (Task 6): wake smoke, replay export round trip, the replay server."""
import base64
import json
import subprocess
import sys
import urllib.error
import urllib.request
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from modular_uav.viz.smoke import KIRAN_A, KIRAN_B, L_JET, RHO, JetField, Smoke

ROOT = Path(__file__).resolve().parents[1]
CF_R = 0.0231                                 # m, CF2X prop radius (gym-pybullet-drones cf2x.urdf)


def hover_module(z=1.5, thrust=0.1):
    """One upright module at (0, 0, z): rotors 32.5 mm off each axis (Crazyflie 2.1), thrust N per rotor."""
    xy = L_JET * np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]], float)
    rotors = np.column_stack([xy, np.full(4, z)])[None]
    axes = np.tile([0.0, 0.0, 1.0], (1, 4, 1))
    return rotors, axes, np.full((1, 4), thrust)


def smoke_cfg(**kw):
    return SimpleNamespace(**{"smoke_rate": 4000.0, "smoke_life": 1.0, "seed": 0, **kw})


def kiran_travel_time(drop, U):
    """s to fall `drop` m along the Kiran 2025 centreline: integral of dz / u_c(z)."""
    z = np.linspace(0, drop, 20001)
    u = U * KIRAN_A / (z / L_JET + KIRAN_B)
    return np.trapezoid(1 / u, z)


def test_tracers_follow_jet():
    """Tracers released at a hovering rotor reach z - 0.3 m within 0.3 m / mean jet speed +- 30% (front),
    and the bulk follows (median within a factor 2)."""
    rotors, axes, T = hover_module()
    jet = JetField(rotors, axes, T, [CF_R])
    smoke = Smoke(smoke_cfg(), 4000, prop_radius=[CF_R])
    z_target, dt = rotors[0, 0, 2] - 0.3, 1 / 60
    times, prev_z, prev_age = [], smoke.pos[:, 2].copy(), smoke.age.copy()
    for k in range(40):
        smoke.step(k * dt, rotors, axes, T, jet, dt)
        z, age = smoke.pos[:, 2], smoke.age
        same = np.isfinite(prev_age) & (age > prev_age)                 # same particle as last step
        cross = same & (prev_z >= z_target) & (z < z_target)
        f = (prev_z[cross] - z_target) / (prev_z[cross] - z[cross])
        times += list(prev_age[cross] + f * (age[cross] - prev_age[cross]))
        prev_z, prev_age = z.copy(), age.copy()
    assert len(times) > 50
    U = np.sqrt(T[0, 0] / (2 * RHO * np.pi * CF_R ** 2))
    zz = np.linspace(0, 0.3, 2001)
    mean_speed = np.mean(U * KIRAN_A / (zz / L_JET + KIRAN_B))
    expected = 0.3 / mean_speed
    assert abs(min(times) - expected) < 0.3 * expected, (min(times), expected)
    assert min(times) > 0.95 * kiran_travel_time(0.3, U)       # never faster than the bare centreline law
    assert expected / 2 < np.median(times) < 2 * expected


def test_emission_proportional_to_thrust_and_zero_thrust_is_finite():
    rotors, axes, _ = hover_module()
    T = np.array([[0.2, 0.1, 0.0, 0.1]])
    smoke = Smoke(smoke_cfg(smoke_rate=500.0), 100000, prop_radius=[CF_R])
    still = lambda p, t: np.zeros_like(p)
    for k in range(60):
        smoke.step(k / 60, rotors, axes, T, still, 1 / 60)
    x = smoke.pos[smoke.alive]
    near = np.argmin(np.linalg.norm(x[:, None, :2] - rotors[0, None, :, :2], axis=2), axis=1)
    counts = np.bincount(near, minlength=4)
    assert counts[2] == 0
    assert abs(counts[0] / counts[1] - 2) < 0.3
    assert abs(counts.sum() - 500 * 0.4 * 1.0) < 5                       # rate x total thrust x 1 s
    p, s, a = Smoke(smoke_cfg(), 100, prop_radius=[CF_R]).step(0, rotors, axes, np.zeros((1, 4)), still, 0.1)
    assert len(p) == 0 and np.isfinite(JetField(rotors, axes, np.zeros((1, 4)), [CF_R])(rotors[0])).all()


def test_budget_and_ageing():
    """The ring never holds more than n_max tracers; a tracer in still air dies at smoke_life."""
    rotors, axes, T = hover_module()
    smoke = Smoke(smoke_cfg(smoke_life=0.5), 300, prop_radius=[CF_R])
    still = lambda p, t: np.zeros_like(p)
    for k in range(90):
        p, s, a = smoke.step(k / 60, rotors, axes, T, still, 1 / 60)
        assert len(p) <= 300 and (a < 0.5).all()
    assert len(p) > 200                       # the budget-limited rate keeps about life x rate in flight


def test_jet_blows_along_the_rotor_axis():
    """A rotor tilted 90 deg blows sideways: nothing below it, a jet beside it."""
    rotors, _, T = hover_module(z=1.0)
    side = np.tile([1.0, 0.0, 0.0], (1, 4, 1))
    jet = JetField(rotors, side, T, [CF_R])
    below, beside = jet(np.array([[0.0, 0.0, 0.7]])), jet(np.array([[-0.3, 0.0, 1.0]]))
    assert np.linalg.norm(below) < 1e-6
    assert beside[0, 0] < -1.0 and abs(beside[0, 2]) < 0.2 * abs(beside[0, 0])


def run_sim(tmp, *extra, replay=True):
    cmd = [sys.executable, "simulate.py", "--scenario", "scenarios/hover/tetra.yaml", "--sim", "mujoco",
           "--hover_duration", "1.0", "--output_folder", str(tmp), *extra]
    r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, timeout=600)
    assert r.returncode in (0, 1), r.stdout + r.stderr                     # 1 s: still climbing
    assert ("replay saved" in r.stdout) == replay, r.stdout + r.stderr
    return r.stdout


ALL = ["core", "estimate", "rotors", "forces", "smoke", "flow", "sensors", "power"]     # hover: no welds
BLOCKS = dict(core=["t", "pose", "target"], estimate=["est"], rotors=["thrust", "omega", "cmd", "rotor_force"],
              forces=["aero", "total"], smoke=["smoke"], flow=["flow_xz", "flow_origin", "flow_ground"],
              sensors=["gyro", "acc"], power=["vbat", "current"])


def blocks_of(man):
    return [name for name, _, _ in man["frame"]["blocks"]]


@pytest.fixture(scope="module")
def default_run(tmp_path_factory):
    """A realism: full hover with every layer (the default) and the flight log."""
    tmp = tmp_path_factory.mktemp("all")
    run_sim(tmp, "--save_log", "true", "--log_rate", "30", "--smoke_flow", "jet")
    return tmp


def test_export_round_trip(default_run):
    """Every layer by default; the frames read back with the manifest's layout, shapes and units, and match the
    flight log."""
    from modular_uav.viz.export import FLOW_NG, FLOW_NX, FLOW_NZ, read
    tmp_path = default_run
    man, b = read(tmp_path)
    assert man["format"] == "modular_uav.replay/2"
    assert list(man["layers"]) == ALL and man["layers_skipped"] == {"welds": "no welds in this run"}
    assert blocks_of(man) == [x for layer in ALL for x in BLOCKS[layer]]
    for layer in ALL:
        assert man["layers"][layer]["blocks"] == BLOCKS[layer] and set(man["layers"][layer]["units"]) == set(BLOCKS[layer])
    K, n = man["frames"], 1
    assert K == 30 and man["rate_hz"] == 30 and man["n"] == n
    shapes = dict(t=(1,), pose=(n, 7), target=(n, 3), est=(n, 7), thrust=(n, 4), omega=(n, 4), cmd=(n, 4),
                  rotor_force=(n, 4, 3), aero=(n, 3), total=(n, 3), smoke=(1500, 5), flow_xz=(FLOW_NZ, FLOW_NX, 2),
                  flow_origin=(3,), flow_ground=(FLOW_NG, FLOW_NG), gyro=(n, 3), acc=(n, 3), vbat=(n,), current=(n,))
    assert {k: v.shape[1:] for k, v in b.items()} == shapes
    assert np.allclose(b["t"][:, 0], np.arange(K) / 30, atol=1e-6)
    (log,) = tmp_path.glob("save-flight-*.npy")
    with np.load(log) as d:
        states = d["states"]                     # (n, 16, K) as Logger stores it: pos 0:3, vel 3:6, rpy 6:9
    from scipy.spatial.transform import Rotation
    assert np.allclose(b["pose"][:, 0, :3], states[0, :3, :K].T.astype("<f4"), atol=1e-6)
    rpy = Rotation.from_quat(b["pose"][:, 0, 3:].astype(float)).as_euler("xyz")
    assert np.allclose(rpy, states[0, 6:9, :K].T, atol=1e-5)
    assert np.allclose(np.linalg.norm(b["pose"][:, 0, 3:], axis=1), 1, atol=1e-5)
    assert np.allclose(b["target"][:, 0], [0, 0, 1.0])
    # the onboard EKF lags the truth by about climb speed x mocap latency (~1 cm here), never more than a few cm
    assert np.abs(b["est"][:, 0, :3] - b["pose"][:, 0, :3]).max() < 0.03
    W = man["modules"][0]["weight_n"]
    assert np.isfinite(b["thrust"]).all() and abs(b["thrust"][-15:].sum(axis=2).mean() - W) < 0.15 * W
    # rotors: speed in krpm near the command; the rotor force is mostly thrust along the axis
    assert 5 < b["omega"][-1].mean() < 40 and np.abs(b["omega"][-1] - b["cmd"][-1]).max() < 0.2 * b["cmd"][-1].max()
    assert np.allclose(np.linalg.norm(b["rotor_force"][-1], axis=-1), b["thrust"][-1], rtol=0.1)
    # forces: total ~ weight once climbing at near-constant speed
    assert abs(b["total"][-15:, 0, 2].mean() - W) < 0.2 * W
    live = np.isfinite(b["smoke"][..., 0])
    assert live[-1].sum() > 20 and (b["smoke"][..., 4][live] < man["smoke"]["life_s"]).all()
    # flow: the jet blows down below the module, extents fixed and recorded
    fl = man["flow"]
    assert (fl["nx"], fl["nz"], fl["ng"]) == (FLOW_NX, FLOW_NZ, FLOW_NG) and fl["z0_m"] == 0
    assert fl["width_m"] == 1.0 and abs(fl["z1_m"] - 1.3) < 1e-6                  # hover_target z 1 m + 0.3 m
    assert np.isfinite(b["flow_xz"]).all() and b["flow_xz"][-1, ..., 1].min() < -0.5
    assert np.allclose(b["flow_origin"][:, :2], b["pose"][:, 0, :2], atol=1e-6)
    assert b["flow_ground"].min() >= 0
    # sensors and power: the IMU sees ~g up when level, the battery sags under load
    assert np.isnan(b["gyro"][0]).all() and abs(b["acc"][-1, 0, 2] - 9.81) < 4
    assert 3.0 < np.nanmin(b["vbat"]) < 4.3 and np.nanmax(b["current"]) > 0.1
    s = man["series"]
    assert len(s["t"]) == K and len(s["groups"][0]["z_m"]) == K and len(s["vbat_min"]) == K and len(s["gyro_rms"]) == K
    assert man["modules"][0]["rods"] and len(man["modules"][0]["rotors"]) == 4


def test_layers_pick_and_drop(tmp_path):
    """--layers rotors,flow records core + those; --layers -smoke,-flow everything else."""
    from modular_uav.viz.export import read
    run_sim(tmp_path / "pick", "--layers", "rotors,flow")
    man, b = read(tmp_path / "pick")
    assert list(man["layers"]) == ["core", "rotors", "flow"] and man["layers_skipped"] == {}
    assert blocks_of(man) == BLOCKS["core"] + BLOCKS["rotors"] + BLOCKS["flow"] and set(b) == set(blocks_of(man))
    run_sim(tmp_path / "drop", "--layers", "-smoke,-flow")
    man, _ = read(tmp_path / "drop")
    assert list(man["layers"]) == [x for x in ALL if x not in ("smoke", "flow")]


def test_layers_none_writes_nothing_and_physics_is_unchanged(tmp_path, default_run):
    """layers none writes no replay; the flight is bit-identical to the
    default run that recorded every layer."""
    run_sim(tmp_path, "--layers", "none", "--save_log", "true", "--log_rate", "30", "--smoke_flow", "jet", replay=False)
    assert not (tmp_path / "replay.bin").exists() and not (tmp_path / "replay.json").exists()
    (a,), (b,) = tmp_path.glob("save-flight-*.npy"), default_run.glob("save-flight-*.npy")
    with np.load(a) as x, np.load(b) as y:
        assert np.array_equal(x["states"], y["states"]) and np.array_equal(x["controls"], y["controls"])
    from modular_uav.config.loader import load
    from modular_uav.config.resolve import recorded_layers
    assert recorded_layers(load(["--layers", "rotors"])) == ("core", "rotors")
    assert recorded_layers(load(["--task", "physics_benchmark"])) == ()
    assert recorded_layers(load(["--task", "physics_benchmark", "--layers", "welds"])) == ("core", "welds")
    from modular_uav.evidence.ensemble import cli_args
    assert " --layers none" in " ".join(cli_args(dict(out="o")))
    assert "--layers none" not in " ".join(cli_args(dict(out="o", overrides={"layers": ["-smoke"]})))


def test_unknown_layer_is_an_error():
    r = subprocess.run([sys.executable, "simulate.py", "--layers", "rotors,bogus", "--print_config"], cwd=ROOT,
                       capture_output=True, text=True, timeout=120)
    assert r.returncode != 0 and "unknown layer(s) bogus" in r.stderr and "rotors" in r.stderr


def test_export_ideal_omits_realism_layers(tmp_path):
    from modular_uav.viz.export import read
    out = run_sim(tmp_path, "--realism", "ideal")
    man, b = read(tmp_path)
    assert list(man["layers"]) == ["core", "rotors", "forces"]
    skipped = man["layers_skipped"]
    assert set(skipped) == {"estimate", "sensors", "power", "smoke", "flow", "welds"}
    assert "truth" in skipped["estimate"] and "IMU" in skipped["sensors"] and "air field" in skipped["flow"]
    assert "layer smoke skipped" in out and not man["smoke"]["on"]
    assert man["series"]["groups"][0]["est_cm"][0] is None and "vbat_min" not in man["series"]
    # ideal: omega is the command, rotor force is thrust along the axis, total = rotors + aero
    assert np.allclose(b["omega"], np.minimum(b["cmd"], b["omega"].max()))
    assert np.allclose(b["total"], b["rotor_force"].sum(axis=2) + b["aero"], atol=1e-5)


def test_replay_serves_index_and_runs(tmp_path):
    from modular_uav.config.loader import load
    from modular_uav.tasks.replay import serve
    (tmp_path / "replay.json").write_text(json.dumps({"format": "modular_uav.replay/2"}))
    (tmp_path / "replay.bin").write_bytes(np.arange(4, dtype="<f4").tobytes())
    cfg = load(["--task", "replay", "--replay_dir", str(tmp_path)])
    server, url = serve(cfg, port=0)
    try:
        get = lambda path: urllib.request.urlopen(url + path, timeout=10).read()
        assert b"<title>" in get("") and b"app.js" in get("index.html")
        assert json.loads(get("runs.json")) == [{"url": "runs/0/", "folder": str(tmp_path.resolve()), "id": "0"}]
        assert np.array_equal(np.frombuffer(get("runs/0/replay.bin"), "<f4"), np.arange(4))
        with pytest.raises(urllib.error.HTTPError):
            get("runs/0/../../../etc/passwd")
    finally:
        server.shutdown()
        server.server_close()


def test_air_force_is_what_the_air_adds_to_isolated_rotors():
    """body air + sum_r (thrust - still thrust) axis_r + sum_r rotor drag."""
    from modular_uav.physics.result import StepResult
    rotors, axes, _ = hover_module()
    blank = np.zeros((1, 4))
    r = StepResult(command=blank, rpm=blank, rotor_pos=rotors, axes=axes, thrust=np.full((1, 4), 0.07),
                   still_thrust=np.full((1, 4), 0.08), yaw=blank, rotor_force=axes, body_air=np.array([[0.01, 0, 0]]),
                   wrench=np.zeros((1, 6)), rotor_drag=np.tile([0.0, 0.001, 0.0], (1, 4, 1)))
    assert np.allclose(r.air_force, [[0.01, 0.004, 4 * (0.07 - 0.08)]])
    r.rotor_drag = None
    assert np.allclose(r.air_force, [[0.01, 0, -0.04]])
    r.add(np.ones((1, 6)), np.array([[0, 0, 0.04]]))
    assert np.allclose(r.air_force, [[0.01, 0, 0]]) and (r.wrench == 1).all()


@pytest.mark.parametrize("air", [["--aero", "analytic"], ["--aero", "navier_stokes"],
                                 ["--aero", "regularised", "--wind", "mean"]])
@pytest.mark.parametrize("realism", ["ideal", "full"])
def test_every_air_field_is_recorded_from_the_first_frame(air, realism, tmp_path):
    """Before the first physics step the recorder already samples the air (it used to crash with wind or
    Navier-Stokes beside a measured model)."""
    from modular_uav.config.loader import load
    from modular_uav.tasks import run
    run(load(["--task", "hover", "--realism", realism, *air, "--hover_duration", "0.05", "--layers", "flow",
              "--output_folder", str(tmp_path)]))
    man = json.loads((tmp_path / "replay.json").read_text())
    assert "flow" in man["layers"] and man["frames"] >= 2


def fake_run(folder, scenario, n=2, frames=3, sim="mujoco", realism="full", summary=None, layers=("core", "rotors")):
    """A minimal replay (format 2 manifest + pose frames) for the gallery: module i sits at (i, 0, 1), yawed 90 deg."""
    folder.mkdir(parents=True)
    F = 1 + 7 * n
    rods = [[[0.1, 0.0, 0.0], [-0.1, 0.0, 0.0]]]
    man = {"format": "modular_uav.replay/2", "scenario": scenario, "title": scenario.split("scenarios/")[-1][:-5],
           "sim": sim, "realism": realism, "n": n, "rate_hz": 30.0, "frames": frames, "duration_s": (frames - 1) / 30,
           "fields": {"seed": 3}, "modules": [{"rods": rods, "arm": 0.04}] * n,
           "layers": {k: {"label": k.title(), "blocks": [], "units": {}, "note": ""} for k in layers},
           "layers_skipped": {"welds": "no welds in this run"},
           "frame": {"floats": F, "blocks": [["t", 0, [1]], ["pose", 1, [n, 7]]]}}
    (folder / "replay.json").write_text(json.dumps(man))
    q = [0.0, 0.0, np.sin(np.pi / 4), np.cos(np.pi / 4)]
    data = np.array([[k / 30] + [v for i in range(n) for v in [i, 0.0, 1.0, *q]] for k in range(frames)], "<f4")
    (folder / "replay.bin").write_bytes(data.tobytes())
    if summary is not None:
        (folder / "summary.json").write_text(json.dumps(summary))


def test_gallery_index_lists_nested_runs(tmp_path):
    """Runs at any depth, with their structure, engine, realism, size and result; other folders are ignored."""
    from modular_uav.viz import gallery
    fake_run(tmp_path / "a" / "b" / "full", "scenarios/tetra/4.yaml",
             summary={"exit_code": 0, "checks": {"snap": True, "hover": True}})
    fake_run(tmp_path / "a" / "ideal", "scenarios/tetra/4.yaml", sim="pybullet", realism="ideal",
             summary={"exit_code": 1, "checks": {"snap": True, "hover": False}}, layers=("core",))
    fake_run(tmp_path / "c", "scenarios/hover/tetra.yaml", n=1)
    (tmp_path / "empty" / "x").mkdir(parents=True)
    (tmp_path / "half").mkdir()
    (tmp_path / "half" / "replay.json").write_text("{}")                 # no replay.bin: not a run
    runs, where = gallery.index([tmp_path])
    by = {r["id"]: r for r in runs}
    assert sorted(by) == ["a/b/full", "a/ideal", "c"] and where["a/ideal"] == tmp_path / "a" / "ideal"
    full, ideal, hover = by["a/b/full"], by["a/ideal"], by["c"]
    assert (full["layout"], full["variant"], full["sim"], full["realism"], full["n"]) == ("tetra/4", "base", "mujoco", "full", 2)
    assert full["passed"] is True and ideal["passed"] is False and ideal["failed"] == ["hover"] and hover["passed"] is None
    assert full["size_bytes"] == sum((tmp_path / "a/b/full" / f).stat().st_size for f in ("replay.bin", "replay.json"))
    assert abs(full["duration_s"] - 2 / 30) < 1e-9 and full["frames"] == 3 and full["url"] == "g/a/b/full/"
    assert (hover["group"], hover["layout"]) == ("hover", "hover/tetra")
    two, _ = gallery.index([tmp_path / "a", tmp_path / "c"])           # several roots: ids prefixed by the root
    assert sorted(r["id"] for r in two) == ["0/b/full", "0/ideal", "1"]


def test_an_exposure_is_the_flight_at_equal_steps_in_time(tmp_path):
    """At most 121 poses of every module, the first and the last frame included, and which rods each module draws."""
    from modular_uav.viz import exposures
    fake_run(tmp_path / "long", "scenarios/box/pair.yaml", frames=400)
    out = exposures.of(tmp_path / "long")
    poses = np.frombuffer(base64.b64decode(out["poses"]), "<f4").reshape(out["count"], out["n"], 7)
    assert (out["n"], out["count"], len(out["kinds"]), out["of"]) == (2, 121, 1, [0, 0]) and abs(out["T"] - 399 / 30) < 1e-9
    assert np.allclose(poses[:, 1, :3], [1, 0, 1]) and np.allclose(poses[0], poses[-1])
    fake_run(tmp_path / "short", "scenarios/box/pair.yaml", frames=3)
    assert exposures.of(tmp_path / "short")["count"] == 3


def test_gallery_server(tmp_path):
    """A replay_dir that is not a run serves the story and the gallery: /gallery.json, /runs.json?r=..., the run files by
    id, and nothing outside the runs; the pages with their scripts, fonts and sounds are served."""
    from modular_uav.config.loader import load
    from modular_uav.tasks.replay import serve
    fake_run(tmp_path / "x" / "one", "scenarios/box/3x3.yaml")
    fake_run(tmp_path / "y" / "two", "scenarios/box/3x3.yaml", realism="ideal")
    (tmp_path / "x" / "one" / "secret.txt").write_text("no")
    fake_run(tmp_path / "many" / "one", "scenarios/box/3x3.yaml")         # one flight of a batch: it can be opened, but it is no row of the gallery
    (tmp_path / "many" / "flights.json").write_text("{}")
    server, url = serve(load(["--task", "replay", "--replay_dir", str(tmp_path), "--simulate_dir", str(tmp_path / ".sim")]), port=0)
    try:
        get = lambda path: urllib.request.urlopen(url + path, timeout=10).read()
        assert b"story.js" in get("") and b"gallery.js" in get("gallery.html") and b"app.js" in get("index.html")
        window = lambda path: urllib.request.urlopen(urllib.request.Request(url + path, headers={"Sec-Fetch-Dest": "document"}), timeout=10).read()
        assert b"replayShell" in window("gallery.html") and b"<title>Gallery</title>" in window("gallery.html") and b"app.js" in window("index.html?video=1")      # shell.html
        for page in ("story.js", "app.js", "shared.js", "theme.css", "icon.svg", "vendor/three.module.js", "vendor/fonts/archivo.woff2", "sounds/dock.mp3"):
            assert len(get(page)) > 100, page
        g = json.loads(get("gallery.json"))
        assert g["gallery"] and sorted(r["id"] for r in g["runs"] if not r.get("shipped")) == ["x/one", "y/two"] and g["story"]["chapters"]
        runs = json.loads(get("runs.json?r=y/two&r=x/one&r=nope&r=many/one"))
        assert [r["id"] for r in runs] == ["y/two", "x/one", "many/one"] and runs[0]["url"] == "g/y/two/"
        assert json.loads(get("g/y/two/replay.json"))["realism"] == "ideal"
        assert len(get("g/x/one/replay.bin")) == 3 * 15 * 4
        assert json.loads(get("g/x/one/exposures.json"))["n"] == 2
        for bad in ("g/x/one/secret.txt", "g/x/replay.json", "g/x/one/../../y/two/replay.json"):
            with pytest.raises(urllib.error.HTTPError):
                get(bad)
    finally:
        server.shutdown()
        server.server_close()
    cfg = load(["--task", "replay", "--replay_dir", str(tmp_path), "--replay_video", str(tmp_path / "v.mp4")])
    with pytest.raises(SystemExit, match="needs run folders"):
        serve(cfg, port=0)


@pytest.mark.skipif(not __import__("shutil").which("ffmpeg"), reason="needs ffmpeg")
def test_replay_video_renders_mp4(default_run, tmp_path):
    """replay_video renders the viewer (headless Chromium over CDP) to an H.264 MP4, here with a chosen view."""
    from modular_uav.viz.video import chromium
    try:
        chromium()
    except SystemExit:
        pytest.skip("no Chromium")
    out = tmp_path / "r.mp4"
    r = subprocess.run([sys.executable, "simulate.py", "--task", "replay", "--replay_dir", str(default_run),
                        "--replay_video", str(out), "--replay_video_speed", "4", "--replay_port", "0",
                        "--replay_show", "bodies,slice,thrust,rforce"],
                       cwd=ROOT, capture_output=True, text=True, timeout=600)
    assert r.returncode == 0, r.stdout + r.stderr
    assert out.stat().st_size > 10_000 and out.read_bytes()[4:8] == b"ftyp"
