"""Many flights at once (modular_uav/batch): the same physics as one flight at a time, whatever else is in the batch."""
import json

import numpy as np
import pytest
import warp as wp

from modular_uav import sims
from modular_uav.batch import noise
from modular_uav.batch.batch import Batch
from modular_uav.batch.build import elimination
from modular_uav.config import load
from modular_uav.dock.mission import Mission

pytest.importorskip("mujoco_warp")

# A whole mission in a few seconds. A rounding of 1e-16 can flip a digital step of the motor driver or the IMU, and two right
# answers then differ by a whole step, so the comparisons leave these two out
SHORT = ["--print_every", "0", "--rise_t", "0.6", "--close_t", "0.6", "--meet_z", "0.3", "--land_speed", "0.5"]
SMOOTH = ["--actuator_effects=-pwm", "--sensor_effects=-imu_quantisation"]
WAY = ["--waypoints", "0.2,0,0.4", "0.2,0.2,0.5", "--path_speed", "0.8", "--path_heading", "along"]


def flight(scenario, *more):
    return load(["--scenario", f"scenarios/{scenario}.yaml", *SHORT, *more])


def fly_both(cfg):
    """The same mission by the simulator and by a batch of one, each with its own controllers and its own engine.
    -> largest distance between the two until they are down (m), and what each kept of its mission."""
    m, b, k, worst = Mission(cfg), Batch([cfg]), 0, 0.0
    sim = sims.make(cfg, m.starts(), m.welds, m.yaws, m.mtypes, list(m.kinds), m.no_contact)
    m.attach(sim, 0, 0)
    while (out := m.step(k)) is not None:
        b.control()
        sim.step(out[0])
        for _ in range(sim.physics_freq // sim.freq):
            b.step()
        k += 1
        if m.phase != "DONE":                                    # how it settles on the floor multiplies every rounding
            worst = max(worst, np.abs(b.bodies.pos.numpy() - sim.pos).max())
    b.control()
    sim.close()
    return worst, m.log, b.logs()[0]


def test_random_numbers_are_the_published_ones():
    """Philox 4x32-10 for a key and a counter of zero (Salmon et al., known-answer test), and the moments of the normals."""
    @wp.kernel
    def first(out: wp.array(dtype=wp.uint32)):
        a, b, c, d = noise.philox(wp.uint32(0), wp.uint32(0), wp.uint32(0), wp.uint32(0))
        out[0] = a
        out[1] = b
        out[2] = c
        out[3] = d
    out = wp.zeros(4, dtype=wp.uint32)
    wp.launch(first, 1, [out])
    assert [hex(x) for x in out.numpy()] == ["0x6627e8d5", "0xe169c58d", "0xbc57ac4c", "0x9b00dbd8"]
    z = wp.zeros((20000, 4), dtype=wp.float64)
    wp.launch(noise.draw, (20000, 1), [wp.array([7], dtype=wp.uint32), wp.zeros(20000, dtype=int), wp.zeros(1, dtype=int), 1, wp.zeros(1, dtype=int), z])
    assert z.numpy().mean() == pytest.approx(0, abs=0.02) and z.numpy().std() == pytest.approx(1, abs=0.02)


@pytest.mark.parametrize("scenario, more, limit", [
    ("box/pair", [*SMOOTH, "--failure", "true"], 1e-5),                                         # flexible cages: all of it is ours
    ("box/pair", [*SMOOTH, "--structure", "compliant", "--physics_hz", "480", "--freq", "240"], 1e-3),      # MuJoCo Warp, single precision
    ("box/pair", ["--realism", "ideal", "--failure", "true", "--outage", "0.8", "--fail_z", "0.4", *WAY], 1e-4)])      # rigid welds, the fitted air; back to the path first
def test_a_batch_flies_the_mission_of_the_simulator(scenario, more, limit):
    worst, theirs, ours = fly_both(flight(scenario, *more))
    assert worst < limit and "land" in theirs
    assert ours["snap"]["t"] == pytest.approx(theirs["snap"]["t"]) and ours["land"]["z"] == pytest.approx(theirs["land"]["z"], abs=1e-4)
    assert ours.get("path", {}) == pytest.approx(theirs.get("path", {}), abs=100 * limit) and ("path" in theirs) == bool(flight(scenario, *more).waypoints)
    assert ours["hover"]["err_cm"] == pytest.approx(theirs["hover"]["err_cm"], abs=100 * limit) and ours["hover"]["held"]


def test_a_flight_does_not_depend_on_its_batch():
    """Different structures and seeds side by side: each flies exactly as it does alone, and again the same."""
    cfgs = [flight("box/pair"), flight("tetra/4"), flight("box/pair", "--seed", "5", "--controller", "distributed")]
    together = Batch(cfgs).fly(20)
    assert [Batch([c]).fly(20)[0] for c in cfgs] == together and "land" in together[0]
    assert together[0]["hover"] != together[2]["hover"]


def test_the_cores_of_a_processor_share_the_flights(tmp_path, monkeypatch, capsys):
    """In two groups side by side or in one: the same flights and the same recording."""
    from modular_uav.tasks import batch, run
    from modular_uav.viz import many
    seen = {}
    for name, cores in (("one", 1), ("two", 2)):
        monkeypatch.setattr(batch, "pool_size", lambda *_, cores=cores: cores)
        assert run(flight("box/pair", "--task", "batch", "--batch_flights", "4", "--batch_device", "cpu", "--output_folder", str(tmp_path / name))) == 0
        seen[name] = json.loads((tmp_path / name / "batch.json").read_text())["flights"], many.read(tmp_path / name)
    assert "2 of 4 flown" in capsys.readouterr().out
    (a, (m, poses, _)), (b, (_, others, _)) = seen["one"], seen["two"]
    assert a == b
    for i, f in enumerate(m["flights"]):                                                                  # on the ground they lie still, each in its group
        assert np.array_equal(poses[:int(f["over"] * many.RATE), i], others[:int(f["over"] * many.RATE), i])


def test_a_batch_records_its_first_flights(tmp_path):
    from modular_uav.tasks import run
    from modular_uav.tasks.results import saved_runs
    from modular_uav.viz import many
    cfg = flight("box/pair", "--task", "batch", "--batch_flights", "5", "--batch_record", "4", "--batch_device", "cpu", "--output_folder", str(tmp_path / "all"))
    assert run(cfg) == 0
    man = json.loads((tmp_path / "all" / "flights.json").read_text())
    frames, n = man["frames"], man["n"]
    assert [f["seed"] for f in man["flights"]] == [0, 1, 2, 3] and man["flown"] == man["passed"] == 5
    assert [p for p, _ in man["flights"][0]["phases"]] == ["APPROACH", "HOVER", "LAND", "DONE"]
    data = (tmp_path / "all" / "flights.bin").read_bytes()
    poses = np.frombuffer(data, "<i2", frames * 4 * n * 8).reshape(frames, 4, n, 8)
    measures = np.frombuffer(data, "<f4", offset=poses.nbytes).reshape(len(man["measures"]), 4, frames)
    start = Mission(flight("box/pair")).starts()
    assert np.abs(poses[0, :, :, :3] * man["step_m"] - start).max() < man["step_m"]              # m, both take off from their places
    assert np.abs(np.linalg.norm(poses[..., 3:7] / 32767, axis=-1) - 1).max() < 1e-3
    assert 0.25 < measures[0].max() < 0.4 and measures[0, :, -1].max() < 0.05                    # m, up to meet_z and down again
    assert 12e3 < poses[frames // 2, ..., 7].mean() < 22e3                                       # rpm, for the sound
    assert (poses[:, 0] != poses[:, 1]).any()                                                    # another seed is another flight
    alone = load(["--scenario", str(tmp_path / "all" / "scenario.yaml")])                                # what the page flies again
    assert (alone.task, alone.layout, alone.rise_t) == ("dock", cfg.layout, 0.6)
    row = many.index([tmp_path])[0][0]                                                                   # in the gallery, like any run
    assert (row["id"], row["layout"], row["end"], row["state"], row["asked"]["rise_t"]) == ("all", "box/pair", "5 of 5 held", "current", 0.6)
    assert [f.name for f in saved_runs(tmp_path)] == ["all"]                                              # and task: results can list and delete it


def test_a_setting_changes_from_flight_to_flight(tmp_path, capsys):
    """How much weight can it take? Every flight has its own, and nothing else differs. The recording says so, and the task where it ends."""
    from modular_uav.tasks import run
    from modular_uav.viz import many
    cfg = flight("box/pair", "--task", "batch", "--batch_flights", "4", "--batch_vary", "drone_mass", "--batch_values", "0.02", "0.056", "--batch_chance", "false",
                 "--batch_device", "cpu", "--output_folder", str(tmp_path / "heavier"))
    assert run(cfg) == 0
    flown = json.loads((tmp_path / "heavier" / "batch.json").read_text())["flights"]
    assert [f["changed"]["drone_mass"] for f in flown] == [0.02, 0.032, 0.044, 0.056] and {f["seed"] for f in flown} == {0}
    assert "it holds with drone_mass below 0.0" in capsys.readouterr().out
    man, poses, _ = many.read(tmp_path / "heavier")
    assert [f["value"] for f in man["flights"]] == [0.02, 0.032, 0.044, 0.056] and man["flights"][0]["passed"] and not man["flights"][3]["passed"]
    assert man["vary"] == dict(name="drone_mass", label="Weight with battery", unit="kg", steps=True, values=["0.02", "0.056"], chance=False)
    assert man["flights"][0]["errors"]["hover"] < man["limits"]["hover"] == 5
    assert (poses[len(poses) // 3, 0, 0, :3] != poses[len(poses) // 3, 1, 0, :3]).any()
    assert many.index([tmp_path])[0][0]["notes"] == ["weight with battery 0.02 to 0.056 kg"]
    alone = Batch([flight("box/pair", "--drone_mass", "0.032")]).fly(20)[0]                              # the same as this flight on its own
    assert alone["hover"]["err_cm"] == flown[1]["log"]["hover"]["err_cm"]


@pytest.mark.parametrize("held, stretch", [("+++---", (None, 2.5, 0)), ("--+++--", (1.5, 4.5, 0)), ("-++", (0.5, None, 0)), ("++-+--", (None, 3.5, 1)), ("+++", None), ("--", None)])
def test_where_it_holds(held, stretch):
    from modular_uav.tasks.batch import limit
    assert limit([dict(changed=dict(x=float(i)), checks=dict(all=h == "+")) for i, h in enumerate(held)]) == stretch


def test_latches_of_one_level_share_no_module():
    pairs = tuple(sorted([(a, a + 1) for a in range(25) if (a + 1) % 5] + [(a, a + 5) for a in range(20)]))
    levels = elimination(pairs)
    assert sorted(k for now, _ in levels for k in now) == list(range(len(pairs))) and len(levels) < len(pairs) / 2
    for now, _ in levels[:1]:
        assert len({m for k in now for m in pairs[k]}) == 2 * len(now)
