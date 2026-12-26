"""Fly page backend: field catalog, YAML round trip, preview of every scenario, API checks, one real job."""
import json
import time
import urllib.error
import urllib.request
from collections import Counter
from pathlib import Path

import numpy as np
import pytest

from modular_uav.config import load, rules, scenario_text, ui
from modular_uav.config.drones import names as drones_of_the_simulator
from modular_uav.config.fields import BY_NAME, FIELDS, GROUPS
from modular_uav.viz import preview
from modular_uav.viz.jobs import Job

ROOT = Path(__file__).resolve().parents[1]
LIBRARY = sorted((ROOT / "scenarios").rglob("*.yaml"))


# ------------------------------------------------------------------ catalog
def test_catalog_places_or_hides_every_field():
    placed = ui.placed()
    dups = [n for n, k in Counter(placed).items() if k > 1]
    assert not dups, f"placed twice: {dups}"
    assert set(placed) <= set(BY_NAME), set(placed) - set(BY_NAME)
    lost = [f.name for f in FIELDS if f.name not in placed and not ui.hidden_reason(f.name)]
    assert not lost, f"give these fields a group in ui.CHAPTERS, or a reason in ui.HIDDEN: {lost}"
    both = [n for n in placed if ui.hidden_reason(n)]
    assert not both, f"placed and hidden: {both}"


def test_every_group_shows_its_essentials_first_and_folds_the_expert_ones():
    assert [s["id"] for s in ui.SECTIONS] == [g for groups in ui.CHAPTERS.values() for g in groups] and {s["id"] for s in ui.SECTIONS} == set(GROUPS) - set(ui.HIDDEN_GROUPS)
    for s in ui.SECTIONS:
        levels = [BY_NAME[n].level for n in s["fields"]]
        assert levels == sorted(levels, key=("essential", "advanced").index) and all(BY_NAME[n].group == s["id"] for n in s["fields"])
        assert all((BY_NAME[n].group, BY_NAME[n].level) == (s["id"], "expert") for b in s["subs"] for n in b["fields"])


def test_catalog_rules_name_real_fields_and_json():
    cat = ui.fields_payload()
    json.dumps(cat)
    assert all(rules.fields(f["when"]) <= set(BY_NAME) and bool(f["when"]) == bool(f["when_text"]) for f in cat["fields"])
    units = {f["name"]: f["unit"] for f in cat["fields"]}
    assert (units["meet_z"], units["rise_t"], units["freq"], units["check_hover_cm"], units["max_tilt_deg"]) == \
        ("m", "s", "Hz", "cm", "deg")


def test_model_sections_carry_equations():
    cat = ui.fields_payload()["ui"]
    json.dumps(cat)
    by_id = {s["id"]: s for s in cat["sections"]}
    for sid in ("air", "wind", "motors", "joints", "sensors", "controller"):
        eqs = by_id[sid]["equations"]
        assert eqs, sid
        for e in eqs:
            assert e["tex"].strip() and e["note"].strip() and e["fields"], (sid, e)
            assert rules.fields(e["show"]) <= set(BY_NAME)
    assert all(s["equations"] == [] for s in cat["sections"] if s["id"] not in ui.EQUATIONS)
    symbols = {f["name"]: f["symbol"] for f in ui.fields_payload()["fields"]}
    assert symbols["motor_tau_rise"] and symbols["pos_wn"] and symbols["wind_sigma"] and symbols["meet_z"] is None


# ------------------------------------------------------------------ YAML text
ROUND_TRIP = ["scenarios/box/3x3.yaml", "scenarios/world/zoo.yaml", "scenarios/tiling/rhombitri.yaml",
              "scenarios/hover/box.yaml", "scenarios/tetra/recursive.yaml", "scenarios/dodeca/hexa6dof.yaml"]


@pytest.mark.parametrize("path", ROUND_TRIP)
def test_yaml_values_yaml_is_stable(path):
    text = (ROOT / path).read_text()
    first = scenario_text.parse(text)
    assert first["ok"], first
    y1 = scenario_text.write(first["values"], first["comment"])
    second = scenario_text.parse(y1["yaml"])
    y2 = scenario_text.write(second["values"], second["comment"])
    assert not y1["errors"] and y1["yaml"] == y2["yaml"]
    assert second["config"] == first["config"]              # same merged config: nothing lost but defaults
    assert y1["yaml"].startswith("#") and second["comment"] == first["comment"]


def test_waypoints_are_points_in_a_file_and_on_the_command_line():
    from modular_uav.utils import results
    text = "waypoints: [[1, 0, 1.5], [-1, 0.5, 1]]\n"
    out = scenario_text.parse(text)
    assert out["values"]["waypoints"] == [1, 0, 1.5, -1, 0.5, 1]
    assert scenario_text.write(out["values"])["yaml"] == "waypoints: [[1.0, 0.0, 1.5], [-1.0, 0.5, 1.0]]\n"
    words = results.flags({"waypoints": out["values"]["waypoints"], "path_pause": 1.0})
    assert words == ["--waypoints", "1,0,1.5", "-1,0.5,1", "--path_pause", "1"] and load(words).waypoints == out["values"]["waypoints"]
    assert load(["--waypoints", "[]"]).waypoints == [] and results.flags({"waypoints": []}) == ["--waypoints", "[]"]
    assert "three numbers a point" in scenario_text.write({"waypoints": [[1, 2]]})["errors"]["waypoints"]


def test_a_world_keeps_what_it_asks_of_every_structure():
    """`lap_t: 10` is the default, but one of the structures of the zoo asks for 16 s on its own."""
    text = (ROOT / "scenarios/world/zoo.yaml").read_text()
    assert "lap_t: 10" in text and "lap_t: 10" in scenario_text.write(scenario_text.parse(text)["values"])["yaml"]
    assert "lap_t" not in scenario_text.write({"lap_t": 10.0, "circle": True})["yaml"]


def test_parse_errors_are_the_loaders():
    assert "not a valid float" in scenario_text.parse("meet_z: abc")["error"]
    assert "unknown field(s) foo" in scenario_text.parse("foo: 1")["error"]
    assert "does not fit cage hex" in scenario_text.parse("cage: hex\nlayout: pyramid")["error"]
    assert scenario_text.parse("rows: [2")["error"].startswith("YAML line")
    out = scenario_text.write({"meet_z": "1.5", "laps": "x", "task": "dock"}, "title")
    assert out["yaml"] == "# title\n\nmeet_z: 1.5\n" and "laps" in out["errors"]


def test_a_file_keeps_what_differs_from_the_drone_and_not_from_the_crazyflie():
    """What a setting is when nobody sets it depends on the drone: its weight is in its file, and its cage follows its size."""
    x500 = scenario_text.usual("holybro_x500_v2")
    written = lambda **values: scenario_text.parse(scenario_text.write({"drone": "holybro_x500_v2", **values})["yaml"])["values"]
    assert x500["box_size"] != BY_NAME["box_size"].default and x500["drone_mass"] != BY_NAME["drone_mass"].default
    kept = written(box_size=BY_NAME["box_size"].default, drone_mass=BY_NAME["drone_mass"].default)
    assert kept == {"drone": "holybro_x500_v2", "box_size": BY_NAME["box_size"].default, "drone_mass": BY_NAME["drone_mass"].default}
    assert written(box_size=x500["box_size"], drone_mass=x500["drone_mass"], meet_z=BY_NAME["meet_z"].default) == {"drone": "holybro_x500_v2"}
    assert scenario_text.usual("crazyflie") == {f.name: f.default for f in FIELDS}
    lost = scenario_text.write({"drone": "gone", "meet_z": 1.5})
    assert "no drone file gone" in lost["errors"]["drone"] and "drone: gone\n" in lost["yaml"] and "meet_z: 1.5" in lost["yaml"]


# ------------------------------------------------------------------ preview
def test_preview_builds_every_scenario(capsys):
    times = []
    for path in LIBRARY:
        out = preview.preview(path.read_text())
        task = (load(["--scenario", str(path)]).task)
        if task in ("dock", "hover"):
            assert out["ok"], (path, out.get("error"))
            n = len(out["keyframes"])
            assert all(len(m["states"]) == n and all(len(s["pos"]) == m["N"] for s in m["states"])
                       for m in out["missions"])
            assert out["summary"]["planned_s"] > 0
            json.dumps(out)
        else:
            assert not out["ok"] and "not a flight" in out["error"]
        times.append((out["build_ms"], path.relative_to(ROOT).as_posix()))
    with capsys.disabled():
        print("\nslowest previews (ms, cold):", sorted(times, reverse=True)[:5])
    assert preview.preview(LIBRARY[-1].read_text())["cached"]           # LRU by YAML text


def test_preview_keyframes_follow_the_mission():
    out = preview.preview((ROOT / "scenarios/box/3x3.yaml").read_text()
                          .replace("failure: false", "failure: true").replace("circle: false", "circle: true"))
    ids = [k["id"] for k in out["keyframes"]]
    assert ids == ["ground", "stage", "dock", "hover", "fail", "recover", "circle", "land"]
    m = out["missions"][0]
    assert m["N"] == 9 and len(m["pairs"]) == 12 and sum(m["mask"]) == 3
    fail = m["states"][ids.index("fail")]
    assert fail["failing"] and np.allclose(np.mean(fail["pos"], 0)[2], 1.0)
    assert out["keyframes"][2]["t"] == 7.0                    # rise_t + close_t
    bad = preview.preview("failure: true\nfail_modules: [9]\n")
    assert not bad["ok"] and "fail_modules IDs must be between 0 and 8" in bad["error"]


def test_preview_shows_the_path():
    text = "size: 2\nwaypoints: [[1, 0, 1.5], [1, 1, 1.5]]\npath_heading: along\nfailure: true\nfail_z: 1.2\n"
    out = preview.preview(text)
    ids, m = [k["id"] for k in out["keyframes"]], out["missions"][0]
    assert ids[-3:] == ["recover", "path", "land"] and out["keyframes"][-2]["label"] == "Path"
    assert m["path"]["points"] == [[1, 0, 1.5], [1, 1, 1.5]] and 60 < len(m["path"]["line"]) <= 120
    assert m["path"]["line"][0] == [0, 0, 1.2] and m["path"]["line"][-1] == [1, 1, 1.5]                      # from where it hovers to the last point
    there = m["states"][ids.index("path")]
    assert np.allclose(np.mean(there["pos"], 0), [1, 1, 1.5]) and there["quat"][0][2] > 0.5                  # turned to the left
    assert out["keyframes"][-2]["t"] - out["keyframes"][-3]["t"] > 4 and np.allclose(np.mean(m["states"][-1]["pos"], 0)[:2], 1)
    assert preview.preview("size: 2\n")["missions"][0]["path"] is None
    two = preview.preview("include: [scenarios/box/pair.yaml, scenarios/hex/pair.yaml]\nwaypoints: [[1, 0, 1.5]]\n")["missions"]
    assert all(np.allclose(np.subtract(m["path"]["points"][0], m["path"]["line"][0]), [1, 0, 0.5], atol=1e-3) for m in two) and two[0]["offset"] != two[1]["offset"]


# ------------------------------------------------------------------ API and jobs
@pytest.fixture
def server(tmp_path):
    from modular_uav.tasks import replay
    (tmp_path / "runs").mkdir()
    cfg = load(["--task", "replay", "--replay_dir", str(tmp_path / "runs"), "--simulate_dir", str(tmp_path / "sim")])
    srv, url = replay.serve(cfg, port=0)
    yield srv, url, tmp_path
    srv.api.jobs.shutdown()
    srv.shutdown()
    srv.server_close()


def call(url, data=None, headers=None, method=None):
    req = urllib.request.Request(url, data=None if data is None else json.dumps(data).encode(), method=method,
                                 headers={"Content-Type": "application/json", **(headers or {})})
    try:
        with urllib.request.urlopen(req, timeout=60) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def test_api_paths_cannot_escape(server):
    _, url, _ = server
    assert call(url + "api/scenario?path=scenarios/box/pair.yaml")[1]["yaml"].startswith("#")
    for bad in ("../simulate.py", "scenarios/../simulate.py", "scenarios/../../etc/passwd.yaml", "/etc/hosts",
                "scenarios/..%2F..%2Fsimulate.yaml", "scenarios/nothing.yaml", "scenarios\\box.yaml"):
        code, body = call(url + "api/scenario?path=" + bad)
        assert code in (400, 404) and "yaml" not in body, bad
    lib = call(url + "api/scenarios")[1]["scenarios"]
    assert {"path": "scenarios/box/3x3.yaml", "folder": "box", "name": "3x3"}.items() <= \
        next(s for s in lib if s["name"] == "3x3" and s["folder"] == "box").items()


def test_the_drones_and_what_is_known_about_them(server):
    _, url, _ = server
    drones = call(url + "api/drones")[1]["drones"]
    assert {d["key"] for d in drones if not d["own"]} == set(drones_of_the_simulator())
    crazyflie = next(d for d in drones if d["key"] == "crazyflie")
    assert (crazyflie["mass_kg"], crazyflie["arm"], crazyflie["group"]) == (0.027, 0.046, "Palm size") and crazyflie["name"] == "Crazyflie 2.x"
    report = call(url + "api/drone?name=holybro_x500_v2")[1]
    assert report["name"] == "Holybro X500 V2" and {v["name"] for v in report["values"]} == {f.name for f in FIELDS if f.drone} and "box_size" in report["around"]
    for bad in ("nobody", "../../simulate", "/etc/passwd.yaml", "modular_uav/drones/crazyflie.yaml", ""):                        # a name, never a path
        assert call(url + "api/drone?name=" + bad)[0] == 404


@pytest.fixture
def own(tmp_path, monkeypatch):
    """The user's own folders, somewhere else."""
    from modular_uav.config import drones, experiments
    monkeypatch.setattr(drones, "OWN", tmp_path / "my_drones")
    monkeypatch.setattr(experiments, "OWN", tmp_path / "my_experiments")
    return tmp_path


FIVE = {"drone_mass": 1.4, "drone_arm": 0.225, "prop_radius": 0.127, "battery_cells": 4, "battery_capacity_mah": 4000}


def test_make_a_drone_from_numbers_and_from_parts(server, own):
    _, url, _ = server
    out = call(url + "api/drone/check", {"values": FIVE, "name": "My quad", "bench": "throttle %, thrust g, current A, speed RPM\n16 V\n50, 447, 3.6, 5780\n75 906 9.2 8096\n100\t1332\t16.4\t9857"})[1]
    given = {v["name"]: v for v in out["report"]["values"] if v["how"] == "given"}
    assert out["ok"] and set(given) == set(FIVE) and all(v["source"] == "Estimated. Typed on the Fly page." for v in given.values())
    assert out["report"]["name"] == "My quad" and "voltage: 16" in out["yaml"] and not list(own.glob("my_drones/*"))                 # nothing is written before it is saved
    for bad, says in (({"values": {"drone_mass": 1.4}}, "drone_arm"), ({"values": FIVE, "bench": "1, 2, 3"}, "names its columns"), ({"values": FIVE, "bench": "thrust g, throttle %\n1, 2"}, "voltage"),
                      ({"yaml": "a: ["}, "not valid YAML"), ({"values": {"meet_z": 1}}, "not a property of a drone"), ({"from": "../crazyflie", "values": {}}, "no drone")):
        out = call(url + "api/drone/check", bad)[1]
        assert not out["ok"] and says.lower() in out["error"].lower() and (out["error"][0].isupper() or "_" in out["error"].split()[0]) and out["error"].endswith("."), bad
    library = call(url + "api/parts")[1]
    assert all(call(url + "api/drone/check", {"choice": {"frame": f["id"], **f["with"]}})[1]["report"]["facts"]["thrust_to_weight"] >= 2 for f in library["frames"])


def test_save_a_drone_and_fly_it(server, own):
    """It gets its name as a file in my_drones, never over one that is there, unless asked to."""
    _, url, _ = server
    code, out = call(url + "api/drone/save", {"values": FIVE, "name": "My quad"})
    assert (code, out["key"], out["report"]["name"], out["report"]["own"]) == (200, "my-quad", "My quad", True) and (own / "my_drones/my-quad.yaml").is_file()
    assert [d["key"] for d in call(url + "api/drones")[1]["drones"] if d["own"]] == ["my-quad"]
    text = "drone: my-quad\ncage: box\nlayout: rows\nrows: [2]\n"
    before = call(url + "api/preview", {"yaml": text})[1]["missions"][0]["mass_kg"]
    assert call(url + "api/drone/save", {"values": {**FIVE, "drone_mass": 1.8}, "name": "My Quad"})[0] == 409
    assert call(url + "api/drone/save", {"from": "my-quad", "values": {"drone_mass": 1.8}, "name": "My quad", "force": True})[0] == 200
    assert call(url + "api/preview", {"yaml": text})[1]["missions"][0]["mass_kg"] > before + 0.7                                        # the plan of the same text is a new one
    assert call(url + "api/drone/save", {"from": "crazyflie", "values": {}, "name": "Holybro X500 V2", "force": True})[0] == 409
    assert call(url + "api/drone/save", {"values": FIVE, "name": " ../ "})[0] == 422
    assert [f.name for f in own.rglob("*.yaml")] == ["my-quad.yaml"]


def test_delete_what_is_ones_own(server, own):
    """It goes into a .trash folder beside it. What comes with the simulator stays."""
    _, url, _ = server
    assert call(url + "api/drone/save", {"values": FIVE, "name": "Gone soon"})[0] == 200
    status, out = call(url + "api/own/delete", {"kind": "drone", "name": "gone-soon"})
    assert status == 200 and Path(out["trashed"]).is_file() and "gone-soon" not in [d["key"] for d in call(url + "api/drones")[1]["drones"]]
    for kind, name in (("drone", "gone-soon"), ("drone", "holybro_x500_v2"), ("experiment", "circle"), ("drone", "../x"), ("folder", "x")):
        assert call(url + "api/own/delete", {"kind": kind, "name": name})[0] == 404, name


def test_save_an_experiment(server, own):
    _, url, _ = server
    ask = {"name": "Strong drafts", "title": "Strong drafts", "about": "Does it hold in twice the usual draft?", "values": {"wind_sigma": 0.2, "check_hover_cm": 8}}
    assert call(url + "api/experiment/save", ask) == (200, {"key": "strong-drafts"}) and call(url + "api/experiment/save", ask)[0] == 409
    menu = call(url + "api/experiments")[1]
    mine = next(e for e in menu["experiments"] if e["own"])
    assert (mine["title"], mine["about"], mine["values"]) == (ask["title"], ask["about"], ask["values"]) and "drone" in menu["fixed"]
    assert call(url + "api/experiment/save", {**ask, "force": True})[0] == 200 and call(url + "api/experiment/save", {**ask, "name": "circle", "force": True})[0] == 409
    code, out = call(url + "api/experiment/save", {**ask, "name": "sizes", "values": {"size": 4}})
    assert code == 422 and "any structure" in out["error"]


def test_the_plan_draws_the_real_drone():
    """Arm and propeller are those of the drone file, at the size of the module."""
    first = lambda text: preview.preview(text)["missions"][0]
    x500, tiles = first("drone: holybro_x500_v2\ncage: box\nlayout: rows\nrows: [2]\n"), first("cage: tiling\ntiling: 4.8.8\nlayout: rings\nsize: 1\ndrone_scale: fit\n")
    assert [(t["arm"], t["prop"]) for t in x500["types"].values()] == [(0.25, 0.13)] and 1.2 < x500["wide_m"] < 1.5 and 3 < x500["mass_kg"] < 6
    assert all(abs(t["prop"] / t["arm"] - 0.0231348 / 0.046) < 1e-2 for t in tiles["types"].values()) and len({t["prop"] for t in tiles["types"].values()}) == 2


def test_api_post_checks_origin_and_type(server):
    srv, url, _ = server
    port = srv.server_address[1]
    body = {"yaml": "meet_z: 1.2\n"}
    for route in ("drone/save", "drone/check", "drone/test", "experiment/save"):
        assert call(url + f"api/{route}", {"name": "x"}, {"Origin": "https://evil.example"})[0] == 403 and call(url + f"api/{route}", {"name": "x"}, {"Content-Type": "text/plain"})[0] == 415
    assert call(url + "api/parse", body, {"Origin": "https://evil.example"})[0] == 403
    assert call(url + "api/parse", body, {"Origin": f"http://127.0.0.1:{port + 1}"})[0] == 403
    assert call(url + "api/run", body, {"Content-Type": "text/plain"})[0] == 415
    code, out = call(url + "api/parse", body, {"Origin": f"http://localhost:{port}"})
    assert code == 200 and out["ok"] and out["values"] == {"meet_z": 1.2}
    assert call(url + "api/parse", body)[1]["ok"]                       # no Origin (curl, tests): allowed
    assert call(url + "api/run", {"yaml": "task: gate\n"})[0] == 400  # studies are not run from the page
    assert call(url + "api/jobs/nope/cancel", {})[0] == 404


def test_run_a_job_end_to_end_and_cancel(server):
    srv, url, tmp = server
    text = "# hover/quick: test\n\ntask: hover\nrealism: ideal\nhover_duration: 0.5\nhover_tol: 0.5\nlayers: [core]\n"
    code, out = call(url + "api/run", {"yaml": text})
    assert code == 200 and out["job"]["status"] == "running" and out["job"]["name"] == "hover/quick"
    folder = Path(out["job"]["folder"])
    assert folder.parent == tmp / "sim" and (folder / "scenario.yaml").read_text() == text
    for _ in range(600):
        job = call(url + "api/jobs")[1]["jobs"][0]
        if job["status"] != "running":
            break
        time.sleep(0.1)
    assert job["status"] == "passed", job["log_tail"]
    assert job["progress"] == 1.0 and job["exit_code"] == 0
    assert {"replay.json", "replay.bin", "summary.json", "scenario.yaml", "stdout.log"} <= \
        {p.name for p in folder.iterdir()}
    assert job["run_id"] == f"@simulate/{folder.name}" and job["run_id"] in {r["id"] for r in call(url + "gallery.json")[1]["runs"]}
    many = tmp / "runs" / "all"                          # one of many flights, flown again: it is kept in their folder
    many.mkdir()
    (many / "flights.json").write_text(json.dumps(dict(title="Pair", did="", realism="ideal", n=2, flown=1, passed=1, flights=[dict(over=1.0)])))
    (many / "flights.bin").touch(), (many / "scenario.yaml").touch()
    assert call(url + "api/run", {"yaml": "realism: ideal\n", "batch": "nope"})[0] == 404
    long = call(url + "api/run", {"yaml": "realism: ideal\n", "name": "to cancel", "batch": "all"})[1]["job"]
    assert Path(long["folder"]) == many / "to-cancel"
    code, out = call(url + f"api/jobs/{long['id']}/cancel", {})
    assert code == 200 and out["job"]["status"] == "cancelled"


def test_fly_many_times_over(server):
    """The same scenario with other seeds. The job counts the flights that are down, and it is found again like any other run."""
    _, url, tmp = server
    text = "cage: box\nlayout: rows\nrows: [2]\nrealism: ideal\nrise_t: 0.6\nclose_t: 0.6\nmeet_z: 0.3\n"
    for times in (0.5, "4", -1, 5000):
        assert call(url + "api/run", {"yaml": text, "times": times})[0] == 400
    assert call(url + "api/match", {"yaml": text, "times": 4})[1]["match"] is None
    job = call(url + "api/run", {"yaml": text, "name": "Pairs", "times": 4})[1]["job"]
    for _ in range(600):
        job = next(j for j in call(url + "api/jobs")[1]["jobs"] if j["id"] == job["id"])
        if job["status"] != "running":
            break
        time.sleep(0.1)
    assert (job["kind"], job["status"], job["flown"], job["count"], job["progress"], job["end"]) == ("many", "passed", 4, 4, 1.0, "4 of 4 held"), job["log_tail"]
    assert job["run_id"] == "@simulate/pairs"
    row = next(r for r in call(url + "gallery.json")[1]["runs"] if r["id"] == "@simulate/pairs")
    assert row["many"] and (row["what"], row["label"], row["end"]) == ("Pairs", "Pairs, 4 times", "4 of 4 held")
    found = call(url + "api/match", {"yaml": text, "times": 4})[1]["match"]
    assert (found["id"], found["end"]) == ("@simulate/pairs", "4 of 4 held")
    assert call(url + "api/match", {"yaml": text})[1]["match"] is None                              # once is another question
    assert call(url + "api/run", {"yaml": text, "times": 4})[1]["existing"]["id"] == "@simulate/pairs"


def test_how_far_many_flights_are(tmp_path):
    job = Job("many", tmp_path, planned_s=10.0, passes=1, kind="many")
    steps = [("$ python simulate.py", (0, 0, None)), ("8 flights on CPU, up to 4 at once (0.6 MB each)", (0, 8, 0.0)), ("t=  5.00s", (0, 8, 0.25)),
             ("  4 of 8 flown, 6 s", (4, 8, 0.5)), ("t= 10.00s", (4, 8, 1.0))]
    for line, (flown, count, progress) in steps:
        with open(job.log, "a") as f:
            f.write(line + "\n")
        said = job.as_dict()
        assert (said["flown"], said["count"], said["progress"]) == (flown, count, progress), line


def test_widget_metadata_and_failure_ids_round_trip():
    cat = ui.fields_payload()
    fields = {f["name"]: f for f in cat["fields"]}
    assert all(fields[name]["widget"] for name in ui.placed())
    assert fields["aero"]["auto"] == {"ideal": "regularised", "full": "analytic"}
    assert fields["aero_effects"]["selection"] == list(ui.EFFECTS["aero_effects"])
    assert fields["outage"]["widget"] == "slider" and fields["outage"]["max"] == 1
    text = "cage: hex\nlayout: hexagon\nsize: 5\nfailure: true\nfail_modules: [60, 0, 5]\n"
    result = scenario_text.parse(text)
    assert result["ok"] and result["values"]["fail_modules"] == [0, 5, 60]
    written = scenario_text.write(result["values"])["yaml"]
    assert scenario_text.parse(written)["values"] == result["values"]
    layout = preview.preview(written)
    assert layout["ok"] and layout["summary"]["modules"] == 61
    assert [i for i, on in enumerate(layout["missions"][0]["mask"]) if on] == [0, 5, 60]
    assert preview.preview(text.replace("[60, 0, 5]", "[]"))["summary"]["failing"] == 0
