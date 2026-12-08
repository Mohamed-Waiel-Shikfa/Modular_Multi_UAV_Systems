"""Simulate page backend: field catalog, YAML round trip, preview of every scenario, API checks, one real job."""
import json
import time
import urllib.error
import urllib.request
from collections import Counter
from pathlib import Path

import numpy as np
import pytest

from modular_uav.config import load, scenario_text, ui
from modular_uav.config.fields import BY_NAME, FIELDS
from modular_uav.dock import tilings
from modular_uav.viz import preview

ROOT = Path(__file__).resolve().parents[1]
LIBRARY = sorted((ROOT / "scenarios").rglob("*.yaml"))


# ------------------------------------------------------------------ catalog
def test_catalog_places_or_hides_every_field():
    placed = ui.placed()
    dups = [n for n, k in Counter(placed).items() if k > 1]
    assert not dups, f"placed twice: {dups}"
    assert set(placed) <= set(BY_NAME), set(placed) - set(BY_NAME)
    lost = [f.name for f in FIELDS if f.name not in placed and not ui.hidden_reason(f.name)]
    assert not lost, f"add these fields to a section of config/ui.py or to HIDDEN (with the reason): {lost}"
    both = [n for n in placed if ui.hidden_reason(n)]
    assert not both, f"placed and hidden: {both}"


def _rule_fields(rule):
    if "all" in rule or "any" in rule:
        return [f for r in rule.get("all", []) + rule.get("any", []) for f in _rule_fields(r)]
    return [rule["field"]]


def test_catalog_rules_name_real_fields_and_json():
    cat = ui.fields_payload()
    json.dumps(cat)
    rules = list(cat["ui"]["show"].values()) + [s["show"] for s in ui.SECTIONS if s["show"]] + \
        [b["show"] for s in ui.SECTIONS for b in s["subs"] if b["show"]]
    assert all(f in BY_NAME for r in rules for f in _rule_fields(r))
    units = {f["name"]: f["unit"] for f in cat["fields"]}
    assert (units["meet_z"], units["rise_t"], units["freq"], units["check_hover_cm"], units["max_tilt_deg"]) == \
        ("m", "s", "Hz", "cm", "deg")


def test_model_sections_start_collapsed_and_carry_equations():
    cat = ui.fields_payload()["ui"]
    json.dumps(cat)
    assert [s["id"] for s in cat["sections"] if s["open"] and s["tier"] != 1] == []
    by_id = {s["id"]: s for s in cat["sections"]}
    for sid in ("aerodynamics", "wind", "actuators", "structure", "sensing", "controller"):
        eqs = by_id[sid]["equations"]
        assert eqs, sid
        for e in eqs:
            assert e["tex"].strip() and e["note"].strip() and e["fields"], (sid, e)
            rules = [e["show"]] if e["show"] else []
            assert all(f in BY_NAME for r in rules for f in _rule_fields(r))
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


def test_parse_errors_are_the_loaders():
    assert "not a valid float" in scenario_text.parse("meet_z: abc")["error"]
    assert "unknown field(s) foo" in scenario_text.parse("foo: 1")["error"]
    assert "does not fit cage hex" in scenario_text.parse("cage: hex\nlayout: pyramid")["error"]
    assert scenario_text.parse("rows: [2")["error"].startswith("YAML line")
    out = scenario_text.write({"meet_z": "1.5", "laps": "x", "task": "dock"}, "title")
    assert out["yaml"] == "# title\n\nmeet_z: 1.5\n" and "laps" in out["errors"]


# ------------------------------------------------------------------ preview
def test_fast_tiling_patch_matches_the_original():
    for name in tilings.NAMES:
        for reach in (2, 3) if name not in ("4.6.12", "3.4.6.4") else (2,):
            a, b = preview._slow_patch(name, reach), preview.fast_patch(name, reach)
            assert len(a) == len(b) and all(x.n == y.n and np.array_equal(x.centre, y.centre) and x.angle == y.angle
                                            for x, y in zip(a, b)), (name, reach)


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


def test_api_post_checks_origin_and_type(server):
    srv, url, _ = server
    port = srv.server_address[1]
    body = {"yaml": "meet_z: 1.2\n"}
    assert call(url + "api/parse", body, {"Origin": "https://evil.example"})[0] == 403
    assert call(url + "api/parse", body, {"Origin": f"http://127.0.0.1:{port + 1}"})[0] == 403
    assert call(url + "api/run", body, {"Content-Type": "text/plain"})[0] == 415
    code, out = call(url + "api/parse", body, {"Origin": f"http://localhost:{port}"})
    assert code == 200 and out["ok"] and out["values"] == {"meet_z": 1.2}
    assert call(url + "api/parse", body)[1]["ok"]                       # no Origin (curl, tests): allowed
    assert call(url + "api/run", {"yaml": "task: report\n"})[0] == 400  # studies are not run from the page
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
    long = call(url + "api/run", {"yaml": "realism: ideal\n", "name": "to cancel"})[1]["job"]
    code, out = call(url + f"api/jobs/{long['id']}/cancel", {})
    assert code == 200 and out["job"]["status"] == "cancelled"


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
