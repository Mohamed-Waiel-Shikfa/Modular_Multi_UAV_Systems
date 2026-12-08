"""Open in Simulate: GET /api/run-scenario, and the scenario.yaml a recorded run carries."""
import json

import pytest

from modular_uav.config import load, scenario_text
from modular_uav.viz import export
from modular_uav.viz.api import Api, ApiError


def api_for(folders):
    return Api("unused", None, folders.get)


def test_exact_yaml_when_the_run_has_one(tmp_path):
    (tmp_path / "scenario.yaml").write_text("# hi\nsize: 4\n")
    out = api_for({"a/b": tmp_path}).get("/api/run-scenario", "id=a/b")
    assert out["exact"] is True and out["yaml"] == "# hi\nsize: 4\n"


def test_old_run_is_rebuilt_from_library_file_and_recorded_fields(tmp_path):
    base = load(["--scenario", "scenarios/box/3x3.yaml"])
    man = dict(scenario="scenarios/box/3x3.yaml", fields=dict(size=base.size, freq=base.freq, seed=base.seed + 7))
    (tmp_path / "replay.json").write_text(json.dumps(man))
    out = api_for({"r": tmp_path}).get("/api/run-scenario", "id=r")
    assert out["exact"] is False and "scenarios/box/3x3.yaml" in out["source"]
    cfg, _, err = scenario_text.load_text(out["yaml"])
    assert not err and cfg.seed == base.seed + 7 and cfg.cage == base.cage and cfg.layout == base.layout


def test_unknown_and_bad_ids(tmp_path):
    api = api_for({"r": tmp_path})
    for rid, status in [("nope", 404), ("../../etc", 404), ("", 400), ("a%00b", 400)]:
        with pytest.raises(ApiError) as e:
            api.get("/api/run-scenario", "id=" + rid)
        assert e.value.status == status
    with pytest.raises(ApiError) as e:                      # known id, nothing readable inside
        api.get("/api/run-scenario", "id=r")
    assert e.value.status == 404


def test_recorder_writes_scenario_yaml_and_keeps_an_existing_one(tmp_path):
    cfg = load(["--scenario", "scenarios/box/3x3/fail.yaml", "--output_folder", str(tmp_path), "--seed", "5"])
    export.write_scenario(cfg, tmp_path)
    text = (tmp_path / "scenario.yaml").read_text()
    assert text.startswith("# Recorded from run") and "scenarios/box/3x3/fail.yaml" in text.splitlines()[0]
    again, _, err = scenario_text.load_text(text)
    assert not err and again.seed == 5 and again.layout == cfg.layout and again.output_folder == "results"
    assert "\nfreq:" not in text and "\naero:" not in text      # automatic settings stay automatic
    (tmp_path / "scenario.yaml").write_text("size: 2\n")                 # a stale copy from an earlier run
    export.write_scenario(cfg, tmp_path)
    assert (tmp_path / "scenario.yaml").read_text().startswith("# Recorded from run")
    own = load(["--scenario", str(tmp_path / "scenario.yaml"), "--output_folder", str(tmp_path)])
    (tmp_path / "scenario.yaml").write_text("size: 2\n")                 # the Simulate page's own submitted text
    export.write_scenario(own, tmp_path)
    assert (tmp_path / "scenario.yaml").read_text() == "size: 2\n"


def test_old_variant_path_rebuilds_from_the_layout_file(tmp_path):
    (tmp_path / "replay.json").write_text(json.dumps(dict(scenario="scenarios/box/3x3/fail.yaml", fields={})))
    from modular_uav.viz.api import rebuild
    out = rebuild(tmp_path)
    again, _, err = scenario_text.load_text(out["yaml"])
    assert not err and again.failure is True and "scenarios/box/3x3.yaml" in out["source"]


def test_rebuild_keeps_automatic_settings_and_drops_study_fields(tmp_path):
    fields = dict(freq=480, aero="analytic", motor_lag_comp=0.072, gate_scenarios=["x"], air_density=1.225, seed=3)
    (tmp_path / "replay.json").write_text(json.dumps(dict(scenario="scenarios/box/3x3.yaml", fields=fields)))
    from modular_uav.viz.api import rebuild
    text = rebuild(tmp_path)["yaml"]
    assert "seed: 3" in text and "air_density: 1.225" in text
    assert not any(f"\n{k}:" in text for k in ("freq", "aero", "motor_lag_comp", "gate_scenarios"))
