"""Open in Simulate: GET /api/run-scenario, and the scenario.yaml a recorded run carries."""

import pytest

from modular_uav.config import load, scenario_text
from modular_uav.viz import export
from modular_uav.viz.api import Api, ApiError


def api_for(folders):
    return Api("unused", None, folders.get)


def test_a_run_gives_its_scenario(tmp_path):
    (tmp_path / "scenario.yaml").write_text("# hi\nsize: 4\n")
    out = api_for({"a/b": tmp_path}).get("/api/run-scenario", "id=a/b")
    assert out["yaml"] == "# hi\nsize: 4\n"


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
    cfg = load(["--scenario", "scenarios/box/3x3.yaml", "--failure", "true", "--output_folder", str(tmp_path), "--seed", "5"])
    export.write_scenario(cfg, tmp_path)
    text = (tmp_path / "scenario.yaml").read_text()
    assert text.startswith("# Recorded from run") and "scenarios/box/3x3.yaml" in text.splitlines()[0] and "\nfailure: true" in text
    again, _, err = scenario_text.load_text(text)
    assert not err and again.seed == 5 and again.layout == cfg.layout and again.output_folder is None
    assert "\nfreq:" not in text and "\naero:" not in text      # automatic settings stay automatic
    (tmp_path / "scenario.yaml").write_text("size: 2\n")                 # a stale copy from an earlier run
    export.write_scenario(cfg, tmp_path)
    assert (tmp_path / "scenario.yaml").read_text().startswith("# Recorded from run")
    own = load(["--scenario", str(tmp_path / "scenario.yaml"), "--output_folder", str(tmp_path)])
    (tmp_path / "scenario.yaml").write_text("size: 2\n")                 # the Fly page's own submitted text
    export.write_scenario(own, tmp_path)
    assert (tmp_path / "scenario.yaml").read_text() == "size: 2\n"
