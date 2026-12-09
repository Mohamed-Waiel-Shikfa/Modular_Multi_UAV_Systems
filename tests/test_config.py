"""Config layer: master.yaml in sync with the registry, precedence, and input checks."""
from pathlib import Path

import pytest
import yaml

from modular_uav.config import load
from modular_uav.config.fields import FIELDS
from modular_uav.config.master import PATH, SUB_PATHS, render

ROOT = Path(__file__).resolve().parents[1]


def test_master_yaml_matches_registry():
    assert PATH.read_text() == render(), "run: python -m modular_uav.config.master"
    data = yaml.safe_load(PATH.read_text())
    assert list(data) == [f.name for f in FIELDS]
    assert all(data[f.name] == f.default for f in FIELDS)


@pytest.mark.parametrize("cage", sorted(SUB_PATHS))
def test_sub_master_yaml_matches_registry(cage):
    path = SUB_PATHS[cage]
    assert path.read_text() == render(cage), "run: python -m modular_uav.config.master"
    c = load(["--scenario", str(path)])
    assert c.cage == cage and all(f.name in yaml.safe_load(path.read_text()) for f in FIELDS
                                  if f.cages and cage in f.cages)


@pytest.mark.parametrize("path", sorted((ROOT / "scenarios").rglob("*.yaml")), ids=lambda p: str(p.relative_to(ROOT)))
def test_every_scenario_loads_and_has_a_header(path):
    assert path.read_text().startswith("#"), "every YAML starts with a short explainer"
    from modular_uav.config.fields import BY_NAME
    data = yaml.safe_load(path.read_text()) or {}
    if data.get("tilt") == "alternate" and data.get("controller", BY_NAME["controller"].default) != "centralised":
        with pytest.raises(SystemExit, match="upright rotor axes"):
            load(["--scenario", str(path)])
        return
    load(["--scenario", str(path)])


def test_precedence_cli_over_yaml_over_default(tmp_path):
    f = tmp_path / "s.yaml"
    f.write_text("meet_z: 1.5\nradius: 2.0\n")
    c = load(["--scenario", str(f), "--meet_z", "2.5"])
    assert (c.meet_z, c.radius, c.laps) == (2.5, 2.0, 2.0)
    assert (c._source["meet_z"], c._source["radius"], c._source["laps"]) == ("cli", "scenario", "default")


def test_bools_lists_and_nulls():
    c = load(["--gui", "--circle", "false", "--box_size", "0.13", "0.13", "0.06", "--z0", "null"])
    assert c.gui is True and c.circle is False and c.box_size == [0.13, 0.13, 0.06] and c.z0 is None
    c = load(["--plume", "--gui"])
    assert c.plume == "air"                      # bare --plume: the new air overlay


@pytest.mark.parametrize("argv", [["--sim", "gazebo"], ["--size", "2.5"], ["--layout", "pyramid"],
                                  ["--plume", "all"], ["--outage", "1.5"], ["--meet_z", "null"],
                                  ["--cage", "hex", "--layout", "pyramid"],
                                  ["--cage", "box", "--tilt", "alternate"], ["--rows", "2", "0"]])
def test_bad_input_exits(argv):
    with pytest.raises(SystemExit):
        load(argv)


def test_fields_html_matches_registry():
    from modular_uav.config import help as helpscreen
    assert helpscreen.HTML_PATH.read_text() == helpscreen.html(), "run: python -m modular_uav.config.master"


@pytest.mark.parametrize("argv, expect", [(["-h"], "Common"), (["--help", "all"], "--dw_dz_ramp"),
                                          (["--help", "tilt"], "field(s) match"), (["--help", "layout"], "--fractal")])
def test_help_screens(argv, expect, capsys):
    with pytest.raises(SystemExit) as e:
        load(argv)
    assert e.value.code == 0 and expect in capsys.readouterr().out


def test_lists_take_commas_or_spaces():
    """`--rows 2,1,2`, `--rows "2, 1, 2"` and `--rows 2 1 2` are the same list."""
    for argv in (["--rows", "2,1,2"], ["--rows", "2, 1, 2"], ["--rows", "2", "1", "2"], ["--rows", "2,1", "2"]):
        assert load(argv).rows == [2, 1, 2]


def test_unknown_yaml_key_exits(tmp_path):
    f = tmp_path / "s.yaml"
    f.write_text("meetz: 1.5\n")
    with pytest.raises(SystemExit):
        load(["--scenario", str(f)])


def test_legacy_variant_paths_map_to_the_layout_file(capsys, monkeypatch):
    from modular_uav.config.loader import dump, legacy_scenario
    monkeypatch.chdir(ROOT)
    assert legacy_scenario("scenarios/box/3x3/fail.yaml") == ("scenarios/box/3x3.yaml", {"failure": True})
    assert legacy_scenario("scenarios/tiling/kagome/circle.yaml") == ("scenarios/tiling/kagome.yaml", {"circle": True})
    assert legacy_scenario(f"{ROOT}/scenarios/hex/7/base.yaml") == (f"{ROOT}/scenarios/hex/7.yaml", {})
    for none in ("scenarios/box/3x3.yaml", "scenarios/box/nothing/fail.yaml", "scenarios/hover/box/fail.yaml",
                 "scenarios/box/3x3/other.yaml", "scenarios/world/zoo.yaml"):
        assert legacy_scenario(none) is None, none
    old = load(["--scenario", "scenarios/box/3x3/fail.yaml"])
    new = load(["--scenario", "scenarios/box/3x3.yaml", "--failure", "true"])
    assert vars(old).keys() == vars(new).keys() and dump(old) == dump(new)
    assert "scenarios/box/3x3/fail.yaml is now scenarios/box/3x3.yaml with failure: true" in capsys.readouterr().err
    assert load(["--scenario", "scenarios/box/3x3/circle.yaml"]).circle is True
    assert load(["--scenario", "scenarios/box/3x3/base.yaml"]).circle is False


def test_layout_files_default_to_the_plain_mission(monkeypatch):
    monkeypatch.chdir(ROOT)
    c = load(["--scenario", "scenarios/box/pair.yaml"])
    assert (c.circle, c.failure, c.fail_modules) == (False, False, [1])


def test_included_scenarios_take_world_fields_from_the_includer(tmp_path):
    from modular_uav.config.loader import derive
    world = tmp_path / "w.yaml"
    world.write_text(f"include: [{ROOT}/scenarios/hex/7.yaml]\ncircle: true\nsim: mujoco\n")
    c = load(["--scenario", str(world), "--freq", "480"])
    d = derive(c, c.include[0])
    assert (d.cage, d.layout, d.circle, d.sim, d.freq, d.include) == ("hex", "hexagon", True, "mujoco", 480, [])


@pytest.mark.parametrize("preset, expected", [
    ("ideal", ("regularised", "rigid", "ideal", "truth", "off")),
    ("full", ("analytic", "compliant", "crazyflie", "onboard", "ou")),
])
def test_model_presets_and_overrides(preset, expected):
    from modular_uav.config.fields import MODEL_DEFAULTS
    from modular_uav.config.loader import load, needs_substeps

    cfg = load(["--realism", preset])
    assert tuple(getattr(cfg, axis) for axis in MODEL_DEFAULTS) == expected
    assert needs_substeps(cfg) == (preset == "full")
    mixed = load(["--realism", preset, "--aero", "navier_stokes", "--structure", "elastic",
                  "--actuators", "crazyflie", "--sensing", "truth", "--wind", "mean"])
    assert (mixed.aero, mixed.structure, mixed.sensing, mixed.wind) == ("navier_stokes", "elastic", "truth", "mean")
    assert needs_substeps(mixed)


@pytest.mark.parametrize("field", ["actuator_effects", "aero_effects", "sensor_effects"])
def test_effect_selection(field):
    from modular_uav.config.fields import EFFECTS
    from modular_uav.config.loader import load, effects

    first, second = EFFECTS[field][:2]
    assert effects(load(["--" + field, "all"]), field) == set(EFFECTS[field])
    assert effects(load(["--" + field, "none"]), field) == set()
    assert effects(load(["--" + field, first, second]), field) == {first, second}
    assert effects(load(["--" + field, "-" + first, "-" + second]), field) == set(EFFECTS[field]) - {first, second}
    for invalid in ([], ["none", first], [first, "-" + second], ["unknown"]):
        with pytest.raises(SystemExit):
            load(["--" + field, ",".join(invalid)])


def test_fail_modules_comma_list_on_the_command_line():
    assert load(["--scenario", "scenarios/box/3x3.yaml", "--failure", "true", "--fail_modules", "0,3,6"]).fail_modules == [0, 3, 6]
    assert load(["--scenario", "scenarios/box/3x3.yaml", "--fail_modules", "0", "3"]).fail_modules == [0, 3]


def test_old_variant_paths_in_gate_and_benchmark_names():
    from modular_uav.benchmarks.runner import _case
    from modular_uav.tasks import gate
    assert [r[2] for r in gate.legacy_runs(["scenarios/box/3x3/fail.yaml"])] == ["box_3x3_fail"]
    assert gate.legacy_runs(["scenarios/box/3x3.yaml"]) == []             # a real file is not a legacy path
    assert _case("scenarios/box/3x3/circle.yaml") == "3x3-circle-box" and _case("scenarios/tetra/4.yaml") == "4-base-tetra"


def test_kagome_stages_wide_enough_for_its_triangles():
    """The 33 g triangles start between 1.2 kg hexagons; at stage_gap 0.05 the hexagons' wash pinned them to the floor."""
    assert load(["--scenario", f"{ROOT}/scenarios/tiling/kagome.yaml"]).stage_gap >= 0.1
