"""Config layer: master.yaml in sync with the registry, precedence, and input checks."""
import re
from pathlib import Path

import pytest
import yaml

from modular_uav.config import experiments, load
from modular_uav.config.fields import BY_NAME, FIELDS, GROUPS, ConfigError
from modular_uav.config.loader import again
from modular_uav.config.master import PATH, SUB_PATHS, render
from modular_uav.viz import preview

ROOT = Path(__file__).resolve().parents[1]
BATCH = ["--scenario", str(ROOT / "scenarios" / "box" / "pair.yaml"), "--task", "batch"]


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


def test_short_help_fits_on_one_screen():
    from modular_uav.config import help as helpscreen
    lines = helpscreen.short().splitlines()
    assert len(lines) <= 40 and max(map(len, lines)) <= 100
    text = "\n".join(lines)
    essential = [f.name for f in FIELDS if f.level == "essential"]
    assert len(essential) <= 20 and all(f"--{n} " in text for n in essential)
    assert all(f"  {g} " in text for g in GROUPS)
    assert all(x in text for x in ("--scenario", "--help GROUP", "--help WORD", "--help all"))


def test_help_texts_are_for_readers_who_are_not_experts():
    """What a field does is in `help`; where its value comes from is in `source`, on the reference page only."""
    for f in FIELDS:
        assert f.help and not re.search(r"unverified|arXiv|derived|\b(19|20)\d\d\b", f.help), f.name
        assert len(f.help) < 330, f.name


def test_fields_a_world_shares_do_not_depend_on_the_group():
    """Each scenario of a world keeps its cages, mission and controller; the rest is one value for the simulation."""
    assert {f.group for f in FIELDS if f.per_mission} == {"assembly", "mission", "controller", "checks", "ros2"}
    assert all(f.per_mission for f in FIELDS if f.group in ("assembly", "mission", "controller", "checks", "ros2"))


@pytest.mark.parametrize("argv, expect", [
    (["-h"], "Essential settings"), (["--help", "all"], "--dw_dz_ramp"), (["--help", "battery"], "setting(s) match"),
    (["--help", "tilt"], "Also about tilt: recover_tilt_deg"),
    (["--help", "assembly"], "--fractal"), (["--help", "wind"], "--wind_mean"), (["--help", "wind_sigma"], "Details: Standard deviation of each wind component"),
    (["--help", "flow"], "Used only with aero: navier_stokes."), (["--help", "nothing_like_this"], "No setting matches")])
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
    with pytest.raises(SystemExit, match=r"unknown field\(s\) meetz \(did you mean meet_z\?\)"):
        load(["--scenario", str(f)])
    with pytest.raises(SystemExit, match=r"unknown flag\(s\) realisme \(did you mean realism\?\), xqzw$"):
        load(["--realisme", "full", "--xqzw=3", "--size", "3"])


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
    ("full", ("analytic", "elastic", "crazyflie", "onboard", "ou")),
])
def test_model_presets_and_overrides(preset, expected):
    from modular_uav.config.fields import MODEL_DEFAULTS
    from modular_uav.config.loader import load
    from modular_uav.config.resolve import needs_substeps

    cfg = load(["--realism", preset])
    assert tuple(getattr(cfg, axis) for axis in MODEL_DEFAULTS) == expected
    assert needs_substeps(cfg) == (preset == "full")
    mixed = load(["--realism", preset, "--aero", "navier_stokes", "--structure", "elastic",
                  "--actuators", "crazyflie", "--sensing", "truth", "--wind", "mean"])
    assert (mixed.aero, mixed.structure, mixed.sensing, mixed.wind) == ("navier_stokes", "elastic", "truth", "mean")
    assert needs_substeps(mixed)


@pytest.mark.parametrize("scenario, structure", [
    ("box/3x3", "elastic"), ("dodeca/quad", "elastic"), ("hover/none", "elastic"),
    ("dodeca/hexa6dof", "compliant"), ("tiling/snub", "compliant"), ("world/zoo", "compliant")])
def test_full_realism_bends_the_cages_that_have_a_design(scenario, structure):
    from modular_uav.config.loader import load

    cfg = load(["--scenario", str(ROOT / f"scenarios/{scenario}.yaml")])
    assert (cfg.structure, cfg.assembly_rate) == (structure, "whole")
    assert cfg.yaw_rolloff_hz == (2.0 if structure == "elastic" else 0.0)


@pytest.mark.parametrize("field", ["actuator_effects", "aero_effects", "sensor_effects"])
def test_effect_selection(field):
    from modular_uav.config.fields import EFFECTS
    from modular_uav.config.loader import load
    from modular_uav.config.resolve import effects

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


def test_kagome_stages_wide_enough_for_its_triangles():
    """The 37 g triangles start between 1.3 kg hexagons; at stage_gap 0.05 the hexagons' wash pinned them to the floor."""
    assert load(["--scenario", f"{ROOT}/scenarios/tiling/kagome.yaml"]).stage_gap >= 0.1


def test_one_or_several_engines(tmp_path):
    """sim is one word or a list, on the command line and in a file."""
    pair = ["--scenario", "scenarios/box/pair.yaml"]
    assert load(pair).sim == "mujoco" and load([*pair, "--sim", "pybullet"]).sim == "pybullet"
    assert load([*pair, "--sim", "isaac", "mujoco"]).sim == ["isaac", "mujoco"]
    assert load([*pair, "--sim", "mujoco", "mujoco"]).sim == "mujoco"
    (tmp_path / "a.yaml").write_text("sim: [mujoco, isaac]\n")
    assert load(["--scenario", str(tmp_path / "a.yaml")]).sim == ["mujoco", "isaac"]
    for word in ("gazebo", "both"):
        with pytest.raises(SystemExit):
            load([*pair, "--sim", word])
    from modular_uav.config import scenario_text
    assert scenario_text.write({"sim": ["mujoco"]})["yaml"] == "" and scenario_text.write({"sim": "pybullet"})["yaml"] == "sim: pybullet\n"
    assert scenario_text.write({"sim": ["mujoco", "pybullet"]})["yaml"] == "sim: [mujoco, pybullet]\n"
    assert "at least one" in scenario_text.write({"sim": []})["errors"]["sim"]


# ------------------------------------------------------------------ experiments: any drone, any structure
STRUCTURES = {"box": "box/pair", "tetra": "tetra/4", "tiling": "tiling/snub"}


@pytest.mark.parametrize("structure", STRUCTURES)
@pytest.mark.parametrize("entry", [e for e in experiments.catalog() if not e["own"]], ids=lambda e: e["key"])
def test_every_experiment_flies_with_any_structure(entry, structure):
    """With a pair of boxes, a pyramid and a tiling: its values arrive, the structure stays, and the plan builds. Or it says for which cages it is."""
    argv = ["--scenario", f"scenarios/{STRUCTURES[structure]}.yaml", "--experiment", entry["key"]]
    if entry["only_for"] and structure not in entry["only_for"]:
        with pytest.raises(SystemExit, match=f"experiment {entry['key']} is only for .*, not for {structure}"):
            load(argv)
        return
    c = load(argv)
    assert all(getattr(c, k) == v for k, v in entry["values"].items())
    assert entry["brings_structure"] == bool(c.include) and (c.include or c.cage == structure)
    assert preview.build(c)[2]["planned_s"] > 1


def test_the_catalogue_reads_like_a_menu():
    menu = [e for e in experiments.catalog() if not e["own"]]
    assert [e["key"] for e in menu] == experiments.names() and len(menu) == 16
    assert list(dict.fromkeys(e["group"] for e in menu)) == ["Fly it", "Change one thing", "Something else"]
    for e in menu:
        assert set(e) == {"key", "title", "about", "group", "own", "values", "brings_structure", "only_for"}
        assert 2 <= len(e["title"].split()) <= 6 and e["about"].endswith((".", "?")) and len(e["about"]) < 200, e["key"]
    assert menu[0]["values"] == {} and next(e for e in menu if e["key"] == "without-air")["values"] == {"aero": "none"}


def test_an_experiment_stands_between_the_scenario_and_the_flags(tmp_path):
    (tmp_path / "s.yaml").write_text("cage: hex\nlayout: hexagon\nlaps: 3\nradius: 2\nlap_t: 20\n")
    (tmp_path / "e.yaml").write_text("# Wide circle: How far does it drift?\ncircle: true\nradius: 1.5\nlap_t: 12\n")
    c = load(["--scenario", str(tmp_path / "s.yaml"), "--experiment", str(tmp_path / "e.yaml"), "--lap_t", "15"])
    assert (c.cage, c.circle, c.laps, c.radius, c.lap_t) == ("hex", True, 3, 1.5, 15)
    assert [c._source[k] for k in ("laps", "radius", "lap_t")] == ["scenario", "experiment", "cli"]


def test_an_experiment_with_structures_of_its_own_leaves_the_chosen_one_out():
    """The cage and the failing modules of the scenario would otherwise go to every structure that it brings."""
    from modular_uav.config.loader import derive
    c = load(["--scenario", "scenarios/tetra/4.yaml", "--experiment", "several-structures", "--seed", "3"])
    each = [derive(c, f) for f in c.include]
    assert [d.cage for d in each] == ["box", "tetra", "triangle", "hex", "dodeca"] and all(d.circle and d.seed == 3 for d in each)


@pytest.mark.parametrize("text, wrong", [
    ("cage: hex\naero: none\n", "sets cage"), ("drone: crazyflie_brushless\nsize: 4\n", "sets drone, size"), ("drone_mass: 0.05\n", "sets drone_mass"),
    ("experiment: circle\n", "sets experiment"), ("aeros: none\n", "unknown field")])
def test_an_experiment_does_not_choose_what_flies(text, wrong, tmp_path):
    (tmp_path / "e.yaml").write_text("# Mine: Why?\n" + text)
    with pytest.raises(SystemExit, match=wrong) as said:
        load(["--experiment", str(tmp_path / "e.yaml")])
    assert "\n" not in said.value.code


def test_an_experiment_that_is_not_there_says_which_are():
    with pytest.raises(SystemExit, match="no experiment without-aire.*did you mean without-air"):
        load(["--experiment", "without-aire"])


def test_experiments_of_your_own(tmp_path, monkeypatch):
    monkeypatch.setattr(experiments, "OWN", tmp_path / "my_experiments")
    values = dict(circle=False, waypoints=[1, 0, 1], jet_gain=0.5)                                       # false is kept: a scenario may say true
    path = experiments.write("../../Less Jet: 50 %!", "Less jet: half", "Is half of the jet\nstill too much?", values)
    assert path == tmp_path / "my_experiments" / "less-jet-50.yaml" and experiments.own() == ["less-jet-50"]
    mine = experiments.catalog()[-1]
    assert mine == dict(key="less-jet-50", title="Less jet, half", about="Is half of the jet still too much?", group="Your own", own=True,
                        values=values, brings_structure=False, only_for=None)
    assert load(["--experiment", "less-jet-50"]).jet_gain == 0.5
    with pytest.raises(ConfigError, match="is there already"):
        experiments.write("less jet 50", "Again", "", {})
    experiments.write("less jet 50", "Again", "Now?", {}, force=True)
    assert experiments.catalog()[-1]["title"] == "Again"
    for name, values, wrong in (("without air", {}, "comes with the simulator"), ("x", dict(cage="hex"), "sets cage"),
                                ("x", dict(jet_gain="much"), "not a valid"), ("x", dict(jet=1), "unknown field"), ("!", {}, "needs a name")):
        with pytest.raises(ConfigError, match=wrong):
            experiments.write(name, "T", "A", values, force=True)
    assert experiments.own() == ["less-jet-50"]
    (tmp_path / "my_experiments" / "broken.yaml").write_text("cage: hex\n")
    assert [e["key"] for e in experiments.catalog() if e["own"]] == ["less-jet-50"]                      # a broken one is left off the menu


def test_what_differs_between_the_flights_of_a_batch():
    """Two numbers are the ends of a way, more or words are taken one by one, each in as many flights and with the same seeds."""
    from modular_uav.config import vary

    def flights(name, values, n=4, *more):
        return vary.flights(load([*BATCH, "--batch_flights", str(n), "--batch_vary", name, "--batch_values", *values, *more]))
    assert flights("wind_sigma", ["0", "0.6"]) == [(0, {"wind_sigma": 0.0}), (1, {"wind_sigma": 0.2}), (2, {"wind_sigma": 0.4}), (3, {"wind_sigma": 0.6})]
    assert [s for s, _ in flights("wind_sigma", ["0", "0.6"], 4, "--batch_chance", "false", "--seed", "7")] == [7] * 4
    assert flights("controller", ["distributed", "decentralised"]) == [(s, {"controller": c}) for c in ("distributed", "decentralised") for s in (0, 1)]
    assert [c["wind_sigma"] for _, c in flights("wind_sigma", ["0.1", "0.2", "0.4"], 3)] == [0.1, 0.2, 0.4]
    assert flights("wind_mean", ["0", "0", "0", "-1", "0", "0"], 2) == [(0, {"wind_mean": [0.0] * 3}), (1, {"wind_mean": [-1.0, 0.0, 0.0]})]
    assert [c["battery_cells"] for _, c in flights("battery_cells", ["1", "2"])] == [1, 1, 2, 2]
    assert vary.flights(load([*BATCH, "--batch_flights", "2", "--seed", "3"])) == [(3, {}), (4, {})]
    changed = again(load(BATCH), {"realism": "ideal"})                                               # what follows from a setting follows it
    assert (load(BATCH).aero, changed.aero, changed.structure) == ("analytic", "regularised", "rigid")


@pytest.mark.parametrize("more, why", [
    (["--batch_vary", "size", "--batch_values", "2", "3"], "cannot change from flight to flight"), (["--batch_vary", "wind_sigma"], "two values"),
    (["--batch_vary", "wind_mean", "--batch_values", "0", "1"], "each with 3 numbers"), (["--batch_values", "0", "1"], "batch_vary has to say which"),
    (["--batch_chance", "false"], "makes every flight the same"), (["--batch_vary", "controller", "--batch_values", "distributed", "somebody"], "choose from"),
    (["--batch_vary", "controller", "--batch_values", "distributed", "decentralised", "--batch_chance", "false"], "batch_flights: 2"),
    (["--batch_vary", "drone_mass", "--batch_values", "0.03", "0.2"], "at 0.2 kg: the drone cannot lift itself")])
def test_what_cannot_differ_is_refused_in_one_sentence(more, why, capsys):
    with pytest.raises(SystemExit) as e:
        load([*BATCH, *more])
    assert why in str(e.value) and "\n" not in str(e.value)


def test_the_ready_questions_can_be_asked():
    from modular_uav.config import vary
    for q in vary.QUESTIONS:
        f = BY_NAME[q["name"]]
        ends = q.get("words") or q.get("values") or [k * f.default for k in q["times"]]
        assert len(vary.flights(load([*BATCH, "--batch_flights", "6", "--batch_vary", q["name"], "--batch_values", *map(str, ends)]))) == 6 and q["ask"].endswith("?")
