"""The runs behind the pages: what a run is called, how it ended, which one the story shows, and when a folder holds runs."""
import json
import re
import shlex
from datetime import datetime

import numpy as np
import pytest

from modular_uav.config import load
from modular_uav.utils import results
from modular_uav.viz import api, chosen, exposures, gallery, many, packed, story


@pytest.mark.parametrize("scenario, want", [
    ("scenarios/hex/7.yaml", ("hex", "hex/7")),
    ("scenarios/hover/box.yaml", ("hover", "hover/box")),
    ("scenarios/world/zoo.yaml", ("world", "world/zoo")),
    ("/abs/scenarios/showcase/box3x3-decentralised.yaml", ("showcase", "showcase/box3x3-decentralised")),
    ("scenarios/mine/positioning-off.yaml", ("other", "mine/positioning-off")),
    ("elsewhere/test.yaml", ("other", "test")),
    (None, ("other", "other")),
])
def test_place_of(scenario, want):
    assert gallery.place_of(scenario) == want


# ------------------------------------------------------------------ names
@pytest.mark.parametrize("argv, n, what", [
    (["--scenario", "scenarios/box/3x3.yaml"], 9, "3 × 3 square"),
    (["--scenario", "scenarios/box/3x3.yaml", "--size", "8"], 64, "8 × 8 square"),       # what flew, not its file's name
    (["--scenario", "scenarios/box/rows.yaml"], 10, "Rows of 3, 2, 2 and 3 boxes"),
    (["--scenario", "scenarios/tetra/4.yaml"], 4, "Pyramid of 4"),
    (["--scenario", "scenarios/tiling/kagome.yaml"], 13, "Kagome tiling"),
    (["--scenario", "scenarios/hover/tetra.yaml"], 1, "One tetrahedron"),
    (["--scenario", "scenarios/hover/none.yaml"], 1, "Bare drone"),
])
def test_what_flew(argv, n, what):
    assert gallery.what_flew(vars(load(argv)), n) == what


@pytest.mark.parametrize("fields, variant, did", [
    (dict(task="hover"), "base", "hovers"),
    ({}, "base", "dock, hover and land"),
    (dict(laps=1), "circle", "dock and fly 1 lap"),
    (dict(waypoints=[1, 0, 1, 1, 1, 1]), "path", "dock and fly a path of 2 points"),
    (dict(waypoints=[[1, 0, 1]] * 5), "path", "dock and fly a path of 5 points"),
    (dict(fail_modules="edge", outage=0.5, outage_t=0.5), "fail", "dock, then one side keeps 50% thrust for 0.5 s"),
    (dict(fail_modules=[0, 1, 2], outage=0, outage_t=2.0), "fail", "dock, then 3 of them stop for 2 s"),
    (dict(fail_modules=[4], outage=0, outage_t=2.0), "fail", "dock, then 1 of them stops for 2 s"),
])
def test_what_it_did(fields, variant, did):
    assert gallery.what_it_did(fields, 9, variant) == did


def test_every_structure_of_the_library_has_its_own_name():
    shapes = [s for s in api.board() if "outline" in s]
    names = [(s["what"], s["other"]) for s in shapes]
    assert len(shapes) > 20 and len(set(names)) == len(names)


def test_changed_settings_in_words():
    fields = dict(size=8, rise_t=1.0, aero_effects=["-jet"], controller="decentralised", meet_z=1.0)
    given = gallery.notes(fields, dict(size=8, rise_t=1.0, a_setting_of_long_ago=3), "cage: box\naero_effects: [-jet]\ncontroller: decentralised\nmeet_z: 1.0\n")
    assert given == ["without jet", "every module on its own", "rise time 1 s"]
    assert gallery.notes({}, dict(sensing="onboard", positioning="none", aero="none", motor_lag_comp=0.0), "") == ["without positioning", "without air", "motor lag ignored"]


@pytest.mark.parametrize("failed, logs, end", [
    ([], {}, "Held"),
    (["all modules snapped"], {}, "Never docked"),
    (["assembly hovers"], {}, "Fell after docking"),
    (["assembly hovers"], {"hover": {"err_cm": 27.4}}, "27 cm off target"),
    (["assembly hovers"], {"hover": {"err_cm": 1.2, "slot_cm": 0.7}}, "Bent out of shape"),
    (["circle flown"], {}, "Left the circle"),
    (["path flown"], {}, "Left the path"),
    (["something else"], {}, "Stopped early"),
])
def test_how_it_ended(failed, logs, end):
    summary = dict(exit_code=int(bool(failed)), checks={k: False for k in failed}, missions=[dict(log=logs)])
    assert gallery.how_it_ended(summary, "base") == end
    if not failed:
        assert gallery.how_it_ended(summary, "fail") == "Recovered"
    assert gallery.how_it_ended(None, "base") == "Not checked"


def test_a_flight_that_was_given_up_says_why_and_who_got_home():
    def summary(reason, landed, of):
        log = dict(stopped=dict(t=15.0, phase="APPROACH", reason=reason), home=dict(t=27.6, landed=landed, of=of, reason=None))
        return dict(exit_code=1, checks={"flew to the end without being stopped": False}, missions=[dict(log=log)])
    lost = summary("stuck: did not dock, and no better for 4.1 s", 14, 19)
    assert gallery.how_it_ended(lost, "base") == "Never docked, 14 of 19 home"
    assert gallery.way_home(lost) == "Given up at 15.0 s: did not dock, and no better for 4.1 s. 14 of 19 modules flew home."
    assert gallery.how_it_ended(summary("crashed: upside down", 0, 9), "fail") == "Turned over"
    assert gallery.how_it_ended(summary("model limit: a cage bent by 5.1 % of its size", 9, 9), "base") == "Cages bent too far, all home"
    assert gallery.way_home(dict(missions=[dict(log={})])) == ""


def _run(folder, n=1, scenario="scenarios/box/pair.yaml"):
    """A minimal replay (2 frames)."""
    folder.mkdir(parents=True)
    man = {"format": "modular_uav.replay/2", "scenario": scenario, "sim": "mujoco",
           "realism": "full", "n": n, "rate_hz": 30.0, "frames": 2, "duration_s": 12.0, "fields": {},
           "modules": [{"rods": [], "arm": 0.04}] * n, "layers": {}, "layers_skipped": {},
           "frame": {"floats": 1 + 7 * n, "blocks": [["t", 0, [1]], ["pose", 1, [n, 7]]]}}
    (folder / "replay.json").write_text(json.dumps(man))
    (folder / "replay.bin").write_bytes(np.zeros((2, 1 + 7 * n), "<f4").tobytes())


def test_a_run_that_broke_early_keeps_its_mission(tmp_path):
    """A failure flight that never reached its failure is still the failure flight, by the settings it was given."""
    _run(tmp_path / "x", n=2)
    (tmp_path / "x" / "scenario.yaml").write_text("# pair\nrows: [2]\nlayout: rows\nfailure: true\n")
    (e,), _ = gallery.index([tmp_path])
    assert (e["variant"], e["label"]) == ("fail", "Pair of boxes, failure")
    _run(tmp_path / "y" / "z", n=2)
    (tmp_path / "y" / "z" / "scenario.yaml").write_text("# pair\nrows: [2]\nlayout: rows\nwaypoints: [[1, 0, 1], [0, 0, 1]]\n")
    (e,), _ = gallery.index([tmp_path / "y"])
    assert (e["variant"], e["label"], e["did"]) == ("path", "Pair of boxes, path", "dock and fly a path of 2 points")


def test_run_folder_with_nested_runs_is_a_gallery(tmp_path):
    from modular_uav.tasks.replay import Served
    _run(tmp_path / "top")
    assert not Served([tmp_path / "top"]).gallery              # a plain run: the flight page
    _run(tmp_path / "top" / "inner")
    assert Served([tmp_path / "top"]).gallery                  # a run with a run inside: the list of both


def test_a_run_of_the_fly_page_says_what_flew(tmp_path):
    run = tmp_path / "20261205-010203-my-name"
    _run(run, n=4, scenario=f"{run}/scenario.yaml")
    (run / "scenario.yaml").write_text("# my name\ncage: box\nsize: 2\ncircle: true\n")
    e = gallery.index([tmp_path])[0][0]
    assert (e["group"], e["what"], e["label"], e["variant"]) == ("simulate", "2 × 2 square", "2 × 2 square", "circle")


def test_a_run_of_several_engines_finds_its_summaries(tmp_path):
    """Several engines write <run>/<sim>/replay.* and <run>/summary.<sim>.json; a run of the Fly page also <run>/scenario.yaml."""
    run = tmp_path / "20261207-101010-pair"
    for sim, code in (("pybullet", 0), ("mujoco", 1)):
        _run(run / sim, scenario=f"{run}/scenario.yaml")
        (run / f"summary.{sim}.json").write_text(json.dumps({"exit_code": code, "checks": {}}))
    (run / "scenario.yaml").write_text("# pair\nsim: [pybullet, mujoco]\n")
    by = {e["id"]: e for e in gallery.index([tmp_path])[0]}
    pb, mj = by[f"{run.name}/pybullet"], by[f"{run.name}/mujoco"]
    assert (pb["passed"], mj["passed"], pb["group"]) == (True, False, "simulate")


# ------------------------------------------------------------------ the flights that come with the simulator, and the story
NAMES = list(chosen.FLIGHTS)


@pytest.mark.parametrize("name", NAMES)
def test_every_chosen_flight_can_be_flown_again(name):
    """Its command loads, and its recording is there, answers that very question, and says nothing about the computer that flew it."""
    flight, folder = chosen.FLIGHTS[name], chosen.here(name)
    assert folder, f"python -m modular_uav.viz.chosen fly {name}"
    cfg, made = load(shlex.split(chosen.command(flight))[2:]), json.loads((folder / "summary.json").read_text())["provenance"]
    assert made["scenario"] == cfg.scenario == f"scenarios/{flight['scenario']}.yaml" and made.get("experiment") == flight.get("experiment")
    said = lambda x: {k: [results.say(w) for w in v] if isinstance(v, list) else results.say(v) for k, v in x.items() if k in results.FLIGHT_FIELDS and k != "sim"}      # noqa: E731
    assert said({k: results.plain(v) for k, v in made["overrides"].items()}) == said({k: results.plain(v) for k, v in chosen.asked(flight).items()})
    assert "commit" not in made and datetime.fromisoformat(made["finished"]).tzinfo                 # the gallery sorts them by day
    for file in folder.glob("*.json"):
        assert not re.search(r"/(home|Users|tmp)/|output_folder", file.read_text()), file


def test_the_chosen_flights_are_few_and_each_has_its_own_reason():
    assert len(NAMES) <= chosen.MOST == 24 and sorted(p.name for p in chosen.FOLDER.iterdir()) == sorted(NAMES)
    assert len({chosen.command(f) for f in chosen.FLIGHTS.values()}) == len({f["why"] for f in chosen.FLIGHTS.values()}) == len(NAMES)
    assert sum(p.stat().st_size for p in chosen.FOLDER.rglob("*") if p.is_file()) < 45e6
    entries, where = chosen.listed()
    assert sorted(e["id"] for e in entries) == sorted(f"@gallery/{n}" for n in NAMES) == sorted(where) and all(e["shipped"] and e["what"] and e["end"] for e in entries)
    assert {f["flight"] for f in story.flights()} < set(NAMES)                                       # all that the story tells of, and some that it leaves out


def test_a_packed_recording_shows_the_same_flight(tmp_path):
    """Poses to a tenth of a millimetre, and what is missing stays missing. Packed or not, a recording is read alike."""
    rng, n, frames = np.random.default_rng(0), 2, 61
    _run(tmp_path / "plain", n=n)
    man = json.loads((tmp_path / "plain" / "replay.json").read_text())
    pose = np.concatenate([np.cumsum(rng.normal(0, 0.01, (frames, n, 3)), 0), np.tile([0, 0, 0.6, 0.8], (frames, n, 1))], -1)
    weld, smoke = np.where(np.arange(frames)[:, None] < 20, np.nan, rng.normal(0.1, 0.02, (frames, 1))), np.cumsum(np.full((frames, 3, 5), 0.02), 0)
    smoke[30:, 1, 4] -= 0.5                                                                        # another tracer takes its place
    data = np.concatenate([np.arange(frames)[:, None] / 30, pose.reshape(frames, -1), weld, smoke.reshape(frames, -1)], 1).astype("<f4")
    man["frame"] = dict(dtype="<f4", floats=data.shape[1], blocks=[["t", 0, [1]], ["pose", 1, [n, 7]], ["weld", 15, [1]], ["smoke", 16, [3, 5]]])
    (tmp_path / "plain" / "replay.json").write_text(json.dumps(man))
    (tmp_path / "plain" / "replay.bin").write_bytes(data.tobytes())
    packed.pack(tmp_path / "plain", tmp_path / "small")
    (tmp_path / "small" / "replay.json").write_text(json.dumps(man))
    back = np.frombuffer(packed.content(tmp_path / "small", "replay.bin"), "<f4").reshape(data.shape)
    assert np.abs(back[:, :15] - data[:, :15]).max() < 1e-4 and np.array_equal(np.isnan(back), np.isnan(data)) and np.nanmax(np.abs(back[:, 15] - data[:, 15])) < 1e-3
    assert np.abs(back[:, 16:] - data[:, 16:]).max() < 0.05                                       # every second one is drawn between its neighbours
    assert exposures.of(tmp_path / "small")["T"] == exposures.of(tmp_path / "plain")["T"] == 2.0
    assert gallery.find_runs(tmp_path) == [tmp_path / "plain", tmp_path / "small"]


def test_many_flights_can_be_packed(tmp_path):
    folder = chosen.here("drafts")
    man, poses, measures = many.read(folder)
    assert poses.shape == (man["frames"], 64, 9, 8) and measures.shape == (4, 64, man["frames"]) and len(packed.content(folder, "flights.bin")) == poses.nbytes + 4 * measures.size
    assert np.abs(np.linalg.norm(poses[..., 3:7] / 32767, axis=-1) - 1).max() < 2e-3
    held = [f["passed"] for f in man["flights"]]
    assert held[0] and not held[-1] and man["vary"]["values"] == ["0", "0.6"]


def test_the_story_is_about_flights_that_come_with_the_simulator():
    """Every one of them is in the gallery. One whose recording is gone still has its command."""
    told = story.told({f"@gallery/{n}" for n in NAMES})
    runs = [one["run"] for c in told["chapters"] for f in c["flights"] for one in f.get("flights", [f])] + [told["opening"]["run"]]
    assert len(runs) == len(set(runs)) == len(story.flights()) and None not in runs
    assert story.told(set())["opening"] | {"run": None} == story.told(set())["opening"] and "--size 3 --seed 1" in told["opening"]["command"]


def test_moments_of_the_story_lie_within_their_flight():
    entries = chosen.listed()[0]
    for f in story.flights():
        moments = [float(t) for t in re.findall(r"\]\(([\d.]+)\)", f.get("text", ""))]
        assert not moments or max(moments) < next(e["duration_s"] for e in entries if e["id"].endswith(f"/{f['flight']}")), f["flight"]


def test_footnotes_are_numbered_as_they_are_read():
    """Every source that the story names is listed once, at the end, and none that it does not name."""
    out = story.told(set())
    texts = [out["opening"]["text"], *(t for c in out["chapters"] for t in (c["about"], *(f["text"] for f in c["flights"])))]
    numbers = [int(n) for n in re.findall(r"\[\^(\d+)\]", " ".join(texts))]
    assert list(dict.fromkeys(numbers)) == list(range(1, len(out["notes"]) + 1)) and len(out["notes"]) == len(story.SOURCES)


def test_a_recorded_world_flies_the_same_structures_again(tmp_path):
    """Its scenario.yaml says what somebody set, and nothing about cages, or that would hold for every structure in it."""
    from modular_uav.config.loader import derive
    from modular_uav.viz.export import write_scenario
    c = load(["--scenario", "scenarios/world/zoo.yaml", "--realism", "ideal", "--circle", "true"])
    write_scenario(c, tmp_path)
    again = load(["--scenario", str(tmp_path / "scenario.yaml")])
    assert "cage:" not in (tmp_path / "scenario.yaml").read_text() and again.include == c.include and again.circle and again.lap_t == c.lap_t
    assert [derive(again, x).cage for x in again.include] == [derive(c, x).cage for x in c.include] == ["box", "tetra", "triangle", "hex", "dodeca", "tiling"]
