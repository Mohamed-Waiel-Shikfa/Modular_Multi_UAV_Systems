"""Saved results: where they go, and whether they still hold (utils/results.py)."""
import json
import shutil
import sys
from pathlib import Path

import pytest

from modular_uav.config import load
from modular_uav.evidence.ensemble import run_many
from modular_uav.tasks import run
from modular_uav.utils import results
from modular_uav.viz.api import Api
from modular_uav.viz.match import Matcher

PAIR = ["--scenario", "scenarios/box/pair.yaml", "--sim", "mujoco"]


# ------------------------------------------------------------------ one folder per question
@pytest.mark.parametrize("argv,folder", [
    (PAIR, "box-pair/mujoco-full"),
    ([*PAIR, "--realism", "ideal", "--failure", "true"], "box-pair/mujoco-ideal-failure"),
    ([*PAIR, "--circle", "true", "--seed", "3"], "box-pair/mujoco-full-circle-seed3"),
    ([*PAIR, "--waypoints", "1,0,1"], "box-pair/mujoco-full-path-waypoints-1-0-1"),
    ([*PAIR, "--gui", "true", "--layers", "none"], "box-pair/mujoco-full"),         # shown or saved, not flown
    (["--scenario", "scenarios/box/3x3.yaml", "--size", "8"], "box-3x3/mujoco-full-size-8"),        # what was changed, in words
    (["--cage", "hex", "--layout", "hexagon", "--sim", "pybullet"], "hex-hexagon/pybullet-full"),
    (["--cage", "hex", "--layout", "hexagon"], "hex-hexagon/mujoco-full"),
])
def test_folder_names_the_question(argv, folder):
    assert results.folder_for(load(argv)) == Path("results/runs") / folder


def test_other_settings_get_their_own_folder():
    a, b, c = (results.folder_for(load([*PAIR, *x])).name for x in ([], ["--meet_z", "1.2"], ["--meet_z", "1.3"]))
    assert len({a, b, c}) == 3 and b.startswith("mujoco-full-")


def test_a_run_with_an_experiment_is_the_question_it_asks():
    """Its folder says which experiment, its command repeats it, and the same settings by hand are the same question."""
    c, hand = load([*PAIR, "--experiment", "without-air", "--seed", "2"]), load([*PAIR, "--aero", "none", "--seed", "2"])
    assert results.folder_for(c).as_posix() == "results/runs/box-pair/mujoco-full-without-air-seed2"
    assert results.settings_key(c) == results.settings_key(hand) and results.changed_settings(c, hand) == []
    made = results.stamp(c)
    assert results.command(made) == "python simulate.py --scenario scenarios/box/pair.yaml --experiment without-air --sim mujoco --seed 2"
    assert results.settings_key(results._asked_again(made)) == results.settings_key(c)
    names = {results.folder_for(load([*PAIR, "--experiment", "without-air", *x])).name for x in ([], ["--circle", "true"], ["--meet_z", "1.2"], ["--failure", "true"])}
    assert len(names) == 4
    assert results.command(dict(scenario=None, overrides={})) == "python simulate.py"                    # a run from before there were experiments


# ------------------------------------------------------------------ does the code list cover the code that runs?
CASES = {
    "ideal": ["--realism", "ideal"],
    "full": [],
    "stock hover": ["--task", "hover", "--realism", "ideal"],
    "distributed": ["--realism", "ideal", "--controller", "distributed"],
    "elastic": ["--structure", "elastic"],
    "flow": ["--realism", "ideal", "--aero", "navier_stokes"],
    "wind": ["--realism", "ideal", "--wind", "dryden"],
}
# Run during a flight but cannot change it: they build the settings (kept in the key as values), or only record.
NOT_PHYSICS = ("config/", "viz/", "utils/results.py", "utils/flight_log.py", "utils/run_summary.py", "tasks/__init__.py")


@pytest.mark.parametrize("engine", ["mujoco", "pybullet"])
@pytest.mark.parametrize("case", CASES)
def test_key_covers_the_code_a_flight_runs(case, engine, tmp_path):
    """Watch every function a short flight calls. A file missing from code_files would leave results "current"
    after a change to it."""
    cfg = load(["--cage", "box", "--layout", "rows", "--rows", "2", *CASES[case], "--sim", engine, "--max_t", "0.1",
                "--hover_duration", "0.1", "--layers", "none", "--output_folder", str(tmp_path)])
    run(cfg)                                              # so that the watched run imports nothing
    seen, package = set(), str(results.PACKAGE)

    def watch(frame, event, arg):
        name = frame.f_code.co_filename
        if event == "call" and name.startswith(package):
            seen.add(Path(name).relative_to(package).as_posix())
    sys.setprofile(watch)
    try:
        run(cfg)
    finally:
        sys.setprofile(None)
    ran = {f for f in seen if not f.startswith(NOT_PHYSICS) and not f.endswith("__init__.py")}
    assert {"sims/base.py", f"sims/{engine}_sim.py"} <= ran
    assert ran <= set(results.code_files(cfg)), sorted(ran - set(results.code_files(cfg)))


def test_flights_depend_only_on_what_they_switch_on():
    ideal, full = (set(results.code_files(load([*PAIR, "--realism", r]))) for r in ("ideal", "full"))
    assert ideal == full and "batch/air.py" in ideal                       # one program computes the physics, whatever is on
    assert ideal == set(results.code_files(load([*PAIR, "--task", "batch"])))
    assert not any(f.startswith("physics/cfd/") or f == "sims/pybullet_sim.py" for f in ideal)
    assert "physics/cfd/flow.py" in results.code_files(load([*PAIR, "--aero", "navier_stokes"]))


def test_comments_do_not_count_and_code_does(tmp_path, monkeypatch):
    monkeypatch.setattr(results, "PACKAGE", tmp_path)
    f = tmp_path / "a.py"

    def digest(text, t=[0]):
        f.write_text(text)
        t[0] += 1
        return results._hash(f, t[0])
    a = digest('"""Doc."""\ndef g(x):\n    return x + 1\n')
    assert a == digest('"""Other."""\n# note\ndef g( x ):\n\n    return (x + 1)\n')
    assert a != digest('"""Doc."""\ndef g(x):\n    return x + 2\n')


# ------------------------------------------------------------------ current, stale, reused
@pytest.fixture(scope="module")
def flown(tmp_path_factory):
    out = tmp_path_factory.mktemp("flown") / "run"
    run(load([*PAIR, "--realism", "ideal", "--layers", "core", "--output_folder", str(out)]))
    return out


@pytest.fixture
def saved(flown, tmp_path):
    return shutil.copytree(flown, tmp_path / "run")


def edit(folder, change):
    path = folder / "summary.json"
    s = json.loads(path.read_text())
    change(s["provenance"])
    path.write_text(json.dumps(s))


def test_status_and_its_reasons(saved):
    assert results.status(saved) == ("current", [])
    assert results.status(saved, load([*PAIR, "--realism", "ideal", "--meet_z", "1.2"]))[1] == ["meet_z: 1.0 -> 1.2"]
    edit(saved, lambda p: p["code"].update({"control/geometric.py": "old"}))
    assert results.status(saved) == ("stale", ["control/geometric.py changed"])
    edit(saved, lambda p: p["packages"].update(mujoco="3.0.0"))
    assert any(r.startswith("mujoco 3.0.0 ->") for r in results.status(saved)[1])
    (saved / "summary.json").unlink()
    assert results.status(saved)[0] == "unknown"


def test_a_saved_run_with_an_experiment_holds_until_the_experiment_changes(saved, tmp_path):
    (tmp_path / "e.yaml").write_text("# Ideal: Does it hold?\nrealism: ideal\n")
    edit(saved, lambda p: p.update(experiment=str(tmp_path / "e.yaml"), overrides={"sim": "mujoco"}))
    assert results.status(saved) == ("current", [])
    (tmp_path / "e.yaml").write_text("# Ideal: Does it hold?\nrealism: ideal\nmeet_z: 1.2\n")
    assert results.status(saved) == ("stale", ["meet_z: 1.0 -> 1.2"])
    (tmp_path / "e.yaml").unlink()
    assert results.status(saved) == ("stale", ["its scenario or settings no longer load"])


def test_what_the_pages_say_to_repeat_a_run(saved):
    """The command names the library scenario while it still asks the same question, else the settings file to save first."""
    repeat = lambda: Api("unused", None, {"runs/box-pair/x": saved}.get).get("/api/run-scenario", "id=runs/box-pair/x")
    out = repeat()
    assert out["command"] == "python simulate.py --scenario scenarios/box/pair.yaml --sim mujoco --realism ideal"
    assert (out["label"], out["state"], out["passed"], out["needs_file"], out["file"]) == ("Pair of boxes", "current", True, False, "box-pair-x.yaml")
    edit(saved, lambda p: p["code"].update({"sims/base.py": "old"}))
    out = repeat()
    assert out["state"] == "stale" and out["reasons"] == ["sims/base.py changed"] and not out["needs_file"]
    edit(saved, lambda p: p["settings"].update(meet_z=1.5))                 # scenarios/box/pair.yaml has changed since
    out = repeat()
    assert out["needs_file"] and out["command"] == "python simulate.py --scenario box-pair-x.yaml"
    assert "realism: ideal" in out["yaml"]
    (saved / "summary.json").unlink()                                       # an old recording
    out = repeat()
    assert out["state"] == "unknown" and out["passed"] is None and out["needs_file"]


def test_command_line_of_saved_settings():
    made = dict(scenario="scenarios/box/3x3.yaml", overrides=dict(size=8.0, failure=True, fail_modules=[], wind_mean=[0.5, 0.0, 0.0], seed=None))
    words = results.command(made).split()
    assert words[4:] == ["--size", "8", "--failure", "true", "--fail_modules", "'[]'", "--wind_mean", "0.5", "0", "0", "--seed", "null"]


def test_simulate_page_offers_current_runs_only(saved):
    text = Path("scenarios/box/pair.yaml").read_text() + "sim: mujoco\nrealism: ideal\n"
    find = Matcher(lambda: [dict(id="a", title="Pair", folder=str(saved), passed=True, mtime=1.0)]).find
    assert find(text)["id"] == "a" and find(text + "seed: 4\n") is None
    edit(saved, lambda p: p["code"].update({"sims/base.py": "old"}))
    assert find(text) is None


def test_ensemble_flies_only_what_changed(saved, tmp_path):
    def spec(out, **kw):
        return dict(scenario="scenarios/box/pair.yaml", sim="mujoco", overrides={"realism": "ideal", **kw}, out=str(out))
    specs = [spec(saved), spec(tmp_path / "other", meet_z=1.2)]
    first = run_many(specs, folder=tmp_path / "e", reuse=True, verbose=False)
    assert [bool(r.get("reused")) for r in first] == [True, False] and all(r["exit_code"] == 0 for r in first)
    assert all(r.get("reused") for r in run_many(specs, folder=tmp_path / "e", reuse=True, verbose=False))
    edit(saved, lambda p: p["code"].update({"dock/mission.py": "old"}))
    assert [bool(r.get("reused")) for r in run_many(specs, folder=tmp_path / "e", reuse=True, verbose=False)] == [False, True]
    assert not any(r.get("reused") for r in run_many(specs[1:], folder=tmp_path / "e", verbose=False))


def test_a_new_flight_leaves_no_log_of_the_older_one(tmp_path):
    """The gate keeps what a flight says in stdout.log. The same flight from the command line says it on the screen, and
    the log beside it would be that of another flight."""
    out = tmp_path / "run"
    run_many([dict(scenario="scenarios/box/pair.yaml", sim="mujoco", overrides={"realism": "ideal"}, out=str(out))],
             folder=tmp_path / "e", verbose=False)
    assert "[PASS]" in (out / "stdout.log").read_text()                     # its own log, which it must not delete
    run(load([*PAIR, "--realism", "ideal", "--layers", "core", "--output_folder", str(out)]))
    assert (out / "summary.json").is_file() and not (out / "stdout.log").exists()


def test_prune_deletes_stale_and_unknown_runs(saved, tmp_path, capsys):
    root = tmp_path / "results"
    good, bad, old = (shutil.copytree(saved, root / "runs" / n) for n in ("good", "bad", "old"))
    edit(bad, lambda p: p["code"].update({"sims/base.py": "old"}))
    (old / "summary.json").unlink()
    (root / "gate.md").write_text("report")
    assert run(load(["--task", "results", "--output_folder", str(root)])) == 0
    assert "3 saved runs" in capsys.readouterr().out and bad.is_dir()
    run(load(["--task", "results", "--output_folder", str(root), "--results_prune", "stale"]))
    assert good.is_dir() and not bad.exists() and not old.exists() and (root / "gate.md").is_file()

