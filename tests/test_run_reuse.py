"""Run names (slug folders), what counts as the same run, the facts of a flight, deleting a run."""
from pathlib import Path

from modular_uav.config import load
from modular_uav.config.scenario_text import load_text
from modular_uav.utils.results import settings_key
from modular_uav.viz.api import Api, facts
from modular_uav.viz.jobs import Jobs, slug

BASE = "task: dock\ncage: box\nlayout: rows\nrows: [2]\n"


def test_slug_and_unique_folders(tmp_path):
    assert slug("Box 3x3 / circle!") == "box-3x3-circle" and slug("..//") == "run"
    jobs = Jobs(tmp_path)
    first = jobs.folder_for("My run")
    first.mkdir()
    assert first.name == "my-run" and jobs.folder_for("My run").name == "my-run-2"
    assert jobs.folder_for("../../etc").parent == tmp_path.resolve()     # a name never leaves simulate_dir


def test_key_ignores_output_but_not_physics():
    def key(text):
        return settings_key(load_text(text)[0])
    k = key(BASE)
    assert k == key(BASE + "output_folder: elsewhere\nlayers: [core]\n# a comment\n")
    assert k != key(BASE + "seed: 7\n") and k != key(BASE + "sim: pybullet\n")


def fake_run(folder, text):
    folder.mkdir(parents=True)
    (folder / "scenario.yaml").write_text(text)
    (folder / "replay.json").write_text("{}")
    (folder / "replay.bin").write_bytes(b"\0" * 8)
    return folder


def test_the_wind_of_a_flight_has_its_full_name():
    e = dict(what="Pair of boxes", n=2, variant="", realism="full", sim="mujoco")
    said = {w: dict(dict(facts(vars(load(["--scenario", "scenarios/box/pair.yaml", "--wind", w])), e))["Physics"])["Wind"] for w in ("off", "mean", "ou", "dryden")}
    assert "Ornstein" in said["ou"] and "outdoor" in said["dryden"] and not {"ou", "dryden"} & set(said.values())


def test_delete_moves_a_run_to_trash(tmp_path):
    root = tmp_path / "results"
    run = fake_run(root / "a" / "b", BASE)
    api = Api(tmp_path / "sim", None, {"a/b": run, "root": root}.get, None, lambda: [root])
    out = Path(api.post("/api/runs/delete", {"id": "a/b"})["trashed"])
    assert not run.exists() and out.parent == root / ".trash" and (out / "replay.json").is_file()
    for rid, code in (("root", 400), ("nope", 404), ("", 404)):         # a served folder itself; unknown ids
        try:
            api.post("/api/runs/delete", {"id": rid})
            raise AssertionError(rid)
        except Exception as e:                                         # ApiError(code)
            assert getattr(e, "status", getattr(e, "code", None)) == code, (rid, e)
