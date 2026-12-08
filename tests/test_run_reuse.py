"""Run names (slug folders), reuse of an identical finished run (viz/match.py, /api/match, /api/run), fields page."""
from pathlib import Path

from modular_uav.config.fields import FIELDS
from modular_uav.viz.api import Api
from modular_uav.viz.jobs import Jobs, slug
from modular_uav.viz.match import Matcher, key_of_text

BASE = "task: dock\ncage: box\nlayout: rows\nrows: [2]\n"


def test_slug_and_unique_folders(tmp_path):
    assert slug("Box 3x3 / circle!") == "box-3x3-circle" and slug("..//") == "run"
    jobs = Jobs(tmp_path)
    first = jobs.folder_for("My run")
    first.mkdir()
    assert first.name == "my-run" and jobs.folder_for("My run").name == "my-run-2"
    assert jobs.folder_for("../../etc").parent == tmp_path.resolve()     # a name never leaves simulate_dir


def test_key_ignores_output_but_not_physics():
    k = key_of_text(BASE)
    assert k == key_of_text(BASE + "output_folder: elsewhere\nlayers: [core]\n# a comment\n")
    assert k != key_of_text(BASE + "seed: 7\n") and k != key_of_text(BASE + "sim: mujoco\n")


def fake_run(folder, text):
    folder.mkdir(parents=True)
    (folder / "scenario.yaml").write_text(text)
    (folder / "replay.json").write_text("{}")
    (folder / "replay.bin").write_bytes(b"\0" * 8)
    return folder


def test_match_and_run_return_the_existing_run(tmp_path):
    done = fake_run(tmp_path / "done", BASE)
    runs = lambda: [dict(id="done", title="Done pair", folder=str(done), passed=True, mtime=1.0)]   # noqa: E731
    assert Matcher(runs).find(BASE + "output_folder: x\n")["id"] == "done"
    api = Api(tmp_path / "sim", None, None, runs)
    assert api.post("/api/match", {"yaml": BASE})["match"]["exact"] is True
    assert api.post("/api/match", {"yaml": BASE + "seed: 9\n"})["match"] is None
    assert api.post("/api/run", {"yaml": BASE})["existing"]["title"] == "Done pair"


def test_fields_page_has_an_anchor_per_field():
    page = (Path(__file__).resolve().parents[1] / "docs" / "fields.html").read_text()
    missing = [f.name for f in FIELDS if f'id="{f.name}"' not in page]
    assert not missing, missing[:5]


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
