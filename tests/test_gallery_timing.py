"""Gallery timing and mode: compute time (wall_s) per run, and a run folder with runs inside opens the gallery."""
import json

import numpy as np


def _run(folder, wall_s=None, summary_wall=None):
    """A minimal 1-module replay (2 frames) with optional manifest wall_s and summary.json wall_s."""
    folder.mkdir(parents=True)
    man = {"format": "modular_uav.replay/2", "scenario": "scenarios/box/pair.yaml", "sim": "mujoco",
           "realism": "full", "n": 1, "rate_hz": 30.0, "frames": 2, "duration_s": 12.0, "fields": {},
           "modules": [{"rods": [], "arm": 0.04}], "layers": {}, "layers_skipped": {},
           "frame": {"floats": 8, "blocks": [["t", 0, [1]], ["pose", 1, [1, 7]]]}}
    if wall_s is not None:
        man["wall_s"] = wall_s
    (folder / "replay.json").write_text(json.dumps(man))
    (folder / "replay.bin").write_bytes(np.zeros((2, 8), "<f4").tobytes())
    if summary_wall is not None:
        (folder / "summary.json").write_text(json.dumps({"exit_code": 0, "checks": {}, "wall_s": summary_wall}))


def test_gallery_wall_time_from_manifest_then_summary(tmp_path):
    from modular_uav.viz import gallery
    _run(tmp_path / "new", wall_s=3.5, summary_wall=9.0)      # the manifest's own time wins
    _run(tmp_path / "old", summary_wall=40.0)                  # older replays: the ensemble summary's
    _run(tmp_path / "bare")                                    # neither: unknown
    by = {r["id"]: r for r in gallery.index([tmp_path])[0]}
    assert (by["new"]["wall_s"], by["old"]["wall_s"], by["bare"]["wall_s"]) == (3.5, 40.0, None)
    assert by["new"]["duration_s"] == 12.0


def test_run_folder_with_nested_runs_is_a_gallery(tmp_path):
    from modular_uav.tasks.replay import Served
    _run(tmp_path / "top")
    assert not Served([tmp_path / "top"]).gallery              # a plain run: the viewer
    _run(tmp_path / "top" / "inner")
    assert Served([tmp_path / "top"]).gallery                  # a run with a run inside: the gallery of both


def test_simulate_page_run_is_named_by_its_folder(tmp_path):
    from modular_uav.viz import gallery
    run = tmp_path / "20261205-010203-box-pair"
    _run(run)
    man = json.loads((run / "replay.json").read_text())
    man["scenario"] = f"{run}/scenario.yaml"
    (run / "replay.json").write_text(json.dumps(man))
    (run / "scenario.yaml").write_text("# box pair\ncage: box\n")
    e = gallery.index([tmp_path])[0][0]
    assert (e["family"], e["name"], e["title"]) == ("simulate", run.name, run.name)


def test_sim_both_run_finds_its_summary_and_name(tmp_path):
    """sim: both writes <run>/<sim>/replay.* and <run>/summary.<sim>.json; a Simulate run also <run>/scenario.yaml."""
    from modular_uav.viz import gallery
    run = tmp_path / "20261207-101010-pair"
    for sim, code in (("pybullet", 0), ("mujoco", 1)):
        _run(run / sim)
        man = json.loads((run / sim / "replay.json").read_text())
        man["scenario"] = f"{run}/scenario.yaml"
        (run / sim / "replay.json").write_text(json.dumps(man))
        (run / f"summary.{sim}.json").write_text(json.dumps({"exit_code": code, "checks": {}, "wall_s": 5.0}))
    (run / "scenario.yaml").write_text("# pair\nsim: both\n")
    by = {e["id"]: e for e in gallery.index([tmp_path])[0]}
    pb, mj = by[f"{run.name}/pybullet"], by[f"{run.name}/mujoco"]
    assert (pb["passed"], mj["passed"], pb["wall_s"]) == (True, False, 5.0)
    assert (pb["family"], pb["name"]) == ("simulate", f"{run.name} · pybullet")
