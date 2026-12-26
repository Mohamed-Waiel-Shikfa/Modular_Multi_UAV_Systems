"""Has this scenario been simulated already? (POST /api/match, and POST /api/run unless "force").

A saved run answers the question when it flew with the same settings and is still current: the code it used has
not changed since (utils/results.py). Spelling, comments, defaults written out, and what the run recorded do not
matter. A run without a record of its origin is never offered.
"""
import copy
from pathlib import Path

from modular_uav.config import scenario_text
from modular_uav.utils import results
from modular_uav.viz import many


class Matcher:
    """runs() -> [{"id", "title", "folder", "passed", "mtime"}] of the runs the server lists."""

    def __init__(self, runs=None):
        self.runs = runs or (lambda: [])

    def find(self, text):
        """The newest current run of the same scenario: {"id", "title", "passed", "mtime"}, or None."""
        cfg, _, err = scenario_text.load_text(text)
        if err:
            return None
        hits = [r for r in self.runs() if self._answers(Path(r["folder"]), cfg)]
        if not hits:
            return None
        r = max(hits, key=lambda r: r.get("mtime") or 0)
        return dict(id=r["id"], title=r["title"], passed=bool(r.get("passed")), mtime=r.get("mtime"))

    @staticmethod
    def _answers(folder, cfg):
        kept = many.FILES if cfg.task == "batch" else ("replay.json", "replay.bin")

        def current(f, sim):
            c = copy.copy(cfg)
            c.sim = sim
            return all((f / name).is_file() for name in kept) and results.status(f, c)[0] == "current"
        if isinstance(cfg.sim, str):
            return current(folder, cfg.sim)
        return folder.name in cfg.sim and all(current(folder.parent / sim, sim) for sim in cfg.sim)
