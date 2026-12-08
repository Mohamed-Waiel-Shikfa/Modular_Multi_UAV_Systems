"""Has this scenario been simulated already? (POST /api/match, and POST /api/run unless "force").

Two runs are the same when their resolved configs are equal after dropping the fields that do not change the physics
or the mission: where output goes (output_folder, summary_json, simulate_dir), windows and plots (gui, plume*, plot,
live_plot*, record), the status-line interval, and what the replay records (layers, smoke_*, arrow lengths, replay_*,
save_log, log_rate). sim, seed, freq and every model choice do count. The key is a hash of the kept values after the
real loader (scenario_text.load_text) has resolved the YAML, so spelling, comments and defaults written out do not matter.

Candidates: runs with a finished replay (replay.json and replay.bin) that the server lists. A run folder with a
scenario.yaml is matched exactly; an older run without one is matched on the YAML api.rebuild() reconstructs from the
recorded fields (exact: false, approximate). Keys are cached per run folder by the mtime of those files.
"""
import hashlib
import json
import threading
from pathlib import Path

from modular_uav.config import scenario_text
from modular_uav.config.fields import FIELDS

IGNORED = {"scenario", "output_folder", "summary_json", "simulate_dir", "gui", "plume", "plume_rate", "plume_levels",
           "print_every", "record", "plot", "live_plot", "live_plot_rate", "save_log", "log_rate", "layers",
           "smoke_rate", "smoke_life", "smoke_max", "smoke_flow", "arrow_length", "aero_arrow_length"}
KEPT = [f.name for f in FIELDS if f.name not in IGNORED and not f.name.startswith("replay_")]


def _norm(v):
    if isinstance(v, bool) or v is None or isinstance(v, str):
        return v
    if isinstance(v, (int, float)):
        return float(v)                                    # 1 and 1.0 are the same value in a YAML
    if isinstance(v, (list, tuple)):
        return [_norm(x) for x in v]
    return str(v)


def key_of(cfg):
    """Canonical key of a resolved config: hash of the kept field values."""
    data = {n: _norm(getattr(cfg, n, None)) for n in KEPT}
    return hashlib.sha256(json.dumps(data, sort_keys=True, default=str).encode()).hexdigest()


def key_of_text(text):
    cfg, _, err = scenario_text.load_text(text)
    return None if err else key_of(cfg)


def _mtime(path):
    try:
        return Path(path).stat().st_mtime_ns
    except OSError:
        return None


class Matcher:
    """runs() -> [{"id", "title", "folder", "passed", "mtime"}] of the runs the server lists;
    rebuild(folder) -> {"yaml"} is api.rebuild, for runs without a scenario.yaml."""

    def __init__(self, runs=None, rebuild=None):
        self.runs, self.rebuild = runs or (lambda: []), rebuild
        self._cache, self._lock = {}, threading.Lock()

    def _key(self, folder):
        """(key, exact) of a run folder, or None when it has no finished replay or its scenario cannot be read."""
        folder = Path(folder)
        if not (folder / "replay.json").is_file() or not (folder / "replay.bin").is_file():
            return None
        # sim: both writes <run>/<sim>/replay.* under one <run>/scenario.yaml; nowhere else is the parent's file ours
        homes = (folder, folder.parent) if folder.name in ("pybullet", "mujoco") else (folder,)
        scen = next((f / "scenario.yaml" for f in homes if (f / "scenario.yaml").is_file()), None)
        stamp = (_mtime(scen) if scen else None, _mtime(folder / "replay.json"))
        with self._lock:
            hit = self._cache.get(folder)
            if hit and hit[0] == stamp:
                return hit[1]
        out = None
        try:
            if scen:
                k = key_of_text(scen.read_text())
                out = (k, True) if k else None
            elif self.rebuild:
                k = key_of_text(self.rebuild(folder)["yaml"])
                out = (k, False) if k else None
        except Exception:                                  # noqa: BLE001 (an unreadable old run never blocks a run)
            out = None
        with self._lock:
            self._cache[folder] = (stamp, out)
        return out

    def find(self, text):
        """The best finished run of the same scenario (exact before approximate, then newest):
        {"id", "title", "passed", "mtime", "exact"}, or None."""
        want = key_of_text(text)
        if want is None:
            return None
        best = None
        for r in self.runs():
            k = self._key(r["folder"])
            if k and k[0] == want:
                rank = (k[1], r.get("mtime") or 0)
                if best is None or rank > best[0]:
                    best = (rank, r, k[1])
        if best is None:
            return None
        _, r, exact = best
        return dict(id=r["id"], title=r["title"], passed=bool(r.get("passed")), mtime=r.get("mtime"), exact=exact)
