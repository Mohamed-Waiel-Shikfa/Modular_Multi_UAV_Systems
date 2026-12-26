"""task: results. What is saved under results/, and whether it still holds (utils/results.py).

    python simulate.py --task results                          # list the saved runs
    python simulate.py --task results --results_prune stale    # delete those that no longer hold
    python simulate.py --task results --results_prune all      # delete every saved run

Deleting removes run folders only: folders with a summary.json or a replay. Reports (gate.md, ...) stay.
"""
import shutil
from collections import Counter
from pathlib import Path

from modular_uav.utils import results
from modular_uav.viz.gallery import find_runs


def saved_runs(root):
    """Every run folder under root, outermost names first."""
    root = Path(root)
    found = set(find_runs(root))
    for f in root.rglob("summary*.json"):
        if any(part.startswith(".") for part in f.relative_to(root).parts):
            continue
        found.add(f.parent if f.name == "summary.json" else f.parent / f.stem.split(".", 1)[1])
    return sorted(found)


def size_mb(folder):
    return sum(f.stat().st_size for f in folder.rglob("*") if f.is_file()) / 1e6


def run(cfg):
    root = Path(cfg.output_folder)
    runs = saved_runs(root) if root.is_dir() else []
    counts, removed, freed = Counter(), 0, 0.0
    for folder in runs:
        state, reasons = results.status(folder)
        counts[state] += 1
        made = (results.read_summary(folder) or {}).get("provenance") or {}
        mb = size_mb(folder) if folder.is_dir() else 0.0
        origin = f"{made['version']} {made['commit']}" if made else "-"
        print(f"  {state:8s} {mb:8.1f} MB  {origin:16s} {folder.relative_to(root)}"
              + (f"   ({'; '.join(reasons[:2])}{', ...' if len(reasons) > 2 else ''})" if reasons else ""))
        if cfg.results_prune == "all" or (cfg.results_prune == "stale" and state != "current"):
            beside = results.summary_path(folder)
            shutil.rmtree(folder, ignore_errors=True)
            beside.unlink(missing_ok=True)
            removed, freed = removed + 1, freed + mb
    for folder in sorted((d for d in root.rglob("*") if d.is_dir()), reverse=True) if removed else []:
        if not any(folder.iterdir()):
            folder.rmdir()
    print(f"\n{len(runs)} saved runs in {root}/: " + (", ".join(f"{n} {s}" for s, n in counts.items()) or "none"))
    if removed:
        print(f"deleted {removed}, freed {freed:.0f} MB")
    return 0
