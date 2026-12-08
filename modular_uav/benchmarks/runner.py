"""Isolated, sequential, interleaved end-to-end timing; no concurrent trial contention."""
import csv
import hashlib
import json
import os
import platform
import random
import subprocess
import sys
import time
from importlib.metadata import version, PackageNotFoundError
from pathlib import Path
import numpy as np

from modular_uav.benchmarks.variants import BENCHMARK as VARIANTS
from modular_uav.config.loader import legacy_scenario, scenario_file



def _case(s):
    """Trial name <layout>-<variant>-<cage>, the same for scenarios/box/3x3/circle.yaml (old variant path) and
    scenarios/box/3x3.yaml (base), so results from before and after the variants were merged line up."""
    p = Path(s)
    if p.parent.parent.name == "scenarios":                # flat layout file: the base variant
        return f"{p.stem}-base-{p.parent.name}"
    return p.parent.name + "-" + p.stem + "-" + p.parts[-3]


def _scenario_hash(path):
    """sha256 of the file that holds the scenario, plus the variant flag an old variant path adds."""
    extra = (legacy_scenario(path) or ("", {}))[1]
    return hashlib.sha256(scenario_file(path).read_bytes() + repr(sorted(extra.items())).encode()).hexdigest()

def revision(root):
    return subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip()


def experiment_checkouts(root, baseline_field):
    """Resolve sibling experiment worktrees from either the primary tree or a worktree."""
    common = Path(subprocess.check_output(["git", "rev-parse", "--path-format=absolute", "--git-common-dir"],
                                         cwd=root, text=True).strip())
    worktrees = common.parent.parent / "controller-worktrees"
    baseline = (root / baseline_field).resolve() if baseline_field else root
    if baseline_field == "../controller-worktrees/centralised-regular" and not baseline.is_dir():
        baseline = worktrees / "centralised-regular"
    checkouts = {name: baseline if name == "centralised-regular" else worktrees / name for name in VARIANTS}
    return baseline, {name: path if (path / "simulate.py").is_file() else root for name, path in checkouts.items()}


def run(cfg):
    from modular_uav.benchmarks import micro
    from modular_uav.benchmarks.plots import render
    if cfg.benchmark_profiles:
        import pyinstrument  # Fail before timing if the optional profiling dependency is missing.
    root = Path(__file__).resolve().parents[2]
    from modular_uav.benchmarks.protocol import overrides
    from modular_uav.config.loader import dump
    output = Path(cfg.output_folder).resolve()
    output.mkdir(parents=True, exist_ok=True)
    (output / "trials").mkdir(exist_ok=True)
    modes = cfg.benchmark_executors
    print("Comparing PID executors (warm-up excluded)...", flush=True)
    rows = micro.run(modes, cfg.controller_workers, cfg.benchmark_ticks, cfg.benchmark_repeats,cfg.benchmark_micro_counts,cfg)
    (output / "executors.json").write_text(json.dumps(rows, indent=2))
    # Choose the fastest measured option among the user's requested parallel methods.
    candidates = [m for m in modes if m != "serial"] or ["serial"]
    parallel = min(candidates, key=lambda mode: np.median([r["tick_ms"] for r in rows if r["executor"] == mode and r["modules"] == cfg.benchmark_selection_count]))
    baseline, checkouts = experiment_checkouts(root, cfg.benchmark_baseline)
    manifest = dict(date=time.strftime("%Y-%m-%dT%H:%M:%S%z"), python=sys.version, platform=platform.platform(),
                    processor=platform.processor(), cpu_count=os.cpu_count(), revision=revision(root),
                    baseline_revision=revision(baseline), baseline_checkout=str(baseline),
                    variant_revisions={name: revision(path) for name, path in checkouts.items()},
                    selected_parallel_executor=parallel, workers=cfg.controller_workers,
                    repetitions=cfg.benchmark_repeats, warmups=1, order_seed=cfg.benchmark_seed,
                    variants=cfg.benchmark_variants,micro_counts=cfg.benchmark_micro_counts,
                    numpy=np.__version__, scenarios={str(s): _scenario_hash(root / s) for s in cfg.benchmark_scenarios},
                    note="Sequential trials; GUI off; 240 Hz unless scenario overrides; native BLAS threads limited by launch environment. "
                         "step_ms excludes construction and report; wall_s includes them. Flight RMSE excludes approach and landing. "
                         "Accuracy is tracking against the commanded trajectory, not physical ground-truth validation.")
    manifest["cpu_model"] = next((line.split(":", 1)[1].strip() for line in Path("/proc/cpuinfo").read_text().splitlines()
                                  if line.startswith("model name")), platform.processor())
    manifest["versions"] = {}
    for package in ("numpy", "scipy", "mujoco", "pybullet", "mpi4py", "pyinstrument"):
        try:
            manifest["versions"][package] = version(package)
        except PackageNotFoundError:
            manifest["versions"][package] = "not installed"
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2))
    (output / "resolved-config.yaml").write_text(dump(cfg))
    work = []
    for s in cfg.benchmark_scenarios:
        for backend in cfg.benchmark_backends:
            for name in cfg.benchmark_variants:
                work.append((s, backend, name))
    # One warm-up per case, followed by seeded interleaved repetitions.
    rng = random.Random(cfg.benchmark_seed)
    results = []
    for rep in range(-1, cfg.benchmark_repeats):
        order = work.copy()
        rng.shuffle(order)
        for s, backend, name in order:
            controller, physics = VARIANTS[name]
            case = _case(s)
            stem = f"{case}-{backend}-{name}-{rep}"
            path = output / "trials" / stem
            checkout = checkouts[name]
            legacy = legacy_scenario(root / s)               # an old variant path: its layout file plus the flag
            spec = dict(scenario=str(scenario_file(root / s).resolve()), case=case, backend=backend, variant=name,
                        controller=controller, physics_implementation=physics,
                        executor="serial" if name == "centralised-regular" else parallel,
                        workers=cfg.controller_workers,controller_workers=cfg.controller_workers,physics_workers=cfg.physics_workers,
                        repeat=rep, checkout=str(checkout),
                        config_overrides={**overrides(cfg), **(legacy[1] if legacy else {})},sample_ms=cfg.profile_sample_ms,
                        trace_path=str(path.with_suffix(".npz")), result_path=str(path.with_suffix(".json")))
            print(f"{'warm-up' if rep < 0 else f'repeat {rep + 1}'}: {case} / {backend} / {name}", flush=True)
            env = {**os.environ, "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1", "MKL_NUM_THREADS": "1"}
            with path.with_suffix(".log").open("w") as log:
                subprocess.run([sys.executable, "-c", "import runpy; runpy.run_path(" + repr(str(root / "modular_uav/benchmarks/worker.py")) +
                                ", run_name='__main__')", json.dumps(spec)], cwd=checkout, env=env,
                               stdout=log, stderr=subprocess.STDOUT, check=True, timeout=600)
            result = json.loads(path.with_suffix(".json").read_text())
            if rep >= 0:
                results.append(result)
                (output / "results.json").write_text(json.dumps(results, indent=2))
    keys = [k for k, v in results[0].items() if not isinstance(v, (list, dict))]
    with (output / "results.csv").open("w") as f:
        writer = csv.DictWriter(f, keys, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(results)
    render(output)
    code = int(any(r["exit_code"] != 0 for r in results))
    if cfg.benchmark_profiles:
        from modular_uav.benchmarks.profiling import run as profile_runs
        profile_runs(root, output, results)
    if cfg.benchmark_ablations:
        from modular_uav.benchmarks.ablation import run as ablations
        code = max(code, ablations(root, output, results, cfg.benchmark_repeats,cfg.benchmark_ablation_seed) or 0)
    print(f"Benchmark complete: {output}", flush=True)
    return code
