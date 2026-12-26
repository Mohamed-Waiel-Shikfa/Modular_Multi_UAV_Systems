"""Sustained whole-simulation timing through the declarative simulate.py task.

This starts docked at meet_z to isolate the repeated control/physics workload;
it does not replace the takeoff/docking/landing integration scenarios.
"""

import cProfile
import hashlib
import json
import os
import platform
import subprocess
import sys
import time
from datetime import datetime, timezone
from importlib.metadata import version
from pathlib import Path

import numpy as np

from modular_uav import sims
from modular_uav.dock.mission import Judge, Mission


def source_hash():
    root = Path(__file__).resolve().parents[2]
    digest = hashlib.sha256()
    for p in sorted((root / "modular_uav").rglob("*")):
        if p.suffix in (".py", ".cpp", ".cl", ".h"):
            digest.update(str(p.relative_to(root)).encode())
            digest.update(p.read_bytes())
    return digest.hexdigest()


def run(cfg):
    folder = Path(cfg.output_folder)
    folder.mkdir(parents=True, exist_ok=True)
    report = dict(
        timestamp=datetime.now(timezone.utc).isoformat(),
        source_sha256=source_hash(),
        platform=platform.platform(),
        python=sys.version,
        versions={"numpy": version("numpy"), "scipy": version("scipy"), cfg.sim: sims.version(cfg.sim)},
        thread_environment={
            k: os.environ.get(k)
            for k in (
                "OPENBLAS_NUM_THREADS",
                "OMP_NUM_THREADS",
                "OMP_WAIT_POLICY",
                "GOMP_SPINCOUNT",
                "OMP_PROC_BIND",
                "OMP_PLACES",
                "OCL_ICD_FILENAMES",
                "LD_LIBRARY_PATH",
            )
        },
        config=vars(cfg).copy(),
        headless=True,
        includes_control=True,
        note="Post-dock closed-loop hover; no rendering or pacing. Not experimental validation of aerodynamic accuracy.",
    )
    report["config"] = {k: v for k, v in report["config"].items() if not k.startswith("_")}
    try:
        report["cpu"] = next(
            x.split(":", 1)[1].strip()
            for x in Path("/proc/cpuinfo").read_text().splitlines()
            if x.startswith("model name")
        )
        report["affinity"] = sorted(os.sched_getaffinity(0))
        report["revision"] = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    except (OSError, StopIteration, subprocess.CalledProcessError):
        pass
    mission = Mission(cfg)
    report["modules"] = mission.N
    sim = None
    elapsed = []
    control = []
    history = []
    error = []
    warmup = round(cfg.physics_benchmark_warmup * cfg.freq)
    ticks = max(1, round(cfg.physics_benchmark_duration * cfg.freq))
    startup = time.perf_counter()
    try:
        sim = sims.make(
            cfg,
            mission.p + [0, 0, cfg.meet_z],
            mission.welds,
            yaws=mission.yaws,
            mtypes=mission.mtypes,
            kinds=mission.kinds,
            no_contact=mission.no_contact,
        )
        mission.attach(sim, 0, 0)
        sim.snap()
        mission.phase, mission.judge = "HOVER", Judge(np.inf)                  # it hovers for as long as we look
        for k in range(warmup):
            rpm, _ = mission.step(k)
            sim.step(rpm)
        report["startup_and_warmup_wall_s"] = time.perf_counter() - startup
        wall = time.perf_counter()
        for k in range(warmup, warmup + ticks):
            begin = time.perf_counter_ns()
            rpm, _ = mission.step(k)
            mid = time.perf_counter_ns()
            sim.step(rpm)
            end = time.perf_counter_ns()
            elapsed.append((end - begin) * 1e-6)
            control.append((mid - begin) * 1e-6)
            history.append(sim.diagnostics)
            pos = sim.states(mission.ids)[0]
            error.append(float(np.linalg.norm(mission.m @ pos / mission.m.sum() - mission.p_d)))
            if cfg.print_every and (k - warmup + 1) % max(1, round(cfg.print_every * cfg.freq)) == 0:
                print(
                    json.dumps(dict(timed_ticks=len(elapsed), last_ms=elapsed[-1], diagnostics=history[-1])), flush=True
                )
        report["measured_wall_s"] = time.perf_counter() - wall
        budget = 1000 / cfg.freq
        report.update(
            status="ok",
            timed_ticks=ticks,
            budget_ms=budget,
            mean_ms=float(np.mean(elapsed)),
            p50_ms=float(np.median(elapsed)),
            p95_ms=float(np.percentile(elapsed, 95)),
            p99_ms=float(np.percentile(elapsed, 99)),
            maximum_ms=float(max(elapsed)),
            control_mean_ms=float(np.mean(control)),
            physics_mean_ms=float(np.mean(np.array(elapsed) - control)),
            realtime_factor=(ticks / cfg.freq) / report["measured_wall_s"],
            missed_deadlines=int(np.count_nonzero(np.array(elapsed) > budget)),
            max_tracking_error_m=max(error),
            last_diagnostics=history[-1],
            max_diagnostics={
                key: max(row[key] for row in history)
                for key in history[-1]
                if isinstance(history[-1][key], (int, float)) and not isinstance(history[-1][key], bool)
            },
            boundary_resolved=all(row.get("boundary_resolved", True) for row in history),
        )
        report["throughput_met"] = report["realtime_factor"] >= 1
        report["p95_deadline_met"] = report["p95_ms"] <= budget
        report["tracking_met"] = max(error) <= cfg.check_hover_cm / 100
        report["passed"] = all(
            report[k] for k in ("throughput_met", "p95_deadline_met", "tracking_met", "boundary_resolved")
        )
        if sim.flow:
            report["gpu_devices"] = sorted({g.device for g in sim.flow.flow.domains.values() if g.device})
        np.savez_compressed(
            folder / "physics-timings.npz",
            total_ms=elapsed,
            control_ms=control,
            tracking_error_m=error,
            **{k: np.array([r[k] for r in history]) for k in history[-1]},
        )
        if cfg.physics_benchmark_profile:
            profile = cProfile.Profile()
            profile.enable()
            for k in range(warmup + ticks, warmup + ticks + cfg.freq):
                rpm, _ = mission.step(k)
                sim.step(rpm)
            profile.disable()
            profile.dump_stats(str(folder / "physics.prof"))
    except Exception as exc:
        report.update(
            status="error",
            error=f"{type(exc).__name__}: {exc}",
            passed=False,
            timed_ticks=len(elapsed),
            last_diagnostics=sim.diagnostics if sim else {},
        )
    finally:
        if sim:
            sim.close()
    path = folder / "physics-benchmark.json"
    path.write_text(
        json.dumps(report, indent=2, default=lambda v: v.tolist() if isinstance(v, np.ndarray) else str(v)) + "\n"
    )
    print(
        json.dumps({k: v for k, v in report.items() if k not in ("config", "thread_environment", "versions")}, indent=2)
    )
    print(f"Report: {path.resolve()}")
    return 0 if report["passed"] else 1
