"""How long the flow solver takes per physics step, by grid size, on the processor and on a graphics card.

    python -m modular_uav.evidence.flow_timing [backend:threads ...]        default: native:1 native:4 cuda

Nine box modules hover, docked. Counted is all the work of the flow in a physics step: fitting the grid to the wake, the
air at every drone and rod, the forces on the air, and the step itself. The rest of the simulator is left out. Median and
quartiles over STEPS steps, after WARMUP steps. The very first step is listed apart: on a card it builds the kernels.
"""
import contextlib
import io
import sys
import time

import numpy as np

from modular_uav import sims
from modular_uav.config import load
from modular_uav.dock.mission import Judge, Mission

SPACINGS = (0.1, 0.07, 0.05, 0.035, 0.025, 0.0175, 0.0125, 0.01)      # m
WARMUP, STEPS = 60, 60


def measure(spacing, backend, threads=1):
    """(cells, first step ms, quartiles of the later steps ms)."""
    cfg = load(["--scenario", "scenarios/box/3x3.yaml", "--task", "physics_benchmark", "--aero", "navier_stokes",
                "--ns_spacing", str(spacing), "--ns_max_cells", "20000000", "--ns_boundary_speed", "1", "--ns_backend", backend,
                "--ns_threads", str(threads), "--ns_fft_threads", str(threads)])
    mission = Mission(cfg)
    sim = sims.make(cfg, mission.p + [0, 0, cfg.meet_z], mission.welds, yaws=mission.yaws, mtypes=mission.mtypes,
                    kinds=mission.kinds, no_contact=mission.no_contact)
    spent = []

    def timed(method, first=False):
        def call(*args):
            if first:
                spent.append(0.0)
            begin = time.perf_counter()
            out = method(*args)
            spent[-1] += 1e3 * (time.perf_counter() - begin)
            return out
        return call
    flow = sim.flow.flow
    flow.configure, flow.sample, flow.advance = timed(flow.configure, True), timed(flow.sample), timed(flow.advance)
    try:
        mission.attach(sim, 0, 0)
        sim.snap()
        mission.phase, mission.judge = "HOVER", Judge(np.inf)                  # it hovers for as long as we look
        for k in range((WARMUP + STEPS) * cfg.freq // cfg.physics_hz):
            sim.step(mission.step(k)[0])
        return flow.diagnostics["cells"], spent[0], np.percentile(spent[-STEPS:], (25, 50, 75))
    finally:
        sim.close()


def main():
    chosen = [(c + ":1").split(":")[:2] for c in sys.argv[1:] or ("native:1", "native:4", "cuda")]
    print("| Cell size, mm | Cells | " + " | ".join(f"{b}, {t} threads" if b == "native" else b for b, t in chosen) + " | First step |")
    print("|" + "---|" * (len(chosen) + 3))
    for spacing in SPACINGS:
        with contextlib.redirect_stdout(io.StringIO()):               # the missions announce their phases
            rows = [measure(spacing, b, t) for b, t in chosen]
        print(f"| {1e3 * spacing:g} | {rows[0][0]} | " + " | ".join("{1:.2f} ({0:.2f} to {2:.2f})".format(*r[2]) for r in rows)
              + " | " + ", ".join(f"{r[1]:.0f}" for r in rows) + " |", flush=True)


if __name__ == "__main__":
    main()
