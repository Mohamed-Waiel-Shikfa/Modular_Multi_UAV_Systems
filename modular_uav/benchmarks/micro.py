"""Compare executor overhead using identical stateful module PID workloads."""
import copy
import time
import numpy as np
from modular_uav.config import load
from modular_uav.dock.controller import Controller, YAW_SIGN
from modular_uav.control.execution import ControllerExecutor


def run(modes, workers, ticks, repeats, counts=(4,9,25,64), cfg=None):
    cfg = cfg or load([])
    template = Controller(cfg, .028 * np.array([[1, -1], [-1, -1], [-1, 1], [1, 1]]),
                          YAW_SIGN * .025, .03, np.eye(3) * 2e-5, 9.8, .15, cfg.module_wn, 1 / cfg.freq)
    rows = []
    for count in counts:
        ref = None
        for mode in modes:
            executor = ControllerExecutor(mode, workers)
            try:
                for rep in range(-1, repeats):
                    ctrls = [copy.deepcopy(template) for _ in range(count)]
                    args = [(np.array([.01 * i, .02, 1.01]), np.zeros(3), np.eye(3), np.zeros(3),
                             np.array([.01 * i, 0, 1.]), 0.) for i in range(count)]
                    t = time.perf_counter()
                    for _ in range(ticks):
                        thrust = executor(ctrls, args)
                    elapsed = time.perf_counter() - t
                    state = np.concatenate([thrust.ravel(), np.array([c.i_err for c in ctrls]).ravel()])
                    if ref is None:
                        ref = state
                    error = float(np.max(np.abs(state - ref)))
                    if error > 1e-12:
                        raise RuntimeError(f"{mode} PID output differs: {error}")
                    if rep >= 0:
                        rows.append(dict(modules=count, executor=mode, workers=workers, repeat=rep,
                                         tick_ms=1000 * elapsed / ticks, max_output_difference=error))
            finally:
                executor.close()
    return rows
