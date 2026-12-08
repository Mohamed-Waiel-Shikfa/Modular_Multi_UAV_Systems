"""Cached exact regularised downwash. Receiver rows can run on NumPy worker threads.

Workers read immutable coefficients and one pre-step state snapshot; only the owning
thread applies forces or calls the physics engine. Reduction stays in source-index order.
"""
from concurrent.futures import ThreadPoolExecutor
import atexit
import os
from pathlib import Path
import threading
import numpy as np

_profile = threading.local()


def _profiled_rows(kernel, positions, thrust, start, stop):
    folder = os.environ.get("MODULAR_UAV_DW_PROFILES")
    profiler = getattr(_profile, "profiler", None)
    if folder and profiler is None:
        import cProfile
        profiler = _profile.profiler = cProfile.Profile()
        path = Path(folder) / f"math-{os.getpid()}-{threading.get_ident()}.pstats"
        atexit.register(profiler.dump_stats, str(path))
    if profiler:
        profiler.enable()
    try:
        return kernel.rows(positions, thrust, start, stop)
    finally:
        if profiler:
            profiler.disable()


class DownwashKernel:
    def __init__(self, coefficients, scales, cfg, env, workers=1):
        self.cfg = cfg
        self.k = np.array(scales, float)
        self.c = {name: np.array([d.get(name, getattr(env, name)) for d in coefficients]) for name in
                  ("DW_COEFF_1", "DW_COEFF_2", "DW_COEFF_3", "PROP_RADIUS", "L", "KF")}
        self.area = None if np.ptp(self.k) == 0 else np.minimum(1., (self.k[:, None] / self.k[None, :]) ** 2)
        self.workers = min(workers, len(scales))
        self.pool = ThreadPoolExecutor(max_workers=self.workers, thread_name_prefix="downwash") if self.workers > 1 else None
        bounds = np.linspace(0, len(scales), self.workers + 1, dtype=int)
        self.blocks = list(zip(bounds[:-1], bounds[1:]))

    def rows(self, pos, thrust, start, stop):
        c, cfg = self.c, self.cfg
        dz = pos[None, :, 2] - pos[start:stop, None, 2]
        dx = pos[None, :, 0] - pos[start:stop, None, 0]
        dy = pos[None, :, 1] - pos[start:stop, None, 1]
        dxy = np.sqrt(dx * dx + dy * dy)
        on = (dz > 0) & (dxy < 10)
        if not on.any():
            return np.zeros(stop - start)
        safe = np.where(on, dz, 1.)
        a = c["DW_COEFF_1"] * (c["PROP_RADIUS"] / (4 * safe)) ** 2
        width = c["DW_COEFF_2"] * safe + c["DW_COEFF_3"]
        floor = c["L"] if cfg.dw_min_width is None else cfg.dw_min_width
        if cfg.dw_min_width is None or cfg.dw_min_width > 0:
            width = np.maximum(width, floor)
        if cfg.dw_thrust_cap:
            a = np.minimum(a, thrust)
        if cfg.dw_dz_ramp > 0:
            a *= np.minimum(safe / (cfg.dw_dz_ramp * self.k), 1.)
        if self.area is not None:
            a *= self.area[start:stop]
        with np.errstate(divide="ignore", invalid="ignore", under="ignore"):
            force = np.where(on, a * np.exp(-.5 * (dxy / width) ** 2), 0.)
        return force.sum(axis=1)

    def __call__(self, positions, previous_rpm):
        thrust = self.c["KF"] * np.sum(np.asarray(previous_rpm) ** 2, axis=1)
        if self.pool is None:
            return self.rows(positions, thrust, 0, len(self.k))
        futures = [self.pool.submit(_profiled_rows, self, positions, thrust, a, b) for a, b in self.blocks]
        return np.concatenate([f.result() for f in futures])

    def close(self):
        if self.pool is not None:
            self.pool.shutdown(wait=True)
            self.pool = None


def downwash_forces(positions, previous_rpm, coefficients, scales, cfg, env):
    """Compatibility function; simulators retain a kernel to cache constant tables."""
    return DownwashKernel(coefficients, scales, cfg, env)(np.asarray(positions), previous_rpm)
