"""Deterministic batched PID work. Workers never receive or touch the simulator.

Each controller has exactly one owner per tick. Its updated integral is returned to
that owner before physics advances; ordering does not depend on completion order.
"""
from concurrent.futures import ThreadPoolExecutor
import os
import atexit
from pathlib import Path
import numpy as np

_worker_profiler = None

def compute_batch(batch):
    global _worker_profiler
    folder = os.environ.get("MODULAR_UAV_WORKER_PROFILES")
    if folder and _worker_profiler is None:
        import cProfile
        from pathlib import Path
        _worker_profiler = cProfile.Profile()
        path = Path(folder) / f"worker-{os.getpid()}.pstats"
        atexit.register(_worker_profiler.dump_stats, str(path))
    if _worker_profiler is not None:
        _worker_profiler.enable()
    try:
        return [(i, ctrl(*args), ctrl.i_err.copy()) for i, ctrl, args in batch]
    finally:
        if _worker_profiler is not None:
            _worker_profiler.disable()


class ControllerExecutor:
    def __init__(self, mode="serial", workers=4):
        self.mode, self.workers = mode, workers
        self.pool = None
        if mode == "threads":
            self.pool = ThreadPoolExecutor(max_workers=workers, thread_name_prefix="module-pid")
        elif mode == "mpi":
            try:
                from mpi4py.futures import MPIPoolExecutor
            except ImportError as exc:
                raise RuntimeError("MPI execution needs mpi4py: pip install mpi4py") from exc
            self.pool = MPIPoolExecutor(max_workers=workers, backoff=0.00001, main=False,
                                        path=[str(Path(__file__).resolve().parents[2])])
        elif mode != "serial":
            raise ValueError(mode)

    def __call__(self, controllers, arguments):
        jobs = [(i, c, a) for i, (c, a) in enumerate(zip(controllers, arguments, strict=True))]
        if self.pool is None:
            results = [compute_batch(jobs)]
        else:
            # Contiguous chunks amortise one dispatch/serialization over several modules.
            chunks = [list(b) for b in np.array_split(np.arange(len(jobs)), min(self.workers, len(jobs)))]
            futures = [self.pool.submit(compute_batch, [jobs[i] for i in chunk]) for chunk in chunks]
            results = [f.result() for f in futures]
        thrust = [None] * len(jobs)
        for batch in results:
            for i, value, integral in batch:
                controllers[i].i_err = integral
                thrust[i] = value
        return np.array(thrust)

    def close(self):
        if self.pool is not None:
            self.pool.shutdown(wait=True, cancel_futures=True)
            self.pool = None
