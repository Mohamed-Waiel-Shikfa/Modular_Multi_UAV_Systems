"""The flow solver on an NVIDIA graphics card (`ns_backend: cuda`), through CuPy. Double precision, as on the processor.

No equation is written here: kernels.cpp holds them for both devices. This file is what only the card needs.

    library()           kernels.cpp, built by NVIDIA's runtime compiler, under the names and arguments of
                        native.library(), so flow.py calls either one. CuPy keeps the build in ~/.cupy.
    pressure_solver()   The processor solves for the pressure with SciPy's fast sine and cosine transforms. CuPy has
                        no type-IV cosine transform, which a grid on the ground needs. Here the same transforms are
                        matrices, made by SciPy, and one solve is six matrix products.

A grid's arrays live on the card. What crosses to it in a step are the points and forces of the modules; what comes back
are the air speeds at those points and a few numbers. CuPy is optional, and nothing else imports it.
"""
import functools
import re
from importlib.util import find_spec
from pathlib import Path

import numpy as np
from scipy.fft import dct, dst

BLOCK = 256             # threads per block, as in kernels.cpp
INSTEAD = "Without a card, use ns_backend: native, or fly on a cluster with --cluster true (docs/dev/performance.md)"
# Threads a kernel needs, from its arguments. The others get one for every face of the grid.
THREADS = {"mac_sample": lambda a: a[13], "mac_deposit": lambda a: 3 * a[7], "mac_prolong": lambda a: a[0]}


def missing():
    """None when a graphics card can compute the flow here, else one line that says what is missing."""
    if not find_spec("cupy"):
        return ('ns_backend: cuda needs CuPy, which is not installed here. Install it with: pip install "cupy-cuda13x[ctk]". '
                + INSTEAD)
    import cupy

    return None if cupy.cuda.is_available() else f"ns_backend: cuda found no NVIDIA graphics card here. {INSTEAD}"


def require():
    """Stop with one line when there is no card to use."""
    if missing():
        raise SystemExit(f"config error: {missing()}")


def arrays():
    """CuPy, which stands in for NumPy."""
    import cupy

    return cupy


class Kernels:
    """Every kernel of kernels.cpp as a method, and the card's name in `device`."""

    def __init__(self):
        cupy = arrays()
        source = Path(__file__).with_name("kernels.cpp").read_text()
        module = cupy.RawModule(code=source, options=("-std=c++17",))
        self.device = cupy.cuda.runtime.getDeviceProperties(cupy.cuda.Device().id)["name"].decode()
        for name in re.findall(r"^KERNEL (\w+)", source, re.MULTILINE):
            setattr(self, name, self._launcher(module.get_function(name), THREADS.get(name, _faces)))

    @staticmethod
    def _launcher(kernel, threads):
        def launch(*args):
            args = tuple(np.int32(a) if isinstance(a, (int, np.integer)) else a for a in args)      # C int, not long long
            blocks = -(-int(threads(args)) // BLOCK)
            if blocks:
                kernel((blocks,), (BLOCK,), args)
        return launch


def _faces(args):
    nx, ny, nz = map(int, args[:3])
    return (nx + 1) * (ny + 1) * (nz + 1)


@functools.lru_cache(maxsize=None)
def library():
    return Kernels()


def pressure_solver(grid):
    """f(right-hand side) = pressure, both (nx, ny, nz) on the card, with the boundaries of this grid."""
    cupy = arrays()
    forward = []
    for axis, n in enumerate(grid.shape):
        if grid.neumann:
            matrix = dct(np.eye(n), type=2, axis=0, norm="ortho")
        elif axis == 2 and grid.ground:
            matrix = dct(np.eye(n), type=4, axis=0, norm="ortho")
        else:
            matrix = dst(np.eye(n), type=2, axis=0, norm="ortho")
        forward.append(cupy.asarray(matrix.T, order="C"))
    backward = [cupy.ascontiguousarray(m.T) for m in forward]          # the inverse of an orthogonal matrix
    inverse_eigen = cupy.asarray(grid._inverse_eigen)

    def solve(rhs):
        for matrix in forward:                                          # each product turns the axes by one: x y z, y z x, ...
            rhs = cupy.tensordot(rhs, matrix, axes=(0, 0))
        rhs = rhs * inverse_eigen
        for matrix in backward:
            rhs = cupy.tensordot(rhs, matrix, axes=(0, 0))
        return rhs

    return solve
