"""Explicit FP32 OpenCL backend; grid/solid state exposed on the CPU stays FP64."""

import ctypes as ct
import hashlib
import os
import shlex
import subprocess
import tempfile
from pathlib import Path

import numpy as np

_LIB = None
_P = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")


def library():
    global _LIB
    if _LIB is not None:
        return _LIB
    folder = Path(__file__).parent
    files = [folder / "opencl_runtime.cpp", folder / "opencl_flow.cl", *sorted((folder / "vendor/CL").glob("*.h"))]
    digest = hashlib.sha256(b"".join(p.read_bytes() for p in files)).hexdigest()[:20]
    cache = Path(tempfile.gettempdir()) / "modular_uav" / "native"
    cache.mkdir(parents=True, exist_ok=True)
    os.environ.setdefault("MESA_SHADER_CACHE_DIR", str(cache / "mesa"))
    path = cache / f"opencl-{digest}.so"
    if not path.exists():
        temporary = path.with_suffix(f".{os.getpid()}.so")
        command = shlex.split(os.environ.get("CXX", "c++")) + [
            "-O3",
            "-std=c++17",
            "-shared",
            "-fPIC",
            "-I",
            str(folder / "vendor"),
            str(files[0]),
            "-lOpenCL",
            "-o",
            str(temporary),
        ]
        result = subprocess.run(command, capture_output=True, text=True)
        if result.returncode:
            raise RuntimeError("OpenCL runtime build failed:\n" + result.stderr)
        temporary.replace(path)
    lib = ct.CDLL(str(path))
    lib.gpu_create.argtypes = [ct.c_int] * 5 + [ct.c_double] * 3 + [_P] * 3 + [ct.c_char_p]
    lib.gpu_create.restype = ct.c_void_p
    lib.gpu_error.argtypes = []
    lib.gpu_error.restype = ct.c_char_p
    lib.gpu_device.argtypes = [ct.c_void_p]
    lib.gpu_device.restype = ct.c_char_p
    lib.gpu_advance.argtypes = [ct.c_void_p, ct.c_double, ct.c_int] + [_P] * 7
    lib.gpu_advance.restype = ct.c_int
    lib.gpu_peak.argtypes = [ct.c_void_p]
    lib.gpu_peak.restype = ct.c_double
    lib.gpu_profile_set.argtypes = [ct.c_void_p, ct.c_int]
    lib.gpu_profile_set.restype = None
    lib.gpu_profile_get.argtypes = [ct.c_void_p, _P]
    lib.gpu_profile_get.restype = None
    lib.gpu_destroy.argtypes = [ct.c_void_p]
    lib.gpu_destroy.restype = None
    _LIB = lib
    return lib


class OpenCLGrid:
    def __init__(self, grid):
        self.lib = library()
        eigen = np.ascontiguousarray(grid._inverse_eigen)
        source = Path(__file__).with_name("opencl_flow.cl").read_bytes()
        self.handle = self.lib.gpu_create(
            *grid.shape,
            int(grid.ground),
            int(grid.neumann),
            grid.h,
            grid.rho,
            grid.nu,
            grid.origin,
            grid.wind,
            eigen,
            source,
        )
        if not self.handle:
            raise RuntimeError(self.lib.gpu_error().decode())
        self.device = self.lib.gpu_device(self.handle).decode()

    def advance(self, dt, steps, velocity, source, pressure):
        if self.lib.gpu_advance(self.handle, dt, steps, *velocity, *source, pressure):
            raise RuntimeError(self.lib.gpu_error().decode())
        return self.lib.gpu_peak(self.handle)

    def enable_profile(self, enabled=True):
        self.lib.gpu_profile_set(self.handle, int(enabled))

    def profile(self):
        out = np.empty(11)
        self.lib.gpu_profile_get(self.handle, out)
        return out

    def close(self):
        if getattr(self, "handle", None):
            self.lib.gpu_destroy(self.handle)
            self.handle = None

    def __del__(self):
        self.close()
