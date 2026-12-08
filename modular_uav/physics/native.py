"""Content-addressed build/load of the optional native CPU implementation.

The NumPy/SciPy implementation remains the numerical reference. Compilation
happens once in a temporary cache, never inside a measured physics window.
"""
import ctypes as ct
import hashlib
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

import numpy as np

_POINTER = np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
_LIB = None


def library():
    global _LIB
    if _LIB is not None:
        return _LIB
    source=Path(__file__).with_name('native_cpu.cpp')
    compiler=shlex.split(os.environ.get('CXX','c++'))
    flags=['-O3','-march=native','-std=c++17','-fopenmp','-fPIC','-shared','-fno-math-errno']
    signature=hashlib.sha256(source.read_bytes()+repr(compiler+flags).encode()).hexdigest()[:20]
    cache=Path(tempfile.gettempdir())/'modular_uav'/'native'
    cache.mkdir(parents=True,exist_ok=True)
    output=cache/f'cpu-{signature}.so'
    if not output.exists():
        temporary=output.with_suffix(f'.{os.getpid()}.so')
        result=subprocess.run(compiler+flags+[str(source),'-o',str(temporary)],capture_output=True,text=True)
        if result.returncode:
            raise RuntimeError('native CFD compilation failed; use ns_backend: numpy or install a C++/OpenMP compiler:\n'+result.stderr)
        temporary.replace(output)
    lib=ct.CDLL(str(output))
    i,d,p=ct.c_int,ct.c_double,_POINTER
    ip=np.ctypeslib.ndpointer(dtype=np.int64,flags='C_CONTIGUOUS')
    signatures={
        'mac_sample':[i,i,i,d,p,p,p,p,p,i,p,p],
        'mac_advect':[i,i,i,d,p,p,p,p,p,p,p,p,i,i],
        'mac_diffuse_force':[i,i,i,d,d,p,p,p,p,p,p,p,p,p,i,i],
        'mac_rhs':[i,i,i,d,i,p,p,p,p,i],
        'mac_project_apply':[i,i,i,d,i,i,p,p,p,p,i],
        'mac_stats':[i,i,i,d,d,i,p,p,p,p,p,p,p,p,i],
        'mac_deposit':[i,i,i,d,p,i,p,p,p,p,p,p,p,i],
        'mac_prolong':[i,i,ip,ip,p,p,p],
        'mac_restrict':[i]*11+[p,p],
        'mac_bounds':[i,i,i,p,p,p,p,d,ip,i],
        'mac_divergence_rms':[i,i,i,d,p,p,p,i],
    }
    for name,args in signatures.items():
        f=getattr(lib,name);f.argtypes=args;f.restype=None
    lib.mac_deposit.restype=ct.c_int
    lib.mac_divergence_rms.restype=ct.c_double
    _LIB=lib
    return lib
