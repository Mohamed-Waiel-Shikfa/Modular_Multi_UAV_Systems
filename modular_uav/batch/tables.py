"""Types and tables shared by all kernels. SI units; world frame z up, body frame x forward and z up.

Kernels are typed: a plain 0.5 is single precision, so constants of our physics are written f8(0.5). Large tables are
split by what changes: a struct of arrays per thing that moves, one row of parameters per flight."""
import os
from ctypes.util import find_library

import numpy as np
import warp as wp

f8, v3, v4, m33, quat = wp.float64, wp.vec3d, wp.vec4d, wp.mat33d, wp.quatd
G = f8(9.81)                               # m/s^2
wp.config.enable_backward = False          # no gradients: half the code to compile
wp.config.log_level = wp.LOG_ERROR         # a flight prints its own lines


def _start_quietly():
    """Warp's C++ part warns on the terminal when a computer has no NVIDIA driver, and has no switch for it."""
    terminal, nowhere = os.dup(2), os.open(os.devnull, os.O_WRONLY)
    os.dup2(nowhere, 2)
    try:
        wp.init()
    finally:
        os.dup2(terminal, 2)
        os.close(terminal)
        os.close(nowhere)


if find_library("cuda") is None:
    _start_quietly()
wp.set_device("cpu")                       # a flight lives on the processor, also on a computer with a card. Only a batch names the card


@wp.struct
class Bodies:
    """One row per module."""
    flight: wp.array(dtype=int)            # the flight it belongs to
    mass: wp.array(dtype=f8)               # kg
    J: wp.array(dtype=v3)                  # kg m^2, body axes
    pos: wp.array(dtype=v3)                # m, world
    vel: wp.array(dtype=v3)                # m/s, world
    q: wp.array(dtype=quat)                # body -> world, x y z w
    w: wp.array(dtype=v3)                  # rad/s, body
    R: wp.array(dtype=m33)                 # body -> world
    acc: wp.array(dtype=v3)                # m/s^2, world: change of vel over the last step
    before: wp.array(dtype=v3)             # m/s, vel a step ago
    force: wp.array(dtype=v3)              # N, world: everything but gravity, in this step
    torque: wp.array(dtype=v3)             # N m, world, about the centre of mass


def fill(struct, **columns):
    """A struct of arrays from numpy arrays, each in the type its field declares."""
    out = struct()
    for name, var in struct.vars.items():
        value = columns.pop(name)
        if isinstance(var.type, wp.array):
            value = np.asarray(value)
            inner = getattr(var.type.dtype, "_shape_", ())
            value = wp.array(np.ascontiguousarray(value), dtype=var.type.dtype) if value.size else \
                wp.zeros(value.shape[:value.ndim - len(inner)], dtype=var.type.dtype)
        setattr(out, name, value)
    assert not columns, f"{struct.__name__} has no {', '.join(columns)}"
    return out


def rows(struct, table):
    """One row of parameters per flight: a list of {field: value} -> array of the struct."""
    out = np.zeros(len(table), struct.numpy_dtype())
    for name in out.dtype.names:
        out[name] = [row[name] for row in table]
    return wp.array(out, dtype=struct)


def grips(pair, n):
    """Pairs (L, 2) of n things -> the pairs of each: rows first[i] to first[i + 1] of grip hold (pair, side) of thing i."""
    side, by = np.tile([0, 1], len(pair)), np.argsort(np.ravel(pair), kind="stable")
    return np.r_[0, np.cumsum(np.bincount(np.ravel(pair), minlength=n))], np.column_stack([np.repeat(np.arange(len(pair)), 2), side])[by]


@wp.func
def seconds(clock: wp.array(dtype=int), dt: f8):
    """Time of the step in hand. Divided by the rate, a whole number, so that it is the same number as in the simulator."""
    return f8(clock[0]) / wp.rint(f8(1.0) / dt)


@wp.func
def interp(x: f8, xs: wp.array(dtype=f8), ys: wp.array(dtype=f8), first: int, count: int):
    """np.interp on rows first .. first + count of a table whose xs rise."""
    if x <= xs[first]:
        return ys[first]
    if x >= xs[first + count - 1]:
        return ys[first + count - 1]
    lo, hi = int(first), int(first + count - 1)
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if xs[mid] <= x:
            lo = mid
        else:
            hi = mid
    return ys[lo] + (ys[hi] - ys[lo]) * (x - xs[lo]) / (xs[hi] - xs[lo])
