"""The way that a docked structure flies, planned before it is flown: a table with its place, speed, acceleration and heading at
every control step. The mission looks its target up there and does nothing else, one flight (dock/mission.py) and many at once
(batch/mission.py) alike, so another kind of way only needs another table.

Between two stops the way is a cubic spline through the points, and its knots say how much time each stretch gets. The structure
gets going and slows down over RAMP, so place, speed and acceleration never jump: a jump would become one in the rotors
(dock/mission.py, smooth). A stretch that asks for too much gets more time, and the others keep theirs.
World axes, x and y from the place where the structure docked. Units: m, s, rad.
"""
from typing import NamedTuple

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.signal import fftconvolve

G = 9.81                          # m/s^2
RAMP = 1.5                        # s, from rest to the speed of the way. Shorter ways take half their time
MAX_SPEED = 2.0                   # m/s, about twice the peak of the usual circle: no more than that on the long stretches
TILT_SHARE = 0.5                  # of max_tilt_deg: the other half is left to correct what blows the structure off its way
MAX_TURN = np.radians(90)         # rad/s
TURN_SHARE = 0.15                 # of the twist that rotors have in hover: roll, pitch and the lift come first
SHORTEST_TURN = 0.5               # s


class Path(NamedTuple):
    pos: np.ndarray               # (K, 3) m
    vel: np.ndarray               # (K, 3) m/s
    acc: np.ndarray               # (K, 3) m/s^2
    yaw: np.ndarray               # (K,) rad, 0: as it docked


def turning(mass, twist, inertia):
    """rad/s^2 that a structure can turn with. mass (N,) kg and twist (N,) m, torque per thrust of a rotor, of its modules;
    inertia: kg m^2 of the whole about z. The twist grows with the modules, the inertia also with the square of their distance,
    so a large structure turns slowly."""
    return TURN_SHARE * G * (mass @ twist) / inertia


def turn_time(angle, acc):
    """s, to turn by an angle (rad) from rest to rest along dock/mission.smooth."""
    return max(2 * abs(angle) / MAX_TURN, np.sqrt(2 * np.pi * abs(angle) / acc))


def _stretch(points, speed, pull, dt):
    """From rest to rest through points (n, 3) without a stop -> rows (K, 9) of place, speed and acceleration, and the direction of
    the way in each. pull: m/s^2, the most that it may ask for."""
    h = np.linalg.norm(np.diff(points, axis=0), axis=1) / speed                         # s, each piece at full speed
    h *= 1 - min(RAMP / h.sum(), 0.5)                                                   # so that the average is `speed` with the ramps
    for n in range(1000):
        way, end = CubicSpline(np.r_[0, np.cumsum(h)], points, bc_type="natural"), h.sum()
        ramp = min(RAMP, end)
        T = end + ramp
        t = np.minimum(np.arange(np.ceil(T / dt) + 1) * dt, T)
        x = np.minimum(np.minimum(t, T - t) / ramp, 1)                                  # 0 to 1 while it speeds up or slows down
        gone = np.where(x < 1, ramp * (x ** 2 / 2 + (np.cos(2 * np.pi * x) - 1) / (4 * np.pi ** 2)), np.minimum(t, T - t) - ramp / 2)
        first = t < T / 2
        u = np.where(first, gone, end - gone)                                           # s on the knots, and its rate and gain
        rate, gain = x - np.sin(2 * np.pi * x) / (2 * np.pi), np.where(first, 1, -1) * (1 - np.cos(2 * np.pi * x)) / ramp
        along = way(u, 1)
        vel, acc = along * rate[:, None], way(u, 2) * rate[:, None] ** 2 + along * gain[:, None]
        asks = np.maximum(np.linalg.norm(vel, axis=1) / MAX_SPEED, np.sqrt(np.linalg.norm(acc, axis=1) / pull))
        if asks.max() <= 1:
            break
        worst = np.zeros(len(h))
        np.maximum.at(worst, np.clip(np.searchsorted(way.x, u, "right") - 1, 0, len(h) - 1), asks)
        h *= np.clip(1.01 * (worst if n < 50 else asks.max()), 1, 1.5)                  # a piece at a time, or all if that goes round in circles
    vel[-1] = acc[-1] = 0
    return np.hstack([way(u), vel, acc]), along


def _headings(along, turn, dt):
    """The direction of the way, in place of its jumps a turn from rest to rest that begins half its time earlier -> (K + 2 extra,)
    and extra, how many steps the structure has to wait at both ends for it."""
    level = np.linalg.norm(along[:, :2], axis=1) > 0.1 * np.linalg.norm(along, axis=1)  # straight up is no direction
    last = np.maximum.accumulate(np.where(level, np.arange(len(along)), -1))
    yaw = np.unwrap(np.r_[0, np.where(last < 0, 0, np.arctan2(along[last, 1], along[last, 0]))])[1:]
    if not yaw.any():
        return yaw, 0
    n = SHORTEST_TURN / dt
    while True:
        half = int(n / 2)
        window = 1 - np.cos(2 * np.pi * np.arange(1, 2 * half + 2) / (2 * half + 2))
        turned = fftconvolve(np.r_[np.zeros(2 * half), yaw, np.full(2 * half, yaw[-1])], window / window.sum(), "valid")
        speed = np.diff(turned) / dt
        if np.abs(speed).max() <= MAX_TURN and np.abs(np.diff(speed)).max() / dt <= turn:
            turned[0], turned[-1] = 0, yaw[-1]
            return turned, half
        n *= 1.15


def plan(start, points, speed, pause, front, tilt_deg, turn, dt):
    """start (3,) and points (n, 3) m; speed: m/s, average; pause: s at each point, 0 flies through them; front: the front follows the
    way; tilt_deg: the most the controller tilts; turn: rad/s^2 (turning); dt: s of a control step."""
    points, pull = np.vstack([start, points]).astype(float), G * np.tan(np.radians(TILT_SHARE * tilt_deg))
    rows, along = [np.r_[points[0], np.zeros(6)][None]], [np.zeros((1, 3))]
    for some in zip(points, points[1:]) if pause else [points]:
        some = np.array(some)
        some = some[np.r_[True, np.any(np.diff(some, axis=0) != 0, axis=1)]]            # the same point twice is one
        if len(some) > 1:
            way, to = _stretch(some, speed, pull, dt)
            rows.append(way[1:])
            along.append(to[1:])
        wait = round(pause / dt)
        rows.append(np.repeat(rows[-1][-1:], wait, axis=0))
        along.append(np.repeat(along[-1][-1:], wait, axis=0))
    rows, along = np.vstack(rows), np.vstack(along)
    yaw = np.zeros(len(rows))
    if front:
        yaw, extra = _headings(along, turn, dt)
        rows = np.pad(rows, ((extra, extra), (0, 0)), "edge")
    return Path(rows[:, :3], rows[:, 3:6], rows[:, 6:], yaw)
