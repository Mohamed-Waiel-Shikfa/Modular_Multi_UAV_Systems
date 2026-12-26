"""How well the simulator predicts a recorded flight, half a second at a time.

Every window starts from the recorded state and gets the recorded rotor speeds; then the simulator flies on its own and
is compared with the recording after 1, 2, ... samples. This is the protocol of Busetto et al. 2025 (arXiv 2512.14450).
Hundreds of windows fly side by side in one world, SPACING apart, so that no drone meets another.

World frame z up; body x forward, y left, z up. SI units; attitudes as quaternions x y z w, body to world. A prediction
is a dict of arrays (windows, horizon, 3 or 4) with the names of NAMES, and `start`, the sample each window begins at.
"""
from itertools import permutations

import numpy as np
from scipy.spatial.transform import Rotation

from modular_uav import sims
from modular_uav.models.drone import CORNERS, YAW_SIGN, G

NAMES = ("position", "velocity", "attitude", "rate")
FIELDS = dict(position="pos", velocity="vel", attitude="quat", rate="w")          # of a Flight
RPM = np.pi / 30                # rad/s per RPM
BATCH = 500                     # drones in one world
SPACING = 8.0                   # m between them: more than twice what one flies in half a second


# ------------------------------------------------------------------ predictors
def windows(flight, horizon, stride=1):
    return np.arange(0, len(flight.t) - horizon, stride)


def commanded_rpm(cfg, flight):
    """(T, 4) RPM the motors are asked for: the steady speed for the logged command at the logged battery voltage."""
    thrust = np.polynomial.polynomial.polyval(flight.duty * flight.battery[:, None], cfg.motor_thrust_coeffs)
    return np.sqrt(np.maximum(thrust, 0) / cfg.rotor_kf)


def predict(cfg, flight, horizon=50, stride=1, attitude="simulated", commands=False):
    """The simulator's prediction, and `rpm`, the speed of its rotors. An input holds until the next sample.

    attitude  simulated  the simulator flies on its own
              held       the turn rate stays what it was at the start, as in the benchmark's own physics model
              recorded   attitude and turn rate are put back to the recorded ones, so only errors of the forces count
    commands  False: the measured rotor speeds go in, and motor lag must be off
              True: the logged motor commands go in, and the simulator's motors turn them into speeds"""
    start, speed = windows(flight, horizon, stride), flight.speed / RPM
    ask = commanded_rpm(cfg, flight) if commands else speed
    out = {k: np.empty((len(start), horizon, 4 if k in ("attitude", "rpm") else 3)) for k in (*NAMES, "rpm")}
    n = min(BATCH, len(start))
    side = int(np.ceil(np.sqrt(n)))
    away = SPACING * np.column_stack([np.arange(n) % side, np.arange(n) // side, np.zeros(n)])
    sim = sims.make(cfg, away + [0, 0, 1.0])
    try:
        for lo in range(0, len(start), n):
            s = np.resize(start[lo:lo + n], n)                      # the last batch is filled up and cut again below
            keep = min(n, len(start) - lo)
            first = Rotation.from_quat(flight.quat[s])
            sim.place(flight.pos[s] + away, flight.vel[s], first.as_matrix(), flight.w[s], speed[s])
            for h in range(horizon):
                sim.step(ask[s + h])
                rpm = sim.result.rpm
                pos, vel, R, w = sim.true_states()
                if attitude != "simulated":
                    turn, w = ((first * Rotation.from_rotvec((flight.t[s + h + 1] - flight.t[s])[:, None] * flight.w[s]),
                                flight.w[s]) if attitude == "held" else
                               (Rotation.from_quat(flight.quat[s + h + 1]), flight.w[s + h + 1]))
                    R = turn.as_matrix()
                    sim.place(pos, vel, R, w, rpm)
                for k, x in zip(out, (pos - away, vel, Rotation.from_matrix(R).as_quat(), w, rpm)):
                    out[k][lo:lo + keep, h] = x[:keep]
    finally:
        sim.close()
    return dict(out, start=start)


def unchanged(flight, horizon, stride=1):
    """The benchmark's naive reference: nothing changes."""
    s = windows(flight, horizon, stride)
    return {k: np.repeat(getattr(flight, f)[s][:, None], horizon, axis=1) for k, f in FIELDS.items()} | dict(start=s)


def from_sensors(flight, horizon, stride=1):
    """What perfect forces and torques would predict: the recorded accelerometer, turned by the recorded attitude, and
    the recorded gyro, integrated from the start of each window. What is left is the recording's own inconsistency."""
    s, dt = windows(flight, horizon, stride), np.diff(flight.t)[:, None]
    middle = lambda x: (x[:-1] + x[1:]) / 2 * dt
    total = lambda x: np.vstack([np.zeros((1, 3)), np.cumsum(x, axis=0)])
    speed_up = total(middle(Rotation.from_quat(flight.quat).apply(flight.acc) - [0, 0, G]))
    way = total(middle(speed_up))
    relative = Rotation.from_rotvec(middle(flight.w))
    turn, attitude = Rotation.from_quat(flight.quat[s]), []
    for h in range(horizon):
        turn = turn * relative[s + h]
        attitude.append(turn.as_quat())
    after = s[:, None] + np.arange(1, horizon + 1)
    passed = (flight.t[after] - flight.t[s][:, None])[..., None]
    v0, u0 = flight.vel[s][:, None], speed_up[s][:, None]
    return dict(position=flight.pos[s][:, None] + (v0 - u0) * passed + way[after] - way[s][:, None],
                velocity=v0 + speed_up[after] - u0, attitude=np.stack(attitude, 1), rate=flight.w[after], start=s)


# ------------------------------------------------------------------ errors
def _distance(name, truth, guess):
    if name == "attitude":                         # the angle of the turn between the two, rad
        return (Rotation.from_quat(truth).inv() * Rotation.from_quat(guess)).magnitude()
    return np.linalg.norm(truth - guess, axis=-1)


def errors(flights, predictions, stacked=False):
    """{name: (horizon,)}: mean distance between prediction and recording after 1, 2, ... samples, over every window.

    stacked: as the benchmark's own code takes them. It stacks the windows of all runs and then shifts the truth, so at
    horizon h the last h - 1 windows of a run are compared with the start of the next one. That adds about 2 % to its
    published table, so a comparison with that table needs it too. Every window must be there (stride 1)."""
    horizon, out = predictions[0]["position"].shape[1], {}
    for name, field in FIELDS.items():
        guess = np.concatenate([p[name] for p in predictions])
        truth = lambda h: np.concatenate([getattr(f, field)[p["start"] + h + 1] for f, p in zip(flights, predictions)])
        if stacked:
            first = truth(0)
            out[name] = np.array([_distance(name, first[h:], guess[:len(guess) - h, h]).mean() for h in range(horizon)])
        else:
            out[name] = np.array([_distance(name, truth(h), guess[:, h]).mean() for h in range(horizon)])
    return out


# ------------------------------------------------------------------ what the flights say about the drone
SPAN = 5                        # samples over which a change of the turn rate is explained, 50 ms
FAST, SLOW = (3.0, 15.0), 2.0   # Hz: where the rotors' own torque dominates, and below which the rest shows


def _solve(X, y):
    """Least squares, and the share of y that it explains."""
    c, *_ = np.linalg.lstsq(X, y, rcond=None)
    return c, float(1 - ((y - X @ c) ** 2).sum() / ((y - y.mean()) ** 2).sum())


def _stack(flights, f):
    return np.concatenate([f(x) for x in flights])


def _signals(flights):
    """fast, slow: filters; summed: of a load over SPAN samples, times dt; change: of a rate over the same samples."""
    from scipy.signal import butter, filtfilt
    rate = 1 / float(np.median(np.diff(flights[0].t)))
    fast = lambda x: filtfilt(*butter(2, FAST, "band", fs=rate), x, axis=0)
    slow = lambda x: filtfilt(*butter(2, SLOW, fs=rate), x, axis=0)[SPAN * 5:-SPAN * 5]
    summed = lambda x: np.stack([x[k:len(x) - SPAN + k] for k in range(SPAN)]).sum(0) / rate
    change = lambda x: x[SPAN:] - x[:-SPAN]
    return fast, slow, summed, change


def motor_orders(flights):
    """[(order, share)], best first: how much of the fast changes of the turn rate each of the 24 orders of the four
    motors explains, with our positions and turning directions of the rotors. order[k] is the recorded motor that sits
    where our motor k is. The share is the mean over the three axes; an axis that would need a negative inertia
    counts as 0."""
    fast, _, summed, change = _signals(flights)
    rate = [_stack(flights, lambda f: fast(change(f.w[:, k]))) for k in range(3)]
    push = _stack(flights, lambda f: fast(summed(f.speed ** 2)))
    spin = _stack(flights, lambda f: fast(change(f.speed)))
    out = []
    for order in permutations(range(4)):
        P, S, shares = push[:, order], spin[:, order], []
        for X, y in (((P @ CORNERS[:, 1])[:, None], rate[0]), ((-P @ CORNERS[:, 0])[:, None], rate[1]),
                     (np.column_stack([P @ YAW_SIGN, S @ YAW_SIGN]), rate[2])):
            c, share = _solve(X, y)
            shares.append(share if (c > 0).all() else 0.0)
        out.append((order, float(np.mean(shares))))
    return sorted(out, key=lambda x: -x[1])


def _slow_torques(cfg, flights, kf, J):
    """[(rest, blown)] about x and y, below 2 Hz and without their mean: the torque that the rotors' thrust does not
    explain, and airspeed times rotor speed across that axis, which the tilting moment is proportional to."""
    _, slow, summed, change = _signals(flights)
    arm, centred, out = cfg.drone_arm / np.sqrt(2) * CORNERS, lambda x: x - x.mean(), []
    air = lambda f: Rotation.from_quat(f.quat).inv().apply(f.vel)
    for k, lever, other, sign in ((0, kf * arm[:, 1], 1, 1), (1, -kf * arm[:, 0], 0, -1)):
        out.append((_stack(flights, lambda f: centred(slow(J[k] * change(f.w[:, k]) + summed(np.cross(f.w, f.w * J)[:, k])
                                                           - summed(f.speed ** 2 @ lever)))),
                    _stack(flights, lambda f: centred(slow(summed(sign * air(f)[:, other] * f.speed.sum(1)))))))
    return out


def tilting_share(cfg, fitted, flights):
    """How much of the slow torque that the rotors do not explain in these flights is a tilting moment, with the
    constants `fitted` to others."""
    torques = _slow_torques(cfg, flights, fitted["rotor_kf"] / RPM ** 2, np.array(fitted["drone_inertia"]))
    left, all_ = (sum((r ** 2).sum() for r in rows) for rows in (
        [rest - fitted["aero_flap_k"] * blown for rest, blown in torques], [rest for rest, _ in torques]))
    return float(1 - left / all_)


def fit(cfg, flights):
    """The drone's constants that suit these flights best, each by least squares from the measured accelerations, with
    the mass and the twist per thrust as given. {setting: value}

    Thrust and sideways drag: from the accelerometer.
    Inertia: from the change of the turn rate over SPAN samples against the summed torque of the rotors, between 3 and
    15 Hz. Slower changes would mislead: there the controller works against torques the model may lack, so the rotors'
    torque and the missing one cancel. About the upward axis only ratios can be seen; the twist per thrust is trusted.
    Tilting moment (aero_flap_k): what is left of the torque below 2 Hz, against airspeed times rotor speed."""
    fast, _, summed, change = _signals(flights)
    m, arm = cfg.drone_mass, cfg.drone_arm / np.sqrt(2) * CORNERS
    stack = lambda f: _stack(flights, f)
    air = lambda f: Rotation.from_quat(f.quat).inv().apply(f.vel)            # airspeed in the body frame, in still air
    total = lambda f: f.speed.sum(1)
    (kf,), _ = _solve(stack(lambda f: (f.speed ** 2).sum(1))[:, None], m * stack(lambda f: f.acc)[:, 2])
    (kd,), _ = _solve(stack(lambda f: (-air(f)[:, :2] * total(f)[:, None]).ravel())[:, None],
                      m * stack(lambda f: f.acc[:, :2].ravel()))
    levers, J = (kf * arm[:, 1], -kf * arm[:, 0]), []                        # torque per squared speed, about x and y
    for k, lever in enumerate(levers):
        (c,), _ = _solve(stack(lambda f: fast(summed(f.speed ** 2 @ lever)))[:, None],
                         stack(lambda f: fast(change(f.w[:, k]))))
        J.append(float(1 / c))
    X = stack(lambda f: fast(np.column_stack([summed(f.speed ** 2 @ YAW_SIGN), change(f.speed @ YAW_SIGN)])))
    (twist, spin_up), _ = _solve(X, stack(lambda f: fast(change(f.w[:, 2]))))
    J = np.array([*J, float(cfg.rotor_km / RPM ** 2 / twist)])
    flap = [float(_solve(blown[:, None], rest)[0][0]) for rest, blown in _slow_torques(cfg, flights, kf, J)]
    return dict(rotor_kf=float(kf) * RPM ** 2, aero_rotor_drag_kd=float(kd), drone_inertia=J.tolist(),
                rotor_inertia_jr=float(spin_up * J[2]), aero_flap_k=float(np.mean(flap)))
