"""Engine-free drivers for the sensing benches and tests: a prescribed truth is fed to Imu, Positioning
and Estimator in the same order as RealismPhysics.prepare (sample -> predict -> poll -> update_pose),
one call per physics substep (dt = 1 / physics_hz, s). Frames: world z up; R body -> world; w body rad/s.
"""
import numpy as np

from modular_uav.physics.vehicle import YAW_SIGN, Vehicle
from modular_uav.sensing.estimator import Estimator
from modular_uav.sensing.imu import Imu
from modular_uav.sensing.positioning import Positioning
from modular_uav.utils.rng import Rng

CF2X_MASS = 0.027          # kg, bare Crazyflie 2.x (cf2x.urdf); only the IMU vibration term reads it


def unit_vehicle(n, mass=CF2X_MASS):
    """N nominal Crazyflie 2.x modules (only mass matters to the sensing layer)."""
    arm, kf = 0.0397, 3.16e-10 * (60 / (2 * np.pi)) ** 2
    xy = arm / np.sqrt(2) * np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]])
    return Vehicle(mass=np.full(n, float(mass)), J=np.tile(np.diag([1.4e-5, 1.4e-5, 2.17e-5]), (n, 1, 1)),
                   rotor_xy=np.tile(xy, (n, 1, 1)), yaw_sign=YAW_SIGN.copy(), kf=np.full(n, kf),
                   km=np.full(n, 7.94e-12 * (60 / (2 * np.pi)) ** 2), prop_radius=np.full(n, 0.0231),
                   arm=np.full(n, arm), max_omega=np.full(n, 21702.0 * 2 * np.pi / 60), scale=np.ones(n),
                   rods=tuple(np.zeros((0, 2, 3)) for _ in range(n)), rod_radius=np.zeros(n))


def hover_truth(n, pos=None, vel=None, R=None):
    """truth(t) -> (pos, vel, R, w, acc): N modules in hover (thrust = weight), moving at constant `vel`
    (N, 3) m/s from `pos` (N, 3) m (default (0, 0, 1)), attitude R (3, 3) body -> world, no rotation."""
    p0 = np.tile([0.0, 0.0, 1.0], (n, 1)) if pos is None else np.asarray(pos, float)
    v0 = np.zeros((n, 3)) if vel is None else np.asarray(vel, float)
    Rs = np.tile(np.eye(3) if R is None else np.asarray(R, float), (n, 1, 1))
    zero = np.zeros((n, 3))
    return lambda t: (p0 + v0 * t, v0.copy(), Rs.copy(), zero.copy(), zero.copy())


def taffanel_jitter(p):
    """RMS of successive 3-D differences of a position series (T, 3), m (Taffanel 2021, eq. 15)."""
    d = np.diff(np.asarray(p, float), axis=0)
    return float(np.sqrt(np.mean(np.sum(d * d, axis=1))))


def drive(cfg, n, duration, truth, rec_hz=100.0, gate=None, vibration=None):
    """Run the sensing pipeline for `duration` s on truth(t). gate(t) -> False drops the updates delivered
    at t (a forced outage). Records the estimate and truth at rec_hz (None: nothing recorded).
    -> dict t (K,), est_pos/est_vel/true_pos (K, N, 3), est_R (K, N, 3, 3)."""
    from modular_uav.physics.realism import Kin
    v, rng = unit_vehicle(n), Rng(cfg.seed)
    imu = Imu(cfg, v, rng.stream("imu"))
    posn = Positioning(cfg, v, rng.stream("positioning"))
    est = Estimator(cfg, v, rng.stream("estimator"))
    dt, steps = 1.0 / cfg.physics_hz, int(round(duration * cfg.physics_hz))
    vib = np.zeros((n, 3)) if vibration is None else vibration
    est.reset(Kin(0.0, *truth(0.0)))
    rec = {k: [] for k in ("t", "est_pos", "est_vel", "est_R", "true_pos")}
    last = -1
    for k in range(steps):
        t = k * dt
        kin = Kin(t, *truth(t))
        gyro, acc = imu.sample(kin, vib, dt)
        est.predict(gyro, acc, dt, kin)
        for i, t_meas, p, q in posn.poll(kin):
            if gate is None or gate(t):
                est.update_pose(i, t_meas, p, q)
        if rec_hz and int((t + dt) * rec_hz + 1e-9) != last:
            last = int((t + dt) * rec_hz + 1e-9)
            p, vel, R, _ = est.states()
            rec["t"].append(t + dt)
            rec["est_pos"].append(p)
            rec["est_vel"].append(vel)
            rec["est_R"].append(R)
            rec["true_pos"].append(truth(t + dt)[0])
    return {k: np.array(x) for k, x in rec.items()}
