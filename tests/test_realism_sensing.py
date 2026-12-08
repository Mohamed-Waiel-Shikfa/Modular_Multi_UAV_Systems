"""Realism layer, Task 4: IMU (BMI088 + firmware filters), positioning (mocap / Lighthouse / UWB) and the
per-module EKF. Unit level: the sensing classes are driven with a prescribed truth (no simulator), at
physics_hz, exactly as RealismPhysics.prepare calls them (imu.sample -> estimator.predict -> poll ->
update_pose). Targets: BMI088 flyer densities, firmware filter cut-offs (sensors_bmi088_bmp3xx.c),
RotorS bias walk, Crazyswarm/Gronauer mocap timing, Taffanel 2021 Lighthouse jitter and bias.
"""
import time

import numpy as np
import pytest
from scipy import signal
from scipy.spatial.transform import Rotation

from modular_uav.config.loader import load
from modular_uav.physics.realism import Kin
from modular_uav.sensing.bench import drive, hover_truth, taffanel_jitter, unit_vehicle
from modular_uav.sensing.estimator import Estimator
from modular_uav.sensing.imu import Imu
from modular_uav.sensing.positioning import Positioning
from modular_uav.utils.rng import Rng


def cfg(*extra):
    return load(["--scenario", "scenarios/hover/tetra.yaml", *extra])


def static_kin(t, n, z=1.0):
    return Kin(t, np.tile([0.0, 0.0, z], (n, 1)), np.zeros((n, 3)), np.tile(np.eye(3), (n, 1, 1)), np.zeros((n, 3)),
               np.zeros((n, 3)))


def imu_series(c, n, duration, kin_at=None, vibration=None):
    """Raw (pre-filter) and filtered IMU outputs, (steps, n, 3) each."""
    imu = Imu(c, unit_vehicle(n), Rng(c.seed).stream("imu"))
    dt, steps = 1.0 / c.physics_hz, int(round(duration * c.physics_hz))
    vib = np.zeros((n, 3)) if vibration is None else vibration
    raw_g, raw_a, g, a = (np.empty((steps, n, 3)) for _ in range(4))
    for k in range(steps):
        kin = static_kin(k * dt, n) if kin_at is None else kin_at(k * dt)
        g[k], a[k] = imu.sample(kin, vib, dt)
        raw_g[k], raw_a[k] = imu.raw_gyro, imu.raw_acc
    return raw_g, raw_a, g, a


def density(x, fs):
    """sqrt of the two-sided PSD over 20-400 Hz (Kalibr/RotorS convention: sigma_d = density sqrt(fs))."""
    f, p = signal.welch(x - x.mean(axis=0), fs=fs, nperseg=256, axis=0)
    band = (f > 20) & (f < 400)
    return float(np.sqrt(p[band].mean() / 2))


# ------------------------------------------------------------------------------------------------ IMU
def test_gyro_noise_density():
    c = cfg("--sensor_effects", "-imu_bias", "-imu_scale")
    raw_g, raw_a, _, _ = imu_series(c, 32, 2.0)
    assert density(raw_g, c.physics_hz) == pytest.approx(2.4e-4, rel=0.10)
    assert density(raw_a, c.physics_hz) == pytest.approx(2.3e-3, rel=0.10)


def test_firmware_filters():
    """-3 dB of the firmware biquads: gyro 80 Hz +- 5 Hz, accelerometer 30 Hz +- 3 Hz (sensors_bmi088_bmp3xx.c)."""
    c = cfg("--sensor_effects", "-imu_noise", "-imu_bias", "-imu_scale", "-pos_noise", "-pos_bias", "-imu_quantisation")

    def gain(f, channel):
        def kin_at(t):
            k = static_kin(t, 1)
            s = 0.5 * np.sin(2 * np.pi * f * t)
            if channel == "gyro":
                k.w[0, 0] = s
            else:
                k.acc[0, 0] = s
            return k
        _, _, g, a = imu_series(c, 1, 1.0, kin_at)
        y = (g if channel == "gyro" else a)[:, 0, 0]
        t = np.arange(len(y)) / c.physics_hz
        keep = t > 0.5
        basis = np.stack([np.sin(2 * np.pi * f * t), np.cos(2 * np.pi * f * t), np.ones_like(t)], axis=1)[keep]
        coef, *_ = np.linalg.lstsq(basis, y[keep], rcond=None)
        return np.hypot(coef[0], coef[1]) / 0.5

    half = 1 / np.sqrt(2)
    assert gain(75, "gyro") > half > gain(85, "gyro")
    assert gain(27, "acc") > half > gain(33, "acc")
    assert gain(5, "gyro") == pytest.approx(1.0, abs=0.02)


def test_bias_random_walk_growth():
    """var(b(T) - b(0)) = walk^2 T (RotorS ADIS16448 defaults)."""
    c = cfg("--sensor_effects", "-imu_noise", "-imu_scale", "-imu_quantisation", "-imu_filters")
    n, T = 400, 10.0
    imu = Imu(c, unit_vehicle(n), Rng(c.seed).stream("imu"))
    dt, steps = 1.0 / c.physics_hz, int(round(T * c.physics_hz))
    zero = np.zeros((n, 3))
    imu.sample(static_kin(0.0, n), zero, dt)
    g0, a0 = imu.raw_gyro.copy(), imu.raw_acc.copy()
    for k in range(1, steps + 1):
        imu.sample(static_kin(k * dt, n), zero, dt)
    assert np.var(imu.raw_gyro - g0) == pytest.approx(c.imu_gyro_bias_walk ** 2 * T, rel=0.15)
    assert np.var(imu.raw_acc - a0) == pytest.approx(c.imu_acc_bias_walk ** 2 * T, rel=0.15)


def test_turn_on_bias_and_calibration():
    """Residual gyro bias has the configured sigma; at rest the calibrated accelerometer reads 1 g in magnitude."""
    c = cfg("--sensor_effects", "-imu_noise", "-imu_quantisation", "-imu_filters")
    n = 2000
    imu = Imu(c, unit_vehicle(n), Rng(c.seed).stream("imu"))
    imu.sample(static_kin(0.0, n), np.zeros((n, 3)), 1.0 / c.physics_hz)
    assert np.std(imu.raw_gyro) == pytest.approx(c.imu_gyro_bias0, rel=0.1)
    assert np.allclose(np.linalg.norm(imu.raw_acc, axis=1), 9.8, atol=1e-3)
    assert np.std(imu.raw_acc[:, 0]) > 0.5 * c.imu_acc_bias0            # x/y offsets survive the 1 g calibration


def test_quantisation_and_saturation():
    c = cfg("--sensor_effects", "-imu_noise", "-imu_bias", "-imu_scale", "-pos_noise", "-pos_bias", "-imu_filters")
    lsb_g = 2 * np.radians(c.imu_gyro_range_dps) / 2 ** c.imu_bits

    def kin_at(t):
        k = static_kin(t, 2)
        k.w[0] = [0.0123, 0.0, 0.0]
        k.w[1] = [100.0, 0.0, 0.0]                                       # beyond 2000 deg/s
        return k
    raw_g, *_ = imu_series(c, 2, 0.01, kin_at)
    assert raw_g[-1, 0, 0] / lsb_g == pytest.approx(round(raw_g[-1, 0, 0] / lsb_g), abs=1e-9)
    assert abs(raw_g[-1, 0, 0] - 0.0123) <= lsb_g / 2 + 1e-12
    assert raw_g[-1, 1, 0] == pytest.approx(np.radians(c.imu_gyro_range_dps), rel=1e-3)


def test_vibration_adds_specific_force():
    c = cfg("--sensor_effects", "-imu_noise", "-imu_bias", "-imu_scale", "-pos_noise", "-pos_bias", "-imu_quantisation", "-imu_filters")
    v = unit_vehicle(1)
    _, raw_a, _, _ = imu_series(c, 1, 0.01, vibration=np.array([[0.01, 0.0, 0.0]]))
    assert raw_a[-1, 0, 0] == pytest.approx(0.01 / v.mass[0], rel=1e-9)
    c2 = cfg("--sensor_effects", "-imu_noise", "-imu_bias", "-imu_scale", "-pos_noise", "-pos_bias", "-imu_quantisation", "-imu_filters", "-imu_vibration")
    _, raw_a2, _, _ = imu_series(c2, 1, 0.01, vibration=np.array([[0.01, 0.0, 0.0]]))
    assert raw_a2[-1, 0, 0] == pytest.approx(0.0, abs=1e-12)


# ------------------------------------------------------------------------------------------------ positioning
def poll_static(c, points, duration):
    """-> list of (t_delivered, i, t_measured, pos, quat) from a Positioning watching static modules."""
    n = len(points)
    pos = Positioning(c, unit_vehicle(n), Rng(c.seed).stream("positioning"))
    dt, out = 1.0 / c.physics_hz, []
    for k in range(int(round(duration * c.physics_hz))):
        kin = static_kin(k * dt, n)
        kin.pos[:] = points
        out += [(k * dt, *m) for m in pos.poll(kin)]
    return out, pos


def test_mocap_rate_latency():
    c = cfg()
    n, T = 4, 3.0
    pts = np.tile([0.0, 0.0, 1.0], (n, 1))
    out, _ = poll_static(c, pts, T)
    assert c.positioning == "mocap"
    for i in range(n):
        mine = [m for m in out if m[1] == i]
        assert 0.95 * c.mocap_hz <= len(mine) / T <= 1.01 * c.mocap_hz + 1
        assert np.median(np.diff([m[2] for m in mine])) == pytest.approx(1 / c.mocap_hz, abs=1.1 / c.physics_hz)
    lat = np.array([m[0] - m[2] for m in out])
    assert lat.min() >= 0.015 and lat.max() <= 0.020
    jit = np.mean([taffanel_jitter(np.array([m[3] for m in out if m[1] == i])) for i in range(n)])
    assert 0.09e-3 <= jit <= 0.5e-3
    assert all(m[4] is not None and len(m[4]) == 4 for m in out)


def test_dropout_rate():
    n, T = 50, 2.0
    pts = np.tile([0.0, 0.0, 1.0], (n, 1))
    frames = n * T * 100
    out, _ = poll_static(cfg("--mocap_dropout", "0.2"), pts, T)
    assert len(out) / frames == pytest.approx(0.8, abs=0.025)
    out, _ = poll_static(cfg("--mocap_dropout", "0.2", "--sensor_effects", "-pos_dropouts"), pts, T)
    assert len(out) / frames == pytest.approx(1.0, abs=0.01)


def test_lighthouse_bias_band():
    """Mean Euclidean error 1-4 cm (Taffanel 2021), slowly varying in space, constant in time."""
    rng = np.random.default_rng(1)
    pts = rng.uniform([-2, -2, 0], [2, 2, 2], (200, 3))
    c = cfg("--positioning", "lighthouse")
    out, pos = poll_static(c, pts, 0.5)
    err = [np.linalg.norm(np.mean([m[3] for m in out if m[1] == i], axis=0) - pts[i]) for i in range(len(pts))]
    assert 0.01 <= np.mean(err) <= 0.04
    b = pos.bias_at(pts)
    assert np.max(np.linalg.norm(pos.bias_at(pts + [0.01, 0.0, 0.0]) - b, axis=1)) < 3e-3
    assert 25 <= sum(m[1] == 0 for m in out) / 0.5 <= 35                  # about 30 Hz
    out, _ = poll_static(cfg("--positioning", "lighthouse", "--sensor_effects", "-pos_bias"), pts, 0.5)
    err = [np.linalg.norm(np.mean([m[3] for m in out if m[1] == i], axis=0) - pts[i]) for i in range(len(pts))]
    assert np.mean(err) < 1e-3


def test_uwb_is_position_only():
    out, _ = poll_static(cfg("--positioning", "uwb"), np.array([[0.0, 0.0, 1.0]]), 0.5)
    assert out and all(m[4] is None for m in out)
    assert np.std([m[3][0] for m in out]) == pytest.approx(0.1, rel=0.3)


# ------------------------------------------------------------------------------------------------ estimator
def test_ekf_hover_jitter():
    """Taffanel 2021, Table III, as an experiment: a Crazyflie held still (specific force = +g, truth static),
    Lighthouse, the stock firmware EKF (9 states, the on-ground full-accelerometer branch). The estimate,
    logged at 100 Hz, has RMS successive-difference jitter in the measured EKF band, 0.7 (LH2) to 3.9 mm (LH1).
    With the default bias-estimating EKF the jitter is far smaller (asserted below 0.7 mm)."""
    c = cfg("--positioning", "lighthouse", "--ekf_acc_model", "full", "--ekf_acc_bias", "false")
    r = drive(c, 1, 20.0, hover_truth(1))
    keep = r["t"] > 2.0
    jit = taffanel_jitter(r["est_pos"][keep, 0])
    assert 0.7e-3 <= jit <= 3.9e-3
    r = drive(cfg("--positioning", "lighthouse"), 1, 20.0, hover_truth(1))
    assert taffanel_jitter(r["est_pos"][keep, 0]) < 0.7e-3


def test_ekf_tracks_through_dropout():
    """A 0.3 s positioning outage on a module moving at 0.5 m/s: the EKF dead-reckons on the IMU. The firmware
    EKF has no bias states, so the accelerometer offset b drifts the estimate by about b t^2 / 2 (2 cm at
    3 sigma of imu_acc_bias0); it re-converges once poses return."""
    c = cfg()
    v = np.array([[0.5, 0.0, 0.0]])
    r = drive(c, 1, 5.0, hover_truth(1, vel=v), gate=lambda t: not (2.0 <= t < 2.3))
    err = np.linalg.norm(r["est_pos"][:, 0] - r["true_pos"][:, 0], axis=1)
    assert np.all(np.isfinite(r["est_pos"]))
    before = (r["t"] > 1.5) & (r["t"] < 2.0)
    gap = (r["t"] >= 2.0) & (r["t"] < 2.3)
    drift = 0.5 * 3 * np.sqrt(2) * c.imu_acc_bias0 * 0.3 ** 2
    assert err[gap].max() < err[before].max() + drift
    assert err[r["t"] > 4.0].max() < err[before].max() + 5e-3


def test_ekf_lag_present():
    """Poses are fused as if current (firmware), so the estimate lags a 1 m/s ramp by about v x latency."""
    v = np.array([[1.0, 0.0, 0.0]])
    c = cfg("--sensor_effects", "-imu_noise", "-imu_bias", "-imu_scale", "-pos_noise", "-pos_bias")
    r = drive(c, 1, 5.0, hover_truth(1, vel=v))
    late = r["t"] > 3.0
    lag = np.mean(r["true_pos"][late, 0, 0] - r["est_pos"][late, 0, 0])
    assert 0.8 * c.mocap_latency <= lag <= 1.3 * c.mocap_latency
    r = drive(cfg("--sensor_effects", "-imu_noise", "-imu_bias", "-imu_scale", "-pos_noise", "-pos_bias", "-pos_latency"), 1, 5.0, hover_truth(1, vel=v))
    assert abs(np.mean(r["true_pos"][late, 0, 0] - r["est_pos"][late, 0, 0])) < 3e-3


def test_sensing_errors_disabled_gives_truth_after_convergence():
    c = cfg("--sensor_effects", "-imu_noise", "-imu_bias", "-imu_scale", "-pos_noise", "-pos_bias")
    R = Rotation.from_euler("z", 0.4).as_matrix()
    r = drive(c, 2, 5.0, hover_truth(2, pos=np.array([[0.3, -0.2, 1.0], [1.0, 1.0, 0.5]]), R=R))
    assert np.abs(r["est_pos"][-1] - r["true_pos"][-1]).max() < 5e-4
    assert np.abs(r["est_vel"][-1]).max() < 2e-3
    ang = Rotation.from_matrix(np.swapaxes(r["est_R"][-1], 1, 2) @ R).magnitude()
    assert ang.max() < 2e-3


def test_estimator_true_is_truth():
    """`true` passes kin through: the truth at the start of the last substep (one substep, 1/physics_hz, old)."""
    c = cfg("--sensing", "truth")
    r = drive(c, 1, 0.5, hover_truth(1, vel=np.array([[0.2, 0.0, 0.0]])))
    assert np.allclose(r["est_pos"], r["true_pos"] - [0.2 / c.physics_hz, 0.0, 0.0], atol=1e-12)


def test_attitude_reset_guard():
    """set_attitude turns a module instantly; the EKF re-initialises attitude from the next pose."""
    c = cfg()
    R1 = Rotation.from_euler("x", np.pi / 2).as_matrix()
    base = hover_truth(1)

    def truth(t):
        pos, vel, R, w, acc = base(t)
        return (pos, vel, R, w, acc) if t < 1.0 else (pos, vel, np.array([R1]), w, acc)
    r = drive(c, 1, 1.5, truth)
    est = r["est_R"][-1, 0]
    assert Rotation.from_matrix(est.T @ R1).magnitude() < 0.05
    assert np.abs(r["est_pos"][-1, 0] - r["true_pos"][-1, 0]).max() < 0.02


def test_seeded_and_reproducible():
    c = cfg()
    a = drive(c, 3, 1.0, hover_truth(3))
    b = drive(c, 3, 1.0, hover_truth(3))
    assert np.array_equal(a["est_pos"], b["est_pos"])
    d = drive(cfg("--seed", "5"), 3, 1.0, hover_truth(3))
    assert not np.array_equal(a["est_pos"], d["est_pos"])


def test_batched_cost_256():
    """Sensing for 256 modules: IMU + EKF predict + mocap fusion per substep stays cheap (batched, Numba)."""
    c = cfg()
    n = 256
    drive(c, n, 0.05, hover_truth(n))                                    # compile
    t0 = time.perf_counter()
    drive(c, n, 0.5, hover_truth(n), rec_hz=None)
    per_substep = (time.perf_counter() - t0) / (0.5 * c.physics_hz)
    assert per_substep < 1.5e-3
