"""IMU (BMI088 + firmware filters), positioning (mocap / Lighthouse / UWB) and the EKF of every module, on a test stand
(evidence/benches.py) that moves the modules as it is told. Targets: BMI088 flyer densities, firmware filter cut-offs
(sensors_bmi088_bmp3xx.c), RotorS bias walk, Crazyswarm/Gronauer mocap timing, Taffanel 2021 Lighthouse jitter and bias.
"""
import time

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from modular_uav.config.loader import load
from modular_uav.evidence.benches import Stand, bench_imu_hover, bench_imu_static, jitter, raw, sensors_only
from modular_uav.models.drone import G
from modular_uav.sensing.positioning import Positioning
from modular_uav.utils.rng import Rng

CLEAN = ["-imu_noise", "-imu_bias", "-imu_scale", "-pos_noise", "-pos_bias"]
UP = [0.0, 0.0, 0.0, 1.0]


def stand(*settings, n=1, pos=None, off=(), **state):
    """n modules in hover, 1 m up, that only their sensors act on. off: sensor effects to leave out."""
    c = load(["--scenario", "scenarios/hover/tetra.yaml", *settings, *(["--sensor_effects", *off] if off else [])])
    return Stand(sensors_only(c), np.tile([0.0, 0.0, 1.0], (n, 1)) if pos is None else pos, **state)


def believed(s):
    return s.states()[0].copy()                                                          # (N, 3) m


# ------------------------------------------------------------------------------------------------ IMU
def test_noise_densities():
    c = load(["--scenario", "scenarios/hover/tetra.yaml", "--sensor_effects", "-imu_bias", "-imu_scale"])
    r = bench_imu_static(c)
    assert r["value"] == pytest.approx(2.4e-4, rel=0.10) and r["series"]["acc_density_value"] == pytest.approx(2.3e-3, rel=0.10)


def test_firmware_filters():
    """-3 dB of the firmware biquads: gyro 80 Hz +- 5 Hz, accelerometer 30 Hz +- 3 Hz (sensors_bmi088_bmp3xx.c)."""
    def gain(f, sensor):
        s, a = stand(off=[*CLEAN, "-imu_quantisation"]), 2 * np.pi * f

        def move(t):                                          # turns, or speeds up, like 0.5 sin(a t)
            if sensor == "gyro":
                return s.at[0], UP, 0, [[0.5 * np.sin(a * t), 0, 0]]
            return s.at[0], UP, [[-0.5 / a * np.cos(a * t), 0, 0]], 0
        y = s.run(1.0, move=move, read=lambda s: getattr(s.result, sensor)[0, 0])
        t = np.arange(len(y)) / s.freq
        basis = np.stack([np.sin(a * t), np.cos(a * t), np.ones_like(t)], axis=1)[t > 0.5]
        return np.hypot(*np.linalg.lstsq(basis, y[t > 0.5], rcond=None)[0][:2]) / 0.5
    half = 1 / np.sqrt(2)
    assert gain(75, "gyro") > half > gain(85, "gyro") and gain(27, "acc") > half > gain(33, "acc")
    assert gain(5, "gyro") == pytest.approx(1.0, abs=0.02)


def test_bias_random_walk_growth():
    """var(b(T) - b(0)) = walk^2 T (RotorS ADIS16448 defaults)."""
    s, T = stand(n=400, off=["-imu_noise", "-imu_scale", "-imu_quantisation"]), 10.0
    first = s.run(1 / s.freq, read=raw)[0]
    s.run(T)
    gyro, acc = raw(s) - first
    assert np.var(gyro) == pytest.approx(s.cfg.imu_gyro_bias_walk ** 2 * T, rel=0.15)
    assert np.var(acc) == pytest.approx(s.cfg.imu_acc_bias_walk ** 2 * T, rel=0.15)


def test_turn_on_bias_and_calibration():
    """Residual gyro bias has the configured sigma; at rest the calibrated accelerometer reads 1 g in magnitude."""
    s = stand(n=2000, off=["-imu_noise", "-imu_quantisation"])
    s.run(1 / s.freq)
    gyro, acc = raw(s)
    assert np.std(gyro) == pytest.approx(s.cfg.imu_gyro_bias0, rel=0.1)
    assert np.allclose(np.linalg.norm(acc, axis=1), G, atol=1e-3) and np.std(acc[:, 0]) > 0.5 * s.cfg.imu_acc_bias0      # x and y offsets survive


def test_quantisation_and_saturation():
    s = stand(n=2, off=CLEAN, w=[[0.0123, 0, 0], [100.0, 0, 0]])                          # the second is beyond 2000 deg/s
    s.run(0.01)
    small, large = raw(s)[0][:, 0]
    step = 2 * np.radians(s.cfg.imu_gyro_range_dps) / 2 ** s.cfg.imu_bits
    assert small / step == pytest.approx(round(small / step), abs=1e-9) and abs(small - 0.0123) <= step / 2 + 1e-12
    assert large == pytest.approx(np.radians(s.cfg.imu_gyro_range_dps), rel=1e-3)


def test_hover_vibration_comes_from_rotor_imbalance():
    """The scorecard entry 'IMU in hover' measures vibration, not the controller. The sensor can leave it out."""
    c = lambda *flags: load(["--scenario", "scenarios/hover/tetra.yaml", "--sim", "mujoco", "--rise_t", "1", *flags])    # noqa: E731
    shaken, balanced, blind = (bench_imu_hover(c(*flags), duration=0.5)["value"] for flags in
                               ((), ("--actuator_effects", "-imbalance"), ("--sensor_effects", "-imu_vibration")))
    assert shaken > 1.0 and balanced < 0.2 and blind < 0.2                               # m/s^2


# ------------------------------------------------------------------------------------------------ positioning
def measurements(s, seconds):
    """-> [(module, taken at s, arrives at s, position m, step in which it was used)] of still modules."""
    t, out, used = s.physics.sensors, [], {}

    def read(s):
        for i, (sent, done) in enumerate(zip(t.sent.numpy(), t.read.numpy())):
            if sent > used.get(i, [0, 0])[0]:
                n = (sent - 1) % t.arrives.shape[1]
                out.append((i, (s.steps - 1) / s.freq, t.arrives.numpy()[i, n], t.seen_at.numpy()[i, n].copy()))
            used[i] = sent, done
        return t.read.numpy().copy()
    arrived = s.run(seconds, read=read)
    return out, arrived


def test_mocap_rate_latency_and_jitter():
    n, T = 4, 3.0
    s = stand(n=n)
    out, arrived = measurements(s, T)
    assert s.cfg.positioning == "mocap"
    for i in range(n):
        mine = [m for m in out if m[0] == i]
        assert 0.95 * s.cfg.mocap_hz <= len(mine) / T <= 1.01 * s.cfg.mocap_hz + 1
        assert np.median(np.diff([m[1] for m in mine])) == pytest.approx(1 / s.cfg.mocap_hz, abs=1.1 / s.freq)
        assert 0.09e-3 <= jitter([m[3] for m in mine]) <= 0.5e-3
        used = np.flatnonzero(np.diff(arrived[:, i])) + 1                                # steps in which the filter got one
        late = used / s.freq - np.array([m[1] for m in mine])[:len(used)]
        assert late.min() >= 0.015 - 1e-9 and late.max() <= 0.020


def test_dropout_rate():
    n, T = 50, 2.0
    for off, share, near in (((), 0.8, 0.025), (["-pos_dropouts"], 1.0, 0.01)):
        out, _ = measurements(stand("--mocap_dropout", "0.2", n=n, off=off), T)
        assert len(out) / (n * T * 100) == pytest.approx(share, abs=near)


def test_lighthouse_bias_band():
    """Mean Euclidean error 1-4 cm (Taffanel 2021), slowly varying in space, constant in time."""
    pts = np.random.default_rng(1).uniform([-2, -2, 0.2], [2, 2, 2], (200, 3))
    for off, low, high in (((), 0.01, 0.04), (["-pos_bias"], 0, 1e-3)):
        s = stand("--positioning", "lighthouse", pos=pts, off=off)
        out, _ = measurements(s, 0.5)
        err = [np.linalg.norm(np.mean([m[3] for m in out if m[0] == i], axis=0) - pts[i]) for i in range(len(pts))]
        assert low <= np.mean(err) <= high and 25 <= sum(m[0] == 0 for m in out) / 0.5 <= 35     # about 30 Hz
    field = Positioning(stand("--positioning", "lighthouse").cfg, s.vehicle, Rng(0).stream("positioning"))
    assert np.max(np.linalg.norm(field.bias_at(pts + [0.01, 0.0, 0.0]) - field.bias_at(pts), axis=1)) < 3e-3


def test_uwb_measures_the_position_only():
    """Ten centimetres off, and no attitude: a module that is suddenly turned does not notice."""
    s = stand("--positioning", "uwb")
    out, _ = measurements(s, 1.0)
    assert np.std([m[3][0] for m in out]) == pytest.approx(0.1, rel=0.3)
    s.at[1][:] = Rotation.from_euler("x", 90, degrees=True).as_quat()
    s.run(0.5)
    assert Rotation.from_matrix(s.states()[2][0]).magnitude() < 0.3


# ------------------------------------------------------------------------------------------------ estimator
def test_ekf_hover_jitter():
    """Taffanel 2021, Table III, as an experiment: a Crazyflie held still (specific force = +g, truth static),
    Lighthouse, the stock firmware EKF (9 states, the on-ground full-accelerometer branch). The estimate,
    logged at 100 Hz, has RMS successive-difference jitter in the measured EKF band, 0.7 (LH2) to 3.9 mm (LH1).
    With the default bias-estimating EKF the jitter is far smaller (asserted below 0.7 mm)."""
    def of(*settings):
        s = stand("--positioning", "lighthouse", *settings)
        p = s.run(20.0, read=believed)[:, 0]
        return jitter(p[(np.arange(200, 2000) * s.freq / 100).astype(int)])
    assert 0.7e-3 <= of("--ekf_acc_model", "full", "--ekf_acc_bias", "false") <= 3.9e-3
    assert of() < 0.7e-3


def off_by(s, v, seconds):
    """(steps, 3) m, estimate minus truth of a module that flies at a constant velocity v (m/s) along x."""
    return s.run(seconds, move=lambda t: ([[v * t, 0, 1]], UP, [[v, 0, 0]], 0), read=lambda s: believed(s)[0] - s.at[0][0])


def test_ekf_tracks_through_an_outage():
    """A 0.3 s positioning outage on a module moving at 0.5 m/s: the EKF dead-reckons on the IMU. The firmware
    EKF has no bias states, so the accelerometer offset b drifts the estimate by about b t^2 / 2 (2 cm at
    3 sigma of imu_acc_bias0); it re-converges once poses return."""
    s = stand(vel=[[0.5, 0, 0]])

    def outage(s):
        if s.steps == 2 * s.freq:
            s.physics.sensors.due.numpy()[:] = 2.3
        return np.linalg.norm(believed(s)[0] - s.at[0][0])
    err = s.run(5.0, move=lambda t: ([[0.5 * t, 0, 1]], UP, [[0.5, 0, 0]], 0), read=outage)
    t = np.arange(len(err)) / s.freq
    before, drift = err[(t > 1.5) & (t < 2.0)].max(), 0.5 * 3 * np.sqrt(2) * s.cfg.imu_acc_bias0 * 0.3 ** 2
    assert err[(t >= 2.0) & (t < 2.3)].max() < before + drift and err[t > 4.0].max() < before + 5e-3


def test_ekf_lag_present():
    """Poses are fused as if current (firmware), so the estimate lags a 1 m/s ramp by about v x latency."""
    s = stand(off=CLEAN, vel=[[1.0, 0, 0]])
    late = -off_by(s, 1.0, 5.0)[3 * s.freq:, 0].mean()
    assert 0.8 * s.cfg.mocap_latency <= late <= 1.3 * s.cfg.mocap_latency
    assert abs(off_by(stand(off=[*CLEAN, "-pos_latency"], vel=[[1.0, 0, 0]]), 1.0, 5.0)[3 * s.freq:, 0].mean()) < 3e-3


def test_without_errors_the_estimate_is_the_truth():
    R = Rotation.from_euler("z", 0.4).as_matrix()
    s = stand(off=CLEAN, pos=np.array([[0.3, -0.2, 1.0], [1.0, 1.0, 0.5]]), R=[R, R])
    s.run(5.0)
    pos, vel, attitude, _ = s.states()
    assert np.abs(pos - s.at[0]).max() < 5e-4 and np.abs(vel).max() < 2e-3
    assert Rotation.from_matrix(np.swapaxes(attitude, 1, 2) @ R).magnitude().max() < 2e-3


def test_attitude_reset_guard():
    """set_attitude turns a module instantly; the EKF re-initialises attitude from the next pose."""
    s, turned = stand(), Rotation.from_euler("x", 90, degrees=True)
    s.run(1.0)
    s.at[1][:] = turned.as_quat()
    s.run(0.5)
    pos, _, R, _ = s.states()
    assert Rotation.from_matrix(R[0].T @ turned.as_matrix()).magnitude() < 0.05 and np.abs(pos - s.at[0]).max() < 0.02


def test_a_module_turned_by_its_latch_knows_where_it_is():
    """The turn at the snap takes no time. The filters, the estimate and the poses on their way turn along. If they did not, the module
    would take gravity for a push to the side until the next pose arrives."""
    turned = Rotation.from_euler("x", 55, degrees=True).as_quat()

    def lost(told):
        """m, how far off the module believes to be in the half second after the turn."""
        s = stand(off=CLEAN)
        s.run(1.0)
        if told:
            s.physics.turn(0, UP, turned)
        s.at[1][:] = turned
        return np.abs(np.array(s.run(0.5, read=believed)) - s.at[0]).max()

    assert lost(told=True) < 5e-4 and lost(told=False) > 5e-3


def test_seeded_and_reproducible():
    a, b, c = (stand("--seed", seed, n=3).run(1.0, read=believed) for seed in ("0", "0", "5"))
    assert np.array_equal(a, b) and not np.array_equal(a, c)


@pytest.mark.timing
def test_cost_of_256_modules():
    """The physics of 256 modules without air, with IMU, EKF and mocap, stays cheap on one core."""
    s = stand(n=256)
    s.run(0.05)
    t0 = time.perf_counter()
    s.run(0.25)
    assert (time.perf_counter() - t0) / (0.25 * s.freq) < 5e-3
