"""Motors and battery: lag, PWM path, battery, unit spread, rotor inertia, imbalance, thrust noise, Froude scaling.

On a test stand (evidence/benches.py): bare drones that nothing moves, at the speed of the physics."""
import numpy as np
import pytest

from modular_uav.config.loader import load
from modular_uav.evidence import benches
from modular_uav.evidence.benches import Stand, motors_only, thrust
from modular_uav.models.drone import YAW_SIGN, G
from modular_uav.physics import actuators as act
from modular_uav.physics.vehicle import RPM, bench_vehicle


def cfg_of(*flags):
    return load(["--scenario", "scenarios/hover/tetra.yaml", *flags])


def stand(*off, n=1, k=1, settings=(), **state):
    """n bare drones with every motor effect but the random ones, and without those named `off`."""
    c = motors_only(cfg_of(*settings), *off)
    c.drone_scale = str(k)
    return Stand(c, np.column_stack([np.arange(n), np.zeros(n), np.ones(n)]), **state)


def speed(s):
    return s.physics.motors.omega.numpy().copy()                                       # (N, 4) rad/s


def given(s):
    return s.result.thrust                                                             # (N, 4) N


def crossing(series, level, dt):
    """s, when a series crosses level (linear interpolation between samples)."""
    s = np.asarray(series) - level
    k = int(np.argmax(np.sign(s) != np.sign(s[0])))
    return (k - 1 + s[k - 1] / (s[k - 1] - s[k])) * dt


def step_response(k):
    s = stand("battery", k=k)
    dt, lo, hi = 1 / s.freq, thrust(s, 0.04 * k ** 3), thrust(s, 0.10 * k ** 3)
    w0 = s.run(3 * k ** 0.5, lo, speed)[-1, 0, 0]
    up = s.run(1.5 * k ** 0.5, hi, speed)[:, 0, 0]
    down = s.run(3 * k ** 0.5, lo, speed)[:, 0, 0]
    return crossing(np.r_[w0, up], w0 + 0.632 * (up[-1] - w0), dt), crossing(np.r_[up[-1], down], up[-1] + 0.632 * (down[-1] - up[-1]), dt)


def test_motor_step_time_constant_and_froude_scaling():
    """72 ms to spin up, longer to spin down; times scale as sqrt(k), so a k = 4 module's motor is twice as slow."""
    (rise, fall), (rise4, fall4) = step_response(1), step_response(4)
    assert abs(rise - 0.072) < 0.002 and fall > rise
    assert rise4 / rise == pytest.approx(2.0, rel=0.03) and fall4 / fall == pytest.approx(2.0, rel=0.05)
    s = stand("battery", "pwm", k=4)                                                   # and it still gets the thrust it commands, x k^3
    assert np.allclose(s.run(4.0, thrust(s, 0.07 * 64), given)[-1], 0.07 * 64, rtol=1e-6)


def test_steady_thrust_equals_command():
    """Nominal battery, no spread, no noise, no quantisation: thrust = what the controller asked for, also as v_bat sags."""
    s, T = stand("pwm", n=5), np.array([0.02, 0.05, 0.0735, 0.1, 0.12])
    assert np.allclose(s.run(3.0, thrust(s, T), given)[-1], T[:, None], rtol=1e-6)


def test_pwm_quantisation():
    s = stand("motor_lag", "battery", n=2000)
    T = s.run(1 / s.freq, thrust(s, np.linspace(0, 0.15, 2000)), given)[-1]
    assert 100 < len(np.unique(np.round(T, 12))) <= 256
    hover = 0.030 * G / 4                                                              # one 8-bit step is about 1 % of it
    steps = np.diff(np.unique(np.round(T[(T > 0.8 * hover) & (T < 1.2 * hover)], 12)))
    assert 0.005 < np.median(steps) / hover < 0.015


def battery(s):
    m = s.physics.motors
    return m.volts.numpy()[0], m.current.numpy()[0]


def test_battery_hover_and_full():
    """Bitcraze bench: 2.11 A at 3.67 V (28.6 g, hover of the bare Crazyflie) and 4.44 A at 3.30 V (57.9 g),
    each held 4 s, from the bench's no-load state."""
    for grams, amps, volts in ((28.6, 2.11, 3.67), (57.9, 4.44, 3.30)):
        s = stand(settings=["--battery_soc0", str(act.soc_of_ocv(act.BENCH_OCV))])
        v, i = s.run(4.0, thrust(s, grams / 4 * 9.81e-3), battery)[-1]
        assert abs(v - volts) < 0.05 and abs(i - amps) < 0.15


def hover_thrust_after(soc, *settings):
    s = stand("pwm", settings=["--battery_soc0", str(soc), *settings])
    return s.run(2.0, thrust(s, 0.0735), given)[-1].mean()


def test_a_low_battery_costs_thrust_only_without_compensation():
    full, low = (hover_thrust_after(soc, "--pwm_battery_compensation", "false") for soc in (1.0, 0.2))
    assert low < 0.95 * full
    full, low = (hover_thrust_after(soc) for soc in (1.0, 0.2))
    assert low == pytest.approx(full, rel=1e-6) and full == pytest.approx(0.0735, rel=1e-6)


def test_spread_is_per_unit_and_seeded():
    cfg = cfg_of()
    v = bench_vehicle(cfg, 256)
    a, b, c = (act.Actuators(cfg, v, np.random.default_rng(s)) for s in (1, 1, 2))
    assert np.array_equal(a.true_kf, b.true_kf) and np.array_equal(a.tilt, b.tilt) and not np.array_equal(a.true_kf, c.true_kf)
    rel = a.true_kf / v.kf[:, None] - 1
    assert len(np.unique(rel)) == rel.size                                             # every motor its own unit
    assert 0.04 < rel.std() < 0.06 and 0.04 < (a.true_km / v.km[:, None] - 1).std() < 0.06
    tilt = np.degrees(np.arccos(a.tilt[..., 2]))                                       # angle off the body z axis
    assert np.allclose(np.linalg.norm(a.tilt, axis=2), 1) and 0.8 < np.sqrt(np.mean(tilt ** 2) / 2) < 1.2       # 1 deg per axis, 1 sigma
    off = act.Actuators(cfg_of("--actuator_effects", "-unit_spread"), v, np.random.default_rng(1))
    assert np.array_equal(off.true_kf, np.repeat(v.kf[:, None], 4, 1)) and np.allclose(off.tilt[..., 2], 1)
    assert np.array_equal(a.phase, off.phase) and np.array_equal(a.noise, off.noise)   # and the other dice stay as they are


def test_spread_reaches_the_flight():
    c = cfg_of("--seed", "3", "--aero", "none", "--wind", "off", "--structure", "rigid", "--actuator_effects", "unit_spread")
    s = Stand(c)
    s.run(1.0, thrust(s, 0.07))
    assert np.allclose(s.result.thrust, s.act.true_kf * (s.result.rpm * RPM) ** 2, rtol=1e-12) and np.ptp(s.result.thrust) > 1e-3
    assert np.allclose(s.result.axes[0], s.act.tilt[0], atol=1e-7)


def test_thrust_noise_has_its_size():
    s = stand(n=200)
    s.cfg.actuator_effects = ["thrust_noise"]
    s = Stand(s.cfg, s.at[0])
    T = s.run(2.0, thrust(s, 0.07), given)[s.freq // 2:]
    assert T.std() / T.mean() == pytest.approx(s.cfg.motor_noise_std, rel=0.05)


def test_spinning_up_a_rotor_turns_the_body_the_other_way():
    """Rotor 0 has YAW_SIGN -1: it spins counter-clockwise seen from above (+z), so spinning it up
    turns the body clockwise (negative yaw torque)."""
    def yaw(*off):
        s = stand("battery", "pwm", *off)
        more = thrust(s, 0.05)
        s.run(1.0, more)
        more[0, 0] *= 1.3
        return s.run(1 / s.freq, more, lambda s: s.result.wrench[0, 5])[0]
    assert yaw() - yaw("rotor_inertia") < -1e-6


def test_gyroscopic_torque():
    """A net rotor angular momentum H (body z) and a roll rate p give tau = -w x H (Euler with rotors)."""
    def torque(*off):
        s = stand("battery", "pwm", *off, w=[[1.0, 0, 0]])
        s.run(3.0, [[18000.0, 0, 0, 0]])
        return s.result.wrench[0, 3:], s
    (tau, s), (still, _) = torque(), torque("rotor_inertia")
    spin = s.result.rpm[0, 0] * RPM                                                    # rotor 0 spins +z: H = +J_r omega z
    assert np.allclose(tau - still, [0, s.act.rotor_inertia[0] * spin, 0], atol=1e-6 * s.act.rotor_inertia[0] * spin)
    assert still[2] == pytest.approx(YAW_SIGN[0] * s.vehicle.km[0] * spin ** 2, rel=1e-9)


def test_imbalance_shakes_the_sensor_at_rotor_frequency():
    s = stand()
    s.cfg.actuator_effects = ["imbalance"]
    s = Stand(s.cfg)
    shake = s.run(1.0, thrust(s, 0.0735), lambda s: s.physics.motors.shake.numpy()[0].copy())
    spectrum, f = np.abs(np.fft.rfft(shake[:, 0] * np.hanning(len(shake)))), np.fft.rfftfreq(len(shake), 1 / s.freq)
    assert abs(f[np.argmax(spectrum)] - s.result.rpm[0, 0] / 60) <= 1.0
    assert np.allclose(shake[:, 2], 0, atol=1e-12)                                      # in the rotor plane (no tilt spread)
    assert np.allclose(s.result.wrench[0, :2], 0, atol=1e-12)                           # for the IMU only, never in the engine's load


def test_zero_command_is_finite():
    s = Stand(cfg_of("--aero", "none", "--wind", "off", "--structure", "rigid"), [[0, 0, 1.0], [1, 0, 1.0]])
    for rpm in (np.zeros((2, 4)), thrust(s, 0.1), np.zeros((2, 4))):
        s.run(0.2, rpm)
        assert np.isfinite(np.hstack([s.result.wrench, s.result.rpm])).all()
    assert (s.result.rpm >= 0).all() and (s.result.current > 0).all()


def test_benches():
    cfg = cfg_of()
    m, p, b = benches.bench_motor_step(cfg), benches.bench_pwm_curve(cfg), benches.bench_battery(cfg)
    assert m["unit"] == "s" and abs(m["value"] - 0.072) < 0.002 and "t" in m["series"]
    assert p["value"] < 0.03 and len(p["series"]["pwm"]) == len(p["series"]["thrust_bitcraze"])
    assert abs(b["value"] - 3.67) < 0.05 and abs(b["series"]["full_voltage"] - 3.30) < 0.05
