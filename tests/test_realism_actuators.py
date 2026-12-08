"""Actuators and power (realism layer, Task 2): motor lag, PWM path, battery, unit spread, rotor
inertia, imbalance, thrust noise, Froude scaling. Pure model tests (no simulator): a Vehicle is built
by hand with the upstream CF2X coefficients, and Actuators.step is driven at physics_hz.
"""
import numpy as np
import pytest

from modular_uav.config.loader import load
from modular_uav.physics import actuators as act
from modular_uav.physics.realism import Kin
from modular_uav.physics.vehicle import RPM, YAW_SIGN, Vehicle

KF_RPM, KM_RPM = 3.16e-10, 7.94e-12           # N/rpm^2, N m/rpm^2 (upstream cf2x.urdf)
DT = 1 / 960                                    # s, physics_hz default

# Bitcraze PWM-to-thrust page, 2015 bench table: battery current A, total thrust g, supply V, PWM %, rpm
BENCH = np.array([[0.56, 4.8, 3.95, 12.5, 7570], [0.75, 7.9, 3.92, 18.75, 9374], [0.94, 10.9, 3.88, 25, 10885],
                  [1.15, 13.9, 3.84, 31.25, 12277], [1.37, 17.3, 3.80, 37.5, 13522], [1.59, 21.0, 3.76, 43.25, 14691],
                  [1.83, 24.4, 3.71, 50, 15924], [2.11, 28.6, 3.67, 56.25, 17174], [2.39, 32.8, 3.65, 62.5, 18179],
                  [2.71, 37.3, 3.62, 68.75, 19397], [3.06, 41.7, 3.56, 75, 20539], [3.46, 46.0, 3.48, 81.25, 21692],
                  [3.88, 51.9, 3.40, 87.5, 22598], [4.44, 57.9, 3.30, 93.75, 23882]])


def cfg_of(*flags):
    return load(["--scenario", "scenarios/hover/tetra.yaml", *flags])


def vehicle(n=1, k=1.0, mass=0.030):
    """n identical Froude-scaled CF2X modules (module.py exponents), backend rotor order."""
    L = 0.0397 * k
    m = mass * k ** 3
    kf = KF_RPM * k ** 4
    return Vehicle(mass=np.full(n, m), J=np.repeat(np.diag([2.35e-5, 2.35e-5, 3.73e-5])[None] * k ** 5, n, 0),
                   rotor_xy=np.repeat((L / np.sqrt(2) * np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]]))[None], n, 0),
                   yaw_sign=YAW_SIGN.copy(), kf=np.full(n, kf / RPM ** 2), km=np.full(n, KM_RPM * k ** 5 / RPM ** 2),
                   prop_radius=np.full(n, 0.0231348 * k), arm=np.full(n, L),
                   max_omega=np.full(n, np.sqrt(2.25 * m * 9.8 / (4 * kf)) * RPM), scale=np.full(n, k),
                   rods=tuple(np.zeros((0, 2, 3)) for _ in range(n)), rod_radius=np.full(n, 0.001))


def rpm_for(v, thrust):
    """Commanded RPM for a per-motor thrust (N), the way the controllers compute it (nominal kf)."""
    return np.sqrt(np.asarray(thrust, float) / (v.kf[:, None] * RPM ** 2)) * np.ones((v.n, 4))


def kin_of(v, w=None):
    n = v.n
    return Kin(0.0, np.zeros((n, 3)), np.zeros((n, 3)), np.repeat(np.eye(3)[None], n, 0),
               np.zeros((n, 3)) if w is None else np.asarray(w, float), np.zeros((n, 3)))


def run(a, cmd, t):
    """Hold cmd for t s; return omega history (steps, N, 4)."""
    out = []
    for _ in range(int(round(t / DT))):
        out.append(a.step(cmd, DT)[0].copy())
    return np.array(out)


def crossing(series, level):
    """s, first time a monotone-ish series crosses level (linear interpolation between samples)."""
    s = np.asarray(series) - level
    k = int(np.argmax(np.sign(s) != np.sign(s[0])))
    return (k - 1 + s[k - 1] / (s[k - 1] - s[k])) * DT


def step_response(cfg, k=1.0):
    v = vehicle(k=k)
    a = act.Actuators(cfg, v, np.random.default_rng(0))
    lo, hi = rpm_for(v, 0.04 * k ** 3), rpm_for(v, 0.10 * k ** 3)
    run(a, lo, 3.0 * np.sqrt(k))
    w0 = a.omega.copy()
    up = run(a, hi, 1.5 * np.sqrt(k))[:, 0, 0]
    w1 = up[-1]
    rise = crossing(np.r_[w0[0, 0], up], w0[0, 0] + 0.632 * (w1 - w0[0, 0]))
    down = run(a, lo, 3.0 * np.sqrt(k))[:, 0, 0]
    fall = crossing(np.r_[w1, down], w1 + 0.632 * (down[-1] - w1))
    return rise, fall


def test_motor_step_time_constant():
    rise, fall = step_response(cfg_of("--actuator_effects", "-thrust_noise", "-unit_spread", "-imbalance", "-battery"))
    assert abs(rise - 0.072) < 0.002
    assert fall > rise


def test_froude_scaling():
    """Times scale as sqrt(k): a k = 4 module's motor is twice as slow."""
    cfg = cfg_of("--actuator_effects", "-thrust_noise", "-unit_spread", "-imbalance", "-battery")
    rise1, fall1 = step_response(cfg, 1.0)
    rise4, fall4 = step_response(cfg, 4.0)
    assert rise4 / rise1 == pytest.approx(2.0, rel=0.03)
    assert fall4 / fall1 == pytest.approx(2.0, rel=0.05)
    # and the k = 4 module still gets the thrust it commands (thrust x k^3)
    v = vehicle(k=4.0)
    a = act.Actuators(cfg_of("--actuator_effects", "-thrust_noise", "-unit_spread", "-imbalance", "-battery", "-pwm"), v,
                      np.random.default_rng(0))
    w = run(a, rpm_for(v, 0.07 * 64), 4.0)[-1]
    assert np.allclose(v.kf[:, None] * w ** 2, 0.07 * 64, rtol=1e-6)


def test_steady_thrust_equals_command():
    """Nominal battery, no spread, no noise, no quantisation: thrust = what the controller asked for."""
    v = vehicle(n=5)
    a = act.Actuators(cfg_of("--actuator_effects", "-thrust_noise", "-unit_spread", "-imbalance", "-pwm"), v, np.random.default_rng(0))
    T = np.array([0.02, 0.05, 0.0735, 0.1, 0.12])[:, None]
    w = run(a, rpm_for(v, T), 3.0)[-1]
    assert np.allclose(v.kf[:, None] * w ** 2, T, rtol=1e-6)      # battery compensation holds it as v_bat sags


def test_pwm_quantisation():
    n = 2000
    v = vehicle(n=n)
    a = act.Actuators(cfg_of("--actuator_effects", "-thrust_noise", "-unit_spread", "-imbalance", "-motor_lag", "-battery"), v, np.random.default_rng(0))
    w = a.step(rpm_for(v, np.linspace(0, 0.15, n)[:, None]), DT)[0]
    thrust = v.kf[:, None] * w ** 2
    assert 100 < len(np.unique(np.round(thrust, 12))) <= 256
    # one 8-bit step is about 1 % of the per-motor hover thrust (spec 6.3: about 0.9 %)
    hover = 0.030 * 9.8 / 4
    steps = np.diff(np.unique(np.round(thrust[(thrust > 0.8 * hover) & (thrust < 1.2 * hover)], 12)))
    assert 0.005 < np.median(steps) / hover < 0.015


def test_thrust_curve_matches_bitcraze():
    """Steady thrust vs PWM within 3 % of Bitcraze's thrust(rpm) fit at each bench row's rpm. The fit,
    thrust[g] = 1.0942e-7 rpm^2 - 2.1059e-4 rpm + 0.15417, is for the whole vehicle (four motors at that rpm):
    at 23882 rpm it gives 57.5 g, the bench's 57.9 g for the whole Crazyflie on the scale."""
    cfg = cfg_of()
    _, _, volts, pwm, rpm = BENCH.T
    bitcraze = (1.0942e-7 * rpm ** 2 - 2.1059e-4 * rpm + 0.15417) / 4 * 9.81e-3      # N per motor
    ours = act.steady_thrust(cfg, pwm / 100, volts)
    assert np.max(np.abs(ours / bitcraze - 1)) < 0.03


def bench_actuators(*flags, soc=None, pwm=True):
    v = vehicle()
    excluded = ["-thrust_noise", "-unit_spread", "-imbalance"] + ([] if pwm else ["-pwm"])
    cfg = cfg_of("--actuator_effects", *excluded, *flags, *(() if soc is None else ("--battery_soc0", str(soc))))
    return v, act.Actuators(cfg, v, np.random.default_rng(0))


def test_battery_hover_and_full():
    """Bitcraze bench: 2.11 A at 3.67 V (28.6 g, hover of the bare Crazyflie) and 4.44 A at 3.30 V (57.9 g),
    each held 4 s, from the bench's no-load state."""
    soc = act.soc_of_ocv(act.BENCH_OCV)
    for grams, amps, volts in ((28.6, 2.11, 3.67), (57.9, 4.44, 3.30)):
        v, a = bench_actuators(soc=soc)
        run(a, rpm_for(v, grams / 4 * 9.81e-3), 4.0)
        assert abs(a.v_bat[0] - volts) < 0.05
        assert abs(a.current[0] - amps) < 0.15


def hover_thrust_after(*flags, soc):
    v, a = bench_actuators(*flags, soc=soc, pwm=False)
    w = run(a, rpm_for(v, 0.0735), 2.0)[-1]
    return float(np.mean(v.kf[:, None] * w ** 2))


def test_battery_sag_lowers_thrust_without_compensation():
    full = hover_thrust_after("--pwm_battery_compensation", "false", soc=1.0)
    low = hover_thrust_after("--pwm_battery_compensation", "false", soc=0.2)
    assert low < 0.95 * full


def test_compensation_restores_it():
    full = hover_thrust_after(soc=1.0)
    low = hover_thrust_after(soc=0.2)
    assert low == pytest.approx(full, rel=1e-6) and full == pytest.approx(0.0735, rel=1e-6)


def test_spread_is_per_unit_and_seeded():
    v = vehicle(n=256)
    cfg = cfg_of()
    a = act.Actuators(cfg, v, np.random.default_rng(1))
    b = act.Actuators(cfg, v, np.random.default_rng(1))
    c = act.Actuators(cfg, v, np.random.default_rng(2))
    assert np.array_equal(a.true_kf, b.true_kf) and np.array_equal(a.tilt, b.tilt)
    assert not np.array_equal(a.true_kf, c.true_kf)
    rel = a.true_kf / v.kf[:, None] - 1
    assert len(np.unique(rel)) == rel.size                                  # every motor its own unit
    assert 0.04 < rel.std() < 0.06 and 0.04 < (a.true_km / v.km[:, None] - 1).std() < 0.06
    tilt = np.degrees(np.arccos(a.tilt[..., 2]))                             # angle off the body z axis
    assert np.allclose(np.linalg.norm(a.tilt, axis=2), 1)
    assert 0.8 < np.sqrt(np.mean(tilt ** 2) / 2) < 1.2                     # 1 deg per axis, 1 sigma
    off = act.Actuators(cfg_of("--actuator_effects", "-unit_spread"), v, np.random.default_rng(1))
    assert np.array_equal(off.true_kf, np.repeat(v.kf[:, None], 4, 1)) and np.allclose(off.tilt[..., 2], 1)


def test_spread_off_leaves_other_draws_unchanged():
    v = vehicle(n=4)
    a = act.Actuators(cfg_of(), v, np.random.default_rng(5))
    b = act.Actuators(cfg_of("--actuator_effects", "-unit_spread"), v, np.random.default_rng(5))
    assert np.array_equal(a.phase, b.phase)
    cmd = rpm_for(v, 0.07)
    for _ in range(50):
        a.step(cmd, DT), b.step(cmd, DT)
    assert np.array_equal(a.noise, b.noise)


def test_yaw_reaction_torque_sign():
    """Rotor 0 has YAW_SIGN -1: it spins counter-clockwise seen from above (+z), so spinning it up
    turns the body clockwise (negative yaw torque)."""
    v = vehicle()
    a = act.Actuators(cfg_of("--actuator_effects", "-thrust_noise", "-unit_spread", "-imbalance"), v, np.random.default_rng(0))
    omega, omega_dot = np.zeros((1, 4)), np.zeros((1, 4))
    omega_dot[0, 0] = 5e4
    _, tau = a.rotor_wrench(omega, omega_dot, kin_of(v))
    assert tau[0, 2] < 0
    a_off = act.Actuators(cfg_of("--actuator_effects", "-thrust_noise", "-unit_spread", "-imbalance", "-rotor_inertia"), v, np.random.default_rng(0))
    assert a_off.rotor_wrench(omega, omega_dot, kin_of(v))[1][0, 2] == 0


def test_gyroscopic_torque():
    """A net rotor angular momentum H (body z) and a roll rate p give tau = -w x H (Euler with rotors)."""
    v = vehicle()
    a = act.Actuators(cfg_of("--actuator_effects", "-thrust_noise", "-unit_spread", "-imbalance"), v, np.random.default_rng(0))
    omega = np.array([[2000.0, 0, 0, 0]])                        # rotor 0 spins +z: H = +J_r omega z
    _, tau = a.rotor_wrench(omega, np.zeros((1, 4)), kin_of(v, [[1.0, 0, 0]]))
    yaw = YAW_SIGN[0] * a.true_km[0, 0] * 2000.0 ** 2
    assert tau[0, 1] == pytest.approx(a.rotor_inertia[0] * 2000.0, rel=1e-9)   # -(x cross z) = +y
    assert tau[0, 2] == pytest.approx(yaw, rel=1e-9)


def test_imbalance_force_at_rotor_frequency():
    v = vehicle()
    a = act.Actuators(cfg_of("--actuator_effects", "-thrust_noise", "-unit_spread", "-motor_lag", "-battery", "-pwm"), v, np.random.default_rng(0))
    T = 0.0735
    cmd = rpm_for(v, T)
    n = 960
    F = []
    for _ in range(n):
        omega, omega_dot, *_ = a.step(cmd, DT)
        Fr, _ = a.rotor_wrench(omega, omega_dot, kin_of(v))
        F.append(a.vibration_body()[0].copy())
        assert not Fr.any()                                     # IMU input only, never in the engine wrench
    F = np.array(F)
    spec = np.abs(np.fft.rfft(F[:, 0] * np.hanning(n)))
    f = np.fft.rfftfreq(n, DT)
    f_rotor = omega[0, 0] / (2 * np.pi)
    assert abs(f[np.argmax(spec)] - f_rotor) <= 1.0
    assert np.allclose(F[:, 2], 0, atol=1e-12)                    # in the rotor plane (no tilt spread)


def test_zero_command_is_finite():
    v = vehicle(n=2)
    a = act.Actuators(cfg_of(), v, np.random.default_rng(0))
    for cmd in (np.zeros((2, 4)), rpm_for(v, 0.1), np.zeros((2, 4))):
        for _ in range(200):
            out = a.step(cmd, DT)
            F, tau = a.rotor_wrench(out[0], out[1], kin_of(v))
            for x in (*out, F, tau, a.vibration_body()):
                assert np.all(np.isfinite(x))
    assert np.all(a.omega >= 0) and np.all(a.current > 0)


def test_benches():
    cfg = cfg_of()
    m = act.bench_motor_step(cfg)
    assert m["unit"] == "s" and abs(m["value"] - 0.072) < 0.002 and "t" in m["series"]
    p = act.bench_pwm_curve(cfg)
    assert p["value"] < 0.03 and len(p["series"]["pwm"]) == len(p["series"]["thrust_bitcraze"])
    b = act.bench_battery(cfg)
    assert abs(b["value"] - 3.67) < 0.05 and abs(b["series"]["full_voltage"] - 3.30) < 0.05
