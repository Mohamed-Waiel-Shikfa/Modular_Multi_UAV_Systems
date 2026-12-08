"""Actuators and power (realism layer, L1): motors, command path, battery, unit spread, imbalance, rotor inertia.

Reference vehicle: Crazyflie 2.1 brushed (7x16 mm coreless motors, legacy 45 mm propellers, 250 mAh 1S LiPo).
Batched over N modules x 4 rotors; one call of `step` per physics substep (dt = 1 / physics_hz, s).
Units SI. Rotor speed omega in rad/s inside the layer; commands arrive in RPM (controllers and upstream keep
RPM). Frames: body as upstream (x forward, z up, rotors in the body x-y plane), rotor order as the backend's.

Command path, per rotor (docs/dev/realism/realism_actuators.md has every equation and source):

    cmd RPM -> T_cmd = kf_nom omega_cmd^2               the thrust the controller asked for (nominal kf)
            -> V_need = curve^-1(T_cmd / k^3)            motor voltage that gives it (Bitcraze bench fit)
            -> duty = V_need / v_ref                     v_ref = v_bat (firmware battery compensation) or pwm_v_nominal
            -> 8-bit duty                                crazyflie-firmware motors.c: ratio16 >> 8
            -> T_ss = k^3 curve(duty v_bat)              the motor sees duty x battery voltage
            -> omega_ss = sqrt(T_ss / kf_nom)            steady rotor speed
            -> lag: spin-up first order (tau_rise), spin-down drag-limited (-c (omega^2 - omega_ss^2)), slew limit
            -> x sqrt(1 + sigma x_OU)                    multiplicative Ornstein-Uhlenbeck thrust noise

so at the nominal state (no spread, no noise, no quantisation, below saturation) the steady thrust is exactly the
commanded thrust, at any battery voltage while compensation is on. The aero layer makes thrust = true_kf omega^2:
the unit spread of kf (and of km, axis tilt, mass, CoM) is what the controllers do not know.
Battery: 1-RC Thevenin, OCV(SoC) from the firmware's LiPo table, current = idle + electrical power / v_bat.
Saturation is physical: the most a motor can give is k^3 curve(duty_max v_bat), so it falls as the battery sags.

Froude scaling (module scale k = Vehicle.scale; derived, docs/dev/realism/realism_actuators.md): thrust x k^3, times x sqrt(k)
(tau_rise, noise and RC time constants), rotor acceleration x 1/k, imbalance m_u e x k^4, rotor inertia x k^5,
electrical power and current x k^3.5 at the same voltage, capacity x k^4, resistances x k^-3.5.
"""
import copy

import numpy as np
from numba import njit

from modular_uav.config.loader import effects
from modular_uav.physics.vehicle import RPM, YAW_SIGN, Vehicle

G = 9.8                                    # m/s^2, both upstream simulators
CF2X_KF_RPM, CF2X_KM_RPM = 3.16e-10, 7.94e-12   # N/rpm^2, N m/rpm^2 (gym-pybullet-drones cf2x.urdf)
# Bitcraze PWM-to-thrust page (crazyflie-firmware docs, functional-areas/pwm-to-thrust), 2015 bench: a whole
# Crazyflie 2.x held on a scale, fed from a power box. Columns: supply current A, thrust g (whole vehicle),
# supply voltage V, PWM %, rpm. Its fit thrust[g] = 1.0942e-7 rpm^2 - 2.1059e-4 rpm + 0.15417 is therefore per
# VEHICLE (four motors at that rpm): 57.5 g at 23882 rpm vs the 57.9 g on the scale.
BITCRAZE_2015 = np.array([
    [0.24, 0.0, 4.01, 0.0, 0], [0.37, 1.6, 3.98, 6.25, 4485], [0.56, 4.8, 3.95, 12.5, 7570],
    [0.75, 7.9, 3.92, 18.75, 9374], [0.94, 10.9, 3.88, 25.0, 10885], [1.15, 13.9, 3.84, 31.25, 12277],
    [1.37, 17.3, 3.80, 37.5, 13522], [1.59, 21.0, 3.76, 43.25, 14691], [1.83, 24.4, 3.71, 50.0, 15924],
    [2.11, 28.6, 3.67, 56.25, 17174], [2.39, 32.8, 3.65, 62.5, 18179], [2.71, 37.3, 3.62, 68.75, 19397],
    [3.06, 41.7, 3.56, 75.0, 20539], [3.46, 46.0, 3.48, 81.25, 21692], [3.88, 51.9, 3.40, 87.5, 22598],
    [4.44, 57.9, 3.30, 93.75, 23882]])
BENCH_OCV = 4.035                          # V, the bench at no load (intercept of its V vs I line, derived)
# open-circuit voltage vs state of charge: crazyflie-firmware pm_stm32f4.c LiPoTypicalChargeCurve, + 4.20 V full
OCV_SOC = np.linspace(0.0, 1.0, 11)
OCV_V = np.array([3.00, 3.78, 3.83, 3.87, 3.89, 3.92, 3.96, 4.00, 4.04, 4.10, 4.20])
V_GRID = np.linspace(0.0, 6.0, 6001)       # V, motor-voltage grid for inverting the thrust curve


def bitcraze_thrust(rpm):
    """N per motor from Bitcraze's whole-vehicle thrust(rpm) fit (grams, four motors)."""
    rpm = np.asarray(rpm, float)
    return (1.0942e-7 * rpm ** 2 - 2.1059e-4 * rpm + 0.15417) / 4 * 9.81e-3


def thrust_curve(coeffs, v):
    """N, steady thrust of one k = 1 motor at motor voltage v (V), >= 0."""
    c0, c1, c2, c3 = coeffs
    v = np.asarray(v, float)
    return np.maximum(((c3 * v + c2) * v + c1) * v + c0, 0.0)


def steady_thrust(cfg, duty, v_bat, k=1.0):
    """N, steady thrust of one motor of a scale-k module at PWM duty (0..1) and battery voltage v_bat (V)."""
    return k ** 3 * thrust_curve(cfg.motor_thrust_coeffs, np.asarray(duty, float) * np.asarray(v_bat, float))


def soc_of_ocv(v):
    """State of charge whose open-circuit voltage is v (V)."""
    return float(np.interp(v, OCV_V, OCV_SOC))


@njit(cache=True)
def _step(cmd_rpm, kf, k, omega, omega_out, omega_dot, duty, phase, dphi, spin, noise, eta,
          v_bat, soc, v1, current, t_grid, v_grid, c, pw, dt,
          comp, v_nom, levels, lag, tau_rise, fall_c, slew, noise_std, noise_tau,
          battery, r0, r1, tau1, cap_as, idle, ocv_soc, ocv_v):
    """One substep for every module and rotor (in place). See the module docstring for the path."""
    n_mod = cmd_rpm.shape[0]
    rpm = 2.0 * np.pi / 60.0
    for n in range(n_mod):
        k3, ks, k35 = k[n] ** 3, np.sqrt(k[n]), k[n] ** 3.5
        vb = v_bat[n]
        v_ref = vb if comp else v_nom
        power = 0.0
        for r in range(4):
            w_cmd = cmd_rpm[n, r] * rpm
            t_cmd = kf[n] * w_cmd * w_cmd
            d = 0.0
            if t_cmd > 0.0 and not (comp and vb < 2.0):      # firmware: no compensation below 2 V (motors.c)
                tr = t_cmd / k3
                vn = np.interp(tr, t_grid, v_grid)             # grid guess, then Newton on the cubic
                if tr < t_grid[-1]:
                    for _ in range(3):
                        vn -= ((((c[3] * vn + c[2]) * vn + c[1]) * vn + c[0] - tr)
                               / ((3.0 * c[3] * vn + 2.0 * c[2]) * vn + c[1]))
                d = min(vn / v_ref, 1.0)
                if levels > 0:                                 # 16-bit ratio, then >> (16 - bits)
                    d = np.floor(np.floor(d * 65535.0) / (65536.0 / levels)) / levels
            duty[n, r] = d
            vm = d * vb
            t_ss = k3 * max(((c[3] * vm + c[2]) * vm + c[1]) * vm + c[0], 0.0)
            w_ss = np.sqrt(t_ss / kf[n])
            w = omega[n, r]
            if lag:
                if w_ss >= w:                                  # spin-up: first-order lag
                    w_new = w_ss + (w - w_ss) * np.exp(-dt / (tau_rise * ks))
                elif w_ss <= 0.0:                              # coast to stop: exact solution of -c w^2
                    w_new = w / (1.0 + fall_c * w * dt)
                else:                                          # exact solution of -c (w^2 - w_ss^2)
                    g = (w - w_ss) / (w + w_ss) * np.exp(-2.0 * fall_c * w_ss * dt)
                    w_new = w_ss * (1.0 + g) / (1.0 - g)
                dmax = slew / k[n] * dt
                w_new = min(max(w_new, w - dmax), w + dmax)
            else:
                w_new = w_ss
            omega_dot[n, r] = (w_new - w) / dt
            omega[n, r] = w_new
            out = w_new
            if noise_std > 0.0:                                # OU, exact discretisation, stationary std 1
                a = np.exp(-dt / (noise_tau * ks))
                noise[n, r] = a * noise[n, r] + np.sqrt(1.0 - a * a) * eta[n, r]
                out = w_new * np.sqrt(max(1.0 + noise_std * noise[n, r], 0.0))
            omega_out[n, r] = out
            dphi[n, r] = spin[r] * out * dt
            phase[n, r] = (phase[n, r] + dphi[n, r]) % (2.0 * np.pi)
            if out > 0.0:                                      # electrical power at this rotor's thrust
                t_eq = kf[n] * out * out / k3
                power += k35 * ((pw[2] * t_eq + pw[1]) * t_eq + pw[0])
        i_bat = idle * k35 + power / max(vb, 0.1)
        current[n] = i_bat
        if battery:
            a1 = np.exp(-dt / (tau1 * ks))
            v1[n] = a1 * v1[n] + (1.0 - a1) * (r1 / k35) * i_bat
            soc[n] = max(soc[n] - i_bat * dt / (cap_as * k[n] ** 4), 0.0)
            ocv = np.interp(soc[n], ocv_soc, ocv_v)
            v_bat[n] = max(ocv - (r0 / k35) * i_bat - v1[n], 0.1)
        else:
            v_bat[n] = v_nom


class Actuators:
    def __init__(self, cfg, vehicle, rng):
        """vehicle: physics.vehicle.Vehicle (nominal). rng: np.random.Generator (stream "actuators"). Each effect
        draws from its own child stream, so switching one off leaves the others' draws unchanged."""
        self.cfg, self.v, self.rng = cfg, vehicle, rng
        n, k = vehicle.n, vehicle.scale
        r_spread, r_phase, self._r_noise = rng.spawn(3)
        self.spin = -np.asarray(vehicle.yaw_sign, float)              # +1: rotor spins ccw about +axis
        # unit-to-unit spread, fixed for the run (drawn even when off, so the draw count never changes)
        z = r_spread.standard_normal((n, 4, 6))
        z2 = r_spread.standard_normal((n, 3))
        self.effects = effects(cfg, "actuator_effects")
        on = "unit_spread" in self.effects
        self.true_kf = vehicle.kf[:, None] * (1 + on * cfg.spread_kf * z[..., 0])       # (N, 4) N/(rad/s)^2
        self.true_km = vehicle.km[:, None] * (1 + on * cfg.spread_km * z[..., 1])       # (N, 4) N m/(rad/s)^2
        th = on * np.radians(cfg.spread_tilt_deg) * z[..., 2:4]                         # (N, 4, 2) rad about x, y
        ang = np.linalg.norm(th, axis=2)
        s = np.sinc(ang / np.pi)                                                        # sin(ang) / ang
        self.tilt = np.stack([th[..., 1] * s, -th[..., 0] * s, np.cos(ang)], axis=2)    # (N, 4, 3) unit axes, body
        self.dm = on * cfg.spread_mass * vehicle.mass * z2[:, 0]                        # (N,) kg
        self.com = on * cfg.spread_com_mm * 1e-3 * k[:, None] * np.c_[z2[:, 1:], np.zeros(n)]   # (N, 3) m, body
        # rotor-plane basis for the imbalance force
        x = np.array([1.0, 0.0, 0.0]) - self.tilt[..., 0:1] * self.tilt
        self._e1 = x / np.linalg.norm(x, axis=2, keepdims=True)
        self._e2 = np.cross(self.tilt, self._e1)
        self.phase = r_phase.uniform(0, 2 * np.pi, (n, 4))                              # (N, 4) rad
        self.noise = self._r_noise.standard_normal((n, 4))                              # OU state, stationary start
        self.rotor_inertia = cfg.rotor_inertia_jr * k ** 5                              # (N,) kg m^2
        self.mue = cfg.imbalance_mue * k ** 4                                           # (N,) kg m
        self.omega = np.zeros((n, 4))                                                   # (N, 4) rad/s, lag state
        self.omega_out = np.zeros((n, 4))                                               # (N, 4) rad/s, with noise
        self.omega_dot = np.zeros((n, 4))
        self.duty = np.zeros((n, 4))
        self._dphi = np.zeros((n, 4))
        self.soc = np.full(n, float(cfg.battery_soc0))
        self._v1 = np.zeros(n)
        self.v_bat = np.full(n, float(np.interp(cfg.battery_soc0, OCV_SOC, OCV_V)) if "battery" in self.effects
                             else float(cfg.pwm_v_nominal))                            # (N,) V
        self.current = np.zeros(n)                                                      # (N,) A
        c = np.asarray(cfg.motor_thrust_coeffs, float)
        self._c, self._pw = c, np.asarray(cfg.motor_power_coeffs, float)
        t = thrust_curve(c, V_GRID)
        first = int(np.argmax(t > 0)) - 1                     # monotone from the root on (fit is monotone, checked)
        assert np.all(np.diff(t[first:]) > 0), "motor_thrust_coeffs must give a monotone thrust curve"
        self._t_grid, self._v_grid = t[first:], V_GRID[first:]

    def step(self, cmd_rpm, dt):
        """cmd_rpm (N, 4) commanded RPM -> omega (N, 4) rad/s, omega_dot (N, 4) rad/s^2, v_bat (N,) V, current (N,) A."""
        c, v = self.cfg, self.v
        std = c.motor_noise_std if "thrust_noise" in self.effects else 0.0
        eta = self._r_noise.standard_normal(self.omega.shape) if std > 0 else self.omega_dot
        _step(np.ascontiguousarray(cmd_rpm, dtype=float), v.kf, v.scale, self.omega, self.omega_out,
              self.omega_dot, self.duty, self.phase, self._dphi, self.spin, self.noise, eta,
              self.v_bat, self.soc, self._v1, self.current, self._t_grid, self._v_grid, self._c, self._pw, float(dt),
              bool(c.pwm_battery_compensation), float(c.pwm_v_nominal),
              float(2 ** c.pwm_bits) if "pwm" in self.effects else 0.0, "motor_lag" in self.effects, float(c.motor_tau_rise),
              float(c.motor_fall_coeff), float(c.motor_slew_max), float(std), float(c.motor_noise_tau),
              "battery" in self.effects, float(c.battery_r0), float(c.battery_r1), float(c.battery_tau1),
              float(c.battery_capacity_mah) * 3.6, float(c.battery_idle_current), OCV_SOC, OCV_V)
        return self.omega_out, self.omega_dot, self.v_bat, self.current

    def rotor_wrench(self, omega, omega_dot, kin):
        """Extra rotor loads besides aerodynamic thrust and drag.
        -> F_body (N, 4, 3) per-rotor forces, body frame, N (mass spread; the imbalance force goes to the IMU only,
        vibration_body); tau_body (N, 3) body frame,
        N m (reaction yaw torque, gyroscopic torque, rotor-acceleration reaction; CoM spread)."""
        c, v = self.cfg, self.v
        axes = self.tilt
        F = np.zeros(omega.shape + (3,))
        tau = ((v.yaw_sign * self.true_km * omega ** 2)[..., None] * axes).sum(axis=1)
        if "rotor_inertia" in self.effects:
            J = self.rotor_inertia[:, None]
            tau += ((v.yaw_sign * J * omega_dot)[..., None] * axes).sum(axis=1)       # reaction of rotor acceleration
            H = ((self.spin * J * omega)[..., None] * axes).sum(axis=1)               # rotor angular momentum, body
            tau -= np.cross(kin.w, H)                                                 # gyroscopic
        if "unit_spread" in self.effects:
            # mass and CoM spread without touching the engine: extra weight and inertial force -dm (a + g z), and the
            # moment of the applied forces about the true CoM, -c x m_true (a + g z) (kin.acc: last substep)
            f_spec = np.einsum("nji,nj->ni", kin.R, kin.acc + np.array([0.0, 0.0, G]))  # body frame, m/s^2
            F += (-self.dm[:, None] * f_spec)[:, None, :] / 4                         # zero net moment (symmetric rotors)
            tau -= np.cross(self.com, (v.mass + self.dm)[:, None] * f_spec)
        return F, tau

    def vibration_body(self):
        """(N, 3) body-frame rotor imbalance force at the end of this substep (instantaneous), N; input to the IMU
        model only. It is not in the engine wrench: the rigid-body response at the 250-400 Hz rotor frequency is
        about a / omega^2 ~ 1 um, negligible, and the IMU adds vibration_body / mass to the specific force."""
        if "imbalance" not in self.effects:
            return np.zeros((self.v.n, 3))
        w, ph = self.omega_out, self.phase
        amp = (self.mue[:, None] * w ** 2)[..., None]
        return (amp * (np.cos(ph)[..., None] * self._e1 + np.sin(ph)[..., None] * self._e2)).sum(axis=1)


# ------------------------------------------------------------------ scorecard benches (plain functions)

def reference_vehicle(n=1, k=1.0, mass=0.030):
    """n identical scale-k caged CF2X modules (box cage mass 3 g), coefficients as upstream and models/module.py."""
    L, m, kf = 0.0397 * k, mass * k ** 3, CF2X_KF_RPM * k ** 4
    xy = L / np.sqrt(2) * np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]])
    return Vehicle(mass=np.full(n, m), J=np.repeat(np.diag([2.35e-5, 2.35e-5, 3.73e-5])[None] * k ** 5, n, 0),
                   rotor_xy=np.repeat(xy[None], n, 0), yaw_sign=YAW_SIGN.copy(), kf=np.full(n, kf / RPM ** 2),
                   km=np.full(n, CF2X_KM_RPM * k ** 5 / RPM ** 2), prop_radius=np.full(n, 0.0231348 * k),
                   arm=np.full(n, L), max_omega=np.full(n, np.sqrt(2.25 * m * G / (4 * kf)) * RPM),
                   scale=np.full(n, k), rods=tuple(np.zeros((0, 2, 3)) for _ in range(n)), rod_radius=np.full(n, 0.001))


def _bench_cfg(cfg, *disabled):
    c = copy.copy(cfg)
    enabled = effects(cfg, "actuator_effects").difference(("thrust_noise", "unit_spread", "imbalance", *disabled))
    c.actuator_effects = sorted(enabled) or ["none"]
    return c


def _rpm(v, thrust):
    return np.sqrt(np.asarray(thrust, float) / (v.kf[:, None] * RPM ** 2)) * np.ones((v.n, 4))


def _hold(a, cmd, t, dt):
    return np.array([a.step(cmd, dt)[0][0, 0] for _ in range(int(round(t / dt)))])


def bench_motor_step(cfg):
    """Motor step 0.04 -> 0.10 N per motor and back (k = 1, constant supply, no noise or spread).
    value = spin-up time constant (time to 63.2 % of the step), s."""
    c, v = _bench_cfg(cfg, "battery"), reference_vehicle()
    dt = 1.0 / cfg.physics_hz
    a = Actuators(c, v, np.random.default_rng(0))
    lo, hi = _rpm(v, 0.04), _rpm(v, 0.10)
    w = np.r_[_hold(a, lo, 1.0, dt), _hold(a, hi, 1.0, dt), _hold(a, lo, 2.0, dt)]
    t = np.arange(len(w)) * dt
    n1, n2 = int(round(1.0 / dt)), int(round(2.0 / dt))

    def t63(seg, w0):
        target = w0 + 0.632 * (seg[-1] - w0)
        s = np.r_[w0, seg] - target
        i = int(np.argmax(np.sign(s) != np.sign(s[0])))
        return (i - 1 + s[i - 1] / (s[i - 1] - s[i])) * dt
    rise, fall = t63(w[n1:n2], w[n1 - 1]), t63(w[n2:], w[n2 - 1])
    return dict(value=float(rise), unit="s", series=dict(t=t, omega=w, rise=float(rise), fall=float(fall)))


def bench_pwm_curve(cfg):
    """Steady thrust at each Bitcraze 2015 bench row (its PWM and supply voltage) vs Bitcraze's thrust(rpm) fit
    at that row's rpm. value = largest relative error."""
    _, _, volts, pwm, rpm = BITCRAZE_2015[1:].T
    ours = steady_thrust(cfg, pwm / 100, volts)
    ref = bitcraze_thrust(rpm)
    return dict(value=float(np.max(np.abs(ours / ref - 1))), unit="1",
                series=dict(pwm=pwm, volts=volts, thrust_model=ours, thrust_bitcraze=ref))


def bench_battery(cfg):
    """The Bitcraze bench protocol on the battery model: from the bench's no-load state (OCV 4.035 V), hold each
    row's thrust for 4 s. value = terminal voltage at the hover row (28.6 g, the bare Crazyflie), V;
    series: every row's model voltage and current, and the full-thrust row (57.9 g) voltage."""
    c, v = _bench_cfg(cfg, "pwm"), reference_vehicle()
    dt = 1.0 / cfg.physics_hz
    volts, amps = [], []
    for grams in BITCRAZE_2015[1:, 1]:
        c.battery_soc0 = soc_of_ocv(BENCH_OCV)
        a = Actuators(c, v, np.random.default_rng(0))
        _hold(a, _rpm(v, grams / 4 * 9.81e-3), 4.0, dt)
        volts.append(float(a.v_bat[0]))
        amps.append(float(a.current[0]))
    hover = int(np.argmin(np.abs(BITCRAZE_2015[1:, 1] - 28.6)))
    return dict(value=volts[hover], unit="V",
                series=dict(thrust_g=BITCRAZE_2015[1:, 1], voltage=np.array(volts), current=np.array(amps),
                            bench_voltage=BITCRAZE_2015[1:, 2], bench_current=BITCRAZE_2015[1:, 0],
                            hover_current=amps[hover], full_voltage=volts[-1], full_current=amps[-1]))


def thrust_to_weight(cfg, mass, soc, k=1.0):
    """Physical thrust-to-weight of a module of `mass` (kg) at state of charge soc: all four motors at full duty,
    battery sag solved self-consistently (fixed point). -> (T/W, per-motor max thrust N, battery V)."""
    c = cfg
    enabled = effects(c, "actuator_effects")
    duty = (2 ** c.pwm_bits - 1) / 2 ** c.pwm_bits if "pwm" in enabled else 1.0
    ocv = float(np.interp(soc, OCV_SOC, OCV_V))
    vb = ocv
    k35 = k ** 3.5
    for _ in range(100):
        t = float(steady_thrust(c, duty, vb, k))
        p = k35 * np.polyval(np.asarray(c.motor_power_coeffs)[::-1], t / k ** 3)
        i = c.battery_idle_current * k35 + 4 * p / vb
        vb = ocv - (c.battery_r0 + c.battery_r1) / k35 * i if "battery" in enabled else c.pwm_v_nominal
    return 4 * t / (mass * G), t, vb
