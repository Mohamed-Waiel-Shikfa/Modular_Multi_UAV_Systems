"""Actuators and power (realism layer, L1): motors, command path, battery, unit spread, imbalance, rotor inertia.

The numbers are the drone's (`drone`). The equations were measured on the Crazyflie 2.1 brushed (7 × 16 mm coreless
motors, legacy 45 mm propellers, 250 mAh 1S LiPo).
This file has what is known before the flight, with every number of every unit; batch/motors.py has the step. Units SI. Rotor speed omega in rad/s inside the layer; commands arrive in RPM (controllers use
RPM). Frames: body (x forward, z up, rotors in the body x-y plane), rotor order as the backend's.

Command path, per rotor (docs/dev/realism/actuators.md has every equation and source):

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

Froude scaling (module scale k = Vehicle.scale; derived, docs/dev/realism/actuators.md): thrust x k^3, times x sqrt(k)
(tau_rise, noise and RC time constants), rotor acceleration x 1/k, imbalance m_u e x k^4, rotor inertia x k^5,
electrical power and current x k^3.5 at the same voltage, capacity x k^4, resistances x k^-3.5.
"""
import numpy as np

from modular_uav.config.resolve import effects
from modular_uav.models.drone import G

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
# open-circuit voltage of one cell vs state of charge: crazyflie-firmware pm_stm32f4.c LiPoTypicalChargeCurve, + 4.20 V full
OCV_SOC = np.linspace(0.0, 1.0, 11)
OCV_V = np.array([3.00, 3.78, 3.83, 3.87, 3.89, 3.92, 3.96, 4.00, 4.04, 4.10, 4.20])
V_GRID = np.linspace(0.0, 6.0, 6001)       # V per cell, motor-voltage grid for inverting the thrust curve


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
    """State of charge at which one cell's open-circuit voltage is v (V)."""
    return float(np.interp(v, OCV_V, OCV_SOC))


class Actuators:
    def __init__(self, cfg, vehicle, rng):
        """vehicle: physics.vehicle.Vehicle (nominal). rng: np.random.Generator (stream "actuators"). Each effect
        draws from its own child stream, so switching one off leaves the others' draws unchanged."""
        self.cfg = cfg
        n, k = vehicle.n, vehicle.scale
        r_spread, r_phase, r_noise = rng.spawn(3)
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
        self.across = x / np.linalg.norm(x, axis=2, keepdims=True)
        self.beside = np.cross(self.tilt, self.across)
        self.phase = r_phase.uniform(0, 2 * np.pi, (n, 4))                              # (N, 4) rad
        self.noise = r_noise.standard_normal((n, 4))                              # OU state, stationary start
        self.rotor_inertia = cfg.rotor_inertia_jr * k ** 5                              # (N,) kg m^2
        self.mue = cfg.imbalance_mue * k ** 4                                           # (N,) kg m
        self.soc = np.full(n, float(cfg.battery_soc0))
        self.ocv = cfg.battery_cells * OCV_V
        self.v_bat = np.full(n, float(np.interp(cfg.battery_soc0, OCV_SOC, self.ocv)) if "battery" in self.effects
                             else float(cfg.pwm_v_nominal))                            # (N,) V
        volts = cfg.battery_cells * V_GRID
        t = thrust_curve(cfg.motor_thrust_coeffs, volts)
        first = max(int(np.argmax(t > 0)) - 1, 0)             # from the last point without thrust ...
        falls = np.diff(t[first:]) <= 0                       # ... for as long as it rises, at least up to a full battery (config/describe.check)
        end = first + int(np.argmax(falls)) + 1 if falls.any() else len(t)
        self.curve = t[first:end], volts[first:end]                                     # N and V, to look up the voltage


def thrust_to_weight(cfg, mass, soc, k=1.0):
    """Physical thrust-to-weight of a module of `mass` (kg) at state of charge soc: all four motors at full duty,
    at the voltage at which the battery gives what they take. -> (T/W, per-motor max thrust N, battery V)."""
    c = cfg
    enabled = effects(c, "actuator_effects")
    duty = (2 ** c.pwm_bits - 1) / 2 ** c.pwm_bits if "pwm" in enabled else 1.0
    ocv = float(np.interp(soc, OCV_SOC, c.battery_cells * OCV_V))
    k35 = k ** 3.5
    low, high = 0.0, ocv
    for _ in range(60):                                       # the more voltage, the more current and sag: halve the interval
        vb = (low + high) / 2 if "battery" in enabled else c.pwm_v_nominal
        t = float(steady_thrust(c, duty, vb, k))
        p = k35 * np.polyval(np.asarray(c.motor_power_coeffs)[::-1], t / k ** 3)
        left = ocv - (c.battery_r0 + c.battery_r1) / k35 * (c.battery_idle_current * k35 + 4 * p / vb)
        low, high = (vb, high) if left > vb else (low, vb)
    return 4 * t / (mass * G), t, vb
