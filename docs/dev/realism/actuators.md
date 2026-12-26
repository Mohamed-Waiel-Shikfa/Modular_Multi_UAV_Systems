# Motors, battery and compliant welds

Code: `modular_uav/batch/motors.py` (what runs in a step) and `modular_uav/physics/actuators.py` (what stays the same during a flight). For the welds: `modular_uav/batch/stiff.py` and `modular_uav/physics/structure/bushing.py`. Level L1.
Reference vehicle: Crazyflie 2.1 brushed (7 × 16 mm coreless motors, legacy 45 mm propellers, 250 mAh 1S LiPo). Its numbers, here and in the tables below, are in `modular_uav/drones/crazyflie.yaml`; `drone` picks another file ([drones.md](../../drones.md)).
Fields: group `motors` (`motor_`, `pwm_`, `battery_`, `spread_`, `imbalance_`, `rotor_inertia_`) and, for `bushing_`, group `joints`.
The `actuator_effects` list controls motor lag, thrust noise, the 8-bit motor command (PWM, pulse-width modulation), battery, unit spread, imbalance and rotor inertia.

Units SI. Rotor speed omega in rad/s, commands in RPM (`kf_rad = KF (60 / 2 pi)^2`).
Frames: world z up; body (x forward, z up, rotors in the body x-y plane, in the firmware's order).
Timing: everything once per physics step, dt = 1 / `physics_hz` (960 Hz).
Labels: *(source, year)* cited; *derived* computed here from cited data; *unverified* not rechecked.

## 1. Command path (per rotor)

| step | equation | source |
|---|---|---|
| asked thrust | T_cmd = kf_nom omega_cmd^2 | the controllers' own model (nominal kf) |
| motor voltage needed | V_need = curve^-1(T_cmd / k^3) (grid guess + Newton, exact) | below |
| duty | d = V_need / v_ref, v_ref = v_bat (`pwm_battery_compensation`, default on) or `pwm_v_nominal` | crazyflie-firmware `motors.c` `motorsCompensateBatteryVoltage`; Kconfig `ENABLE_THRUST_BAT_COMPENSATED` default y |
| quantisation | d_q = floor(floor(d 65535) / 2^(16-b)) / 2^b, b = `pwm_bits` = 8 | `motors.h` MOTORS_PWM_BITS 8, `motorsConv16ToBits` |
| motor voltage | V_m = d_q v_bat | brushed MOSFET drive |
| steady thrust | T_ss = k^3 (c0 + c1 V_m + c2 V_m^2 + c3 V_m^3), >= 0 | the firmware's cubic form, fitted to the Bitcraze bench, see below |
| steady speed | omega_ss = sqrt(T_ss / kf_nom) | |
| spin-up | omega += (omega_ss - omega)(1 - exp(-dt / (tau_rise sqrt(k)))) | tau_rise = 0.072 s (Eschmann 2024, arXiv 2404.07837, MAP estimate; 0.073 s from Bitcraze's step response) |
| spin-down | d omega/dt = -c (omega^2 - omega_ss^2), exact closed form per step | Crazyflow 2026 (arXiv 2606.01478) form; c = 5.0e-3 sets the linearised spin-down near hover to about 63 ms, Crazyflow's cf2x_L250 spin-down/spin-up ratio applied to Eschmann 2024's 72 ms spin-up (derived, *unverified*). Crazyflow's own coefficient, 2.444e-4 1/(rpm s), would give about 0.12 s with this kf, and modules then do not dock |
| slew limit | abs(d omega) <= `motor_slew_max` / k dt, 1e5 rad/s^2 | derived from an assumed stall torque / J_r, *unverified* |
| noise | omega_out = omega sqrt(1 + sigma x), x an Ornstein–Uhlenbeck process (OU, a random drift that returns to zero; exact discretisation, unit stationary std) | form from Molchanov 2019 and Gronauer 2022; sigma = `motor_noise_std` = 0.015 with `thrust_noise` enabled, tau = 0.03 s, both *unverified* |

At nominal state (no spread, noise or quantisation, below saturation) the steady thrust equals T_cmd exactly,
at any battery voltage while compensation is on (tested). Below 2 V the firmware
cuts compensated thrust (`motors.c`), and so does the model.

Thrust curve: the Bitcraze PWM-to-thrust page (crazyflie-firmware docs, 2015 table) weighs a whole Crazyflie on
a scale fed from a power box. Its fit `thrust[g] = 1.0942e-7 rpm^2 - 2.1059e-4 rpm + 0.15417` is therefore **per
vehicle** (four motors at that rpm): 57.5 g at 23882 rpm against the 57.9 g on the scale. Per motor: divide by 4.
The default `motor_thrust_coeffs` (-5.4467e-3, 3.7476e-2, -7.4398e-3, 3.3053e-3) N/V^n is a least-squares
cubic through (V_m = PWM x supply V, T = fit(rpm) / 4) of every row: largest error 2.8 % (*derived*;
`bench_pwm_curve`). The firmware's own legacy-propeller cubic (2021 stand, `platform_defaults_cf2.h`) is about
20 % lower at hover; it is a different measurement, not used.

Saturation is physical: max per-motor thrust = k^3 curve(255/256 v_bat), with v_bat sagging under the full
current (`thrust_to_weight`). Four motors lift 67 g at full charge, 62 g at 80 %, 58 g at 50 % and 56 g at 20 %, that
is 2.0, 1.9, 1.8 and 1.7 times a 32.9 g `box` module. The command is also clipped at MAX_RPM, 61 g (2.25 times the bare
27 g drone, as in gym-pybullet-drones).

## 2. Battery (1-RC Thevenin)

OCV: open-circuit voltage. SoC: state of charge.

v_bat = OCV(SoC) - r0 I - v1,  dv1/dt = (r1 I - v1) / tau1,  dSoC/dt = -I / capacity,
I = I_idle + sum over rotors P(T_eq) / v_bat,  P(T) = p0 + p1 T + p2 T^2 (W per motor, T_eq = kf_nom omega^2).

| field | default | source |
|---|---|---|
| OCV(SoC) | 3.00 V at 0 % ... 4.10 V at 90 %, 4.20 V at 100 % | crazyflie-firmware `pm_stm32f4.c` LiPoTypicalChargeCurve, + 4.20 V full |
| `battery_capacity_mah` | 250 | Crazyflie 2.1 data sheet |
| `battery_r0` + `battery_r1` | 0.11 + 0.053 = 0.163 ohm | derived: slope of the 2015 bench V vs I (intercept 4.035 V); split *unverified* |
| `battery_tau1` | 1.0 s | *unverified* (short of the bench's 4 s holds, so the bench sees r0 + r1) |
| `battery_idle_current` | 0.24 A | bench, 0 % PWM row |
| `motor_power_coeffs` | 0.0500, 23.51, 4.589 | derived: fit to bench supply V x (I - 0.24) / 4, residual < 0.03 W |
| `battery_soc0` | 1.0 | full charge at take-off |

`bench_battery` replays the bench (from its no-load state, SoC 0.79; each row held 4 s): hover row 3.69 V at
2.11 A (bench 3.67 V, 2.11 A), full row 3.31 V at 4.45 A (bench 3.30 V, 4.44 A); every row within 0.035 V.
The bench voltage is a power box behind its leads, so "battery resistance" here is that effective resistance.

## 3. Unit spread, rotor inertia, imbalance

Drawn once per module and motor (the `unit_spread` effect), each effect from its own child stream of `rng.stream("actuators")`,
so switching one effect off never changes another's draws. All magnitudes *unverified* (no Crazyflie source).

- kf, km: x (1 + 0.05 n), per motor. Axis tilt: 1 deg (1 sigma) about each body horizontal axis.
- Mass: +-2 %, emulated as the force -dm (a + g z) (engine mass unchanged; a = last substep's acceleration).
- Centre of mass (CoM): 1 mm x k per horizontal axis, emulated as the torque -c x m_true (a + g z) (applied forces about the true CoM).
- Not modelled: inertia spread.

Rotor inertia J_r = 3.452e-8 kg m^2 x k^5 (Crazyflow 2026, cf2x_L250 `prop_inertia`; derived check: 0.3 g propeller
as a tapered blade m R^2 / 6 at 23.1 mm, 2.7e-8, plus a 0.9 g coreless rotor at 3 mm, 0.8e-8). Body torques
(body frame): yaw reaction YAW_SIGN km omega^2 a_r (as in gym-pybullet-drones), acceleration reaction YAW_SIGN J_r omega_dot a_r,
gyroscopic -w x H with H = sum s_r J_r omega_r a_r, s_r = -YAW_SIGN_r (rotor 0 spins counter-clockwise about +z).

Imbalance: F_r = m_u e omega^2 (cos phi e1 + sin phi e2) in each rotor plane, phi += s_r omega dt.
m_u e = 2.25e-8 kg m x k^4, identified so a 30 g module in hover shows about 3 m/s^2 accelerometer std per
horizontal axis (2.9 and 3.1 m/s^2 sampled at 960 Hz) (AirSim MPU6000 model, one hover dataset; not
Crazyflie-specific, *unverified*). **It reaches the motion sensor only:** it is not in the forces that the engine gets, because the rigid-body response at 250-400 Hz is a / omega^2 ~ 1 um,
and the sensor adds force / mass to what it measures. Aliasing: the rotor line (250-400 Hz at hover for
k = 1, lower for k > 1) is below the 480 Hz Nyquist frequency of 960 Hz sampling; harmonics are not modelled.

## 4. Froude scaling (modules with `scale` k != 1, *derived*)

Lengths x k, times x sqrt(k), forces x k^3: thrust curve x k^3, tau_rise, noise and RC time constants x sqrt(k),
slew x 1/k, fall coefficient x 1 (c omega^2 has units of omega / time), m_u e x k^4, J_r x k^5, CoM offset x k,
electrical power and currents x k^3.5 at the same voltage, capacity x k^4, resistances x k^-3.5. Tested:
a k = 4 motor's rise and fall are twice as slow, and its steady thrust equals its command.

## 5. Compliant, breakable welds (`structure: compliant`)

Each weld (i, j, o, q) is a 6-DOF spring-damper at the midpoint of the two CoMs, applied as an explicit
equal-and-opposite wrench pair at that point; the engine's own weld is never made.

    delta = [R_i^T (a_j - a_i), R_i^T rotvec(R_j R_q^T R_i^T)]   (m, rad; a_i, a_j the joint point on each module)
    f = K (delta - e0 s) + C (delta' - e0 s'),   K = w_b^2 W^-1,   C = 2 zeta w_b W^-1
    module i gets +f at the joint point, module j gets -f (world frame: R_i f)

W is the pair's inverse inertia at the joint, sum over the two modules of G M^-1 G^T, where G maps a module's
velocity to the joint's and each module's mass and inertia are divided by its number of welds. Consequences:
every relative mode of a docked pair sits exactly at w_b with damping ratio zeta, and no mode of any structure
exceeds w_b (for any q, q^T K q <= w_b^2 q^T M q: each weld term is an M-orthogonal projection). An explicit
wrench is then stable at 960 Hz (w_b dt = 0.52). A plain per-weld stiffness tuned on the pair would put the
shear modes of box and tetra grids at 190-300 Hz, unstable at this step.

| field | default | source |
|---|---|---|
| `bushing_freq_hz` | 80 Hz (x k^-1/2) | derived: K = M_eff w^2; above a 10-20 Hz attitude loop, below physics_hz / 10. Measured in MuJoCo: 82.6 Hz (stretch-and-release) |
| `bushing_damping_ratio` | 0.3 | a choice, *unverified* |
| `bushing_pull_off_force` | 9.8 N (x k^3) | ModQuad magnetic faces (Saldana 2018), reference magnitude only |
| `bushing_pull_off_moment` | 0.29 N m (x k^4) | derived: 9.8 N at a 3 cm lever, *unverified* |
| `bushing_capture_t` | 0.1 s (x sqrt(k)) | derived: the snap error (up to `snap_gap` 3 cm) is pulled out by a smootherstep, about 0.3 N |
| `bushing_break` | on | breakaway effect switch |

Stiffness that results for a pair of boxes (k = 1, computed for modules of 30 g, 12 cm apart): axial 3790 N/m, shear 974 N/m, torsion and
bending 3.0-4.7 N m/rad. Breakaways print, are counted in `sim.diagnostics["broken_welds"]` and listed
in `sim.broken` as (i, j, t); `sim.physics.latches` holds the force and the moment that each weld passes on.

The [scorecard](README.md#scorecard) checks the motor step, the thrust curve and the battery (`evidence/benches.py`).

## 6. Open items

- **Yaw torque coefficient.** gym-pybullet-drones, from which this model has it, uses KM / KF = 7.94e-12 / 3.16e-10 = 0.025 m, while the Bitcraze firmware's
  THRUST2TORQUE for the legacy propellers is 0.00735 m (Crazyflow's fit: 0.0059 m), about 3.4 times smaller.
  That value goes back to Luis and Le Ny 2016 (arXiv 1608.05786, eq. 2.3.5), who put a coefficient of 0.11 into the torque
  formula. A propeller of this kind has a *power* coefficient near 0.11, and its torque coefficient is 2 pi smaller, 0.0175. That
  would give 0.0040 m, near the measured values (derived, *unverified*).
  The simulator keeps it; switching would change every controller's yaw authority.
- The spin-down coefficient (a ratio, see section 1) and J_r come from Crazyflow's repository parameters (its authors flag J_r "seems
  off"), not from a paper table.
- Battery r0 / r1 split and tau1; thrust-noise magnitude and correlation; spread magnitudes; imbalance target.
- Bushing stiffness is set by frequency, not by a measured connector stiffness; joints on well-connected modules
  are softer than on a pair (the inertia share), which keeps big structures stable but lowers their first modes.
