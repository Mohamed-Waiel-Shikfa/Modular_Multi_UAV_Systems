"""The benches of the scorecard: published measurements repeated with one part of the physics at a time.

A `Stand` holds modules where somebody says they are, as the papers' load cells and test stands do, and runs the physics of
every flight on them. bench_<name>(cfg) -> dict(value=float, unit=str, series=dict); scenarios/realism/scorecard.yaml has the
targets and their sources. World frame, z up; SI units.
"""
import copy

import numpy as np
from scipy.spatial.transform import Rotation

from modular_uav.batch.build import Plan
from modular_uav.config.resolve import effects
from modular_uav.models import module
from modular_uav.models.drone import G
from modular_uav.physics.actuators import BENCH_OCV, BITCRAZE_2015, bitcraze_thrust, soc_of_ocv, steady_thrust
from modular_uav.physics.vehicle import RPM

DZ_SWEEP = [0.065, 0.10, 0.13, 0.16, 0.20, 0.26, 0.33, 0.40, 0.50, 0.62, 0.80, 1.00]


class Stand(Plan):
    """Modules on a test stand: `pos`, `quat`, `vel` and `w` are what somebody sets them to, and nothing moves them."""
    alone = True

    def __init__(self, cfg, pos=((0.0, 0.0, 1.0),), R=None, vel=None, w=None, welds=()):
        """pos (N, 3) m, R (N, 3, 3) body -> world, vel (N, 3) m/s, w (N, 3) rad/s, body: how they start."""
        c, n = copy.copy(cfg), len(pos)
        c.freq = c.physics_hz                                # so that every step can be read
        zero = np.zeros((n, 3))
        self.at = [np.array(pos, float), Rotation.from_matrix(np.tile(np.eye(3), (n, 1, 1)) if R is None else R).as_quat(),
                   zero.copy() if vel is None else np.array(vel, float), zero.copy() if w is None else np.array(w, float)]
        super().__init__(c, pos, list(welds), None, module.types(c, [0]), [0] * n, [])
        self.hover = np.sqrt(self.vehicle.mass * G / (4 * self.vehicle.kf))[:, None] / RPM * np.ones(4)      # (N, 4) RPM

    def build(self, starts, rpys, no_contact):
        pass

    def read(self):
        return self.at

    def apply(self, wrench):
        pass

    def advance(self):
        pass

    def run(self, seconds, rpm=None, read=lambda s: None, move=None):
        """Hold the rotor speeds (N, 4) RPM, hover by default, and read(stand) after every step -> array, one row per step.
        move(t) -> (pos, quat, vel, w): where the modules are and how they move at t s, for a stand that does not hold still."""
        rpm, out = self.hover if rpm is None else rpm, []
        for _ in range(round(seconds * self.freq)):
            if move:
                for now, value in zip(self.at, move(self.steps / self.freq)):
                    now[:] = value
            self.step(rpm)
            out.append(read(self))
        return np.array(out)


def switched(cfg, field, *off):
    """A copy of cfg without these effects of `field`."""
    c = copy.copy(cfg)
    setattr(c, field, sorted(effects(cfg, field).difference(off)) or ["none"])
    return c


# ------------------------------------------------------------------ motors and battery
def motors_only(cfg, *off):
    c = switched(cfg, "actuator_effects", "thrust_noise", "unit_spread", "imbalance", *off)
    c.actuators, c.aero, c.wind, c.structure, c.sensing, c.cage = "crazyflie", "none", "off", "rigid", "truth", "none"
    return c


def thrust(s, newtons):
    """(N, 4) RPM for this thrust per motor."""
    return np.sqrt(newtons / s.vehicle.kf)[:, None] / RPM * np.ones(4)


def bench_motor_step(cfg):
    """Motor step 0.04 -> 0.10 N per motor and back (constant supply, no noise or spread).
    value = spin-up time constant (time to 63.2 % of the step), s."""
    s, dt = Stand(motors_only(cfg, "battery")), 1.0 / cfg.physics_hz
    speed = lambda s: s.physics.motors.omega.numpy()[0, 0]                                             # noqa: E731
    lo, hi = thrust(s, 0.04), thrust(s, 0.10)
    parts = [s.run(1.0, lo, speed), s.run(1.0, hi, speed), s.run(2.0, lo, speed)]

    def t63(seg, w0):
        gap = np.r_[w0, seg] - (w0 + 0.632 * (seg[-1] - w0))
        i = int(np.argmax(np.sign(gap) != np.sign(gap[0])))
        return float((i - 1 + gap[i - 1] / (gap[i - 1] - gap[i])) * dt)
    rise, fall = t63(parts[1], parts[0][-1]), t63(parts[2], parts[1][-1])
    w = np.concatenate(parts)
    return dict(value=rise, unit="s", series=dict(t=np.arange(len(w)) * dt, omega=w, rise=rise, fall=fall))


def bench_pwm_curve(cfg):
    """Steady thrust at each Bitcraze 2015 bench row (its PWM and supply voltage) vs Bitcraze's thrust(rpm) fit
    at that row's rpm. value = largest relative error."""
    _, _, volts, pwm, rpm = BITCRAZE_2015[1:].T
    ours, ref = steady_thrust(cfg, pwm / 100, volts), bitcraze_thrust(rpm)
    return dict(value=float(np.max(np.abs(ours / ref - 1))), unit="1",
                series=dict(pwm=pwm, volts=volts, thrust_model=ours, thrust_bitcraze=ref))


def bench_battery(cfg):
    """The Bitcraze bench protocol on the battery model: from the bench's no-load state (OCV 4.035 V), hold each
    row's thrust for 4 s. value = terminal voltage at the hover row (28.6 g, the bare Crazyflie), V;
    series: every row's model voltage and current, and the full-thrust row (57.9 g) voltage."""
    c = motors_only(cfg, "pwm")
    c.battery_soc0 = soc_of_ocv(BENCH_OCV)
    rows = []
    for grams in BITCRAZE_2015[1:, 1]:
        s = Stand(c)
        rows.append(s.run(4.0, thrust(s, grams / 4 * 9.81e-3), lambda s: (s.physics.motors.volts.numpy()[0], s.physics.motors.current.numpy()[0]))[-1])
    volts, amps = np.transpose(rows)
    hover = int(np.argmin(np.abs(BITCRAZE_2015[1:, 1] - 28.6)))
    return dict(value=float(volts[hover]), unit="V",
                series=dict(thrust_g=BITCRAZE_2015[1:, 1], voltage=volts, current=amps, bench_voltage=BITCRAZE_2015[1:, 2],
                            bench_current=BITCRAZE_2015[1:, 0], hover_current=amps[hover], full_voltage=volts[-1], full_current=amps[-1]))


# ------------------------------------------------------------------ air
def air_only(cfg):
    """The papers' modules are bare Crazyflies (Kiran 2025, Carter 2021) at a fixed rotor speed: no cage, whatever cage the
    caller's scenario flies. (A box cage added 3 g and 12 rods of drag in the jet: far_pair read 0.928 instead of 0.945.)"""
    c = copy.copy(cfg)
    c.aero, c.cage, c.structure, c.actuators, c.sensing = "analytic", "none", "rigid", "ideal", "truth"
    return c


def lift(s):
    """(N,) N, the vertical force of rotors and air on each module."""
    p = s.physics
    return p.bodies.force.numpy()[:, 2].copy()


def stacked_sweep(cfg, dzs, dx=0.0, seconds=1.2, settle=0.2):
    """Mean vertical force on the lower and upper module (fraction of hover thrust) vs separation dz (m),
    lower module dx (m) beside. Modules 2 m above the ground (no ground effect)."""
    c, out = air_only(cfg), []
    for dz in dzs:
        s = Stand(c, [[0, 0, 2.0 + dz], [dx, 0, 2.0]])
        out.append(s.run(seconds, read=lift)[int(settle * s.freq):].mean(0) / (s.vehicle.mass * G))
    up, low = np.transpose(out)
    return low, up


def bench_stacked_pair(cfg):
    """Two modules stacked dz apart (Kiran 2025 load-cell experiment). value: the lower module's force as a
    fraction of hover thrust at dz = 13 cm (target 0.65 +/- 0.07); series: lower and upper vs dz."""
    low, up = stacked_sweep(cfg, DZ_SWEEP)
    return dict(value=float(np.interp(0.13, DZ_SWEEP, low)), unit="fraction of hover thrust",
                series=dict(dz=list(DZ_SWEEP), lower=low.tolist(), upper=up.tolist()))


def bench_far_pair(cfg):
    """Lower module of a stacked pair at dz = 62 cm (dz/l = 19; Kiran 2025: 0.95-0.98)."""
    dzs = [0.62, 0.80, 1.00]
    low, _ = stacked_sweep(cfg, dzs)
    return dict(value=float(low[0]), unit="fraction of hover thrust", series=dict(dz=dzs, lower=low.tolist()))


def bench_offset_decay(cfg):
    """Lower module dz/l = 4 below and dx/l beside the upper one; value: its force fraction at dx/l = 3.7
    (Kiran 2025: effect nearly gone, > 0.95)."""
    size = cfg.jet_length * module.types(air_only(cfg), [0])[0].scale
    xs = [0.0, 1.0, 2.0, 3.0, 3.7, 4.5, 6.0]
    low = [float(stacked_sweep(cfg, [4 * size], dx=x * size)[0][0]) for x in xs]
    return dict(value=float(np.interp(3.7, xs, low)), unit="fraction of hover thrust", series=dict(dx_over_l=xs, lower=low, dz_over_l=4.0))


def bench_fluctuation_ratio(cfg, seconds=6.0):
    """Std of the vertical force on the lower vs the upper module of a stacked pair at dz/l = 4
    (Kiran 2025, Figs. 5b/6b colour bars: peaks 2.1e-2 W lower, 1.3e-3 W upper, ratio about 16; the text's "two
    orders of magnitude" is looser than its own figure). Every physics step counts."""
    c = air_only(cfg)
    size = c.jet_length * module.types(c, [0])[0].scale
    s = Stand(c, [[0, 0, 2.0 + 4 * size], [0, 0, 2.0]])
    up, low = s.run(seconds, read=lift)[s.freq // 2:].std(0)
    W = s.vehicle.mass[0] * G
    return dict(value=float(low / up) if up > 0 else float("inf"), unit="ratio", series=dict(std_lower_over_W=float(low / W), std_upper_over_W=float(up / W)))


def bench_ground_effect(cfg):
    """Thrust gain of a module held at rotor height z/r over the ground (Carter 2021 tethered Crazyflie).
    value: the largest gain (fraction); series: gain vs z/r."""
    c = switched(air_only(cfg), "aero_effects", "turbulence")
    c.wind = "off"
    zr, gain = [1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0], []
    for z in zr:
        s = Stand(c, [[0, 0, z * module.coefficients(module.types(c, [0])[0]).PROP_RADIUS]])
        gain.append(float(s.run(2 / s.freq, read=lambda s: s.result.thrust.sum())[-1] / (s.vehicle.mass[0] * G) - 1))
    return dict(value=float(max(gain)), unit="fraction", series=dict(z_over_r=zr, gain=gain))


def bench_drag_decel(cfg, speed=1.0):
    """Lateral deceleration of a bare module at hover rotor speed moving at `speed` m/s, vs the RotorPy
    rotor-drag model a = 4 k_d omega v / m (Folk 2023, crazyflie_params.py). value: relative error."""
    c = air_only(cfg)
    c.wind = "off"
    s = Stand(c, [[0, 0, 2.0]], vel=[[speed, 0, 0]])
    force = s.run(1 / s.freq, read=lambda s: s.physics.bodies.force.numpy()[0, 0])[0]
    ax, ref = -force / s.vehicle.mass[0], 4 * c.aero_rotor_drag_kd * s.vehicle.scale[0] ** 3 * s.hover[0, 0] * RPM * speed / s.vehicle.mass[0]
    return dict(value=float(abs(ax - ref) / ref), unit="relative error", series=dict(decel=float(ax), rotorpy=float(ref), speed=speed))


def transport_delay(cfg, dz):
    """Time (s) for a 10% step in a source's thrust to reach a receiver dz below (half of its change)."""
    s = Stand(air_only(cfg), [[0, 0, 2.0 + dz], [0, 0, 2.0]])
    before = s.run(0.1, read=lift)[-1, 1]
    more = s.hover.copy()
    more[0] *= np.sqrt(1.1)
    f = s.run(1.5, more, read=lift)[:, 1]
    there = np.nonzero((f - 0.5 * (before + f[-1])) * np.sign(f[-1] - before) >= 0)[0]
    return float(there[0] / s.freq) if len(there) else float("inf")


# ------------------------------------------------------------------ sensors
def sensors_only(cfg):
    c = copy.copy(cfg)
    c.aero, c.wind, c.structure, c.actuators, c.sensing = "none", "off", "rigid", "ideal", "onboard"
    return c


def density(x, fs):
    """sqrt of the two-sided PSD (Kalibr convention) per frequency, averaged over modules and axes."""
    from scipy import signal
    f, p = signal.welch(x - x.mean(axis=0), fs=fs, nperseg=256, axis=0)
    return f, np.sqrt(p.mean(axis=(1, 2)) / 2)


def raw(s):
    """What gyro and accelerometer of every module read before the filters, (2, N, 3) rad/s and m/s^2."""
    return np.moveaxis(s.physics.sensors.raw.numpy(), 1, 0).copy()


def bench_imu_static(cfg):
    """Scorecard 'IMU at rest' (BMI088 densities): 16 modules at rest for 4 s, raw (pre-filter) samples.
    value = gyro white-noise density over 20-400 Hz, rad/s/sqrt(Hz) (target 2.4e-4, Bosch BMI088 flyer)."""
    s = Stand(sensors_only(cfg), np.tile([0.0, 0.0, 1.0], (16, 1)))
    gyro, acc = np.moveaxis(s.run(4.0, read=raw), 1, 0)
    f, dg = density(gyro, s.freq)
    _, da = density(acc, s.freq)
    band = (f > 20) & (f < 400)
    rms = lambda d: float(np.sqrt(np.mean(d[band] ** 2)))                                              # noqa: E731
    return dict(value=rms(dg), unit="rad/s/sqrt(Hz)", series=dict(freq_hz=f, gyro_density=dg, acc_density=da, acc_density_value=rms(da),
                                                                  target_gyro=cfg.imu_gyro_noise_density, target_acc=cfg.imu_acc_noise_density))


def bench_imu_hover(cfg, duration=2.0):
    """Scorecard 'IMU in hover': one module takes off and hovers as in task: hover, on the preset's controller, with
    the engine in the loop. The rotors' imbalance shakes the accelerometer. value = mean per-axis std of the raw specific
    force over the last `duration` s, m/s^2 (reference about 3 m/s^2, AirSim MPU6000 validation, not Crazyflie-specific,
    *unverified*). The stock PID does not fit here: behind the motor lag it wobbles, and the wobble drowns the vibration."""
    from modular_uav import sims
    from modular_uav.dock.mission import start_height
    from modular_uav.tasks.hover import controller
    c = copy.copy(cfg)
    c.sensing = "onboard"
    sim, out = sims.make(c, [[0.0, 0.0, start_height(c)]]), []
    try:
        command = controller(c, sim)
        settled = int((c.rise_t + 1.0) * c.freq)
        for k in range(settled + int(duration * c.freq)):
            sim.step(command(k))
            if k >= settled:
                out.append(raw(sim)[1, 0])
    finally:
        sim.close()
    std = np.std(out, axis=0)
    return dict(value=float(std.mean()), unit="m/s^2", series=dict(std_xyz=std, raw_acc=np.array(out), fs_hz=float(c.freq), reference=3.0))


def jitter(p):
    """RMS of successive 3-D differences of a position series (T, 3), m (Taffanel 2021, eq. 15)."""
    return float(np.sqrt(np.mean(np.sum(np.diff(np.asarray(p, float), axis=0) ** 2, axis=1))))


def bench_estimate_jitter(cfg, duration=20.0, settle=2.0):
    """Scorecard 'Positioning-estimate jitter': one module held still in hover, the full sensing chain at physics_hz, the
    EKF estimate logged at 100 Hz as in Taffanel 2021. value = jitter in Taffanel's metric (RMS of successive 3-D
    differences, eq. 15), mm; target 0.7 (LH2) to 3.9 mm (LH1) through the onboard EKF (Taffanel 2021, Table III,
    Lighthouse, stationary)."""
    s = Stand(sensors_only(cfg))
    est = s.run(duration, read=lambda s: s.states()[0][0])
    at = (np.arange(int(settle * 100), int(duration * 100)) * s.freq / 100).astype(int)                # steps, 100 per second
    est = est[at]
    return dict(value=1e3 * jitter(est), unit="mm", series=dict(
        t=(at + 1) / s.freq, est_pos=est, true_pos=np.tile(s.at[0], (len(est), 1)), std_mm=1e3 * est.std(axis=0), positioning=cfg.positioning,
        band_mm=(0.7, 3.9)))
