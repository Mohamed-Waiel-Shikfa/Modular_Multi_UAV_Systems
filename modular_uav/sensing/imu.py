"""IMU (Bosch BMI088 on the Crazyflie 2.1) with the firmware's processing. Level L1 (datasheet and
firmware model, no temperature effects).

Per module, per substep (dt = 1 / physics_hz, s; the firmware reads the BMI088 at 1 kHz, the model at
physics_hz, default 960 Hz, and designs its filters for the actual rate so the cut-offs stay put):

    true      w_b (rad/s) = kin.w;  f_b (m/s^2) = R^T (kin.acc - g) + vibration_body / mass
    sensor    raw = M (true) + b + n          M = I + scale + misalignment (drawn once per module)
                                              b = residual turn-on bias + random walk
                                              n ~ N(0, density^2 physics_hz)   (Kalibr/RotorS convention)
    ADC       saturate at +-range, round to the int16 LSB (sensors_bmi088_bmp3xx.c ranges: 2000 deg/s, 24 g)
    firmware  accelerometer / accScale (1 g magnitude calibration at start, at rest)
              second-order low-pass, gyro 80 Hz, accelerometer 30 Hz (filter.c lpf2pApply, direct form II)

Frames: body as upstream (x forward, z up); kin.acc is the world acceleration (finite difference over the
last substep), g = (0, 0, -9.8) m/s^2 as in both engines. Outputs: gyro (N, 3) rad/s and specific force
(N, 3) m/s^2, both body frame, filtered (what the firmware hands the estimator and the rate controller).
Effect magnitudes use their configured units; randomness only from the "imu" stream, 12 normals
per module per substep in a fixed order, so switching one effect off leaves the other draws unchanged.
"""
import numpy as np
from numba import njit
from modular_uav.config.loader import effects

G = 9.8                                  # m/s^2, gravity of both engines (upstream G)
GRAVITY = np.array([0.0, 0.0, -G])


def lpf2p_coeffs(fs, fc):
    """Crazyflie filter.c lpf2pSetCutoffFreq: 2nd-order Butterworth by the prewarped bilinear transform.
    -> (b0, b1, b2, a1, a2)."""
    ohm = np.tan(np.pi * fc / fs)
    c = 1.0 + 2.0 * np.cos(np.pi / 4) * ohm + ohm * ohm
    b0 = ohm * ohm / c
    return np.array([b0, 2 * b0, b0, 2 * (ohm * ohm - 1) / c, (1 - 2 * np.cos(np.pi / 4) * ohm + ohm * ohm) / c])


@njit(cache=True)
def _imu_kernel(w, f, Mg, Ma, bg, ba, z, sig, lsb, rng_, acc_cal, quant, cg, ca, dg, da, lpf, prime,
                raw_g, raw_a, out_g, out_a):
    """One substep for N modules, in place. z (N, 12) standard normals: gyro white, acc white, gyro walk,
    acc walk. sig = (gyro white, acc white, gyro walk, acc walk) discrete sigmas. dg, da (N, 3, 2) filter
    delay elements."""
    n = w.shape[0]
    for i in range(n):
        for k in range(3):
            bg[i, k] += sig[2] * z[i, 6 + k]
            ba[i, k] += sig[3] * z[i, 9 + k]
        for k in range(3):
            sg = bg[i, k] + sig[0] * z[i, k]
            sa = ba[i, k] + sig[1] * z[i, 3 + k]
            for j in range(3):
                sg += Mg[i, k, j] * w[i, j]
                sa += Ma[i, k, j] * f[i, j]
            if quant:
                sg = min(max(sg, -rng_[0]), rng_[0])
                sa = min(max(sa, -rng_[1]), rng_[1])
                sg = np.round(sg / lsb[0]) * lsb[0]
                sa = np.round(sa / lsb[1]) * lsb[1]
            sa = sa / acc_cal[i]
            raw_g[i, k] = sg
            raw_a[i, k] = sa
            if not lpf:
                out_g[i, k] = sg
                out_a[i, k] = sa
                continue
            if prime:                                    # start settled (the firmware's filters run from boot)
                dg[i, k, 0] = dg[i, k, 1] = sg / (1.0 + cg[3] + cg[4])
                da[i, k, 0] = da[i, k, 1] = sa / (1.0 + ca[3] + ca[4])
            d0 = sg - dg[i, k, 0] * cg[3] - dg[i, k, 1] * cg[4]
            out_g[i, k] = d0 * cg[0] + dg[i, k, 0] * cg[1] + dg[i, k, 1] * cg[2]
            dg[i, k, 1] = dg[i, k, 0]
            dg[i, k, 0] = d0
            d0 = sa - da[i, k, 0] * ca[3] - da[i, k, 1] * ca[4]
            out_a[i, k] = d0 * ca[0] + da[i, k, 0] * ca[1] + da[i, k, 1] * ca[2]
            da[i, k, 1] = da[i, k, 0]
            da[i, k, 0] = d0


class Imu:
    def __init__(self, cfg, vehicle, rng):
        """vehicle: physics.vehicle.Vehicle (mass for the vibration term). rng: stream "imu"."""
        self.cfg, self.v, self.rng = cfg, vehicle, rng
        n = vehicle.n
        self.effects = effects(cfg, "sensor_effects")
        # once-per-module draws, fixed order whatever the switches
        b0g, b0a = rng.standard_normal((n, 3)), rng.standard_normal((n, 3))
        sc_g, sc_a = rng.standard_normal((n, 3)), rng.standard_normal((n, 3))
        mis_g, mis_a = rng.standard_normal((n, 3, 3)), rng.standard_normal((n, 3, 3))
        self.bg = float("imu_bias" in self.effects) * cfg.imu_gyro_bias0 * b0g                  # rad/s, residual after calibration
        self.ba = float("imu_bias" in self.effects) * cfg.imu_acc_bias0 * b0a                   # m/s^2
        eye = np.eye(3)
        off = 1.0 - eye
        k = float("imu_scale" in self.effects)
        self.Mg = eye + k * (cfg.imu_scale_std * sc_g[:, :, None] * eye + cfg.imu_misalign_std * mis_g * off)
        self.Ma = eye + k * (cfg.imu_scale_std * sc_a[:, :, None] * eye + cfg.imu_misalign_std * mis_a * off)
        self.range = np.array([np.radians(cfg.imu_gyro_range_dps), cfg.imu_acc_range_g * G])
        self.lsb = 2 * self.range / 2 ** cfg.imu_bits
        # firmware accScale: |a| read at rest on the ground (specific force +g along body z) -> 1 g
        rest = self.Ma[:, :, 2] * G + self.ba
        self.acc_cal = np.linalg.norm(rest, axis=1) / G
        self._white = np.array([float("imu_noise" in self.effects) * cfg.imu_gyro_noise_density,
                                float("imu_noise" in self.effects) * cfg.imu_acc_noise_density])
        self._walk = np.array([float("imu_bias" in self.effects) * cfg.imu_gyro_bias_walk, float("imu_bias" in self.effects) * cfg.imu_acc_bias_walk])
        self._vib = float("imu_vibration" in self.effects)
        self._dg, self._da = np.zeros((n, 3, 2)), np.zeros((n, 3, 2))
        self._coef_dt, self._cg, self._ca = None, None, None
        self._prime = True
        self.raw_gyro, self.raw_acc = np.zeros((n, 3)), np.zeros((n, 3))     # last raw (pre-filter) samples
        self.gyro, self.acc = np.zeros((n, 3)), np.zeros((n, 3))             # last filtered outputs
        self.record = None          # a list -> every raw accelerometer sample is appended (benches)

    def sample(self, kin, vibration_body, dt):
        """kin: Kin; vibration_body (N, 3) body-frame vibration force, N; dt: s.
        -> gyro (N, 3) body rad/s, acc (N, 3) body specific force m/s^2 (firmware outputs, filtered)."""
        if self._coef_dt != dt:
            fs = 1.0 / dt
            self._cg, self._ca = lpf2p_coeffs(fs, self.cfg.imu_gyro_lpf_hz), lpf2p_coeffs(fs, self.cfg.imu_acc_lpf_hz)
            self._coef_dt = dt
        f = np.einsum("nji,nj->ni", kin.R, kin.acc - GRAVITY)
        if self._vib:
            f += np.asarray(vibration_body, float) / self.v.mass[:, None]
        z = self.rng.standard_normal((self.v.n, 12))
        root = np.sqrt(dt)
        sig = np.array([self._white[0] / root, self._white[1] / root, self._walk[0] * root, self._walk[1] * root])
        _imu_kernel(np.asarray(kin.w, float), f, self.Mg, self.Ma, self.bg, self.ba, z, sig, self.lsb, self.range,
                    self.acc_cal, "imu_quantisation" in self.effects, self._cg, self._ca, self._dg, self._da,
                    "imu_filters" in self.effects, self._prime, self.raw_gyro, self.raw_acc, self.gyro, self.acc)
        self._prime = False
        if self.record is not None:
            self.record.append(self.raw_acc.copy())
        return self.gyro.copy(), self.acc.copy()


# ------------------------------------------------------------------------------------------------ benches
def _psd_density(x, fs):
    """sqrt of the two-sided PSD (Kalibr convention) per frequency, averaged over modules and axes."""
    from scipy import signal
    f, p = signal.welch(x - x.mean(axis=0), fs=fs, nperseg=256, axis=0)
    return f, np.sqrt(p.mean(axis=(1, 2)) / 2)


def bench_imu_static(cfg):
    """Scorecard 'IMU at rest' (BMI088 densities): 16 modules at rest for 4 s, raw (pre-filter) samples.
    value = gyro white-noise density over 20-400 Hz, rad/s/sqrt(Hz) (target 2.4e-4, Bosch BMI088 flyer)."""
    from modular_uav.physics.realism import Kin
    from modular_uav.sensing.bench import unit_vehicle
    from modular_uav.utils.rng import Rng
    n, dt = 16, 1.0 / cfg.physics_hz
    imu = Imu(cfg, unit_vehicle(n), Rng(cfg.seed).stream("imu"))
    steps = int(round(4.0 * cfg.physics_hz))
    g, a = np.empty((steps, n, 3)), np.empty((steps, n, 3))
    zero, eye = np.zeros((n, 3)), np.tile(np.eye(3), (n, 1, 1))
    for k in range(steps):
        imu.sample(Kin(k * dt, zero, zero, eye, zero, zero), zero, dt)
        g[k], a[k] = imu.raw_gyro, imu.raw_acc
    f, dg = _psd_density(g, cfg.physics_hz)
    _, da = _psd_density(a, cfg.physics_hz)
    band = (f > 20) & (f < 400)
    return dict(value=float(np.sqrt(np.mean(dg[band] ** 2))), unit="rad/s/sqrt(Hz)",
                series=dict(freq_hz=f, gyro_density=dg, acc_density=da,
                            acc_density_value=float(np.sqrt(np.mean(da[band] ** 2))),
                            target_gyro=cfg.imu_gyro_noise_density, target_acc=cfg.imu_acc_noise_density))


def bench_imu_hover(cfg, duration=4.0, settle=1.0):
    """Scorecard 'IMU in hover': one module hovers on the stock PID (realism: full, the engine in the loop,
    so rotor-imbalance vibration from physics/actuators.py is included); every raw accelerometer sample after
    `settle` s is kept. value = mean per-axis std of the raw specific force, m/s^2 (reference about 3 m/s^2,
    AirSim MPU6000 validation, not Crazyflie-specific, *unverified*)."""
    import copy

    from modular_uav import sims
    from modular_uav.dock.mission import start_height
    c = copy.copy(cfg)
    c.sensing = "onboard"
    target = np.array(c.hover_target, float)
    sim = sims.make(c, [[0.0, 0.0, start_height(c)]])     # as task: hover
    try:
        pid, imu = sim.stock_pid(), sim.realism.imu
        rpm = np.zeros(4)
        for k in range(int(duration * c.freq)):
            if k == int(settle * c.freq):
                imu.record = []
            if k % max(1, c.freq // c.hover_ctrl_freq) == 0:
                rpm = np.asarray(pid(0, max(1, c.freq // c.hover_ctrl_freq) / c.freq, target), float)
            sim.step(rpm[None])
        raw = np.array(imu.record)[:, 0, :]
    finally:
        sim.close()
    std = raw.std(axis=0)
    return dict(value=float(std.mean()), unit="m/s^2",
                series=dict(std_xyz=std, raw_acc=raw, fs_hz=float(c.physics_hz), reference=3.0))
