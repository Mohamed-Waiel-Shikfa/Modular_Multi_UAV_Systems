"""IMU (Bosch BMI088 on the Crazyflie 2.1) with the firmware's processing. Level L1 (data sheet and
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

Frames: body (x forward, z up); kin.acc is the world acceleration (finite difference over the
last substep), g = (0, 0, -9.81) m/s^2. Outputs: gyro (N, 3) rad/s and specific force
(N, 3) m/s^2, both body frame, filtered (what the firmware hands the estimator and the rate controller).
Effect magnitudes use their configured units.
"""
import numpy as np

from modular_uav.config.resolve import effects
from modular_uav.models.drone import G


def lpf2p_coeffs(fs, fc):
    """Crazyflie filter.c lpf2pSetCutoffFreq: 2nd-order Butterworth by the prewarped bilinear transform.
    -> (b0, b1, b2, a1, a2)."""
    ohm = np.tan(np.pi * fc / fs)
    c = 1.0 + 2.0 * np.cos(np.pi / 4) * ohm + ohm * ohm
    b0 = ohm * ohm / c
    return np.array([b0, 2 * b0, b0, 2 * (ohm * ohm - 1) / c, (1 - 2 * np.cos(np.pi / 4) * ohm + ohm * ohm) / c])


class Imu:
    def __init__(self, cfg, vehicle, rng):
        """What differs between units, drawn once. rng: stream "imu". batch/sensors.py has the step."""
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
