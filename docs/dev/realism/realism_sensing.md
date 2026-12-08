# Realism: sensing and estimation (Task 4)

Code: `modular_uav/sensing/` (`imu.py`, `positioning.py`, `estimator.py`, engine-free drivers in `bench.py`).
Tests: `tests/test_realism_sensing.py`. Fields: the `realism:sensing` section of `config/fields.py`.
Level: L1 (datasheet, firmware and published-measurement models; no temperature, occlusion geometry or
Lighthouse sweep-angle model).

## Pipeline, frames and timing

Each physics substep (dt = 1 / `physics_hz`, default 960 Hz), `RealismPhysics.prepare` calls:

1. `Imu.sample(kin, vibration_body, dt)` -> filtered gyro (rad/s) and specific force (m/s²), body frame.
2. `Estimator.predict(gyro, acc, dt, kin)`.
3. `Positioning.poll(kin)` -> measurements whose latency has elapsed -> `Estimator.update_pose(...)`.

Controllers fly on `Sim.state(i)` = `Estimator.state(i)`: position and velocity (world, m, m/s),
R (body -> world) and w = filtered gyro (body, rad/s), which is what the firmware's rate loop uses.
Checks and logs use `Sim.true_state(i)`.

- Frames: world z up; body as upstream (x forward, z up). Gravity g = (0, 0, -9.8) m/s², as in both engines.
- `kin.acc` is the engine's world acceleration, by finite difference over the last substep.
- Clocks run on simulated time `kin.t` (s).
- The firmware reads the IMU at 1 kHz. The model samples at `physics_hz` (960 Hz) and redesigns its filters for that rate, so the cut-offs stay at 80 and 30 Hz.
- Randomness comes only from the named streams `imu` and `positioning`. The number of draws per substep is fixed, so switching one effect off does not change the draws any other effect sees.

## IMU: BMI088 (Crazyflie 2.1)

```
true      w_b = kin.w,   f_b = R^T (kin.acc - g) + vibration_body / mass
sensor    raw = M true + b + n
          M = I + scale + misalignment                 (drawn once per module)
          b = turn-on bias + random walk  (b += sigma_rw sqrt(dt) N(0,1))
          n ~ N(0, density^2 / dt)                     (Kalibr/RotorS: sigma_d = density sqrt(fs))
ADC       clip to +-range, round to LSB = 2 range / 2^16
firmware  acc / accScale   (1 g magnitude calibration at rest, at start)
          lpf2p biquad, direct form II (filter.c): gyro 80 Hz, accelerometer 30 Hz; starts settled
```

Vibration is added exactly once, here. Per the contract decision, the actuators do not also apply the
imbalance force to the engine, so `kin.acc` does not contain it.

| Field | Default | Source |
|---|---|---|
| `imu_gyro_noise_density` | 2.4e-4 rad/s/√Hz | Bosch BMI088 flyer (0.014 °/s/√Hz) |
| `imu_acc_noise_density` | 2.3e-3 m/s²/√Hz | BMI088 flyer, as cited in the spec; datasheet per-axis value *unverified* |
| `imu_gyro_bias_walk` | 3.8785e-5 rad/s²/√Hz | RotorS ADIS16448 default (Furrer 2016); conservative reference |
| `imu_acc_bias_walk` | 6.0e-3 m/s³/√Hz | RotorS ADIS16448 default |
| `imu_gyro_bias0` | 3.4e-4 rad/s | derived: residual of the firmware's 512-sample mean at 1 kHz, 2.4e-4·√(1000/512) |
| `imu_acc_bias0` | 0.196 m/s² (20 mg) | RotorS ADIS16448 turn-on sigma; BMI088 zero-g offset ±20 mg *unverified*. The 1 g calibration removes most of the z component; x/y remain |
| `imu_scale_std`, `imu_misalign_std` | 1 %, 0.01 rad | BMI088 sensitivity / cross-axis tolerance *unverified* |
| `imu_gyro_range_dps`, `imu_acc_range_g`, `imu_bits` | 2000, 24, 16 | `sensors_bmi088_bmp3xx.c` (BMI088_GYRO_RANGE_2000_DPS, BMI088_ACCEL_RANGE_24G, int16) |
| `imu_gyro_lpf_hz`, `imu_acc_lpf_hz` | 80, 30 | `GYRO_LPF_CUTOFF_FREQ`, `ACCEL_LPF_CUTOFF_FREQ` |

IMU effects in `sensor_effects` are `imu_noise`, `imu_bias`, `imu_scale`, `imu_quantisation`, `imu_vibration` and `imu_filters`. Each uses its configured magnitude.

**Density convention.** The noise density is read in the Kalibr/RotorS convention: sigma_d = density·√fs, which is √(two-sided PSD). A one-sided reading would make the noise √2 smaller. The tests and `bench_imu_static` measure density the same way.

## Positioning

`positioning: mocap | lighthouse | uwb | none` (default mocap).

- A measurement samples the truth at the first substep at or after its due time and is timestamped then.
- It is released at the first poll with t >= t_measured + latency, so the latency is quantised up by at most one substep.
- Jitter fields use Taffanel's metric: the RMS of successive 3-D differences. For white noise, per-axis sigma = jitter / √6.

| System | Rate | Latency | Noise | Other |
|---|---|---|---|---|
| mocap | `mocap_hz` 100 Hz, one broadcast for all modules (Crazyswarm, Preiss 2017) | `mocap_latency` 17 ms (Gronauer 2022: 15–20 ms end to end) *unverified* | `mocap_jitter` 0.1 mm (Taffanel 2021, Table III, Qualisys); `mocap_att_std` 1.5 mrad derived *unverified* | `mocap_dropout` 1 % per frame *unverified* |
| lighthouse | `lighthouse_hz` 30 Hz, random phase per module (Taffanel 2021: crossing beam 30 ± 2.4 Hz LH1, 34 ± 18 Hz LH2) | `lighthouse_latency` 0 *unverified* | `lighthouse_jitter` 0.3 mm (LH2 crossing beam); `lighthouse_att_std` 4 mrad derived *unverified* | bias field, below; `lighthouse_dropout` 0 |
| uwb | `uwb_hz` 100 Hz *unverified* | `uwb_latency` 0 *unverified* | `uwb_std` 10 cm per axis (Bitcraze Loco) | position only |

**Lighthouse bias.** A calibration error, shared by all modules: b(p) = Σ_j a_j sin(k_j·p + φ_j), with 16 modes and |k_j| = 2π / `lighthouse_bias_length` (2 m, *unverified*). It is normalised so that the RMS of |b| equals `lighthouse_bias` (2 cm). Taffanel 2021 reports a mean Euclidean error of 2–4 cm in their figures and "about 1 cm on average" in their conclusion. The test asserts a mean error of 1–4 cm.

Positioning entries in `sensor_effects` are `pos_noise`, `pos_bias`, `pos_latency` and `pos_dropouts`.

## Estimator

`sensing: onboard` passes the EKF and gyro output to the controller. `sensing: truth` uses the engine state. The complementary filter was left out; there was not enough time.

The onboard estimator (`sensing: onboard`) is an error-state EKF per module, after the Crazyflie firmware (Mueller et al.; `kalman_core.c`), batched in Numba.

- **Nominal state:** p, v (world) and q (body -> world). The firmware keeps v in the body frame.
- **Error state:** [dp, dv, dθ, dba]. The true attitude is R Exp(dθ), with dθ in the body frame. dba is the accelerometer bias, estimated only with `ekf_acc_bias`.
- **Predict, every substep:**
  - f = acc - ba (`ekf_acc_model: full`) or (0, 0, f_z - ba_z) (`thrust_axis`)
  - a = R f + g; p += v dt + a dt²/2; v += a dt; q = q ⊗ exp(w dt)
  - F = [[I, I dt, B dt/2, D dt/2], [0, I, B, D], [0, 0, Exp(-w dt), 0], [0, 0, 0, I]], with B = -R[f]× dt and D = -R dt
  - Process noise as in `kalmanCoreAddProcessNoise`, added each substep: (q_acc dt²)² on position; R diag((q_acc dt)²) Rᵀ on velocity; (q_gyro dt)² on attitude; walk² dt on the bias.
- **Update:** each delivered pose is fused as if it were current; the firmware has no latency compensation, so the estimate lags by about v·latency (tested).
  - Three scalar position updates, std `ekf_pos_std`, or `uwb_std` for UWB.
  - Three scalar attitude updates on 2·vec(q⁻¹⊗q_meas)/w, std `ekf_quat_std` (`kalmanCoreUpdateWithPose`).
- **Finalize:** inject dx, rotate P by I - [dθ/2]×, then bound P: diagonal >= 1e-6, entries <= 100 (`kalman_core.c`).
- **Attitude reset guard:** a pose whose attitude disagrees by more than `ekf_att_reset` (0.5 rad) re-initialises that module's attitude. This is a simulation guard for `set_attitude`, which turns modules instantly; it is not in the firmware.
- `true` returns kin. That is the truth at the start of the last substep, so it is one substep (about 1 ms) old.

| Field | Default | Source |
|---|---|---|
| `ekf_proc_acc_xy`, `ekf_proc_acc_z` | 0.5, 1.0 m/s² | `kalman_core_params_defaults.h` procNoiseAcc_xy/_z |
| `ekf_gyro_rp`, `ekf_gyro_yaw` | 0.1, 0.1 rad/s | measNoiseGyro_rollpitch/_yaw |
| `ekf_pos_std`, `ekf_quat_std` | 0.01 m, 4.5e-3 rad | `crtp_localization_service.c` extPosStdDev, extQuatStdDev |
| `ekf_init_pos_xy`, `_z`, `ekf_init_vel`, `ekf_init_att` | 100 m, 1 m, 0.01 m/s, 0.01 rad | stdDevInitial* |
| `ekf_acc_bias_walk`, `ekf_init_acc_bias` | 6e-3, 0.196 | derived: matched to the IMU model |

### Deviations from the firmware, and why

1. **`ekf_acc_model: full` by default.**
   - The firmware's in-flight branch (`thrust_axis`, `quadIsFlying`) uses only body-z specific force; that assumes a lone quadrotor.
   - A docked module's weld pushes it sideways: a tilted docked module (e.g. `dodeca/hexa6dof`) feels its weight in body x/y. Under `thrust_axis` that gives steady estimate errors of tens of cm (g·sinθ / ω_n² with ω_n ≈ 4 rad/s).
   - `full` is the firmware's on-ground branch.
2. **`ekf_acc_bias: true` by default.**
   - With `full`, the 9-state firmware filter turns an uncalibrated 20 mg x/y offset into a steady velocity-estimate bias of about 0.1 m/s and a 6–11 mm position offset under mocap. Mocap pins the attitude, so the offset cannot be absorbed as tilt.
   - Estimating the bias (as PX4 EKF2 does) removes this within about 1 s. Measured: mean error 0.1–0.25 mm, std about 0.35 mm, and a 0.3 s outage drifts less than 1 mm.
   - `ekf_acc_bias: false` gives the firmware's 9-state filter exactly.
3. **Prediction rate.** Prediction runs every substep, as the plan says. The firmware predicts at 100 Hz with averaged IMU samples (`PREDICT_RATE`) and adds process noise every 1 kHz loop; the model adds it every substep, which is close.

## Benches (scorecard)

| Function | Scenario | Value | Target | Measured |
|---|---|---|---|---|
| `imu.bench_imu_static` | `scenarios/realism/imu_static.yaml` | gyro density at rest (raw, 20–400 Hz) | 2.4e-4 rad/s/√Hz | within 10 % (test) |
| `imu.bench_imu_hover` | same file (runs the engine) | mean per-axis std of raw specific force in hover | about 3 m/s² (AirSim MPU6000, not Crazyflie-specific, *unverified*) | 1.78 m/s² in the archived Fall scorecard (`measurement-sources.md`) |
| `estimator.bench_estimate_jitter` | `scenarios/realism/hover_jitter.yaml` (same overrides in the scorecard entry) | Taffanel jitter (eq. 15) of the estimate at 100 Hz, mm | 0.7–3.9 mm (Taffanel 2021, Table III, EKF, stationary) | 2.11 mm |

The jitter bench reproduces the paper's setup: a stationary Crazyflie, Lighthouse, and the stock 9-state filter on its on-ground branch. This is the configuration in `hover_jitter.yaml`; the scorecard's `estimate_jitter` entry sets the same two fields (`ekf_acc_model: full`, `ekf_acc_bias: false`) as overrides, so it measures the source's protocol; flights keep the bias-estimating filter below.

- With the default (bias-estimating) EKF and Lighthouse, the jitter is 0.14 mm.
- With mocap it is 0.02 mm.
- The bench value uses Taffanel's metric, the RMS of successive differences; the series also report the std.

Cost: IMU + EKF predict + mocap fusion takes 0.12 ms per substep for 4 modules, 0.20 ms for 64 and 0.60 ms for 256.

## Unverified items

- The BMI088 accelerometer density per axis.
- The zero-g offset, scale and cross-axis tolerances.
- Mocap latency (17 ms within Gronauer's 15–20 ms), attitude noise and the dropout rate.
- Lighthouse latency, attitude noise, the bias wavelength and the dropout rate.
- UWB rate and latency.
- The in-hover accelerometer reference of 3 m/s².
