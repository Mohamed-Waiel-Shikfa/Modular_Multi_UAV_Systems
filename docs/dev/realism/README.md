# The models of the real drone

`realism: full`, the default, replaces the idealised parts of the simulator with models of the real Crazyflie 2.1 with brushed motors. Each can be switched, and each is checked against published measurements. No hardware was available, so every check uses published data. This page says what is modelled and what the evidence shows; how to use the presets is in [realism.md](../../realism.md).

| Part | Document |
|---|---|
| Motors, battery, differences between units, compliant welds | [actuators.md](actuators.md) |
| Flexible cages, the drone's mount, latches | [physics.md](../physics.md#cage-mechanics) |
| Motion sensor, positioning, onboard estimator | [sensing.md](sensing.md) |
| Rotor aerodynamics, jets between drones, ground effect, drag, wind | [aero.md](aero.md) |
| Controller changes the real dynamics needed | [control.md](control.md) |
| How the scorecard, the ablation and the gate work | [evidence.md](evidence.md) |
| The published measurement behind each target | [sources.md](sources.md) |
| Replayed flights of a real drone | [real-flights.md](real-flights.md) |

## What `realism: full` changes

In every physics step (960 Hz; control at 480 Hz) the kernels turn each module's commanded rotor speeds into one
force and torque for the engine, and run every module's sensors and estimator
([architecture.md](../architecture.md#a-run-step-by-step)). The controller sees the onboard estimate (`Sim.state`).
Checks, logs and plots judge the truth (`Sim.true_state`). `realism: ideal` runs the same kernels with the measured
effects off, and those flights have to match saved ones (`tests/test_ideal_regression.py`).

| Group | Effects (each has a switch; level L1) |
|---|---|
| Actuators | first-order spin-up (72 ms) and drag-limited spin-down, an 8-bit motor command (PWM, pulse-width modulation) with Bitcraze's curve from command to thrust, thrust noise (1.5 %), differences between units in thrust, torque, rotor tilt, mass and centre of mass, rotor inertia, rotor imbalance (felt by the motion sensor only) |
| Power | battery as a 1-RC Thevenin circuit (sag under load), firmware battery compensation |
| Air (`aero: analytic`) | thrust that depends on the airflow through the rotor (blade-element and momentum theory), with the vortex-ring state, rotor drag and flapping (RotorPy), ground and ceiling effect (Carter 2021), rotor jets between modules with delay, skew and turbulence (Kiran 2025), frame and cage drag, wind |
| Structure | cages of thin rods that bend, with the drone on struts at their centre, and latches that break at 9.8 N or 0.29 N m (`structure: elastic`). Tilings, tilted rotors and worlds: rigid cages with compliant 6-DOF welds (about 80 Hz modes) of the same strength (`structure: compliant`) |
| Sensing | the BMI088 motion sensor (noise, bias, scale, misalignment, resolution, vibration), the firmware's low-pass filters, motion capture (100 Hz, 17 ms late), Lighthouse or UWB (ultra-wideband radio) with jitter, bias, delay and dropouts, the firmware's extended Kalman filter |
| Timing | control 480 Hz, physics 960 Hz (`physics_hz`) |

Noise is never a stand-in for physics: every noise term models a measured property of a part (motor, motion sensor, positioning system). Its source is on the Settings page (`python simulate.py --task replay`) and in the document of the part.

## Scorecard

Does each part match published measurements? 12 of 13 entries with a published range do. Values are the mean over three seeds and the engines, from the accepted state ([`accepted.json`](accepted.json)); [sources.md](sources.md) says where each range comes from.

| Entry | Value | Band | Source |
|---|---|---|---|
| motor_step | 0.072 s | 0.070–0.074 | Eschmann 2024 |
| pwm_curve | 2.8 % max error | ≤ 3 % | Bitcraze |
| battery | 3.69 V | 3.62–3.72 | Bitcraze bench table |
| imu_static | 2.40e-4 rad/s/√Hz | 2.16–2.64e-4 | BMI088 data sheet |
| imu_hover | 1.92 m/s² (1.81–1.99) | 1.5–5.0 | AirSim, *unverified* for the Crazyflie |
| stacked_pair | 0.636 T/T_hover (0.632–0.642) | 0.58–0.72 | Kiran 2025 (bare module, as measured) |
| offset_decay | 0.965 T/T_hover | ≥ 0.95 | Kiran 2025 |
| ground_effect | +21.4 % | 16–24 % | Carter 2021 |
| drag_decel | 4.6 % error | ≤ 5 % | RotorPy (Folk 2023) |
| tracking_rmse | 33.1 mm (31.1–36.8) | 10–60 | Crazyflow 2026 (single drone; here a structure of 4 modules) |
| estimate_jitter | 2.39 mm (1.97–3.12) | 0.7–3.9 | Taffanel 2021. The entry follows the paper: Lighthouse and the stock 9-state filter ([sensing.md](sensing.md#benches)) |
| **far_pair** | **0.934 T/T_hover** (0.930–0.938) | 0.95–0.98 | Kiran 2025 (62 cm apart). **Misses its range by 1.6 percentage points** ([why](aero.md#known-gaps)) |
| fluctuation_ratio | 18.7 (16.1–23.5) | 8–32 | Kiran 2025. It passes partly because two errors cancel ([why](aero.md#known-gaps)) |

## Ablation

Which effects matter most? These numbers are from a private version of the simulator, before 1.0.0 (2,245 flights), and have not been repeated since. Each effect was removed from `full` (leave one out) and added alone to `ideal` (add one in), with 8 seeds and 5 scenarios (hover, stacked pair, `tetra/4`, `box/3x3` with a failure, `dodeca/quad` on a circle). The score is the mean change of ten flight metrics, as a fraction of the size of each metric. The ranking, top first:

1. **Motor lag** (2.69): removing it changes the spread of the rotor commands 40×, attitude noise 1.0× and tracking 0.5×. It is the most important difference from a simulator that applies the commanded thrust at once.
2. **The filters of the motion sensor** (2.37): added alone to `ideal`, they change everything (4.7); inside `full` they matter little.
3. Then, when each is left out: **wind** (0.16), **unit spread** (0.14), **jets between modules** (0.11; 0.22 of tracking error, 0.27 of hover jitter), **rotor drag** (0.10), **cage drag** (0.10), **inflow thrust** (0.10), **positioning latency** (0.09), **thrust noise** (0.22 together with the other actuator noise).
4. Negligible on these flights (< 0.01): ground effect, battery sag (flights shorter than a minute), jet delay, positioning dropouts, rotor imbalance, vibration of the motion sensor, breaking welds (none broke), Lighthouse bias (positioning is motion capture by default).

## Gate

Which structures fly, and how often, is in [reproduce.md](../../reproduce.md#results). Why some fail is in [control.md](control.md#structures-that-fail-with-every-seed).

## Recorded flights

With the rotor speeds of a recorded flight and no controller, the brushless Crazyflie is 69 cm off after half a second. With the recorded attitude given it is 9 cm, close to the limit of the recording. The forces are right; a moment that tilts a moving drone is missing. Details: [real-flights.md](real-flights.md).

## Open questions

- What tilts a moving drone backwards? The recorded flights show it and the drone files leave it out.
- Is the jet model right at docking distance? No measurement covers it, and the docking failures depend on it.
- Which docking order keeps modules out of each other's jets?
- Why is the lower drone of a pair 62 cm apart pushed too hard, and why are the fluctuations in the wake 2.5 times too strong?
- The upper module of a stacked pair loses 10 % of its thrust in the measurement and none in the model.
- The torque-to-thrust ratio is 0.025 m here and 0.0074 m in the Crazyflie firmware.
- Cage material and the drone's mount are assumed, and the cage weighs what they weigh ([physics.md](../physics.md#material-rods-and-mount)). No measured cage was available.
- Values marked *unverified* need a primary source.
