# Realism layer: overview

Entry point for `realism: full`, the default since November 2026. The advisors' finding was that the
simulation looked too smooth: motion that looked animated, no effect of one drone's air on another, plots that
were too clean and docking that was too easy. This layer replaces the idealised parts of the two upstream
simulators with models of the real Crazyflie 2.1 (brushed), each switchable and each checked against
published measurements. No hardware was available, so every check uses published data.

Details live in the per-part documents; this page says what exists, how to run and view it, and what the
evidence shows.

| Part | Document |
|---|---|
| Motors, PWM, battery, unit spread, compliant welds | [realism_actuators.md](realism_actuators.md) |
| IMU, positioning, onboard estimator | [realism_sensing.md](realism_sensing.md) |
| Rotor aerodynamics, jets between drones, ground effect, drag, wind | [realism_aero.md](realism_aero.md) |
| Controller changes the real dynamics needed | [realism_control.md](realism_control.md) |
| Layered recording, viewer, gallery, video | [realism_viz.md](realism_viz.md) |
| Scorecard, ablation, gate, CPU proof | [realism-evidence.md](realism-evidence.md) |

## What `realism: full` changes

One batched pass per physics substep (`physics/realism.py`, 960 Hz; control at 480 Hz) turns each module's
commanded rotor speeds into one world-frame wrench for the engine and runs every module's sensors and estimator.
The controller sees the onboard estimate (`Sim.state`). Checks, logs and plots judge the truth
(`Sim.true_state`). `realism: ideal` never builds the layer, so the upstream path runs bit-identically
(`tests/test_realism_ideal.py`). The engines' hidden velocity damping is off under `full`.

| Group | Effects (each one a field; L1 unless noted) |
|---|---|
| Actuators | first-order spin-up (72 ms) and drag-limited spin-down, 8-bit PWM, Bitcraze PWM-to-thrust curve, thrust noise (OU, 1.5 %), unit-to-unit spread of kf, km, rotor tilt, mass and CoM, rotor inertia torques, rotor imbalance (IMU only) |
| Power | battery as a 1-RC Thevenin circuit (sag under load), firmware battery compensation |
| Aerodynamics (`aero: analytic`) | BEMT inflow thrust and vortex-ring state, rotor drag and flapping (RotorPy), ground and ceiling effect (Carter 2021), rotor jets between modules with transport delay, skew and wake turbulence (Kiran 2025), frame and cage drag, OU or Dryden wind |
| Connectors | compliant 6-DOF welds (about 80 Hz modes) that break at 9.8 N or 0.29 N m (`structure: compliant`) |
| Sensing | BMI088 IMU (noise density, bias walk, scale, misalignment, quantisation, vibration), firmware low-pass filters, mocap (100 Hz, 17 ms), Lighthouse or UWB with jitter, bias, latency and dropouts, the firmware's error-state EKF |
| Timing | control 480 Hz, physics 960 Hz (`physics_hz`) |
| Model choices | Aerodynamics, structure, actuators, sensing and wind are independent. Auto follows the preset. Local CFD and analytic aero are separate choices. |

Noise is never a stand-in for physics: every noise term models a measured property of a part (motor, IMU,
positioning system), with its source in the field's help and the per-part document.

## Run and view

```bash
python simulate.py --scenario scenarios/tetra/4.yaml                   # full realism, all layers recorded
python simulate.py --scenario scenarios/tetra/4.yaml --realism ideal   # the upstream physics, for comparison
python simulate.py --scenario scenarios/tetra/4.yaml --layers rotors,flow   # record only these (plus core)
python simulate.py --scenario scenarios/tetra/4.yaml --layers -smoke,-flow  # record all but these
python simulate.py --task replay --replay_dir results                       # gallery of every run under results/
```

Every run records its layers by default (`layers: all`): true pose and setpoints, the onboard estimate, rotor
thrust, speed, command and force, the forces on each module, smoke tracers, air-flow slices, weld strain, IMU
output and battery. Recording reads state only, so the physics is identical with `layers: none`. The viewer
shows the layers live with a toggle each; the gallery lists many runs and opens two side by side.

## Evidence

### Scorecard: does each part match published measurements? (`scenarios/realism/scorecard.yaml`)

10 of 13 banded entries pass (default seed, MuJoCo):

| Entry | Value | Band | Source |
|---|---|---|---|
| motor_step | 0.072 s | 0.070–0.074 | Eschmann 2024 |
| pwm_curve | 2.8 % max error | ≤ 3 % | Bitcraze |
| battery | 3.69 V | 3.62–3.72 | Bitcraze bench table |
| imu_static | 2.41e-4 rad/s/√Hz | 2.16–2.64e-4 | BMI088 datasheet |
| imu_hover | 1.78 m/s² | 1.5–5.0 | AirSim, unverified for the Crazyflie |
| stacked_pair | 0.648 T/T_hover | 0.58–0.72 | Kiran 2025 (bare module, as measured) |
| offset_decay | 0.979 T/T_hover | ≥ 0.95 | Kiran 2025 |
| ground_effect | +21.4 % | 16–24 % | Carter 2021 |
| drag_decel | 4.6 % error | ≤ 5 % | RotorPy (Folk 2023) |
| tracking_rmse | 38.7 mm | 10–60 | Crazyflow 2026 (single drone; ours is a 4-module assembly) |
| estimate_jitter | 2.11 mm | 0.7–3.9 | Taffanel 2021 (Lighthouse). The entry follows the paper's protocol: Lighthouse and the stock 9-state filter (`ekf_acc_bias: false`, `ekf_acc_model: full`, as `hover_jitter.yaml`). The flight default (bias-estimating EKF) is unchanged and gives 0.14 mm. |
| **far_pair** | **0.945 T/T_hover** | 0.95–0.98 | Kiran 2025 (62 cm apart). **Fails by 0.5 point.** Was 0.928 when the bench flew the scenario's box cage; Kiran flew bare Crazyflies. Of the rest: frame drag in the merged jet about 0.6 point (area *unverified*), and the indoor-wind realisation moves the 1.2 s mean by about ±1 point between seeds (6 seeds: 0.920–0.951, mean 0.939). Not tuned. |
| fluctuation_ratio | 27.5 | 8–32 | Kiran 2025, Figs. 5b/6b colour bars at Δz/l = 4: std 2.1e-2 W (lower) and 1.3e-3 W (upper), ratio 16, not the "two orders of magnitude" of the text. The old band 30–300 followed the text. Absolute level: the model's lower std is 5.4 % W, 2.5× Kiran's 2.1 % W (wake turbulence intensity too high, unverified), so the ratio passes partly because the upper std (0.20 % W, wind) is also 1.5× too high. |

### Ablation: which effects matter most? (`scenarios/realism/ablation.yaml`)

The recorded ablation used 2,245 runs with the earlier switches and noise groups, each removed from `full` (leave-one-out) and added alone to
`ideal` (add-one-in), 8 seeds, 5 scenarios (hover, stacked pair, tetra/4 hover, box/3x3 failure, dodeca circle).
Score = mean |change| of ten flight metrics as a fraction of each metric's size. Ranking, top first:

1. **Motor lag** (2.69): removing it changes the rotor-command spread 40×, attitude noise 1.0×, tracking 0.5×. It is the single most important difference from the old simulator, which applied commanded thrust instantly.
2. **IMU firmware filters** (2.37): added alone to `ideal`, they change everything (4.7); inside `full` they matter little.
3. Then, as leave-one-out changes of the composite: **wind** (0.16), **unit spread** (0.14), **jets between modules** (0.11; 0.22 of tracking error, 0.27 of hover jitter), **rotor drag** (0.10), **cage drag** (0.10), **inflow thrust** (0.10), **positioning latency** (0.09), **thrust noise** (0.22 together with the other actuator noise).
4. Negligible on these flights (< 0.01): ground effect, battery sag (flights shorter than a minute), jet delay, positioning dropouts, rotor imbalance, IMU vibration, weld breakaway (no weld broke), Lighthouse bias (positioning is mocap by default).

Compute (CPU proof): 2245 runs in 3 h 55 min on 13 workers, 11.9× faster than serial, CPU 82 % busy on
average over 16 hardware threads (`results/realism/ablation/cpu.json`).

### Gate: does every scenario still fly?

126 of 166 runs passed under `realism: full` at the last full gate run (83 scenarios × MuJoCo and PyBullet, default seed, all layers
recorded; three hover files, `hover/dodeca`, `hover/hex` and `hover/triangle`, have been removed since, and they passed, so the same state is 60 of 80 per simulator; `results/gallery/full/gate.md`). The same 20 scenarios fail on both simulators: every variant of
`dodeca/tetradeca`, `dodeca/tetrahexadeca`, `tiling/dodecagons`, `tiling/kagome`, `tiling/octagons` and
`tiling/rhombitri`, and the two world files that include them. They pass with the jets between modules off: the
near-field jet model, and a docking order that keeps modules out of each other's jets, are the open questions.
Under `realism: ideal` all of them pass, as before. Table and analysis: [realism_control.md](realism_control.md)
section 3.

Compute (CPU proof): the 166 runs took 33 min on 16 workers, 14.4× faster than serial, CPU 91 % busy on average
(`results/gallery/full/cpu.json`).

### Gallery: every run, every layer

`python simulate.py --task replay --replay_dir results/gallery` serves all of them (184 runs, 7.3 GB: the 166 gate
runs, ideal twins of four key scenarios, and the realism hover demos) at `http://127.0.0.1:8765/`. Re-record with
the gate scenario and `--layers all --output_folder results/gallery/full`.

## Open items (after the 29 November meeting)

- Sweep-angle Lighthouse fusion in the EKF (estimate_jitter).
- Far-field jet decay (far_pair misses by 0.5 point) and the absolute wake force level (lower std 2.5× Kiran's) against Kiran 2025; near-field jet validation, which gates the stacked-dodeca docking failures.
- Docking order for the dodeca configurations so no module docks inside another's jet.
- Higher-fidelity flow (vortex or CFD tier) and the compute-budget parameter that picks a tier per scenario; onboard/offboard compute split; elastic structure by default.
- The KM/KF ratio: upstream 0.025 m against the firmware's 0.0074 m.
