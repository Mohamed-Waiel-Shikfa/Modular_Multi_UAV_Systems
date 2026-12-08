# Realism layer: flight control under `realism: full`

Level: L1 (per-module and assembly geometric SE(3) control on the onboard estimate, realistic actuators).
Scope: what changed in the controllers so every scenario flies at `realism: full`, `aero: analytic`,
why, and the gate result per backend. Physics and noise are untouched: every effect stays at its cited value.
`realism: ideal` resolves every new field to the old behaviour and stays bit-identical
(`tests/test_realism_ideal.py`).

The ideal and full columns below are what the automatic settings resolve to under each preset. They follow the model each setting compensates for, not the realism label, so mixed choices get a consistent controller:

- `freq` 480 Hz when any substep model runs (aero analytic, structure compliant, actuators crazyflie, sensing onboard, wind on), else 240 Hz.
- `motor_lag_comp` = `motor_tau_rise`, `att_ki_ratio` 0.1 and `pos_froude` true with `actuators: crazyflie`.
- `hover_t` 3 s with `aero: analytic`, else 1 s.
- `assembly_rate` mean with `structure: compliant`.
- `hover_controller` geometric with `actuators: crazyflie` or `sensing: onboard`.

Both presets resolve exactly as before. Example: `realism: ideal` with `actuators: crazyflie` and `sensing: onboard` now docks and passes (before this rule: 90 cm error, an unstable attitude loop with lagging rotors and no lag compensation).

## 1. Why the old gains failed (evidence, default seed, MuJoCo unless noted)

| Run | Result |
|---|---|
| hover task, stock `DSLPIDControl`/`PIDControl` at 48 Hz, realism full | 3.6 m drift; all actuator effects off 4 cm; unit spread off 23 cm; CoM 1 mm alone 5.4 m, rotor tilt 1 deg alone 1.4 m; 96 or 480 Hz no better (lead's runs) |
| `tetra/4/base`, `box/3x3/base`, both backends, old `motor_fall_coeff` 2.646e-3 (spin-down ~0.12 s) | no snap; passes with `--actuator_effects -motor_lag`; `att_wn_rp` 6-15 all fail |
| same after `motor_fall_coeff` 5.0e-3 (~63 ms) | still no snap: worst offsets 40-171 cm (modules tumble) |
| one tetra-caged module, geometric controller, `att_wn_rp` 20, 10 s at 1 m | tumbles (tilt 117 deg); fine with spread off, or rotor lag off; `--sensing truth` tumbles too, so not the EKF |
| same, `att_wn_rp` 12 | flies (0.5 cm, 5 deg trim tilt), but `box/3x3/base` on PyBullet then fails to snap at 12 and 14: modules dip 20-40 cm as the flat formation closes (jets off: passes) |

Cause: with a first-order rotor of time constant tau behind the attitude PD (KR = wn^2, KW = 2 zeta wn), the
closed loop is tau s^3 + s^2 + KW s + KR, stable only for KW > tau KR, i.e. wn < 2 zeta / tau
= 1.6 / 0.072 = 22 rad/s. `att_wn_rp` 20 sits on the edge; the EKF, PWM quantisation and firmware filters push
it over. Lowering wn buys margin but softens the disturbance rejection the docking approach needs (neighbour jets
and wake loads at a few cm spacing).

## 2. What changed

| Field | ideal | full | What it does |
|---|---|---|---|
| `motor_fall_coeff` | 5.0e-3 (both) | | spin-down ~63 ms near hover: Crazyflow 2026 spin-down/spin-up ratio applied to Eschmann 2024's 72 ms (derived, *unverified*); the old 2.646e-3 gave ~0.12 s (`docs/dev/realism/realism_actuators.md`) |
| `motor_lag_comp` | 0 | `motor_tau_rise` (72 ms, x sqrt(k)) | rotor-lag compensation: each rotor is commanded through the lead-lag (tau s + 1)/(tau s / gain + 1), which inverts the nominal first-order rotor up to gain / tau and caps the high-frequency gain |
| `motor_lag_comp_gain` | 4 | 4 | that cap. Unbounded (tau / dt = 35 at 480 Hz) the derivative amplifies gyro noise and the compliant-weld modes: the single module flies, but `tetra/4/base` sags 20-30 cm after the snap or never snaps (also with rigid welds). 2, 4 and 8 all pass `tetra/4/base` |
| `att_ki_ratio` | 0 | 0.1 | attitude integral KiR = 0.1 wn^3 on the body-frame attitude error, as the Crazyflie firmware's attitude and rate integrals (`pid_attitude`: roll/pitch KI 3, rate KI 500) trim constant torque biases (CoM offset, rotor tilt, kf/km spread). Without lag compensation it destabilised the loop (tilt growing 3 to 31 deg over 10 s at wn 12); with it, 2 deg |
| `att_i_max_deg` | 10 | 10 | anti-windup: the integral may move the attitude equilibrium by at most 10 deg (|KiR i| <= KR x 10 deg); a 1 mm CoM offset needs ~2.7 deg on a bare CF2X at wn 20 |
| `assembly_rolloff_hz` | 20 | 20 | first-order roll-off after the assembly controller's compensation (only active with it, so ideal is untouched). With the lead alone, `tetra/recursive/base` (20 modules) sank 16 cm in the 1 s after the snap: its rotor commands chattered rail to rail (std 10 000 rpm on a 13 000 rpm mean) at 75 Hz, the compliant-weld mode (`bushing_freq_hz` 80), and the clipping ate the mean thrust. Rigid welds (`structure: rigid`) 0.8 cm, bushing damping 0.7 1.4 cm, roll-off 10 or 20 Hz 0.5 cm, 30 Hz 11.6 cm. Applied to single modules too (they have no such mode) it costs phase and they crash, so it is assembly-only |
| `assembly_rate` | `first` | `mean` | the assembly damps the mass-weighted mean of every module's gyro (assembly frame) instead of module 0's, averaging out relative weld modes (recursive with roll-off 20: 0.5 cm vs 4.8 cm with module 0's) |
| `pos_froude` | false | true | `pos_wn` and `module_wn` x k^-1/2 like the attitude loop. A lone k = 4.57 octagon module (rotor 0.15 s, attitude 9.3 rad/s vs unscaled position 4 rad/s) oscillated to 43 deg tilt in every single-effect ablation (lag, spread, jets, PWM, battery, inflow, wind off) but was steady at `module_wn` 2.5 and with this scaling (2-3 deg) |
| `hover_t` | 1 s | 3 s | mission timing (spec section 12, second remedy): the assembly hover check is taken at the end of the post-snap hover. Closing the formation adds the neighbours' jet and wake loads at once; the assembly integral (`pos_wn` 2.5, `ki_ratio` 0.256) needs 2-3 s to learn the deficit. `hex/7/base`: 5.7 cm at 1 s, 4.0 cm at 2 s, 1.4 cm at 3 s; jets off 0.7 cm at 1 s. Scenarios that already set it (stacked dodecas, 5 s) keep theirs |
| `hover_controller` | `stock` | `geometric` | the hover task flies the project's geometric controller at `freq` on the onboard estimate. Upstream `DSLPIDControl` (Mellinger's firmware gains, roll/pitch torque integral zero) at 48 Hz cannot be edited (submodule) and drifts metres on realistic unit spread; `stock` stays selectable |

Rotor-lag compensation is what motor-dynamics-aware controllers do (Faessler et al. 2017; INDI: Smeur et al.
2016, Tal and Karaman 2021). The controller uses the nominal spin-up time constant, not the per-unit truth, and
the same lead on spin-down although the real spin-down is drag-limited (~63 ms): the mismatch is part of the
test. `att_wn_rp`, `att_zeta`, `pos_wn`, `module_wn` (at k = 1) and `ki_ratio` are unchanged. Every new field
is a `Field` (YAML key and CLI flag); the realism-dependent ones are null by default and resolved in
`config/loader.py:resolve`, as `freq` already was.

## 3. Gate (`scenarios/realism/gate.yaml`, default seed, `aero: analytic`)

83 runs per backend at the time of the run (75 docking scenarios, 2 worlds, 6 hover; `hover/dodeca`, `hover/hex` and `hover/triangle` were deleted afterwards, and every layout is now one file that the gate flies as base, circle and fail, so a gate run today is 80 scenarios). Measured with the full gate on each backend,
plus the scenario-YAML timing changes (`tiling/snub/*` `hover_t: 5.0`; `dodeca/hexa6dof/circle` and
`dodeca/tetraquad/circle` `lap_t: 16.0`; `dodeca/tetraquad/*` `close_t: 8.0`) re-run one by one afterwards.
A fresh full gate with every change in was started at the end of this session (`results/gate_mujoco`,
`results/gate_pybullet`) and its numbers are not yet in this table.

| | before (old gains, `motor_fall_coeff` 5e-3) | MuJoCo | PyBullet |
|---|---|---|---|
| pass | 33 / 83 (MuJoCo) | 63 / 83 | 63 / 83 |
| hover/* (6) | 6 | 6 | 6 |
| box, tetra, triangle, hex, dodeca quad/hexa/hexa6dof/tetraquad, tiling elongated/snub | | all pass | all pass |
| dodeca tetradeca, tetrahexadeca (6) | | fail | fail |
| tiling octagons, kagome, dodecagons, rhombitri (12) | | fail | fail |
| world paper, zoo (2) | | fail | fail |

The 20 remaining failures per backend are the expected failures of section 4.

## 4. Expected failures

Two families still fail at the default seed on both backends. Both pass with `--aero_effects -jets`, so the
controllers fly them; they are the jet model (Kiran 2025 Crazyflie jet law, applied here in the near field,
z/l below the merge length 6.5, where it is *unverified*) acting on a geometry where one module docks inside
another's jet. They are recorded as expected failures of this model, not as proven real-drone failures; the open
question is the near-field jet, and the remedy, if real, is a docking order (fill the lower layer, then lower the
top module in), which is a mission change, not a gain.

| Scenarios (x base, circle, fail) | MuJoCo / PyBullet | Evidence (MuJoCo unless noted) |
|---|---|---|
| `dodeca/tetradeca`, `dodeca/tetrahexadeca` | NO SNAP, 148 / 143 cm and 250 / 111 cm | jets off: pass. Slower closure (`close_t` 8 s, which rescues `tetraquad`) still crashes (244, 164 cm) |
| `tiling/octagons`, `kagome`, `dodecagons`, `rhombitri` (k = 1.97 squares or 1.03 triangles beside k = 4.6-6 polygons) | NO SNAP, 90-180 cm | octagons: the small square modules beside the k = 4.57 octagons are pushed down as the tiling closes and fall to the ground (z 0.98 to 0.05 m) with rotors at their maximum 12-17 % of the time; the octagons stay level. Jets off: pass (2.6 cm); receiving-rotor inflow off: 19 cm; `close_t` 8 s: still 76 cm |
| `world/paper`, `world/zoo` | fail | they include the scenarios above (`dodeca/tetradeca`, tiling); their other sub-scenarios pass |

`dodeca/tetraquad` was in this family with the 4 s closure (NO SNAP 24 / 20 cm: the lower modules fly level until
the formation closes, then swing +-20 cm with up to 29 deg tilt under the top module's jet); with `close_t: 8.0` in
its YAML (mission timing) it passes on both backends.

## 5. Reproduce

```bash
python simulate.py --scenario scenarios/realism/gate.yaml --gate_backends mujoco --output_folder results/gate_mujoco
python simulate.py --scenario scenarios/realism/gate.yaml --gate_backends pybullet --output_folder results/gate_pybullet
python simulate.py --scenario scenarios/tetra/4.yaml --motor_lag_comp 0          # the tumble of section 1
python simulate.py --scenario scenarios/hover/tetra.yaml --hover_controller stock      # the stock PID drift
```
