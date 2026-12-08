# Simulation models

The `realism` preset fills in automatic model choices, controller gains and timing.

- `realism: full` is the default.
- `realism: ideal` is the original simulator: perfect motors, perfect sensors, and simple air: the engine's ground effect and drag, plus the project's regularised downwash between drones.

```bash
python simulate.py --scenario scenarios/tetra/4.yaml                   # full
python simulate.py --scenario scenarios/tetra/4.yaml --realism ideal   # ideal
```

## What full adds

| Part | What changes |
|---|---|
| Motors | Rotors take about 72 ms to spin up instead of jumping to the commanded speed. The command is 8-bit PWM. Thrust has a little noise. |
| Battery | The voltage sags under load, and the firmware compensates as on the real drone. |
| Unit spread | No two modules are identical: mass, centre of mass, rotor tilt and motor constants vary a little. |
| Air | Rotor jets push on the modules below them, with a delay and turbulence. Ground effect, drag and wind are on. |
| Sensors | Each module flies on its own estimate of where it is (IMU, motion capture by default, the onboard filter), not on the true state. |
| Docking | Docked modules are joined by stiff springs that can break, not by perfectly rigid welds. |
| Timing | Control at 480 Hz, physics at 960 Hz. |

Each effect's size comes from a published measurement or datasheet of the real drone where one exists. The field's help (`--help WORD`) names the source and marks the values that are estimates as *unverified*. Noise is never added just to make the flight look rough.

## What it means for your runs

- Flights wobble and plots are not perfectly smooth. That is the point.
- The controllers see the estimate. The PASS/FAIL checks and the logs judge the true state.
- Some scenarios do not pass under `full` yet: every variant of `dodeca/tetradeca`, `dodeca/tetrahexadeca`, `tiling/dodecagons`, `tiling/kagome`, `tiling/octagons` and `tiling/rhombitri`, and the two `world/` files that include them. The jets between stacked or mixed-size modules push them apart. Under `ideal` they pass, except `tiling/kagome`, where one module never lifts off (open item).
- `ideal` reproduces the old simulator exactly. Use it as the baseline when you want to show what realism changes.
- For the most detailed physics, `structure: elastic` makes the cages flexible and `aero: navier_stokes` solves the airflow on a 3-D grid. Both work with either preset and run much more slowly (`scenarios/physics/`).

## Randomness

The noise and the unit spread come from `seed` (default 0), so the same command gives the same flight. Change it to see another draw:

```bash
python simulate.py --scenario scenarios/tetra/4.yaml --seed 3
```

## Choose models and effects

| Field | Choices after Auto |
|---|---|
| `aero` | none, upstream, regularised, analytic, navier_stokes |
| `structure` | rigid, compliant, elastic |
| `actuators` | ideal, crazyflie |
| `sensing` | truth, onboard |
| `wind` | off, mean, ou, dryden |

The `actuator_effects`, `aero_effects` and `sensor_effects` lists accept `all`,
`none`, explicit names, or a list of `-name` exclusions. In Simulate, toggle
individual effects in each active model section.

```bash
python simulate.py --scenario scenarios/tetra/4.yaml --actuator_effects -motor_lag -thrust_noise
python simulate.py --scenario scenarios/tetra/4.yaml --aero_effects -jets
python simulate.py --scenario scenarios/tetra/4.yaml --sensing truth --structure elastic
```

## Compare the two

Record both into separate folders, then open them side by side on one clock:

```bash
python simulate.py --scenario scenarios/tetra/4.yaml --output_folder results/full
python simulate.py --scenario scenarios/tetra/4.yaml --realism ideal --output_folder results/ideal
python simulate.py --task replay --replay_dir results/ideal results/full
```

To measure how realistic the simulator is, and which effect matters most, see [experiments.md](experiments.md).

Next: [results.md](results.md).
