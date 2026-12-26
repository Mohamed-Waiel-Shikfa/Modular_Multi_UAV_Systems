# Ideal and full realism

`realism` picks how real the physics is. It fills in the model of each part, and the controller gains and clocks that suit them.

- `realism: full`, the default, uses models of the real drone.
- `realism: ideal` is textbook physics: perfect motors, perfect sensors, rigid welds, and simple fitted air (ground effect, drag, and a bounded downwash between drones).

```bash
python simulate.py --scenario scenarios/tetra/4.yaml                   # full
python simulate.py --scenario scenarios/tetra/4.yaml --realism ideal   # ideal
```

## What full adds

Video: [Realism](https://youtu.be/SkDagG6ZasM) (2:23)

| Part | What changes |
|---|---|
| Motors | Rotors take about 72 ms to spin up instead of jumping to the commanded speed. The command is an 8-bit PWM (pulse-width modulation) value. Thrust has a little noise. |
| Battery | The voltage sags under load, and the firmware compensates as on the real drone. |
| Unit spread | No two modules are identical: mass, centre of mass, rotor tilt and motor constants vary a little. |
| Air | Rotor jets push on the modules below them, with a delay and turbulence. Ground effect, drag and wind are on. |
| Sensors | Each module flies on its own estimate of where it is (an inertial measurement unit or IMU, motion capture by default, the onboard filter), not on the true state. |
| Cages | Cages are thin rods that bend. The drone hangs on struts inside its cage, so it moves when the cage does, and its sensors feel it. The latches between modules can break. |
| Timing | Control at 480 Hz, physics at 960 Hz. |

The numbers belong to a drone: the Crazyflie 2.x, unless `drone` names another file ([drones.md](drones.md)). They come from published measurements or data sheets of the real drone where these exist. The Settings page (`python simulate.py --task replay`) names the source of each value and marks the ones that are estimates as *unverified*. Noise is never added just to make the flight look rough.

## What it means for your runs

- Flights wobble and plots are not smooth, as with a real drone.
- The controllers see the estimate. The PASS/FAIL checks and the logs judge the true state.
- Some structures never pass under `full`: `dodeca/tetradeca`, `dodeca/tetrahexadeca`, `tiling/dodecagons`, `tiling/kagome`, `tiling/octagons`, `tiling/rhombitri`, and the two `world/` files, which include some of them. The jets between stacked or mixed-size modules push them apart as they close in. `hex/7` and `dodeca/tetraquad` pass with some seeds and fail with others ([how often](reproduce.md#results)). Under `ideal` all of them pass.
- Use `ideal` as the baseline when you want to show what realism changes.
- Tilings, structures with tilted rotors, and worlds fly with rigid cages and springs between them (`structure: compliant`). [Why](dev/physics.md#which-cages-bend).
- The cages are taken as printed PLA, with the drone held on carbon rods, and around larger drones as carbon tubes. `cage_material` also offers PETG, carbon rod and a material of your own. Damping and twisting of the last two are partly estimates. With PLA a module of the Crazyflie weighs 33 g to 37 g and can lift 1.65 to 1.85 times its weight. [What the material changes](dev/physics.md#how-much-the-material-matters).
- `aero: navier_stokes` computes the airflow on a 3-D grid with the Navier–Stokes equations. It works with either preset and runs much more slowly (`scenarios/physics/`).

## Randomness

The noise and the unit spread come from `seed` (default 0), so the same command gives the same flight. Change it to see another draw:

```bash
python simulate.py --scenario scenarios/tetra/4.yaml --seed 3
```

## Choose models and effects

Every part has a model of its own. `auto`, the default, follows `realism`. Any other choice stands, so you can mix them.

| Setting | Choices besides `auto` |
|---|---|
| `aero` | none, upstream, regularised, analytic, navier_stokes |
| `structure` | rigid: nothing bends; compliant: the joints between modules bend; elastic: the cages bend |
| `actuators` | ideal, crazyflie |
| `sensing` | truth, onboard |
| `wind` | off; mean: constant; ou: slow random drift (Ornstein–Uhlenbeck); dryden: aircraft gust model |

The lists `actuator_effects`, `aero_effects` and `sensor_effects` switch single effects. They take `all`, `none`, the names to keep, or the names to leave out, each with a `-` before it. On the Fly page, in the step Physics, each effect has a switch beside its model.

The numbers behind each model have a group of their own: `python simulate.py --help air`, and likewise `wind`, `motors`, `sensors`, `joints` and `flow`.

```bash
python simulate.py --scenario scenarios/tetra/4.yaml --actuator_effects -motor_lag -thrust_noise
python simulate.py --scenario scenarios/tetra/4.yaml --aero_effects -jets
python simulate.py --scenario scenarios/tetra/4.yaml --sensing truth --structure compliant
```

## Compare the two

Fly both, then open them side by side on one clock:

```bash
python simulate.py --scenario scenarios/tetra/4.yaml
python simulate.py --scenario scenarios/tetra/4.yaml --realism ideal
python simulate.py --task replay --replay_dir results/runs/tetra-4/mujoco-ideal results/runs/tetra-4/mujoco-full
```

To measure how realistic the simulator is, and which effect matters most, see [experiments.md](experiments.md).

Next: [results.md](results.md).
