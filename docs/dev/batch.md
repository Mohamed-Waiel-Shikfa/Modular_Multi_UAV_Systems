# Many flights at once

`task: batch` flies one scenario many times at once. With many seeds it says how often it works:

```bash
python simulate.py --scenario scenarios/box/3x3.yaml --task batch --batch_flights 1000                  # here
python simulate.py --scenario scenarios/box/3x3.yaml --task batch --batch_flights 1000 --cluster true   # on a graphics card
```

The first 64 flights are recorded as well (`batch_record`, 4 to 1,024, or 0 for none), for the page that lays them over each other ([results.md](../results.md#many-flights-in-one-picture)): `flights.json` and `flights.bin`, 16 bytes per module and picture at 20 pictures a second.

**One setting that changes.** `batch_vary`, `batch_values` and `batch_chance` give every flight a value of its own ([experiments.md](../experiments.md#how-much-can-it-take)). `config/vary.py` lists the settings that can: numbers and choices of the mission, the control, the air, the wind, the motors, the sensors and the joints, and the drone's weight, inertia and thrust. What makes another structure or another mission cannot, because all flights are drawn and judged as the first one. Each flight's settings are worked out anew from its value (`loader.again`), so whatever follows from the setting follows here too. For a setting that goes from one value to another, `tasks/batch.py` (`limit`) finds the stretch in which it holds: the one that the fewest flights contradict.

The run prints the share that passes with its 95 % range, the errors, why flights were given up, and the seeds that fail. Every flight stands in `batch.json` in the output folder, and `summary.json` says what produced it, so `task: results` lists a batch like any other result. Structures without flexible cages also need MuJoCo Warp: `pip install ".[batch]"`.

## How it works

The code is in `modular_uav/batch/`. Every model of the physics and the sensors is a set of kernels, small compiled functions, and single flights use the same ones ([architecture.md](architecture.md#a-run-step-by-step)). For a batch the mission is made of kernels too. A kernel runs once per module, rotor, cage node or latch, all at the same time. They are written with [NVIDIA Warp](https://nvidia.github.io/warp/), which compiles them for an NVIDIA graphics card (CUDA) or for the processor.

- **One table for everything.** All modules of all flights are rows of one table, and a flight owns a run of rows. So flights in a batch may differ in structure, settings and seed, and one more setting costs nothing but its planning, about 0.1 s for nine modules. They share only the clock.
- **The planning code is the simulator's own.** Layouts, cage modes, controller gains and the differences between units are worked out by the same Python as for a single flight (`build.py`). Only what runs in every step is a kernel.
- **A step is recorded once.** After the first control step the graphics card replays the recording without Python.
- **Random numbers have no state.** Philox 4x32-10 turns seed, step and place into noise. A flight comes out the same alone, in any batch, and again tomorrow.
- **Double precision** for positions, mechanics and the estimator. Wind and jets are computed in single precision, from distances taken in double.

| File | Kernels for |
|---|---|
| `motors.py` | motors, battery, imbalance |
| `air.py` | wind, jets with their delay, ground effect, thrust and drag |
| `sensors.py` | motion sensor, positioning, Kalman filter |
| `cages.py` | bending cages |
| `joints.py` | contacts and latches |
| `stiff.py` | the fitted air of `realism: ideal`, compliant welds |
| `control.py`, `mission.py` | controllers, phases of the mission, the way home |
| `bodies.py`, `engine.py` | motion of the modules |

With flexible cages an engine only moves free bodies, and `bodies.py` does that with MuJoCo's own formula. Where modules are welded or cages do not bend, [MuJoCo Warp](https://github.com/google-deepmind/mujoco_warp) moves them. It computes in single precision, and is slow on a processor.

### Latches and contacts

The latches of a structure form one system of equations. Latches that share no module are eliminated at the same time, in an order that is worked out before the flight (`build.elimination`): 8 rounds for 3 × 3 boxes, 37 for 8 × 8. How two latches answer to each other through the cage they share is a sum over its bending modes. That sum is constant, so it is computed once.

## How it was checked

Every model was written twice, first in NumPy and Numba and then as kernels. Both versions flew the same missions side by side, with the same random numbers, each on its own controllers. The largest distance between them:

| Mission | Distance |
|---|---|
| free bodies against MuJoCo, 2,000 steps | 7e-15 m |
| `box/pair`; `box/3x3` with a failure; `hex/7` on a circle; distributed control; `dodeca/quad` with outdoor wind and Lighthouse | 1e-12 to 8e-12 m |
| the same with wind and jets in single precision | 3e-6 m |
| compliant welds and tilted rotors, through MuJoCo Warp | 5e-5 m |

Only the kernels were kept. `tests/test_batch.py` flies a short mission twice, once with `simulate.py`'s own loop and engine and once as a batch. The two stay within 1e-5 m.

The motor driver's 8-bit steps and the IMU's converter are off in these comparisons: a rounding of 1e-16 can flip one of their steps, and two right answers then differ by a whole step.

After its cages have bent beyond their limit, a drone's body can hit the ground. Only MuJoCo knows that contact, so a crash looks different from then on. Such a flight has been given up by then.

## How fast

`box/3x3`, `realism: full`, 13 s of flight:

| Computed on | At once | Flights per minute |
|---|---|---|
| one flight at a time, 16 processor cores (`task: gate`) | 16 | 55 |
| `task: batch`, one core of a laptop processor from 2023 | 1 | 12 |
| `task: batch`, the same laptop, 8 of its 16 cores (the default) | 8 | 59 |
| `task: batch`, the smallest slice of an NVIDIA H200, a seventh of the card (`1g.18gb`) | 256 | 468 |
| | 1,024 | 649 |
| | 4,096 | 704 |

A flight takes 2.7 MB, so about 5,000 fit into the 18 GB of the slice. A step of 1,024 flights (two steps of physics and one of control) takes 8 ms on the way in, 12 ms docked and 41 ms on the ground, where every cage has eight contacts. The air at the rods is the largest single part.

## Results

The pass rates of the structures that depend on the seed are in [reproduce.md](../reproduce.md#results).
