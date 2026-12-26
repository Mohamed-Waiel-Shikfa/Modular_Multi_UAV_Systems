# Performance: the controllers, a physics step, and graphics cards

## The three controllers

`controller` picks who computes the rotor speeds after docking.

| Value | What flies the structure | What a module knows |
|---|---|---|
| `centralised` (default) | One controller for the whole structure, which splits the force and moment over all rotors | Everything |
| `decentralised` | Every module, each with its share of that controller, for its own rotors. No messages | Its own state, and the plan: its slot, the structure's mass and inertia, and the path |
| `distributed` | The same, plus a correction from its docked neighbours | The same, and its neighbours' position and velocity errors |

A docked module knows its slot, so its own pose gives it the pose of the whole structure (`control/geometric.py`). It runs the structure's controller on that and commands its own four rotors. Three things differ from the centralised one:

- Its position integral is its own. It starts from what the module learnt during the approach.
- It has no attitude integral. Docked modules never agree exactly on the attitude, and their integrals drift apart: up to 20° in ten seconds, until some rotors stop and others saturate.
- Its attitude loop is slower, `local_att_wn` = 12 rad/s instead of 20. One module's gyro also feels the structure bend. The 3 × 3 grid on compliant welds bends at 12 Hz, and at 20 rad/s the modules feed that vibration. Anything from 8 to 15 rad/s flies.

Letting each module keep the controller it approached with does not work: the structure then swings by up to 35°. An outer module takes the tilt for a height error, and gains made to turn one module are too weak for the whole. The inertia of a 3 × 3 grid is 13 times that of its modules added up, so the attitude loop falls from 20 to 5.5 rad/s, next to the position loop.

The neighbour correction for module i is an extra acceleration, Σⱼ [`coordination_kp` (eⱼ − eᵢ) + `coordination_kd` (ėⱼ − ėᵢ)] / (largest number of neighbours any module has), where e is the position error of the structure as each module sees it. Messages are instantaneous and never lost. Docking and mission phases are supervised centrally for all three, so `decentralised` describes flight control only. The local controllers need upright rotors (`tilt: none`).

## How long the controllers take

All three run the same compiled control law (`steer` in `batch/control.py`): the centralised controller is one with every rotor, the local ones are one per module with four rotors each.

There are two different costs.

- **On each drone.** Every real module has its own processor. Its cost is one module's work.
- **On one machine.** A simulation has to do the work of all modules.

Microseconds per control step, on one core of a laptop processor from 2023, with version 2.0.0. A control step at 480 Hz lasts 2,083 µs.

| Modules | Centralised | One drone, decentralised | All modules, decentralised | All modules, distributed | Compiled code only: centralised | Compiled code only: all modules |
|---|---|---|---|---|---|---|
| 4 | 5.8 | 4.1 | 4.2 | 4.2 | 1.8 | 2.5 |
| 9 | 6.2 | 4.1 | 5.1 | 5.3 | 2.0 | 3.4 |
| 16 | 6.8 | 4.0 | 6.3 | 6.8 | 2.3 | 4.5 |
| 64 | 9.6 | 3.9 | 15 | 17 | 4.4 | 13 |
| 144 | 14 | 4.0 | 30 | 34 | 8.0 | 27 |
| 256 | 20 | 3.8 | 52 | 59 | 14 | 47 |

`python -m modular_uav.evidence.controller_timing` measures it again. The first four columns include handing over the states from Python, which a drone would not have to do. About 1.5 µs of the compiled code is the start of a recorded step.

- **On each drone, local control is cheaper for every structure.** Its cost stays the same whatever the size, while the centralised controller has to serve every rotor.
- **On one machine it cannot be.** Each module repeats the fixed part of the law, its position and attitude errors. The centralised controller does that once: 14 against 47 µs for 256 modules.
- **Threads and processes** do not pay. Handing 256 states to 4 workers and getting the thrusts back took 23 µs with processes, 27 with MPI and 2,600 with Ray, with no work done.

## Where a step spends its time

One physics step (1/960 s) of docked box modules that hover under `realism: full`, on one core of a laptop processor from 2023, with version 2.0.0. The kernels are the whole physics but the engine ([architecture.md](architecture.md#a-run-step-by-step)). The last column is the largest part of the step.

| Run | One step | Of it the kernels | Largest part |
|---|---|---|---|
| `box/pair` | 0.11 ms | 0.06 ms | cages 16 %, joints 12 % |
| `box/3x3` | 0.36 ms | 0.29 ms | joints 30 %, cages 26 % |
| 8 × 8 boxes, flexible cages | 4.3 ms | 4.0 ms | jets at the rods 40 % |
| 16 × 16 boxes, flexible cages | 43 ms | 42 ms | jets at the rods 62 % |
| 16 × 16 boxes, compliant welds | 41 ms | 39 ms | jets at the rods 74 % |
| `box/3x3`, Navier–Stokes, 50 mm cells | 4.4 ms | 0.23 ms | flow 95 % |
| `box/3x3`, Navier–Stokes, 25 mm cells | 10 ms | 0.24 ms | flow 98 % |

- **Real time.** The physics of `box/3x3` takes a third of real time. A whole flight of 21 s took 10 s, start-up and controllers included. Up to about 20 modules the physics keeps up with real time.
- **The jets grow with the square of the size**, because every rod asks every rotor of the structure. With 64 modules and more they decide.
- **One flight stays on the processor.** A graphics card answers thousands of flights at once, but a single small one does not fill it: a trip to the card and back takes about 0.15 ms, half a step of `box/3x3`. Many flights go there with `task: batch` ([batch.md](batch.md#how-fast)). Studies of many settings run as separate processes, one per core (`evidence/ensemble.py`).
- **The simulated flow** is the one part of a single flight that gains from a card, as the next section shows.

## The flow solver on a graphics card

```bash
pip install '.[cuda]'
python simulate.py --scenario scenarios/box/3x3.yaml --aero navier_stokes --ns_backend cuda
python -m modular_uav.evidence.flow_timing            # measures the table below on your computer
```

`ns_backend` picks the device. `native`, the default, is the processor and needs no extra package. `cuda` needs an NVIDIA card and CuPy, the counterpart of NumPy for these cards. If either is missing, the run stops before the flight and says which. For a cluster, see [cluster.md](../cluster.md).

All work of the flow in one physics step, in milliseconds: nine docked boxes, median of 60 steps.

| Cell size | Cells | 1 thread | 4 threads | 8 threads | Card | Card against 1 thread |
|---|---|---|---|---|---|---|
| 100 mm | 4,096 | 1.50 | 1.39 | 1.46 | 1.89 | 0.8 times |
| 50 mm | 7,168 | 2.10 | 1.60 | 1.65 | 1.90 | 1.1 |
| 35 mm | 20,736 | 3.11 | 2.16 | 2.10 | 1.89 | 1.6 |
| 25 mm, the default | 49,152 | 4.88 | 3.41 | 2.99 | 1.93 | 2.5 |
| 17.5 mm | 156,672 | 13.9 | 8.32 | 6.68 | 2.19 | 6.3 |
| 12.5 mm | 376,832 | 33.1 | 19.3 | 12.4 | 2.66 | 12 |
| 10 mm | 634,752 | 90.2 | 51.4 | 28.7 | 4.26 | 21 |

Processor: Xeon Gold 6548Y+. Card: one seventh of an NVIDIA H200, with 18 GB of memory. All in one job. At 10 mm some steps need two substeps, so the quartiles are wide there (51 to 104 ms on one thread, 3.5 to 4.4 ms on the card).

- **The card wins from about 7,000 cells against one thread, and from about 14,000 against four or eight.** Below that its fixed cost of 1.9 ms decides. About 1.2 ms of it is Python that the processor path pays too.
- **Building the kernels** takes 1.4 s, once. CuPy keeps them in `~/.cupy`, and the first step of later runs takes 0.3 s.
- **To the card** go the points and forces of the modules: 53 kB in 3 transfers per step. **Back** come air speeds and a few numbers: 6 to 7 kB in 6 transfers. The velocity field, 9 MB at 377,000 cells, stays there.

The whole simulation in `scenarios/physics/ten-modules.yaml`, two nested grids with up to 360,000 cells, 240 steps per simulated second. None of them keeps up with real time, which leaves 4.2 ms for a step:

| | One step, mean | Simulated against real time |
|---|---|---|
| 1 thread | 24.9 ms | 0.17 |
| 4 threads | 14.4 ms | 0.29 |
| Card, OpenCL (32-bit) | 9.6 ms | 0.43 |
| Card, CUDA | 4.6 ms | 0.89 |

On the card the nested grid is hardly needed: a uniform 25 mm grid of 2.3 million cells (`--ns_farfield_ratio 1 --ns_max_cells 5000000`) takes 6.7 ms per step in the same scenario, against 89 ms on four threads (medians).

### Precision

Both devices compute in 64-bit numbers with the same equations. On each kind of boundary the air speeds of a small grid differ by at most 6 × 10⁻¹⁵ m/s after 24 steps and 3 × 10⁻¹⁴ m/s after 480. That is rounding. Over a flight the difference grows, about 50 times per simulated second, because the wake amplifies it. A whole flight of `box/pair` (50 mm cells: take-off, docking, hover, landing) passes the same checks on both, with the same hover error of 1.1 cm. Its modules are 0.02 mm apart in the hover and at most 0.7 mm in the landing. That is the model and not the card: two flights on the processor whose air density differs in the 16th digit part just as fast, to 1.3 mm in the landing.

`tests/test_cuda.py` asks for 10⁻¹² m/s after 24 steps on every boundary and on moving, splitting and nested grids, and for 10⁻⁹ over a whole hover. It is skipped where there is no card. The device is one of a result's settings, so a saved flight says where its flow was computed.

Two runs on the card differ from each other by as much as the card from the processor, because its threads add up the forces in no fixed order. A seed repeats a flight bit by bit on the processor only.

Consumer cards compute 64-bit numbers far more slowly than 32-bit ones, unlike the H200. Nothing here was measured on one, so time it first.

### One source for both devices

`physics/cfd/kernels.cpp` holds every equation once, as the body of a loop over cells. g++ builds it for the processor and NVIDIA's runtime compiler for the card. Three parts exist for one device only:

| Part | Why it cannot be shared |
|---|---|
| The top of `kernels.cpp`, about 35 lines per device | How a loop runs: OpenMP threads on the processor, one thread per cell on the card, each with its own way to find a maximum or a sum |
| `native.py`, `cuda.py` | How each device builds the file and calls it. `flow.py` calls either one by the same names |
| `pressure_solver` in `cuda.py`, 25 lines | The processor uses SciPy's fast sine and cosine transforms. CuPy has no type-IV cosine, which a grid on the ground needs. The card multiplies by the same transforms, written as matrices |

What was compared, on the kernel that takes longest: carrying the velocity along, in milliseconds for 64,512 and for 2,097,152 cells.

| Library | Card | Processor | Shared code | Installed, licence |
|---|---|---|---|---|
| C++ through CuPy 14.3, chosen | 0.06 and 1.0 | 1.3 and 20 on four threads | all of it; the processor needs nothing new | 310 MB, MIT |
| CuPy in place of NumPy in the reference solver | 2.7 and 11 | the reference is much slower than the kernels | the reference only | the same |
| numba-cuda 0.30 | 1.3 and 2.8 | 1.1 and 17 on four threads | after rewriting the C++ in Python | 180 MB, BSD |
| NVIDIA Warp 1.20 | 0.11 and 2.3 | 8.9 and 280; it uses one thread | after rewriting it in Warp's language | 400 MB, Apache |

All gave the same speeds to 10⁻¹² m/s. The sizes leave out the CUDA toolkit. Matrices beat CuPy's own transforms: a whole pressure step took 0.19 against 1.6 ms, and 1.3 against 7.8 ms.

### OpenCL

`ns_backend: opencl` has its own copy of these equations, in 32-bit numbers, for graphics cards of any make. It is about 400 lines beside the headers it brings along. On the NVIDIA card above it was 0.4 ms faster than CUDA below 10,000 cells, level at about 25,000 and 4 times slower at 377,000 (11.3 ms), because the whole grid travels to the card and back in every step.

It is the only way onto a graphics card without NVIDIA hardware, and needs that card's OpenCL driver. New work goes into `kernels.cpp` only. Time it before choosing it:

```bash
RUSTICL_ENABLE=iris python -m modular_uav.evidence.flow_timing native:1 native:4 opencl      # Intel graphics with Mesa's driver
```

On a laptop (processor and built-in graphics from 2023) it was slower than four processor threads below 377,000 cells, and level there. Other programs were running at the time, so this is an indication, not a measurement.
