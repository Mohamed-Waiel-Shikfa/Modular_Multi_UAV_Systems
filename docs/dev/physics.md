# Flexible cages and simulated airflow

Flexible cages (`structure: elastic`) are the default under `realism: full`. Simulated airflow (`aero: navier_stokes`) is experimental and has to be chosen. It computes how the air around the modules flows, a method called computational fluid dynamics (CFD). Both work on every engine and with either preset.

```bash
python simulate.py --scenario scenarios/box/3x3.yaml                              # flexible cages
python simulate.py --scenario scenarios/box/3x3.yaml --structure compliant        # rigid cages, springs between them
python simulate.py --scenario scenarios/physics/elastic-hover.yaml --gui          # watch the cage bend
python simulate.py --scenario scenarios/physics/navier-stokes-hover.yaml          # one module in simulated air
```

## Cage mechanics

### What is modelled

The drone sits on a rigid plate at the centre of its cage. Struts run from the plate to cage vertices. Rods and struts are thin beams that stretch, bend and twist (`physics/structure/elastic.py`): two Euler–Bernoulli elements each, solid round sections, rigidly joined at the vertices and clamped to the plate.

The engine moves the drone. The cage hangs on it: its shape relative to the drone is a sum of its lowest `elastic_modes` vibration modes. A bending cage has momentum, and the drone takes the opposite momentum, so a ringing cage shakes the drone. Rotors, motion sensor and positioning sit on the drone, so they feel this without further modelling. `physics/structure/cages.py` has the equations.

Docked cages touch at a few vertices: four corners of a shared face, two vertices of dodecahedra, one of tetrahedra. One stiff latch holds the best-fitting rigid motion of those vertices on both sides together, and its load spreads over all of them (`physics/structure/docking.py`). At the snap it takes over the offset and the speed it finds and draws them out over `elastic_capture_t`. It breaks above the same pull-off force and moment as a compliant weld.

Rods collide with the rods of other modules and with the ground. Modules that will share a face are also kept from passing through it before they dock. Latches and contacts are solved together, with both taken at the end of the step (`batch/joints.py`). While anything touches, the cages are stepped by backward Euler; free cages are integrated exactly.

### Material, rods and mount

`cage_material` picks what the cages are made of, and `strut_material` what holds the drone: `pla`, `petg`, `carbon` or `custom`. The material sets weight, stiffness and damping together. The defaults assume a 3D-printed cage of PLA, with the drone held on carbon rods, as in the Dodecacopter. Around a drone of more than twice the Crazyflie's weight the cage is of carbon too ([below](#cages-around-larger-drones)). All cages of a simulation share one material.

PLA (polylactic acid) and PETG (glycol-modified polyester) are the two usual plastics for printing.

| | PLA | PETG | Carbon rod | Setting for `custom` |
|---|---|---|---|---|
| Density | 1,240 kg/m³ | 1,270 kg/m³ | 1,500 kg/m³ | `cage_density`, `strut_density` |
| Stiffness (Young's modulus) | 2.35 GPa | 1.94 GPa | 131 GPa | `elastic_young`, `strut_young` |
| Resistance to twisting (shear modulus) | 0.86 GPa | 0.69 GPa, *unverified* | 5 GPa | `elastic_shear`, `strut_shear` |
| Damping ratio of every vibration | 0.016 | 0.005, upper end | 0.005, *unverified* | `elastic_damping` |

`modular_uav/models/materials.py` holds these numbers, with the source of each. Two are estimates, because no measurement was found: how PETG resists twisting, and how much a carbon cage damps.

With `custom`, give every property of the cage or of the struts. A named material together with one of its properties stops the run, and so does `custom` with one missing:

```bash
python simulate.py --scenario scenarios/box/3x3.yaml --cage_material petg
python simulate.py --scenario scenarios/box/3x3.yaml --cage_material custom --cage_density 1010 --elastic_young 1.7e9 --elastic_shear 0.6e9 --elastic_damping 0.03
```

The rest of the cage:

| Setting | Default | Where it comes from |
|---|---|---|
| `cage_rod_radius` | 1 mm | The author's drawings of the cages: 2 mm rods, solid |
| `rod_wall` | solid | Around a larger drone rods and struts are tubes with a wall of 1 mm ([below](#cages-around-larger-drones)) |
| `elastic_contact_friction` | 0.35 | Between two measurements of printed PLA on metal: 0.23 to 0.29, and 0.48 (both in Chisiu 2021) |
| `strut_corners` | box 4, tetra 3, triangle 3, hex 6, dodeca 3 struts | Assumed: one to every vertex of the lowest level that has at least three, so that they stay below the rotors. The drawings have no mount |
| `strut_radius` | 1 mm, more under a heavier drone | Assumed: 2 mm carbon rod, a stock size. In the Dodecacopter, carbon tubes run from the vertices to the motor at the centre (Epps 2022) |
| `strut_plate_radius` | 15 mm | Assumed: about a Crazyflie's body without its arms |
| `elastic_dock_stiffness` | 10⁴ N/m, 10 N m/rad | Assumed: stiff next to the cages. The first modes of the structures below rise by at most 5 % when it grows a hundredfold (`hex/7`: 14 %) |
| `elastic_capture_t` | 0.3 s | Assumed: slow next to the cages' vibrations |

### Weight

A cage weighs what its rods and struts weigh, here in PLA with carbon struts. `cage_mass` sets the weight by hand, if you have weighed yours.

| Module | Rods | Struts | Whole module | Full thrust over weight |
|---|---|---|---|---|
| Bare Crazyflie | | | 27.0 g | 2.25 |
| `box` | 4.5 g | 1.4 g | 32.9 g | 1.85 |
| `hex` | 4.4 g | 1.7 g | 33.1 g | 1.84 |
| `triangle` | 6.0 g | 1.7 g | 34.7 g | 1.75 |
| `dodeca` | 7.0 g | 1.0 g | 35.0 g | 1.74 |
| `tetra` | 7.2 g | 2.5 g | 36.7 g | 1.65 |

ModQuad's frame of carbon rods for the same drone, about as large as the box, weighs 7 g with its printed connectors (Saldaña 2018). Bitcraze gives the Crazyflie 2.1+ a payload of at most 15 g, which makes 42 g at take-off.

Not weighed: the plate under the drone (a 1 mm sheet would add 0.9 g), the latches, and wiring. The struts hang below the drone, so the real centre of mass lies 0.6 mm (`box`) to 2.3 mm (`tetra`) lower than the drone's centre, where the simulator leaves it.

### How much the material matters

Full realism on MuJoCo with version 2.0.0, seeds 0, 1 and 2. Hover and slot error have limits of 5 cm and 0.5 cm:

| Cage material | Structure | Cage weight | Slowest vibration of a free module | Passed | Hover error | Slot error, at most |
|---|---|---|---|---|---|---|
| **PLA** | `box/3x3` | 5.9 g | 62 Hz | 3 of 3 | 1.1 to 1.2 cm | 0.01 cm |
| PETG | `box/3x3` | 6.0 g | 56 Hz | 3 of 3 | 1.0 to 1.2 cm | 0.01 cm |
| Carbon rod | `box/3x3` | 6.9 g | 219 Hz | 3 of 3 | 1.0 to 1.2 cm | < 0.01 cm |
| **PLA** | `dodeca/quad` | 8.0 g | 28 Hz | 3 of 3 | 0.7 to 2.1 cm | 0.02 cm |
| PETG | `dodeca/quad` | 8.2 g | 26 Hz | 3 of 3 | 0.5 to 2.0 cm | 0.02 cm |
| Carbon rod | `dodeca/quad` | 9.5 g | 139 Hz | 3 of 3 | 0.7 to 2.1 cm | < 0.01 cm |
| **PLA** | `tetra/4` | 9.7 g | 18 Hz | 3 of 3 | 0.5 to 1.0 cm | < 0.01 cm |
| PETG | `tetra/4` | 9.9 g | 17 Hz | 3 of 3 | 0.2 to 1.0 cm | < 0.01 cm |
| Carbon rod | `tetra/4` | 11.2 g | 89 Hz | **2 of 3** | 0.5 to 1.1 cm | < 0.01 cm |

Only the tetrahedra of carbon do not fly every time: 3 of 6 flights on MuJoCo and PyBullet, and the others never dock. A drone rocks 88 times a second in such a cage, which has 8 times its inertia, and the attitude control feeds that until the motors go from nothing to full and back. Carbon damps it three times less than PLA. With `--module_rolloff_hz 10`, the filter that [larger drones](#cages-around-larger-drones) have, all 6 dock and the rocking is gone. How much a real cage damps is not measured, so this is the least certain result here.

The struts, with PLA cages and the same three seeds. "First mode" is the slowest vibration of the docked structure in the full beam model with bolted corners:

| Struts | Structure | First mode | Passed | Hover error | Slot error, at most |
|---|---|---|---|---|---|
| **carbon, 2 mm** | `box/3x3` | 16.9 Hz | 3 of 3 | 1.1 to 1.2 cm | 0.01 cm |
| PLA, 4 mm | `box/3x3` | 9.3 Hz | 3 of 3 | 1.0 to 1.2 cm | 0.02 cm |
| carbon, 1 mm | `box/3x3` | 5.7 Hz | 3 of 3 | 1.1 to 1.2 cm | 0.04 cm |
| **carbon, 2 mm** | `tetra/4` | 17.7 Hz | 3 of 3 | 0.5 to 1.0 cm | < 0.01 cm |
| PLA, 4 mm | `tetra/4` | 17.8 Hz | none | | |
| carbon, 1 mm | `tetra/4` | 16.0 Hz | none | | |
| **carbon, 2 mm** | `dodeca/quad` | 10.8 Hz | 3 of 3 | 0.7 to 2.1 cm | 0.02 cm |
| PLA, 4 mm | `dodeca/quad` | 10.5 Hz | 3 of 3 | 0.7 to 2.1 cm | 0.02 cm |

The struts, too, decide whether the tetrahedra fly at all. On soft struts the drone rocks more slowly, at 47 Hz with printed ones 4 mm thick, which weigh 8 g. The attitude control, whose rotors need 72 ms to follow, feeds that faster than the plastic damps it. With `--module_rolloff_hz 10` the printed struts fly in 6 of 6 flights. Carbon struts 1 mm thick do not fly even then.

### Cages around larger drones

A drone of 1.5 kg needs more than the Crazyflie's cage in large. Below the frequency at which it rocks on its struts, the controller turns the whole module. Above it, the controller turns the drone alone, whose inertia is up to 15 times smaller in a `tetra` cage. There the control is as many times too strong, and the delay of the motors does the rest. [drones.md](../drones.md#what-follows-the-size-of-the-drone) lists what follows the size of a drone. This is what happened before each of these rules was added, with the eight drones from 0.25 to 13.5 kg that come with the simulator:

| Rule | Without it |
|---|---|
| `strut_radius` grows with weight^⅓ × length^⅔, so that a tube bends by the same share of its length under any drone | With the length alone, seven of these drones could not even hover in a `tetra` cage: they rocked until it bent past the limit of the model. The DEXI-5, the heaviest for its size, could |
| `cage_material: carbon`, tubes with a wall of 1 mm | Structures of 6 to 10 modules in printed cages bent past the limit of the model. Of 56 flights 38 passed, and 48 in carbon |
| `att_wn_rp` with length^−0.4 | With length^−0.2 four docked dodecahedra around the 4.4 kg MY15 bent too far, 0 of 6 flights |
| `imu_gyro_lpf_hz: 40`, the filter that PX4 ships with | A single X500 rocked 82 times a second in a `tetra` cage of carbon and ended 1 m off on PyBullet |
| `module_rolloff_hz: 10` | A single X650 or M1200 rocked in its `dodeca` cage 32 and 18 times a second and hung 9 to 12 cm off |
| `rise_t`, `close_t` with the square root of the length | Ten X500 tumbled on the way to their places in a pyramid |
| Docking, failure and hover leave `stage_clearance` under the lowest cage | A pyramid of four M1200 is over 7 m tall and was sent to dock 1 m above the ground |

### Checks

| Check | Result |
|---|---|
| Tip of a clamped rod under a load, against F L³ / 3 E I | Exact to 10 digits (`tests/test_advanced_physics.py`) |
| First frequency of a clamped rod, against 1.875² √(E I / m′ L⁴) / 2π | 0.05 % high with the two elements used here |
| Six slowest frequencies of a free module, against the full beam model with the drone as one rigid body in it | Within 0.8 % for all five cages, with 24 of about 170 modes. The rest comes from leaving the centre of mass at the drone's centre: 48 modes give the same |
| Bending of a docked pair under a static load, against the full beam model | 0.031 mm against 0.028 mm with every corner bolted. How the corner is joined is an assumption, see below |
| Internal forces | The recoil and the latches leave the momentum of drone and cage unchanged to rounding error |
| Two modules pulled apart with 0.5 N | The latch opens by 0.5 N / stiffness, to 0.1 % |
| Time step | Four times finer (3,840 Hz), or with twice as many modes, the drones move as far in hover on `box/3x3` and `dodeca/quad` (checked with lighter cages, of 3 g) |

The bending equation behind all this predicts printed PLA cantilevers well: 10.2 Hz where 10.5 Hz was measured (Ab Patar et al. 2026), and 115 Hz where 116.9 Hz was measured (Ficzere 2020). These are those authors' calculations, with their dimensions. No measured cage was available, so the cages themselves are unvalidated.

### What the joint assumption does

How a corner is joined matters more than the material. Under a load that twists the 3 × 3 grid, the last drone moves 0.28 mm with the latch used here. If each corner were bolted so that it cannot turn, like the Dodecacopter's, it would move 0.06 mm. The first mode is 13 Hz and 17 Hz. The model is therefore at the soft end for cages that share a face, more so for `hex/7` (19 and 27 Hz). For `tetra/4` and `dodeca/quad`, whose cages share one or two corners, the first modes match the bolted model within 4 % and the static twist within 16 % (24 modes) or 12 % (48 modes).

### Which cages bend

Three kinds of run resolve `structure: auto` to `compliant`:

- **Tilings.** Their modules weigh 37 g to 11 kg, all in cages of the same 2 mm rods. There is no cage design whose bending could be modelled. Setting `structure: elastic` still works, and latches break at the snap.
- **`tilt: alternate`.** The modules turn at the snap, which would twist their cages. Elastic is refused.
- **`include`.** A world can contain either of the others, and has one structure for all.

### Control

Rotors turn a module about the vertical by their reaction torque. That torque acts on the drone first, whose own inertia is 2 to 7 times smaller than the module's, and 5 to 140 times smaller than its share of a docked structure's. With the usual gain the drones twist to and fro inside their cages, at 48 Hz on `tetra/4` and `tetra/10`, until half of the rotors are off and the structure sinks by 14 cm. A single `tetra` module does the same at 90 Hz. With flexible cages every controller therefore smooths its yaw command above `yaw_rolloff_hz` = 2 Hz. Large rotors need more of it: while one speeds up, its own inertia pushes the drone back harder than its drag does, for J / (2 k ω) = 0.1 to 0.6 s in hover, and 0.016 s on a Crazyflie. There the filter begins at 1 / (2π) of that time. Without it two docked drones of 0.8 or 3 kg twisted at 15 to 19 Hz until they sank. The docked structure is flown by how it turns as a whole, so that its controller does not see the cages bend ([why](realism/control.md#the-controller-must-not-see-the-structure-bend)).

What the cages cost in computing time is in [performance.md](performance.md#where-a-step-spends-its-time).

### Limits

This is a small-strain model. A cage that bends by more than `elastic_strain_limit` (5 % of its size) fails the flight. From then on it is held at the limit, and the flight goes [home](dock.md#the-way-home-phase-home); that motion is shown, but it is not a prediction. Cages bounce: dropped on its lowest vertex, a dodecahedron rebounds with most of its speed, and a landed structure can rock for a second. No measured rebound was found to set `elastic_contact_damping` by. There is no fracture, buckling, plastic bending, play in joints, or contact of a cage with itself or with its own drone. Struts have no air drag, although they lie in the rotors' wake. The modes are fixed, so a sharp local impact needs a check with more of them. Backward Euler damps vibrations by ω Δt / 2 on top of the material: 3 % of critical at 10 Hz and 960 Hz physics, which is more than the material itself.

## Simulated airflow

With `aero: navier_stokes` the fitted downwash, drag and ground effect are off. The air is a flow on a 3-D grid, and pushes on the modules only where it moves past them.

### Equations

`physics/cfd/flow.py` advances the three-dimensional flow of an incompressible fluid, the Navier–Stokes equations:

```text
du/dt + (u · grad)u = -grad(p)/rho + nu laplacian(u) + f/rho
div(u) = 0
```

- **Grid.** Velocities live on the faces of the cells and pressure in their centres (a staggered, or marker-and-cell, grid). So the discrete gradient and divergence fit each other, and no checkerboard pattern can grow.
- **One step** carries the velocity along with itself (semi-Lagrangian, first order), adds viscosity and the forces of the modules, and then makes the flow free of divergence by solving for the pressure directly, with sine and cosine transforms. A direct solution leaves no residual of an iteration.
- **Edges.** Open faces have zero pressure. A grid that reaches z = 0 has the ground there: air can slide along it but not go through. Nothing wraps around.

### How modules and air act on each other

In every physics step (`physics/cfd/coupling.py`):

- The flow says how the air moves at every drone body and every piece of rod. The kernels work out the drag from that, as in any other flight.
- Every force on a module then enters the flow with the opposite sign, in the same step: rotor thrust, rotor torque as a pair of forces, frame drag and rod drag.
- Each rotor is a disk that pushes on the air, spread by a tilted Gaussian and normalised so that the sum is exactly its thrust. The spread cannot be narrower than the cells allow. The default cells of 25 mm are too coarse to resolve the 46 mm rotor disk of a Crazyflie well.

**The thrust itself is still k_f ω².** The model says how the thrust moves the air, and not how the air changes the thrust. It does not predict the loss of lift in another rotor's wake, the vortex-ring state, stall of the blades or compressibility. The pressure is not integrated over the surface of a drone; drag formulas stand in for that. There is no model of turbulence, and the first-order step adds numerical friction. So solving the full equations on a coarse grid is no promise of accuracy.

### Which part of the space is computed

Each module needs a box of air around its wake, set by `ns_wake_length`, its cage and `ns_padding`. Boxes that overlap share one grid, and separate ones have grids of their own. When boxes move, split or merge, the common part of the flow is copied and made free of divergence again.

- **Growing with the wake.** With `ns_adaptive_domain: true` a grid also keeps the air that moves by more than `ns_boundary_speed` against the wind, plus three cells. Slower disturbances are cut off and replaced by the wind. The threshold is a choice, not a law of aerodynamics. When a stronger flow reaches an open edge, the run warns at once and the grid grows in the next step.
- **Budgets.** `ns_max_cells` limits the number of cells and `ns_max_substeps` the time steps within a physics step. A run that needs more stops and says how much it would need. It never falls back to coarser cells or a simpler model by itself. Halving `ns_spacing` takes about eight times as many cells.
- **Two grids.** `ns_farfield_ratio` 2, 4 or 8 computes the outer wake with cells that many times larger. Both levels solve the full equations. The outer grid gives the inner one its velocities at the edge, and the inner one gives back the average flow through each large face. This keeps the volume of air exactly, but not its momentum or energy, so the boundary between the two can affect forces. `ns_farfield_backend: native` puts only the outer grid on the processor.
- **Regridding.** `ns_regrid_ratio`, `ns_regrid_interval` and `ns_regrid_block` keep a grid from shrinking and growing all the time. They only ever add cells.

### Time step and devices

`ns_timestep: checked` guesses the number of substeps from the speed of the last step, measures how many cells the air really crossed, and repeats the step from its start if that was more than `ns_cfl`. `conservative` takes a shorter step that is always safe.

| `ns_backend` | Computed on | Numbers |
|---|---|---|
| `native`, the default | the processor; needs a C++17 compiler with OpenMP, and builds the kernels once | 64-bit |
| `cuda` | an NVIDIA card, with the same kernels | 64-bit |
| `opencl` | any graphics card with an OpenCL driver, with kernels of its own | 32-bit |
| `numpy` | the processor, slowly: the reference that the others are compared with | 64-bit |

`ns_threads` and `ns_fft_threads` set the threads for the cells and for the pressure. More are not always faster, so time them first. How fast each device is, and when a card pays, is in [performance.md](performance.md#the-flow-solver-on-a-graphics-card).

### What to look at

`sim.diagnostics`, and the `physics-*.json` that `--save_log` writes next to the flight log, hold for every sample:

| Value | Meaning |
|---|---|
| `cells`, `domains`, `substeps` | What was computed |
| `divergence_rms` | s⁻¹, how far the flow is from free of divergence. A small value shows that the equations are solved, not that the air is right |
| `boundary_speed`, `boundary_resolved` | m/s, the largest disturbance at an open edge, and whether it is below `ns_boundary_speed` |
| `max_deformation_m` | Largest distance of a point of a cage from its rest place |

`--plume air --gui` draws the flow in the simulator's own window. The [flight page](../results.md#a-flight) shows it as slices, arrows and smoke.

### Benchmark

```bash
python simulate.py --scenario scenarios/physics/ten-modules.yaml
```

`task: physics_benchmark` starts a docked structure at `meet_z`, lets it hover for `physics_benchmark_warmup` seconds, and then times every step for `physics_benchmark_duration` seconds, controllers, cages, flow and engine included. It writes the timings, the tracking error and the versions of everything to `physics-benchmark.json`, and fails when the simulation is slower than real time, or when the hover or the edge of the grid is out of bounds. `--physics_benchmark_profile true` profiles one more second afterwards.

Ten modules do not reach real time on any device that was tried ([timings](performance.md#the-flow-solver-on-a-graphics-card)). Coarser cells are no way out: in a test with 40 mm instead of 25 mm the same hover was 9.7 cm off instead of 4.8 cm, and failed its check.

## Tests

`tests/test_advanced_physics.py` compares the beams with the textbook cantilever, and checks energy, momentum and recoil of the cages, the latches, landings and collisions, and for the flow the projection, the deposited forces, a uniform wind, viscous decay, moving and nested grids, and the budgets. `tests/test_cuda.py` compares the card with the processor and runs where there is an NVIDIA card. The checks of OpenCL need a card and have to be asked for:

```bash
UAV_TEST_OPENCL=1 python -m pytest tests/test_advanced_physics.py -k opencl -q
```

All of these check the software. Before trusting the numbers for a real vehicle, measure how far a cage bends under a load and how it rings, how stiff a connector is, and how fast the air moves in a wake. Then refine the beams, the cells and the time step one by one until the result stops moving, and compare it with those measurements.

## Method references

- The bending element is the standard one of Euler–Bernoulli beam theory, with cubic shapes and consistent mass, as finite-element textbooks derive it.
- Harris 2004: [NVIDIA GPU Gems, Chapter 38](https://developer.nvidia.com/gpugems/gpugems/part-vi-beyond-triangles/chapter-38-fast-fluid-dynamics-simulation-gpu) for splitting a step into advection, diffusion, forces and projection. Its example is 2-D; this solver uses 3-D staggered grids and a direct pressure solution.
- Garcia Perez et al. 2023: [NASA, rotor-disk versus blade-resolved CFD](https://ntrs.nasa.gov/citations/20230005884) for what a rotor disk leaves out against resolved blades, in wakes like these.
