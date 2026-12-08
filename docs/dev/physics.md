# Elastic cages and local Navier–Stokes physics

Both backends offer experimental elastic cages and local CFD as independent
model choices. Accuracy and cost at larger scales depend on material
calibration, domain size and grid convergence.

## Run

In the existing `drones` environment, from this checkout:

```bash
python simulate.py --scenario scenarios/physics/elastic-hover.yaml
python simulate.py --scenario scenarios/physics/elastic-hover.yaml --sim pybullet
python simulate.py --scenario scenarios/physics/navier-stokes-hover.yaml --save_log
```

The CFD scenario starts airborne and hovers for 2 s with a coarse 60 mm grid.
It exercises elastic cages, Crazyflie actuation, onboard sensing and wind
together. Use grid and domain convergence checks for steady-wake measurements. Use
`--gui` for the cages, and `--save_log` for a JSON physics diagnostic history next
to the usual flight log. Use `--plume air` to draw the CFD velocity and force overlay. Fitted force isolines require the upstream or regularised model.

Enable the components independently on another scenario:

```bash
python simulate.py --scenario scenarios/box/3x3.yaml --circle true --structure elastic
python simulate.py --scenario scenarios/box/3x3.yaml --circle true \
  --structure elastic --aero navier_stokes
```

The second command may run slowly or exceed its explicit CFD budget. There is no
automatic fallback to fitted downwash, a coarser mesh, or a lower physics rate.

## Cage mechanics

`physics/elastic.py` builds a three-dimensional Euler–Bernoulli frame with two
beam elements along each cage rod. Each node has three translations and three
rotations. The matrices include axial `EA/L`, bending `EI`, torsional `GJ/L`, and
consistent beam mass. Cross sections are solid circles using `cage_rod_radius`;
total rod mass remains `cage_mass`, distributed by length.

The lowest `elastic_modes` fixed-interface vibration modes are retained (24 by
default). A floating-frame mass Schur complement couples them to the module's
aggregate translation and rotation; cage mass is not added a second time.
Free modes use analytical damped-oscillator integration. During contact or
docking, backward Euler damps unresolved high-frequency constraint feedback;
this adds numerical dissipation that must be checked against timestep refinement.
The module receives the mean modal inertia reaction over each physics tick.
Rotating-frame centrifugal and translational Coriolis loads are included.

The nominal material is an **illustrative** isotropic polymer, `E = 2 GPa`,
Poisson ratio 0.35 and modal damping ratio 0.04. `elastic_mounts` specifies cage
vertices clamped to the UAV frame; its empty default selects the lowest vertices.
These mount locations are assumptions, not an inferred physical attachment.
Calibrate them and the material against the actual design before interpreting
forces, vibration frequencies or displacements as predictions.

The aggregate rigid-body engine still advances the UAV frame. The cage itself
is no longer engine-welded rigid collision geometry: its deformed beam segments
supply contact, drag and connector geometry. Ground contacts use the beam nodes,
and cage–cage contacts use segment/capsule distances after KD-tree and bounding
box filters. Normal forces are solved together per contact island with shared
body inertia and modal compliance; docked modules use a sparse joint solve for
contacts and connectors together; friction is regularised Coulomb friction.
The engines retain their native simplified chassis collisions. Cage–chassis
and cage self-contact are not resolved by the custom beam contact layer.

`Sim.snap()` activates translational and angular compliant connectors in elastic
mode, rather than native fixed welds. Connector loads act at cage beam attachment
points and deform the cages. `elastic_dock_stiffness` and `elastic_dock_angular_stiffness` are
illustrative mechanical parameters, not a detailed magnetic/latch model. A
sparse shared solve accounts for multiple connectors acting on the same module.
Elastic docking uses the same rule as every structure: all docked pairs within `snap_gap` (3 cm) of their
slot. (Until 2026-12-08 it also required a 1 mm gap, 0.05 m/s and 0.05 rad, through three `elastic_dock_capture_*`
fields that are now removed; under the full preset that capture was never met.) Layouts requiring an
instantaneous attitude change (`tilt: alternate`) are rejected in elastic mode.
With `module_collisions: undocked`, a pair that will be welded has no rod contact (its shared-face rods
coincide in the docked pose), but until both modules are docked its docked face is a contact plane
(`CoupledPhysics._face_contact`): with n the unit weld offset of j in i's frame, a penetration of r·n below
|offset| − 0.5 mm, while the cages overlap sideways (|r − (r·n) n| < |offset|), is resolved like any contact,
along n at the connector's anchor points. The pair can close to its slot but not cross it. Before 2026-12-08
such pairs had no contact at all, so a pair that missed the (then 1 mm) capture slid through each other (a
3 × 3 box grid under the full preset ended with two centres 3.6 cm apart for a 12 cm cage). Excluded pairs
that share no weld (diagonal boxes touching at a rod) never collide, as before.

This is a reduced, small-strain structural model, not nonlinear solid FEM.
Deformation beyond `elastic_strain_limit` (default 5% axial strain or
displacement/span) raises an explicit error. It does not simulate fracture,
plasticity, joint play, buckling, beam self-intersection or fully nonlinear
rotational elasticity. The modal basis is fixed; highly local impacts need a
mode/mesh convergence study. Rotating-frame terms are linearised about the rest
cage, and large relative cross-section rotations are outside its intended use.

## Air equations and coupling

`physics/flow.py` advances the three-dimensional incompressible equations:

```text
du/dt + (u · grad)u = -grad(p)/rho + nu laplacian(u) + f/rho
div(u) = 0
```

All momentum terms are retained. Velocity lives on staggered MAC faces;
pressure is cell centred. The split integrator uses first-order semi-Lagrangian
self-advection, explicit molecular viscosity, regularised body forces and
pressure projection. Direct separable sine/cosine transforms solve the pressure
Poisson equation. Its discrete gradient and divergence are compatible, avoiding
collocated-grid checkerboards and a pressure-iteration residual. Open faces
have zero gauge pressure; a domain reaching `z = 0` has a no-penetration **slip**
ground boundary. There is no periodic wrap.

Each rotor supplies a tilted Gaussian actuator-disk momentum source from the
**current**, clipped RPM command. The integrated force is normalised to its
prescribed thrust. Equal/opposite force couples also deposit motor reaction
torque. Disk orientation uses a full covariance matrix. The regularisation
width is explicitly limited by cell spacing, and the default 25 mm mesh is too
coarse to resolve a 46 mm CF2 rotor disk accurately.

Air density is `air_density` (1.204 kg/m³, 20 °C), the same for the analytic aero and the CFD (the CFD used 1.225 before 2026-12-07). The frame drag is the analytic aero's model everywhere: `drag_frame_cd` 1.18 on the projected `drag_frame_area`, Froude-scaled (the CFD used C_d 1.0 on an isotropic (0.03 k m)² before). `scenarios/physics/navier-stokes-hover.yaml` runs the full preset (2 s hover, 60 mm grid) as the check that CFD, elastic cages, Crazyflie actuators and onboard sensing work together; it passes on both backends in about 33 s. Elastic docking, 2026-12-08, 3 cm snap: under the ideal preset the box pair and 3 × 3 grid pass on both backends. Under the full preset the 3 × 3 grid docks at about 6 s on both backends but fails the hover check: 5.0 to 6.0 cm off target with analytic aero (limit 5 cm, slot error about 0.5 cm), and 12.9 to 14.5 cm with `aero: none` (slot error 0.3 to 1.3 cm), so the flexing structure, not the air, is the cause (open item: stiffer material or mounts, or a controller that accounts for the flex).

The air applies quadratic subgrid chassis drag and rod crossflow drag at the
moving, deforming geometry. Equal/opposite drag forces return to the air in the
same tick. Fluid/structure exchange is explicit, so refine the coupling timestep
for strong interactions. The fitted engine downwash, drag and ground-effect
corrections are suppressed in CFD mode. Hidden PyBullet aggregate damping and
MuJoCo built-in fluid drag are removed for advanced runs, so they do not silently
add extra aerodynamic dissipation.

**Prescribed rotor thrust remains the upstream `KF * RPM²` model.** This is an
actuator-disk flow model, not a blade-element or blade-resolved rotor model.
Receiving-rotor lift loss, vortex-ring state, dynamic inflow, blade stall,
compressibility and airfoil forces are not predicted. The flow's pressure field
is not integrated over resolved vehicle surfaces; vehicle loads are subgrid drag
models. No physical turbulence closure is implemented. First-order advection
adds numerical dissipation and does not conserve momentum exactly. Retaining
the Navier–Stokes terms on a coarse mesh is not DNS or a guarantee of accuracy.

## Significant region, cost and diagnostics

Each module defines an oriented wake box using `ns_wake_length`, its cage extent
and `ns_padding`. Overlapping regions share one air solution; separated regions
have independent grids. Persistent overlapping faces are copied when domains
move, split or merge, followed by projection.

With `ns_adaptive_domain: true`, significant existing wake is retained using
`|u - ambient wind| > ns_boundary_speed`, with a three-cell guard. This can extend
the domain beyond its initial wake box. The threshold is user-selected, not a
universal aerodynamic cutoff. Strong flow reaching an open boundary is reported
immediately; expansion happens on the next tick. A smaller threshold and larger
initial padding are needed for a domain-convergence study. Sub-threshold
far-field disturbances are truncated to ambient wind, rather than replaced by a
fitted wake. There is no promise that the initial domain covers all significant
flow.

`ns_max_cells` caps total occupied cell count, and `ns_max_substeps` caps the
advective/diffusive substeps needed by `ns_cfl`. Exceeding either raises
`FlowBudgetError` with the required budget. Neither cap degrades the numerical
settings silently. Halving grid spacing costs approximately eight times as many
cells and can require more timesteps. The current implementation uses NumPy and
SciPy on the CPU, with batched mode integration, force deposition and rod loads.
It is a reference implementation, not a GPU solver.

Inspect `sim.advanced.diagnostics`, or the saved `physics-*.json`:

- `max_deformation_m`: largest cage node displacement relative to the rest cage.
- `cells`, `domains`, `substeps`: actual CFD work at that sample.
- `divergence_rms`: discrete incompressibility residual in s⁻¹.
- `boundary_speed`: largest component of open-boundary velocity disturbance.
- `boundary_resolved`: whether that component is below the configured threshold.

The JSON also records scenario/physics/material configuration. A low divergence
residual establishes numerical continuity, not aerodynamic validation.

## Reproduce verification and throughput

```bash
python -m pytest -q
python simulate.py --scenario scenarios/physics/ten-modules.yaml
# GPU checks need a working OpenCL GPU and explicit device access:
UAV_TEST_OPENCL=1 python -m pytest tests/test_advanced_physics.py -k opencl -q
```

`task: physics_benchmark` starts an assembled, connected layout at `meet_z`,
holds a closed-loop hover for `physics_benchmark_warmup` seconds, then measures
`physics_benchmark_duration` seconds. Every tick includes the real mission
controller and all structural/fluid/engine work. Adaptive wake growth and the
boundary alarm stay enabled. It exports complete configuration, source hash
(including C++/OpenCL/header sources), per-tick timing and diagnostics, tracking
error, p50/p95/p99/max latency and deadline misses. Exit status is nonzero if
throughput, p95, hover error or boundary checks fail. Rendering, pacing and
setup are excluded; wall-clock real-time factor includes diagnostic sampling.
Use `physics_benchmark_profile: true` for a separate cProfile capture **after**
the measured interval, so profiling overhead cannot inflate the timing result.

The older `performance/physics-throughput.json` is retained as a pre-acceleration startup
baseline, identified by its original source hash. It excludes controllers and
uses short, unattached fixed-RPM runs with adaptive domains and alarms disabled;
it is not directly comparable to the sustained closed-loop benchmark.

The CPU suite passes 266 tests; four optional GPU checks pass when explicitly enabled. Its advanced-physics checks cover analytical cantilever compliance, mass positivity, modal energy
conservation/damping, linear momentum recoil, open/ground projection, force
normalisation, uniform flow, viscous decay, adaptive domains, budget failures,
parameter validation, hover coupling, compliant docking, multi-connector inertia,
docked ground settling, drop energy bounds and
reset behavior on both engines. The complete nine-module box approach/capture/
hover/landing mission also passes on both backends, including ground settling.
These checks are software and numerical verification.

Before claiming real-world accuracy, measure cage force/deflection curves and
frequencies, connector stiffness/damping, rotor thrust/power versus inflow, and
wake velocity maps. Refine beam modes/segments, CFD spacing, timestep and domain
independently. Compare against those data and an established CFD solver using
the same boundary conditions. The implemented acceleration does not yet establish many-module real-time fidelity on this laptop.

## Acceleration and numerical choices

`ns_backend: native` uses compiled double-precision CPU kernels for interpolation,
advection, diffusion, projection stencils, force deposition, statistics and
coarse/fine transfers. SciPy supplies double-precision direct pressure transforms.
The C++/OpenMP library is built once into a content-addressed temporary cache;
a C++17 compiler with OpenMP is required. No fast-math flags are used. Set
`ns_threads` (stencils) and `ns_fft_threads` (pressure transforms) explicitly when benchmarking; more threads can increase latency on
this hybrid-core laptop. `ns_backend: numpy` retains the reference operators.

`ns_backend: opencl` selects single-precision GPU fluid operators explicitly.
Solid dynamics and exposed host state remain double precision. The Iris Xe GPU
does not offer FP64, so this is a precision choice, not an exact arithmetic
optimization. Direct orthogonal pressure transforms use tiled matrix products;
the solver does not replace projection with a few unconverged Jacobi iterations.
Page-aligned shared buffers reduce copies on integrated GPUs. A system OpenCL
ICD and working GPU driver are required; no Python OpenCL package is needed.
The optional GPU checks compare 24 steps against FP64 velocities with 30 µm/s
absolute tolerance and verify divergence on open, ground and nested boundaries.
These checks establish implementation agreement, not long-time physical accuracy.

`ns_timestep: checked` estimates the substep count from the previous measured
advection speed, measures **every** actual backtrace, and replays the tick from a
velocity checkpoint if the configured CFL is exceeded. The old acceleration
bound remains available as `conservative`. No timestep violation is accepted to
hit a runtime target. The explicit viscosity restriction remains enforced.

`ns_farfield_ratio: 1` retains a uniform grid. Explicit values 2, 4 or 8 enable a
two-level nested solve: spacing `ns_spacing` around the modules and initial wake,
and `ns_spacing * ns_farfield_ratio` in the growing outer wake. Both levels solve
the full incompressible Navier–Stokes momentum equations. The coarse predictor
supplies fine boundary velocities, the fine Neumann pressure correction holds
normal interface flux, and area-average restriction preserves coarse continuity.
Newly exposed fine cells are initialized from the outer solution before copying
the old overlapping fine wake. `ns_max_cells` counts both levels. A small
homogeneous assembly also uses an exact dense form of the simultaneous connector
solve, with a sparse fallback for contacts, mixed modules or larger systems.

The nesting preserves **volume flux**, not exact discrete momentum or energy.
It uses first-order temporal coupling, filtered coarse forcing and linear
interface reconstruction. Coarse/fine interfaces can affect forces and must be
included in mesh/interface convergence studies. It is not a claim of validated
conservative AMR. `ns_farfield_backend: native` can put only the outer level on
the CPU; the default `same` uses the selected backend on both levels.

`ns_regrid_ratio` and `ns_regrid_interval` retain grid capacity to avoid repeated
shrinking and growing around cell boundaries. `ns_regrid_block` rounds outer
capacity outward in blocks of cells to amortize allocation and remapping. This
adds simulated volume without changing cell spacing. Necessary growth is immediate;
capacity never authorizes discarding significant wake or exceeding the cell cap.

On this laptop an isolated Intel compute runtime was extracted into the ignored
`.runtime/intel/` directory. System drivers and power settings were unchanged.
See its `README.md` for verified package versions, licences and provenance. A
fresh process can select it from this checkout:

```bash
export LD_LIBRARY_PATH="$PWD/.runtime/intel/usr/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export OCL_ICD_FILENAMES="$PWD/.runtime/intel/usr/lib/intel-opencl/libigdrcl.so"
export OPENBLAS_NUM_THREADS=1
python simulate.py --scenario scenarios/physics/ten-modules.yaml --ns_backend opencl
```

The runtime directory is machine-local and excluded from Git; another machine
must provide its own working OpenCL driver. Compiling the source alone does not
install a GPU driver.

## Sustained 10-module results (22 November 2026)

**The requested 10 modules at 240 physics/control ticks per second remains unmet.**
The budget is 4.17 ms. On this laptop (Core i7-1360P, Iris Xe), the final GPU run
averaged **13.86 ms**, p95 **23.54 ms**, with a wall-clock real-time factor of
**0.298**. All 2,400 measured ticks missed the budget.

These cases include the real controller, elastic cages and compliant connectors,
and full NS terms on both levels with adaptive domains. They start as a connected
2×5 box assembly at 1 m, warm up for 2 simulated seconds, then measure 10 seconds.
The 25 mm cases use 100 mm outer spacing. Rendering is excluded. Each row is a
single measurement; source/configuration hashes differ and this is not a
statistical speedup estimate. The preserved original startup baseline below
measures a different workload and should not be used to claim a speedup here.

| Measured configuration | Mean | p95 | Real-time factor | Max CoM error |
| --- | ---: | ---: | ---: | ---: |
| Earlier GPU, 25 mm | 23.86 ms | 66.42 ms | 0.174 | 4.79 cm |
| CPU outer / GPU fine, 25 mm | 31.65 ms | 57.67 ms | 0.131 | 4.79 cm |
| CPU 4 stencil / 1 transform workers, bound/passive, 25 mm | 24.10 ms | 45.23 ms | 0.172 | 4.79 cm |
| GPU with reserved grid capacity, 25 mm | 16.25 ms | 39.94 ms | 0.254 | 4.79 cm |
| Final GPU with interior interpolation/compiled diagnostics, 25 mm | **13.86 ms** | **23.54 ms** | **0.298** | **4.79 cm** |
| Explicitly coarser GPU comparison, 40 mm / 160 mm outer | 9.38 ms | 15.88 ms | 0.439 | **9.72 cm — hover check failed** |

The final run reached 312,192 cells. Maximum CFL was 0.99991, maximum divergence
RMS 5.74×10⁻⁶ s⁻¹ and maximum outer-boundary disturbance 0.3403 m/s (threshold
0.5 m/s). Maximum node displacement was about 69 µm. These are numerical checks
under illustrative material/rotor assumptions, not experimental validation.
The 40 mm case demonstrates that coarsening changes the closed-loop response;
it cannot be presented as satisfying the original accuracy goal.

Separate late-flight profiling still attributes about 79% of elapsed profiled
time to the flow update, including GPU execution/transfer/wait time. Remaining
CPU setup/force/deformation work is significant too. The timings do not establish
that a finer, converged CFD mesh would be real-time. A different GPU dataflow or
validated model would require new implementation and measurement; there is no
real-time guarantee in this branch.

[Full configurations, measurements, per-second summaries and profiles](performance/physics-optimization.json)
record the evidence. Raw per-tick arrays remain under `results/physics-ten-*/`.
`scenarios/physics/ten-modules.yaml` reproduces the workload. For the GPU row,
select the local Intel runtime as above and add `--ns_backend opencl`; use
`--physics_benchmark_profile true` to generate a separate late-flight profile.

A CodeTour of this layer existed until 2026-12-05; it was deleted with the other stale tours (git history keeps it).

## Pre-acceleration CPU baseline (22 November 2026)

Intel Core i7-1360P; 25 mm fixed CFD mesh; 24 timed steps after four warm-up steps.
The 240 Hz step budget is **4.17 ms**. These are startup throughput measurements,
with unattached modules, no controllers/rendering and adaptive domains disabled.

| Backend | Modules | Elastic median | Elastic + CFD median |
| --- | ---: | ---: | ---: |
| pybullet | 9 | 2.17 ms | 78.36 ms |
| pybullet | 64 | 6.97 ms | 358.19 ms |
| pybullet | 256 | 66.62 ms | cell budget exceeded |
| mujoco | 9 | 2.46 ms | 89.25 ms |
| mujoco | 64 | 8.79 ms | 385.40 ms |
| mujoco | 256 | 50.06 ms | cell budget exceeded |

Nine elastic modules keep pace in this case; CFD does not. At 256 modules,
the initial CFD region requires 475,904 cells and is rejected by the 300,000-cell
budget. Actual long flights can require more cells/substeps than this short test.
See [raw timing data](performance/physics-throughput.json) for p95, real-time factors,
configuration, software versions and the measured source hash.

## Method references

- [TU Delft: Euler–Bernoulli elements](https://teachbooks.tudelft.nl/computational-modelling/structural_linear/euler_bernouilli.html)
  for the bending element formulation.
- [NVIDIA GPU Gems, Chapter 38](https://developer.nvidia.com/gpugems/gpugems/part-vi-beyond-triangles/chapter-38-fast-fluid-dynamics-simulation-gpu)
  for the advection/diffusion/force/projection split. Its example is 2-D; this
  implementation uses 3-D staggered fields and a direct pressure solve.
- [NASA: rotor-disk versus blade-resolved CFD](https://ntrs.nasa.gov/citations/20230005884)
  for the distinction between actuator-disk and resolved-blade fidelity, and
  documented limitations of the former in helicopter-mode wakes.
