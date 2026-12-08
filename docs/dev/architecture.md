# Architecture: a declarative simulator

Every experiment is one run of one master script, `simulate.py`, described by data: a scenario YAML file, plus command-line flags. Nothing is configured by editing code, and nothing in the simulators is edited at all.

## The three rules

1. **The simulators stay upstream.** `gym-pybullet-drones/` and `MuJoCo-drones-gym/` are git submodules pinned to upstream commits (learnsyslab `f83fbdd`, tau-intelligence `ca170dc`), with no local changes. Project code builds on top of them by subclassing their envs and never patches their files. To try a newer upstream, move the submodule pointer and rerun the scenarios.
2. **Every feature is a field.** Each change or new feature (the cage, the regularised downwash, the docking layouts, the failure segment, the plume overlay, the plots, the controller gains, the pass/fail thresholds) is a field in `modular_uav/config/fields.py`. A field has a name, a default, a type, an optional list of choices, and a one-line explanation. The original simulator behaviour always stays reachable (for example `aero: upstream`, `cage: none`, `aero: none`).
3. **One name everywhere.** A field is the same word in YAML and on the command line: `meet_z: 1.2` in a file is `--meet_z 1.2` as a flag. Precedence: **flag > scenario file > default**.

## How a run is built

```
simulate.py --scenario scenarios/box/3x3.yaml --failure true --sim mujoco
   │
   ├─ config/loader.py   defaults (fields.py) ← scenario YAML ← flags; type checks, choices,
   │                     cross-field checks (layout fits cage, plume needs gui, ...)
   ├─ tasks/__init__.py  task: dock → dock/mission.py,  task: hover → tasks/hover.py
   │
   └─ sims.make(cfg, …)  sim: pybullet → sims/pybullet_sim.py,  sim: mujoco → sims/mujoco_sim.py
                         both expose the same Sim interface (state, step, snap, draw_plume, …)
```

The task code never imports a simulator. It sees one `Sim` interface (documented in `modular_uav/sims/__init__.py`): module mass and inertia, rotor positions, `state(i)` as position, velocity, body-to-world rotation and body rates, `step(rpm)`, `snap()` to weld docked pairs, `stock_pid()`, `draw_plume()` and `close()`. Each backend converts its simulator's conventions to it (quaternion order, rate frames, rotor order).

## Package layout

```
codebase/
  simulate.py              master script (the only entry point)
  scenarios/
    master.yaml            every field at its default, with its explanation (generated)
    <cage>/master.yaml     short view for one cage: its fields, its layouts, the main switches (generated)
    box/<layout>.yaml                 pair, 3x3, diamond, rows (run with --circle true or --failure true for the variants)
    tetra/<layout>.yaml               4, 10, recursive (run with --circle true or --failure true for the variants)
    triangle/<layout>.yaml            edge3, edge6, face4, face6 (run with --circle true or --failure true for the variants)
    hex/<layout>.yaml                 pair, 7 (run with --circle true or --failure true for the variants)
    dodeca/<layout>.yaml              quad, hexa, hexa6dof, tetraquad, tetradeca, tetrahexadeca (run with --circle true or --failure true for the variants)
    tiling/<layout>.yaml              rhombitri, kagome, snub, elongated, octagons, dodecagons (run with --circle true or --failure true for the variants)
    world/<name>.yaml                 several scenarios in one simulation (include): paper, zoo
    hover/<name>.yaml                 one module hovering: stock PID (ideal) or geometric (realism: full); box, tetra, none
  modular_uav/
    config/   fields.py (the registry), loader.py (YAML + CLI merge), master.py (renders master.yaml, the per-cage
              sub-masters and docs/fields.html), help.py (-h, --help all, --help WORD; fields_page.html template)
    sims/     pybullet_sim.py, mujoco_sim.py: CagedAviary subclasses + the Sim wrapper;
              scaling.py: per-drone coefficients (mixed module sizes), shared by both
    models/   cage.py: cage geometry, mass, inertia, clearance check; module.py: module types
              (a cage + a Froude-scaled CF2X), drone_scale: fit
    physics/  downwash.py: original and regularised downwash, shared by both backends;
              realism layer (realism: full, docs/dev/realism/README.md): realism.py (one batched pass per physics
              substep), vehicle.py, actuators.py (motors, PWM, battery, unit spread), aero.py, jet.py,
              wind.py (rotor aerodynamics, rotor jets, wind), bushing.py (compliant, breakable welds)
    sensing/  imu.py (BMI088 model), positioning.py (mocap, Lighthouse, UWB), estimator.py (onboard EKF)
    benchmarks/ ensemble.py (parallel runs + CPU proof), flight_metrics.py, evidence_plots.py
    dock/     layouts.py (shapes on lattices, fill, fractal), tilings.py (polygon tilings), contact.py
              (collision pairs), controller.py (geometric SE(3), weighted allocation), mission.py (one
              scenario's phases), world.py (the runner: includes, sim: both), checks.py
    tasks/    task registry, hover.py
    viz/      plume.py (live aero isolines in the viewer), live.py (live_plot), diff.py (sim: both);
              export.py (layered recording, every run by default: `layers`), smoke.py, overlay.py,
              gallery.py (index of many recorded runs), replay/ (browser viewer, gallery and Simulate page,
              vendored three.js and uPlot), video.py (MP4 of a replay); for the Simulate page: api.py (JSON
              routes), preview.py (keyframes from the mission geometry, no physics), jobs.py (run subprocesses)
    utils/    Logger.py, utils.py (copied from gym-pybullet-drones, shared), flight_log.py
  tests/      pytest: config layer, models, both backends
  docs/       *.md (user guide: start, scenarios, realism, results, experiments, videos);
              dev/ (for developers: architecture.md (this file), dock.md, simulators.md, physics.md,
              realism/, performance/, history/; index in dev/README.md);
              fields.html (generated, searchable field reference)
```

Each file has one job and stays small. The largest, `dock/mission.py`, is the phase machine of the docking mission.

## How the simulators are extended without touching them

| Feature | PyBullet (`sims/pybullet_sim.py`) | MuJoCo (`sims/mujoco_sim.py`) |
|---|---|---|
| Caged module | `CagedAviary(CtrlAviary)` overrides `_parseURDFParameters` to point `self.URDF` at a URDF generated from upstream `cf2x.urdf`, with the cage's mass, inertia and rods | `CagedAviary(BaseAviary)` swaps the caged mass and inertia into `DRONE_PARAMS[CF2X]` while the parent constructor runs, then rebuilds the MJCF with the rods |
| Model enum | stays `DroneModel.CF2X`, so every upstream CF2X branch (mixer, torques, PID) applies | same |
| Downwash | `_downwash` override: `original` calls the upstream method, `regularised` uses `physics/downwash.py` | same |
| Docking welds | `p.createConstraint(JOINT_FIXED)` per docked pair on `snap()`, with the pair's relative orientation | one inactive `<weld>` per pair in the rebuilt MJCF (`relpose` with orientation), activated on `snap()` |
| Mixed module types | one URDF per type (scaled CF2 meshes, the type's rods); drones of other types reloaded in `_housekeeping` | each drone body rewritten in the MJCF (mass, inertia, scaled meshes, collision cylinder, rotor sites) |
| Per-drone coefficients | `PerDrone` mixin (`sims/scaling.py`): `KF`, `KM`, `L`, `PROP_RADIUS`, drag, downwash and ground-effect lengths swapped in around upstream `_physics`, `_groundEffect`, `_drag`; RPM clipped per drone. Upstream `step()` calls `_groundEffect`, `_drag` and `_downwash` once after each `_physics`; under substep models the overrides feed them the lagged rotor speed (ground effect: this substep's actual speed; drag and downwash: the previous substep's). Once per substep, checked by `test_legacy_aero_applied_once_per_physics_step` (an earlier version applied them twice) | same mixin |
| Module heading, tilt | `initial_rpys`; `set_attitude` uses `resetBasePositionAndOrientation` | `initial_rpys`; `set_attitude` writes the free joint's `qpos` |
| Module contact | `setCollisionFilterPair` off for the pairs `dock/contact.py` lists (field `module_collisions`) | `<exclude>` for the same pairs |
| Live viewer | upstream GUI + `sync()` | `step` override renders and paces to wall-clock |
| Stock PID | `DSLPIDControl`, with `GRAVITY` set to the caged weight | `PIDControl(env)`, reads mass and inertia from the env |

Each hook asserts the upstream detail it relies on (the `cf2x.urdf` inertial block, the MJCF `drone{i}_center` site), so an upstream change fails loudly instead of silently.

## Adding something

- **A parameter:** add a `Field` to `config/fields.py`, read it as `cfg.<name>`, run `python -m modular_uav.config.master` to regenerate `scenarios/master.yaml` and the sub-masters `scenarios/<cage>/master.yaml`. A field that only matters for some cages lists them in `cages=(...)`; sub-masters show the `module` and `layout` fields of their cage plus the switches in `master.SUB_SWITCHES`. `tests/test_config.py` fails if you forget.
- **A cage:** its vertices, rods and neighbour vectors in `models/cage.py` (`vertices`, `edges`, `lattice`), its size field(s) with `cages=(...)`, and its layouts in `fields.CAGE_LAYOUTS`. Both backends draw the rods from `cage.edges`, so they need no change.
- **A layout:** a shape is a row recipe in `dock/layouts.py` (`FLAT_ROWS`) or an fcc cell rule (`space`); lattices are in `lattice_kind` / `flat`. Module orientations (`Q`, body to assembly) come out of `build` with the positions, and the mission, the welds and the assembly controller all take them from there.
- **A scenario:** a new YAML file under `scenarios/`, starting with a short comment block that says what it is and how to run it. Only list the fields that differ from the defaults.
- **A task:** a module with `run(cfg) -> exit code`, registered in `tasks/__init__.py`, plus a `task` choice in `fields.py`.
- **A simulator feature:** a method override in the backend's `CagedAviary`, switched by a field, with the upstream behaviour as one of the choices.

## Checking

```bash
conda activate drones
python -m pytest                      # config, models, both backends (about a minute)
python simulate.py --scenario scenarios/tetra/recursive.yaml --failure true --sim mujoco
```

Every run ends with PASS/FAIL self-checks and exits 0 only if all pass, so a shell loop over `scenarios/` is a regression suite.

## Controller and performance experiments

`controller` selects centralised assembly allocation or retained per-module distributed /
decentralised PID control. `control/local.py` defines the local information boundary and
neighbour messages; `control/execution.py` executes stateful PID batches serially, in threads
or in MPI workers. Physics remains owned by one simulator. `physics_implementation` selects
regular stepping or exact batched downwash and redundant-coefficient-swap removal in our
mixin. `task: benchmark` runs isolated comparisons via the same master script. See
[performance.md](performance/performance.md) for branch defaults, assumptions and measurement definitions.

The `scalability` task adds source-hashed, resumable post-dock module-count experiments,
longer step responses, full-flight checks and separate profiles. Cached downwash source
tables and optional receiver-row worker threads live in `physics/batched.py`; only the
owning thread accesses an engine. See [scalability.md](performance/scalability.md).
## Field schema v2

The `realism` preset fills the automatic model choices and the original timing
and controller defaults. Override the five axes independently.

| Axis | Auto under ideal | Auto under full |
|---|---|---|
| `aero` | regularised | analytic |
| `structure` | rigid | compliant |
| `actuators` | ideal | crazyflie |
| `sensing` | truth | onboard |
| `wind` | off | ou |

The effect lists use the same inclusion and exclusion syntax as replay layers.
`air_density`, `wind_mean`, `drag_frame_cd` and `drag_rod_cd` each have one
definition. `fail_modules` uses zero-based IDs in each mission's layout map.

Analytic aerodynamics, compliant connectors, Crazyflie actuation, onboard
sensing and active wind use the `physics_hz` clock. With those models absent,
the engine steps at the control rate. At each physics step:

1. Read the engine truth state and obtain acceleration by finite difference.
2. Advance the selected actuator and wind states. Form the world-frame wrench
   from rotor thrust, rotor torque and any analytic aero loads. The onboard
   estimator uses the IMU and due positioning fixes.
3. When selected, advance elastic contacts and connectors and the local CFD
   grids. The CFD disks receive the opposite rotor thrust and reaction torque.
   Each grid's open boundary uses the mean ambient wind at its modules.
   Elastic rods sample air at their deformed beam positions. Their loads
   contribute to both cage deformation and the aggregate's motion.
4. Apply the wrenches and integrate the rigid-body engine. The upstream and
   regularised choices run the backend's ground and drag callbacks here.
   Ground effect uses current motor speed. Drag and downwash use the
   previous physics step's speed.

`physics/elastic.py` owns the beam matrices and modal state, `physics/flow.py`
owns the local MAC grids, and `physics/coupled.py` owns contacts, connectors
and force exchange. See [physics.md](physics.md) for equations and budgets.

Native CPU stencils (`physics/native_cpu.cpp`) and explicitly FP32 OpenCL flow
(`physics/opencl*.{py,cpp,cl}`) implement the same reference operators.
`physics/refined.py` owns optional nested grids and flux transfers;
`physics/connectors.py` caches the small homogeneous connector topology.
`task: physics_benchmark` is the canonical sustained, closed-loop timing path
through `simulate.py`, with adaptive domains and deadline/accuracy checks.

`task: report` consolidates existing evidence without running a simulator. Its scenario
is `scenarios/studies/report.yaml`; `reports/performance/index.html` is the single report entry.
Historical study folders are moved intact and old paths remain aliases. Every figure
has a protocol, fixed/swept parameters, direction and conclusion. `reports/` is generated.

The named matrices are `benchmark_variants` and `scale_variants`, registered choices
that expand to the same `controller`, `controller_executor` and `physics_implementation`
fields used by normal missions. Counts, order seeds, accuracy thresholds, sample rates
and profile windows are also fields. Explicit simulation overrides (including gains,
frequency and aerodynamic settings) are forwarded to isolated workers, and new runs
save their resolved experiment YAML. Historical snapshots are retained independently.

## Realism layer and layered recording

`realism: full` (the default) puts a batched layer between the controller and the engine: the controller sees
the onboard estimate (`Sim.state`), the engine integrates one world-frame wrench per module built from motor,
battery, rotor-aerodynamics, jet, wind and weld models (`physics/realism.py`), and checks and logs judge the
truth (`Sim.true_state`). The ideal preset with all axes on Auto uses the legacy engine path.
See [realism.md](realism/README.md).

Every run also records its layers (`layers: all` by default; `core` pose and setpoints, `estimate`, `rotors`,
`forces`, `smoke`, `flow`, `welds`, `sensors`, `power`) into `replay.json` + `replay.bin` in `output_folder`.
Recording only reads state, so a run's physics is identical with `layers: none`. `task: replay` serves the viewer
for one or two runs, or a gallery for a folder of many runs, and the Simulate page (`/simulate.html`): fields
grouped by `config/ui.py`, YAML text through `config/scenario_text.py` (the real loader), a preview built from
`dock/world.py` missions, and runs as `simulate.py` subprocesses. See [realism_viz.md](realism/realism_viz.md).
`config/ui.py` also holds `EQUATIONS` (LaTeX per section, each with the settings it uses and a show-if rule) and
`SYMBOLS` (setting to LaTeX symbol); `/api/fields` carries them and the page typesets them with the vendored KaTeX
(MathML output). An equation must match the code it describes; `_check_equations` only checks that the names exist.

## Realism evidence tasks

`task: scorecard`, `task: ablation` and `task: gate` (`tasks/scorecard.py`, `ablation.py`, `gate.py`; scenarios in
`scenarios/realism/`) judge the realism layer: published-measurement bands, a ranked effect study, and every scenario
on both backends. All three run `simulate.py` subprocesses in parallel through `benchmarks/ensemble.py` (pool sized by
CPU threads and measured memory, `cpu.json` CPU proof) and read each run's `summary_json` and flight log. See
[realism-evidence.md](realism/realism-evidence.md).
