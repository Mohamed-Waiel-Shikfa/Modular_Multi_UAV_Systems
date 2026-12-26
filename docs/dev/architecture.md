# Architecture

One script, `simulate.py`, runs every experiment. A run is described by data: a scenario file (YAML) plus command-line flags.

## Three rules

1. **Every feature is a field.** Parameters, model choices and switches are `Field` entries in `config/fields.py`, each with a name, default, unit, choices, a plain explanation and the source of its value.
2. **One name everywhere.** `meet_z: 1.2` in a file is `--meet_z 1.2` on the command line. A flag beats the file, and the file beats the default.
3. **Engines only move rigid bodies.** Loads, sensing and control are shared, so a new model is written once. It is the same code for one flight on a laptop and for thousands on a graphics card.

## A run, step by step

```
simulate.py
  config/loader.py      defaults <- drone file <- scenario file <- experiment <- flags
  config/resolve.py     automatic values; validate.py: checks across settings
  tasks/__init__.py     task: dock -> dock/world.py, hover -> tasks/hover.py, ros2 -> tasks/ros2.py, ...
  sims.make(cfg, ...)   sim: mujoco | pybullet | isaac, imported only when chosen

each control step (dock/world.py)
  dock/mission.py       the current phase moves the setpoint (one method per phase);
                        controllers turn the estimated state into rotor speeds
  sims/base.py step()   for each physics step:
                          read the state from the engine
                          work out what pushes on every module (batch/physics.py)
                          hand the force and torque per module to the engine
                          advance the engine
                        then the drawings: overlays, live plot, window (BaseSim.draw_at)
  utils/flight_log.py   record; nothing here feeds back into the flight
```

`Physics.loads` in `batch/physics.py` is the place to see what acts on a module: one line per model, in the order they run. Every model has two parts. Its *plan* is ordinary Python that works out once what stays the same during a flight, such as the vibration modes of a cage or the errors of one accelerometer. Its *kernels* are what runs in every step: small functions that [Warp](https://nvidia.github.io/warp/) compiles for the processor or for an NVIDIA card. `batch/build.py` turns the plans into the tables that the kernels work on.

| In a step, in this order | Active when | Kernels in `batch/` | Plan |
|---|---|---|---|
| Rotor speed, battery, rotor inertia | always; `actuators: ideal` turns at the speed asked for | `motors.py` | `physics/actuators.py` |
| Wind, jets, thrust, drag of frames and rods | `aero: analytic`, or any wind | `air.py`, `stiff.py` | `physics/air/` |
| Fitted ground effect, drag and downwash | `aero: upstream` or `regularised` | `stiff.py` | |
| Compliant welds | `structure: compliant` | `stiff.py` | `physics/structure/bushing.py` |
| Motion sensor, positioning, estimator | `sensing: onboard` | `sensors.py` | `sensing/` |
| Flexible cages, their contacts and latches | `structure: elastic` | `cages.py`, `joints.py` | `physics/structure/` |

A simulated flow (`aero: navier_stokes`) runs beside them: `physics/cfd/coupling.py` tells the kernels how the air moves, and gives their forces to the flow.

One flight runs on one processor core. Its first step runs kernel by kernel; the second is recorded and then replayed as a whole, which costs about a microsecond per kernel. `sim.result` holds the outcome of the last step (`physics/result.py`). When a kernel has changed, the next run compiles it, which takes up to a minute. The result is kept in `~/.cache/warp`. Many flights at once: [batch.md](batch.md).

With only ideal models the physics steps at the control rate, 240 Hz. Otherwise it steps at `physics_hz` (960 Hz) and control runs at 480 Hz.

## A run flown from outside

`task: ros2` ([ros2.md](../ros2.md)) flies the same engines, physics and controllers, with setpoints from programs outside the simulator. `Guided` in `tasks/ros2.py` is a `Mission` without a plan: outside setpoints replace the approach targets before docking and the setpoint of the centre of mass after it. The outside drives every phase, because handing over at the docking would need a second protocol for who commands what.

`Exchange`, in the same file, decides when states go out and setpoints come in. It talks to a link with three methods: `publish`, `spin` and `close`. `ros2/bridge.py` is that link over ROS 2. The tests use one that answers in the same process, so they need no ROS 2.

## Model choices

The `realism` preset fills every choice left at `auto`. Each can be set on its own.

| Field | `ideal` | `full` |
|---|---|---|
| `aero` | regularised | analytic |
| `structure` | rigid | elastic; compliant for tilings, tilted rotors and worlds |
| `actuators` | ideal | crazyflie |
| `sensing` | truth | onboard |
| `wind` | off | ou |

Three lists switch single effects on and off: `actuator_effects`, `aero_effects` and `sensor_effects`.

## Settings

The numbers of the drone itself (`of_drone` in the list) stand in its file, `drones/crazyflie.yaml`, with their units and sources. They are the defaults of their settings. `drone` picks another file, whose numbers then replace them ([drones.md](../drones.md)). So each number has one place.

One list, `config/fields.py`, feeds the command line, the scenario files, and the pages Fly and Settings. Each `Field` says:

| Attribute | Meaning |
|---|---|
| `help` | What it does, in plain words, for a reader who is not an expert. Shown everywhere |
| `source` | Citations, derivations and *unverified* remarks. Shown on the Settings page and by `--help NAME` |
| `unit` | Printed next to the default |
| `group` | The chapter it is listed under (`GROUPS`). No behaviour may depend on it |
| `level` | `essential` (at most 20 in all), `advanced` or `expert` |
| `when` | The choices under which it has an effect, a rule from `config/rules.py`. The help prints it, the page hides the field by it |
| `per_mission` | In a world of several scenarios, each keeps its own value |

## Package map

```
modular_uav/
  drones/    one YAML file per drone; parts/: frames, motors, propellers, batteries and makers' tests
  models/    drone.py       the drone's constants from the settings, rotor order, meshes: one set for every engine
             cage.py        cage geometry, mass, inertia, clearance
             module.py      a cage plus a scaled drone; per-module coefficients
             materials.py   what cages and struts can be made of
  sims/      __init__.py    make(), and which engines are installed here
             base.py        step loop, loads, state access; shared by every engine
             mujoco_sim.py, pybullet_sim.py, isaac_sim.py     rigid bodies, welds
             isaac_server.py   Isaac Sim's side of the pipe; runs under its own Python, so it imports nothing from here
             mujoco_view.py, pybullet_view.py   live windows
  dock/      layouts.py, tilings.py   structures on lattices and polygon tilings
             contact.py     which pairs may collide
             mission.py     one scenario's phases, from take-off to landing, and when each is over
             path.py        the way through the waypoints, planned before it is flown
             checks.py      PASS/FAIL self-checks
             world.py       the runner: one or more missions in one simulation
  control/   geometric.py   the controller of modules and structures: its gains, and how rotors share the work
             stock_pid.py   the Crazyflie PID, as a baseline
  batch/     the kernels: all the physics, sensors, controllers and missions, for any number of flights
             physics.py     what happens in a step, one line per model; build.py: from plans to tables
             bodies.py, motors.py, air.py, stiff.py, cages.py, joints.py, sensors.py   the models
             control.py     the control law, for one flight and for many
             mission.py, batch.py, engine.py   many whole missions at once; engine.py: MuJoCo Warp
             tables.py, noise.py   how tables are made; random numbers
  physics/   the plans: what stays the same during a flight
             result.py      what a physics step worked out; everything that records or draws reads it
             actuators.py, vehicle.py
             air/           rotors, jets, wind
             structure/     bushing.py: compliant welds. Flexible cages: elastic.py one cage's vibration modes,
                            cages.py all cages, contact.py which may touch, docking.py latches
             cfd/           local Navier–Stokes solver. kernels.cpp has its equations, once for both devices:
                            native.py builds them for the processor, cuda.py for an NVIDIA card. OpenCL has its own copy.
                            coupling.py: how the modules and the flow act on each other
  sensing/   imu.py, positioning.py, estimator.py: the plans of the sensors
  config/    fields.py (every parameter), rules.py (when one has an effect), loader.py, resolve.py, validate.py,
             drones.py (which drone files there are), describe.py (from what a maker publishes to every number of a drone),
             parts.py (a drone from the library of parts), experiments.py, help.py (the help in the terminal), master.py, ui.py
  tasks/     hover, ros2, batch, drone, testbench, gate, scorecard, ablation, real_flights, replay, results
  ros2/      bridge.py: the simulator's ROS 2 node, the only file that imports ROS 2; an example node, its launch file, the container
  evidence/  ensemble.py (parallel runs), benches.py (the scorecard's entries), flight_metrics.py, plots.py
             readme_figures.py   the README's figures, from the accepted results
             physics_timing.py, controller_timing.py, flow_timing.py   how long things take
             recordings.py, prediction.py   recorded flights of a real drone
  viz/       export.py (recording), replay/ (the pages in the browser), their server, gallery and story, live overlays
  utils/     results.py     where a run is saved, and whether it still holds
             cluster.py     cluster: true. Send a run to a Slurm cluster and bring its results back
             machine.py     what is particular to this computer (local.env), never in the repository
             flight log, run summary, random streams
```

## Add something

- **A parameter.** Add a `Field` with its group, level, unit and, if it only matters with some choices, `when`. Read it as `cfg.<name>`, then run `python -m modular_uav.config.master` to regenerate `scenarios/**/master.yaml`. A test fails if you forget.
- **A drone.** Add a file to `drones/`: [drones.md](../drones.md). A new property of the drone is a line with `of_drone` in `fields.py`, a rule in `config/describe.py` that works it out when a file leaves it out, and an entry in the files that list everything (the two Crazyflies). A setting around the drone that should grow with it gets `grows`.
- **A part of a drone.** Add a record to `drones/parts/`, with the maker's address as its source.
- **An experiment.** Add a file to `scenarios/experiments/`: a title, the question it answers, and only its own settings ([scenarios.md](../scenarios.md#experiments)).
- **A kind of path.** `dock/path.py` plans a path as a table of place, speed, acceleration and heading. Another kind only needs another table: both missions look it up.
- **A scenario.** Add a YAML file under `scenarios/`. Start it with a comment that says what it runs, and list only what differs from the defaults.
- **A load on a module.** Write a kernel that adds to `bodies.force` (N) and `bodies.torque` (N m about the centre of mass, both in world axes), and run it in `Physics.loads`. What it needs goes into a table in `batch/build.py`, with a switch from its field.
- **A cage or layout.** Geometry goes in `models/cage.py`, structures in `dock/layouts.py`, and the allowed pairs in `fields.CAGE_LAYOUTS`.
- **An engine.** Subclass `BaseSim` and implement the methods listed at the top of `sims/base.py`. Then add it to `sims/__init__.py` (how to import and install it), to the choices of `sim` and `engines` in `fields.py`, and to `tests/test_sims.py`.
- **A flight for the gallery.** Add it to the list in `viz/chosen.py`, with the reason why it is there ([viewer.md](viewer.md#the-story-and-the-gallery)).
- **A task.** Write a module with `run(cfg) -> exit code` and register it in `tasks/__init__.py`.

## Saved results

`utils/results.py` decides whether a saved run [still holds](../results.md#does-a-saved-result-still-hold). The physics counts as one program: a change of any kernel or plan makes every flight outdated. When you add a file outside `batch/` and `physics/` that a flight runs, add it to `code_files` there; `tests/test_results.py` watches short flights and fails if one runs a file the list misses.

## Randomness

`seed` drives every random draw. Each model has its own stream, so switching one effect off does not change the noise of the others. What a plan draws once, such as the spread of the motors, comes from `utils/rng.py`. The noise of a step comes from `batch/noise.py`, which computes it from the seed, the stream, the step and the place in the table. So a flight draws the same numbers alone and in a batch.
