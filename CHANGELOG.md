# Changelog

Format: [Keep a Changelog](https://keepachangelog.com/en/1.1.0/). Versioning: [Semantic Versioning](https://semver.org/): a new first number means that commands, scenario files or results from before may no longer work.
The planning stages, from payload to target structure, are not implemented yet. Until they are, names of settings and the Python API may also change in a minor release, and this file says so.

## [2.1.0] - 2026-12-26

### Added

- The pages can be written as plain files for a website: `python -m modular_uav.viz.online FOLDER` (`docs/dev/viewer.md`). Everything but flying works there, with the flights that come with the simulator. Each release puts them on GitHub Pages.

### Fixed

- After "Compare", a click on another run in the gallery opens both side by side. It opened the other run alone.
- With two runs side by side, each has its own list of modules to measure. There was one list, with the modules of one run.

## [2.0.0] - 2026-12-26

The simulator runs on the physics engines directly: MuJoCo, PyBullet and now Isaac Sim. The two drone simulators it was built on are gone. Cages bend and have weight, every model runs as compiled code on a processor or an NVIDIA card, and the pages in the browser are new. Flights with `realism: full` differ from version 1.1.1; fly old results again.

### Breaking changes: what to write instead

- **Install:** `pip install -r requirements.txt` after a plain `git clone`. There are no submodules any more, and `gym-pybullet-drones`, `MuJoCo-drones-gym`, `numba` and `mpi4py` are not needed. `pip install .` brings MuJoCo only; PyBullet is the extra `.[pybullet]`.
- **Engine:** `sim` is `mujoco` by default; it was `pybullet`. Instead of `sim: both`, name the engines: `--sim mujoco pybullet`. In the gate, `engines` replaces `gate_backends`.
- **Results:** a run goes to a folder named after its question, such as `results/runs/box-3x3/mujoco-full`, and replaces the older one there. It went to `results/`. Set `output_folder` to choose another place.
- **Scenario names:** the old names of variants no longer load. Instead of `scenarios/box/3x3/fail.yaml` write `scenarios/box/3x3.yaml --failure true`, and in `ablation_scenarios` write `scenarios/box/3x3.yaml:fail`. An unknown setting stops the run and names the closest one.
- **Timings of a mission:** `hover_t`, `hold_t`, `final_t` and `snap_timeout` are gone. Leave them out: a phase now ends when it has held, or when it gets no better.
- **Weight of a cage:** it follows from the material, so `rod_density` is gone; write `cage_material`, or `cage_material: custom` with every property given. `cage_mass` still sets a weight by hand, and no longer defaults to 3 g.
- **Bending cages:** `elastic_shear` replaces `elastic_poisson`, `strut_corners` replaces `elastic_mounts`, and `elastic_young`, `elastic_shear` and `elastic_damping` are only for `cage_material: custom`.
- **Speed settings:** `physics_implementation`, `physics_workers`, `aero_parallel_min`, `controller_executor` and `controller_workers` are gone. There is one implementation, and nothing to choose.
- **Failure check:** `check_upset_deg` and `check_upset_drop` are gone. A failure counts when the failing modules gave less thrust than was asked of them, however little the structure moves.
- **Performance study:** `task: benchmark`, `scalability` and `report`, their settings and `scenarios/studies/` are gone. The tag `v1.1.1` has them.
- **Recordings:** those without a `scenario.yaml` can be watched but not repeated, and old links to the flight page may show other views.
- **Python:** the physics package is split into `air`, `cfd` and `structure`, `benchmarks` is now `evidence`, and imports changed with them. `docs/fields.html` is replaced by the Settings page.

### Added

- Isaac Sim is a third engine (`sim: isaac`). It runs physics only, in a process of its own, so it also works on graphics cards that cannot draw (`docs/dev/engines.md`).
- `task: batch` flies one scenario with hundreds or thousands of seeds at once, on an NVIDIA card or a processor, and says how often it works, with a 95 % range (`docs/dev/batch.md`).
- `cluster: true` sends any run to a Slurm cluster and copies its results back (`docs/cluster.md`). Studies that would take more than ten minutes here stop first and say so.
- **Any drone in the cage** (`docs/drones.md`). `drone` picks it. A drone is one file that takes what a shop page gives: the maker's test table of motor and propeller, the parts with their weights, and the names of the flight software and the motion sensor. The simulator works out the rest, says where every number comes from, and lets cage, latches, controller and the times of a mission follow the drone's size: larger drones hang in cages of carbon tubes. Ten drones come with it, from the Crazyflie to one of 13.5 kg, and the larger ones dock in all five cages. Eight are from a shop, and for seven of them only 2 to 6 of 52 numbers are still estimates. A drone that cannot fly is refused in one sentence. `task: drone` lists the numbers, flies two of them into a docking, and names the estimate that decides the result. The ten bring this test along.
- **Experiments that fly with any drone and any structure** (`docs/scenarios.md`). `--experiment without-air` lays one of 16 small files over a scenario, or one of your own from `my_experiments/`.
- **Ghosts.** The Fly page flies a run up to 1,000 times at once, lays the flights over each other and counts those that held. They differ by chance, which says how often it holds, or by one setting that goes from one value to another, which says how much it can take (`batch_vary`, `batch_values`, `batch_chance`; `docs/experiments.md`). `task: batch` uses half of the processor's cores.
- **A path of waypoints** as part of a mission: `waypoints`, `path_speed`, `path_pause` and `path_heading`, in single flights and in `task: batch`.
- `cage_material` and `strut_material` choose between printed PLA, PETG, carbon rod and a material of your own.
- `task: ros2` lets programs outside the simulator fly the modules through ROS 2 and dock them. ROS 2 stays optional (`docs/ros2.md`).
- `task: real_flights` compares the simulator with recorded flights of a real Crazyflie. The forces are right; a moment that tilts a moving drone is missing (`docs/dev/realism/real-flights.md`).
- A test bench, `scenarios/realism/testbench.yaml`, runs every published measurement and every flight and compares them with the last accepted version.
- Saved runs know what produced them. The gate, the scorecard and the ablation fly again only what no longer holds, and `task: results` lists and deletes the rest.
- `include_order: in_turn` lets several structures take off one after the other and land together.
- `ns_backend: cuda` computes the simulated airflow on an NVIDIA card, with the same equations and precision as on the processor.
- Eleven short [videos](https://www.youtube.com/playlist?list=PLcHBy053XOzo), a research page, a glossary, the list of cited works, the command behind each result, and how to cite and contribute.

### Changed

- The explainer videos are on YouTube. The scripts that drew them and the preview in `docs/videos/` no longer come with the simulator.
- **Cages bend** under `realism: full` (`structure: elastic`). The drone sits on struts inside its cage, so it moves with it and its sensors feel it. Tilings, tilted rotors and worlds keep rigid cages with springs between them (`docs/dev/physics.md`).
- **Cages weigh what their material weighs,** 5.9 g to 9.7 g instead of 3 g, and the rotor limit no longer grows with the cage. A module lifts 1.65 to 1.85 times its weight instead of 2.25.
- **One set of constants for all engines,** listed in `docs/dev/engines.md`. The rotors sit 46 mm from the centre, as on the drone, instead of 39.7 mm, which makes the jets between modules stronger. The drag built into each engine is off.
- **The mission judges its own timings.** A phase goes on while it still gets better and is given up when it stops, so a hopeless docking ends after 3.4 s on average. A flight that has failed says why, flies home and lands (`docs/dev/dock.md`).
- **One set of compiled models** for a single flight and for thousands: physics, sensors and controllers. A `box/3x3` flight with a failure takes about 16 s on a laptop, recording included. The first run after an installation compiles for up to a minute.
- **The noise of a flight** follows from its seed alone, so a flight comes out the same on its own and in a batch, but differs from the one that this seed gave before.
- **The pages in the browser are new:** a story of the research in flights, videos, a gallery, a flight page with sound and up to 13 measurements, and pages for settings, writing and references (`docs/results.md`). Every flight is drawn as one long exposure. Two dozen recorded flights come with the simulator (`modular_uav/viz/replay/gallery/`), each for a reason of its own, so story and gallery can be watched before anything has flown. The next page appears complete and at once, everything works from the keyboard, and the pages start in the light theme.
- **The Fly page is one path of six steps:** drone, structure, experiment, mission, physics, all settings. In each step you pick on the left and fine-tune on the right. Drones can be put together from a library of parts, typed in, or opened as a file.
- **Repeat** in the browser shows the exact command and settings of a run, and what has changed since.
- The References page says why each of its works is there: what the simulator takes from it, or how it is related.
- The gate and the scorecard repeat every flight with three seeds on every engine that is installed, and report ranges and disagreements.
- The help is easier to use: `python simulate.py -h` fits on one screen with the 18 essential settings, and every setting is explained in plain words, with its source on the Settings page.
- `python simulate.py --task replay` needs no folder and opens everything in `results/`.

### Fixed

- **Tall stacks no longer shake themselves apart.** The controller of a docked structure took its angle from one module and its rate from all of them, so it took bending for turning, and its slow rotors made every vibration grow. It now flies the structure by how it turns as a whole (`assembly_rate: whole`). Without the jets, both stacks of dodecahedra now pass every flight, and every structure holds its shape better (`docs/dev/realism/control.md`).
- A tilted module that its latch turns at the snap no longer loses its place at that moment.
- `scenarios/tiling/snub.yaml` closes in within 2 s, as `elongated` does, and passes 256 of 256 flights. In 4 s the jets kept it apart in one flight of three.
- Distributed and decentralised control hold the structure together: 4 to 5 cm off on the circle, where it strayed by 50 cm to 2 m. Each module now flies its share of the structure's controller (`docs/dev/performance.md`).
- A flight that blows up ends at that moment, with the reason, and keeps its replay. MuJoCo used to put every module back on the ground without a word.
- Rotor commands no longer dip at the end of the climb, and a structure holds its heading as soon as it is upright after a failure.
- `aero: upstream` scales with the size of a module, as documented, and `hover_controller: stock` is the same controller on every engine.
- The gate with `--realism ideal` flies ideal physics; it used to force the measured air model.

## [1.1.1] - 2026-12-09

A fix for the kagome tiling and a field for jet-strength sensitivity studies.

### Fixed
- `scenarios/tiling/kagome.yaml` stages its modules 0.1 m apart (`stage_gap: 0.1`). Since the staging fields changed in November, the default 0.05 m gap started the 33 g triangles on the ground beside the 1.2 kg hexagons, whose downwash and ground flow kept them from lifting off; the tiling now passes every variant on both simulators under `realism: ideal`.

### Added
- `jet_gain` (realism, default 1): multiplier on the velocity of the rotor jets between modules, for sensitivity studies; 1 is bit-identical to before.

## [1.1.0] - 2026-12-09

Scorecard fixes: the realism benches now follow their sources' protocols; 12 of 13 checks pass.

### Fixed
- Realism scorecard benches (`physics/aero.py`) now fly a bare module (`cage: none`) whatever cage the scenario names, as in Kiran 2025 and Carter 2021. The scorecard's default box cage had added 3 g and 12 rods of drag in the jet: far pair 0.928 -> 0.945, stacked pair 0.603 -> 0.648, offset decay 0.953 -> 0.979, fluctuation ratio 12.6 -> 27.5.
- Scorecard `estimate_jitter` follows Taffanel 2021's protocol (Lighthouse, stock 9-state EKF: `ekf_acc_bias: false`, `ekf_acc_model: full`) through entry overrides: 0.14 -> 2.11 mm, in band. The flight default EKF is unchanged.

### Changed
- Scorecard `fluctuation_ratio` target re-read from Kiran 2025's Figs. 5b/6b colour bars: 16 (lower 2.1e-2 W, upper 1.3e-3 W), band 8-32, instead of 100 (band 30-300) from the text's "two orders of magnitude". The model's absolute lower std (5.4% W) is 2.5x Kiran's; documented as an open gap.
- `far_pair` still misses its band (0.945 against 0.95-0.98); cause documented in `docs/dev/realism/`.

## [1.0.0] - 2026-12-08

The realism release: the simulator can now fly modules under measured motor, sensor and air models, and shows the results in a browser.

### Added
- Realism layer with a model-axis schema (aero, actuators, sensing, structure, wind) and presets `ideal` and `full`; analytic aerodynamics (inflow thrust, delayed jets with turbulence, ground and ceiling effect, drag, wind), motor lag and battery sag, IMU and position-estimate noise, and a compliant breakable weld.
- Realism controller changes: rotor-lag compensation, attitude integral, geometric hover with a firmware-style takeoff ramp.
- Realism benches and a gate scenario (`scenarios/realism/gate.yaml`) that runs every layout on both simulators, with scorecard and ablation study.
- Replay recording (format 2, selectable layers) and a browser viewer: 3-D scene, smoke and flow slices, rotor and force arrows, synced plots, side-by-side runs, close-able plot column.
- Replay server with a gallery of runs (cards per layout, showcase sections, search, compare), a Simulate page to compose, preview and run a scenario (equations and symbols per model section, run reuse, run names), run import via `scenario.yaml`, and Delete run (moves to a restorable trash folder).
- Showcase scenarios for failure categories and cage variety.
- Silent explainer videos built with Manim (`explainers/`), with one 720p preview (downwash) in `docs/videos/`.
- User guide at the top of `docs/`, developer reference in `docs/dev/`.

### Changed
- Scenario library collapsed to one file per layout, with circle and failure as toggles; old variant paths still load.
- Docking uses one rule for every structure: all pairs must be within `snap_gap` (3 cm). The three elastic-only capture-gate fields are removed.
- Elastic cages: an undocked weld pair can no longer pass through each other.
- Default `motor_fall_coeff` is 5.0e-3 (about 63 ms spin-down near hover).
- Per-effect realism switches replaced by the model-axis schema; scenarios and tests follow.

### Removed
- The per-cage `run_all.yaml` files, `scenarios/hover/{dodeca,hex,triangle}.yaml`, `scenarios/examples`, and the `sandbox/` scripts.
- The per-effect realism switches.

## [0.1.0] - 2026-11-13

First public release. Stages 6 (assemble) and 7 (fly) run at the idealised level; stages 1 to 5 are not implemented yet.

### Added
- Declarative master script `simulate.py`: a scenario file plus command-line flags, each field named the same in both; every run ends with PASS/FAIL self-checks.
- Two simulator backends, PyBullet and MuJoCo, built on upstream gym-pybullet-drones and MuJoCo-drones-gym (git submodules, unmodified); `sim: both` compares them.
- Docking task: caged Crazyflie modules dock in the air on box, tetrahedron, triangular-prism, hexagonal-prism and dodecahedron lattices, including the six Dodecacopter configurations, and on mixed tilings with Froude-scaled drones.
- Fractal, hollow and framed shapes, module-failure and circle-flight segments, several scenarios in one world.
- Regularised downwash model, with the original simulator behaviour kept as a choice.
- Hover check for a single caged module, live plotting and an aero overlay.
- 96 scenario files, a short help system (`-h`, `--help all`, `--help WORD`) and a field reference (`docs/fields.html`).
- 197 tests (`python -m pytest`) and documentation in `docs/`.
