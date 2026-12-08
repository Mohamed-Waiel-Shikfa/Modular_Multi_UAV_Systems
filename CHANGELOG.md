# Changelog

Format: [Keep a Changelog](https://keepachangelog.com/en/1.1.0/). Versioning: [Semantic Versioning](https://semver.org/).
Scenario-file fields and the Python API may still change in a minor release while stages 1 to 5 (task to allocation) are not implemented; 1.0.0 marks the realism release, not the end-to-end pipeline.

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
