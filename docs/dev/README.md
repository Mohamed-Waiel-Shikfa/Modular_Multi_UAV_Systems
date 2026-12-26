# Developer reference

Start with [architecture.md](architecture.md), then read the code in the order given in `modular_uav/__init__.py`.

| Page | What it covers |
|---|---|
| [architecture.md](architecture.md) | How a run is built, the package map, how to add things |
| [engines.md](engines.md) | MuJoCo, PyBullet and Isaac Sim: how each is used and where they differ |
| [dock.md](dock.md) | Layouts and numbering, mission phases, when a phase is over, the assembly controller, the fitted downwash |
| [physics.md](physics.md) | Flexible cages and the Navier–Stokes solver: equations, assumptions, limits |
| [batch.md](batch.md) | Many flights at once on a graphics card: how it works, how it was checked, how fast it is |
| [performance.md](performance.md) | The three controllers, and how they scale from 9 to 256 modules. Where a step spends its time, and what a graphics card gains |
| [viewer.md](viewer.md) | The pages in the browser, their server and files, the recording format, video export |

**Measured models** (`realism: full`)

| Page | What it covers |
|---|---|
| [realism/README.md](realism/README.md) | Overview, scorecard, ablation and gate results |
| [realism/actuators.md](realism/actuators.md) | Motors, battery, differences between units, scaling, compliant welds |
| [realism/aero.md](realism/aero.md) | Rotor thrust, jets between modules, ground effect, drag, wind |
| [realism/sensing.md](realism/sensing.md) | Motion sensor, positioning systems, the onboard estimator |
| [realism/control.md](realism/control.md) | What the controller needed to fly on these models; expected failures |
| [realism/evidence.md](realism/evidence.md) | How the scorecard, ablation and gate are run and measured |
| [realism/sources.md](realism/sources.md) | The published measurements behind each target |
