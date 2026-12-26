# Modular Multi-UAV Systems

A simulator in which small caged drones take off, dock to each other in the air, and fly on as one vehicle.

It is the software of a senior thesis in computer science at Carnegie Mellon University in Qatar, by Mohamed Waiel Shikfa, advised by Dr. Ryan Riley and Dr. Gianni Di Caro.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset=".github/flight-dark.png">
  <img alt="Nineteen caged drones rise from the ground one by one, dock into a flower of hexagons in the air, hover and land as one vehicle." src=".github/flight-light.png" width="880">
</picture>

One flight as a long exposure, from left to right: nineteen modules take off alone, dock in the air, hover and land as one.

[Eleven short videos](https://www.youtube.com/playlist?list=PLcHBy053XOzo) show how to use the simulator, and how the physics inside it works.

The thesis asks which structure of small drones (UAVs, unmanned aerial vehicles) can carry a heavy, irregular payload, and how the drones can build that structure in flight. Modules that close in under or beside each other have to fly through their neighbours' rotor jets. The simulator models those jets, and the motors, battery, sensors and connectors of a Crazyflie 2.1.

## What it can do

- **Dock 26 structures.** Twenty are built from one kind of cage (box, tetrahedron, prism or dodecahedron), and one of these carries another drone. Six are tilings that mix module sizes.
- **Fly them in three physics engines:** MuJoCo by default, with PyBullet and Isaac Sim as cross-checks. Isaac Sim is optional and usually runs on a cluster.
- **Choose the physics.** `ideal` is textbook rigid bodies. `full`, the default, adds models of the real drone and names the source of each value.
- **Change the mission.** After docking, a structure can hover, fly a circle or a path of waypoints, or lose thrust on some modules and recover.
- **Put any drone in the cage.** Pick one of the drones that come with it, put one together from parts, or describe your own from its shop page. The cage and the controller follow its size ([docs/drones.md](docs/drones.md)).
- **Try an experiment on any structure:** without the air, without a common controller, with a failure, or one of your own ([docs/scenarios.md](docs/scenarios.md#experiments)).
- **Watch any flight again in the browser,** in 3-D, with its forces, airflow and measurements. Two dozen flights come with it.
- **Fly it hundreds of times at once:** with other noise and wind, to see how often it works, or with one setting that changes from flight to flight, to see how much it can take ([docs/experiments.md](docs/experiments.md#how-much-can-it-take)).

## Install

You need Python 3.12 or newer. A laptop processor is enough. The simulator is developed and tested on Linux.

```bash
git clone https://github.com/Mohamed-Waiel-Shikfa/Modular_Multi_UAV_Systems modular-uav
cd modular-uav
conda create -n drones python=3.12 && conda activate drones
pip install -r requirements.txt     # the exact versions the results were made with
python -m pytest -n 4               # about 2 minutes on a laptop
```

If something does not install, see [docs/start.md](docs/start.md#install).

## First flight

```bash
python simulate.py --scenario scenarios/box/pair.yaml          # two modules dock, hover and land
python simulate.py --task replay                               # watch it at http://127.0.0.1:8765/
```

The second command opens the pages in your browser. Two dozen recorded flights come with the simulator, so there is something to watch before you fly anything.

The first run compiles the physics, which can take a minute. After that, this flight takes a few seconds. A run prints its self-checks as PASS or FAIL and exits with 0 only if all of them pass. Every setting in a scenario file is also a flag:

```bash
python simulate.py --scenario scenarios/box/3x3.yaml --failure true --sim pybullet
python simulate.py -h                      # the essential settings, and how to find the others
```

## Results so far

<picture>
  <source media="(prefers-color-scheme: dark)" srcset=".github/structures-dark.svg">
  <img alt="26 structures seen from above. 18 pass every flight with real physics, 2 pass some, and 6 pass none: two tall dodecahedron stacks and four tilings that mix large and small modules." src=".github/structures-light.svg" width="880">
</picture>

The stacks and the mixed tilings fail because of the jets, the fast air below each rotor. As the modules close in, the lower or smaller ones are pushed out of place. With the jets switched off, all six dock and fly their mission. The two stacks pass every check then. Two of the tilings leave their circle by a few centimetres too much, and in the other two one module stands a few centimetres off its place. The next step is a docking order and approach paths that avoid the jets.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset=".github/models-dark.svg">
  <img alt="13 measurements of the simulator placed in their published range. 12 are inside; the thrust left 62 cm below another drone is just outside." src=".github/models-light.svg" width="880">
</picture>

Some of these measurements also set the model, such as the delay of the motors and the thrust left 13 cm below another drone. Those dots show that the model repeats them, not that it predicts them; [sources.md](docs/dev/realism/sources.md) says which they are. [docs/reproduce.md](docs/reproduce.md) has the counts and the command behind each result, and the [scorecard](docs/dev/realism/README.md#scorecard) names every source.

## Find your way

| Folder | What is in it |
|---|---|
| [`simulate.py`](simulate.py) | The only entry point |
| [`scenarios/`](scenarios) | Experiments, one YAML file each |
| [`modular_uav/`](modular_uav) | The simulator; its `__init__.py` gives a reading order |
| [`modular_uav/viz/replay/`](modular_uav/viz/replay) | The pages in the browser, with two dozen recorded flights in `gallery/` |
| [`docs/`](docs/README.md) | User guide, research problem, developer reference |
| [`tests/`](tests) | Test suite |

- To use the simulator, start with [docs/start.md](docs/start.md).
- To understand the research, start with [docs/research.md](docs/research.md). The [glossary](docs/glossary.md) explains the terms.
- To change the code, start with [docs/dev/architecture.md](docs/dev/architecture.md) and [CONTRIBUTING.md](CONTRIBUTING.md).
- To fly the modules from your own programs through ROS 2 (Robot Operating System 2), see [docs/ros2.md](docs/ros2.md).

## Limits

- No structure has flown on hardware. The models of the drone are compared with published measurements ([scorecard](docs/dev/realism/README.md#scorecard)) and with [recorded flights](docs/dev/realism/real-flights.md) of a single Crazyflie. There the forces are right, but the drone turns wrongly when it moves fast.
- The jet model has no measurement behind it at docking distance, where the failures happen.
- Values without a primary source are marked *unverified* in the help of the setting.
- Flexible cages and the simulated airflow (a Navier–Stokes solver) are experimental and have not been compared with real data.
- The planning stages, from payload to target structure, are not implemented.

## Cite

If you use this software, please cite this repository:

> Shikfa, M. W. (2026). *Modular Multi-UAV Systems: a simulator for in-flight assembly of caged drones* (version 2.1.0) [Computer software]. https://github.com/Mohamed-Waiel-Shikfa/Modular_Multi_UAV_Systems

```bibtex
@software{shikfa2026modular,
  author  = {Shikfa, Mohamed Waiel},
  title   = {Modular Multi-UAV Systems: a simulator for in-flight assembly of caged drones},
  year    = {2026},
  version = {2.1.0},
  url     = {https://github.com/Mohamed-Waiel-Shikfa/Modular_Multi_UAV_Systems}
}
```

[CITATION.cff](CITATION.cff) holds the same for reference managers.

## Licence and credits

MIT, see [LICENSE](LICENSE). The Crazyflie parameters, the fitted air model and the stock controller come from [gym-pybullet-drones](https://github.com/learnsyslab/gym-pybullet-drones) (Panerati et al., IROS 2021; MIT). The Crazyflie meshes come from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) (MIT, in `modular_uav/assets/cf2`). The works this project builds on are in [docs/references.md](docs/references.md).
