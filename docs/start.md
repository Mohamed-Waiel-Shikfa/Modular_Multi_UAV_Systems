# Start

Video: [First steps](https://youtu.be/9e57DwwuIIs) (1:55)

## Install

You need conda and git, on Linux. Everything runs on a laptop processor; no graphics card is needed.

```bash
git clone https://github.com/Mohamed-Waiel-Shikfa/Modular_Multi_UAV_Systems modular-uav
cd modular-uav
conda create -n drones python=3.12
conda activate drones
pip install -r requirements.txt
```

`requirements.txt` pins the versions the results were made with, including the physics engines MuJoCo and PyBullet. `pip` may compile PyBullet, which takes a few minutes and needs a C++ compiler. If that fails, delete its line: MuJoCo flies everything alone, and reports list PyBullet as "not run". The third engine, Isaac Sim, has an environment of its own and usually runs on a cluster ([cluster.md](cluster.md)). Every command on these pages runs from the top folder of the repository with the `drones` environment active.

macOS and Windows are untested. Studies of many flights read how much memory is free in a way that only Linux has.

Check the install, which takes about two minutes:

```bash
python -m pytest -n 4
```

## First run

```bash
python simulate.py --scenario scenarios/box/pair.yaml
```

Two box-caged drones take off, dock at 1 m, hover, and land. The first run after installing compiles the physics, which can take a minute. After that, this flight takes a few seconds.

## What you see

The terminal prints, in order:

1. The module map: which module has which index, seen from above (+x right, +y up).
2. What the modules weigh and how much they can lift, and the models of air and structure in use.
3. A timeline, one line every 0.5 s of simulated time: the phase (`HOVER`, `LAND`, ...), the position of the structure in metres and its tilt in degrees. Events such as `SNAP` (the modules docked) get their own line. A flight that has clearly failed prints `GAVE UP` with [the reason](dev/dock.md#when-a-flight-is-given-up), flies home, and ends with `STOPPED` if it does not get there.
4. Where the replay was saved, with the command that opens it.
5. The self-checks, each `[PASS]` or `[FAIL]`. Video: [Self-checks](https://youtu.be/jGhPigFO9ZE) (1:29)

The command exits with 0 only if every check passes.

## Watch it

Live, in the engine's own window (runs in real time):

```bash
python simulate.py --scenario scenarios/box/pair.yaml --gui
```

The window shows the cages, the rotors' wake as smoke, and the forces as arrows. `--plume` picks what is drawn. The engine's own control panels are hidden: Tab and Shift+Tab show them in MuJoCo, G in PyBullet.

Afterwards, in the browser, with every recorded quantity and plots:

```bash
python simulate.py --task replay
```

Open `http://127.0.0.1:8765/`. Press Ctrl-C in the terminal to stop the server. [results.md](results.md#the-pages) explains the pages, which can also [compose and fly a run](results.md#fly).

## Help on the command line

```bash
python simulate.py -h              # how to run, the essential settings and the groups
python simulate.py --help mission  # every setting of one group
python simulate.py --help downwash # every setting whose name or text mentions "downwash"
```

Next: [scenarios.md](scenarios.md).
