# Start

## Install

You need conda and git. Everything runs on a laptop CPU; no GPU is needed.

```bash
git clone --recurse-submodules <repo-url> codebase
cd codebase
conda create -n drones python=3.12
conda activate drones
pip install -r requirements.txt
```

If you cloned without `--recurse-submodules`, fetch the two simulators first:

```bash
git submodule update --init
```

`requirements.txt` installs both simulators (PyBullet and MuJoCo) from the submodules, plus numpy, scipy, matplotlib, pyyaml, pytest and numba. Every command on these pages runs from the repo root with the `drones` env active.

Check the install:

```bash
python -m pytest
```

## First run

```bash
python simulate.py --scenario scenarios/box/pair.yaml
```

Two box-caged drones take off, dock at 1 m, hover, and land. It takes about a minute on a laptop CPU.

## What you see

The terminal prints, in order:

1. The module map: which module has which index, seen from above (+x right, +y up).
2. The aerodynamic and structural models in use.
3. A timeline, one line every 0.5 s of simulated time: the phase (`HOVER`, `LAND`, ...), the assembly position in metres and its tilt in degrees. Events such as `SNAP` (the modules docked) get their own line.
4. Where the replay was saved, with the command that opens it.
5. The self-checks, each `[PASS]` or `[FAIL]`.

The command exits 0 only if every check passes.

## Watch it

Live, in the simulator's own window (runs in real time):

```bash
python simulate.py --scenario scenarios/box/pair.yaml --gui
```

Afterwards, in the browser, with every recorded quantity and plots:

```bash
python simulate.py --task replay --replay_dir results
```

Open `http://127.0.0.1:8765/`. Press Ctrl-C in the terminal to stop the server. [results.md](results.md) explains the viewer.

The same server can also compose and launch a run from the browser: see [the Simulate page](results.md#compose-and-run-a-scenario-the-simulate-page).

## Help on the command line

```bash
python simulate.py -h              # common flags and the list of every field by group
python simulate.py --help all      # every field with its default and explanation
python simulate.py --help downwash # every field whose name or text mentions "downwash"
```

Next: [scenarios.md](scenarios.md).
