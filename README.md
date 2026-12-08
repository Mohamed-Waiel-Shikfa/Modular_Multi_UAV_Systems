# Task-Oriented Modular Multi-UAV Systems

Software for a senior thesis at the School of Computer Science, Carnegie Mellon University in Qatar, by Mohamed Waiel Shikfa. Small caged drones (Crazyflie modules) take off, dock to each other in the air into a structure, and fly it as one vehicle: hover, survive module failures, fly a circle, land. Everything runs through one script, `simulate.py`, driven by scenario files, on two simulators: [gym-pybullet-drones](https://github.com/learnsyslab/gym-pybullet-drones) (PyBullet) and [MuJoCo-drones-gym](https://github.com/tau-intelligence/MuJoCo-drones-gym) (MuJoCo), kept unmodified as git submodules.

## Install

```bash
git clone --recurse-submodules <repo-url> codebase
cd codebase
conda create -n drones python=3.12
conda activate drones
pip install -r requirements.txt     # both simulators (editable) + numpy, scipy, matplotlib, pyyaml, pytest, numba
python -m pytest                    # check the install
```

Cloned without submodules? Run `git submodule update --init` before `pip install`.

## Run the web interface

Every command below runs in the `drones` env (`conda activate drones` first).

```bash
python simulate.py --task replay --replay_dir results     # then open http://127.0.0.1:8765/
```

The replay server browses every recorded run. Its Simulate page composes a scenario with a live preview and runs it ([docs/results.md](docs/results.md#compose-and-run-a-scenario-the-simulate-page)).

## Run on the CLI

```bash
python simulate.py --scenario scenarios/box/pair.yaml               # 2 modules dock, hover, land
python simulate.py --scenario scenarios/box/3x3.yaml --failure true --sim mujoco --gui
python simulate.py --help all                                            # every setting; --help WORD searches
```

Each run prints PASS/FAIL self-checks and exits 0 only if all of them pass. Any setting in a scenario file can be changed with a flag of the same name: `size: 4` in a file is `--size 4` on the command line.

## Where next

- [docs/](docs/README.md): for users. Install and first run, choosing scenarios, what realism means, reading results, running the experiments.
- [docs/videos.md](docs/videos.md): short 1440p explainer videos in watch order.
- [docs/dev/](docs/dev/README.md): for developers. Architecture, docking, simulator internals, the realism models, performance studies, history.
- [docs/fields.html](docs/fields.html): every setting, searchable (open in a browser).
- `CHANGELOG.md`: what changed and when.

## Licence

MIT. See `LICENSE`. The simulators are separate projects under their own terms.
