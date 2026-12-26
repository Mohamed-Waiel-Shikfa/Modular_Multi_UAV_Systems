# Reproduce the results

Every result comes from one command, fixed seeds (`seed: 0` unless stated) and the pinned versions in `requirements.txt`. One is older than this version: the ranking of the effects in [the report on realism](dev/realism/README.md#ablation) is from a private version of the simulator, before 1.0.0. Its command below makes the ranking anew. Times are for a laptop with 16 threads and no graphics card, or for 16 cores of a cluster where it says so.

| Result | Command | Time | Output |
|---|---|---|---|
| Two modules dock, hover and land | `python simulate.py --scenario scenarios/box/pair.yaml` | 6 s | `results/runs/` |
| A 3 × 3 grid survives module failures | `python simulate.py --scenario scenarios/box/3x3.yaml --failure true` | 16 s | `results/runs/` |
| Every scenario under ideal physics | `python simulate.py --scenario scenarios/realism/gate.yaml --realism ideal` | 6 min | `results/gate-ideal/gate.md` |
| Every scenario under full realism, with three seeds | `python simulate.py --scenario scenarios/realism/gate.yaml` | 30 min on a cluster | `results/gate-full/gate.md` |
| The same with the jets between modules off | `python simulate.py --scenario scenarios/realism/gate.yaml --aero_effects -jets --output_folder results/gate-jets-off` | 30 min on a cluster | `results/gate-jets-off/gate.md` |
| Each model against published measurements | `python simulate.py --scenario scenarios/realism/scorecard.yaml` | 5 min | `results/scorecard-full/scorecard.md` |
| How far the simulator drifts from recorded flights | `python simulate.py --scenario scenarios/realism/real_flights.yaml` | 6 min | `results/real_flights-full/real_flights.md` |
| Which effect changes a flight the most | `python simulate.py --scenario scenarios/realism/ablation.yaml` | 2 h on a cluster | `results/ablation-full/ablation.md` |
| Docking without motion capture | `python simulate.py --scenario scenarios/box/pair.yaml --circle true --positioning none` | under 1 min | fails, as intended |
| Failure cases and their controls | the files in `scenarios/showcase/` | under 1 min each | `results/runs/` |

A study that would take more than ten minutes stops before its first flight and says so. Add `--cluster true` to send it to a cluster ([cluster.md](cluster.md)), or raise `--ensemble_limit` to fly it here.

A gate exits with an error when any flight fails, and under `realism: full` some do.

## Results

The last accepted results are one file, [`docs/dev/realism/accepted.json`](dev/realism/accepted.json), and the figures of the README are drawn from it. These are its counts, flown with version 2.0.0. Every structure flies three missions (plain, circle, failure) on three engines: 9 flights with ideal physics, and 27 with full realism, where each is repeated with three seeds.

| Structures | Ideal | Full realism |
|---|---|---|
| Box: `pair`, `3x3`, `rows`, `brushless` | 36/36 | 108/108 |
| Box: `diamond`, cages docked half a face apart | 9/9 | 27/27 |
| Tetrahedron: `4`, `10`, `recursive` | 27/27 | 81/81 |
| Triangle: `edge3`, `edge6`, `face4`, `face6` | 36/36 | 108/108 |
| Hexagon: `pair`, `7` | 18/18 | 45/54 |
| Dodecahedron: `quad`, `hexa`, `hexa6dof`, `tetraquad` | 36/36 | 99/108 |
| Dodecahedron stacks: `tetradeca`, `tetrahexadeca` | 18/18 | 0/54 |
| Tilings: `snub` | 9/9 | 27/27 |
| Tilings: `elongated` | 9/9 | 27/27 |
| Tilings: `octagons`, `kagome`, `rhombitri`, `dodecagons` | 36/36 | 0/108 |
| Single module: `hover/` | 9/9 | 27/27 |
| Several structures at once: `world/` | 6/6 | 0/18, they contain failing structures |
| **Total** | **249/249** | **549/747** |

The three engines agree on every one of these flights.

Where only some flights pass, it depends on the seed, and three seeds say little about how often. So these structures were flown 256 times each on a graphics card (`--task batch`, version 2.0.0):

| Structure | Pass, of 256 | The true share lies between |
|---|---|---|
| `box/3x3` | 256 | 98.5 and 100 % |
| `box/diamond` | 256 | 98.5 and 100 % |
| `tiling/snub` | 256 | 98.5 and 100 % |
| `tetra/recursive` | 249 | 94.5 and 98.7 % |
| `hex/7` | 234 | 87.3 and 94.3 % |
| `dodeca/tetraquad` | 171 | 60.8 and 72.3 % |

## What to expect on another machine

MuJoCo repeats a trajectory to rounding error, and so does Isaac Sim on the machine it was tested on. PyBullet's contact and joint solver amplifies rounding error, so positions can differ by a millimetre or two. `tests/test_ideal_regression.py` checks each engine that is installed.

The mid-year report of Fall 2026 used version 1.1.1 (tag `v1.1.1`). Version 2.0.0 has other models and flies differently; the [changelog](../CHANGELOG.md) says what changed.
