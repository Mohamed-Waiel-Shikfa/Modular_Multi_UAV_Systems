# Experiments

Some scenario files do not fly one mission. They run many simulations in parallel and write a report. You start them the same way, with `--scenario`.

They use every CPU core they can without running out of memory. To leave cores free, cap the number of parallel runs with `--ensemble_workers 4`.

## Realism checks

Three questions, three files in `scenarios/realism/`.

### Gate: does every scenario still fly?

```bash
python simulate.py --scenario scenarios/realism/gate.yaml
```

Runs every layout file three times (plain, `--circle true`, `--failure true`: 25 layouts x 3 = 75 runs per simulator), plus the two `world/` files and the three `hover/` files: 80 scenarios, 160 runs. On a 16-thread laptop it takes about half an hour. It writes `gate.md` (a pass table), `gate.json` and `cpu.json` into `results/realism/gate/`, and one log per run under `runs/`. It exits 0 only if every run passes. Under `realism: full`, 20 scenarios still fail on each simulator ([realism.md](realism.md) lists them).

A smaller gate:

```bash
python simulate.py --scenario scenarios/realism/gate.yaml --gate_backends mujoco
python simulate.py --scenario scenarios/realism/gate.yaml --gate_scenarios "scenarios/tetra/**/*.yaml"
```

### Scorecard: does each part match the real drone?

```bash
python simulate.py --scenario scenarios/realism/scorecard.yaml
python simulate.py --scenario scenarios/realism/scorecard.yaml --scorecard_only motor_step tracking_rmse
```

Each entry reproduces a published Crazyflie measurement in simulation (motor step, battery sag, IMU noise, two drones stacked, ground effect, drag, tracking error, ...) and checks it against the published band. Each entry is also rerun with all noise off, to separate physics from noise. Output in `results/realism/scorecard/`: `scorecard.md`, `scorecard.json`, `scorecard.png` and one figure per entry.

### Ablation: which effect matters most?

```bash
python simulate.py --scenario scenarios/realism/ablation.yaml
python simulate.py --scenario scenarios/realism/ablation.yaml --ablation_seeds 3   # quicker
```

Turns each realism effect off one at a time from `full`, and on one at a time from a full run with every effect off, over 8 seeds and 5 scenarios, then ranks the effects by how much they change the flight. It also measures how much of the change comes from noise alone. The full study is 2,285 simulations (several hours on all cores). Output in `results/realism/ablation/`: `ablation.md` (the ranked table), `ablation.json`, figures and `cpu.json`.

### Passing fields through

Any other field you set is passed on to every run inside. For example, the gate under the old simulator:

```bash
python simulate.py --scenario scenarios/realism/gate.yaml --realism ideal --output_folder results/realism/gate-ideal
```

### Single-effect files

The other files in `scenarios/realism/` (`stacked_pair`, `offset_pair`, `ground_sweep`, `motor_step`, `imu_static`, `battery_hover`, `hover_jitter`) reproduce single bench experiments (most of them also behind a scorecard entry, which calls the bench directly rather than these files). Run alone, each sets up the bare modules of that experiment. The comment at the top of each file says what it reproduces.

## Studies

In `scenarios/studies/`. These are controller and compute-time studies. They write under `reports/performance/` (new runs in its `runs/` folder, so earlier studies are kept).

| File | What it does |
|---|---|
| `benchmark.yaml` | Compares the centralised controller with distributed and decentralised module controllers, on both simulators. Needs one git checkout per controller variant and the optional packages in `requirements.txt` (mpi4py, pyinstrument); without the checkouts it stops and prints how to create them |
| `scalability.yaml` | Measures run time and accuracy of already-docked box assemblies from 9 to 256 modules, on both simulators. The MPI variants need the optional mpi4py |
| `report.yaml` | Rebuilds the performance report in `reports/performance/` from existing results; runs no simulation |

```bash
python simulate.py --scenario scenarios/studies/scalability.yaml
python simulate.py --scenario scenarios/studies/report.yaml
```

## Experimental physics

`scenarios/physics/` holds the opt-in elastic cages and local flow simulation. They are slow and not validated against real data. Each file's comment says what it shows.

```bash
python simulate.py --scenario scenarios/physics/elastic-hover.yaml --gui
```
