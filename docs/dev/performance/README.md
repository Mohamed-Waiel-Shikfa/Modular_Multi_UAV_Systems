# Performance: start here

This folder holds the controller and physics performance studies. It replaces the old top-level `REPORTS.md`.

| File | What it covers |
|---|---|
| [performance.md](performance.md) | Module PID experiments: controller alternatives (`centralised`, `distributed`, `decentralised`), exact physics batching, runtime and accuracy measurement, flame charts, results of 2026-11-21 |
| [scalability.md](scalability.md) | The extended module-count study (9–256 modules), cached downwash and scaling, true NumPy row threading, the second centralised optimisation round |
| [physics-optimization.json](physics-optimization.json) | Raw data of the sustained 10-module elastic/CFD benchmark ([../physics.md](../physics.md), "Sustained 10-module results") |
| [physics-throughput.json](physics-throughput.json) | Raw data of the pre-acceleration CPU baseline ([../physics.md](../physics.md), "Pre-acceleration CPU baseline") |

## The unified report

[Open the unified performance report](../../../reports/performance/index.html) or
[read the Markdown version](../../../reports/performance/REPORT.md).

Everything is in `reports/performance/` (at the repo root, git-ignored, so it exists only where the report was
built): annotated figures, test scripts and protocols, fixed and swept parameters, controller/YAML/CLI audit,
original studies, profiling, raw data, source snapshots and archives. Every figure explains its test, scripts,
fixed/swept parameters, reading direction and conclusion. The complete portable package is
[`reports/performance.zip`](../../../reports/performance.zip).

Rebuild from existing measurements, without running experiments:

```bash
python simulate.py --scenario scenarios/studies/report.yaml
```

The old `results/` locations are compatibility aliases. New experiments go under
`reports/performance/runs/` and do not overwrite the historical studies.

## Running the studies

Algorithm selection is declarative: `controller`, `controller_executor`, `controller_workers`,
`physics_implementation` and `physics_workers` are YAML keys and CLI flags.
The controller selectors fly any scenario, e.g. `python simulate.py --scenario scenarios/box/3x3.yaml --circle true --controller decentralised`; [showcase/box3x3-decentralised.yaml](../../../scenarios/showcase/box3x3-decentralised.yaml) records that run, which fails the circle tracking check.
[benchmark.yaml](../../../scenarios/studies/benchmark.yaml) and
[scalability.yaml](../../../scenarios/studies/scalability.yaml) declare the sweeps; reruns write under
`reports/performance/runs/`, separately from the preserved studies.

```bash
python simulate.py --scenario scenarios/studies/benchmark.yaml     # controller comparison
python simulate.py --scenario scenarios/studies/scalability.yaml   # 9-256 modules
```

The benchmark needs the optional dependencies listed under "Optional" in `requirements.txt` (mpi4py,
pyinstrument).
