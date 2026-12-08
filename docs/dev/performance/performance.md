# Module PID experiments and performance measurement

Start with the [unified annotated report](../../../reports/performance/index.html) for both
studies, methods, fixed/swept parameters and a reading guide for every figure. This page
is the implementation guide for the first study, whose evidence is preserved under
`reports/performance/studies/controller-benchmark/`.

This page records the first study at its frozen source revisions. The second optimisation
round and the larger module-count experiments are documented in [scalability.md](scalability.md).

The unchanged control sample is commit `d4fa8a2`, available as branch
`benchmarks/centralised-regular`. Four experiment branches select different defaults:

| Branch | Controller after docking | Physics implementation |
|---|---|---|
| `experiments/distributed` | Module PID + docking-neighbour error exchange | Regular |
| `experiments/decentralised` | Module PID, own feedback and assigned trajectory only | Regular |
| `experiments/distributed-optimised` | Module PID + docking-neighbour error exchange | Optimised |
| `experiments/decentralised-optimised` | Module PID, own feedback and assigned trajectory only | Optimised |

`experiments/controller-benchmarks` contains the shared implementation, tests and benchmark
runner; its ordinary flight defaults remain centralised/regular/serial. Each experiment
branch includes the same implementation so any factor can be changed with a field.
Nothing is pushed. The original `master` and simulator submodules are unchanged.

## Control and information

All modes use the existing geometric SE(3) controller with PID position feedback.
The two local modes keep the **same controller objects, gains and integrals** used during
approach. Each computes commands for its own four rotors; no assembly wrench allocation
is used after docking. A module observes its own position, velocity, attitude and body
rates, and receives its assigned world position/velocity/acceleration trajectory and heading.
Velocity and attitude feedback are needed to stabilise a quadrotor even in the no-message mode.

The distributed controller exchanges position and velocity **tracking errors** with its
immediate docking neighbours. Its extra acceleration is
`sum_j [coordination_kp (e_j-e_i) + coordination_kd (ev_j-ev_i)] / maximum_graph_degree`.
Edge contributions are equal and opposite. This uses a known docking graph, no leader,
assembly CoM, other module integrals or global rotor allocation. Errors are sent once per
control tick from a common pre-step snapshot. Communication is ideal and instantaneous;
network delays and packet losses are not modelled.

The decentralised control function receives only its own state and assigned trajectory;
it has no neighbour exchange. Preflight assignment, L0 snap/weld and mission phase
supervision remain shared simulation infrastructure. Recovery retains the preassigned
hold point for both local modes: it does not broadcast a new CoM-derived recovery target.
This is decentralised **flight control**, not decentralised task planning or docking detection.
The rigid welds still couple the modules mechanically. Local modes currently reject tilted
rotor configurations (`tilt: alternate`); upright modules with different headings are supported.

Local gains deliberately are not retuned per experiment. Controller choice therefore also
changes the effective assembly dynamics; the benchmark tests the requested retained-PID
approach rather than claiming equal closed-loop bandwidth. The original centralised mode
still transfers the learnt approach integral to its assembly loop as before.

## Physics

`physics_implementation: optimised` batches the existing regularised downwash formula,
including Froude-scaled sources and receivers, previous-tick rotor speed, the 10 m lateral
model boundary, thrust cap, height ramp and minimum width. It also skips coefficient
save/restore around upstream force calls when every scale is one. Mixed scales keep their
original coefficient handling. The original downwash option still calls upstream.

There is no timestep increase, solver reduction, contact simplification, force cutoff or
change to the fitted aero models. The optimisation changes floating-point summation order.
Tests compare the batch against the scalar formula for mixed modules and replay identical
rotor commands through both physics paths in both engines, at scales 1 and 1.4.
These tests check equivalence to the existing simulation, not physical ground truth.
Upstream repositories and PyBullet/MuJoCo libraries are not edited.

## Execution

`controller_executor: serial | threads | mpi` applies to independent per-module PID calls
in approach and (for local modes) after docking. Physics stays in its owning process.
A persistent executor batches contiguous modules per worker, returns each updated integral,
and finishes all commands before stepping physics. Workers never access simulator objects.

MPI uses `mpi4py.futures.MPIPoolExecutor`, requires an MPI runtime and
`pip install mpi4py`. For standalone flights:

```bash
python simulate.py --scenario scenarios/box/3x3.yaml --circle true \
  --controller distributed --controller_executor mpi --controller_workers 4
python simulate.py --scenario scenarios/tetra/4.yaml \
  --controller decentralised --physics_implementation optimised
```

Threads and MPI are both measured against serial execution on 4, 9, 25 and 64 module
PID workloads. The runner selects the faster *parallel* method at nine modules for all
four experiment variants. Serial remains available: small computations can be slower
when dispatched to workers. MPI avoids Python's GIL, but incurs serialization and process
communication. See [Python executor docs](https://docs.python.org/3/library/concurrent.futures.html)
and [mpi4py worker docs](https://mpi4py.readthedocs.io/en/stable/mpi4py.futures.html).

## Reproduce and inspect

From the codebase checkout, in the `drones` environment:

```bash
pip install mpi4py pyinstrument py-spy
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 \
  python simulate.py --scenario scenarios/studies/benchmark.yaml
```

The supplied worktrees are siblings under `../controller-worktrees/`, named after the
variants (without the branch prefix), including the frozen control sample. The runner uses
those checkouts and records their commit IDs. Without experiment worktrees it falls back
to explicit settings in its own checkout. Set `benchmark_baseline` to another unchanged
checkout if needed, or to `''` for a current-code centralised/regular ablation.

Each case has one excluded full-flight warm-up, then three timed repetitions in a seeded,
interleaved order, with trials run sequentially. No GUI, recording, live plots or disk flight
logging runs inside the timed loop; identical 48 Hz in-memory traces are collected for all
variants. Eager driver imports are outside `wall_s`; lazy backend/executor imports, model
construction, loop, checks and teardown are inside. Timing hooks measure physics-wrapper and mission/controller work separately.
`step_ms` is their sum divided by actual physics steps; speedups use medians of this metric,
so shorter or failed flights do not automatically appear faster. Wall time and simulated
length are also recorded. Setup and teardown of MPI workers is included in wall time.

Accuracy is Euclidean trajectory RMSE over post-dock flight phases, excluding approach,
landing and motors-off; circle maximum error, slot rigidity, tilt, phase logs and every
existing self-check are retained. No failed runs are discarded. Use the pass counts as
well as error values when assessing a variant. The default cases exercise nine-module
circle tracking and a four-module stacked structure with nonzero downwash on both engines.
These are representative experiments, not exhaustive validation of every cage or mission.

Outputs: `manifest.json` (machine, versions, commits and scenario hashes), `executors.json`,
`results.json`, `results.csv`, raw per-trial logs and NPZ traces, `REPORT.md`, and three PNG/SVG
figures (`comparison`, `execution`, `trajectories`). No profiler runs inside timing trials.

## Flame charts, call costs and tail latency

Install `pip install pyinstrument py-spy` before running the benchmark with its
default `benchmark_profiles: true`. After timing, one separate full-flight cProfile pass
and one 1 ms pyinstrument sampling pass run per variant and backend on the first scenario.
These instrumented runs never enter the runtime summary. Their observed overhead relative
to the unprofiled median is reported in the HTML profiling atlas.

`profiles/index.html` links interactive sampled flame charts (including chronological
stacks), Speedscope recordings, cProfile `.pstats` files, inclusive/exclusive call costs,
call counts and caller/callee edges as CSV/text. The HTML views are standalone. MPI workers
also collect cProfile costs inside PID batches and aggregate them separately, so parent
process waiting is not mistaken for worker computation. Worker cumulative time across
processes must not be added to elapsed wall time. Native solver work appears under its
Python binding; these recordings do not resolve native C/C++ stacks. `py-spy` is supplied
as an optional tool for further external native/process-tree investigations.

Every unprofiled flight stores per-tick mission, physics and combined latency arrays.
The report adds ECDF plots, p50/p95/p99/max and the fraction of ticks exceeding the 240 Hz
compute budget. These describe the measured samples, not hard real-time guarantees.
`parent_cpu_s` and `parent_peak_rss_mib` measure only the owning process (including its
threads), exclude MPI worker resources, and are explicitly labelled in the raw CSV.

`benchmark_ablations: true` adds a separate follow-up on the circle scenario: serial
centralised/regular (the original checkout again), centralised/optimised,
distributed/optimised and decentralised/optimised. Each has an excluded warm-up and
`benchmark_repeats` timed flights. These isolate the physics change and compare serial
local execution against the primary MPI results; their data live in `ablations/`.

Profiler interpretation references: [cProfile and pstats](https://docs.python.org/3.12/library/profile.html)
and [pyinstrument renderers](https://github.com/joerick/pyinstrument/blob/main/docs/guide.md).

The integration timestep remains fixed even when computation exceeds the 240 Hz wall-clock
budget: the simulation slows down, then advances with the completed commands. Consequently
tracking results assume synchronous state snapshots and ideal communication. The latency
plots measure computation throughput; they do not simulate delayed hardware feedback.

The default full suite comprises 80 primary full-flight trials (20 warm-ups and 60 timed),
20 separate profiling flights, and 32 follow-up flights (8 warm-ups and 24 timed).
To shorten a later run, set `benchmark_repeats`, `benchmark_backends`,
`benchmark_profiles: false` and/or `benchmark_ablations: false` as appropriate.

Latency plots exclude each flight's first tick to make the steady-state distributions
readable. `latency.csv` retains the all-tick p50/p95/p99/max and adds
`first_tick_median_ms`, `steady_p50_ms`, `steady_p95_ms`, `steady_p99_ms`,
`steady_max_ms` and `steady_deadline_miss_fraction`. MPI pool startup is lazy and
occurs during the first PID call; it remains included in total runtime and mean tick cost.

## Measured results: 2026-11-21

The main result is that exact physics batching provides the clearest immediate speed improvement. In the fresh serial follow-up, keeping centralised control reduced median runtime from **21.49 to 11.01 s (PyBullet)** and **22.73 to 12.26 s (MuJoCo)**, with unchanged reported trajectory RMSE. The distributed and decentralised optimised variants with serial execution improved runtime by roughly **6–9%** against those fresh controls.

The four requested MPI variants all flew successfully, but were slower than the original controller at four and nine modules. MPI was the faster parallel method at nine modules and beat serial in the 25/64-module PID microbenchmarks; this does not establish a full-flight speedup at those larger sizes. The local circle-scenario RMSE was about 3.04–3.16 cm, compared with 2.27–2.40 cm for the original controller.

Validation: **84/84 timed flights passed**, plus all 20 profiling flights, four module-failure recovery smoke tests, and **208 pytest tests**. Physics equivalence tests cover both simulators, scales 1 and 1.4, and mixed-scale force calculations. Local controller modes require upright rotor axes; docking supervision and ideal synchronous communication are retained.

The report contains the full per-case results, [interactive profiling atlas](../../../results/controller-benchmark/profiles/index.html), latency/startup distributions, parent CPU/RSS plots, caller/callee tables, 32 MPI worker compute profiles, and all raw logs and traces. PNG and SVG versions of every figure are provided.

Full results: [REPORT.md](../../../results/controller-benchmark/REPORT.md).

For the fastest tested configuration, use `--controller centralised --physics_implementation optimised --controller_executor serial`. For retained module PIDs at the tested small sizes, choose either local controller with `--physics_implementation optimised --controller_executor serial`.
