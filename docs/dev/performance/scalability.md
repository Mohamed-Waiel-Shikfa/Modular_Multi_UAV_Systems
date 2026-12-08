# Scaling and the second centralised optimisation round

Start with the [unified annotated report](../../../reports/performance/index.html). Both
historical studies are together under `reports/performance/studies/`; the old `results/`
locations remain aliases. This page describes the scaling implementation and protocol.

Run `python simulate.py --scenario scenarios/studies/scalability.yaml` in the `drones`
environment for a new experiment under `reports/performance/runs/scalability-centralised/`.
Rebuild the report from preserved measurements with
`python simulate.py --scenario scenarios/studies/report.yaml`.

## The three centralised paths

- `physics_implementation: regular`: original scalar regularised downwash and per-call coefficient save/restore.
- `optimised`: cached immutable source tables, receiver/source array computation, vector RPM clipping, and one coefficient activation per heterogeneous module per physics tick, restored after stepping.
- `optimised_threads`: the same calculation with a persistent `physics_workers` pool over disjoint receiver rows. Only pure NumPy math runs in workers. Native engine access and centralised wrench control stay on the owner thread.

Force laws, source ordering in each sum, previous-tick rotor speeds, timesteps,
contact geometry, solver settings and controller gains are retained. The regular path
remains selectable. Tests compare threaded and serial force outputs, and replay both
backends with heterogeneous Froude scales while checking coefficient restoration.
[NumPy's thread-safety guidance](https://numpy.org/doc/stable/reference/thread_safety.html)
explains the GIL behaviour used here; workers do not mutate shared state.

## Protocol and what is compared

Counts are 9, 25, 64, 144 and 256 in square box-caged assemblies, on both backends.
The scaling trials begin **already welded at exact slots**, two metres above the ground.
They measure post-dock flight control, not assembly planning or docking success. A 10 cm
horizontal step starts after 24 untimed hover ticks and one untimed tick in the selected
physics path. The hover warm-up uses the equivalent optimised force law for all cases,
and starts each actual controller/executor. MPI startup is recorded in setup time.

Each timing case gets three fresh-process repetitions of 48 actual closed-loop physics
steps at 240 Hz, in seeded interleaved order. The simulation state evolves normally.
This fixed 0.2 simulated-second window makes the scalar O(N²) cases at 256 modules
tractable. Compute time and per-tick distributions cover control/supervision and physics;
window wall time also includes accuracy observations at 48 Hz. Setup time is separate.
Short-window error measures describe that transient, not steady-state flight accuracy.

Nine variants include all three centralised paths; distributed and decentralised control
with MPI under regular and optimised physics; and optimised local control with serial
execution. This permits comparisons with the **same physics implementation**, avoiding
calling a physics speedup a control-architecture crossover. A faster but failed rigidity
or tracking test is retained and flagged, not treated as a usable flight improvement.

Separate eight-second step responses test centralised optimised and threaded physics,
and distributed/decentralised optimised serial control at every size. The regular path
is measured directly in the short windows; the long responses do not silently stand in
for direct long regular-physics measurements. The three centralised paths also repeat
the original full nine-module circle mission, three times each per backend.

The kernel-only sweep reaches 2048 modules and compares the previous vectorised routine
from `54baead` with the new cached serial and threaded routines on identical inputs.
Kernel crossover points are distinct from complete coupled-simulator crossover points.

Profiles (deterministic call costs and sampled HTML/Speedscope charts) are separate
96-tick, 64-module trials. They are excluded from performance summaries. No profiler runs
in the timing repetitions. Additional cached/threaded profiles at 256 modules use the
48-tick timing horizon, also in separate processes. BLAS/OMP inner threading is limited
to one thread throughout.

This Python build records worker events in a main cProfile instance and produces
inconsistent threaded cumulative totals. Threaded deterministic attempts are excluded.
Additional py-spy runs sample separate thread stacks and native frames at 250 Hz, with
idle/wait stacks included. SVG flame graphs, Speedscope timelines and per-thread sampled
stack tables cover each complete worker process, including imports/setup/shutdown.
These are sampled wall times, not CPU time; cross-thread totals are not elapsed time.
The single-threaded cProfile costs and owner-thread pyinstrument charts remain valid.

The report includes medians and repetition ranges, per-tick p50/p95/p99/max, setup and
window wall time, compute components, trajectory RMSE/final/max error, slot rigidity,
clearance, CPU time and separate parent memory probes. The raw timing `ru_maxrss`
inherits a launcher high-water floor on this system. The plotted memory measurements
instead read each fresh worker's `/proc/self/status` `VmHWM` after setup, 24 warm-up
ticks, one selected-path warm-up tick and one step-response tick. This short allocation
protocol does not measure the peak of an entire long flight. MPI workers are excluded
from parent CPU/RSS.
No timing is discarded for a failed validity check. Crossover evidence is restricted to
tested counts; non-overlapping repetition ranges are identified without claiming a
confidence interval from three samples.

Large assemblies can violate the current weld/solver rigidity tolerance. Those failures
are part of the result. Solver stiffness is not retuned in a performance comparison.
Upstream repositories remain unchanged. Every completed trial is resumable only when
its full specification and the measured source hash match.

## Results of the extended study

The [extended report](../../../results/scalability-centralised/REPORT.md),
[figure overview](../../../results/scalability-centralised/index.html), and separate
[64-module](../../../results/scalability-centralised/profiles/index.html) and
[256-module](../../../results/scalability-centralised/profiles-largest/index.html) and
[native/per-thread profiling atlases](../../../results/scalability-centralised/profiles-native/index.html)
contain the measurements, raw evidence and validity checks.

No compute crossover to distributed or decentralised control was observed through 256
modules when physics implementations were matched. At 64 modules, cached serial
centralised physics takes 6.52 ms/tick versus 73.99 regular in PyBullet, and 8.05 versus
75.90 in MuJoCo. Four-thread medians improve slightly at 256, but overlap the serial
repetition ranges. Small complete circle missions are slower with threads. The pure
downwash kernel has a different crossover, between the tested 144 and 256 modules.

Flight validity changes that recommendation at large counts. In eight-second PyBullet
step responses, centralised passes through 64 modules, fails rigidity at 144, and also
loses clearance and tracking at 256; both local controllers pass at 144 and 256. In
MuJoCo, centralised passes at 9 and 25, and fails at 64 and above. Local control retains
rigidity at 64 but fails the final-error test; no tested controller passes all long-run
checks at 144 or 256. Passing counts are not assumed to form a monotone envelope.

Regular and optimised centralised traces agree to floating-point precision in the short
windows at every count, including the cases already violating rigidity. The eight-second
centralised serial and threaded traces also agree. This separates pre-existing large-
assembly control/constraint limits from the computational optimisation. No accuracy
claim for unmeasured long regular runs is inferred from that equivalence.
