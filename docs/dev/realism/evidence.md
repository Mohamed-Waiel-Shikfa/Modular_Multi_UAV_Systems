# How the studies work: ensembles, metrics, scorecard, ablation, gate

[experiments.md](../../experiments.md) says what each study answers and how to start it. This page says how they are built and measured. They run flights only through `simulate.py`. Their settings are in the group `experiments` (`python simulate.py --help experiments`). Any other setting given to a study is passed on to every flight inside (`ensemble.forwarded`), except the ones that control a single run, such as `task`, `sim`, `output_folder` and `gui`.

## Many flights in parallel (`evidence/ensemble.py`)

`run_many(specs, workers)` runs one `simulate.py` process per flight, each limited to one thread, so N flights use N hardware threads. The parent compiles the physics once, if it changed, and then drives the children from one loop.

- **How many at once** = min(hardware threads, floor((free memory − `ensemble_mem_reserve_mb`) / peak memory of a flight), `ensemble_workers`). The peak is `ensemble_peak_rss_mb`, or is measured on the first flight, which runs alone as a probe. Before every launch the parent reads the free memory again and subtracts what the running flights will still ask for, so a study does not push the machine into swap, even when other programs grow.
- **For every flight:** exit code, time, peak memory, the PASS and FAIL lines, the logs and `summary.json`. Flights over `ensemble_timeout` are stopped and count as failed.
- **`cpu.json`:** how busy each processor core was, from `/proc/stat` every 0.5 s: the mean over the whole time and the course of it, the number of workers, and the sum of the flight times. It shows whether a study used the machine.

## Summary of a flight (`utils/run_summary.py`)

`summary.json` holds the task, the scenario, the engine, the seed that was drawn, the exit code, the time in seconds, the checks, and for every mission the values of its phases (snap, hover and slot error, failure, recovery, circle, landing) and when each phase began and ended. It also has the settings, `sim.diagnostics`, and what produced the run ([results.md](../../results.md#does-a-saved-result-still-hold)). With several engines each writes its own `summary.<engine>.json`.

## Metrics (`evidence/flight_metrics.py`)

They are computed from the flight log of the true state (`save_log`, at 240 Hz) and the summary. In `task: hover` they look at the second half of the flight. In `task: dock`, tracking is measured on the circle if there is one, else over the second half of the hover, and the hover metrics over the second half of the hover.

| Metric | Definition |
|---|---|
| `tracking_rmse_mm` | Root mean square of the distance between the centre of the modules and its target, mm |
| `hover_jitter_mm` | Root mean square of the distance of the centre from its mean, mm |
| `pos_psd_mm2`, `att_psd_deg2` | Power between 1 and 50 Hz (Welch) of the centre's position, and of roll and pitch (mean over the modules) |
| `motor_cmd_cv` | Standard deviation over mean of each commanded rotor speed, mean over the rotors (compare Garanger 2026) |
| `dock_time_s`, `snap_success` | When the modules docked; 1 if they did |
| `checks_pass`, `wall_s` | 1 if every self-check passed; computing time |

## Scorecard (`task: scorecard`)

The entries are listed in `scenarios/realism/scorecard.yaml` (`scorecard_entries`). An entry has a `name`, a `kind`, a `target`, a `band` [lowest, highest] (none: only reported), a `unit`, a `source`, and `real_test`: the experiment with hardware that would replace the published number.

- `kind: bench` calls a function in `evidence/benches.py`, with optional `overrides`. `bench_<name>(cfg)` returns the value, its unit and the curves for its figure. Modules are held in place on a test stand, or fly when the entry says `flies: true`.
- `kind: flight` flies a `scenario` and takes one `metric` from the table above.

Every entry runs with each seed, and on each engine if it flies one. It passes only if every run is inside the band. Each is also run once without thrust noise and without the noise, bias and scale errors of the sensors. This *physics only* value shows what the noise adds. The report is described in [experiments.md](../../experiments.md#scorecard).

## Ablation (`task: ablation`)

The effects are the entries of `actuator_effects`, `aero_effects` and `sensor_effects`, plus wind and the breaking of welds: 27 in all. Every scenario of `ablation_scenarios` (`:fail` or `:circle` behind a file adds a failure or a circle) flies on `ablation_backend` with the same seeds in every variant:

| Variant | Settings |
|---|---|
| `ideal` | The preset `ideal`, once per scenario |
| `full` | The preset `full` with every effect on |
| `none` | `full` with every effect off |
| `-noise` | `full` without the noise that the scorecard's *physics only* leaves out |
| `-e`, `+e` | `full` without one effect; `none` with one effect |

With 8 seeds and 5 scenarios that is 5 × (1 + 8 × (3 + 2 × 27)) = 2,285 flights.

Differences are taken seed by seed. Each effect has a random stream of its own, so the others draw the same numbers. *Leave one out* is `full` minus `-e`, *add one in* is `+e` minus `none`. Each difference is divided by the size of the metric in that scenario, the largest of the mean of `full`, the value of `ideal` and a floor (`ablation.FLOORS`), so that a metric that is zero but for rounding does not look like a large change. The score of an effect is the mean over metrics, seeds and scenarios, with a 95 % interval, without the computing time. The ranking goes by the mean of both ways.

Besides the report, `ablation_ranked.png` and two heat maps show the scores. The flight logs are kept for the first seed only.

## Gate (`task: gate`)

It takes the files that match `gate_scenarios`, without the `master.yaml` files and the folders `physics/`, `realism/` and `showcase/`. A layout file flies once per entry of `gate_variants` (`base`, `circle`, `fail`, which add `--circle true` or `--failure true`); files in `world/` and `hover/` fly once. The world files go first, because they are the largest and the first flight is the memory probe. A flight passes when it exits with 0.

## Tests

`tests/test_realism_evidence.py` checks the number of workers, the command lines, a parallel ensemble, the summary, the metrics on a synthetic log, the bands of the scorecard, the design and the ranking of the ablation, what the gate finds and reports, and the comparison of the test bench.
