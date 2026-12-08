# Realism evidence: scorecard, ablation, gate

The harness that answers "is it realistic, which effect matters, does everything still fly" for the realism layer
(design sections: evidence, ablation, gate, scorecard). It runs simulations only through
`simulate.py`; every setting is a field (group `realism`, between the `realism:evidence` markers in
`config/fields.py`, marked `extra={"evidence": True}`). Level: evaluation tooling, not a pipeline stage.

## Commands

```bash
python simulate.py --scenario scenarios/realism/scorecard.yaml                     # published-number scorecard
python simulate.py --scenario scenarios/realism/scorecard.yaml --scorecard_only motor_step tracking_rmse
python simulate.py --scenario scenarios/realism/ablation.yaml                      # 8 seeds, 5 scenarios
python simulate.py --scenario scenarios/realism/ablation.yaml --ablation_seeds 3   # quicker look
python simulate.py --scenario scenarios/realism/gate.yaml                          # all scenarios x both backends
python simulate.py --scenario scenarios/realism/gate.yaml --gate_backends mujoco --gate_scenarios "scenarios/tetra/**/*.yaml"
```

Any other field set in these scenario files or on their command line (for example `--aero analytic`,
`--realism full`, `--seed 3`) is forwarded to every run (`ensemble.forwarded`); run-control fields (`task`, `sim`,
`output_folder`, `gui`, logging) and the evidence fields are not.

## Parallel ensembles and the CPU proof (`benchmarks/ensemble.py`)

`run_many(specs, workers)` runs one `simulate.py` process per run with `NUMBA_NUM_THREADS = OMP_NUM_THREADS =
OPENBLAS_NUM_THREADS = MKL_NUM_THREADS = 1`, so N runs use N hardware threads without oversubscription. The parent
drives the children from one polling loop (each run is already a process; a pool of Python workers would only add
idle interpreters).

- **Pool size** = min(hardware threads, floor((MemAvailable - `ensemble_mem_reserve_mb`) / peak RSS), `ensemble_workers`).
  The peak is `ensemble_peak_rss_mb`, or measured on the first run, run alone as a probe: the pool is sized when the
  probe's VmHWM has not grown for 2 s (after at least 3 s; 1.5x margin) or when it finishes (exact `wait4` peak,
  1.2x margin). Before every launch the parent rereads MemAvailable (`/proc/meminfo`) and subtracts the growth still
  to come of the runs in flight, so the ensemble never pushes the machine into swap even if other programs grow.
- **Per run:** exit code, wall time, own peak RSS (`wait4` ru_maxrss), the PASS/FAIL lines, the flight logs and
  `summary.json`; output in `<out>/stdout.log`. Runs over `ensemble_timeout` are killed and count as failed.
- **`cpu.json`:** `/proc/stat` every 0.5 s. Busy = user + nice + system + irq + softirq + steal over all jiffies
  (idle = idle + iowait). Per-core busy % and the mean over the whole window, the timeline, planned workers,
  maximum concurrent runs, wall time and the sum of run times. `ensemble.json` holds the same summary.
- Measured (stub realism, 2026-11-27, browser open): gate over the 9 `scenarios/tetra/**` on MuJoCo, 9/9 pass,
  13 workers chosen (probe 264 MB with margin, 3.9 GB available), 117.6 s wall against 556.9 s of summed run time,
  mean CPU busy 51% of 16 threads (9 runs cannot fill 16 threads). The serial baseline and the >= 90% saturation run
  are done by the lead with the machine otherwise idle.

## Run summary (`summary_json`)

With `summary_json: <path>` a `task: dock` or `task: hover` run writes (`utils/run_summary.py`): task, scenario, sim,
the seed actually drawn, exit code, wall time (s), checks {description: passed}, per mission the phase values of
`dock/mission.py` (snap t and gap, hover and slot error, failure tilt and drop, recover time, final error, circle
error, landing), the phase times {PHASE: [t_start, t_end]} in sim seconds, every realism field, and
`sim.realism.diagnostics`. Null (the default) writes nothing and changes nothing (the ideal regression stays
bit-identical). `sim: both` writes `<stem>.pybullet.json` and `<stem>.mujoco.json`.

## Metrics (`benchmarks/flight_metrics.py`)

From the true-state flight log (`save_log`, logged at 240 Hz by the harness; Logger's stored layout: pos 0:3, vel 3:6,
roll/pitch/yaw 6:9, body rates 9:12, commanded RPM 12:16) and the summary. Windows: hover task, the second half of
the flight; dock task, tracking over CIRCLE (else the second half of HOVER), hover metrics over the second half of
HOVER (whole HOVER if that half is under 0.5 s).

| Metric | Definition |
|---|---|
| `tracking_rmse_mm` | RMS of the module centroid minus the target centroid, mm |
| `hover_jitter_mm` | RMS 3-D deviation of the centroid from its mean, mm |
| `pos_psd_mm2`, `att_psd_deg2` | Welch band power 1-50 Hz of the centroid (x+y+z) and of roll+pitch (mean over modules) |
| `motor_cmd_cv` | std / mean of each commanded rotor RPM, mean over rotors (cf. Garanger 2026) |
| `dock_time_s`, `snap_success` | snap time; 1 if every module snapped |
| `peak_downwash_N` | largest realism diagnostic whose name contains `downwash` (when the aero layer reports one) |
| `checks_pass`, `wall_s` | 1 if every self-check passed; whole-run wall time |

## Scorecard (`task: scorecard`)

The registry is the `scorecard_entries` field of `scenarios/realism/scorecard.yaml` (a runnable scenario, so it is
checked like every other YAML). An entry has `name`, `kind`, `target`, `band [lo, hi]` (null: reported only), `unit`,
`source` (citation; *unverified* where secondary) and `real_test` (the hardware experiment that will replace the
published number, spec G8).

- `kind: bench`: `call: "module:bench_<name>"`, optional `overrides`. Contract for the layer owners:
  `bench_<name>(cfg) -> dict(value=float, unit=str, series=dict)`; a series is `{label: y}`, `{label: (x, y)}` or
  `{label: dict(x=, y=, xlabel=)}`. A missing module or function shows "not available yet"; an exception is reported
  as an error. Bench calls run in a spawned process pool.
- `kind: flight`: `scenario`, `metric` (table above), optional `sim` and `overrides`; flown through the ensemble.
- Each entry is rerun with thrust noise and IMU and positioning noise, bias and scale effects disabled: the *physics only* value, so the noise-driven part
  is visible (spec anti-goal 1).

Entries: motor step (Eschmann 2024), PWM curve and battery (Bitcraze), IMU at rest (BMI088) and in hover
(*unverified*), EKF estimate jitter (Taffanel 2021), stacked pair, far pair, offset decay and fluctuation ratio
(Kiran 2025), ground effect (Carter 2021), drag deceleration (RotorPy), circle tracking RMSE on `dodeca/quad/circle`
(Crazyflow 2026, *unverified*; a 4-module assembly, not one drone) and single-module hover jitter (reported only).
Outputs: `scorecard.md` (entry, target, band, measured, pass, physics only, source, real-world test),
`scorecard.json`, `scorecard.png` (every entry against its band), `fig_<entry>.png`. Exit 0 iff no measured entry
is outside its band.

## Ablation (`task: ablation`)

Effects are the entries in `actuator_effects`, `aero_effects` and `sensor_effects`.
Each scenario (`ablation_scenarios`) runs on `ablation_backend` with matched seeds.

| Variant | Settings |
|---|---|
| `ideal` | Ideal preset with all model axes on Auto, once per scenario |
| `full` | Full preset with every listed effect enabled |
| `none` | Full preset with every listed effect disabled, wind off and no weld breakaway |
| `-noise` | Full without the noise sources the scorecard's physics-only rerun removes (thrust noise; IMU noise, bias and scale; positioning noise and bias) |
| `-e` / `+e` | Exclude one effect from full or enable one effect from none; besides the effect-list entries, wind (`ou`/`off`) and weld breakaway (`bushing_break`) are ablated the same way |

Deltas are paired by seed (each effect has its own named random stream, so the others draw the same numbers):
LOO = full - (-e), AOI = (+e) - none, realism = full - ideal, realism plumbing = none - ideal. Each |delta| is
divided by the metric's scale in that scenario, max(|mean full|, |ideal|, a resolution floor), so it reads as a
fraction of the metric's own size. The floor (`ablation.FLOORS`) keeps quantities that are numerically zero (the
attitude PSD of an ideal hover is about 1e-29 deg^2) from looking like large changes. Per effect and metric:
mean over seeds x scenarios with a 95% t-interval. Composite = mean over metrics per (scenario, seed), wall time
excluded (cost is not realism); ranking by the mean of the LOO and AOI composites. Logs are reduced to metrics as
runs finish and kept for the first seed only (disk). Outputs: `ablation.md` (ranking, per-metric tables, reference
values, compute), `ablation.json`, `ablation_ranked.png`, `ablation_heatmap_loo.png`, `ablation_heatmap_aoi.png`,
`cpu.json`.

The noise comparison full - (-noise) is the noise-driven share. Run count per scenario: 1 + seeds x (3 + 2 x effects). With 27 effects (25 list entries, wind, weld breakaway), 8 seeds and 5 scenarios this is 2,285 runs.

## Gate (`task: gate`)

`gate_scenarios` globs (default: `scenarios/*/*.yaml`) minus masters and the `examples/`, `physics/`, `realism/` and `studies/` files, times
`gate_backends`. A layout file (`scenarios/<cage>/<layout>.yaml`) runs once per `gate_variants` entry (default base, circle, fail; the overlay is `circle: true` or `failure: true`, passed on the command line of that run); `world/` and `hover/` files run once. Run folders keep their old names (`box_3x3_fail`) and `gate.md` rows read `scenarios/box/3x3.yaml · fail`. Today that is 25 x 3 + 2 + 3 = 80 scenarios. An old variant path in `gate_scenarios` (`scenarios/box/3x3/fail.yaml`) runs just that variant of its layout file; a pattern list that matches nothing fails at once. World files run first (largest; the first run is the memory probe). A run passes when it exits 0.
Outputs: `gate.md` (pass table per scenario x backend with wall times, failing check lines or the last output
lines, forwarded fields, CPU summary), `gate.json`, `cpu.json`, `runs/<backend>/<scenario>/stdout.log`. Exit 0 iff
every run passed.

## Figures

Static PNGs (`benchmarks/evidence_plots.py`, matplotlib Agg) with the validated reference palette of the dataviz
method: blue `#2a78d6` for full noise / leave one out, orange `#eb6834` for physics only / add one in, a single blue
ramp for heatmaps, PASS/FAIL always written in text beside the status colour. They are standalone files next to the
markdown; the reports hub (`task: report`) does not link them yet.

## Tests

`tests/test_realism_evidence.py`: the /proc/stat sampler, the pool-size rule, CLI building and PASS/FAIL parsing,
a parallel `run_many` writing `cpu.json`, the run summary of a real hover run, metrics on a synthetic log (PSD of
a known sinusoid), the scorecard band judgement and "not available yet", the registry as a scenario, ablation design
counts and ranking, and gate discovery.
