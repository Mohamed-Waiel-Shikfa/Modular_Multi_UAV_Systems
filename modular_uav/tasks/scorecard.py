"""task: scorecard. The realism scorecard: virtual experiments that reproduce published Crazyflie measurements
each judged against its cited target band.

    python simulate.py --scenario scenarios/realism/scorecard.yaml
    python simulate.py --scenario scenarios/realism/scorecard.yaml --scorecard_only motor_step tracking_rmse

Registry: the `scorecard_entries` field (scenarios/realism/scorecard.yaml when empty). Entry keys:
  name, kind (bench | flight), target, band [lo, hi] (null = reported only), unit, source (citation),
  real_test (the hardware experiment that will replace the published number);
  bench:  call "module:bench_<name>", optional overrides {field: value}, flies: true when it runs an engine;
          bench_<name>(cfg) -> dict(value=float, unit=str, series=dict) (delivered by the physics/sensing layers;
          a missing module or function shows as "not available yet", never a crash)
  flight: scenario, metric (evidence/flight_metrics.py NAMES), optional sim (to pin one engine) and overrides.
Every entry runs with each of `seeds`, and on each of `engines` when it flies one. An engine that is not installed here
is reported as not run, and counts neither for nor against an entry. Its value is the mean of those runs,
reported with their range, and it passes only if every run is inside the band. The first of them is also rerun with
thrust noise and IMU/positioning noise, bias and scale effects disabled: the "physics only" value, which separates
physics from noise.

Runs: bench calls in a spawned process pool (one process per call, single-threaded kernels), flights through the
ensemble runner (evidence/ensemble.py); both are sized by the ensemble memory rule and sampled for cpu.json.
Outputs in output_folder: scorecard.json, scorecard.md (entry, target, measured, pass, physics-only, source,
real-world test), scorecard.png (every entry against its band) and fig_<name>.png (each entry's series).
Exit code 0 iff no measured entry is outside its band.
"""
import copy
import importlib
import json
import math
import os
from pathlib import Path

import yaml

from modular_uav import sims
from modular_uav.utils.run_summary import plain

REGISTRY = Path(__file__).resolve().parents[2] / "scenarios" / "realism" / "scorecard.yaml"
QUIET = {"actuator_effects": {"thrust_noise"},
         "sensor_effects": {"imu_noise", "imu_bias", "imu_scale", "pos_noise", "pos_bias"}}


def quiet_overrides(cfg):
    from modular_uav.config.resolve import effects

    return {field: sorted(effects(cfg, field) - disabled) or ["none"] for field, disabled in QUIET.items()}


def judge(value, band):
    """True inside [lo, hi] (edges included), False outside or not finite, None without a value or a band."""
    if value is None or band is None:
        return None
    v = float(value)
    if not math.isfinite(v):
        return False
    lo, hi = band
    return bool(lo <= v <= hi)


def entries(cfg):
    out = list(cfg.scorecard_entries) or yaml.safe_load(REGISTRY.read_text())["scorecard_entries"]
    return [e for e in out if not cfg.scorecard_only or e["name"] in cfg.scorecard_only]


def entry_cfg(cfg, overrides):
    """A copy of cfg with field overrides applied (converted and checked like YAML values)."""
    from modular_uav.config.fields import BY_NAME, FIELDS
    from modular_uav.config.loader import convert
    from modular_uav.config.resolve import resolve
    c = copy.copy(cfg)
    overrides = overrides or {}
    if "realism" in overrides:
        # cfg is already resolved: return every field the caller left automatic (auto / null default) to its
        # default, so resolve() derives it again from the new preset instead of keeping the old one's value.
        source = getattr(cfg, "_source", {})
        for f in FIELDS:
            if source.get(f.name, "default") == "default" and f.default in ("auto", None) and f.name not in overrides:
                setattr(c, f.name, f.default)
    for k, v in overrides.items():
        setattr(c, k, convert(BY_NAME[k], v, "scorecard entry"))
    c._source = {**getattr(cfg, "_source", {}), **dict.fromkeys(overrides, "scorecard entry")}
    resolve(c)
    return c


def call_bench(call, cfg):
    """Run one bench function -> {status, value, unit, series} (status: measured | not available yet | error)."""
    mod, _, fn = call.partition(":")
    try:
        f = getattr(importlib.import_module(mod), fn)
    except ModuleNotFoundError as e:
        if e.name and mod.startswith(e.name):
            return dict(status="not available yet")
        return dict(status="error", error=f"{type(e).__name__}: {e}")
    except AttributeError:
        return dict(status="not available yet")
    try:
        r = f(cfg)
        return dict(status="measured", value=float(r["value"]), unit=r.get("unit"), series=r.get("series") or {})
    except Exception as e:                                   # a broken bench is reported, the card goes on
        return dict(status="error", error=f"{type(e).__name__}: {e}")


def _job(args):
    call, cfg = args
    return call_bench(call, cfg)


def engines(entry, cfg):
    """The engines an entry should fly on, installed or not; [None] for a bench that flies nothing."""
    flies = entry["kind"] == "flight" or entry.get("flies")
    return [entry["sim"]] if entry.get("sim") else cfg.engines if flies else [None]


def cases(entry, cfg):
    """[(engine or None, seed)] an entry can run with here."""
    from modular_uav.evidence.ensemble import seeds
    return [(e, n) for e in engines(entry, cfg) if e is None or not sims.missing(e) for n in seeds(cfg)]


def case_cfg(entry, cfg, engine, seed):
    return entry_cfg(cfg, {**(entry.get("overrides") or {}), "seed": seed, **({"sim": engine} if engine else {})})


def row(entry, runs, quiet):
    """One scorecard line. runs: [((engine, seed), result)], quiet: the physics-only result of the first."""
    good = [r["value"] for _, r in runs if r["status"] == "measured"]
    failed = [(case, r) for case, r in runs if r["status"] != "measured"]
    band, first = entry.get("band"), runs[0][1] if runs else dict(status="not run")
    inside = [judge(v, band) for v in good] + [False] * (len(failed) if good else 0)
    return dict(name=entry["name"], kind=entry["kind"], target=entry.get("target"), band=band,
                unit=entry.get("unit", first.get("unit")), source=entry.get("source", ""),
                real_test=entry.get("real_test", ""), status="measured" if good else first["status"],
                error="; ".join(f"{e or 'bench'}, seed {n}: {r.get('error')}" for (e, n), r in failed) or None,
                value=sum(good) / len(good) if good else None, low=min(good, default=None), high=max(good, default=None),
                runs=[dict(engine=e, seed=n, value=r.get("value")) for (e, n), r in runs],
                inside=None if band is None or not good else sum(inside),
                physics_only=quiet.get("value") if quiet and quiet.get("status") == "measured" else None,
                series=first.get("series") or {}, **{"pass": None if band is None or not good else all(inside)})


def evaluate_bench(entry, cfg):
    """In-process evaluation of one bench entry (every case, then the first one physics only)."""
    todo = cases(entry, cfg)
    runs = [call_bench(entry["call"], case_cfg(entry, cfg, *c)) for c in todo]
    c = case_cfg(entry, cfg, *todo[0])
    quiet = call_bench(entry["call"], entry_cfg(c, quiet_overrides(c))) if runs[0]["status"] == "measured" else None
    return row(entry, list(zip(todo, runs)), quiet)


def _benches(todo, cfg, out):
    """All bench entries, full and physics-only, in a spawned process pool."""
    import multiprocessing as mp
    from concurrent.futures import ProcessPoolExecutor

    from modular_uav.evidence.ensemble import SINGLE_THREAD, CpuSampler, mem_available_kb, pool_size
    jobs, spans = [], []
    for entry in todo:
        configs = [case_cfg(entry, cfg, *c) for c in cases(entry, cfg)]
        spans.append((len(jobs), len(configs)))
        jobs += [(entry["call"], c) for c in (*configs, entry_cfg(configs[0], quiet_overrides(configs[0])))]
    peak = cfg.ensemble_peak_rss_mb or 600.0                 # MB per bench process (none measured yet: generous)
    n = pool_size(len(os.sched_getaffinity(0)), mem_available_kb(), int(peak * 1024),
                  int(cfg.ensemble_mem_reserve_mb * 1024), cfg.ensemble_workers)
    n = min(n, len(jobs))
    os.environ.update(SINGLE_THREAD)                          # inherited by the spawned workers
    sampler = CpuSampler().start()
    with ProcessPoolExecutor(n, mp_context=mp.get_context("spawn")) as pool:
        res = list(pool.map(_job, jobs))
    sampler.stop(out / "cpu_bench.json", workers=n, runs=len(jobs))
    return [row(e, list(zip(cases(e, cfg), res[k:k + n])), res[k + n]) for e, (k, n) in zip(todo, spans)]


def _flights(todo, cfg, out):
    """Flight entries through the ensemble: each scenario with the entry overrides, full and physics-only."""
    from modular_uav.config.loader import read_yaml
    from modular_uav.evidence.ensemble import forwarded, run_many

    base = forwarded(cfg, skip=("seed",))
    specs, spans = [], []
    for e in todo:
        overrides = {**base, **(e.get("overrides") or {}), "save_log": True, "log_rate": 240}
        file_values = read_yaml(e["scenario"])
        effective = entry_cfg(cfg, {field: overrides.get(field, file_values.get(field, ["all"])) for field in QUIET})
        todo_e = [(c, {}) for c in cases(e, cfg)]
        spans.append((len(specs), len(todo_e)))
        for (engine, seed), quiet in (*todo_e, (todo_e[0][0], quiet_overrides(effective))):
            tag = f"{engine}-seed{seed}" + ("-physics_only" if quiet else "")
            specs.append(dict(name=f"{e['name']}/{tag}", scenario=e["scenario"], sim=engine,
                              overrides={**overrides, **quiet, "seed": seed},
                              out=str(out / "flights" / e["name"] / tag), timeout=cfg.ensemble_timeout))
    res = run_many(specs, cfg.ensemble_workers, out / "flights", cfg.ensemble_peak_rss_mb, cfg.ensemble_mem_reserve_mb,
                   reuse=cfg.ensemble_reuse, limit_min=cfg.ensemble_limit)
    return [row(e, list(zip(cases(e, cfg), (_flown(e, r) for r in res[k:k + n]))), _flown(e, res[k + n]))
            for e, (k, n) in zip(todo, spans)]


def _flown(entry, r):
    """The entry's metric of one finished run, with the error trace around its window."""
    import numpy as np

    from modular_uav.evidence import flight_metrics as fm
    if r["summary"] is None or not r["logs"]:
        return dict(status="error", error=f"run failed (exit {r['exit_code']}), see {r['out']}/stdout.log")
    log = fm.load_log(r["logs"][0])
    v = fm.metrics(r["summary"], log)[entry["metric"]]
    if not np.isfinite(v):
        return dict(status="error", error=f"{entry['metric']} not defined for this run")
    t, S, C = log["timestamps"][0], log["states"], log["controls"]
    err = 1e3 * np.linalg.norm(S[:, 0:3].mean(0) - C[:, 0:3].mean(0), axis=0)
    track, hover = fm.windows(r["summary"], t)
    w = track if entry["metric"] == "tracking_rmse_mm" else hover
    return dict(status="measured", value=v, series={"centroid error vs target, mm (shaded: metric window)": dict(
        x=t.tolist(), y=err.tolist(), xlabel="sim time, s",
        window=[float(t[w][0]), float(t[w][-1])] if w.any() else None)})


def _fmt(v, unit=""):
    if v is None:
        return "-"
    if isinstance(v, (list, tuple)):
        return "[" + ", ".join(_fmt(x) for x in v) + "]" + (f" {unit}" if unit else "")
    v = float(v)
    s = f"{v:.3g}" if 1e-3 <= abs(v) < 1e4 or v == 0 else f"{v:.3e}"
    return s + (f" {unit}" if unit else "")


def measured(r):
    """The value with its range over the runs, when they differ."""
    text = _fmt(r["value"], r["unit"])
    return text if _fmt(r["low"]) == _fmt(r["high"]) else f"{text}, {_fmt(r['low'])} to {_fmt(r['high'])}"


def markdown(rows, not_run=()):
    """not_run: why, one line per engine that is not installed here."""
    out = ["# Realism scorecard\n\n",
           "Each entry reproduces a published Crazyflie measurement in simulation. *Measured* is the mean and range of "
           "the full realism runs, over the seeds and, where the entry flies one, the engines. *Inside* counts the runs "
           "inside the band; an entry passes when all are. *Physics only* reruns the first one with `thrust noise and "
           "IMU/positioning noise, bias and scale effects disabled`, so the gap between the two is what the noise models "
           "contribute. *Not available yet*: the bench function has not been merged. Values marked *unverified* in the "
           "source column are rechecked before they become defaults.\n\n",
           *(f"Not run: {reason}.\n\n" for reason in not_run),
           "| Entry | Target | Band | Measured | Inside | Physics only | Source | Real-world test |\n",
           "|---|---|---|---|---|---|---|---|\n"]
    for r in rows:
        value = measured(r) if r["status"] == "measured" else f"*{r['status']}*"
        inside = "-" if r["inside"] is None else f"{'PASS' if r['pass'] else 'FAIL'} {r['inside']}/{len(r['runs'])}"
        out.append(f"| {r['name']} ({r['kind']}) | {_fmt(r['target'], r['unit'])} | {_fmt(r['band'])} | {value} | "
                   f"{inside} | {_fmt(r['physics_only'], r['unit'])} | {r['source']} | {r['real_test']} |\n")
    split = [r for r in rows if r["inside"] and not r["pass"]]
    if split:
        out.append("\n## Where runs disagree\n\n" + "".join(
            f"- **{r['name']}**: " + ", ".join(f"{x['engine'] or 'bench'} seed {x['seed']}: {_fmt(x['value'])}" for x in r["runs"])
            + "\n" for r in split))
    errs = [r for r in rows if r["error"]]
    if errs:
        out.append("\n## Errors\n\n" + "".join(f"- **{r['name']}**: {r['error']}\n" for r in errs))
    n = {k: sum(r["pass"] is k for r in rows) for k in (True, False)}
    out.append(f"\n{n[True]} inside the band, {n[False]} outside, "
               f"{sum(r['status'] == 'not available yet' for r in rows)} not available yet, "
               f"{sum(r['status'] == 'error' for r in rows)} errors, of {len(rows)} entries. "
               "Figures: `scorecard.png` (every entry against its band), `fig_<entry>.png` (series).\n")
    return "".join(out)


def run(cfg):
    from modular_uav.evidence import plots
    out = Path(cfg.output_folder)
    out.mkdir(parents=True, exist_ok=True)
    todo = entries(cfg)
    print(f"scorecard: {len(todo)} entries -> {out}/")
    sims.present(cfg.engines)                                 # says which ones are not
    here = [e for e in todo if cases(e, cfg)]
    benches = [e for e in here if e["kind"] == "bench"]
    flights = [e for e in here if e["kind"] == "flight"]
    rows = (_benches(benches, cfg, out) if benches else []) + (_flights(flights, cfg, out) if flights else [])
    rows += [row(e, [], None) for e in todo if e not in here]
    rows.sort(key=lambda r: [e["name"] for e in todo].index(r["name"]))
    for r in rows:
        if r["series"]:
            plots.series(r, out / f"fig_{r['name']}.png")
    plots.scorecard(rows, out / "scorecard.png")
    (out / "scorecard.json").write_text(json.dumps(plain(rows), indent=1) + "\n")
    (out / "scorecard.md").write_text(markdown(rows, [sims.missing(e) for e in cfg.engines if sims.missing(e)]))
    for r in rows:
        state = {True: "PASS", False: "FAIL", None: r["status"].upper() if r["status"] != "measured" else "INFO"}
        print(f"  [{state[r['pass']]}] {r['name']}: {measured(r)} (band {_fmt(r['band'])}, "
              + (f"{r['inside']} of {len(r['runs'])} runs inside, " if r["inside"] is not None else "")
              + f"physics only {_fmt(r['physics_only'], r['unit'])})")
    print(f"scorecard written: {out / 'scorecard.md'}")
    return 1 if any(r["pass"] is False for r in rows) else 0
