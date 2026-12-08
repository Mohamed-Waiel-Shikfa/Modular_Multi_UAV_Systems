"""task: scorecard. The realism scorecard: virtual experiments that reproduce published Crazyflie measurements
(spec section 9), each judged against its cited target band.

    python simulate.py --scenario scenarios/realism/scorecard.yaml
    python simulate.py --scenario scenarios/realism/scorecard.yaml --scorecard_only motor_step tracking_rmse

Registry: the `scorecard_entries` field (scenarios/realism/scorecard.yaml when empty). Entry keys:
  name, kind (bench | flight), target, band [lo, hi] (null = reported only), unit, source (citation),
  real_test (the hardware experiment that will replace the published number, spec G8);
  bench:  call "module:bench_<name>", optional overrides {field: value};
          bench_<name>(cfg) -> dict(value=float, unit=str, series=dict) (delivered by the physics/sensing layers;
          a missing module or function shows as "not available yet", never a crash)
  flight: scenario, metric (benchmarks/flight_metrics.py NAMES), optional sim and overrides.
Every entry is also rerun with thrust noise and IMU/positioning noise, bias and scale effects disabled: the "physics only" value, so physics-driven
and noise-driven contributions are reported separately (spec anti-goal 1).

Runs: bench calls in a spawned process pool (one process per call, single-threaded kernels), flights through the
ensemble runner (benchmarks/ensemble.py); both are sized by the ensemble memory rule and sampled for cpu.json.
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

from modular_uav.utils.run_summary import plain

REGISTRY = Path(__file__).resolve().parents[2] / "scenarios" / "realism" / "scorecard.yaml"
QUIET = {"actuator_effects": {"thrust_noise"},
         "sensor_effects": {"imu_noise", "imu_bias", "imu_scale", "pos_noise", "pos_bias"}}


def quiet_overrides(cfg):
    from modular_uav.config.loader import effects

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
    from modular_uav.config.loader import _convert, resolve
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
        setattr(c, k, _convert(BY_NAME[k], v, "scorecard entry"))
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


def row(entry, full, quiet):
    """One scorecard line from the full-noise and physics-only results."""
    value = full.get("value") if full["status"] == "measured" else None
    phys = quiet.get("value") if quiet and quiet.get("status") == "measured" else None
    return dict(name=entry["name"], kind=entry["kind"], target=entry.get("target"), band=entry.get("band"),
                unit=entry.get("unit", full.get("unit")), source=entry.get("source", ""),
                real_test=entry.get("real_test", ""), status=full["status"], error=full.get("error"),
                value=value, physics_only=phys, series=full.get("series") or {},
                **{"pass": judge(value, entry.get("band"))})


def evaluate_bench(entry, cfg):
    """In-process evaluation of one bench entry (full noise, then physics only)."""
    c = entry_cfg(cfg, entry.get("overrides"))
    full = call_bench(entry["call"], c)
    quiet = call_bench(entry["call"], entry_cfg(c, quiet_overrides(c))) \
        if full["status"] == "measured" else None
    return row(entry, full, quiet)


def _benches(todo, cfg, out):
    """All bench entries, full and physics-only, in a spawned process pool."""
    from concurrent.futures import ProcessPoolExecutor
    import multiprocessing as mp
    from modular_uav.benchmarks.ensemble import SINGLE_THREAD, CpuSampler, mem_available_kb, pool_size
    jobs = []
    for entry in todo:
        c = entry_cfg(cfg, entry.get("overrides"))
        jobs += [(entry["call"], c), (entry["call"], entry_cfg(c, quiet_overrides(c)))]
    peak = cfg.ensemble_peak_rss_mb or 600.0                 # MB per bench process (none measured yet: generous)
    n = pool_size(os.cpu_count() or 1, mem_available_kb(), int(peak * 1024),
                  int(cfg.ensemble_mem_reserve_mb * 1024), cfg.ensemble_workers)
    n = min(n, len(jobs))
    os.environ.update(SINGLE_THREAD)                          # inherited by the spawned workers
    sampler = CpuSampler().start()
    with ProcessPoolExecutor(n, mp_context=mp.get_context("spawn")) as pool:
        res = list(pool.map(_job, jobs))
    sampler.stop(out / "cpu_bench.json", workers=n, runs=len(jobs))
    return [row(e, res[2 * k], res[2 * k + 1] if res[2 * k]["status"] == "measured" else None)
            for k, e in enumerate(todo)]


def _flights(todo, cfg, out):
    """Flight entries through the ensemble: each scenario with the entry overrides, full and physics-only."""
    import numpy as np
    from modular_uav.benchmarks import flight_metrics as fm
    from modular_uav.benchmarks.ensemble import forwarded, run_many
    from modular_uav.config.loader import read_yaml

    base = forwarded(cfg)
    specs = []
    for e in todo:
        overrides = {**base, "seed": cfg.seed, **(e.get("overrides") or {})}
        file_values = read_yaml(e["scenario"])
        effective = entry_cfg(cfg, {field: overrides.get(field, file_values.get(field, ["all"])) for field in QUIET})
        for tag, q in (("full", {}), ("physics_only", quiet_overrides(effective))):
            specs.append(dict(name=f"{e['name']}/{tag}", scenario=e["scenario"],
                              sim=e.get("sim") or (cfg.sim if cfg.sim != "both" else "mujoco"),
                              overrides={**overrides, **q,
                                         "save_log": True, "log_rate": 240},
                              out=str(out / "flights" / e["name"] / tag), timeout=cfg.ensemble_timeout))
    res = run_many(specs, cfg.ensemble_workers, out / "flights", cfg.ensemble_peak_rss_mb, cfg.ensemble_mem_reserve_mb)
    rows = []
    for k, e in enumerate(todo):
        got = []
        for r in res[2 * k: 2 * k + 2]:
            if r["summary"] is None or not r["logs"]:
                got.append(dict(status="error", error=f"run failed (exit {r['exit_code']}), see {r['out']}/stdout.log"))
                continue
            log = fm.load_log(r["logs"][0])
            v = fm.metrics(r["summary"], log)[e["metric"]]
            t, S, C = log["timestamps"][0], log["states"], log["controls"]
            err = 1e3 * np.linalg.norm(S[:, 0:3].mean(0) - C[:, 0:3].mean(0), axis=0)
            track, hover = fm.windows(r["summary"], t)
            w = track if e["metric"] == "tracking_rmse_mm" else hover
            got.append(dict(status="measured" if np.isfinite(v) else "error", value=v,
                            error=None if np.isfinite(v) else f"{e['metric']} not defined for this run",
                            series={"centroid error vs target, mm (shaded: metric window)": dict(
                                x=t.tolist(), y=err.tolist(), xlabel="sim time, s",
                                window=[float(t[w][0]), float(t[w][-1])] if w.any() else None)}))
        rows.append(row(e, got[0], got[1]))
    return rows


def _fmt(v, unit=""):
    if v is None:
        return "-"
    if isinstance(v, (list, tuple)):
        return "[" + ", ".join(_fmt(x) for x in v) + "]" + (f" {unit}" if unit else "")
    v = float(v)
    s = f"{v:.3g}" if 1e-3 <= abs(v) < 1e4 or v == 0 else f"{v:.3e}"
    return s + (f" {unit}" if unit else "")


def markdown(rows):
    mark = {True: "PASS", False: "FAIL", None: "-"}
    out = ["# Realism scorecard\n\n",
           "Each entry reproduces a published Crazyflie measurement in simulation (spec section 9). *Measured* is the "
           "full realism run; *physics only* reruns it with `thrust noise and IMU/positioning noise, bias and scale effects disabled`, so the gap between "
           "the two is what the noise models contribute (spec anti-goal 1). *Not available yet*: the bench function "
           "has not been merged. Values marked *unverified* in the source column are rechecked before they become "
           "defaults.\n\n",
           "| Entry | Target | Band | Measured | Pass | Physics only | Source | Real-world test |\n",
           "|---|---|---|---|---|---|---|---|\n"]
    for r in rows:
        measured = _fmt(r["value"], r["unit"]) if r["status"] == "measured" else f"*{r['status']}*"
        out.append(f"| {r['name']} ({r['kind']}) | {_fmt(r['target'], r['unit'])} | {_fmt(r['band'])} | {measured} | "
                   f"{mark[r['pass']]} | {_fmt(r['physics_only'], r['unit'])} | {r['source']} | {r['real_test']} |\n")
    errs = [r for r in rows if r["status"] == "error"]
    if errs:
        out.append("\n## Errors\n\n" + "".join(f"- **{r['name']}**: {r['error']}\n" for r in errs))
    n = {k: sum(r["pass"] is k for r in rows) for k in (True, False)}
    out.append(f"\n{n[True]} inside the band, {n[False]} outside, "
               f"{sum(r['status'] == 'not available yet' for r in rows)} not available yet, "
               f"{sum(r['status'] == 'error' for r in rows)} errors, of {len(rows)} entries. "
               "Figures: `scorecard.png` (every entry against its band), `fig_<entry>.png` (series).\n")
    return "".join(out)


def run(cfg):
    from modular_uav.benchmarks import evidence_plots as plots
    out = Path(cfg.output_folder)
    out.mkdir(parents=True, exist_ok=True)
    todo = entries(cfg)
    print(f"scorecard: {len(todo)} entries -> {out}/")
    benches = [e for e in todo if e["kind"] == "bench"]
    flights = [e for e in todo if e["kind"] == "flight"]
    rows = (_benches(benches, cfg, out) if benches else []) + (_flights(flights, cfg, out) if flights else [])
    rows.sort(key=lambda r: [e["name"] for e in todo].index(r["name"]))
    for r in rows:
        if r["series"]:
            plots.series(r, out / f"fig_{r['name']}.png")
    plots.scorecard(rows, out / "scorecard.png")
    (out / "scorecard.json").write_text(json.dumps(plain(rows), indent=1) + "\n")
    (out / "scorecard.md").write_text(markdown(rows))
    for r in rows:
        state = {True: "PASS", False: "FAIL", None: r["status"].upper() if r["status"] != "measured" else "INFO"}
        print(f"  [{state[r['pass']]}] {r['name']}: {_fmt(r['value'], r['unit'])} "
              f"(band {_fmt(r['band'])}, physics only {_fmt(r['physics_only'], r['unit'])})")
    print(f"scorecard written: {out / 'scorecard.md'}")
    return 1 if any(r["pass"] is False for r in rows) else 0
