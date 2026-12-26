"""task: ablation. Which realism effects make the most difference.

    python simulate.py --scenario scenarios/realism/ablation.yaml
    python simulate.py --scenario scenarios/realism/ablation.yaml --ablation_seeds 3 --aero analytic

Effects: every entry of actuator_effects, aero_effects and sensor_effects, plus ambient wind (wind ou/off) and
weld breakaway (bushing_break). Variants per scenario (seed = cfg.seed, +1, ... ablation_seeds of them; the same
seed in every variant, so each named random stream draws the same numbers and deltas are paired):
  ideal      realism: ideal preset (deterministic: once per scenario)
  full       realism: full preset, every effect on
  none       full models with every effect off (the realism plumbing with ideal stubs)
  -<effect>  full with that one effect off (leave one out)     +<effect>  none with that one on (add one in)
  -noise     full without the noise sources the scorecard's "physics only" rerun removes (tasks/scorecard.QUIET:
             thrust noise; IMU noise, bias and scale; positioning noise and bias)
Comparisons (per seed): leave-one-out full - (-e); add-one-in (+e) - none; noise full - (-noise), the
noise-driven share; realism (whole layer) full - ideal; realism plumbing none - ideal.
Metrics: evidence/flight_metrics.py, from each run's true-state flight log (240 Hz) and summary JSON.
Normalisation: |delta| / scale(scenario, metric), scale = max(|mean full|, |ideal|, FLOORS[metric]): a fraction of
the metric's own size, comparable across metrics (the floor keeps numerically-zero metrics from inflating). Per effect and metric: mean normalised |delta| over seeds x scenarios with a
95% t-interval; composite = mean over metrics, per (scenario, seed), then the same statistics. Ranked by the
mean of the available composites (leave-one-out, add-one-in).
Runs go through the ensemble (evidence/ensemble.py, cpu.json). Each run's log is reduced to metrics as it
finishes; logs are kept for the first seed only (disk). Outputs (output_folder): ablation.json, ablation.md,
ablation_ranked.png, ablation_heatmap_loo.png, ablation_heatmap_aoi.png.
"""
import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np

from modular_uav import sims
from modular_uav.config.fields import EFFECTS, MODEL_DEFAULTS
from modular_uav.evidence import flight_metrics as fm
from modular_uav.tasks.gate import VARIANT_OVERLAYS
from modular_uav.tasks.scorecard import QUIET
from modular_uav.utils.run_summary import plain

EFFECT_FIELD = {name: field for field, names in EFFECTS.items() for name in names}
EXTRA = ("wind", "weld_break")           # physical switches outside the effect lists (wind, bushing_break)
METRICS = ("tracking_rmse_mm", "hover_jitter_mm", "pos_psd_mm2", "att_psd_deg2", "motor_cmd_cv", "dock_time_s",
           "snap_success", "checks_pass", "wall_s")
# Resolution floor of each metric's scale: differences of quantities that are numerically zero in both references
# (e.g. the attitude PSD of a perfectly upright ideal hover, ~1e-29 deg^2) must not read as large relative changes.
FLOORS = dict(tracking_rmse_mm=0.1, hover_jitter_mm=0.01, pos_psd_mm2=1e-4, att_psd_deg2=1e-4, motor_cmd_cv=1e-4,
              dock_time_s=0.01, snap_success=1.0, checks_pass=1.0, wall_s=0.01)


def switches(effs):
    """{effect: (overrides with it on, overrides with it off)} for every ablated effect: each entry of the three
    effect lists, plus the two physical switches outside them (ambient wind, weld breakaway)."""
    out = {e: ({EFFECT_FIELD[e]: [e]}, {EFFECT_FIELD[e]: ["-" + e]}) for e in effs if e in EFFECT_FIELD}
    out.update(wind=({"wind": "ou"}, {"wind": "off"}), weld_break=({"bushing_break": True}, {"bushing_break": False}))
    return {e: out[e] for e in effs if e in out}


def flown(name):
    """(file, what its mission adds) of an entry of ablation_scenarios: scenarios/box/3x3.yaml:fail"""
    path, _, variant = name.partition(":")
    if variant and variant not in VARIANT_OVERLAYS:
        sys.exit(f"config error: ablation_scenarios: {name}: behind the colon stands one of {', '.join(VARIANT_OVERLAYS)}")
    return Path(path), VARIANT_OVERLAYS[variant or "base"]


def design(effs, seeds, scenarios):
    """[{scenario, variant, seed, overrides}] of the whole study (see the module docstring)."""
    sw = switches(effs)
    on = {field: ["all"] for field in EFFECTS} | {k: v for e in EXTRA if e in sw for k, v in sw[e][0].items()}
    off = {field: ["none"] for field in EFFECTS} | {k: v for e in EXTRA if e in sw for k, v in sw[e][1].items()}
    quiet = {field: [f"-{x}" for x in sorted(QUIET[field])] for field in QUIET}
    cell = [("full", on), ("none", off), ("-noise", {**on, **quiet})]
    for e, (with_e, without_e) in sw.items():
        # Leave one out from full: drop e only. For a list entry the exclusion form keeps the other entries on.
        cell.append(("-" + e, {**on, **without_e}))
        # Add one in to none: e alone. A list entry is a one-name list; the extra switches flip their own field.
        cell.append(("+" + e, {**off, **with_e}))
    runs = []
    for scenario in scenarios:
        runs.append(dict(scenario=scenario, variant="ideal", seed=None,
                         overrides={"realism": "ideal", **dict.fromkeys(MODEL_DEFAULTS, "auto")}))
        for seed in seeds:
            runs.extend(dict(scenario=scenario, variant=variant, seed=seed,
                             overrides={"realism": "full", **dict.fromkeys(MODEL_DEFAULTS, "auto"), **over})
                        for variant, over in cell)
    return runs


def comparisons(effs):
    """[(effect, design, a, b)]: delta = metric(a) - metric(b), same seed (b 'ideal' has none)."""
    out = [("realism", "loo", "full", "ideal"), ("realism plumbing", "aoi", "none", "ideal"),
           ("noise", "loo", "full", "-noise")]
    for e in effs:
        out += [(e, "loo", "full", "-" + e), (e, "aoi", "+" + e, "none")]
    return out


def stats(x):
    """mean, 95% t-interval and n of the finite values of x."""
    from scipy.stats import t
    x = np.asarray([v for v in x if v is not None and math.isfinite(v)], float)
    if not x.size:
        return dict(mean_abs=None, ci95=[None, None], n=0)
    m = float(x.mean())
    h = float(t.ppf(0.975, x.size - 1) * x.std(ddof=1) / math.sqrt(x.size)) if x.size > 1 else 0.0
    return dict(mean_abs=m, ci95=[m - h, m + h], n=int(x.size))


def aggregate(rows, effs, metrics=METRICS, labels=None, composite_exclude=("wall_s",),
              floors=None):
    """Ranking from per-run rows [{scenario, variant, seed, metrics{}}] (see the module docstring). Wall time is
    reported per metric but kept out of the composite: compute cost is not realism."""
    by = {(r["scenario"], r["variant"], r["seed"]): r["metrics"] for r in rows}
    scen = sorted({r["scenario"] for r in rows})
    seeds = sorted({r["seed"] for r in rows if r["seed"] is not None})

    def val(k, v, s, m):
        x = by.get((k, v, None if v == "ideal" else s), {}).get(m)
        return float(x) if x is not None and math.isfinite(float(x)) else math.nan

    scale = {}
    for k in scen:
        for m in metrics:
            full = [v for v in (val(k, "full", s, m) for s in seeds) if math.isfinite(v)]
            ref = [abs(v) for v in (np.mean(full) if full else math.nan, val(k, "ideal", None, m)) if math.isfinite(v)]
            ref = max(ref + [(floors or {}).get(m, 0.0)]) if ref else 0.0
            scale[k, m] = ref if ref > 0 else math.nan
    table = {}
    for e, d, a, b in comparisons(effs):
        norm = {m: [] for m in metrics}
        raw = {m: {} for m in metrics}
        comp = []
        for k in scen:
            for m in metrics:
                st = stats([val(k, a, s, m) - val(k, b, s, m) for s in seeds])
                raw[m][k] = dict(mean_delta=st["mean_abs"], ci95=st["ci95"], n=st["n"])   # signed, metric units
            for s in seeds:
                per = [abs(val(k, a, s, m) - val(k, b, s, m)) / scale[k, m] for m in metrics]
                for m, v in zip(metrics, per):
                    norm[m].append(v)
                fin = [v for m, v in zip(metrics, per) if math.isfinite(v) and m not in composite_exclude]
                comp.append(float(np.mean(fin)) if fin else math.nan)
        row = table.setdefault(e, dict(effect=e, label=(labels or {}).get(e, e), metrics={m: {} for m in metrics},
                                       composite={}, raw={}))
        for m in metrics:
            row["metrics"][m][d] = stats(norm[m])
        c = stats(comp)
        row["composite"][d] = {**c, "mean": c["mean_abs"]}
        row["raw"][d] = raw
    for row in table.values():
        cs = [c["mean"] for c in row["composite"].values() if c["mean"] is not None]
        row["score"] = float(np.mean(cs)) if cs else -1.0
    ranking = sorted(table.values(), key=lambda r: -r["score"])
    return dict(ranking=ranking, scenarios=scen, seeds=seeds, metrics=list(metrics),
                scale={f"{k}|{m}": v for (k, m), v in scale.items()})


def _cell(st):
    if not st or st.get("mean_abs") is None:
        return "-"
    lo, hi = st["ci95"]
    return f"{st['mean_abs']:.3f} [{lo:.3f}, {hi:.3f}]"


def markdown(agg, cfg, skipped, ens, values):
    out = ["# Realism ablation: which effects matter most\n\n",
           f"Backend `{cfg.ablation_backend}`, seeds {agg['seeds']}, scenarios: "
           + ", ".join(f"`{k}`" for k in agg["scenarios"]) + ".\n"
           + (f"Skipped (file missing): {', '.join(skipped)}.\n" if skipped else "") + "\n",
           "**How to read it.** Each number is the mean, over seeds and scenarios, of |delta| / scale: how much "
           "switching one effect changes a metric, as a fraction of that metric's own size in the scenario "
           "(scale = max(|mean full|, |ideal|)). Leave-one-out (LOO) = full realism minus that effect; add-one-in "
           "(AOI) = only that effect on top of the realism plumbing with every effect off. Brackets: 95% "
           "t-interval over seeds x scenarios. Deltas are paired by seed (independent named random streams). "
           "`realism` compares full with `realism: ideal`; `realism plumbing` compares every effect off with "
           "ideal (rates, estimator path and engine hygiene alone); `noise` drops the noise sources of the "
           "scorecard's physics-only rerun, so its row is the noise-driven share and the others are the "
           "physics.\n\n",
           "## Ranking\n\n| Rank | Effect | Field | Score | LOO composite | AOI composite |\n|---|---|---|---|---|---|\n"]
    for i, r in enumerate(agg["ranking"], 1):
        out.append(f"| {i} | {r['label']} | `{r['effect']}` | {r['score']:.3f} | {_cell(r['composite'].get('loo'))} | "
                   f"{_cell(r['composite'].get('aoi'))} |\n")
    for d, name in (("loo", "leave one out"), ("aoi", "add one in")):
        ms = agg["metrics"]
        out.append(f"\n## Per metric, {name} (normalised mean |delta| [95% CI])\n\n| Effect | "
                   + " | ".join(ms) + " |\n|" + "---|" * (len(ms) + 1) + "\n")
        for r in agg["ranking"]:
            if d in r["composite"]:
                out.append(f"| {r['label']} | " + " | ".join(_cell(r["metrics"][m].get(d)) for m in ms) + " |\n")
    out.append("\n## Metric values (mean over seeds) of the reference variants\n\n| Scenario | Variant | "
               + " | ".join(agg["metrics"]) + " |\n|" + "---|" * (len(agg["metrics"]) + 2) + "\n")
    for (k, v), mv in values.items():
        out.append(f"| `{k}` | {v} | " + " | ".join("-" if not math.isfinite(mv[m]) else f"{mv[m]:.4g}"
                                                      for m in agg["metrics"]) + " |\n")
    out.append(f"\nCompute: {ens['runs']} runs in {ens['wall_s']:.0f} s on {ens['workers']} workers "
               f"(sum of run times {ens['serial_sum_s']:.0f} s), mean CPU busy {ens['mean_busy_pct']:.0f}% of "
               f"{ens['hardware_threads']} threads (`runs/cpu.json`). {ens['failed']} runs exited non-zero (failed "
               "checks count as data: `checks_pass`).\n\nFigures: `ablation_ranked.png`, `ablation_heatmap_loo.png`, "
               "`ablation_heatmap_aoi.png`. Metric definitions: `modular_uav/evidence/flight_metrics.py`.\n")
    return "".join(out)


def run(cfg):
    from modular_uav.evidence import plots
    from modular_uav.evidence.ensemble import forwarded, run_many
    sims.require(cfg.ablation_backend)
    out = Path(cfg.output_folder)
    out.mkdir(parents=True, exist_ok=True)
    effs = [*EFFECT_FIELD, *EXTRA]
    labels = {name: name.replace("_", " ") for name in [*effs, "noise"]}
    scen = [s for s in cfg.ablation_scenarios if flown(s)[0].is_file()]
    skipped = [s for s in cfg.ablation_scenarios if s not in scen]
    seeds = [(cfg.seed or 0) + i for i in range(cfg.ablation_seeds)]
    runs = design(effs, seeds, scen)
    print(f"ablation: {len(effs)} effect switches {effs}, {len(seeds)} seeds, {len(scen)} scenarios "
          f"-> {len(runs)} runs on {cfg.ablation_backend}" + (f" (skipped, missing: {skipped})" if skipped else ""))
    base = forwarded(cfg)
    specs = []
    for r in runs:
        path, mission = flown(r["scenario"])
        stem = r["scenario"].removeprefix("scenarios/").replace(".yaml", "").translate(str.maketrans("/:", "__"))
        tag = r["variant"] if r["seed"] is None else f"{r['variant']}_s{r['seed']}"
        specs.append(dict(name=f"{stem}/{tag}", scenario=path.as_posix(), sim=cfg.ablation_backend,
                          overrides={**base, **mission, **r["overrides"], **({} if r["seed"] is None else {"seed": r["seed"]}),
                                     "save_log": True, "log_rate": 240},
                          out=str(out / "runs" / stem / tag), timeout=cfg.ensemble_timeout))

    def reduce(res):
        summary = res["summary"] or {"checks": {"run produced no summary": False}, "wall_s": res["wall_s"]}
        log = fm.load_log(res["logs"][0]) if res["logs"] else None
        m = fm.metrics(summary, log)
        if res["overrides"].get("seed", seeds[0]) != seeds[0]:          # keep logs of the first seed only
            for p in res["logs"]:
                Path(p).unlink(missing_ok=True)
        return m

    res = run_many(specs, cfg.ensemble_workers, out / "runs", cfg.ensemble_peak_rss_mb,
                   cfg.ensemble_mem_reserve_mb, on_done=reduce, reuse=cfg.ensemble_reuse, limit_min=cfg.ensemble_limit)
    rows = [dict(scenario=r["scenario"], variant=r["variant"], seed=r["seed"],
                 metrics=s["derived"] if "error" not in s["derived"] else {}, exit_code=s["exit_code"],
                 wall_s=s["wall_s"], out=s["out"]) for r, s in zip(runs, res)]
    agg = aggregate(rows, effs, METRICS, labels, floors=FLOORS)
    values = {}
    for k in scen:
        for v in ("ideal", "none", "full"):
            sel = [r["metrics"] for r in rows if r["scenario"] == k and r["variant"] == v and r["metrics"]]
            values[k, v] = {m: float(np.nanmean([x.get(m, math.nan) for x in sel]))
                            if sel and np.isfinite([x.get(m, math.nan) for x in sel]).any() else math.nan
                            for m in METRICS}
    ens = json.loads((out / "runs" / "ensemble.json").read_text())
    (out / "ablation.json").write_text(json.dumps(plain(dict(effects=effs, labels=labels, skipped=skipped,
                                                             backend=cfg.ablation_backend, ensemble=ens,
                                                             runs=rows, **agg)), indent=1) + "\n")
    (out / "ablation.md").write_text(markdown(agg, cfg, skipped, ens, values))
    lab = [r["label"] for r in agg["ranking"]]
    plots.ranked(agg["ranking"], out / "ablation_ranked.png", "What makes the most difference (larger = bigger effect)")
    for d, name in (("loo", "leave one out from full realism"), ("aoi", "add one in from every effect off")):
        rr = [r for r in agg["ranking"] if d in r["composite"]]
        ms = [m for m in METRICS if m != "wall_s"]                     # compute cost: in ablation.md, not here
        cell = [[(r["metrics"][m].get(d) or {}).get("mean_abs") for m in ms] for r in rr]
        plots.heatmap([r["label"] for r in rr], ms, [[math.nan if v is None else v for v in c] for c in cell],
                      out / f"ablation_heatmap_{d}.png", f"Normalised mean |delta| per metric, {name}")
    shutil.copy2(out / "runs" / "cpu.json", out / "cpu.json")
    print("ablation ranking: " + ", ".join(f"{l} ({r['score']:.3f})" for l, r in zip(lab, agg["ranking"])))
    print(f"ablation written: {out / 'ablation.md'}")
    return 0
