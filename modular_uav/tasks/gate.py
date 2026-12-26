"""task: gate. The milestone gate: every end-to-end scenario on every engine with every seed, in parallel.

    python simulate.py --scenario scenarios/realism/gate.yaml                       # all of it
    python simulate.py --scenario scenarios/realism/gate.yaml --engines mujoco --gate_scenarios "scenarios/tetra/*.yaml"
    python simulate.py --scenario scenarios/realism/gate.yaml --gate_variants base fail

Scenarios: the glob patterns of gate_scenarios (default scenarios/*/*.yaml: the layout files scenarios/<cage>/<layout>.yaml,
scenarios/world/*.yaml and scenarios/hover/*.yaml); masters and the files in
physics/, realism/ and showcase/ are always left out. A layout file (directly under box, tetra, triangle, hex,
dodeca or tiling) runs once per gate_variants entry (default base, circle, fail): base as the file is, circle with
`circle: true`, fail with `failure: true`; world/ and hover/ files run once. Every field set in the gate's scenario file or on its
command line (aero, realism, ...) is forwarded to every run (evidence/ensemble.py forwarded()).
A run passes when it exits 0 (every self-check passed). An engine that is not installed here is reported as not run,
unless its runs were flown elsewhere, copied into results/ and still hold. Outputs (output_folder): gate.md (passes per scenario and
engine, where engines or seeds disagree, the numbers with their range over the seeds, failing checks, compute time),
gate.json, cpu.json, runs/<engine>/<scenario>/stdout.log. Exit code 0 iff at least one run was made and all passed.
"""
import json
import re
import shutil
from collections import Counter
from pathlib import Path

from modular_uav.utils import results

ROOT = Path(__file__).resolve().parents[2]
EXCLUDE_DIRS = ("physics", "realism", "showcase", "experiments")   # showcase/: failures on purpose, flown for the story; experiments/: no structure
EXCLUDE_NAMES = ("master.yaml", "path.yaml")          # path.yaml: an example of a mission, not another layout
LAYOUT_CAGES = ("box", "tetra", "triangle", "hex", "dodeca", "tiling")
VARIANT_OVERLAYS = {"base": {}, "circle": {"circle": True}, "fail": {"failure": True}}   # flag each variant sets


def _default_patterns():
    from modular_uav.config.fields import BY_NAME
    return list(BY_NAME["gate_scenarios"].default)


DEFAULT_PATTERNS = _default_patterns()


def discover(patterns):
    """Scenario paths (relative to the code base root, sorted per pattern, no duplicates) the gate runs."""
    out = []
    for pat in patterns:
        for p in sorted(ROOT.glob(pat)):
            rel = p.relative_to(ROOT)
            if p.is_file() and rel.name not in EXCLUDE_NAMES and not set(rel.parts[1:-1]) & set(EXCLUDE_DIRS) \
                    and rel not in out:
                out.append(rel)
    return out


def _stem(p, variant=None):
    return p.with_suffix("").as_posix().removeprefix("scenarios/").replace("/", "_") + (f"_{variant}" if variant else "")


def is_layout(p):
    """True for scenarios/<cage>/<layout>.yaml of a docking cage: the files that have variants."""
    return len(p.parts) == 3 and p.parts[0] == "scenarios" and p.parts[1] in LAYOUT_CAGES


def expand(paths, variants):
    """[(path, variant or None, run folder name, label, overlay)] for the gate: a layout file once per variant
    (run folder <cage>_<layout>_<variant>, label `scenarios/box/3x3.yaml · fail`), any other file once."""
    bad = [v for v in variants if v not in VARIANT_OVERLAYS]
    if bad:
        raise ValueError(f"gate_variants: unknown {', '.join(bad)}; choose from {', '.join(VARIANT_OVERLAYS)}")
    out = []
    for p in paths:
        if is_layout(p):
            out += [(p, v, _stem(p, v), f"{p.as_posix()} \u00b7 {v}", dict(VARIANT_OVERLAYS[v])) for v in variants]
        else:
            out.append((p, None, _stem(p), p.as_posix(), {}))
    return out


NOT_A_NUMBER = "not a number"             # how a flight ends that blew up (physics/result.NotFinite)
NUMBERS = {                # what a run is compared on: (phase, value) in its summary, and its limit: a field or a number
    "hover cm": ("hover", "err_cm", "check_hover_cm"), "slot cm": ("hover", "slot_cm", "check_slot_cm"),
    "circle cm": ("circle", "err_cm", "check_circle_cm"), "path cm": ("path", "err_cm", "check_path_cm"), "final cm": ("final", "err_cm", "check_final_cm"),
    "tilt deg": ("failure", "max_tilt", 1.5)}


def limits(cfg):
    """{name: limit}, which says how large a difference counts."""
    return {name: getattr(cfg, limit) if isinstance(limit, str) else limit for name, (*_, limit) in NUMBERS.items()}


def numbers(summary):
    """{name: value} of one run, the worst of its missions. A phase the run never finished is left out."""
    logs = [m["log"] for m in (summary or {}).get("missions", [])]
    out = {name: [log[phase][key] for log in logs if key in log.get(phase, {})] for name, (phase, key, _) in NUMBERS.items()}
    return {name: max(values) for name, values in out.items() if values}


def why(summary):
    """What stopped a run, without the numbers in it: 'stuck: did not dock'. '' for one that flew to its end. A run that ends in
    a number that is none says so, also when that happened on the way home."""
    logs = [m["log"] for m in (summary or {}).get("missions", [])]
    if any(NOT_A_NUMBER in ((log.get(part) or {}).get("reason") or "") for log in logs for part in ("stopped", "home")):
        return NOT_A_NUMBER
    kinds = {re.sub(r"( by)? [\d.]+ .*|module \d+ ", "", log["stopped"]["reason"].split(",")[0]) for log in logs if log.get("stopped")}
    return "; ".join(sorted(kinds))


def spread(values):
    """'mean (lowest to highest)' over the seeds."""
    lo, hi = min(values), max(values)
    mean = f"{sum(values) / len(values):.2f}"
    return mean if len(values) == 1 else f"{mean} ({lo:.2f} to {hi:.2f})"


def disagreements(groups, engines, limits):
    """Lines on where the runs of one scenario contradict each other. groups: {(label, engine): [row]}.
    Numbers count as different when the engines' ranges over the seeds do not touch and their means are more than a
    tenth of the check's limit apart."""
    out = []
    for label in dict.fromkeys(label for label, _ in groups):
        runs = {e: groups[label, e] for e in engines if (label, e) in groups}
        passed = {e: sum(r["pass"] for r in rows) for e, rows in runs.items()}
        for e, rows in runs.items():
            if 0 < passed[e] < len(rows):
                bad = ", ".join(str(r["seed"]) for r in rows if not r["pass"])
                out.append(f"- `{label}` on {e}: passes {passed[e]} of {len(rows)} seeds (fails on {bad})")
        shares = {e: passed[e] / len(rows) for e, rows in runs.items()}
        if set(shares.values()) == {0.0, 1.0}:
            out.append(f"- `{label}`: " + ", ".join(f"{e} {'passes' if x else 'fails'}" for e, x in shares.items()))
        for name in NUMBERS:
            seen = {e: [r["numbers"][name] for r in rows if name in r["numbers"]] for e, rows in runs.items()}
            seen = {e: v for e, v in seen.items() if v}
            if len(seen) > 1:
                a, b = (min(seen.values(), key=lambda v: sum(v) / len(v)), max(seen.values(), key=lambda v: sum(v) / len(v)))
                if max(a) < min(b) and sum(b) / len(b) - sum(a) / len(a) > 0.1 * limits[name]:
                    out.append(f"- `{label}`, {name}: " + ", ".join(f"{e} {spread(v)}" for e, v in seen.items()))
    return out


def absent(not_run):
    """'240 runs on isaac', for the runs of engines that are not installed here."""
    return ", ".join(f"{n} runs on {e}" for e, n in Counter(r["sim"] for r in not_run).items())


def markdown(rows, not_run, engines, seeds, forwarded_fields, ens, limits):
    from modular_uav import __version__
    ok = sum(r["pass"] for r in rows)
    groups = {}
    for r in rows:
        groups.setdefault((r["label"], r["sim"]), []).append(r)
    away = Counter((r["label"], r["sim"]) for r in not_run)
    labels = list(dict.fromkeys(r["label"] for r in (*rows, *not_run)))
    speed = ens["serial_sum_s"] / ens["wall_s"] if ens["wall_s"] else float("nan")
    table = lambda head: f"| Scenario | {' | '.join(head)} |\n|---|{'---|' * len(head)}\n"      # noqa: E731
    out = ["# Gate\n\n",
           f"**{ok} of {len(rows)} runs passed**"
           + (f", and {absent(not_run)} were **not run**" if not_run else "")
           + f": {len(labels)} scenarios on {', '.join(engines)}, "
           + (f"seeds {', '.join(map(str, seeds))}" if len(seeds) > 1 else f"seed {seeds[0]}") + ". "
           "A run passes when every self-check passed (exit 0); the checks judge the true state.\n\n",
           *(f"Not run: {reason}.\n\n" for reason in sorted({r["not_run"] for r in not_run})),
           "Forwarded to every run: " + (", ".join(f"`{k}: {v}`" for k, v in forwarded_fields.items()) or "nothing")
           + " (fields set in the gate's scenario or command line).\n\n",
           f"Version {__version__}, commit {results.commit()}. {ens['reused']} results were unchanged and reused.\n\n",
           f"Compute: {ens['runs']} runs in {ens['wall_s']:.0f} s wall on {ens['workers']} parallel workers "
           f"(max {ens['max_concurrent']} at once, {ens['hardware_threads']} hardware threads); the run times add up to "
           f"{ens['serial_sum_s']:.0f} s, a {speed:.1f}x speed-up over running them one after another. Mean CPU busy "
           f"{ens['mean_busy_pct']:.0f}% over the whole window (`cpu.json`: per core and timeline). Peak memory per run "
           f"{ens['peak_rss_mb']:.0f} MB.\n\n",
           "## Passes\n\nPasses out of the seeds flown, and the mean compute time of a run.\n\n", table(engines)]
    for label in labels:
        cells = []
        for e in engines:
            g = groups.get((label, e))
            cell = [f"{sum(r['pass'] for r in g)}/{len(g)}, {sum(r['wall_s'] for r in g) / len(g):.0f} s"
                    + (" (timeout)" if any(r["timed_out"] for r in g) else "")] if g else []
            if n := away[label, e]:
                cell.append(f"{n} not run" if g else "not run")
            cells.append(", ".join(cell))
        out.append(f"| `{label}` | " + " | ".join(cells) + " |\n")
    out.append("\n## Where engines or seeds disagree\n\n"
               + ("\n".join(disagreements(groups, engines, limits)) or "Nowhere.") + "\n")
    out += ["\n## Numbers\n\nMean over the seeds, and the range. Errors are the true ones; tilt is the largest during "
            "the failure.\n\n", table(engines)]
    for label in labels:
        cells = []
        for e in engines:
            g = groups.get((label, e), [])
            seen = {name: [r["numbers"][name] for r in g if name in r["numbers"]] for name in NUMBERS}
            cells.append("<br>".join(f"{name} {spread(v)}" for name, v in seen.items() if v) or "-")
        out.append(f"| `{label}` | " + " | ".join(cells) + " |\n")
    bad = [r for r in rows if not r["pass"]]
    if bad:
        out.append("\n## Failures\n\n")
        for r in bad:
            lines = r["failing"] or ["(no FAIL line; last output:)"] + r["tail"]
            out.append(f"- `{r['label']}` on {r['sim']}, seed {r['seed']} (exit {r['exit_code']}):\n"
                       + "".join(f"  - {x}\n" for x in lines))
    return "".join(out)


def plan(cfg):
    """The flights of this gate, biggest first: the first one is the memory probe, and long ones started early balance the
    pool."""
    from modular_uav.config.loader import load
    from modular_uav.evidence.ensemble import forwarded, seeds
    runs = expand(discover(cfg.gate_scenarios), cfg.gate_variants)
    runs.sort(key=lambda r: (not r[0].as_posix().startswith("scenarios/world/"), -(ROOT / r[0]).stat().st_size))
    base, out = forwarded(cfg, skip=("seed",)), Path(cfg.output_folder)
    specs = [dict(name=f"{label} @ {e}, seed {n}", scenario=p.as_posix(), label=label, variant=v, sim=e, seed=n,
                  overrides={**base, **overlay, "seed": n}, out=str(out / "runs" / e / f"{stem}-seed{n}"),
                  timeout=cfg.ensemble_timeout)
             for n in seeds(cfg) for p, v, stem, label, overlay in runs for e in cfg.engines]
    if cfg._source["output_folder"] == "default":           # the runs live with every other answer, in results/runs/
        for s in specs:
            s["out"] = str(results.folder_for(load(["--scenario", s["scenario"], "--sim", s["sim"], *results.flags(s["overrides"])])))
    return specs


def run(cfg):
    from modular_uav.evidence.ensemble import forwarded, run_many, seeds
    out = Path(cfg.output_folder)
    out.mkdir(parents=True, exist_ok=True)
    specs = plan(cfg)
    if not specs:
        print(f"  [FAIL] gate: no scenario matches {cfg.gate_scenarios}")
        return 1
    base, engines, chosen = forwarded(cfg, skip=("seed",)), cfg.engines, seeds(cfg)
    print(f"gate: {len(specs) // (len(engines) * len(chosen))} scenarios x {engines} x seeds {chosen}, forwarding {base or 'nothing'}")
    res = run_many(specs, cfg.ensemble_workers, out / "runs", cfg.ensemble_peak_rss_mb, cfg.ensemble_mem_reserve_mb,
                   reuse=cfg.ensemble_reuse, limit_min=cfg.ensemble_limit)
    rows = [{**{k: r[k] for k in ("scenario", "variant", "label", "sim", "seed", "exit_code", "wall_s", "peak_rss_mb",
                                  "timed_out", "out")},
             "pass": r["exit_code"] == 0, "why": why(r["summary"]), "numbers": numbers(r["summary"]),
             "failing": [c["check"] for c in r["checks"] if not c["pass"]],
             "tail": r["stdout_tail"].splitlines()[-6:]} for r in res if "not_run" not in r]
    not_run = [{k: r[k] for k in ("scenario", "variant", "label", "sim", "seed", "not_run")} for r in res if "not_run" in r]
    ens = json.loads((out / "runs" / "ensemble.json").read_text())
    shutil.copy2(out / "runs" / "cpu.json", out / "cpu.json")
    (out / "gate.json").write_text(json.dumps(dict(forwarded=base, engines=engines, seeds=chosen, ensemble=ens,
                                                   runs=rows, not_run=not_run), indent=1, default=str) + "\n")
    (out / "gate.md").write_text(markdown(rows, not_run, engines, chosen, base, ens, limits(cfg)))
    ok = sum(r["pass"] for r in rows)
    passed = bool(rows) and ok == len(rows)
    print(f"\n  [{'PASS' if passed else 'FAIL'}] gate: {ok}/{len(rows)} runs passed"
          + (f", {absent(not_run)} not run" if not_run else "") + f" ({out / 'gate.md'})")
    return 0 if passed else 1
