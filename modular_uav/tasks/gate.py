"""task: gate. The milestone gate (spec section 12): every end-to-end scenario on every backend, in parallel.

    python simulate.py --scenario scenarios/realism/gate.yaml                       # all, both backends
    python simulate.py --scenario scenarios/realism/gate.yaml --gate_backends mujoco --gate_scenarios "scenarios/tetra/*.yaml"
    python simulate.py --scenario scenarios/realism/gate.yaml --gate_variants base fail

Scenarios: the glob patterns of gate_scenarios (default scenarios/*/*.yaml: the layout files scenarios/<cage>/<layout>.yaml,
scenarios/world/*.yaml and scenarios/hover/*.yaml); masters, physics/, realism/, showcase/ files and the
benchmark/report/scalability studies are always left out. A layout file (directly under box, tetra, triangle, hex,
dodeca or tiling) runs once per gate_variants entry (default base, circle, fail): base as the file is, circle with
`circle: true`, fail with `failure: true`; world/ and hover/ files run once. Every field set in the gate's scenario file or on its
command line (aero, realism, seed, ...) is forwarded to every run (benchmarks/ensemble.py forwarded()).
A run passes when it exits 0 (every self-check passed). Outputs (output_folder): gate.md (pass table per scenario
x backend, failing check lines, wall times, CPU proof), gate.json, cpu.json, runs/<backend>/<scenario>/stdout.log.
Exit code 0 iff every run passed.
"""
import json
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
EXCLUDE_DIRS = ("physics", "realism", "studies", "showcase")   # showcase/: failures on purpose, run for the gallery
EXCLUDE_NAMES = ("master.yaml", "benchmark.yaml", "report.yaml", "scalability.yaml",
                 "controller-options.yaml")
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


def legacy_runs(patterns):
    """An old variant path in gate_scenarios (scenarios/box/3x3/fail.yaml, no glob hit) runs that one variant of
    its layout file, under the same run folder name as before."""
    from modular_uav.config.loader import legacy_scenario
    out = []
    for pat in patterns:
        old = None if any(ROOT.glob(pat)) else legacy_scenario(ROOT / pat)
        if old:
            out += expand([Path(old[0]).relative_to(ROOT)], [Path(pat).stem])
    return out


def markdown(rows, backends, forwarded_fields, ens):
    ok = sum(r["pass"] for r in rows)
    speed = ens["serial_sum_s"] / ens["wall_s"] if ens["wall_s"] else float("nan")
    out = ["# Gate\n\n",
           f"**{ok} / {len(rows)} runs passed** ({len(rows) // max(1, len(backends))} scenarios x {', '.join(backends)}). "
           "A run passes when every self-check passed (exit 0); the checks judge the true state.\n\n",
           "Forwarded to every run: " + (", ".join(f"`{k}: {v}`" for k, v in forwarded_fields.items()) or "nothing")
           + " (fields set in the gate's scenario or command line).\n\n",
           f"Compute: {ens['runs']} runs in {ens['wall_s']:.0f} s wall on {ens['workers']} parallel workers "
           f"(max {ens['max_concurrent']} at once, {ens['hardware_threads']} hardware threads); the run times add up to "
           f"{ens['serial_sum_s']:.0f} s, a {speed:.1f}x speed-up over running them one after another. Mean CPU busy "
           f"{ens['mean_busy_pct']:.0f}% over the whole window (`cpu.json`: per core and timeline). Peak memory per run "
           f"{ens['peak_rss_mb']:.0f} MB.\n\n",
           "| Scenario | " + " | ".join(backends) + " |\n|---|" + "---|" * len(backends) + "\n"]
    by = {(r["label"], r["sim"]): r for r in rows}
    for s in dict.fromkeys(r["label"] for r in rows):
        cells = []
        for b in backends:
            r = by.get((s, b))
            cells.append("-" if r is None else f"{'PASS' if r['pass'] else 'FAIL'} {r['wall_s']:.0f} s"
                         + (" (timeout)" if r["timed_out"] else ""))
        out.append(f"| `{s}` | " + " | ".join(cells) + " |\n")
    bad = [r for r in rows if not r["pass"]]
    if bad:
        out.append("\n## Failures\n\n")
        for r in bad:
            lines = r["failing"] or ["(no FAIL line; last output:)"] + r["tail"]
            out.append(f"- `{r['label']}` on {r['sim']} (exit {r['exit_code']}):\n"
                       + "".join(f"  - {x}\n" for x in lines))
    return "".join(out)


def run(cfg):
    from modular_uav.benchmarks.ensemble import forwarded, run_many
    out = Path(cfg.output_folder)
    out.mkdir(parents=True, exist_ok=True)
    runs = expand(discover(cfg.gate_scenarios), cfg.gate_variants) + legacy_runs(cfg.gate_scenarios)
    if not runs:
        print(f"  [FAIL] gate: no scenario matches {cfg.gate_scenarios}")
        return 1
    # biggest first: the first run is the memory probe, and long runs started early balance the pool
    runs.sort(key=lambda r: (not r[0].as_posix().startswith("scenarios/world/"), -(ROOT / r[0]).stat().st_size))
    base = forwarded(cfg)
    print(f"gate: {len(runs)} scenarios x {cfg.gate_backends}, forwarding {base or 'nothing'}")
    specs = [dict(name=f"{label} @ {b}", scenario=p.as_posix(), label=label, variant=v, sim=b,
                  overrides={**base, **overlay}, out=str(out / "runs" / b / stem), timeout=cfg.ensemble_timeout)
             for p, v, stem, label, overlay in runs for b in cfg.gate_backends]
    res = run_many(specs, cfg.ensemble_workers, out / "runs", cfg.ensemble_peak_rss_mb, cfg.ensemble_mem_reserve_mb)
    rows = [dict(scenario=r["scenario"], variant=r["variant"], label=r["label"], sim=r["sim"], exit_code=r["exit_code"], pass_=r["exit_code"] == 0,
                 wall_s=r["wall_s"], peak_rss_mb=r["peak_rss_mb"], timed_out=r["timed_out"],
                 failing=[c["check"] for c in r["checks"] if not c["pass"]],
                 tail=r["stdout_tail"].splitlines()[-6:], out=r["out"]) for r in res]
    for r in rows:
        r["pass"] = r.pop("pass_")
    ens = json.loads((out / "runs" / "ensemble.json").read_text())
    shutil.copy2(out / "runs" / "cpu.json", out / "cpu.json")
    (out / "gate.json").write_text(json.dumps(dict(forwarded=base, backends=cfg.gate_backends, ensemble=ens,
                                                   runs=rows), indent=1, default=str) + "\n")
    (out / "gate.md").write_text(markdown(rows, cfg.gate_backends, base, ens))
    ok = sum(r["pass"] for r in rows)
    print(f"\n  [{'PASS' if ok == len(rows) else 'FAIL'}] gate: {ok}/{len(rows)} runs passed ({out / 'gate.md'})")
    return 0 if ok == len(rows) else 1
