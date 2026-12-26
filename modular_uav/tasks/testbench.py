"""task: testbench. The same tests for every version of the simulator, compared with the last accepted one.

    python simulate.py --scenario scenarios/realism/testbench.yaml                                 # everything
    python simulate.py --scenario scenarios/realism/testbench.yaml --gate_scenarios "scenarios/tetra/*.yaml"      # a part
    python simulate.py --scenario scenarios/realism/testbench.yaml --testbench_accept true         # make this the accepted state

Runs the scorecard (published measurements of single effects) and the gate (every structure, engine and seed; then once
more under realism: ideal) as they are, and keeps their reports in scorecard/, gate/ and gate-ideal/ of output_folder.
testbench.json holds what counts of them; testbench.md compares it with ACCEPTED, the file of the last accepted version.
Flights are compared seed by seed: the same seed draws the same noise, so a difference comes from the change and not
from luck.

Got worse: a measurement that left its band, or a flight that passes with fewer seeds. Exit code 0 iff nothing did.
Only what both versions ran is compared, so a part of the tests can be repeated on its own.
"""
import copy
import json
from pathlib import Path

from modular_uav import sims
from modular_uav.evidence.ensemble import refuse_if_long, saved
from modular_uav.tasks import gate, scorecard
from modular_uav.utils import results

ACCEPTED = Path(__file__).resolve().parents[2] / "docs" / "dev" / "realism" / "accepted.json"
IDEAL = ", ideal"


def condense(card, flown, ideal):
    """What is compared, from scorecard.json and the two gate.json: {measurements: {name: ...}, flights: {label: {engine:
    {seed: {pass, why, <number>: value}}}}}. The label of an ideal flight ends in IDEAL."""
    from modular_uav import __version__
    keep = ("value", "low", "high", "band", "unit", "pass", "source")
    flights = {}
    for runs, end in ((flown["runs"], ""), (ideal["runs"], IDEAL)):
        for r in runs:
            label = r["label"].removeprefix("scenarios/").replace(".yaml", "").replace(" ·", "") + end
            flights.setdefault(label, {}).setdefault(r["sim"], {})[str(r["seed"])] = {
                "pass": r["pass"], "why": r["why"], **{k: round(v, 3) for k, v in r["numbers"].items()}}
    return dict(version=__version__, commit=results.commit(), forwarded=flown["forwarded"],
                measurements={r["name"]: {k: r[k] for k in keep} for r in card if r["status"] == "measured"},
                flights={label: dict(sorted(by.items())) for label, by in sorted(flights.items())})


def write(state, path):
    """One line per measurement and per structure and engine, so that a new accepted state reads well in a diff."""
    line = lambda x: json.dumps(x, ensure_ascii=False)                                                    # noqa: E731
    measured = ",\n".join(f"  {line(k)}: {line(v)}" for k, v in state["measurements"].items())
    flights = ",\n".join(f"  {line(label)}: {{\n" + ",\n".join(f"   {line(e)}: {line(x)}" for e, x in by.items()) + "\n  }"
                         for label, by in state["flights"].items())
    head = "".join(f" {line(k)}: {line(state[k])},\n" for k in ("version", "commit", "forwarded"))
    path.write_text(f'{{\n{head} "measurements": {{\n{measured}\n }},\n "flights": {{\n{flights}\n }}\n}}\n')


def pairs(new, old):
    """[(label, engine, seeds both flew, new runs, old runs)]"""
    out = []
    for label, by in new["flights"].items():
        for engine, runs in by.items():
            before = old["flights"].get(label, {}).get(engine, {})
            if seeds := [s for s in runs if s in before]:
                out.append((label, engine, seeds, runs, before))
    return out


def compare(new, old, limits):
    """{better, worse, moved, otherwise: [line], numbers: {name: (flights, mean before, mean after, mean change)}}. moved:
    every seed went the same way, by more than a tenth of the check's limit on average. otherwise: failed before and now, but
    for another reason. A flight that blows up now and did not before is worse, even if it never passed."""
    out = dict(better=[], worse=[], moved=[], otherwise=[])
    for name, m in new["measurements"].items():
        was = old["measurements"].get(name)
        if was and m["pass"] is not None and m["pass"] != was["pass"]:
            out["better" if m["pass"] else "worse"].append(
                f"measurement `{name}`: {was['value']:.3g} → {m['value']:.3g} {m['unit'] or ''}, band {m['band']}")
    changes = {}
    for label, engine, seeds, a, b in pairs(new, old):
        after, before = (sum(x[s]["pass"] for s in seeds) for x in (a, b))
        if after != before:
            out["better" if after > before else "worse"].append(
                f"`{label}` on {engine}: passes {before} → {after} of {len(seeds)} seeds")
        blown = [s for s in seeds if a[s].get("why") == gate.NOT_A_NUMBER != b[s].get("why")]
        if blown:
            out["worse"].append(f"`{label}` on {engine}: ends in a number that is none, seeds {', '.join(blown)}")
        turned = {(b[s]["why"] or "a check", a[s]["why"] or "a check") for s in seeds if s not in blown
                  and not a[s]["pass"] and not b[s]["pass"] and a[s].get("why", "") != b[s].get("why", a[s].get("why", ""))}
        out["otherwise"] += [f"`{label}` on {engine}: {was} → {now}" for was, now in sorted(turned)]
        for name in gate.NUMBERS:
            if name in ("hover cm", "slot cm") and label.removesuffix(IDEAL).endswith((" circle", " fail")):
                continue                                     # the same first part of the flight as in `base`
            both = [(b[s][name], a[s][name]) for s in seeds if name in a[s] and name in b[s]]
            changes.setdefault(name, []).extend(both)
            steps = [y - x for x, y in both]
            if steps and (min(steps) > 0 or max(steps) < 0) and abs(sum(steps)) / len(steps) > 0.1 * limits[name]:
                x, y = (sum(v) / len(both) for v in zip(*both))
                out["moved"].append((abs(y - x) / limits[name], f"`{label}` on {engine}, {name}: {x:.2f} → {y:.2f}"))
    out["moved"] = [text for _, text in sorted(out["moved"], reverse=True)]
    mean = lambda v: sum(v) / len(v)                                                                      # noqa: E731
    out["numbers"] = {name: (len(v), mean([x for x, _ in v]), mean([y for _, y in v]), mean([y - x for x, y in v]))
                      for name, v in changes.items() if v}
    return out


def passes(state, cases):
    """{(ideal, engine): 'passed/flown'} over the given pairs()."""
    out = {}
    for label, engine, seeds, *runs in cases:
        key = label.endswith(IDEAL), engine
        ok, n = out.get(key, (0, 0))
        out[key] = ok + sum(runs[state][s]["pass"] for s in seeds), n + len(seeds)
    return {key: f"{ok}/{n}" for key, (ok, n) in sorted(out.items())}


def markdown(new, old, found):
    cases = pairs(new, old)
    bullets = lambda lines: "".join(f"- {x}\n" for x in lines) or "Nothing.\n"                            # noqa: E731
    after, before = passes(0, cases), passes(1, cases)
    out = ["# Test bench\n\n",
           f"**{len(found['worse'])} got worse, {len(found['better'])} got better.** Before: {old['version']} "
           f"{old['commit'] or ''}. Now: {new['version']} {new['commit'] or ''}. Compared: {len(cases)} of "
           f"{sum(map(len, old['flights'].values()))} accepted cases of one structure, mission and engine, seed by seed.\n\n",
           "## Got worse\n\n", bullets(found["worse"]), "\n## Got better\n\n", bullets(found["better"]),
           "\n## Fail for another reason\n\n", bullets(found["otherwise"]),
           "\n## Flights that pass\n\n| | " + " | ".join(e + IDEAL * ideal for ideal, e in after) + " |\n|---|" + "---|" * len(after) + "\n",
           "| Before | " + " | ".join(before[e] for e in after) + " |\n| Now | " + " | ".join(after.values()) + " |\n",
           "\n## Errors in flight\n\nMeans over every flight that got that far in both versions.\n\n",
           "| | Flights | Before | Now | Change |\n|---|---|---|---|---|\n",
           *(f"| {name} | {n} | {x:.2f} | {y:.2f} | {d:+.2f} |\n" for name, (n, x, y, d) in found["numbers"].items()),
           "\n## Published measurements\n\n| | Band | Before | Now |\n|---|---|---|---|\n"]
    for name, m in new["measurements"].items():
        was = old["measurements"].get(name)
        cell = lambda x: "-" if x is None else f"{x['value']:.3g}" + {True: "", False: " **outside**", None: ""}[x["pass"]]     # noqa: E731
        band = f"{m['band'][0]:g} to {m['band'][1]:g}" if m["band"] else "-"
        out.append(f"| {name}, {m['unit']} | {band} | {cell(was)} | {cell(m)} |\n")
    out += ["\n## Moved most\n\nEvery seed went the same way, by more than a tenth of the check's limit.\n\n",
            bullets(found["moved"][:30])]
    if len(found["moved"]) > 30:
        out.append(f"\n{len(found['moved']) - 30} more in `testbench.json`.\n")
    return "".join(out)


def run(cfg):
    out = Path(cfg.output_folder)
    ideal = scorecard.entry_cfg(cfg, {"realism": "ideal"})
    ideal._source = {**cfg._source, "realism": "scenario"}   # so that the gate hands it on to every flight
    parts = {"scorecard": (scorecard, copy.copy(cfg)), "gate": (gate, copy.copy(cfg)), "gate-ideal": (gate, ideal)}
    for name, (_, part) in parts.items():
        part.output_folder = str(out / name)
    flights = [s for task, part in parts.values() if task is gate for s in gate.plan(part)]
    refuse_if_long([s for s in flights if not sims.missing(s["sim"]) and not (cfg.ensemble_reuse and saved(s))],
                   cfg.ensemble_limit, cfg.ensemble_workers, cfg.ensemble_peak_rss_mb, cfg.ensemble_mem_reserve_mb)
    for name, (task, part) in parts.items():
        result = out / name / f"{name.removesuffix('-ideal')}.json"
        result.unlink(missing_ok=True)
        task.run(part)
        if not result.is_file():
            return 1                                         # no scenario matched: the gate said so
        parts[name] = json.loads(result.read_text())
    new, not_run = condense(*parts.values()), parts["gate"]["not_run"] + parts["gate-ideal"]["not_run"]
    write(new, out / "testbench.json")
    worse = 0
    if ACCEPTED.is_file():
        old = json.loads(ACCEPTED.read_text())
        found = compare(new, old, gate.limits(cfg))
        (out / "testbench.md").write_text(markdown(new, old, found))
        worse = len(found["worse"])
        print(f"\n  [{'FAIL' if worse else 'PASS'}] test bench: {worse} got worse, {len(found['better'])} got better, "
              f"against {old['version']} {old['commit'] or ''} ({out / 'testbench.md'})")
        for line in found["worse"]:
            print(f"    worse: {line}")
    if cfg.testbench_accept:
        if not_run or cfg.scorecard_only or cfg._source["gate_scenarios"] == "cli":
            print("  [FAIL] not accepted: an accepted state needs every engine, structure and measurement")
            return 1
        write(new, ACCEPTED)
        print(f"  accepted: {ACCEPTED.name} now holds {new['version']} {new['commit'] or ''}. Redraw the README's figures with\n"
              "  python -m modular_uav.evidence.readme_figures")
        return 0
    return 1 if worse else 0
