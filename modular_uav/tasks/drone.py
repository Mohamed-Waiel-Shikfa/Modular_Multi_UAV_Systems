"""task: drone. What a drone file says and what follows from it, then whether such a drone flies.

    python simulate.py --task drone --drone holybro_x500_v2
    python simulate.py --task drone --drone my_drones/mine.yaml --drone_test none          # only the table, no flight

The table groups every number by where it comes from (config/describe.py) and puts the hover beside what the maker promises. Then
it flies, realism: full, with the seeds of `seeds`:

  1. a hover of the bare drone and a docking of two in box cages, on every engine of `engines` that is installed;
  2. the same docking on the first engine with one uncertain number changed at a time (VARY). An estimate decides the result
     when fewer of these flights pass than without the change, or all of them where they did not, and then it is worth a measurement.

<output_folder>/drone.json keeps all of it for the Fly page: {version, report, flights, estimates, advice}. The exit code is 0 when every flight
of part 1 passes.

The drones that come with the simulator bring the result of this test along, in modular_uav/drones/tested.json: {name: {version, values, flights,
estimates, advice}}. After a change of their numbers, fly it again:

    python -m modular_uav.tasks.drone                                                      # all of them, 1 to 4 minutes each
    python -m modular_uav.tasks.drone holybro_x500_v2                                      # only this one
"""
import json
import sys
import textwrap
from itertools import takewhile
from pathlib import Path
from statistics import median

from modular_uav import __version__, sims
from modular_uav.config import describe, drones, load
from modular_uav.evidence.ensemble import forwarded, run_many
from modular_uav.utils.results import say

# What a flight with realism: full feels of a drone: (settings, in words, factors, how to know better, whether a computed value is uncertain
# too). What comes from a maker's test table is good; what comes from a list of parts or a formula is not.
VARY = (
    (("drone_mass",), "the weight", (0.85, 1.15), "Put it on a scale, with its battery.", True),
    (("drone_inertia",), "the inertia", (0.5, 2), "Measure it with two strings and a stopwatch (docs/drones.md).", True),
    (("rotor_kf",), "the thrust at a rotor speed", (0.7, 1.4), "Read the rotor speed in hover from the motor controller, or find the maker's test table.", False),
    (("rotor_km",), "the torque of a propeller", (0.5, 2), "Find a test table of the motor that lists the torque.", False),
    (("motor_tau_rise",), "the delay of a motor", (0.5, 2), "Record the rotor speed while the throttle jumps from below to above hover.", True),
    (("motor_fall_coeff",), "how fast a motor slows down", (0.5, 2), "Record the rotor speed while the throttle drops.", True),
    (("motor_slew_max",), "how fast a motor can speed up", (0.5, 2), "Record the rotor speed while the throttle jumps from nothing to full.", True),
    (("rotor_inertia_jr",), "the inertia of a rotor", (0.5, 2), "Weigh a propeller and a motor.", True),
    (("aero_rotor_drag_kd", "drag_frame_area"), "the drag of the air", (0.5, 2), "Fly level at a steady speed and read the tilt (docs/drones.md).", True),
    (("imbalance_mue",), "the imbalance of the propellers", (0.5, 2), "Nobody publishes it. Balance the propellers.", True),
    (("battery_r0", "battery_r1"), "the resistance of the battery", (0.5, 2), "Read the battery's voltage at two currents.", True),
    (("battery_idle_current",), "the current of the electronics", (0.5, 2), "Read the current with the motors off.", True),
    (("imu_gyro_lpf_hz", "imu_acc_lpf_hz"), "the filters of the motion sensor", (0.5, 2), "Look them up in the settings of the flight controller.", False))


def uncertain(report):
    """The rows of VARY that nobody has measured on this drone."""
    v = {x["name"]: x for x in report["values"]}
    return [row for row in VARY if any(v[n]["trust"] not in describe.SURE and (row[4] or v[n]["trust"] != "Derived") for n in row[0])]


# ------------------------------------------------------------------ the table
def _number(x):
    return "[" + ", ".join(map(_number, x)) + "]" if isinstance(x, (list, tuple)) else say(x) if isinstance(x, (bool, str)) or x is None else f"{x:.4g}"


def table(r):
    """What the terminal shows of a report."""
    f, out = r["facts"], []
    guess = next(v["how"] for v in r["values"] if v["name"] == "rotor_max_thrust") == "estimated"
    ideal = [v["name"] for v in r["values"] if v["ideal"]]
    out.append(f"{r['name']}: weighs {f['mass_kg']:.3g} kg with its battery, {200 * f['reach_m']:.3g} cm from tip to tip")
    out.append(f"  pushes up to {f['mass_kg'] * f['thrust_to_weight']:.3g} kg, {f['thrust_to_weight']:.2g} times its weight{' (an estimate, because the file has no test table)' if guess else ''}")
    out.append(f"  hovers at {100 * f['hover_throttle']:.0f} % throttle, {f['hover_rpm']:.0f} RPM and {f['hover_current_a']:.3g} A, "
               f"for {f['hover_min']:.3g} min on a full battery flown empty")
    out += [f"  {c['label']}: the maker says {c['maker']:g} {c['unit']}, here it is {c['here']:.3g} {c['unit']}" for c in r["claims"]]
    words = dict(given="from the maker, a measurement or the flight software", computed="computed from the test table, the parts or other values",
                 estimated="estimated", copied="the same for every drone, copied from the Crazyflie 2.x")
    listed = lambda pairs: textwrap.fill(", ".join(f"{k}: {_number(v)}" for k, v in pairs), 140, initial_indent="  ", subsequent_indent="  ")      # noqa: E731
    for how, count in r["counts"].items():
        own = [x for x in r["values"] if x["how"] == how and not x["ideal"]]
        if count:
            out.append(f"\n{count} {words[how]}:")
        if how == "copied" and own:                              # they all have the same source
            out.append(listed((x["name"], x["value"]) for x in own))
            continue
        for x in own:
            out.append(f"  {x['name']:24s} {_number(x['value']):>37s} {x['unit'] or '':17s} {textwrap.shorten(' '.join(x['source'].split()), 82, placeholder=' ...')}")
    out.append(f"\nOnly for flights without realism: {', '.join(ideal)}")
    if r["length"] != 1 or r["weight"] != 1:
        out.append(f"\nIt reaches {r['length']:.3g} times as far as the Crazyflie 2.x and weighs {r['weight']:.3g} times as much. So around it, unless you set them:")
        out.append(listed(r["around"].items()))
    return "\n".join(out + [f"\nnote: {n}" for n in r["notes"]])


# ------------------------------------------------------------------ the flights
def plan(cfg, report):
    """Every flight: [spec of evidence/ensemble.py with `what`: hover, dock or the row and factor of VARY]."""
    engines = [e for e in cfg.engines if not sims.missing(e)] or [cfg.engines[0]]
    asked = {**forwarded(cfg, skip=("seed", "seeds", "engines")), "drone": cfg.drone, "realism": "full", "print_every": 0}
    value, out = {x["name"]: x["value"] for x in report["values"]}, Path(cfg.output_folder) / "runs"

    def flight(what, name, sim, seed, **more):
        return dict(what=what, name=f"{name}, {sim}, seed {seed}", scenario=None if what == "hover" else "scenarios/box/pair.yaml", sim=sim,
                    overrides={**asked, "seed": seed, **more}, out=str(out / f"{name}-{sim}-{seed}".replace(" ", "-")), timeout=cfg.ensemble_timeout)
    specs = [flight("hover", "hover", e, s, task="hover", cage="none") for e in engines for s in cfg.seeds]
    specs += [flight("dock", "two dock", e, s) for e in engines for s in cfg.seeds]
    if cfg.drone_test == "all":
        for row in uncertain(report):
            for k in row[2]:
                changed = {n: [k * x for x in value[n]] if isinstance(value[n], (list, tuple)) else k * value[n] for n in row[0]}
                specs += [flight((row[0][0], k), f"{row[0][0]} x {k:g}", engines[0], s, **changed) for s in cfg.seeds]
    return specs


def judge(cfg, report, results):
    """{flights, estimates, advice} from the flown specs."""
    passed = lambda what, engine=None: [r["exit_code"] == 0 for r in results if r["what"] == what and engine in (None, r["sim"])]      # noqa: E731
    first, flights, estimates, advice = results[0]["sim"], [], [], []
    for what, phase in (("hover", "final"), ("dock", "hover")):
        off = [m["log"][phase]["err_cm"] for r in results if r["what"] == what for m in (r["summary"] or {}).get("missions", []) if phase in m["log"]]
        flights.append(dict(what=what, passed=sum(passed(what)), of=len(passed(what)), error_cm=round(median(off), 2) if off else None))
    usual, value = sum(passed("dock", first)), {x["name"]: x for x in report["values"]}
    for names, words, factors, better, _ in uncertain(report) if cfg.drone_test == "all" else ():
        changes = [dict(factor=k, passed=sum(passed((names[0], k))), of=len(passed((names[0], k)))) for k in factors]
        worst, best = min(changes, key=lambda c: c["passed"]), max(changes, key=lambda c: c["passed"])
        helps = usual < best["of"] == best["passed"]                          # not all dock as described, and with another value all do
        matters = helps or worst["passed"] < usual
        estimates.append(dict(name=names[0], names=list(names), label=words, value=value[names[0]]["value"], unit=value[names[0]]["unit"], changes=changes, matters=matters))
        if helps:
            advice.append(f"{words[0].upper()}{words[1:]} decides: with {best['factor']:g} times the value all {best['of']} dock, and as described {usual}. {better}")
        elif matters:
            advice.append(f"{words[0].upper()}{words[1:]} decides: with {worst['factor']:g} times the value only {worst['passed']} of {worst['of']} dock. {better}")
    return dict(flights=flights, estimates=estimates, advice=advice)


def run(cfg):
    report = describe.report(describe.describe(cfg.drone))
    print(table(report))
    out = Path(cfg.output_folder)
    out.mkdir(parents=True, exist_ok=True)
    found = dict(version=__version__, report=report, flights=[], estimates=[], advice=[])
    if cfg.drone_test != "none":
        specs, done = plan(cfg, report), []
        print(f"\n{len(specs)} flights, a few seconds each and several at a time", flush=True)

        def tell(r):
            done.append(r)
            print(f"flight {len(done)} of {len(specs)}: {r['name']}: {'passed' if r['exit_code'] == 0 else 'failed'}", flush=True)
        results = run_many(specs, cfg.ensemble_workers, out / "runs", cfg.ensemble_peak_rss_mb, cfg.ensemble_mem_reserve_mb, verbose=False,
                           on_done=tell, reuse=cfg.ensemble_reuse)
        found |= judge(cfg, report, results)
        words = dict(hover="hovers", dock="two of them dock, hover and land")
        print()
        for x in found["flights"]:
            off = "" if x["error_cm"] is None else f", {x['error_cm']:g} cm off"
            print(f"  [{'PASS' if x['passed'] == x['of'] else 'FAIL'}] {words[x['what']]}: {x['passed']} of {x['of']} flights{off}")
        for e in found["estimates"]:
            print(f"         {e['label']:32s} " + "    ".join(f"x {c['factor']:<4g} {c['passed']} of {c['of']}" for c in e["changes"]) + ("    decides" if e["matters"] else ""))
        for line in found["advice"] or ["No uncertain number decides whether two of them dock."] * (cfg.drone_test == "all"):
            print(f"  {line}")
    (out / "drone.json").write_text(json.dumps(found, indent=1) + "\n")
    return 0 if all(x["passed"] == x["of"] for x in found["flights"]) else 1


# ------------------------------------------------------------------ the results that the simulator's own drones bring along
RECORD = drones.FOLDER / "tested.json"


def shipped():
    """{drone: its test}, as written by keep."""
    return json.loads(RECORD.read_text()) if RECORD.is_file() else {}


def keep(name, found, file=RECORD):
    """Puts the test of one drone into the record, a line for each drone."""
    kept = {**(json.loads(file.read_text()) if file.is_file() else {}),
            name: dict(version=found["version"], values={v["name"]: v["value"] for v in found["report"]["values"]}, **{k: found[k] for k in ("flights", "estimates", "advice")})}
    file.write_text("{\n" + ",\n".join(f"{json.dumps(k)}: {json.dumps(kept[k])}" for k in sorted(kept)) + "\n}\n")


def main(argv):
    """argv: names of drones, then settings such as --ensemble_workers 4."""
    from modular_uav.tasks import run as start  # with a folder for the results
    names = list(takewhile(lambda word: not word.startswith("--"), argv))
    worst = 0
    for name in names or drones.names():
        cfg = load(["--task", "drone", "--drone", name, *argv[len(names):]])
        worst = max(worst, start(cfg))
        keep(name, json.loads((Path(cfg.output_folder) / "drone.json").read_text()))
    return worst


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
