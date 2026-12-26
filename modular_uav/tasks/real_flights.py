"""task: real_flights. Replays recorded flights of a real drone and reports how far the simulator drifts from them.

    python simulate.py --scenario scenarios/realism/real_flights.yaml

Data and protocol: Busetto et al. 2025, arXiv 2512.14450 (evidence/recordings.py, evidence/prediction.py). Every case of
`flights_cases` is one variant of the simulator (keys in scenarios/realism/real_flights.yaml), flown on every engine of
`engines` that is installed. Nothing in it is random, so there are no seeds. Outputs in output_folder: real_flights.json,
real_flights.md, real_flights.png (error against time, next to the paper's models). Exit code 0 when every case ran.
"""
import json
import os
from pathlib import Path

import numpy as np
import yaml

from modular_uav import sims
from modular_uav.evidence import prediction, recordings
from modular_uav.evidence.prediction import NAMES
from modular_uav.utils.run_summary import plain

REGISTRY = Path(__file__).resolve().parents[2] / "scenarios" / "realism" / "real_flights.yaml"
UNITS = dict(position="m", velocity="m/s", attitude="rad", rate="rad/s")
SHOWN = (1, 10, 50)                                  # samples ahead, as in the paper's table
# Table 5 of the paper: mean error of position, velocity, attitude and turn rate, each after 1, 10 and 50 samples.
PAPER = {"Naive": ((.0143, .1430, .6797), (.0329, .3182, 1.4749), (.0071, .0692, .3041), (.0796, .3596, .8837)),
         "Physics": ((.0013, .0126, .1269), (.0080, .0570, .5781), (.0011, .0205, .2544), (.0796, .3596, .8837)),
         "Residual": ((.0032, .0305, .1712), (.0116, .0890, .5720), (.0022, .0331, .2268), (.1138, .5949, .9005)),
         "Phys+Res": ((.0016, .0166, .1119), (.0092, .0613, .5556), (.0027, .0376, .2306), (.0912, .4880, .5979)),
         "LSTM": ((.0079, .0390, .2572), (.0247, .1175, .7407), (.0066, .0372, .2325), (.1021, .4292, 1.2407))}
MEANING = {"Naive": "nothing changes", "Physics": "thrust fitted, turn rate held", "Residual": "neural network",
           "Phys+Res": "Physics corrected by a neural network", "LSTM": "neural network with memory"}
PEAK_MB = 900                                        # memory of one process


def cases(cfg):
    return list(cfg.flights_cases) or yaml.safe_load(REGISTRY.read_text())["flights_cases"]


def horizon(cfg):
    return round(cfg.flights_horizon * cfg.freq)


def scored(flights, guesses, stride):
    """The errors of one predictor, over all windows and, when none is left out, also as the paper takes them."""
    out = dict(errors=prediction.errors(flights, guesses))
    if stride == 1:
        out["as_published"] = prediction.errors(flights, guesses, stacked=True)
    return out


def fly(job):
    """One case on one engine -> its line of the report."""
    case, cfg, stride, ahead = job
    commands = case.get("commands", False)
    flights = [recordings.benchmark(name, cfg.flights_folder, raw=commands) for name in recordings.TEST]
    guesses = [prediction.predict(cfg, f, ahead, stride, case.get("attitude", "simulated"), commands) for f in flights]
    out = dict(name=case["name"], about=case["about"], engine=cfg.sim, windows=sum(len(g["start"]) for g in guesses),
               **scored(flights, guesses, stride))
    if commands:
        miss = np.concatenate([(g["rpm"] - f.speed[g["start"][:, None] + np.arange(1, ahead + 1)] / prediction.RPM).ravel()
                               for f, g in zip(flights, guesses)])
        out["rotor_speed_error"] = float(np.sqrt((miss ** 2).mean()))
    return out


def jobs(cfg, fitted):
    from modular_uav.tasks.scorecard import entry_cfg
    out = []
    for engine in sims.present(cfg.engines):
        for case in cases(cfg):
            changes = {**(case.get("set") or {}), **{k: fitted[k] for k in case.get("fit", [])}, "sim": engine}
            out.append((case, entry_cfg(cfg, changes), max(cfg.flights_stride, case.get("stride", 1)), horizon(cfg)))
    return out


def fly_all(todo, cfg):
    from modular_uav.evidence.ensemble import SINGLE_THREAD, mem_available_kb, pool_size
    n = min(len(todo), pool_size(len(os.sched_getaffinity(0)), mem_available_kb(), PEAK_MB * 1024,
                                 int(cfg.ensemble_mem_reserve_mb * 1024), cfg.ensemble_workers))
    if n == 1:
        return [_told(fly(job)) for job in todo]
    import multiprocessing as mp
    from concurrent.futures import ProcessPoolExecutor
    os.environ.update(SINGLE_THREAD)                                  # inherited by the spawned workers
    with ProcessPoolExecutor(n, mp_context=mp.get_context("spawn")) as pool:
        return [_told(r) for r in pool.map(fly, todo)]


def _told(r):
    print(f"  {r['engine']}, {r['name']}: {100 * r['errors']['position'][-1]:.1f} cm at the end", flush=True)
    return r


# ------------------------------------------------------------------ the report
def _table(head, rows):
    return "\n".join(["| " + " | ".join(head) + " |", "|" + "---|" * len(head),
                      *("| " + " | ".join(row) + " |" for row in rows)]) + "\n\n"


def _cm(r):
    return f"{100 * r['errors']['position'][-1]:.1f}"


def markdown(out):
    flown, ahead = out["cases"], out["horizon"]
    engines = list(dict.fromkeys(r["engine"] for r in flown))
    first, end = [r for r in flown if r["engine"] == engines[0]], f"after {ahead:g} s"
    held = next((r for r in first if r["name"] == "turn rate held"), None)
    text = ["# Recorded flights\n\n",
            f"{end.capitalize()} the simulated drone is {_cm(first[0])} cm from the real one"
            + (f", and {_cm(held)} cm when, as in the benchmark's own physics model, turning is not predicted" if held else "")
            + f". The real one moved {_cm(out['unchanged'])} cm in that time.\n\n"]
    full = [r for r in flown if "as_published" in r]
    if full:
        at = [h for h in SHOWN if h <= len(full[0]["errors"]["position"])]
        head = ["Model", *(f"{n}, {UNITS[n]}, h={h}" for n in NAMES for h in at)]
        rows = [[f"{k} ({MEANING[k]})", *(f"{v[i][SHOWN.index(h)]:.4f}" for i in range(4) for h in at)] for k, v in PAPER.items()]
        rows += [[f"**{label}**", *(f"{r['as_published'][n][h - 1]:.4f}" for n in NAMES for h in at)]
                 for label, r in (("Naive, computed here", out["unchanged"]),
                                  *((f"Simulator, {r['name']}, {r['engine']}", r) for r in full))]
        text += ["## Next to the benchmark's models\n\nMean error h samples of 10 ms ahead, over every window of the three test "
                 "flights, taken as the paper takes it. The first five lines are the paper's.\n\n", _table(head, rows)]
    text += [f"## One effect at a time\n\nMean error {end}.\n\n",
             _table(["Case", "What it is", *(f"Position, cm, {e}" for e in engines), "Velocity, m/s", "Attitude, rad"],
                    [[r["name"], r["about"], *(_cm(q) for q in flown if q["name"] == r["name"]),
                      *(f"{r['errors'][n][-1]:.3f}" for n in ("velocity", "attitude"))] for r in first]
                    + [["the recording itself", "its accelerometer and gyro, integrated", *([_cm(out["sensors"])] * len(engines)),
                        *(f"{out['sensors']['errors'][n][-1]:.3f}" for n in ("velocity", "attitude"))]])]
    text += [f"{r['name']}: the rotor speeds are off by {r['rotor_speed_error']:.0f} RPM (root mean square).\n\n"
             for r in first if "rotor_speed_error" in r]
    text += ["## The drone file and the training flights\n\n",
             _table(["Setting", "Drone file", "Read from the training flights"],
                    [[k, *(np.array2string(np.asarray(x), precision=3) for x in (out["drone"][k], v))] for k, v in out["fitted"].items()])]
    if out["tilting"]:
        text.append(f"Torque below 2 Hz that the rotors' thrust does not explain, on the test flights: the tilting moment read from the "
                    f"training flights accounts for {100 * out['tilting']:.0f} % of it.\n\n")
    best, other = out["orders"][:2]
    text.append(f"Motor order: ours explains {100 * dict(out['orders'])[(0, 1, 2, 3)]:.0f} % of the fast changes of the turn rate. The best "
                f"of all 24 orders is {[k + 1 for k in best[0]]} with {100 * best[1]:.0f} %, the next one reaches {100 * other[1]:.0f} %.\n")
    return "".join(text)


def chart(out, path):
    """Error against time ahead: the simulator's cases as lines, the paper's models as points."""
    from modular_uav.evidence.plots import INK2, SERIES, _plt
    plt = _plt()
    fig, axes = plt.subplots(1, 3, figsize=(12, 4.4), constrained_layout=True)
    engine = out["cases"][0]["engine"]
    by_name = {r["name"]: r for r in out["cases"] if r["engine"] == engine}
    lines = [(out["unchanged"], "nothing changes", INK2, "--")]
    lines += [(by_name[name], label, SERIES[k], "-") for k, (name, label) in enumerate((
        ("as it is", "simulator, as it is"), ("turn rate held", "simulator, turn rate held"),
        ("tilting moment and inertia fitted", "simulator, tilting moment and inertia fitted"))) if name in by_name]
    for ax, name in zip(axes, NAMES):
        for r, label, colour, style in lines:
            y = r["errors"][name]
            ax.plot(out["dt"] * np.arange(1, len(y) + 1), y, style, color=colour, label=label)
        for model, marker in (("Physics", "o"), ("Phys+Res", "D")):
            ax.plot([h * out["dt"] for h in SHOWN], PAPER[model][NAMES.index(name)], marker, color=INK2, markersize=8,
                    markerfacecolor="white" if marker == "D" else INK2, label=f"paper, {model}", clip_on=False, zorder=5)
        ax.set(title=f"{name.capitalize()} error, {UNITS[name]}", xlabel="time ahead, s", xlim=(0, out["horizon"]))
        top = max(r["errors"][name][-1] for r, *_ in lines[:1] + lines[2:])
        ax.set_ylim(0, 1.6 * top)                                      # the simulator as it is leaves the panel
    fig.legend(*axes[0].get_legend_handles_labels(), loc="outside lower center", ncols=3)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def run(cfg):
    folder = Path(cfg.output_folder)
    folder.mkdir(parents=True, exist_ok=True)
    commands = any(case.get("commands") for case in cases(cfg))      # everything is fetched here, before the workers start
    train = [recordings.benchmark(name, cfg.flights_folder) for name in recordings.TRAIN]
    test = [recordings.benchmark(name, cfg.flights_folder, raw=commands) for name in recordings.TEST]
    fitted, ahead, stride = prediction.fit(cfg, train), horizon(cfg), cfg.flights_stride
    todo = jobs(cfg, fitted)
    if not todo:
        raise SystemExit("real_flights: none of `engines` is installed here")
    print(f"real_flights: {len(todo)} cases -> {folder}/", flush=True)
    reference = lambda f: scored(test, [f(x, ahead, stride) for x in test], stride)
    out = dict(horizon=cfg.flights_horizon, dt=1 / cfg.freq, unchanged=reference(prediction.unchanged),
               sensors=reference(prediction.from_sensors), fitted=fitted, drone={k: getattr(cfg, k) for k in fitted},
               tilting=prediction.tilting_share(cfg, fitted, test), orders=prediction.motor_orders(train), cases=fly_all(todo, cfg))
    (folder / "real_flights.json").write_text(json.dumps(plain(out), indent=1) + "\n")
    (folder / "real_flights.md").write_text(markdown(out))
    chart(out, folder / "real_flights.png")
    print(markdown(out).split("\n\n")[1])
    print(f"real_flights written: {folder / 'real_flights.md'}")
    return 0
