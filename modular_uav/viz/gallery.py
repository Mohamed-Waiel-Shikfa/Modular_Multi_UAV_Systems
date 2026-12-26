"""The list of recorded runs behind the pages (task: replay with a replay_dir that holds many runs).

A run is a folder with replay.json and replay.bin (viz/export.py), or replay.xz when it is packed (viz/packed.py). `index(roots)` walks every root (any depth,
hidden folders skipped) and returns one entry per run, built from its manifest and its summary; the numbers are never read:

- how it ended: exit code 0 and every check passed; no summary: not checked. `end` says it in a phrase;
- what flew (`what`), what it did (`did`) and the changed settings worth a word (`notes`), from the run's own settings and
  never from the name of its scenario file;
- where it belongs: `group` (a cage, world, hover, realism, showcase, simulate or other), `layout` ("box/3x3") and
  `variant` (base, circle, path or fail). The story picks its flights by these (viz/story.py).

Entries are cached by (path, mtime, size) of replay.json, replay.bin and summary.json, so a re-scan of ~170 runs
only parses what changed. Thread-safe (the server is threaded).
"""
import json
import os
import re
import threading
from pathlib import Path

import yaml

from modular_uav.config import drones
from modular_uav.config.fields import BY_NAME
from modular_uav.config.ui import LABELS
from modular_uav.utils import results
from modular_uav.viz import packed

SKIP_DIRS = {"__pycache__", "node_modules", "vendor"}
_cache, _states, _lock = {}, {}, threading.Lock()


def is_run(folder):
    folder = Path(folder)
    return (folder / "replay.json").is_file() and packed.there(folder) is not None


def find_runs(root):
    """Run folders under root (root itself included), sorted by relative path."""
    root, out = Path(root), []
    for dirpath, dirnames, filenames in os.walk(root):
        dirnames[:] = sorted(d for d in dirnames if not d.startswith(".") and d not in SKIP_DIRS)
        if "replay.json" in filenames and packed.there(dirpath):
            out.append(Path(dirpath))
    return out


def run_id(i, rel, multi):
    """URL id of a run: its path relative to its root, prefixed by the root's index when there are several."""
    parts = ([str(i)] if multi else []) + ([] if rel == "." else [rel])
    return "/".join(parts) or "."


CAGES = ("box", "tetra", "triangle", "hex", "dodeca", "tiling")
GROUPS = CAGES + ("world", "hover", "realism", "showcase")
# ------------------------------------------------------------------ words: what flew, what it did, how it ended
PLURAL = {"box": "boxes", "tetra": "tetrahedra", "triangle": "triangles", "hex": "hexagons", "dodeca": "dodecahedra"}
TILINGS = {"3.4.6.4": "Rhombitrihexagonal tiling", "3.6.3.6": "Kagome tiling", "3.3.3.4.4": "Elongated tiling",
           "3.3.4.3.4": "Snub tiling", "4.8.8": "Octagon tiling", "4.6.12": "Dodecagon tiling", "3.12.12": "Dodecagon and triangle tiling",
           "4.4.4.4": "Square tiling", "3.3.3.3.3.3": "Triangle tiling", "6.6.6": "Hexagon tiling"}
PHYSICS = {"full": "real", "ideal": "ideal"}
MATTERS = {"drone", "controller", "realism", "air", "wind", "motors", "sensors", "joints"}     # groups of settings that change a flight


def what_flew(fields, n):
    """The structure in words, from the run's own settings and never from the name of its scenario file: '8 × 8 square'."""
    get = lambda k: fields.get(k, BY_NAME[k].default)                                                  # noqa: E731
    cage, layout, size = get("cage"), get("layout"), int(get("size") or 0)
    many = PLURAL.get(cage, f"{cage} cages")
    if get("include"):
        return f"{len(get('include'))} structures {'one after the other' if get('include_order') == 'in_turn' else 'at once'}"
    if get("task") == "hover" or n == 1:
        return "Bare drone" if cage == "none" else f"One {'tetrahedron' if cage == 'tetra' else 'dodecahedron' if cage == 'dodeca' else 'hexagon' if cage == 'hex' else cage}"
    if cage == "tiling":
        return TILINGS.get(get("tiling"), f"Tiling {get('tiling')}")
    if layout == "square":
        return f"{size} × {size} square"
    if layout == "rows":
        rows = [str(int(x)) for x in get("rows") or [n]]
        return f"Pair of {many}" if rows == ["2"] else f"Row of {rows[0]} {many}" if len(rows) == 1 else f"Rows of {', '.join(rows[:-1])} and {rows[-1]} {many}"
    shape = {"triangle": "Triangle", "rhombus": "Diamond", "hexagon": "Ring" if n in (6, 12) else "Flower",
             "pyramid": "Pyramid" if cage == "tetra" else "Stack"}.get(layout, str(layout).capitalize())
    return (f"{shape} of {n}" if shape in ("Triangle", "Pyramid") else f"{shape} of {n} {many}") + (", tilted rotors" if get("tilt") != "none" else "")


def what_it_did(fields, n, variant):
    """The mission in words: 'fly 2 laps'."""
    if fields.get("task") == "hover":
        return "hovers"
    if variant == "circle":
        laps = results.say(float(fields.get("laps") or 1))
        return f"dock and fly {laps} lap{'' if laps == '1' else 's'}"
    if variant == "path":
        points = sum(len(p) if isinstance(p, list) else 1 for p in fields.get("waypoints") or ()) // 3           # points in a file, numbers in a summary
        return f"dock and fly {'to a point' if points == 1 else f'a path of {points} points'}"
    if variant == "fail":
        failing, kept = fields.get("fail_modules"), 100 * float(fields.get("outage") or 0)
        many = isinstance(failing, list) and len(failing) != 1
        who = f"{len(failing)} of them" if isinstance(failing, list) else "one side"
        does = ("stop" if kept == 0 else "keep") + ("" if many else "s")
        return f"dock, then {who} {does}{f' {kept:.0f}% thrust' if kept else ''} for {results.say(float(fields.get('outage_t') or 0))} s"
    return "dock, hover and land"


def notes(fields, asked, text):
    """Settings worth a word next to the title: those given on the command line, and those of the scenario that change the
    physics or the control. text: the run's scenario.yaml, which lists what differs from the defaults. A run may have been asked
    for something that has left the simulator since."""
    given = {}
    for line in (text or "").splitlines():
        name, colon, _ = line.partition(":")
        if colon and name in BY_NAME and fields.get(name, BY_NAME[name].default) != BY_NAME[name].default:                # a world also lists usual values
            given[name] = fields[name]
    changed = {**{k: v for k, v in given.items() if k in results.FLIGHT_FIELDS}, **{k: v for k, v in asked.items() if k in BY_NAME}}
    keep = [k for k in changed if (k in asked and k not in ("size", "rows", "tiling", "fail_modules", "include_order", "waypoints")) or BY_NAME[k].group in MATTERS and k != "realism"]
    return [words for words in (_note(k, changed[k]) for k in keep) if words]


# Values that are clearer in words of their own. Empty: not worth a word, because real physics has it anyway
SAYS = {("aero", "none"): "without air", ("aero", "upstream"): "inherited air model", ("sensing", "onboard"): "", ("positioning", "none"): "without positioning",
        ("aero", "navier_stokes"): "air on a grid", ("wind", "dryden"): "outdoor gusts", ("wind", "mean"): "steady wind", ("wind", "off"): "without wind",
        ("controller", "decentralised"): "every module on its own", ("controller", "distributed"): "modules that share their errors",
        ("hover_controller", "stock"): "stock controller", ("motor_lag_comp", 0): "motor lag ignored",
        ("assembly_rate", "first"): "flown by one module's tilt", ("assembly_rate", "mean"): "flown by the average tilt"}


def _note(name, value):
    """A changed setting in words: 'hover after snap 1 s', 'without jets', 'Holybro X500 V2'."""
    if name == "drone":
        return drones.title(value)
    if not isinstance(value, list) and (name, value) in SAYS:
        return SAYS[name, value]
    label, unit = LABELS.get(name, name.replace("_", " ")).lower(), BY_NAME[name].unit
    values = [results.say(v) for v in (value if isinstance(value, list) else [value])]
    if values and all(v.startswith("-") and not v[1:2].isdigit() for v in values):              # effects taken out
        return "without " + " and ".join(v[1:].replace("_", " ") for v in values)
    return f"{label} {' '.join(values)}" + (f" {unit}" if unit else "")


# dock/mission.py gives a reason when it gives a flight up; this is what it looks like
GIVEN_UP = (("did not dock", "Never docked"), ("collided", "Collided"), ("hit the ground", "Hit the ground"), ("cage bent", "Cages bent too far"), ("upside down", "Turned over"), ("tipped over", "Tipped over"),
            ("lying on the floor", "Fell down"), ("left the lab", "Flew apart"), ("not a number", "Broke the simulation"),
            ("did not recover", "Did not recover"), ("did not land", "Did not land"), ("did not reach", "Did not climb"))


def given_up(summary):
    """The logs of the missions that were given up, first the one that was given up first."""
    logs = [m.get("log") or {} for m in (summary or {}).get("missions") or []]
    return sorted((log for log in logs if log.get("stopped")), key=lambda log: log["stopped"].get("t") or 0)


def way_home(summary):
    """What happened after a flight was given up, in a sentence or two; empty for one that was not."""
    out = []
    for log in given_up(summary):
        stopped, home = log["stopped"], log.get("home") or {}
        reason = re.sub(r"^(crashed|stuck|model limit): ", "", stopped["reason"] or "")
        out.append(f"Given up at {stopped['t']:.1f} s: {reason}.")
        if home:
            all_home = home["landed"] == home["of"]
            out.append("All modules flew home." if all_home else f"{int(home['landed'])} of {int(home['of'])} modules flew home.")
    return " ".join(out)


def how_it_ended(summary, variant):
    """One phrase for the result: 'Recovered', 'Never docked, 14 of 19 home'. Why it was given up decides, else the first check
    that failed."""
    if summary is None:
        return "Not checked"
    if verdict(summary):
        return "Recovered" if variant == "fail" else "Held"
    if lost := given_up(summary):
        said = next((words for word, words in GIVEN_UP if word in (lost[0]["stopped"]["reason"] or "")), "Given up")
        home, of = (sum(int((log.get("home") or {}).get(k) or 0) for log in lost) for k in ("landed", "of"))
        return said if not home else f"{said}, all home" if home == of else f"{said}, {home} of {of} home"
    failed = " ".join(k for k, ok in (summary.get("checks") or {}).items() if not ok)
    logs = [m.get("log") or {} for m in summary.get("missions") or []]
    worst = lambda phase, key: max((log[phase][key] for log in logs if key in log.get(phase, {})), default=0)          # noqa: E731
    given = (summary.get("provenance") or {}).get("settings") or {}
    share = lambda key, limit, usual: worst("hover", key) / (given.get(limit) or usual)                                # noqa: E731
    if "snapped" in failed:
        return "Never docked"
    if "assembly hovers" in failed:
        if not any("hover" in log for log in logs):
            return "Fell after docking"
        off = share("err_cm", "check_hover_cm", 5) > share("slot_cm", "check_slot_cm", 0.5)
        return f"{worst('hover', 'err_cm'):.0f} cm off target" if off else "Bent out of shape"
    for word, said in (("circle flown", "Left the circle"), ("path flown", "Left the path"), ("recovered", "Did not recover"), ("failure", "Nothing failed"),
                       ("final hover", "Did not settle again"), ("landed", "Landed badly"), ("position error", "Drifted away")):
        if word in failed:
            return said
    return "Stopped early"


def place_of(scenario):
    """(group, layout) of a run, from its scenario: scenarios/box/3x3.yaml is ('box', 'box/3x3'), and what is not in the library
    is ('other', its name)."""
    inside = re.search(r"scenarios/(.+)\.ya?ml$", str(scenario or ""))
    layout = inside[1] if inside else Path(str(scenario or "other")).stem
    group = layout.split("/")[0]
    return group if group in GROUPS and layout.count("/") == 1 else "other", layout


def variant_of(settings):
    """What the mission adds to docking and landing: fail, circle, path or base."""
    return "fail" if settings.get("failure") else "circle" if settings.get("circle") else "path" if settings.get("waypoints") else "base"


def label(e):
    """A run's own name on every page: "3 × 3 square, failure", with up to two of its changed settings, or the name it was
    given on the Fly page."""
    if e["group"] == "simulate":
        return e["what"]
    return ", ".join([e["what"], *{"circle": ["circle"], "path": ["path"], "fail": ["failure"]}.get(e["variant"], []), *e["notes"][:2]])


def verdict(s):
    """A summary (summary.json) -> pass True/False; no summary -> None."""
    if s is None:
        return None
    failed = not all((s.get("checks") or {}).values())
    return s["exit_code"] == 0 and not failed if s.get("exit_code") is not None else not failed


def _stamp(folder):
    out = []
    for file in (Path(folder) / "replay.json", packed.there(folder) or Path(folder) / "replay.bin", Path(folder) / "summary.json"):
        try:
            st = file.stat()
            out.append((st.st_mtime_ns, st.st_size))
        except OSError:
            out.append(None)
    return tuple(out)


def _settings(text):
    """{field: value} of a run's scenario.yaml, for runs without a summary."""
    try:
        found = yaml.safe_load(text) or {}
    except yaml.YAMLError:
        return {}
    return {k: v for k, v in found.items() if k in BY_NAME} if isinstance(found, dict) else {}


def entry(folder):
    """One run's gallery entry (cached); None if its manifest cannot be read."""
    folder = Path(folder)
    key = _stamp(folder)
    with _lock:
        hit = _cache.get(folder)
        if hit and hit[0] == key:
            return hit[1]
    try:
        man = json.loads((folder / "replay.json").read_text())
    except (OSError, ValueError):
        return None
    fields = man.get("fields") or {}
    run = next((f for f in (folder, folder.parent) if (f / "scenario.yaml").is_file()), None)
    if str(man.get("scenario") or "").endswith("scenario.yaml") and run is not None:
        # a run of the Fly page: its folder names it (with several engines, one replay per engine below it)
        group, layout = "simulate", f"simulate/{run.name}"
    else:
        group, layout = place_of(man.get("scenario"))
    try:
        text = (run / "scenario.yaml").read_text() if run else ""
    except OSError:
        text = ""
    summary, n = results.read_summary(folder), man.get("n")
    fields = {**fields, **_settings(text), **(((summary or {}).get("provenance") or {}).get("settings") or {})}
    variant = variant_of(fields)
    checks = (summary or {}).get("checks") or {}
    asked = {k: v for k, v in (((summary or {}).get("provenance") or {}).get("overrides") or {}).items() if k not in results.NAMED}
    e = dict(scenario=man.get("scenario"), sim=man.get("sim"), realism=man.get("realism"), n=n, frames=man.get("frames"),
             duration_s=man.get("duration_s"), wall_s=man.get("wall_s"),
             size_bytes=sum(x[1] for x in key[:2] if x), mtime=key[0][0] / 1e9 if key[0] else None, seed=fields.get("seed"),
             passed=verdict(summary), failed=[k for k, ok in checks.items() if not ok][:6], checks=len(checks),
             group=group, layout=layout, variant=variant, asked=asked, did=what_it_did(fields, n, variant),
             what=what_flew(fields, n),
             notes=notes(fields, asked, text), end=how_it_ended(summary, variant), why=way_home(summary))
    e["label"] = label(e)
    with _lock:
        _cache[folder] = (key, e)
    return e


def _status(folder, code):
    """results.status, worked out again only when the run or the code has changed."""
    key = _stamp(folder), code
    with _lock:
        hit = _states.get(folder)
    if not hit or hit[0] != key:
        hit = key, results.status(folder)
        with _lock:
            _states[folder] = hit
    return hit[1]


def index(roots):
    """Every run under the roots -> (entries [{id, folder, url, ...entry}], {id: folder})."""
    multi, entries, where, code = len(roots) > 1, [], {}, results.newest()
    for i, root in enumerate(roots):
        for folder in find_runs(root):
            e = entry(folder)
            if e is None:
                continue
            rid = run_id(i, folder.relative_to(root).as_posix(), multi)
            where[rid] = folder
            state, why = _status(folder, code)
            e = dict(e, state=state, stale_because=why[:3])
            entries.append(dict(id=rid, folder=str(folder), url=f"g/{rid}/", **e))
    return entries, where
