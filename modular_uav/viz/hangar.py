"""The drones of the Fly page (the routes /api/drone* and /api/parts of viz/api.py): which there are, what is known about each, and
new ones from parts or from typed numbers. A drone is named by its key, one of the simulator's own or of my_drones/. No path comes
from the browser. What a drone file means is in config/describe.py, how parts become one in config/parts.py.
"""
import copy
import functools
import json
import math
import re

import yaml

from modular_uav.config import drones, parts
from modular_uav.config.describe import OF_DRONE, TYPED, describe, report, to_yaml
from modular_uav.config.fields import ConfigError
from modular_uav.tasks.drone import shipped
from modular_uav.viz.jobs import slug

GROUPS = dict(palm="Palm size", racer="Racers", workhorse="Workhorses", heavy="Heavy lift")          # `kind` of a drone file


def keys():
    """Every drone by its key, the simulator's own first. One in my_drones/ with the name of a shipped one is never read."""
    shipped = drones.names()
    return shipped + [k for k in drones.own() if k not in shipped]


def known(name):
    """The report of a drone (describe.report), worked out once per state of its file."""
    path = drones.path(name)
    try:
        stamp = path.stat().st_mtime_ns
    except OSError:
        stamp = None
    return _known(name, stamp)


@functools.lru_cache(maxsize=64)
def _known(name, stamp):
    return report(describe(name))


def group(r):
    """Where a drone hangs. Its file says so, else: a racer pulls four times its weight and more, the others go by weight."""
    kg = r["facts"]["mass_kg"]
    return GROUPS[r["kind"] or ("racer" if r["facts"]["thrust_to_weight"] >= 4 else "palm" if kg < 0.5 else "workhorse" if kg < 4 else "heavy")]


def listed():
    """[{key, name, about, own, mass_kg, reach_m, arm, prop, group}], the simulator's own first, each part by weight. A file that cannot be
    read keeps its place, with `error` instead of numbers."""
    out = []
    for key in keys():
        own = key not in drones.names()
        try:
            r = known(key)
        except ConfigError as e:
            out.append(dict(key=key, name=drones.title(key), about="", own=own, error=str(e)))
            continue
        v = {x["name"]: x["value"] for x in r["values"]}
        out.append(dict(key=key, name=r["name"], about=r["about"], own=own, mass_kg=r["facts"]["mass_kg"], reach_m=r["facts"]["reach_m"], arm=v["drone_arm"], prop=v["prop_radius"],
                        group=group(r)))
    return sorted(out, key=lambda d: (d["own"], "error" in d, d.get("mass_kg", 0)))


# ------------------------------------------------------------------ a new one
FITS = math.sqrt(2)                              # two motors are this many arms apart, and no propeller may be wider


class Taken(ConfigError):
    """There is a drone of this name already."""


def mapping(body):
    """The mapping of a drone file (config/describe.py) from what the page sends: `yaml`, the text of one; `choice`, parts (config/parts.py); or
    `values` {setting: value, or {value, source}} over the drone `from`, if there is one, with the maker's test table as text in `bench`."""
    if isinstance(body.get("yaml"), str):
        try:
            data = yaml.safe_load(body["yaml"])
        except yaml.YAMLError as e:
            raise ConfigError(f"the file is not valid YAML: {' '.join(str(e).split())}") from None
        if not isinstance(data, dict):
            raise ConfigError("a drone file lists the values of a drone by name (docs/drones.md)")
    elif isinstance(body.get("choice"), dict):
        data = parts.assemble(body["choice"])
    else:
        start = body.get("from")
        if start is not None and start not in keys():
            raise ConfigError(f"no drone {start}")
        data = copy.deepcopy(drones.read(start)) if start else {}
        for name, v in (body.get("values") or {}).items():
            if name not in OF_DRONE:
                raise ConfigError(f"{name} is not a property of a drone")
            v = v if isinstance(v, dict) else {"value": v}
            data[name] = dict(value=v.get("value"), unit=OF_DRONE[name].unit, source=str(v.get("source") or f"Estimated. {TYPED}"))
        if str(body.get("bench") or "").strip():
            data["bench"] = table(body["bench"])
    if name := str(body.get("name") or "").strip()[:60]:
        data = {"name": name, **{k: v for k, v in data.items() if k != "name"}}
    return data


def table(text):
    """The maker's test table as text -> `bench` of a drone file. First the columns with their units, then the rows. The voltage is a column, or a line of its
    own: `16 V`."""
    lines, bench = [line.strip() for line in text.splitlines() if line.strip()], dict(source="Data sheet. The maker's test table, typed on the Fly page.")
    volts = [m for line in lines if (m := re.fullmatch(r"(?:voltage\W*)?([\d.]+)\s*V?", line, re.I))]
    if volts:
        bench["voltage"] = float(volts[0][1])
        lines.remove(volts[0][0])
    if not lines or not re.match(r"[a-zA-Z]", lines[0]):
        raise ConfigError("the first line of the test table names its columns, such as: throttle %, thrust g, current A, speed RPM")
    bench["columns"] = [" ".join(c.split()) for c in re.split(r"[,;|\t]|\s{2,}", lines[0]) if c.strip()]
    bench["rows"] = [[float(x) for x in re.findall(r"-?\d+(?:\.\d+)?(?:e-?\d+)?", line, re.I)] for line in lines[1:]]
    if "voltage" not in bench and not any(c.startswith("voltage") for c in bench["columns"]):
        raise ConfigError("the test table does not say its voltage: add a line such as 16 V, or a column voltage V")
    return bench


def check(body):
    """{"ok", "report", "yaml", "bench": where the thrust is from} | {"ok": false, "error"}."""
    try:
        data = mapping(body)
        r = report(describe(data))
    except ConfigError as e:
        said = str(e).removeprefix("this drone: ")
        return dict(ok=False, error=f"{said[:1].upper() if '_' not in said.split()[0] else said[:1]}{said[1:]}{'' if said.endswith('.') else '.'}")
    return dict(ok=True, report=r, yaml=to_yaml(data), bench=str((data.get("bench") or {}).get("source") or ""))


def save(body):
    """my_drones/<name>.yaml -> {"key", "report"}. Never a drone of the simulator, and one of the user's only with `force`."""
    name = str(body.get("name") or "").strip()[:60]
    key = slug(name, "")
    if not key:
        raise ConfigError("Give the drone a name with letters or digits.")
    if key in {slug(x) for k in drones.names() for x in (k, drones.title(k))}:
        raise Taken(f"{name} comes with the simulator. Choose another name.")
    file = drones.OWN / f"{key}.yaml"
    if file.exists() and not body.get("force"):
        raise Taken(f"There is already a drone called {drones.title(key)}.")
    out = check(body)
    if not out["ok"]:
        raise ConfigError(out["error"])
    drones.OWN.mkdir(exist_ok=True)
    kept = isinstance(body.get("yaml"), str) and yaml.safe_load(body["yaml"]).get("name") == name                      # a file that is only opened keeps its comments
    file.write_text(body["yaml"] if kept else f"# {file.name}: {name}, made on the Fly page.\n\n{out['yaml']}")
    return dict(key=key, report=known(key))


def tested(key, *folders):
    """The newest test of a drone (task: drone) below `folders` that tested the numbers it has today, else the one that came with the simulator, or None."""
    now = {v["name"]: v["value"] for v in known(key)["values"]}
    for file in sorted((f for folder in folders for f in folder.glob("*/drone.json")), key=lambda f: -f.stat().st_mtime):
        try:
            found = json.loads(file.read_text())
            if found["report"]["key"] == key and {v["name"]: v["value"] for v in found["report"]["values"]} == now:
                return found
        except (OSError, ValueError, KeyError, TypeError):
            continue
    came = shipped().get(key) if key in drones.names() else None
    same = lambda a, b: all(map(same, a, b)) if isinstance(a, list) else math.isclose(a, b, rel_tol=2e-3)              # noqa: E731
    return came if came and came["values"].keys() == now.keys() and all(same(now[k], v) for k, v in came["values"].items()) else None


@functools.lru_cache(maxsize=1)
def library():
    """config/parts.py, and with every frame the parts that make a good drone of it, `with`: {motor, propeller, battery}. So a frame that is picked flies."""
    lib = parts.library()
    for frame in lib["frames"]:
        frame["with"] = _good(frame, lib)
    return lib


def _good(frame, lib):
    """The first of all sets that lifts twice its weight, the most usual first: motors a quarter and the battery three tenths of the weight, propellers
    that nearly touch, and a motor and a propeller that their maker tested together."""
    pairs, sets = {(t["motor"], t["propeller"]) for t in lib["tests"]}, []
    for q in lib["propellers"]:
        wide = q["diameter_mm"] / (FITS * frame["arm_mm"])
        for m in lib["motors"] if 0.6 < wide < 1 else ():
            for b in lib["batteries"]:
                if m["cells"][0] <= b["cells"] <= m["cells"][1]:
                    total = frame["mass_g"] + frame["electronics_g"] + 4 * m["mass_g"] + b["mass_g"]
                    odd = abs(4 * m["mass_g"] / total - 0.25) + abs(b["mass_g"] / total - 0.3) + 0.5 * abs(wide - 0.85) - 0.2 * ((m["id"], q["id"]) in pairs)
                    sets.append((odd, dict(motor=m["id"], propeller=q["id"], battery=b["id"])))
    for _, some in sorted(sets, key=lambda x: x[0]):
        try:
            if report(describe(parts.assemble(dict(frame=frame["id"], **some))))["facts"]["thrust_to_weight"] >= 2:
                return some
        except ConfigError:
            continue
    return None
