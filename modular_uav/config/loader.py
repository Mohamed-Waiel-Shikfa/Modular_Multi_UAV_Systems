"""Build the run config: field defaults < drone file < scenario YAML < experiment < command line. What surrounds the drone (Field.grows) and
is set by none of them follows its size.

    cfg = load(["--scenario", "scenarios/box/3x3.yaml", "--sim", "mujoco"])

A scenario YAML is a flat mapping of field names (see fields.py / master.yaml).
Unknown keys and wrong types are errors, so a typo never silently falls back to a default.
"""
import argparse
import functools
import math
import shlex
import sys
from collections import Counter
from difflib import get_close_matches
from pathlib import Path
from types import SimpleNamespace

import yaml

from modular_uav.config import drones, experiments
from modular_uav.config import help as helpscreen
from modular_uav.config.fields import BY_NAME, FIELDS, GROUPS, ConfigError
from modular_uav.config.resolve import SELECTIONS, resolve, selection
from modular_uav.config.rules import FITTED
from modular_uav.config.validate import validate

NULLS = ("null", "none", "~")


def _boolean(v):
    if isinstance(v, bool):
        return v
    word = str(v).lower()
    if word in ("yes", "true", "t", "y", "1"):
        return True
    if word in ("no", "false", "f", "n", "0"):
        return False
    raise ValueError(f"expected true or false, got {v!r}")


def convert(f, v, where):
    """Coerce one value (from YAML or a CLI string) to the field's type."""
    if v is None or (f.nullable and isinstance(v, str) and v.lower() in NULLS):   # cage: none is a choice, not null
        if f.nullable:
            return None
        raise ConfigError(f"{where}: {f.name} cannot be null")
    try:
        if f.name == "fail_modules":
            items = [x for s in (v if isinstance(v, (list, tuple)) else [v])
                     for x in (str(s).replace(",", " ").split() if isinstance(s, str) else [s])]
            if list(items) == ["edge"]:                    # YAML `edge` or the flag `--fail_modules edge`
                return "edge"
            if list(items) == ["[]"]:
                return []
            ids = [int(x) for x in items]
            if any(isinstance(x, bool) or i != float(x) or i < 0 for i, x in zip(ids, items)):
                raise ValueError
            if len(ids) != len(set(ids)):
                raise ConfigError(f"{where}: fail_modules needs distinct module IDs")
            return sorted(ids)
        if f.kind == "bool":
            return _boolean(v)
        if f.name == "waypoints":                          # points, or their numbers one after the other
            points = [p if isinstance(p, (list, tuple)) else [p] for p in (v if isinstance(v, (list, tuple)) else [v])]
            out = [float(x) for p in points for w in p for x in str(w).strip("[]").replace(",", " ").split()]
            if not all(map(math.isfinite, out)):
                raise ValueError
            if len(out) % 3:
                raise ConfigError(f"{where}: waypoints needs three numbers a point: x, y and height")
            return out
        if f.kind == "list":
            # "3,3,3", "3 3 3", ["3,3,3"] (one quoted CLI word) and [3, 3, 3] all mean the same list
            items = [x for w in (v if isinstance(v, (list, tuple)) else [v])
                     for x in (str(w).replace(",", " ").split() if isinstance(w, str) else [w])]
            if f.name == "sim":
                items = list(dict.fromkeys(items))         # an engine named twice flies once
                if not items:
                    raise ConfigError(f"{where}: sim needs at least one engine")
            out = [f.elem_type(x) for x in items]
            if f.elem_type is int and any(float(x) != int(float(x)) for x in items):
                raise ValueError
            if f.name in SELECTIONS:
                selection(f.name, tuple(out))
                return [x.lower() for x in out]
            if f.choices and any(x not in f.choices for x in out):
                raise ConfigError(f"{where}: {f.name} entries must be from {', '.join(map(str, f.choices))}")
            return out
        if f.elem_type is int:
            if float(v) != int(float(v)):
                raise ValueError
            return int(float(v))
        out = f.elem_type(v)
    except ConfigError:
        raise
    except (ValueError, TypeError, OverflowError, argparse.ArgumentTypeError):
        raise ConfigError(f"{where}: {f.name} = {v!r} is not a valid {f.elem_type.__name__}"
                          + (" list" if f.kind == "list" else "")) from None
    if f.choices and out not in f.choices:
        raise ConfigError(f"{where}: {f.name} = {out!r}, choose from {', '.join(f.choices)}")
    return out


def unknown(names):
    """Names that are no field, each with the field that is written most like it."""
    like = {n: get_close_matches(n, BY_NAME, 1) for n in names}
    return ", ".join(f"{n} (did you mean {close[0]}?)" if close else n for n, close in like.items())


def read_yaml(path):
    """Scenario file -> {field: value}, checked against the registry."""
    path = Path(path)
    if not path.is_file():
        raise ConfigError(f"scenario file not found: {path}")
    data = yaml.safe_load(path.read_text()) or {}
    if not isinstance(data, dict):
        raise ConfigError(f"{path}: expected a mapping of field: value")
    if wrong := sorted(set(data) - set(BY_NAME)):
        raise ConfigError(f"{path}: unknown field(s) {unknown(wrong)} (see scenarios/master.yaml)")
    return {k: convert(BY_NAME[k], v, str(path)) for k, v in data.items()}


def read_drone(name):
    """({field: value} of a drone file, {field: value} of what follows from the drone's size). Both are empty for the default
    drone: its numbers are the defaults. Says in one line how much of another drone was worked out (config/describe.py)."""
    from modular_uav.config.describe import around, describe
    if name == drones.DEFAULT:
        return {}, {}
    d = describe(name)
    how = Counter(v["how"] for n, v in d.values.items() if BY_NAME[n].when != FITTED)          # the others act only in ideal physics
    if how["computed"]:                                                                           # else its file gives every one
        words = {"given": "given", "computed": "computed", "estimated": "estimated", "copied": "the same for every drone"}
        _note(f"note: {d.name}: of {how.total()} values, {', '.join(f'{how[k]} {w}' for k, w in words.items() if how[k])}. "
              f"The list: python simulate.py --task drone --drone {shlex.quote(name)}")
    return {k: v["value"] for k, v in d.values.items()}, around(d.weight, d.length)


@functools.lru_cache(maxsize=None)
def _note(text):
    """Once, however often this process loads the drone: the pages and task: results do it for every saved run."""
    print(text, file=sys.stderr)


def parser():
    p = argparse.ArgumentParser(
        prog="simulate.py", usage=helpscreen.USAGE, add_help=False,   # -h / --help: config/help.py
        description="Master script. Every field can come from a scenario YAML (--scenario) or a flag of the "
                    "same name; a flag wins over the file, the file wins over the default. "
                    "All fields with explanations: scenarios/master.yaml.",
        argument_default=argparse.SUPPRESS, allow_abbrev=False)
    p.add_argument("--scenario", metavar="YAML", help="scenario file, e.g. scenarios/box/3x3.yaml")
    p.add_argument("--print_config", action="store_true", help="print the merged config as YAML and exit")
    groups = {g: p.add_argument_group(g, about) for g, (_, about) in GROUPS.items()}
    for f in FIELDS:
        h = f"{f.help} (default: {f.default})".replace("%", "%%")
        kw = dict(help=h, metavar=f.elem_type.__name__.upper())
        if f.kind == "bool":
            kw.update(nargs="?", const="true", metavar="BOOL")     # --gui  or  --gui false
        elif f.name == "fail_modules":
            kw.update(nargs="+", metavar="ID")
        elif f.kind == "list" and f.name not in SELECTIONS:
            kw.update(nargs="+")
        elif f.choices:
            kw.update(metavar="{" + ",".join(f.choices) + "}")
        if f.name == "plume":
            kw.update(nargs="?", const="air")
        groups[f.group].add_argument(f"--{f.name}", **kw)
    return p


def load(argv=None):
    """Merged, validated config as a namespace with one attribute per field."""
    argv = list(sys.argv[1:] if argv is None else argv)
    if helpscreen.show(argv):
        sys.exit(0)
    flags = [w[2:].split("=")[0] for w in argv if w.startswith("--")]
    if wrong := [f for f in flags if f not in BY_NAME and f not in ("scenario", "print_config")]:
        sys.exit(f"config error: unknown flag(s) {unknown(wrong)}")
    args = vars(parser().parse_args(_join_selections(argv)))
    values = {f.name: f.default for f in FIELDS}
    try:
        source = {k: "default" for k in values}
        scenario = args.pop("scenario", None)
        printing = args.pop("print_config", False)
        from_file = read_yaml(scenario) if scenario else {}
        from_flags = {k: convert(BY_NAME[k], v, "command line") for k, v in args.items()}
        experiment = {**from_file, **from_flags}.get("experiment")
        from_experiment = experiments.read(experiment) if experiment else {}
        if "include" in from_experiment:                       # whole structures of its own: what the scenario says about its structure is not for them
            from_file = {k: v for k, v in from_file.items() if not BY_NAME[k].per_mission}
        drone = {**values, **from_file, **from_flags}["drone"]
        of_drone, grown = read_drone(drone)
        for found, name in ((grown, "default"), (of_drone, "drone"), (from_file, "scenario"), (from_experiment, "experiment"), (from_flags, "cli")):
            values.update(found)
            source.update(dict.fromkeys(found, name))
        cfg = SimpleNamespace(**values, scenario=scenario)
        cfg._source, cfg._given = source, dict(values)
        if experiment:
            experiments.suits(experiment, cfg)
        resolve(cfg)
        validate(cfg)
    except ConfigError as e:
        sys.exit(f"config error: {e}")
    if printing:
        print(dump(cfg))
        sys.exit(0)
    return cfg


def again(cfg, changes):
    """The same run with some settings changed. What followed from them (config/resolve.py) is worked out anew."""
    values = {**cfg._given, **changes}
    out = SimpleNamespace(**values, scenario=cfg.scenario)
    out._source, out._given = {**cfg._source, **dict.fromkeys(changes, "cli")}, values
    resolve(out)
    validate(out)
    return out


def derive(cfg, path):
    """Config of an included scenario: defaults < its file < the including file's own fields and the
    flags (`include` itself aside). Only a per_mission field can come from the included file: every other one
    has one value for the whole simulation."""
    values = {f.name: f.default for f in FIELDS}
    try:
        values.update(read_drone(cfg.drone)[1])
        own = read_yaml(path)
        values.update(own)
        given = {*own, *(name for name, source in cfg._source.items() if source != "default")}
        for f in FIELDS:
            if not f.per_mission or cfg._source.get(f.name, "default") != "default":
                values[f.name] = getattr(cfg, f.name)
        values["include"] = []
        out = SimpleNamespace(**values, scenario=str(path))
        resolve(out)
        validate(out)
    except ConfigError as e:
        sys.exit(f"config error: {path}: {e}")
    out._source = {f.name: "derived" if f.name in given else "default" for f in FIELDS}               # what nobody chose may still be raised (dock/mission.py, with_room)
    return out


def _join_selections(argv):
    """Join list words, -exclusions and points such as -1,0,1.5 before argparse treats them as flags."""
    out, i = [], 0
    while i < len(argv):
        flag = argv[i]
        if flag.removeprefix("--") not in (*SELECTIONS, "waypoints", "batch_values") or not flag.startswith("--"):
            out.append(flag)
            i += 1
            continue
        j = i + 1
        while j < len(argv) and not argv[j].startswith("--") and argv[j] != "-h":
            j += 1
        out.append(flag + "=" + ",".join(argv[i + 1:j]) if j > i + 1 else flag)
        i = j
    return out


def written(name, v):
    """A value as a file holds it: waypoints as points."""
    return [list(v[k:k + 3]) for k in range(0, len(v), 3)] if name == "waypoints" else v


def dump(cfg):
    """Config as flat YAML, in registry order."""
    return yaml.safe_dump({f.name: written(f.name, getattr(cfg, f.name)) for f in FIELDS}, sort_keys=False)
