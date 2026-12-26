"""Experiments: small settings files that fly with any drone and any structure.

    python simulate.py --scenario scenarios/tetra/4.yaml --experiment without-air

The simulator's own lie in scenarios/experiments/, the user's in my_experiments/ at the top of the repository, which git ignores.
A file begins with its head, and then sets what it changes:

    # Without the air: No jets and no drag. What fails now is not the fault of the air.
    # Group: Change one thing
    aero: none

`# Only for: tiling` names the cages that it makes sense for. An experiment stands between the scenario and the flags. It may not
choose what flies: neither the drone nor the structure. One with `include` brings whole structures of its own instead.
"""
import re
from difflib import get_close_matches
from pathlib import Path

from modular_uav.config.fields import BY_NAME, FIELDS, ConfigError

ROOT = Path(__file__).resolve().parents[2]
FOLDER, OWN = ROOT / "scenarios" / "experiments", ROOT / "my_experiments"
# In the order of the menu. A file that is not listed comes after them
ORDER = ("dock-and-land", "circle", "path", "lose-motors",
         "without-air", "on-its-own", "neighbours-talk", "slow-motors", "no-position", "stiff-cages", "published-air", "large-modules",
         "one-module", "published-controller", "several-structures", "air-on-a-grid")
STRUCTURE = {"cage", "tiling", "layout", "size", "rows", "fill", "drone_scale", "fractal", "triangle_connect", "tilt", "box_size", "tetra_edge",
             "triangle_edge", "hex_edge", "dodeca_edge", "tile_edge", "prism_height", "cage_mass", "cage_rod_radius", "rod_wall", "strut_corners", "strut_radius",
             "strut_plate_radius", "cage_clearance", "cage_color"}
FIXED = {"drone", "experiment", *STRUCTURE, *(f.name for f in FIELDS if f.drone == "needed")}


def names():
    """The experiments that come with the simulator, in the order of the menu."""
    there = {p.stem for p in FOLDER.glob("*.yaml")}
    return [n for n in ORDER if n in there] + sorted(there - set(ORDER))


def own():
    """The user's experiments in my_experiments/."""
    return sorted(p.stem for p in OWN.glob("*.yaml"))


def path(name):
    """name: one of names(), one of own(), or the path of a YAML file."""
    if name.endswith((".yaml", ".yml")):
        return Path(name)
    shipped, mine = FOLDER / f"{name}.yaml", OWN / f"{name}.yaml"
    return mine if mine.is_file() and not shipped.is_file() else shipped


def _refuse(name, values):
    if fixed := [f.name for f in FIELDS if f.name in values and f.name in FIXED]:
        raise ConfigError(f"experiment {name} sets {', '.join(fixed)}, but an experiment flies with any drone and any structure: "
                          "choose those in a scenario file or with a flag")


def read(name):
    """{field: value} of an experiment."""
    from modular_uav.config.loader import read_yaml
    if not path(name).is_file():
        close = get_close_matches(name, [*names(), *own()], 1)
        raise ConfigError(f"no experiment {name}{f' (did you mean {close[0]}?)' if close else ''}: it is one of {', '.join([*names(), *own()])}, "
                          "or the path of a YAML file")
    values = read_yaml(path(name))
    _refuse(name, values)
    return values


def head(name):
    """What the comment at the top of the file says: {title, about, group, only_for}."""
    said, lines = {}, []
    for line in path(name).read_text().splitlines():
        if not line.startswith("#"):
            break
        key, colon, value = line.lstrip("# ").partition(":")
        if colon and key in ("Group", "Only for"):
            said[key] = value.strip()
        else:
            lines.append(line.lstrip("# ").strip())
    title, _, about = " ".join(lines).partition(":")
    return dict(title=title.strip() or name, about=about.strip(), group=said.get("Group", "Your own"),
                only_for=[c.strip() for c in said["Only for"].split(",")] if "Only for" in said else None)


def suits(name, cfg):
    """Refuse a structure that the experiment is not meant for."""
    cages = head(name)["only_for"]
    if cages and (cfg.include or cfg.cage not in cages):
        raise ConfigError(f"experiment {name} is only for {', '.join(cages)}, not for {'a world of several structures' if cfg.include else cfg.cage}")


def catalog():
    """The menu: [{key, title, about, group, own, values, brings_structure, only_for}], the user's own last. A file that does not load is left out."""
    out = []
    for name, mine in [(n, False) for n in names()] + [(n, True) for n in own() if n not in names()]:
        try:
            said, values = head(name), read(name)
        except (ConfigError, ValueError, OSError):
            continue
        out.append(dict(key=name, title=said["title"], about=said["about"], group=said["group"], own=mine, values=values,
                        brings_structure="include" in values, only_for=said["only_for"]))
    return out


def write(name, title, about, values, force=False):
    """Make my_experiments/<name>.yaml -> its path. The name becomes small letters, digits and hyphens."""
    from modular_uav.config.loader import convert, unknown
    from modular_uav.config.scenario_text import line
    key = re.sub(r"[^a-z0-9]+", "-", str(name).lower()).strip("-")[:48].strip("-")
    if not key:
        raise ConfigError("an experiment needs a name with letters or digits")
    if key in names():
        raise ConfigError(f"{key} comes with the simulator: choose another name for your experiment")
    if wrong := sorted(set(values) - set(BY_NAME)):
        raise ConfigError(f"unknown field(s) {unknown(wrong)}")
    _refuse(key, values)
    file, said = OWN / f"{key}.yaml", [" ".join(str(x).split()) for x in (title, about)]
    body = "".join(line(f.name, convert(f, values[f.name], key)) for f in FIELDS if f.name in values)
    if file.exists() and not force:
        raise ConfigError(f"my_experiments/{file.name} is there already")
    OWN.mkdir(exist_ok=True)
    file.write_text(f"# {(said[0] or key).replace(':', ',')}: {said[1]}\n# Group: Your own\n{body}")
    return file
