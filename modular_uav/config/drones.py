"""Drone files: one YAML file per drone. docs/drones.md explains how to write one, describe.py works out what it leaves out.

The simulator's own drones lie in modular_uav/drones/, the user's in my_drones/ at the top of the repository, which git ignores.
The default drone's file holds the defaults of its settings (fields.of_drone).
"""
from pathlib import Path

import yaml

FOLDER = Path(__file__).resolve().parents[1] / "drones"
OWN = FOLDER.parents[1] / "my_drones"
DEFAULT = "crazyflie"


def names():
    """The drones that come with the simulator."""
    return sorted(p.stem for p in FOLDER.glob("*.yaml"))


def own():
    """The user's drones in my_drones/."""
    return sorted(p.stem for p in OWN.glob("*.yaml"))


def path(name):
    """name: one of names(), one of own(), or the path of a YAML file."""
    if name.endswith((".yaml", ".yml")):
        return Path(name)
    shipped, mine = FOLDER / f"{name}.yaml", OWN / f"{name}.yaml"
    return mine if mine.is_file() and not shipped.is_file() else shipped


def read(name):
    return yaml.load(path(name).read_text(), Loader=getattr(yaml, "CSafeLoader", yaml.SafeLoader))


def title(name):
    """What a person calls it: `name` in the file, else the file's own name. The file may be gone: a saved run outlives it."""
    try:
        given = read(name)["name"]
    except (OSError, yaml.YAMLError, KeyError, TypeError):
        given = None
    return str(given or path(name).stem.replace("_", " "))
