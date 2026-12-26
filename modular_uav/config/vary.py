"""What differs from flight to flight in task: batch: chance, or one setting, or both.

    batch_vary: wind_sigma          the setting, one of CAN
    batch_values: [0, 0.5]          two numbers: evenly between them. Words, or more than two numbers: each of them as often
    batch_chance: false             the same noise, gusts and modules in every flight, so only the setting makes a difference

A setting with three numbers, such as wind_mean, goes from one place to another: its two ends are written one after the other.
"""
import math

import numpy as np

from modular_uav.config.experiments import STRUCTURE
from modular_uav.config.fields import BY_NAME, FIELDS, ConfigError

GROUPS = ("mission", "controller", "realism", "air", "wind", "motors", "sensors", "joints")
DRONE = ("drone_mass", "drone_inertia", "rotor_kf", "rotor_km", "rotor_max_thrust")
# These make another mission, another drawing or another judge of it, and all flights share the ones of the first
NOT = {*STRUCTURE, "failure", "circle", "waypoints", "fail_modules", "ground_spacing", "jet_length", "aero_effects", "actuator_effects", "sensor_effects"}
CAN = [f.name for f in FIELDS if (f.group in GROUPS or f.name in DRONE) and f.name not in NOT]
MOST = 8                                      # words, or numbers one by one
# Questions to start from, on the Fly page. values: the two ends; times: the same, as shares of what the setting is now; words: the choices
QUESTIONS = [
    dict(ask="How strong may the drafts be?", name="wind_sigma", values=[0, 0.6]),
    dict(ask="How heavy may a drone be?", name="drone_mass", times=[1, 2]),
    dict(ask="How slow may the motors be?", name="motor_tau_rise", times=[0.5, 4]),
    dict(ask="How strong may the jets be?", name="jet_gain", values=[0, 3]),
    dict(ask="How different may the modules be?", name="spread_mass", values=[0, 0.4]),
    dict(ask="How fast can they close in?", name="close_t", times=[0.05, 0.5]),
    dict(ask="How far must the latches reach?", name="snap_gap", times=[0.2, 1.5]),
    dict(ask="How late may the cameras be?", name="mocap_latency", values=[0, 0.1]),
    dict(ask="How empty may the battery be?", name="battery_soc0", values=[0, 0.1]),
    dict(ask="How much thrust must be left?", name="outage", values=[0, 1]),
    dict(ask="How long may the failure last?", name="outage_t", values=[0.1, 4]),
    dict(ask="How fast around the circle?", name="lap_t", times=[1.2, 0.3]),
    dict(ask="How fast should it correct a tilt?", name="att_wn_rp", times=[0.25, 2.25]),
    dict(ask="Does it matter who steers?", name="controller", words=["centralised", "distributed", "decentralised"]),
    dict(ask="Which positioning will do?", name="positioning", words=["mocap", "lighthouse", "uwb"]),
]


def _size(f):
    """How many numbers one value has."""
    return len(f.default) if f.kind == "list" and f.default else 1


def _number(word):
    try:
        return math.isfinite(float(word))
    except ValueError:
        return False


def _value(f, words):
    from modular_uav.config.loader import convert
    return convert(f, words if _size(f) > 1 else words[0], "batch_values")


def listed(c):
    """The values that the setting takes when they are named one by one; None when it goes from the first of two to the second."""
    f, words = _asked(c)
    size = _size(f)
    if f.choices or f.kind == "bool" or not all(map(_number, words)) or len(words) != 2 * size:
        return [_value(f, words[k:k + size]) for k in range(0, len(words), size)]
    return None


def _asked(c):
    f, words = BY_NAME.get(c.batch_vary), [str(w) for w in c.batch_values]
    if f is None or f.name not in CAN:
        raise ConfigError(f"batch_vary: {c.batch_vary} cannot change from flight to flight. It may be a number or a choice of the mission, the control, "
                          "the air, the wind, the motors, the sensors or the joints, or the drone's weight, inertia and thrust")
    size = _size(f)
    if len(words) < 2 * size or len(words) % size:
        raise ConfigError(f"batch_values needs two values of {f.name} or more" + (f", each with {size} numbers" if size > 1 else ""))
    return f, words


def flights(c):
    """[(seed, {setting: value})] of every flight, in the order of the values."""
    n, first = c.batch_flights, c.seed or 0
    if c.batch_vary is None:
        return [(first + i, {}) for i in range(n)]
    f, _ = _asked(c)
    values = listed(c)
    if values is None:                                       # evenly between two
        words = [float(w) for w in c.batch_values]
        a, b = np.array(words[:len(words) // 2]), np.array(words[len(words) // 2:])
        steps = [[float(f"{x:.5g}") for x in a + (b - a) * (i / max(n - 1, 1))] for i in range(n)]
        whole = f.elem_type is int
        return [(first + (i if c.batch_chance else 0), {f.name: _value(f, [str(round(x)) if whole else repr(x) for x in step])}) for i, step in enumerate(steps)]
    out, k = [], len(values)
    for j, value in enumerate(values):                       # the same seeds for each value, so that only the value tells them apart
        out += [(first + (r if c.batch_chance else 0), {f.name: value}) for r in range(n * (j + 1) // k - n * j // k)]
    return out


def one(c, seed, changed):
    """The settings of one of these flights."""
    from modular_uav.config.loader import again
    try:
        return again(c, dict(seed=seed, **changed, batch_vary=None, batch_values=[], batch_chance=True))
    except ConfigError as e:
        (name, value), = changed.items()
        raise ConfigError(f"at {_word(value)} {BY_NAME[name].unit or ''}".rstrip() + f": {e}") from None


def _word(v):
    from modular_uav.utils.results import say
    return ", ".join(map(say, v)) if isinstance(v, list) else say(v).replace("_", " ")


def check(c):
    """One sentence about what cannot be (config/validate.py)."""
    if c.batch_vary is None:
        if c.batch_values:
            raise ConfigError("batch_values says how far a setting goes, and batch_vary has to say which")
        if not c.batch_chance and c.batch_flights > 1:
            raise ConfigError("batch_chance: false makes every flight the same, unless batch_vary names a setting that changes")
        return
    values, some = listed(c), flights(c)
    for seed, changed in {repr(x): x for x in ((some[0], some[-1]) if values is None else some)}.values():
        one(c, seed, changed)
    if values is None:
        return
    if len(values) > MOST:
        raise ConfigError(f"batch_values takes {MOST} values at most, one by one, or two numbers to go from one to the other")
    if c.batch_flights < len(values) or not c.batch_chance and c.batch_flights != len(values):
        raise ConfigError(f"{len(values)} values need {len(values)} flights{' or more' if c.batch_chance else ', because without chance the same value gives the same flight'}: "
                          f"batch_flights: {len(values)}")


def told(c):
    """What the pages say about it, for a recording: {name, label, unit, words of the first and the last value or of each, chance}."""
    from modular_uav.config.ui import LABELS
    if c.batch_vary is None:
        return None
    f, all_, by_name = BY_NAME[c.batch_vary], [v for _, change in flights(c) for v in change.values()], listed(c)
    return dict(name=f.name, label=LABELS.get(f.name, f.name.replace("_", " ").capitalize()), unit=f.unit or "", steps=by_name is None,
                values=[_word(v) for v in (by_name or (all_[0], all_[-1]))], chance=bool(c.batch_chance))
