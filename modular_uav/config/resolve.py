"""What a config means: the values that depend on other values, the effect and layer lists, and which physics runs."""
import math

from modular_uav.config.fields import BY_NAME, EFFECTS, LAYERS, MODEL_DEFAULTS, ConfigError
from modular_uav.models import materials

SELECTIONS = {"layers": LAYERS, **EFFECTS}
QUIET_TASKS = ("physics_benchmark",)    # recording would distort its timings


def resolve(c):
    """Fill the fields whose default depends on other fields: `auto` and null."""
    if isinstance(c.sim, list) and len(c.sim) == 1:            # one engine is a word
        c.sim = c.sim[0]
    for pick, properties in materials.OF.items():
        _material(c, pick, properties)
    for name, choices in MODEL_DEFAULTS.items():
        if getattr(c, name) == "auto":
            setattr(c, name, choices[c.realism == "full"])
            if name == "structure" and c.structure == "elastic" and not cages_bend(c):
                c.structure = "compliant"
            if name == "wind" and c.aero == "none":
                c.wind = "off"                      # thrust only: no air model for the wind to act through
    # Each automatic setting follows the model it compensates for, not the preset label, so any mix of the axes
    # gets a matching controller; the two presets resolve exactly as before (docs/dev/realism/control.md).
    lag = c.actuators == "crazyflie"                # first-order rotor lag, unit spread, imbalance
    if c.freq is None:
        c.freq = 480 if needs_substeps(c) else 240  # near the firmware's 500 Hz loop on the 48/240 Hz clocks
    if c.motor_lag_comp is None:
        c.motor_lag_comp = c.motor_tau_rise if lag else 0.0
    if c.att_ki_ratio is None:
        c.att_ki_ratio = 0.1 if lag else 0.0      # constant torque biases of spread units
    if c.pos_froude is None:
        c.pos_froude = lag                         # big modules' slow rotors: keep the CF2X bandwidth ratio
    if c.assembly_rate is None:
        placed = c.sensing == "truth" or c.positioning in ("mocap", "lighthouse")     # whole needs the modules' places
        c.assembly_rate = "first" if c.structure == "rigid" else "whole" if placed else "mean"
    if c.yaw_rolloff_hz is None:
        c.yaw_rolloff_hz = 2.0 if c.structure == "elastic" else 0.0     # drones twist inside their cages
        if lag and (kick := reaction_time(c)) > c.motor_tau_rise:
            c.yaw_rolloff_hz = round(min(c.yaw_rolloff_hz or math.inf, 1 / (2 * math.pi * kick)), 3)
    if c.hover_controller is None:
        c.hover_controller = "geometric" if lag or c.sensing == "onboard" or c.drone != BY_NAME["drone"].default else "stock"
    if c.plume == "auto":
        has_air_field = c.aero in ("analytic", "navier_stokes") or c.wind != "off"
        c.plume = "off" if not c.gui else "air" if has_air_field else "forces"


def reaction_time(c):
    """s, for how long the inertia of a rotor that speeds up in hover turns the drone more than its drag does: torque = km w^2 + J dw/dt."""
    if not (c.rotor_inertia_jr and c.rotor_km):
        return 0.0
    hover = math.sqrt(c.drone_mass * 9.81 / 4 / c.rotor_kf) * math.pi / 30                       # rad/s
    return c.rotor_inertia_jr / (2 * c.rotor_km * (30 / math.pi) ** 2 * hover)


def _material(c, pick, properties):
    """The properties of the material that `pick` names, or of the user's own: all from one place, never mixed."""
    name, source = getattr(c, pick), getattr(c, "_source", {})
    if name == materials.CUSTOM:
        if missing := [p for p in properties if getattr(c, p) is None]:
            raise ConfigError(f"{pick}: custom also needs {_words(missing)}")
        return
    # a config may be resolved again (loader.derive, tasks/scorecard.py): what was filled in here was not given
    if given := [p for p in properties if source.get(p, "default") != "default" and getattr(c, p) is not None]:
        raise ConfigError(f"{pick}: {name} already sets {_words(given)}. Leave {'it' if len(given) == 1 else 'them'} out, or "
                          f"describe your own material with {pick}: custom")
    for p, of in properties.items():
        setattr(c, p, materials.MATERIALS[name][of].value)
        source.pop(p, None)                            # given as null


def _words(names):
    return " and ".join(filter(None, [", ".join(names[:-1]), names[-1]]))


def cages_bend(c):
    """Whether `structure: auto` picks flexible cages under realism: full. Three cases fly with compliant welds:
    tilted rotors (the modules turn at the snap, which would twist their cages), tilings (modules of 37 g to 11 kg in
    cages of the same thin rods: there is no cage design whose bending could be modelled), and worlds, which can
    include either."""
    return c.tilt == "none" and c.cage != "tiling" and not c.include


def selection(field, value):
    """Resolve all/none, inclusion lists and exclusion lists in registry order."""
    choices = SELECTIONS[field]
    words = tuple(x.lower() for x in value)
    if words == ("all",):
        return choices
    if words == ("none",):
        return ()
    if not words or "all" in words or "none" in words:
        raise ConfigError(f"{field}: use all, none, a list of names or a list of -exclusions")
    excluding = words[0].startswith("-")
    if any(x.startswith("-") != excluding for x in words):
        raise ConfigError(f"{field}: use either names or -exclusions")
    names = {x[1:] if excluding else x for x in words}
    if bad := names.difference(choices):
        item = "layer" if field == "layers" else "effect"
        raise ConfigError(f"{field}: unknown {item}(s) {', '.join(sorted(bad))}; choose from {', '.join(choices)}")
    if field == "layers":
        if excluding and "core" in names:
            raise ConfigError("layers: core is always recorded when anything is (use layers: none to record nothing)")
        return tuple(x for x in choices if x == "core" or (x in names) != excluding)
    return tuple(x for x in choices if (x in names) != excluding)


def effects(cfg, field):
    """Enabled effect names for a model, independent of whether its axis is active."""
    return frozenset(selection(field, cfg_value(cfg, field)))


def cfg_value(cfg, field):
    value = getattr(cfg, field)
    return tuple(value.replace(",", " ").split() if isinstance(value, str) else value)


def recorded_layers(cfg):
    """Replay layers in frame order. Timing tasks default to no recording."""
    layers = selection("layers", cfg_value(cfg, "layers"))
    if getattr(cfg, "_source", {}).get("layers", "default") == "default" and cfg.task in QUIET_TASKS:
        return ()
    return layers


def needs_substeps(cfg):
    return (cfg.aero == "analytic" or cfg.structure == "compliant" or cfg.actuators == "crazyflie"
            or cfg.sensing == "onboard" or cfg.wind != "off")
