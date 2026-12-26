"""From what a maker publishes to every number of a drone, each with its source.

    drone = describe("holybro_x500_v2")          # a name, a path, or the mapping of a drone file
    drone.values["motor_tau_rise"]               # {"value": 0.0966, "unit": "s", "source": "Derived. ...", "how": "computed"}

A drone file (config/drones.py) holds values written by hand, the maker's test table of one motor (`bench`), the parts with
weight and place (`parts`), the names of its flight software and motion sensor (`firmware`, `imu`) and what the maker promises
(`claims`, which are only compared). Every number that is not written by hand is looked up for that software and sensor
(drones/parts/), or computed from table and parts, else estimated, else copied from the Crazyflie 2.x, when it does not depend on
the size. Only VITAL and the weight must be there. docs/drones.md explains the file, its sources and how well
the estimates hold on drones whose numbers were measured.

What surrounds the drone follows its size too (`around`): cage, struts and latch keep the proportions they have around the
Crazyflie. Units are SI; rotor_kf and rotor_km count in RPM.
"""
import json
import math
import textwrap
from collections import Counter
from dataclasses import dataclass
from itertools import combinations, takewhile
from types import SimpleNamespace

import numpy as np
import yaml
from numpy.polynomial.polynomial import polyval

from modular_uav.config import drones
from modular_uav.config import parts as library
from modular_uav.config.fields import BY_NAME, FIELDS, ConfigError
from modular_uav.config.rules import FITTED
from modular_uav.models.drone import CORNERS, G
from modular_uav.physics.actuators import OCV_SOC, OCV_V, thrust_curve, thrust_to_weight

OF_DRONE = {f.name: f for f in FIELDS if f.drone}
CF = {name: f.default for name, f in OF_DRONE.items()}                      # the Crazyflie 2.x, which the estimates start from
VITAL = ("drone_arm", "prop_radius", "battery_cells", "battery_capacity_mah")          # nobody can guess these, nor the weight
POSITIVE = ("drone_mass", *VITAL, "rotor_kf", "rotor_km", "rotor_max_thrust", "body_radius", "body_height")
TRUST = ("Measured", "Data sheet", "Firmware", "Derived", "Estimated", "Copied")       # the first word of a source
SURE = TRUST[:3]                                                            # somebody measured it, or the maker says so
TYPED = "Typed on the Fly page."                                            # the source of what the user typed there, who knows best
HOW = ("given", "computed", "estimated", "copied")
KINDS = ("palm", "racer", "workhorse", "heavy")                             # what the pages group the drones by
NO_VALUES = ("name", "kind", "firmware", "imu", "bench", "parts", "claims")                    # everything else in a drone file is a value
RPM = 2 * np.pi / 60                                                        # rad/s
AIR = BY_NAME["air_density"].default                                        # kg/m^3
FULL = OCV_V[-1]                                                            # V, one full LiPo cell
PRINTED = 2.0                                                               # times the Crazyflie's weight: a heavier drone has a cage of carbon tubes

UNITS = {"throttle": {"%": 0.01, "1": 1.0}, "voltage": {"V": 1.0}, "thrust": {"g": G / 1000, "kg": G, "N": 1.0},
         "torque": {"N m": 1.0, "mN m": 1e-3}, "current": {"A": 1.0}, "speed": {"RPM": RPM, "rad/s": 1.0}, "power": {"W": 1.0}}
KEYS = ("part", "count", "at", "at_z_mm", "mass_g", "size_mm", "kv", "resistance_ohm", "idle_current_a", "pitch_mm", "c_rating", "power_w", "source")
OWNERS = dict(kv=("motor",), resistance_ohm=("motor", "battery"), idle_current_a=("motor",), pitch_mm=("propeller",), c_rating=("battery",))
CLAIMS = {"hover_time": ("Hover time", ("min",)), "hover_current": ("Current in hover", ("A",)),
          "hover_speed": ("Rotor speed in hover", ("RPM",)), "max_thrust": ("Most thrust of one motor", ("N", "g")),
          "payload": ("Load it can carry", ("kg", "g"))}
RESERVE = 1.5                                                               # times its weight: what a drone needs to push to steer well with a load

# A propeller weighed in eight pieces has 0.23 m R^2, between the 1/3 of a slender rod and the 1/6 of a pointed blade, and the
# turning part of its motor 0.28 m r^2 of the whole motor (Graupner 8x4.5 of 7.81 g with 1.882e-5 kg m^2, Xnova 2208 of 36.5 g
# and 27.5 mm with 1.92e-6: Franchi 2026, arXiv 2610.08177). Propellers of 47 to 260 mm weigh 0.3 g x (diameter / 46 mm)^2.2.
BLADE, BELL, HEAVIER = 0.23, 0.28, 2.2

# A rotor that moves sideways at v is held back by SIDEWAYS x v / (speed of its tips) of its thrust. This is the middle of five drones that were flown:
# 0.7 (Crazyflie 2.0, Forster 2015), 1.3 (275 g, 120 mm propellers: 0.024 of the thrust for each m/s, Walti and Martinoli 2024), 1.5 (0.55 to 1.07 kg,
# 5-inch propellers, how the drag grew with their speed, Hattenberger, Bronz and Condomines 2022), 2.1 (Hummingbird, RotorPy after Svacha 2017) and 2.3
# (Crazyflie Brushless, Crazyflow 2026).
SIDEWAYS = 1.5
# Undamaged propellers of three drones of 39 to 1170 g shook them as 0.4 mg at a tip of 32 mm and 10 mg at one of 100 mm would (Ghalamchi, Jia and
# Mueller 2020): 0.6 and 1.3 thousandths of a propeller of this size.
UNBALANCED = 1e-3
AVIONICS = 3.0                                                              # W, flight controller, receiver, positioning and radio of a drone of any size


@dataclass
class Drone:
    key: str             # what --drone takes; "" for a mapping
    name: str            # for people
    about: str           # the first sentence of the file's comment
    kind: str            # one of KINDS, or None
    values: dict         # {setting: {"value", "unit", "source", "how"}}, every property of a drone in the order of FIELDS
    bench: dict          # {column: array} in SI units, by rising thrust, or None
    parts: list          # as in the file
    claims: dict         # as in the file
    length: float        # its reach over the Crazyflie's, from the centre to a propeller tip: what its picture is scaled by
    weight: float        # its weight over the Crazyflie's
    notes: list          # one sentence for each thing that looks odd
    bench_source: str = ""


def describe(source):
    """Drone from a name, a path or the mapping of a drone file. One-sentence ConfigError on any mistake."""
    key, data, about = _open(source)
    try:
        return _work_out(key, data, about)
    except ConfigError as e:
        raise ConfigError(f"{f'drone {key}' if key else 'this drone'}: {e}") from None


def _open(source):
    """(key, mapping, about)."""
    if not isinstance(source, str):
        return "", source, ""
    path = drones.path(source)
    if not path.is_file():
        raise ConfigError(f"no drone file {source}: drone is one of {', '.join(drones.names() + drones.own())}, or the path of a YAML file")
    head = [line.strip("# ") for line in takewhile(lambda line: line.strip("# "), path.read_text().splitlines()) if line.startswith("#")]
    about = " ".join(head).removeprefix(f"{path.name}: ")
    try:
        return source, drones.read(source), about[:1].upper() + about[1:]
    except yaml.YAMLError as e:
        raise ConfigError(f"drone {source} is not valid YAML: {' '.join(str(e).split())}") from None


def _work_out(key, data, about):
    if not isinstance(data, dict):
        raise ConfigError("a drone file lists the values of a drone by name (docs/drones.md)")
    if (kind := data.get("kind")) not in (None, *KINDS):
        raise ConfigError(f"kind is {_either(KINDS)}, not {kind!r}")
    values, notes, ruled = _given(data), [], {"drone_mass", *VITAL}                                    # ruled: what depends on the drone, because a rule here works it out
    for brought in (_firmware(data.get("firmware")), _sensor(data.get("imu"))):
        for name, (value, source) in brought.items():
            values.setdefault(name, dict(value=value, unit=OF_DRONE[name].unit, source=source, how=_how(source)))
    parts, claims = _parts(data.get("parts") or [], notes, values.get("prop_radius", {}).get("value", 0)), _claims(data.get("claims") or {})
    bench = _bench(data["bench"]) if data.get("bench") else None

    def put(name, how, value, source):
        ruled.add(name)
        if name not in values:
            values[name] = dict(value=_round(value), unit=OF_DRONE[name].unit, source=source, how=how)

    def scaled(name, factor, says):
        put(name, "estimated", np.multiply(CF[name], factor), f"Estimated. The Crazyflie 2.x's, {says}.")

    def get(name):
        return values[name]["value"]

    listed = sum(p["count"] * p["mass_g"] for p in parts) / 1000                                       # kg
    if any(_is(p, "battery") for p in parts):                               # all of it, and not only a motor named for its KV
        guessed = sum(p["count"] * p["mass_g"] for p in parts if p.get("guessed") or p["source"].strip().startswith("Estimated"))         # g
        put("drone_mass", "computed", listed, "Derived. The sum of the parts." + (f" {guessed:.3g} g of that is estimated; the parts in the drone's file say which." if guessed else ""))
    missing = [name for name in VITAL if name not in values]
    if "drone_mass" not in values:
        missing.append("a weight (drone_mass, or all the parts with the battery)")
    if missing:
        raise ConfigError(f"the file leaves out {', '.join(missing)}. Nobody can work that out from the rest, so write it in (docs/drones.md)")
    check({name: v["value"] for name, v in values.items()})
    m, arm, R, cells = (get(k) for k in ("drone_mass", "drone_arm", "prop_radius", "battery_cells"))
    if (known := listed - sum(p["count"] * p["mass_g"] for p in parts if p.get("guessed")) / 1000) > 1.005 * m:
        raise ConfigError(f"the parts weigh {known:.4g} kg, more than drone_mass ({m:.4g} kg)")
    M, a, r = m / CF["drone_mass"], arm / CF["drone_arm"], R / CF["prop_radius"]
    hover = m * G / 4                                                                                  # N, thrust of one rotor

    # the shape
    put("ground_spacing", "computed", np.sqrt(2) * arm / R, "Derived. Distance between neighbouring motors over the propeller's radius.")
    put("jet_length", "computed", arm / np.sqrt(2), "Derived. From the centre to a motor along x or y.")
    if listed >= 0.75 * m and all("size_mm" in p for p in parts if not _is(p, "propeller")):
        radius, height, area = _shape([b for b in _boxes(parts, arm) if not _is(b[0], "propeller")])
        put("body_radius", "computed", radius, "Derived. The smallest upright cylinder around all parts but the propellers.")
        put("body_height", "computed", height, "Derived. The smallest upright cylinder around all parts but the propellers.")
        put("drag_frame_area", "computed", area, "Derived. The outline of the parts without the propellers from the front, the side and above, each part as a box. The "
            "parts in the drone's file say which sizes are estimated.")
    scaled("body_radius", a, "larger by the ratio of the arms")
    scaled("body_height", a, "larger by the ratio of the arms")
    scaled("drag_frame_area", a ** 2, "larger by the ratio of the arms squared")
    scaled("fitted_downwash", [M / r ** 2, 1, a, a], "its strength larger by the ratio of the weights and corrected for the propeller "
                                                     "radius in the formula, its widths by the ratio of the arms")
    if listed >= 0.75 * m:
        put("drone_inertia", "computed", _inertia(_boxes(parts, arm)) * m / listed, "Derived. The parts as solid boxes about their common centre of mass"
            + (f", which are {100 * listed / m:.0f} % of the weight; the rest is taken to lie where they do." if listed < 0.995 * m else "."))
        if listed < 0.95 * m:
            notes.append(f"The parts add up to {listed:.3g} kg of {m:.3g} kg. The rest is taken to lie where they do.")
        if points := [p["part"] for p in parts if "size_mm" not in p and not _is(p, "propeller")]:
            notes.append(f"No size in the file: {', '.join(points)}. Counted as a point.")
    elif parts:
        notes.append(f"The parts are only {100 * listed / m:.0f} % of the weight, so the inertia is estimated from the size of the drone.")
    scaled("drone_inertia", M * a ** 2, "larger by the ratio of the weights and the arms squared. Two drones of one size can differ by a "
                                        "factor of two")

    # propeller and motor
    D = 2 * R
    pitch = next((p["pitch_mm"] / 1000 / D for p in parts if "pitch_mm" in p), None)                   # in diameters
    if bench:
        T, speed, volts = bench["thrust"], bench["speed"], bench["throttle"] * bench["voltage"]
        if not T[0] <= hover <= T[-1]:
            notes.append(f"The bench test covers {T[0]:.3g} to {T[-1]:.3g} N, and hover needs {hover:.3g} N: the values in hover are a guess.")
        put("rotor_kf", "computed", np.interp(hover, T, T / speed ** 2) * RPM ** 2, f"Derived. Bench test: thrust over speed squared at the {hover:.3g} N of hover.")
        put("rotor_max_thrust", "computed", T[-1], "Derived. The most that the bench test reached.")
    # Medians and fits of the 250 two-blade propellers of the UIUC database (Brandt, Deters, Ananda, Dantsker and Selig), in still air.
    # Thumb-sized ones pull harder for their size, and turn harder.
    small = D < 0.075
    of = "smaller than 75 mm" if small else "of this pitch" if pitch else "of any pitch"
    spread = "nine measured, 0.06 to 0.15" if small else "two in three lie within 17 %"
    ct = 0.134 if small else 0.057 + 0.076 * pitch if pitch else 0.108
    put("rotor_kf", "estimated", ct * AIR * D ** 4 / 3600, f"Estimated. The usual thrust coefficient of propellers {of}, {ct:.3f} (UIUC propeller database; {spread}).")
    w = np.sqrt(hover / get("rotor_kf")) * RPM                                                         # rad/s, in hover
    propeller, motor = (next((p for p in parts if _is(p, word)), None) for word in ("propeller", "motor"))
    if bench and "torque" in bench:
        lever = (bench["torque"] * T).sum() / (T ** 2).sum()                                           # m, torque over thrust
        put("rotor_km", "computed", lever * get("rotor_kf"), f"Derived. Bench test: the torque is {1000 * lever:.3g} mm, or {lever / D:.3f} diameters, times the thrust.")
    elif bench and motor and "kv" in motor:
        lever, idle = _lever(bench, motor)
        if lever > 0 and ("idle_current_a" in motor or 3 * idle < np.interp(hover, T, bench["current"] / bench["throttle"])):        # else a guess would decide the torque
            put("rotor_km", "computed", lever * get("rotor_kf"), f"Derived. Bench test: the torque is {1000 * lever:.3g} mm, or {lever / D:.3f} diameters, times the thrust. It follows "
                f"from the current in the motor, the battery's over the throttle, less {idle:.2g} A without a propeller"
                f"{'' if 'idle_current_a' in motor else ' (from its weight)'}, and from the KV. For six motors whose makers measured the torque this is within 8 %.")
    share = 0.11 if small else max(0.062, 0.11 * pitch) if pitch else 0.074
    put("rotor_km", "estimated", share * D * get("rotor_kf"), f"Estimated. Torque = {share:.3f} x diameter x thrust, "
        + ("as measured on the propellers of both Crazyflies." if small else f"usual for propellers {of} (UIUC propeller database; {spread})."))
    lever = get("rotor_km") / get("rotor_kf")
    kf = get("rotor_kf") / RPM ** 2                                                                    # N/(rad/s)^2
    put("aero_rotor_drag_kd", "estimated", SIDEWAYS * kf / R, f"Estimated. A rotor that moves sideways loses {SIDEWAYS} x its speed / the speed of its tips of its thrust as drag, here "
        f"{100 * SIDEWAYS / (w * R):.2g} % for each m/s. That is the middle of five drones of 27 g to 1 kg that were measured, from 0.7 to 2.3 (docs/drones.md).")
    put("fitted_drag", "estimated", np.multiply(CF["fitted_drag"], kf / R / (CF["rotor_kf"] / RPM ** 2 / CF["prop_radius"])),
        "Estimated. The Crazyflie 2.x's, with the thrust at the same rotor speed over the propeller radius.")
    blade = propeller["mass_g"] if propeller else 0.3 * r ** HEAVIER                                   # g
    put("imbalance_mue", "estimated", UNBALANCED * blade / 1000 * R, f"Estimated. {_round(blade * UNBALANCED * 1000):g} mg at the tip, a thousandth of the propeller's weight. Undamaged propellers on three "
        "drones of 39 to 1170 g had half to one and a half times that (Ghalamchi, Jia and Mueller 2020, "
        "https://hiperlab.berkeley.edu/wp-content/uploads/2019/10/2019-Real-time-vibration-based-propeller-fault-diagnosis-for-multicopters.pdf).")
    if propeller and not propeller.get("guessed"):
        J = BLADE * propeller["mass_g"] / 1000 * R ** 2
        bell = motor and motor.get("size_mm")
        put("rotor_inertia_jr", "computed", J + (BELL * motor["mass_g"] / 1000 * (bell[0] / 2000) ** 2 if bell else 0),
            f"Derived. {BLADE} x weight x radius^2 of the propeller, the share of one that was weighed in pieces (Franchi 2026, arXiv 2610.08177)"
            + (f", and {BELL} x weight x radius^2 of the motor for its turning part." if bell else "; without the motor's turning part, whose size the file leaves out."))
    scaled("rotor_inertia_jr", r ** (2 + HEAVIER), f"larger by the ratio of the propellers to the power {2 + HEAVIER}: propellers get heavier with their diameter to the power {HEAVIER}")
    kv = next((p["kv"] for p in parts if "kv" in p), None)
    if bench and kv:
        # J dw/dt = Kt (V - Ke w) / R - Q(w) around hover, with R taken out by the slope dw/dV of the table and Kt = Ke = 1 / KV
        braked = np.polyval(np.polyder(np.polyfit(volts, speed, 2)), np.interp(hover, T, volts)) / (kv * RPM)
        if 0 < braked < 1:
            put("motor_tau_rise", "computed", get("rotor_inertia_jr") * (1 - braked) * w / (2 * lever * hover), "Derived. From the motor's KV, "
                f"the slope of speed over voltage in the bench test and the rotor's inertia. {TWICE}")
        elif "resistance_ohm" in motor:                                     # the same without the slope: R as in the motor model of parts.py
            ohm = motor["resistance_ohm"] * (library.LOSS[0] + library.LOSS[1] * np.interp(hover, T, bench["throttle"]))
            put("motor_tau_rise", "computed", get("rotor_inertia_jr") / (1 / (kv * RPM) ** 2 / ohm + 2 * lever * hover / w), "Derived. From the motor's KV and resistance "
                f"and the rotor's inertia, because the speeds of the bench test do not fit the KV. {TWICE}")
        else:
            notes.append(f"A motor of {kv:g} RPM per volt cannot have turned as fast as in the bench test, so its delay is estimated.")
    scaled("motor_tau_rise", 1, "unchanged: measured delays hardly follow the size. 0.058 s on the Crazyflie Brushless, 0.065 s on a drone of "
                                "3.35 kg (Eschmann 2024, arXiv 2404.07837)")
    put("motor_fall_coeff", "computed" if values["motor_tau_rise"]["how"] != "estimated" else "estimated", 1 / (2 * w * get("motor_tau_rise")),
        f"{'Derived' if values['motor_tau_rise']['how'] != 'estimated' else 'Estimated'}. As fast down as up, near the speed of hover.")
    if bench:
        c, p, keep = _thrust_fit(volts, T, FULL * cells), _positive_fit(T, bench["power"], (0, 1, 2)), T >= min(hover / 2, T[-1])
        put("motor_thrust_coeffs", "computed", c, f"Derived. Fit to the bench test, {_off(c, volts, T, keep)}.")
        put("motor_power_coeffs", "computed", p, f"Derived. Fit to the bench test, {_off(p, T, bench['power'], keep)}.")
    put("motor_thrust_coeffs", "estimated", M * np.array(CF["motor_thrust_coeffs"]) / float(cells) ** np.arange(4),
        "Estimated. The Crazyflie 2.x's curve over the voltage of one cell, larger by the ratio of the weights.")
    scaled("rotor_max_thrust", M, "larger by the ratio of the weights")
    x = np.linspace(0.01, 1, 100) * get("rotor_max_thrust")
    merit = min(0.28 * (D / 0.055) ** 0.3, 0.65)
    put("motor_power_coeffs", "estimated", _positive_fit(x, x ** 1.5 / (merit * np.sqrt(2 * AIR * np.pi * R ** 2)), (0, 1, 2)),
        f"Estimated. Momentum theory with {100 * merit:.0f} % of the battery's power left in the air, which fits the Crazyflie Brushless and the X500 V2. "
        "Small brushed motors draw up to 1.7 times as much.")
    if bench and kv and (share := speed[-1] / (volts[-1] * kv * RPM)) < 1:
        put("motor_slew_max", "computed", lever * T[-1] / (1 - share) / get("rotor_inertia_jr"), "Derived. The torque of the motor at full throttle and standing still, over the inertia of the rotor. "
            f"In the last row of the bench test it turns at {100 * share:.0f} % of its speed without load, and its torque falls evenly up to that speed. A speed controller that limits the current allows less.")
    scaled("motor_slew_max", 1 / a, "smaller by the ratio of the arms")

    # the battery
    nominal = 3.7 * cells
    put("pwm_v_nominal", "computed", nominal, "Derived. 3.7 V for each cell.")
    amps, rating = get("battery_capacity_mah") / 1000, next((p["c_rating"] for p in parts if "c_rating" in p), None)
    if pack := next((p for p in parts if _is(p, "battery") and "resistance_ohm" in p), None):
        guess, whole = pack["source"].startswith("Estimated"), CF["battery_r0"] + CF["battery_r1"]
        for name in ("battery_r0", "battery_r1"):
            put(name, "estimated" if guess else "computed", pack["resistance_ohm"] * CF[name] / whole,
                f"{'Estimated' if guess else 'Derived'}. {CF[name] / whole:.0%} of the {1000 * pack['resistance_ohm']:.3g} mohm of the battery. {_rest(pack['source'])}")
    if rating or amps >= 0.5:                                        # at its rated current, C times the capacity, a cell falls from 4.2 to 3.5 V
        ohm, whole = cells * 0.7 / ((rating or 40) * amps), CF["battery_r0"] + CF["battery_r1"]
        for name in ("battery_r0", "battery_r1"):
            put(name, "computed" if rating else "estimated", ohm * CF[name] / whole, f"{'Derived' if rating else 'Estimated'}. {CF[name] / whole:.0%} of {1000 * ohm:.3g} mohm: at its rated "
                f"current, {rating or 40:g} times its capacity, a cell falls from 4.2 to 3.5 V." + ("" if rating else " A usual pack is rated 40 C, one for racing 100 C and more (c_rating of the battery)."))
    for name in ("battery_r0", "battery_r1"):                        # a cell as small as the Crazyflie's
        scaled(name, cells * CF["battery_capacity_mah"] / get("battery_capacity_mah"), "for each cell, smaller by the ratio of the capacities")
    if eats := [p for p in parts if "power_w" in p]:
        watts, guess = sum(p["count"] * p["power_w"] for p in eats), any(p["source"].startswith("Estimated") for p in eats)
        put("battery_idle_current", "estimated" if guess else "computed", watts / nominal, f"{'Estimated' if guess else 'Derived'}. {watts:.3g} W at {nominal:.3g} V. "
            + ". ".join(f"{p['part'][:1].upper()}{p['part'][1:]}: {_rest(p['source']).rstrip('.')}" for p in eats))
    put("battery_idle_current", "estimated", min(0.9 * np.sqrt(M), AVIONICS) / nominal, f"Estimated. {min(0.9 * np.sqrt(M), AVIONICS):.2g} W: the electronics of the Crazyflie 2.x take 0.9 W, "
        f"flight controller, receiver, positioning and radio of a larger drone about {AVIONICS:g} W. A digital video link takes 7 to 10 W more (power_w of a part).")

    if M > PRINTED:
        put("imu_gyro_lpf_hz", "estimated", 40.0, "Estimated. The file does not name the flight software (firmware). This is what PX4 ships with, a second-order filter like this one (IMU_GYRO_CUTOFF).")
    for name, usual, why in (("pwm_battery_compensation", False, "PX4 and Betaflight, which fly most drones, do not raise the motor command as the battery drains unless they are told to "
                              "(MC_BAT_SCALE_EN, vbat_sag_compensation)."), ("pwm_bits", 11, "Digital motor controllers take 2,000 steps (DShot), 11 bits.")):
        ruled.add(name)
        values.setdefault(name, dict(value=usual, unit=OF_DRONE[name].unit, source=f"Estimated. {why}", how="estimated"))

    for name, f in OF_DRONE.items():
        if name not in values:
            values[name] = dict(value=f.default, unit=f.unit, source="Copied. From the Crazyflie 2.x: it does not depend on the size.", how="copied")
        if values[name]["how"] == "copied" and name in ruled:               # a copy of what depends on the drone is a guess
            values[name]["how"] = "estimated"
        elif values[name]["how"] == "estimated" and name not in ruled and key == drones.DEFAULT:       # the others have it from here
            values[name]["how"] = "copied"
    check({name: v["value"] for name, v in values.items()})
    reach = lambda arm, radius: arm / np.sqrt(2) + radius
    return Drone(key=key, name=str(data.get("name") or (drones.title(key) if key else "Drone")), about=about, kind=kind, values={name: values[name] for name in OF_DRONE},
                 bench=bench, parts=data.get("parts") or [], claims=claims, length=float(reach(arm, R) / reach(CF["drone_arm"], CF["prop_radius"])),
                 weight=float(M), notes=notes, bench_source=str((data.get("bench") or {}).get("source") or "").strip())


TWICE = ("The real delay can be twice as long: with the torque and inertia that were measured on the Crazyflie 2.x, this gives half of its "
         "measured delay.")


# ------------------------------------------------------------------ reading the file
def _given(data):
    """The values written by hand."""
    from modular_uav.config.loader import convert, unknown
    values, entries = {}, {k: v for k, v in data.items() if k not in NO_VALUES}
    if wrong := sorted(str(k) for k in entries if k not in BY_NAME):
        raise ConfigError(f"unknown value(s) {unknown(wrong)}")
    for key, entry in entries.items():
        if key not in OF_DRONE:
            raise ConfigError(f"{key} is not a property of a drone; set it in a scenario file")
        if not isinstance(entry, dict) or set(entry) != {"value", "unit", "source"}:
            raise ConfigError(f"{key} needs a value, a unit and a source")
        if entry["unit"] != OF_DRONE[key].unit:
            raise ConfigError(f"{key} is in {OF_DRONE[key].unit}, not in {entry['unit']}")
        values[key] = dict(value=convert(OF_DRONE[key], entry["value"], "its file"), unit=entry["unit"], source=(source := str(entry["source"]).strip()), how=_how(source))
    return values


def _how(source):
    """An estimate or a copy that somebody wrote into the file is still one. What the user types on the Fly page is meant."""
    return "given" if TYPED in source else {"Estimated": "estimated", "Copied": "copied"}.get(source.partition(".")[0], "given")


def _rest(source):
    """A source without its first word."""
    return " ".join(source.split()).partition(". ")[2]


def _named(what, entry, records, more=()):
    """The record that `firmware` or `imu` of a drone file names, and what the file says about it."""
    names = [r["id"] for r in records] + list(more)
    if not isinstance(entry, dict) or set(entry) != {"name", "source"}:
        raise ConfigError(f"{what} needs a name and a source")
    if entry["name"] not in names:
        raise ConfigError(f"{what} is {_either(names)}, not {entry['name']!r}")
    return next((r for r in records if r["id"] == entry["name"]), None), " ".join(str(entry["source"]).split())


def _assumed(source, said):
    """The source of a number from the library, with what the drone file says about its software or sensor."""
    return f"{said.rstrip('.')}. {_rest(source)}" if said.startswith("Estimated") else f"{source.rstrip('.')}. On this drone: {_rest(said) or said}"


def _firmware(entry):
    """{setting: (value, source)} of the flight software that the file names."""
    if not entry:
        return {}
    records = library.read("firmware")
    found, said = _named("firmware", entry, records, more=("crazyflie",))
    known = found["values"] if found else {name: dict(value=CF[name], source=OF_DRONE[name].source) for name in records[0]["values"]}
    return {name: (v["value"], _assumed(" ".join(v["source"].split()), said)) for name, v in known.items()}


def _sensor(entry):
    """{setting: (value, source)} of the motion sensor that the file names."""
    if not entry:
        return {}
    found, said = _named("imu", entry, library.read("imus"))
    return {name: (value, _assumed(" ".join(found["source"].split()), said)) for name, value in found["values"].items()}


def _is(part, word):
    """Whether it is a motor, and not a motor mount."""
    return part["part"].lower().split()[-1:] in ([word], [f"{word}s"])


def _number(value, what, least=0.0):
    try:
        out = float(value)
    except (TypeError, ValueError):
        out = math.nan
    if isinstance(value, bool) or not math.isfinite(out) or out < least:
        raise ConfigError(f"{what} must be a number{f' of at least {least:g}' if least > -math.inf else ''}, not {value!r}")
    return out


def _numbers(value, n, what, least=0.0):
    if not isinstance(value, (list, tuple)) or len(value) != n:
        raise ConfigError(f"{what} needs {n} numbers, not {value!r}")
    return [_number(x, what, least) for x in value]


def _either(words):
    *first, last = words
    return f"{', '.join(first)} or {last}" if first else last


def _parts(rows, notes, radius):
    """The parts, checked: every one with count, mass_g and at. radius: m, of the propeller, whose weight makers often leave out."""
    if not isinstance(rows, list):
        raise ConfigError("parts is a list, one entry for each kind of part")
    out = []
    for row in rows:
        p = dict(row) if isinstance(row, dict) else {}
        name = p["part"] = str(p.get("part") or "a part")
        if wrong := sorted(str(k) for k in p if k not in KEYS):
            raise ConfigError(f"{name}: unknown key(s) {', '.join(wrong)}. A part has {', '.join(KEYS)}")
        if _is(p, "propeller") and p.get("mass_g") is None:
            p.update(mass_g=_round(0.3 * (radius / CF["prop_radius"]) ** HEAVIER), guessed=True)
            notes.append(f"No weight of the propeller in the file: {p['mass_g']:.2g} g is estimated from its diameter.")
        if lacks := [k for k in ("mass_g", "at", "source") if k not in p]:
            raise ConfigError(f"{name} needs {' and '.join(filter(None, [', '.join(lacks[:-1]), lacks[-1]]))}")
        for key, owners in OWNERS.items():
            if key in p:
                if not any(_is(p, owner) for owner in owners):
                    raise ConfigError(f"{name}: only a {_either(owners)} has {key}")
                p[key] = _number(p[key], f"{name}: {key}", 0 if key == "idle_current_a" else 1e-9)
        if "power_w" in p:
            p["power_w"] = _number(p["power_w"], f"{name}: power_w")
        if p["at"] in ("rotors", "arms"):
            if p.setdefault("count", 4) != 4:
                raise ConfigError(f"{name}: at: {p['at']} puts one at each of the four, so its count is 4, not {p['count']!r}")
        elif not isinstance(p["at"], (list, tuple)) or len(p["at"]) != 3:
            raise ConfigError(f"{name}: at is [x, y, z] in mm from the middle of the drone, rotors or arms, not {p['at']!r}")
        else:
            p["at"] = _numbers(p["at"], 3, f"{name}: at", -math.inf)
        p["count"] = _number(p.get("count", 1), f"{name}: count", 1)
        p["at_z_mm"] = _number(p.get("at_z_mm", 0), f"{name}: at_z_mm", -math.inf)
        if "size_mm" in p:
            p["size_mm"] = _numbers(p["size_mm"], 3, f"{name}: size_mm")
        p["mass_g"] = _number(p["mass_g"], f"{name}: mass_g")
        out.append(p)
    return out


def _bench(table):
    """The maker's test table in SI units, by rising thrust: throttle (0 to 1), voltage, thrust, speed, power, current, torque if it is there."""
    if not isinstance(table, dict) or not {"source", "columns", "rows"} <= set(table) <= {"source", "columns", "rows", "voltage"} \
            or not (isinstance(table["columns"], list) and isinstance(table["rows"], list)):
        raise ConfigError("bench needs source, columns and rows, and voltage when all rows have the same")
    names, factors = [], []
    for column in table["columns"]:
        name, _, unit = str(column).partition(" ")
        if name not in UNITS:
            raise ConfigError(f"bench: unknown column {column!r}. It takes {_either(UNITS)}; leave the others out")
        if unit not in UNITS[name]:
            raise ConfigError(f"bench: {name} is in {_either(UNITS[name])}, not in {unit!r}")
        names.append(name)
        factors.append(UNITS[name][unit])
    for name in ("throttle", "thrust", "speed"):
        if name not in names:
            raise ConfigError(f"bench needs a column for {name}")
    if ("voltage" in names) == ("voltage" in table):
        raise ConfigError("bench needs a voltage: one number for the whole table, or a column 'voltage V'")
    if not {"power", "current"} & set(names):
        raise ConfigError("bench needs a column for power or for current")
    if len(set(names)) < len(names):
        raise ConfigError("bench has two columns of the same kind")
    for k, row in enumerate(table["rows"], 1):
        if not isinstance(row, (list, tuple)) or len(row) != len(names):
            raise ConfigError(f"row {k} of bench has {len(row) if isinstance(row, (list, tuple)) else 1} numbers, and there are {len(names)} columns")
    rows = np.array([_numbers(row, len(names), f"row {k} of bench") for k, row in enumerate(table["rows"], 1)]).reshape(-1, len(names)) * factors
    out = dict(zip(names, rows.T))
    if "voltage" in table:
        out["voltage"] = np.full(len(rows), _number(table["voltage"], "the voltage of bench", 1e-9))
    turns = (out["thrust"] > 0) & (out["speed"] > 0) & (out["throttle"] * out["voltage"] > 0)          # a first row of zeros says nothing
    if turns.sum() < 3:
        raise ConfigError("bench needs at least 3 rows in which the motor lifts")
    if out["throttle"].max() > 1.0001:
        raise ConfigError(f"bench has a throttle of {100 * out['throttle'].max():.0f} %: is it in % or a share of 1?")
    order = np.argsort(out["thrust"][turns], kind="stable")
    out = {name: column[turns][order] for name, column in out.items()}
    out.setdefault("power", out["voltage"] * out.get("current", 0.0))
    out.setdefault("current", out["power"] / out["voltage"])
    return out


def _claims(claims):
    if not isinstance(claims, dict):
        raise ConfigError(f"claims takes {_either(CLAIMS)}, each with a value, a unit and a source")
    if wrong := sorted(str(k) for k in claims if k not in CLAIMS):
        raise ConfigError(f"unknown claim(s) {', '.join(wrong)}. A maker can promise {_either(CLAIMS)}")
    for name, c in claims.items():
        if not isinstance(c, dict) or set(c) != {"value", "unit", "source"}:
            raise ConfigError(f"the claim {name} needs a value, a unit and a source")
        if c["unit"] not in CLAIMS[name][1]:
            raise ConfigError(f"the claim {name} is in {_either(CLAIMS[name][1])}, not in {c['unit']!r}")
        _number(c["value"], f"the claim {name}")
    return claims


# ------------------------------------------------------------------ working out
def _round(value):
    """Four digits are more than any of this knows. With three, one box in 7,000 would be a hair too small for its drone."""
    return [_round(x) for x in value] if np.ndim(value) else float(f"{value:.4g}")


def _boxes(parts, arm):
    """[(part, its three sides in m, its place in m, its turn about z in rad)], one for each piece."""
    out = []
    for p in parts:
        if isinstance(p["at"], str):
            spots = np.c_[arm / np.sqrt(2) * CORNERS * (1 if p["at"] == "rotors" else 0.5), np.full(4, p["at_z_mm"] / 1000)]
        else:
            spots = np.tile(np.array(p["at"]) / 1000 + [0, 0, p["at_z_mm"] / 1000], (int(p["count"]), 1))
        out += [(p, np.array(p.get("size_mm", (0, 0, 0))) / 1000, spot, np.arctan2(spot[1], spot[0]) if p["at"] == "arms" else 0.0) for spot in spots]   # an arm's first side lies along it
    return out


def _inertia(boxes):
    """kg m^2 about x, y and z: the parts as solid boxes about their common centre of mass."""
    masses, places, own = np.array([p["mass_g"] / 1000 for p, *_ in boxes]), np.array([spot for _, _, spot, _ in boxes]), np.zeros((3, 3))
    for (p, (x, y, z), _, turn), kg in zip(boxes, masses):
        box = kg / 12 * np.diag([y * y + z * z, x * x + z * z, x * x + y * y])
        if _is(p, "propeller"):                                             # it turns
            box[0, 0] = box[1, 1] = (box[0, 0] + box[1, 1]) / 2
        c, s = np.cos(turn), np.sin(turn)
        own += (R := np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])) @ box @ R.T
    places -= masses @ places / masses.sum()
    return np.diag(own) + masses @ ((places ** 2).sum(axis=1)[:, None] - places ** 2)


def _shape(boxes):
    """-> radius and height in m of the smallest upright cylinder around the boxes, and the area in m^2 that they cover together seen along x, y and z."""
    half, at, turn = np.array([b[1] for b in boxes]) / 2, np.array([b[2] for b in boxes]), np.array([b[3] for b in boxes])
    c, s = np.cos(turn), np.sin(turn)
    corners = [np.hypot(at[:, 0] + i * c * half[:, 0] - j * s * half[:, 1], at[:, 1] + i * s * half[:, 0] + j * c * half[:, 1]) for i in (-1, 1) for j in (-1, 1)]
    wide = np.c_[abs(c) * half[:, 0] + abs(s) * half[:, 1], abs(s) * half[:, 0] + abs(c) * half[:, 1], half[:, 2]]                 # along x, y and z
    low, high = (at - wide).min(axis=0), (at + wide).max(axis=0)

    def covered(u, v, inside):
        """The share of 250 x 250 points that lie in a box, times the area they span."""
        a, b = ((np.arange(250) + 0.5) / 250 * (high[k] - low[k]) + low[k] for k in (u, v))
        seen = np.zeros((250, 250), bool)
        for k in range(len(boxes)):
            seen |= inside(k, a[:, None] - at[k, u], b - at[k, v])
        return seen.mean() * (high[u] - low[u]) * (high[v] - low[v])
    area = [covered(u, 2, lambda k, a, b: (abs(a) <= wide[k, u]) & (abs(b) <= half[k, 2])) for u in (1, 0)]
    area.append(covered(0, 1, lambda k, a, b: (abs(c[k] * a + s[k] * b) <= half[k, 0]) & (abs(c[k] * b - s[k] * a) <= half[k, 1])))
    return max(map(np.max, corners)), high[2] - low[2], area


def _lever(bench, motor):
    """m, torque over thrust from a test table without a torque, and A, the current of the motor without a propeller. The speed controller trades voltage for current,
    so the motor carries the battery's current over the throttle; 1 / KV turns it into a torque."""
    Kt = 1 / (motor["kv"] * RPM)                                            # N m/A
    idle = motor.get("idle_current_a", library.IDLE_TORQUE * motor["mass_g"] / Kt)
    torque, T = Kt * (bench["current"] / bench["throttle"] - idle), bench["thrust"]
    return (torque * T).sum() / (T ** 2).sum(), idle


def _fit(x, y, powers, count):
    """`count` coefficients c of the best y = sum of c_k x^k over these powers. Each row weighs 1 / sqrt(y), so that hover counts as
    much as full throttle."""
    weigh = 1 / np.sqrt(y)
    c = np.zeros(count)
    c[list(powers)] = np.linalg.lstsq(x[:, None] ** np.array(powers) * weigh[:, None], y * weigh, rcond=None)[0]
    return c


def _positive_fit(x, y, powers):
    """The best such fit in which no coefficient is negative, so it always rises."""
    fits = [c for n in range(1, len(powers) + 1) for some in combinations(powers, n) if (c := _fit(x, y, some, max(powers) + 1)).min() >= 0]
    return min(fits, key=lambda c: ((polyval(x, c) - y) ** 2 / y).sum())


def _thrust_fit(volts, T, full):
    """Thrust over motor voltage: a cubic, or a cubic through zero, when no motor contradicts it up to the full battery; else the
    best one that always rises. The free cubic of many tables lifts at 0 V."""
    for powers in (range(4), range(1, 4)):
        if len(T) > len(powers) and not _fault(c := np.array(_round(_fit(volts, T, powers, 4))), full):
            return c
    return _positive_fit(volts, T, (1, 2, 3))


def _off(c, x, y, keep):
    """The largest error of a fit over these rows, in words."""
    return f"within {100 * np.abs(polyval(x[keep], c) / y[keep] - 1).max():.1f} % from half the thrust of hover up"


def _fault(coeffs, full):
    """Why no motor has this curve of thrust over voltage up to `full` volts, or None."""
    v = np.linspace(0, full, 1001)
    t = polyval(v, coeffs)
    if t[0] > 0:
        return f"motor_thrust_coeffs give {t[0]:.3g} N at 0 V. A motor without voltage gives nothing, so their first number must be 0 or less"
    if t.max() <= 0:
        return f"motor_thrust_coeffs never give any thrust, up to the {full:.3g} V of a full battery"
    start = int(np.argmax(t > 0))
    if (falls := np.diff(t[start:]) <= 0).any():
        return (f"motor_thrust_coeffs fall above {v[start + np.argmax(falls)]:.3g} V, and a full battery has {full:.3g} V. "
                "The thrust of a motor rises all the way")
    return None


def check(v):
    """Refuse the values {setting: value} of a drone, or of a part of its settings, with one sentence about what cannot be."""
    for name in CF.keys() & v.keys():
        if isinstance(CF[name], list) and len(v[name]) != len(CF[name]):
            raise ConfigError(f"{name} needs {len(CF[name])} values")
    for name in POSITIVE:
        if name in v and not (math.isfinite(v[name]) and v[name] > 0):
            raise ConfigError(f"{name} must be greater than 0, got {v[name]}")
    if "drone_inertia" in v and not min(v["drone_inertia"]) > 0:
        raise ConfigError("drone_inertia needs 3 values greater than 0")
    if not {"motor_thrust_coeffs", "rotor_max_thrust"} <= v.keys():
        return
    full = FULL * v["battery_cells"]
    if fault := _fault(v["motor_thrust_coeffs"], full):
        raise ConfigError(fault)
    most = 4 * min(v["rotor_max_thrust"], float(thrust_curve(v["motor_thrust_coeffs"], full)))
    if most <= v["drone_mass"] * G:
        raise ConfigError(f"the drone cannot lift itself: it weighs {v['drone_mass'] * G:.3g} N, and its four motors give {most:.3g} N at most")


def around(weight, length):
    """{setting: value} of what surrounds a drone `weight` times as heavy and `length` times as large as the Crazyflie: the defaults in
    the same proportions (Field.grows)."""
    def value(f):
        if len(f.grows) == 1:
            return f.grows[0] if weight > PRINTED else f.default
        return _round(np.multiply(f.default, weight ** f.grows[0] * length ** f.grows[1]))
    return {f.name: value(f) for f in FIELDS if f.grows}


# ------------------------------------------------------------------ the report
def _facts(v):
    """The bare drone in hover, from full to empty."""
    c, hover = SimpleNamespace(**v, actuator_effects=["all"]), v["drone_mass"] * G / 4
    grid = np.linspace(0, FULL * c.battery_cells, 2001)
    needs = np.interp(hover, thrust_curve(c.motor_thrust_coeffs, grid), grid)                          # V, at the motor
    watts, ohm = 4 * polyval(hover, c.motor_power_coeffs), c.battery_r0 + c.battery_r1
    soc = np.linspace(1, 0, 401)
    b = c.battery_cells * np.interp(soc, OCV_SOC, OCV_V) - ohm * c.battery_idle_current
    root = b ** 2 - 4 * ohm * watts                                         # v = ocv - ohm (idle + watts / v)
    volts = (b + np.sqrt(np.maximum(root, 0))) / 2
    amps = c.battery_idle_current + watts / volts
    n = int(np.argmin(np.append((root > 0) & (volts > needs), False)))      # it falls once the battery cannot give this voltage any more
    hours = c.battery_capacity_mah / 1000 * np.trapezoid(1 / amps[:n], -soc[:n]) if n else 0.0
    half = len(soc) // 2
    return dict(mass_kg=c.drone_mass, reach_m=c.drone_arm / math.sqrt(2) + c.prop_radius,
                thrust_to_weight=min(c.rotor_max_thrust / hover, thrust_to_weight(c, c.drone_mass, 1.0)[0]), hover_throttle=needs / volts[half],
                hover_rpm=math.sqrt(hover / c.rotor_kf), hover_current_a=amps[half], hover_min=60 * hours)


def _core(drone):
    """How well what decides a flight is known: {weight, size, thrust, battery: maker, worked (out from published numbers), partly (an estimate), estimate, or typed (by the
    user of the Fly page)}. The least known part of each counts."""
    def state(source):
        word = next((t for t in TRUST if source.startswith(t)), "")
        return "typed" if TYPED in source else "maker" if word in SURE else "worked" if word == "Derived" else "estimate"
    of = lambda *names: max((state(drone.values[n]["source"]) for n in names), key=("maker", "worked", "typed", "partly", "estimate").index)
    m = drone.values["drone_mass"]
    guessed = sum(p["mass_g"] * p.get("count", 4 if isinstance(p["at"], str) else 1) for p in drone.parts if "mass_g" in p and p["source"].strip().startswith("Estimated")) / 1000
    return dict(weight="partly" if m["how"] == "computed" and guessed > 0.1 * m["value"] else of("drone_mass"), size=of("drone_arm", "prop_radius"),
                thrust=state(drone.bench_source) if drone.bench_source else of("motor_thrust_coeffs"), battery=of("battery_cells", "battery_capacity_mah"))


def report(drone):
    """Everything a page or the terminal shows about a drone, ready for JSON. No flight. A value with `ideal` acts only in the simple air models of ideal physics and is not
    counted. `core`: how well known weight, size, thrust and battery are."""
    v = {name: x["value"] for name, x in drone.values.items()}
    facts, notes = {k: _round(x) for k, x in _facts(v).items()}, list(drone.notes)
    if facts["thrust_to_weight"] < 1.5:
        notes.append(f"It lifts {facts['thrust_to_weight']:.2g} times its weight, and a cage weighs too.")
    most = float(thrust_curve(v["motor_thrust_coeffs"], FULL * v["battery_cells"]))
    here = {"hover_time": facts["hover_min"], "hover_current": facts["hover_current_a"], "hover_speed": facts["hover_rpm"], "max_thrust": most,
            "payload": facts["mass_kg"] * G * max(facts["thrust_to_weight"] / RESERVE - 1, 0)}
    claims = []
    for name, c in drone.claims.items():
        maker, ours = float(c["value"]), _round(here[name] / UNITS["thrust"].get(c["unit"], 1))
        claims.append(dict(name=name, label=CLAIMS[name][0], maker=maker, here=ours, unit=c["unit"], source=str(c["source"]).strip()))
        if abs(ours / maker - 1) > 0.2:
            notes.append(f"{CLAIMS[name][0]}: the maker promises {maker:g} {c['unit']}, and this description gives {ours:.3g} {c['unit']}.")
    values = [dict(name=name, **x, trust=next((t for t in TRUST if x["source"].startswith(t)), ""), ideal=OF_DRONE[name].when == FITTED) for name, x in drone.values.items()]
    counts = Counter(x["how"] for x in values if not x["ideal"])
    own = bool(drone.key) and drones.path(drone.key).resolve().parent == drones.OWN.resolve()
    return dict(key=drone.key, name=drone.name, about=drone.about, kind=drone.kind, own=own, length=drone.length, weight=drone.weight,
                values=values, core=_core(drone),
                counts={how: counts[how] for how in HOW}, facts=facts, claims=claims, around=around(drone.weight, drone.length), notes=notes)


# ------------------------------------------------------------------ writing a file
def _flow(value):
    return yaml.safe_dump(value, default_flow_style=True, sort_keys=False, allow_unicode=True, width=math.inf).removesuffix("\n").removesuffix("\n...")


def _folded(text, indent, quote=False):
    """A long text over several lines that YAML reads as one."""
    text = json.dumps(text, ensure_ascii=False) if quote else text
    return textwrap.fill(text, 120, initial_indent="" if quote else indent, subsequent_indent=indent, break_long_words=False, break_on_hyphens=False)


def _source(entry, indent):
    """`source: "..."` as the last key of an entry in braces."""
    text = str(entry["source"])
    return f"source: {_folded(text, indent, quote=True)}" if text == " ".join(text.split()) else _flow({"source": text})[1:-1]


def to_yaml(mapping, comment=""):
    """A drone file as one writes it by hand: a comment, name and kind, values, bench, parts, claims."""
    out = [f"# {line}".rstrip() for line in comment.splitlines()]
    out += [_flow({key: mapping[key]})[1:-1] for key in ("name", "kind") if key in mapping]
    out += [f"{key}: {_flow({'name': mapping[key]['name']})[:-1]},\n  {_source(mapping[key], '    ')}}}" for key in ("firmware", "imu") if mapping.get(key)]
    for key, entry in mapping.items():
        if key in NO_VALUES:
            continue
        text = str(entry["source"])
        out += ["", f"{key}:", f"  value: {_flow(entry['value'])}", f"  unit: {_flow(entry['unit'])}"]
        out += ["  source: >-", _folded(text, "    ")] if text and text == " ".join(text.split()) else [f"  {_flow({'source': text})[1:-1]}"]
    if bench := mapping.get("bench"):
        out += ["", "bench:", f"  {_source(bench, '    ')}"]
        out += [f"  {key}: {_flow(bench[key])}" for key in ("voltage", "columns") if key in bench]
        out += ["  rows:", *(f"    - {_flow(row)}" for row in bench["rows"])]
    if parts := mapping.get("parts"):
        out += ["", "parts:"]
        for p in parts:
            out += [f"  - {_flow({k: v for k, v in p.items() if k != 'source'})[:-1]},", f"     {_source(p, '      ')}}}"]
    if claims := mapping.get("claims"):
        out += ["", "claims:"]
        for name, c in claims.items():
            out += [f"  {name}: {_flow({k: v for k, v in c.items() if k != 'source'})[:-1]},", f"    {_source(c, '      ')}}}"]
    return "\n".join(out) + "\n"
