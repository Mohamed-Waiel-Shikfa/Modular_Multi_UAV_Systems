"""The library of parts, and a drone file from a choice of them: frame, motor, propeller, battery.

The records are in modular_uav/drones/parts/*.yaml, each with its source. `assemble` returns the mapping of a drone file: the four numbers that must
be there, `parts` and `bench` (docs/drones.md). When the maker tested this motor with this propeller at the voltage of this battery, `bench` is the
maker's table. Else it is computed at 3.7 V per cell:

    motor voltage   u V                                 u = throttle, V = battery voltage
    motor current   I = (u V - Ke w) / R'               Ke = 60 / (2 pi KV), w = rotor speed in rad/s
    torque          Ke (I - I0) = km w^2                km = cp rho D^5 / (8 pi^3), thrust = kf w^2, kf = ct rho D^4 / (4 pi^2)
    battery current u I                                 the speed controller trades voltage for current
    losses          R' = R (0.9 + 1.6 u)                R = the winding's resistance on the data sheet

The last line is empirical. With R alone, the thrust is 13 % off at half throttle and 30 % at full (median), mostly too high. The rest is the warm winding, the
speed controller, and the coils, whose current lags at speed. The two numbers are a least-error fit to 35 tests by T-Motor and Holybro, 24 motors of
7 to 212 g with propellers of 3 to 20 inches, taking the propellers from the same tests.

How good it is, against 37 makers' tests (median error, and what four of five stay within):
    half throttle, about hover    thrust 5 and 13 %    speed 3 and 7 %    current 10 and 18 %
    full throttle                 thrust 9 and 18 %    speed 4 and 8 %    current 10 and 14 %
The worst are off by half: tables that contradict their motor's own KV (T-Motor F2004, F2203.5) or tiny motors at high speed (F1204). For the Crazyflie
2.1 Brushless the thrust is 4 % low in hover and 31 % at full throttle. A resistance estimated from the weight makes it 21 and 23 % (median). A
propeller of the same size but another shape changes the thrust by 15 % and more, so take the one you fly.
"""
import copy
import functools
import math
from pathlib import Path

import numpy as np
import yaml

from modular_uav.config.fields import ConfigError

FOLDER = Path(__file__).resolve().parents[1] / "drones" / "parts"
KINDS = ("frames", "motors", "propellers", "batteries", "tests")
CELL_V = 3.7                                     # V, nominal voltage of a lithium-polymer cell
RHO, G = 1.225, 9.81                             # kg/m^3, m/s^2
LOSS = 0.9, 1.6                                  # R' / R at no throttle, and what full throttle adds
# What a maker leaves out, from the motor's weight (g, with cable). Both hold because torque grows with the amount of copper and iron: fits to 27 motors.
KT_PER_ROOT_OHM = 6.0e-4                         # Kt / sqrt(R), N m / sqrt(W) per g: half of the motors within 16 %, so R within a third
IDLE_TORQUE = 1.8e-4                             # Kt I0, N m per g: half of the motors within 23 %
PROPELLER_G = 1.5e-4                             # g per mm^2 of diameter for two blades: the six weights that makers state, within 25 %
OVERLOAD = 1.5                                   # times its largest current: refused above. The model and short bursts need the room
STALL = 0.45                                     # of the speed without load at full throttle: refused below. The makers' tests have 0.55 to 0.82
ACCURACY = "Against makers' tests of other pairs its thrust is usually within 13 % in hover and 18 % at full throttle"
THROTTLE = np.array([10, 15, 20, 30, 40, 50, 60, 70, 80, 90, 95, 100]) / 100


@functools.cache
def _read():
    loader = getattr(yaml, "CSafeLoader", yaml.SafeLoader)
    return {kind: yaml.load((FOLDER / f"{kind}.yaml").read_text(), Loader=loader) for kind in KINDS}


@functools.cache
def read(name):
    """The records of drones/parts/<name>.yaml: firmware or imus, which are chosen by name in a drone file."""
    return yaml.load((FOLDER / f"{name}.yaml").read_text(), Loader=getattr(yaml, "CSafeLoader", yaml.SafeLoader))


def library():
    """{"frames", "motors", "propellers", "batteries", "tests"}: lists of records, ready for JSON."""
    return copy.deepcopy(_read())


def motor_model(motor, propeller, throttle, volts):
    """-> thrust N, torque N m, battery current A, rotor speed rad/s at a throttle of 0 to 1 and a battery voltage. Below the start of the motor: 0."""
    u, d = np.asarray(throttle, float), propeller["diameter_mm"] / 1000
    kf, km = propeller["ct"] * RHO * d ** 4 / (4 * math.pi ** 2), propeller["cp"] * RHO * d ** 5 / (8 * math.pi ** 3)
    ke = 60 / (2 * math.pi * motor["kv"])
    r = motor.get("resistance_ohm", (ke / (KT_PER_ROOT_OHM * motor["mass_g"])) ** 2) * (LOSS[0] + LOSS[1] * u)
    i0 = motor.get("idle_current_a", IDLE_TORQUE * motor["mass_g"] / ke)
    a, c = km * r / ke, np.maximum(u * volts - i0 * r, 0.0)             # a w^2 + Ke w = c
    w = 2 * c / (ke + np.sqrt(ke ** 2 + 4 * a * c))
    return kf * w ** 2, km * w ** 2, np.where(w > 0, u * (km * w ** 2 / ke + i0), 0.0), w


def _number(where, given, key):
    v = given.get(key)
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0:
        raise ConfigError(f"{where} needs {key} as a number above 0, got {v!r}")
    return v


def _record(kind, key):
    found = next((r for r in _read()[kind] if r["id"] == key), None)
    if found is None:
        raise ConfigError(f"no {'battery' if kind == 'batteries' else kind[:-1]} is called {key!r} in modular_uav/drones/parts/{kind}.yaml")
    return found


def _frame(given):
    if not isinstance(given, dict):
        return _record("frames", given)
    arm, mass = _number("your own frame", given, "arm_mm"), _number("your own frame", given, "mass_g")
    return dict(name="own frame", arm_mm=arm, mass_g=mass, electronics_g=round(0.4 * mass, 2), size_mm=[0.6 * arm, 0.6 * arm, 0.15 * arm],
                source="Estimated. Your own frame; the electronics weigh 40 % of it, the middle of the library.")


def _battery(given):
    if not isinstance(given, dict):
        return _record("batteries", given)
    cells, capacity, mass = (_number("your own battery", given, k) for k in ("cells", "capacity_mah", "mass_g"))
    if cells != int(cells):
        raise ConfigError(f"your own battery needs cells as a whole number, got {cells!r}")
    side = (mass / 2 * 1000 / 3) ** (1 / 3)                              # mm: 2 g/cm^3 like the packs of the library, three times as long as wide
    return dict(name="own battery", cells=int(cells), capacity_mah=capacity, mass_g=mass, size_mm=[3 * side, side, side], source="Estimated. Your own battery.")


def _maker_test(motor, propeller, cells):
    """The maker's table of this pair, if its voltage is one that a battery with so many cells has."""
    for t in _read()["tests"]:
        if (t["motor"], t["propeller"]) == (motor["id"], propeller["id"]):
            b = t["bench"]
            volts = b["voltage"] if "voltage" in b else np.median([r[b["columns"].index("voltage V")] for r in b["rows"]])
            if 3.5 <= volts / cells <= 4.3:
                return dict(source=t["source"].strip(), **copy.deepcopy(b))


def _computed_bench(motor, propeller, cells):
    volts = CELL_V * cells
    thrust, torque, current, w = motor_model(motor, propeller, THROTTLE, volts)
    allowed = motor.get("max_current_a", math.inf)
    share = w[-1] / (volts * motor["kv"] * math.pi / 30)
    if current[-1] > OVERLOAD * allowed or share < STALL:
        raise ConfigError(f"{motor['name']} cannot turn {propeller['name']} on {cells} cell{'s' * (cells > 1)}: at full throttle it would draw "
                          f"{current[-1]:.1f} A where its maker allows {allowed:g} A, and reach {100 * share:.0f} % of its speed without load. "
                          "Take a smaller propeller, or one with less pitch")
    missing = [word for word, key in (("resistance", "resistance_ohm"), ("idle current", "idle_current_a")) if key not in motor]
    rows = [[round(100 * u), *(float(f"{x:.4g}") for x in (t / G * 1000, q, i, n * 30 / math.pi, volts * i))]
            for u, t, q, i, n in zip(THROTTLE, thrust, torque, current, w) if t > 0]
    guess = f" The {' and the '.join(missing)} of the motor is estimated from its weight." if missing else ""
    return dict(source=f"Derived. Computed for {motor['name']} with {propeller['name']} from KV, resistance and idle current of the motor and the "
                       f"coefficients of the propeller. {ACCURACY}.{guess}",
                voltage=round(volts, 2), columns=["throttle %", "thrust g", "torque N m", "current A", "speed RPM", "power W"], rows=rows)


def assemble(choice):
    """The mapping of a drone file. choice: name (optional), frame (an id or {arm_mm, mass_g}), motor and propeller (ids), battery (an id or {cells,
    capacity_mah, mass_g}), extra_g (optional). A choice that makes no sense is a ConfigError in one sentence."""
    unknown = set(choice) - {"name", "frame", "motor", "propeller", "battery", "extra_g"}
    if unknown or not {"frame", "motor", "propeller", "battery"} <= set(choice):
        raise ConfigError(f"a drone from parts takes frame, motor, propeller, battery, and if you like name and extra_g; got {', '.join(map(str, choice))}")
    frame, battery = _frame(choice["frame"]), _battery(choice["battery"])
    motor, propeller = _record("motors", choice["motor"]), _record("propellers", choice["propeller"])
    extra = choice.get("extra_g") or 0
    if extra:
        _number("a drone from parts", choice, "extra_g")
    arm, d, cells = frame["arm_mm"], propeller["diameter_mm"], battery["cells"]
    if d >= math.sqrt(2) * arm:
        raise ConfigError(f"neighbouring propellers would overlap: {propeller['name']} is {d:g} mm across, and two motors on {frame['name']} are "
                          f"{math.sqrt(2) * arm:.0f} mm apart")
    if cells > motor["cells"][1]:
        raise ConfigError(f"{motor['name']} takes at most {motor['cells'][1]} cell{'s' * (motor['cells'][1] > 1)} in series, and {battery['name']} has {cells}")
    bench = _maker_test(motor, propeller, cells) or _computed_bench(motor, propeller, cells)

    # places in mm: the middle at the centre with the electronics inside, motors and propellers on the arms, the battery below, extra weight under it
    x, y, z = frame["size_mm"]
    tube, (wide, long), (bx, by, bz) = 0.08 * arm, motor["size_mm"], battery["size_mm"]
    cube = (1000 * extra) ** (1 / 3)                                     # as dense as water
    r1 = functools.partial(round, ndigits=1)
    where, known = frame["source"].strip(), "mass_g" in propeller
    parts = [
        dict(part="arm", count=4, at="arms", mass_g=round(frame["mass_g"] / 8, 2), size_mm=[arm, r1(tube), r1(tube)],
             source="Estimated. Half of the frame's weight is in its arms, and they are 8 % as thick as long."),
        dict(part="middle", at=[0, 0, 0], mass_g=round(frame["mass_g"] / 2, 2), size_mm=[r1(x), r1(y), r1(z)], source=where),
        dict(part="motor", count=4, at="rotors", at_z_mm=r1((tube + long) / 2), mass_g=motor["mass_g"], size_mm=[wide, wide, long],
             **{k: motor[k] for k in ("kv", "resistance_ohm", "idle_current_a") if k in motor}, source=motor["source"].strip()),
        dict(part="propeller", count=4, at="rotors", at_z_mm=r1(tube / 2 + long + 0.015 * d),
             mass_g=propeller["mass_g"] if known else round(PROPELLER_G * d ** 2 * propeller["blades"] / 2, 1), size_mm=[d, r1(0.1 * d), r1(0.03 * d)],
             pitch_mm=propeller["pitch_mm"], source=propeller["source"] if known else
             "Estimated. The weight grows with the square of the diameter, within 25 % for the propellers whose maker states it."),
        dict(part="battery", at=[0, 0, r1(-(z + bz) / 2)], mass_g=battery["mass_g"], size_mm=[r1(bx), r1(by), r1(bz)], source=battery["source"].strip()),
        dict(part="electronics", at=[0, 0, 0], mass_g=frame["electronics_g"], size_mm=[r1(0.6 * x), r1(0.6 * y), r1(0.6 * z)],
             source="Estimated. Flight controller, speed controllers, receiver and wiring for a frame of this size.")]
    if extra:
        parts.append(dict(part="extra weight", at=[0, 0, r1(-z / 2 - bz - cube / 2)], mass_g=extra, size_mm=[r1(cube)] * 3, source="Estimated. Chosen by you."))
    return dict(name=choice.get("name") or f"{frame['name']} with {motor['name']}",
                drone_arm=dict(value=arm / 1000, unit="m", source=where),
                prop_radius=dict(value=d / 2000, unit="m", source=propeller["source"]),
                battery_cells=dict(value=cells, unit=None, source=battery["source"].strip()),
                battery_capacity_mah=dict(value=float(battery["capacity_mah"]), unit="mAh", source=battery["source"].strip()),
                bench=bench, parts=parts)
