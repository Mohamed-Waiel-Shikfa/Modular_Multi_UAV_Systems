"""Drone files (modular_uav/drones/, config/describe.py): what a maker publishes becomes the numbers of a drone, one place per
number, the order of precedence, what follows from the size of a drone, and drones that fly."""
import json
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml
from numpy.polynomial.polynomial import polyfit, polyval

from modular_uav import __version__
from modular_uav.config import ConfigError, describe, drones, load, parts
from modular_uav.config.fields import BY_NAME, FIELDS
from modular_uav.config.loader import derive
from modular_uav.models import cage, module
from modular_uav.physics.actuators import BITCRAZE_2015, Actuators, thrust_curve, thrust_to_weight
from modular_uav.tasks import run
from modular_uav.utils import cluster, results

BRUSHLESS, X500 = ["--drone", "crazyflie_brushless"], ["--drone", "holybro_x500_v2"]
OF_DRONE = [f for f in FIELDS if f.drone]
CF = {f.name: f.default for f in OF_DRONE}
SIZE = {k: CF[k] for k in ("drone_arm", "prop_radius", "battery_cells", "battery_capacity_mah")}
LARGE = dict(drone_arm=0.25, prop_radius=0.13, battery_cells=4, battery_capacity_mah=5000)
RPM = 2 * np.pi / 60


def drone_file(bench=None, parts=None, claims=None, name=None, **values):
    """The mapping of a drone file with these values, each in the unit of its setting."""
    d = {k: dict(value=v, unit=BY_NAME[k].unit, source="Measured. By us.") for k, v in values.items()}
    return {**d, **{k: v for k, v in dict(name=name, bench=bench, parts=parts, claims=claims).items() if v is not None}}


def values(mapping):
    return {k: v["value"] for k, v in describe.describe(mapping).values.items()}


def part(part="battery", mass_g=100.0, at=(0, 0, 0), **more):
    return dict(part=part, mass_g=mass_g, at=at if isinstance(at, str) else list(at), source="Data sheet. The shop.", **more)


def table(columns=("throttle %", "voltage V", "thrust g", "speed RPM", "current A"), rows=None):
    """A test table of one motor; by default the Crazyflie's: Bitcraze's test of the whole drone, less its electronics, over four."""
    if rows is None:
        amps, grams, volts, duty, rpm = BITCRAZE_2015[1:].T
        rows = np.c_[duty, volts, grams / 4, rpm, (amps - 0.24) / 4].tolist()
    return dict(source="Measured. A thrust stand.", columns=list(columns), rows=rows)


def coefficients(*argv):
    c = load(list(argv))
    return module.coefficients(module.types(c, [0])[0])


# ------------------------------------------------------------------ the files
@pytest.mark.parametrize("name", drones.names())
def test_every_value_of_a_shipped_drone_has_a_unit_and_a_source(name):
    """The first word of a source says how far to trust the value."""
    d = describe.describe(name)
    assert list(d.values) == [f.name for f in OF_DRONE]
    for key, v in d.values.items():
        assert v["unit"] == BY_NAME[key].unit, key
        assert v["source"].split(".")[0] in describe.TRUST, key
    assert d.name and d.about


# What the report may call odd about a shipped drone, because the comment or a source of its file explains it
EXPLAINED = {
    "holybro_x500_v2": ["Hover time"], "holybro_x650": ["bench test covers", "Hover time", "Load it can carry"], "droneblocks_dexi_5": ["Hover time", "Load it can carry"],
    "geprc_mark4_lr8": ["cannot have turned as fast", "Load it can carry"], "t_drones_m1200": ["Hover time", "Load it can carry"],
    "deepspace_seeker3": ["bench test covers"]}


@pytest.mark.parametrize("name", drones.names())
def test_a_shipped_drone_makes_sense(name):
    """Heavier than it is without its battery, light enough to steer with room to spare, and nothing odd that its file does not explain."""
    r, parts = describe.report(d := describe.describe(name)), d.parts
    bare = sum(p["mass_g"] * p.get("count", 4 if isinstance(p["at"], str) else 1) for p in parts if "battery" not in p["part"]) / 1000
    facts = r["facts"]
    assert bare < facts["mass_kg"] < facts["mass_kg"] * facts["thrust_to_weight"] / describe.RESERVE
    assert 0.15 < facts["hover_throttle"] < 0.75
    assert [n for n in r["notes"] if not any(words in n for words in EXPLAINED.get(name, []))] == []


def test_no_two_shipped_drones_share_a_name():
    assert len({drones.title(n) for n in drones.names()}) == len(drones.names())


@pytest.mark.parametrize("name", ["crazyflie", "crazyflie_brushless"])
def test_the_crazyflies_give_every_value(name, capsys):
    assert all(v["how"] != "computed" for v in describe.describe(name).values.values())
    load(["--drone", name])
    assert capsys.readouterr().err == ""


def test_the_default_drone_is_the_crazyflie_and_its_numbers_are_the_defaults():
    c = load([])
    assert c.drone == "crazyflie"
    assert all(getattr(c, k) == v["value"] == BY_NAME[k].default for k, v in describe.describe("crazyflie").values.items())


def test_a_drone_of_ones_own_is_found_by_its_name(tmp_path, monkeypatch):
    """my_drones/ is searched after the shipped ones. A title is there even when the file is gone."""
    monkeypatch.setattr(drones, "OWN", tmp_path / "my_drones")
    assert drones.own() == []
    drones.OWN.mkdir()
    (drones.OWN / "shop_drone.yaml").write_text(describe.to_yaml(drone_file(name="Shop Drone", drone_mass=0.03, **SIZE)))
    (drones.OWN / "crazyflie.yaml").write_text("name: not this one\n")
    assert drones.own() == ["crazyflie", "shop_drone"]
    assert load(["--drone", "shop_drone"]).drone_mass == 0.03
    assert load(["--drone", "crazyflie"]).drone_mass == 0.027
    assert describe.report(describe.describe("shop_drone"))["own"] and not describe.report(describe.describe("crazyflie"))["own"]
    assert [drones.title(n) for n in ("shop_drone", "crazyflie_brushless", "a/gone_one.yaml")] \
        == ["Shop Drone", "Crazyflie 2.1 Brushless", "gone one"]


def test_the_kind_of_a_drone_groups_it():
    """The Fly page lists the drones by it. A file may leave it out."""
    kind = lambda source: describe.report(describe.describe(source))["kind"]
    assert [kind(n) for n in ("crazyflie", "crazyflie_brushless", "holybro_x500_v2", WHOLE)] == ["palm", "palm", "workhorse", None]
    assert yaml.safe_load(describe.to_yaml({"kind": "racer", **WHOLE}))["kind"] == "racer"


# ------------------------------------------------------------------ which value counts
def test_flag_beats_scenario_beats_drone_file_beats_default(tmp_path):
    s = tmp_path / "s.yaml"
    s.write_text("drone: crazyflie_brushless\nbattery_capacity_mah: 400\nbattery_r0: 0.2\n")
    c = load(["--scenario", str(s), "--battery_r0", "0.3"])
    assert (c.drone_mass, c.battery_capacity_mah, c.battery_r0) == (0.034, 400.0, 0.3)
    assert [c._source[k] for k in ("drone_mass", "battery_capacity_mah", "battery_r0", "meet_z")] \
        == ["drone", "scenario", "cli", "default"]
    assert load(["--scenario", str(s), "--drone", "crazyflie"]).drone_mass == 0.027        # a flag picks the file too


def test_settings_that_follow_a_drone_value_follow_the_chosen_drone():
    assert load(BRUSHLESS).motor_lag_comp == drones.read("crazyflie_brushless")["motor_tau_rise"]["value"]


def test_written_beats_computed_beats_estimated_beats_copied():
    sparse = drone_file(drone_mass=0.05, **SIZE)
    how = lambda d: {k: v["how"] for k, v in describe.describe(d).values.items()}
    assert how(sparse)["rotor_kf"] == "estimated" and how(sparse)["imu_bits"] == "copied"
    assert how({**sparse, "bench": table()})["rotor_kf"] == "computed"
    given = {**sparse, "bench": table(), **drone_file(rotor_kf=3e-10, imu_bits=12)}
    assert how(given)["rotor_kf"] == how(given)["imu_bits"] == "given" and values(given)["rotor_kf"] == 3e-10


def test_what_is_worked_out_is_said_in_one_line(tmp_path, capsys):
    """How many values of each kind, and the command that lists them."""
    path = tmp_path / "mine.yaml"
    path.write_text(yaml.safe_dump(drone_file(drone_mass=0.05, **SIZE)))
    load(["--drone", str(path)])
    load(["--drone", str(path)])                                              # and only once
    said = capsys.readouterr().err
    assert said.count("\n") == 1 and "5 given" in said and "estimated" in said and f"--task drone --drone {path}" in said


# ------------------------------------------------------------------ mistakes, each refused in one sentence
WHOLE = drone_file(drone_mass=0.027, **SIZE)


@pytest.mark.parametrize("change, message", [
    (dict(drone_mass=dict(value=27, unit="g", source="Measured.")), "drone_mass is in kg, not in g"),
    (dict(drone_weight=dict(value=1, unit="kg", source="Measured.")), "unknown value(s) drone_weight"),
    (dict(meet_z=dict(value=1, unit="m", source="Measured.")), "meet_z is not a property of a drone"),
    (drone_file(drone_inertia=[1e-5, 1e-5]), "drone_inertia needs 3 values"),
    (drone_file(drone_mass="heavy"), "drone_mass = 'heavy' is not a valid float"),
    (dict(rotor_kf=dict(value=1, unit="N/RPM^2")), "rotor_kf needs a value, a unit and a source"),
    (drone_file(drone_mass=0), "drone_mass must be greater than 0"),
    (dict(drone_mass=None), "leaves out a weight"),
    (dict(prop_radius=None, battery_cells=None), "leaves out prop_radius, battery_cells"),
    (dict(kind="huge"), "kind is palm, racer, workhorse or heavy, not 'huge'"),
    (dict(parts="heavy"), "parts is a list"),
    (dict(parts=[part(weight=3)]), "battery: unknown key(s) weight"),
    (dict(parts=[dict(part="arm")]), "arm needs mass_g, at and source"),
    (dict(parts=[part(at="wings")]), "battery: at is"),
    (dict(parts=[part(at=[0, 1])]), "battery: at is"),
    (dict(parts=[part("motor", 2, "rotors", count=3)]), "motor: at: rotors puts one at each of the four"),
    (dict(parts=[part(mass_g="heavy")]), "battery: mass_g must be a number"),
    (dict(parts=[part(kv=900)]), "battery: only a motor has kv"),
    (dict(parts=[part(mass_g=30)]), "the parts weigh 0.03 kg, more than drone_mass (0.027 kg)"),
    (dict(bench=dict(rows=[[1, 2]])), "bench needs source, columns and rows"),
    (dict(bench=table(["throttle %", "voltage V", "thrust g", "speed RPM", "efficiency g/W"])), "unknown column 'efficiency g/W'"),
    (dict(bench=table(["throttle %", "voltage V", "thrust lbs", "speed RPM", "current A"])), "thrust is in g, kg or N, not in 'lbs'"),
    (dict(bench=table(["throttle %", "voltage V", "thrust g", "torque N m", "current A"])), "bench needs a column for speed"),
    (dict(bench=table(["throttle %", "torque N m", "thrust g", "speed RPM", "current A"])), "bench needs a voltage"),
    (dict(bench=table(rows=[[50, 3.7, 8, 16000, 0.4], [60, 3.7, 10, 18000], [70, 3.7, 12, 20000, 0.6]])),
     "row 2 of bench has 4 numbers, and there are 5 columns"),
    (dict(bench=table(rows=[[50, 3.7, 8, 16000, 0.4]])), "bench needs at least 3 rows"),
    (dict(claims=dict(top_speed=dict(value=3, unit="m/s", source="Data sheet."))), "unknown claim(s) top_speed"),
    (dict(claims=dict(hover_time=dict(value=3, unit="h", source="Data sheet."))), "hover_time is in min, not in 'h'"),
    (drone_file(motor_thrust_coeffs=[0.02, 0.04, 0, 0]), "motor_thrust_coeffs give 0.02 N at 0 V"),
    (drone_file(motor_thrust_coeffs=[-1, 0.01, 0, 0]), "motor_thrust_coeffs never give any thrust"),
    (drone_file(motor_thrust_coeffs=[0, 0.1, -0.015, 0]), "motor_thrust_coeffs fall above 3.33 V, and a full battery has 4.2 V"),
    (drone_file(drone_mass=0.2, rotor_max_thrust=0.15), "cannot lift itself"),
    (drone_file(motor_thrust_coeffs=[0, 0.01, 0, 0]), "cannot lift itself"),
])
def test_a_mistake_in_a_drone_file_is_named(change, message):
    wrong = {k: v for k, v in {**WHOLE, **change}.items() if v is not None}
    with pytest.raises(ConfigError) as e:
        describe.describe(wrong)
    assert message in str(e.value) and "\n" not in str(e.value)


@pytest.mark.parametrize("text", ["- a list\n", "drone_mass: {value: 1\n", ""])
def test_a_file_that_is_no_drone_is_refused_by_its_name(tmp_path, text):
    (tmp_path / "x.yaml").write_text(text)
    with pytest.raises(SystemExit, match="x.yaml"):
        load(["--drone", str(tmp_path / "x.yaml")])


def test_an_unknown_drone_lists_the_ones_there_are():
    with pytest.raises(SystemExit, match="crazyflie, crazyflie_brushless, deepspace_seeker3"):
        load(["--drone", "parrot"])


@pytest.mark.parametrize("flags, message", [
    (["--motor_thrust_coeffs", "0.02,0.04,0,0"], "0.02 N at 0 V"),           # this left 1 of 6,001 points of the curve, and the drone fell
    (["--motor_thrust_coeffs", "0,0.1,-0.015,0"], "fall above"),
    (["--drone_mass", "0.07"], "cannot lift itself"),
])
def test_the_same_mistakes_on_the_command_line(flags, message):
    with pytest.raises(SystemExit) as e:
        load(flags)
    assert message in str(e.value)


def test_a_curve_may_fall_above_the_full_battery():
    """No motor ever gets that voltage, so the table that turns thrust into voltage ends before it."""
    c = load(["--motor_thrust_coeffs", "0,0.09,-0.01,0"])                    # highest at 4.5 V
    vehicle = SimpleNamespace(n=1, scale=np.ones(1), kf=np.ones(1), km=np.ones(1), mass=np.ones(1))
    thrust, volts = Actuators(c, vehicle, np.random.default_rng(0)).curve
    assert np.all(np.diff(thrust) > 0) and 4.2 < volts[-1] < 4.6


# ------------------------------------------------------------------ the bench test
def test_a_perfect_bench_test_gives_back_its_motor():
    """A table written from the equations of a motor: Kt (V - Ke w) / R = Q. The same coefficients and the same delay come out."""
    KV, R, kf, lever, J, m = 920, 0.2, 1.3e-5, 0.014, 5e-5, 1.6
    Kt, volts = 1 / (KV * RPM), np.linspace(4, 16, 13)
    w = (-Kt ** 2 / R + np.sqrt((Kt ** 2 / R) ** 2 + 4 * kf * lever * Kt * volts / R)) / (2 * kf * lever)
    T = kf * w ** 2
    rows = np.c_[volts / 16 * 100, T, lever * T, w, lever * T * w / 0.8].tolist()
    v = values(drone_file(drone_mass=m, rotor_inertia_jr=J, **LARGE, parts=[part("motor", 64, "rotors", kv=KV)],
                          bench=dict(source="Measured. Ours.", voltage=16, rows=rows,
                                     columns=["throttle %", "thrust N", "torque N m", "speed rad/s", "power W"])))
    hover = np.sqrt(m * 9.81 / 4 / kf)
    assert v["rotor_kf"] == pytest.approx(kf * RPM ** 2, rel=1e-3)
    assert v["rotor_km"] == pytest.approx(lever * kf * RPM ** 2, rel=1e-3)
    assert v["rotor_max_thrust"] == pytest.approx(T[-1], rel=1e-3)
    assert v["motor_tau_rise"] == pytest.approx(J / (Kt ** 2 / R + 2 * lever * kf * hover), rel=0.03)
    assert v["motor_fall_coeff"] == pytest.approx(1 / (2 * hover * v["motor_tau_rise"]), rel=1e-3)
    assert thrust_curve(v["motor_thrust_coeffs"], volts) == pytest.approx(T, rel=0.03)
    assert polyval(T[4:], v["motor_power_coeffs"]) == pytest.approx((lever * T * w / 0.8)[4:], rel=0.05)


def test_a_fit_that_lifts_at_0_volt_is_not_taken():
    """The free cubic through the X500's table gives thrust at 0 V, which made the simulated drone fall."""
    d = describe.describe("holybro_x500_v2")
    volts = d.bench["throttle"] * d.bench["voltage"]
    assert polyfit(volts, d.bench["thrust"], 3)[0] > 0
    c = d.values["motor_thrust_coeffs"]["value"]
    assert c[0] == 0 and thrust_curve(c, volts[3:]) == pytest.approx(d.bench["thrust"][3:], rel=0.05)


def test_a_table_that_levels_off_still_gives_a_curve_that_rises():
    """Any cubic through it falls before the battery is full."""
    rows = [[d, 3.7, 16 / (1 + np.exp(-(0.037 * d - 1.5) / 0.25)), 100 * d + 8000, 0.01 * d] for d in range(20, 71, 5)]
    c = values({**WHOLE, "bench": table(rows=rows)})["motor_thrust_coeffs"]
    assert c[0] == 0 and min(c) >= 0 and max(c) > 0


def test_units_of_a_table():
    """Kilograms, millinewton metres, shares and rad/s say the same as newtons, newton metres, per cent and RPM."""
    a = table(["throttle %", "voltage V", "thrust N", "speed RPM", "torque N m", "power W"],
              [[k * 10, 3.7, 0.0981 * k, 3000 * k, 0.001 * k, k] for k in (3, 5, 7)])
    b = table(["throttle 1", "voltage V", "thrust kg", "speed rad/s", "torque mN m", "current A"],
              [[k / 10, 3.7, 0.01 * k, 100 * np.pi * k, k, k / 3.7] for k in (3, 5, 7)])
    one, two = (describe.describe({**WHOLE, "bench": t}).bench for t in (a, b))
    assert all(np.allclose(one[k], two[k]) for k in ("throttle", "voltage", "thrust", "speed", "torque", "power"))


# ------------------------------------------------------------------ what a maker does not say in one number, but in others
def ideal_motor(KV=920, R=0.2, kf=1.3e-5, lever=0.014, volts=16.0, idle=0.6, steps=13):
    """A test table without a torque, from the equations of a motor behind a speed controller that trades voltage for current."""
    Kt, u = 1 / (KV * RPM), np.linspace(0.25, 1, steps)
    v = u * volts - idle * R                                                  # what the idle current costs
    w = (-Kt ** 2 / R + np.sqrt((Kt ** 2 / R) ** 2 + 4 * kf * lever * Kt * v / R)) / (2 * kf * lever)
    amps = lever * kf * w ** 2 / Kt + idle                                    # in the motor
    return dict(source="Measured. Ours.", voltage=volts, columns=["throttle %", "thrust N", "speed rad/s", "current A"],
                rows=np.c_[100 * u, kf * w ** 2, w, u * amps].tolist())


def test_the_torque_follows_from_the_current_of_the_motor():
    """The current of the battery over the throttle, less what the motor takes without a propeller, times 1 / KV."""
    d = drone_file(drone_mass=1.6, **LARGE, bench=ideal_motor(), parts=[part("motor", 64, "rotors", kv=920, idle_current_a=0.6)])
    v = describe.describe(d).values
    assert v["rotor_km"]["value"] / v["rotor_kf"]["value"] == pytest.approx(0.014, rel=1e-3) and v["rotor_km"]["how"] == "computed"


def test_that_torque_beside_the_ones_that_makers_measured():
    """docs/drones.md says how far it is off."""
    lib, off = parts.library(), {}
    motors = {m["id"]: m for m in lib["motors"]}
    tables = {t["id"]: (motors[t["motor"]], t["bench"]) for t in lib["tests"] if any(c.startswith("torque") for c in t["bench"]["columns"])}
    m1200 = drones.read("t_drones_m1200")
    tables["m1200"] = next(p for p in m1200["parts"] if p["part"] == "motor"), m1200["bench"]
    for name, (motor, bench) in tables.items():
        b = describe._bench({"source": "", **{k: v for k, v in bench.items() if k != "source"}})
        off[name] = describe._lever(b, motor)[0] / ((b["torque"] * b["thrust"]).sum() / (b["thrust"] ** 2).sum()) - 1
    assert len(off) >= 6 and max(map(abs, off.values())) < 0.08, off


def test_the_delay_of_a_motor_follows_from_its_resistance_when_the_table_cannot_tell():
    """A table whose speeds do not fit the KV of the motor says nothing about the delay. The resistance on the data sheet does."""
    table = ideal_motor()
    KV, J, R = 920 * 0.5, 5e-5, 0.2                                           # a motor of this KV cannot turn as fast as in the table
    told = lambda **motor: describe.describe(drone_file(drone_mass=1.6, rotor_inertia_jr=J, **LARGE, bench=table, parts=[part("motor", 64, "rotors", kv=KV, **motor)]))
    d, unknown = told(resistance_ohm=R), told()
    v = {k: x["value"] for k, x in d.values.items()}
    hover, Ke = 1.6 * 9.81 / 4, 1 / (KV * RPM)
    w, u = np.sqrt(hover / v["rotor_kf"]) * RPM, np.interp(hover, d.bench["thrust"], d.bench["throttle"])
    drag = 2 * hover * v["rotor_km"] / v["rotor_kf"] / w
    assert v["motor_tau_rise"] == pytest.approx(J / (Ke ** 2 / (R * (parts.LOSS[0] + parts.LOSS[1] * u)) + drag), rel=1e-3)
    assert d.values["motor_tau_rise"]["how"] == d.values["motor_fall_coeff"]["how"] == "computed" and not any("cannot have turned" in n for n in d.notes)
    assert unknown.values["motor_tau_rise"]["how"] == "estimated" and any("cannot have turned" in n for n in unknown.notes)


def test_the_fastest_change_of_speed_is_the_torque_at_standstill():
    Kt, R, J = 1 / (920 * RPM), 0.2, 5e-5
    d = drone_file(drone_mass=1.6, rotor_inertia_jr=J, **LARGE, bench=ideal_motor(idle=0), parts=[part("motor", 64, "rotors", kv=920, idle_current_a=0)])
    assert values(d)["motor_slew_max"] == pytest.approx(Kt * 16 / R / J, rel=1e-3)


def test_the_body_is_as_large_as_its_parts():
    """A cylinder around everything but the propellers, and the outline of the boxes from the front, the side and above, where one box hides another."""
    boxes = [part("propeller", 5, "rotors", at_z_mm=80, size_mm=[260, 30, 8]), part("motor", 50, "rotors", at_z_mm=20, size_mm=[30, 30, 40]),
             part("frame", 300, size_mm=[200, 100, 40]), part("battery", 500, (0, 0, -40), size_mm=[140, 60, 40]), part("inside", 100, size_mm=[50, 50, 20])]
    v = describe.describe(drone_file(parts=boxes, **LARGE)).values
    arm = 0.25 / np.sqrt(2)
    assert v["body_radius"]["value"] == pytest.approx(np.hypot(arm + 0.015, arm + 0.015), rel=1e-3)
    assert v["body_height"]["value"] == pytest.approx(0.04 + 0.06, rel=1e-3)
    motors = 2 * 0.03 * 0.04                                                  # one hides the other
    front, side, top = 0.1 * 0.04 + 0.06 * 0.04 + motors, 0.2 * 0.04 + 0.14 * 0.04 + motors, 0.2 * 0.1 + 4 * 0.03 ** 2
    assert v["drag_frame_area"]["value"] == pytest.approx([front, side, top], rel=0.02)
    assert all(v[k]["how"] == "computed" for k in ("body_radius", "body_height", "drag_frame_area"))


def test_an_arm_is_seen_across():
    arms = [part("arm", 100, "arms", size_mm=[250, 20, 10]), part("battery", 500, size_mm=[1, 1, 1])]
    front, side, top = values(drone_file(parts=arms, **LARGE))["drag_frame_area"]
    assert front == side == pytest.approx(2 * (0.25 + 0.01) / np.sqrt(2) * 0.01, rel=0.02)
    assert top == pytest.approx(2 * 0.5 * 0.02 - 0.02 ** 2, rel=0.03)         # two crossed bars


def test_a_part_without_a_size_leaves_the_body_an_estimate():
    v = describe.describe(drone_file(parts=[part("battery", 500), part("frame", 500, size_mm=[200, 100, 40])], **LARGE)).values
    assert v["body_radius"]["how"] == v["drag_frame_area"]["how"] == "estimated" and v["drone_inertia"]["how"] == "computed"


def test_the_air_and_the_balance_of_a_rotor_follow_from_the_propeller():
    d = describe.describe(drone_file(drone_mass=1.6, rotor_kf=1.3e-7, **LARGE, parts=[part("propeller", 12.5, "rotors")]))
    v = {k: x["value"] for k, x in d.values.items()}
    assert v["aero_rotor_drag_kd"] == pytest.approx(1.5 * 1.3e-7 / RPM ** 2 / 0.13, rel=1e-3)
    assert v["imbalance_mue"] == pytest.approx(0.0125 * 0.13 / 1000, rel=1e-3)
    assert d.values["aero_rotor_drag_kd"]["how"] == d.values["imbalance_mue"]["how"] == "estimated"


def test_the_current_of_the_electronics_is_the_sum_of_their_power():
    boxes = [part("battery", 500), part("computer", 50, power_w=6), part("radio", 20, power_w=0.7, count=2)]
    v = describe.describe(drone_file(drone_mass=1.6, parts=boxes, **LARGE)).values["battery_idle_current"]
    assert v["value"] == pytest.approx(7.4 / 14.8, rel=1e-3) and v["how"] == "computed"
    boxes[1]["source"] = "Estimated. Nobody says."
    assert describe.describe(drone_file(drone_mass=1.6, parts=boxes, **LARGE)).values["battery_idle_current"]["how"] == "estimated"
    alone = [values(drone_file(drone_mass=m, **LARGE))["battery_idle_current"] * 14.8 for m in (0.027, 1.6, 13.5)]
    assert alone == pytest.approx([0.9, 3, 3], rel=1e-3)                      # W: more does not follow from the weight


def test_a_battery_can_give_its_resistance():
    pack = lambda **more: describe.describe(drone_file(drone_mass=1.6, **LARGE, parts=[part("battery", 500, **more)])).values
    v = pack(resistance_ohm=0.03, c_rating=100)                               # measured beats the rating
    assert v["battery_r0"]["value"] + v["battery_r1"]["value"] == pytest.approx(0.03, rel=1e-3) and v["battery_r0"]["how"] == "computed"


def test_the_most_thrust_with_a_battery_that_can_hardly_give_the_power():
    """The voltage at which the battery gives what the motors take. Looked for step by step, it jumped between two voltages and the drone seemed too weak to fly."""
    c = load(["--drone", "droneblocks_dexi_5", "--realism", "full"])
    ratio, thrust, volts = thrust_to_weight(c, c.drone_mass, 1.0)
    amps = c.battery_idle_current + 4 * polyval(thrust, c.motor_power_coeffs) / volts
    assert volts == pytest.approx(6 * 4.2 - (c.battery_r0 + c.battery_r1) * amps, abs=0.01) and 1.5 < ratio < 4


def test_the_software_and_the_sensor_of_a_drone_bring_their_numbers():
    """From the library, unless the file says otherwise. An assumed one stays an estimate."""
    says = "Data sheet. The shop."
    d = drone_file(drone_mass=0.7, **LARGE, imu_bits=12)
    known = describe.describe({**d, "firmware": dict(name="betaflight", source=says), "imu": dict(name="icm-42688-p", source=says)}).values
    assert known["imu_gyro_lpf_hz"]["value"] == 209 and known["imu_acc_range_g"]["value"] == 16 and known["imu_bits"]["value"] == 12
    assert known["imu_gyro_lpf_hz"]["how"] == known["imu_acc_noise_density"]["how"] == "given"
    assert known["imu_gyro_lpf_hz"]["source"].startswith("Firmware.") and known["imu_gyro_lpf_hz"]["source"].endswith("The shop.")
    guess = describe.describe({**d, "firmware": dict(name="px4", source="Estimated. The shop does not say.")}).values["imu_gyro_lpf_hz"]
    assert guess["value"] == 40 and guess["how"] == "estimated" and guess["source"].startswith("Estimated. The shop does not say.")
    bitcraze = describe.describe({**d, "firmware": dict(name="crazyflie", source=says)}).values
    assert all(bitcraze[k]["value"] == CF[k] for k in ("pwm_battery_compensation", "pwm_bits", "imu_gyro_lpf_hz", "imu_acc_lpf_hz"))


@pytest.mark.parametrize("name", drones.names())
def test_a_shipped_drone_has_few_estimates(name):
    """Of the numbers that a real flight feels. What only the simple air models use is marked and not counted."""
    r = describe.report(describe.describe(name))
    estimates = {v["name"] for v in r["values"] if v["how"] == "estimated" and not v["ideal"]}
    usual, crazyflie = {"imbalance_mue", "aero_rotor_drag_kd", "battery_idle_current", "battery_r0", "battery_r1"}, {"body_radius", "drag_frame_area", "motor_slew_max"}
    software = {"pwm_battery_compensation", "pwm_bits", "imu_gyro_lpf_hz", "imu_acc_lpf_hz"}              # its owner chooses it
    more = dict(hglrc_my15={"drone_mass"}, t_drones_m1200=software, droneblocks_dexi_5={"drag_frame_area"},
                crazyflie=crazyflie, crazyflie_brushless={"body_height", *crazyflie}).get(name, set())
    assert len(estimates) == r["counts"]["estimated"] and estimates <= usual | more, estimates


def test_the_same_for_every_drone_means_that():
    """The numbers that no rule adapts to a drone: the Crazyflie's own sheet calls them so too, although its file says that they are estimates. A copy of a number that
    does depend on the drone is an estimate."""
    of = lambda name: {k: v["how"] for k, v in describe.describe(name).values.items()}                             # noqa: E731
    same = {k for k, how in of("holybro_x500_v2").items() if how == "copied"}
    assert {"spread_mass", "motor_noise_std", "drag_frame_cd"} <= same and "imbalance_mue" not in same
    assert {k for k, how in of("crazyflie").items() if how == "copied"} <= same and of("crazyflie")["spread_mass"] == "copied"
    assert of("crazyflie_brushless")["spread_mass"] == "copied" and of("crazyflie_brushless")["motor_slew_max"] == "estimated"
    assert describe.describe("crazyflie_brushless").values["motor_slew_max"]["source"].startswith("Copied")


def test_the_report_says_how_well_the_heart_of_a_drone_is_known():
    core = lambda source: describe.report(describe.describe(source))["core"]
    assert core("deepspace_seeker3") == dict(weight="worked", size="maker", thrust="maker", battery="maker")
    assert core("holybro_x500_v2")["weight"] == "partly" and core("hglrc_my15")["weight"] == "estimate" and core("t_drones_m1200")["thrust"] == "worked"
    assert set(core("crazyflie").values()) == {"maker"}
    typed = {k: {**v, "source": "Estimated. Typed on the Fly page."} for k, v in WHOLE.items()}
    assert core(typed) == dict(weight="typed", size="typed", thrust="estimate", battery="typed")


def test_an_estimate_that_somebody_wrote_is_still_one():
    d = drone_file(drone_mass=1.6, **LARGE)
    d["battery_r0"] = dict(value=0.01, unit="ohm", source="Estimated. My guess.")
    v = {x["name"]: x for x in describe.report(describe.describe(d))["values"]}
    assert v["battery_r0"]["how"] == "estimated" and v["drone_mass"]["how"] == "given"
    assert {n for n, x in v.items() if x["ideal"]} == {"fitted_ground", "fitted_drag", "fitted_downwash"}


# ------------------------------------------------------------------ the parts
def test_the_inertia_of_the_parts():
    """Four points at the rotors, a box in the middle and one below, by hand."""
    parts = [part("motor", 50, "rotors", size_mm=[1e-3, 1e-3, 1e-3]), part("frame", 300, size_mm=[200, 100, 40]),
             part("battery", 500, (0, 0, -60), size_mm=[140, 45, 35])]
    z = -0.5 * 0.06                                                           # m, the common centre of mass of the 1 kg
    J = 4 * 0.05 * np.array([0.25 ** 2 / 2, 0.25 ** 2 / 2, 0.25 ** 2]) + (0.5 * z ** 2 + 0.5 * (0.06 + z) ** 2) * np.array([1, 1, 0])
    for m, (x, y, h) in ((0.3, (0.2, 0.1, 0.04)), (0.5, (0.14, 0.045, 0.035))):
        J += m / 12 * np.array([y * y + h * h, x * x + h * h, x * x + y * y])
    alone = values(drone_file(parts=parts, **LARGE))
    assert alone["drone_mass"] == 1.0 and alone["drone_inertia"] == pytest.approx(J, rel=1e-3)
    heavier = values(drone_file(parts=parts, drone_mass=1.2, **LARGE))        # screws and cables lie where the parts do
    assert heavier["drone_inertia"] == pytest.approx(1.2 * J, rel=1e-3)


def test_an_arm_lies_along_itself():
    """Four thin rods from the middle to the motors."""
    rods = part("arm", 100, "arms", size_mm=[250, 1e-3, 1e-3])
    J = values(drone_file(parts=[rods, part("battery", 1e-3)], **LARGE))["drone_inertia"]
    assert J == pytest.approx(4 * 0.1 * 0.25 ** 2 / 3 * np.array([0.5, 0.5, 1]), rel=1e-3)


def test_too_few_parts_do_not_make_an_inertia():
    """Motors alone, named for their KV, are not the drone."""
    d = describe.describe(drone_file(drone_mass=0.027, parts=[part("motor", 2.7, "rotors", kv=14000)], **SIZE))
    assert d.values["drone_inertia"]["how"] == "estimated" and any("40 %" in n for n in d.notes)


# ------------------------------------------------------------------ the estimates, and drones whose numbers were measured
def test_a_drone_of_the_crazyflies_size_gets_the_crazyflies_numbers():
    """What is scaled from the Crazyflie is the Crazyflie's again at its size. Propeller, its drag and balance, power and flight software come from other drones."""
    v = values(WHOLE)
    for k in CF.keys() - {"rotor_kf", "rotor_km", "motor_power_coeffs", "motor_fall_coeff", "ground_spacing", "pwm_bits", "pwm_battery_compensation", "aero_rotor_drag_kd",
                          "fitted_drag", "imbalance_mue"}:
        assert np.allclose(v[k], CF[k], rtol=0.02), k


SHOP_PAGE = {                                     # Bitcraze's shop pages and data sheet of the Crazyflie 2.1 Brushless; the board is what is left
    **drone_file(drone_mass=0.034, drone_arm=0.05, prop_radius=0.0275, battery_cells=1, battery_capacity_mah=350),
    "parts": [dict(part="propeller", at="rotors", pitch_mm=35, source="Data sheet. 55 mm, 35 mm pitch. No weight."),
              part("motor", 2.4, "rotors", kv=10000, size_mm=[10.7, 10.7, 13.8]), part("battery", 9.1, (0, 0, 8), size_mm=[33, 20, 8]),
              part("board and legs", 15.3, size_mm=[70, 70, 5])]}
CRAZYFLIE_PARTS = [part("propeller", 0.3, "rotors", size_mm=[46, 5, 2]), part("motor", 2.7, "rotors", kv=14000, size_mm=[7, 7, 16]),
                   part("battery", 7.1, (0, 0, 7), size_mm=[30, 20, 7]), part("board and mounts", 7.9, size_mm=[60, 60, 5])]


def test_the_brushless_from_its_shop_page_beside_the_measured_one():
    """docs/drones.md has the whole table. What comes out badly stands there and in the source of the value."""
    v, real = values(SHOP_PAGE), values("crazyflie_brushless")
    ratio = lambda k: np.divide(v[k], real[k])
    assert ratio("rotor_kf") == pytest.approx(1, abs=0.1)
    assert ratio("rotor_km") == pytest.approx(1, abs=0.15)
    hover = 0.034 * 9.81 / 4
    assert polyval(hover, v["motor_power_coeffs"]) == pytest.approx(polyval(hover, real["motor_power_coeffs"]), rel=0.15)
    assert ratio("motor_tau_rise") == pytest.approx(1, abs=0.3)
    assert np.all((ratio("drone_inertia") > 0.7) & (ratio("drone_inertia") < 1.45))


def test_the_crazyflie_from_its_bench_test_beside_the_measured_one():
    d = {**drone_file(drone_mass=0.027, **SIZE), "bench": table(), "parts": CRAZYFLIE_PARTS}
    v = values(d)
    volts = np.array([1.9, 2.5, 3.1])                                         # from hover to full throttle on a tired battery
    assert thrust_curve(v["motor_thrust_coeffs"], volts) == pytest.approx(thrust_curve(CF["motor_thrust_coeffs"], volts), rel=0.03)
    assert polyval(0.0662, v["motor_power_coeffs"]) == pytest.approx(polyval(0.0662, CF["motor_power_coeffs"]), rel=0.03)
    assert v["rotor_inertia_jr"] == pytest.approx(CF["rotor_inertia_jr"], rel=0.4)
    assert np.all((np.array(v["drone_inertia"]) > [1.2e-5, 1.2e-5, 2.2e-5]) & (np.array(v["drone_inertia"]) < [2.4e-5, 2.4e-5, 3.2e-5]))   # as published
    assert 0.4 < v["motor_tau_rise"] / CF["motor_tau_rise"] < 1               # computed too fast, and its source says so


# ------------------------------------------------------------------ the report
@pytest.mark.parametrize("name", drones.names())
def test_the_report_is_plain_data_and_quick(name):
    d = describe.describe(name)
    describe.report(d)
    t = time.perf_counter()
    r = describe.report(d)
    assert time.perf_counter() - t < 0.05
    assert json.loads(json.dumps(r)) == r
    assert sum(r["counts"].values()) == len(OF_DRONE) - 3 and len(r["values"]) == len(OF_DRONE)       # three act only in the simple air models
    assert all(v["trust"] in describe.TRUST for v in r["values"])
    assert set(r["facts"]) == {"mass_kg", "reach_m", "thrust_to_weight", "hover_throttle", "hover_rpm", "hover_current_a", "hover_min"}


def test_the_facts_of_the_crazyflie_are_the_crazyflies():
    """Bitcraze promises 7 minutes of flight with the stock battery, and its bench test has about 1.9 A in hover."""
    f = describe.report(describe.describe("crazyflie"))["facts"]
    assert f["hover_rpm"] == pytest.approx(np.sqrt(0.027 * 9.81 / 4 / 3.16e-10), rel=1e-3)
    assert 6 < f["hover_min"] < 9 and 1.6 < f["hover_current_a"] < 2.3 and 0.4 < f["hover_throttle"] < 0.6


def test_a_claim_stands_beside_our_number():
    claims = dict(hover_time=dict(value=30, unit="min", source="Data sheet. The shop."), max_thrust=dict(value=25, unit="g", source="Data sheet."))
    r = describe.report(describe.describe({**WHOLE, "claims": claims}))
    here = {c["name"]: c for c in r["claims"]}
    assert here["hover_time"]["maker"] == 30 and here["hover_time"]["here"] == pytest.approx(r["facts"]["hover_min"], rel=0.01)
    assert here["max_thrust"]["unit"] == "g" and 10 < here["max_thrust"]["here"] < 30
    assert any("30 min" in n for n in r["notes"]) and not any("25 g" in n for n in r["notes"])


@pytest.mark.parametrize("name", drones.names())
def test_a_written_file_says_the_same(name):
    raw = drones.read(name)
    text = describe.to_yaml(raw, "a.yaml: a drone.\n\nTwo lines.")
    assert text.startswith("# a.yaml: a drone.\n#\n# Two lines.\n") and yaml.safe_load(text) == raw
    assert max(map(len, text.splitlines())) <= 200


# ------------------------------------------------------------------ what surrounds the drone follows its size
def test_nothing_around_the_crazyflie_moves():
    """With the default drone every setting is the number in the list, and a payload grows no latch."""
    c, heavy = load([]), load(["--drone_mass", "0.031"])
    for f in FIELDS:
        if f.grows:
            assert getattr(c, f.name) == getattr(heavy, f.name) == f.default, f.name


def test_cage_and_latch_grow_with_the_drone_unless_they_are_set(tmp_path):
    d = describe.describe("holybro_x500_v2")
    c = load([*X500, "--strut_radius", "0.004"])
    assert c.box_size == pytest.approx([0.12 * d.length, 0.12 * d.length, 0.05 * d.length], rel=0.01)
    assert c.bushing_pull_off_force == pytest.approx(9.8 * d.weight, rel=5e-3)
    assert c.elastic_dock_stiffness == pytest.approx(1e4 * d.weight / d.length, rel=5e-3)
    assert c.bushing_freq_hz == pytest.approx(80 / np.sqrt(d.length), rel=5e-3)
    assert c.strut_radius == 0.004 and c._source["box_size"] == "default"
    assert load([*X500, "--drone_mass", "3"]).bushing_pull_off_force == c.bushing_pull_off_force
    s = tmp_path / "s.yaml"
    s.write_text("box_size: [0.8, 0.8, 0.3]\n")
    assert load([*X500, "--scenario", str(s)]).box_size == [0.8, 0.8, 0.3]
    assert describe.report(d)["around"]["box_size"] == c.box_size


def test_a_large_drone_gets_a_cage_of_carbon_tubes():
    """Solid printed rods around both Crazyflies, carbon tubes around larger drones, on struts that bend by the same share of their length
    under any drone. A wall as thick as the radius is a solid rod."""
    kind = lambda *args: module.types(load(["--scenario", "scenarios/box/pair.yaml", *args]), [0])[0]                      # noqa: E731
    small, large, solid, d = kind(), kind(*X500), kind(*X500, "--rod_wall", "0.1"), describe.describe("holybro_x500_v2")
    share = lambda t: t.cage_mass / t.drone_mass                                                                           # noqa: E731
    assert small.rod_inside == small.strut_inside == solid.rod_inside == 0 and large.rod_inside == pytest.approx(large.rod_radius - 0.001)
    assert share(large) < 0.35 and share(solid) > 0.9
    assert large.strut_radius ** 3 / (d.weight * d.length ** 2) == pytest.approx(small.strut_radius ** 3, rel=0.01)          # sag of a tube: weight x length^3 / radius^3
    assert [load(x).cage_material for x in ([], BRUSHLESS, X500)] == ["pla", "pla", "carbon"] and load([*X500, "--cage_material", "petg"]).cage_material == "petg"


def test_a_large_drone_is_steered_more_slowly():
    assert load(X500).att_wn_yaw < load(X500).att_wn_rp < load([]).att_wn_rp
    assert [load(x).imu_gyro_lpf_hz for x in ([], BRUSHLESS, X500)] == [80, 80, 30]
    full = ["--realism", "full"]                                                                     # large rotors push back while they speed up
    assert load([*full]).yaw_rolloff_hz == load([*full, *BRUSHLESS]).yaw_rolloff_hz == 2 and load([*full, *X500]).yaw_rolloff_hz < 0.7


def test_an_included_structure_is_raised_like_one_on_its_own():
    """A pyramid of four large drones is taller than the usual height at which modules dock. Nobody chose that height, so it is raised; one that somebody chose stays."""
    from modular_uav.dock.mission import Mission
    pyramid, large = "scenarios/tetra/4.yaml", ["--drone", "t_drones_m1200"]
    world = lambda *more: derive(load(["--scenario", "scenarios/world/zoo.yaml", *large, *more]), pyramid)       # noqa: E731
    alone = Mission(load(["--scenario", pyramid, *large])).cfg
    assert Mission(world()).cfg.meet_z == alone.meet_z > 1.5 and Mission(world("--meet_z", "4")).cfg.meet_z == 4


def test_included_scenarios_grow_too(tmp_path):
    s = tmp_path / "s.yaml"
    s.write_text("cage: tetra\nlayout: pyramid\n")
    world = load([*X500, "--include", str(s)])
    assert derive(world, str(s)).tetra_edge == world.tetra_edge > 1
    s.write_text("cage: tetra\nlayout: pyramid\ntetra_edge: 1.8\n")
    assert derive(world, str(s)).tetra_edge == 1.8


@pytest.mark.parametrize("shape, layout", [("box", "square"), ("tetra", "pyramid"), ("triangle", "rows"), ("hex", "rows"), ("dodeca", "rows")])
def test_the_grown_cage_clears_a_drone_of_any_size(shape, layout):
    c = load(["--cage", shape, "--layout", layout])
    for length in [*np.geomspace(0.5, 20, 60), 0.83742]:                       # the last one failed when sizes had three digits
        for k, v in describe.around(1.0, length).items():
            setattr(c, k, v)
        c.drone_arm, c.prop_radius = CF["drone_arm"] * length, CF["prop_radius"] * length
        assert cage.check_clearance(c) is None, length


def test_a_cage_that_is_too_small_is_still_refused():
    c = load([*BRUSHLESS, "--box_size", "0.12", "0.12", "0.05"])
    assert "make the cage bigger" in module.check(c, module.types(c, [0]))
    c = load(BRUSHLESS)
    assert module.check(c, module.types(c, [0])) is None


# ------------------------------------------------------------------ saved results and the cluster
def test_a_drone_changed_since_the_run_makes_it_stale():
    now, before = load(["--drone_mass", "0.03"]), load([])
    assert results.changed_settings(before, now) == ["drone_mass: 0.027 -> 0.03"]
    assert results.changed_settings(now, before) == ["drone_mass: 0.03 -> 0.027"]
    assert results.changed_settings(now, now) == results.changed_settings(before, before) == []
    unaware = {k: v for k, v in results.settings(before).items() if not k.startswith("drone")}        # a setting that a run does not know counts as its default
    assert results.changed_settings(unaware, before) == [] and results.changed_settings(unaware, now) == ["drone_mass: 0.027 -> 0.03"]


def test_the_cluster_gets_the_drones_of_ones_own(tmp_path, monkeypatch):
    monkeypatch.setattr(results, "ROOT", tmp_path)
    assert "my_drones" not in cluster.sent()
    (tmp_path / "my_drones").mkdir()
    assert "my_drones" in cluster.sent()


# ------------------------------------------------------------------ the guide
GUIDE = (Path(__file__).resolve().parents[1] / "docs" / "drones.md").read_text()


def test_the_guide_covers_every_value_that_follows_the_drone():
    assert not [f.name for f in OF_DRONE if f.drone == "needed" and f.name not in GUIDE]


def test_the_example_of_the_guide_is_the_x500():
    """What a reader types from the chapter gives the drone of our own file, though it lumps some parts together."""
    chapter = GUIDE.split("## From a shop page to a flight")[1].split("\n## ")[0]
    typed = yaml.safe_load("\n".join(block.split("```")[0] for block in chapter.split("```yaml\n")[1:]))
    ours, theirs = describe.describe("holybro_x500_v2"), describe.describe(typed)
    assert theirs.name == "My X500" and theirs.claims["hover_time"]["value"] == 18
    for key in ("drone_mass", "rotor_kf", "rotor_km", "motor_tau_rise", "rotor_inertia_jr"):
        assert theirs.values[key]["value"] == pytest.approx(ours.values[key]["value"], rel=0.05), key
    assert theirs.values["drone_inertia"]["value"] == pytest.approx(ours.values["drone_inertia"]["value"], rel=0.1)


# ------------------------------------------------------------------ the numbers reach the module
def test_the_crazyflie_is_the_module_it_always_was():
    """Digit for digit: the coefficients of the bare Crazyflie before drone files."""
    d = coefficients("--task", "hover", "--cage", "none")
    assert (d.M, d.KF, d.KM, d.L, d.PROP_RADIUS, d.MAX_RPM) == (0.027, 3.16e-10, 7.94e-12, 0.046, 0.0231348,
                                                             np.sqrt(2.25 * 0.027 * 9.81 / (4 * 3.16e-10)))
    assert np.array_equal(d.J, np.diag([1.4e-5, 1.4e-5, 2.17e-5]))
    assert np.array_equal(d.ROTORS, 0.046 / np.sqrt(2) * np.array([[1, -1], [-1, -1], [-1, 1], [1, 1]]))
    assert (d.GND_EFF_COEFF, d.DW_COEFF_1, d.DW_COEFF_2, d.DW_COEFF_3, d.DW_MIN_WIDTH) == (11.36859, 2267.18, 0.16, -0.11, 0.0397)
    assert np.array_equal(d.DRAG_COEFF, [9.1785e-7, 9.1785e-7, 10.311e-7])


def test_scaled_copies_of_any_drone_are_dynamically_similar():
    """Twice as long: 8 times the mass and thrust, the same thrust to weight, a hover speed 1/sqrt(2) as high."""
    c = load(BRUSHLESS)
    small, big = (module.coefficients(module.types(SimpleNamespace(**{**vars(c), "cage": "none", "drone_scale": k}), [0])[0])
                  for k in ("1", "2"))
    assert big.M == pytest.approx(8 * small.M) and big.M == pytest.approx(8 * 0.034)
    assert big.KF * big.MAX_RPM ** 2 == pytest.approx(8 * small.KF * small.MAX_RPM ** 2)
    assert np.sqrt(big.M / big.KF) == pytest.approx(np.sqrt(small.M / small.KF) / np.sqrt(2))
    assert np.allclose(big.J, 32 * small.J) and np.allclose(big.ROTORS, 2 * small.ROTORS)


# ------------------------------------------------------------------ other drones fly
def test_only_the_crazyflie_hovers_with_the_crazyflies_own_controller():
    ideal = ["--task", "hover", "--realism", "ideal"]
    assert [load([*ideal, *d]).hover_controller for d in ([], BRUSHLESS, X500)] == ["stock", "geometric", "geometric"]
    assert load([*ideal, *X500, "--hover_controller", "stock"]).hover_controller == "stock"


@pytest.mark.parametrize("sim, drone, realism", [("mujoco", BRUSHLESS, "full"), ("pybullet", BRUSHLESS, "full"),
                                                 ("mujoco", X500, "full"), ("mujoco", X500, "ideal")])
def test_another_drone_hovers(sim, drone, realism, tmp_path):
    """Its own motors, battery and air: it holds its place within the 5 cm of the hover check."""
    assert run(load([*drone, "--task", "hover", "--cage", "none", "--hover_target", "0,0,0.8", "--rise_t", "1", "--hover_duration", "6",
                     "--sim", sim, "--realism", realism, "--layers", "none", "--output_folder", str(tmp_path)])) == 0


def test_a_large_drone_does_not_shake_itself_out_of_its_cage(tmp_path):
    """The cage of a pyramid has many times the drone's own inertia. On thin struts, with a controller too fast for it, the X500 tumbled."""
    assert run(load(["--task", "hover", "--cage", "tetra", *X500, "--rise_t", "2", "--hover_duration", "6", "--layers", "none", "--output_folder", str(tmp_path)])) == 0


def test_a_large_drone_takes_its_time():
    """All times grow with the square root of the length, as for any copy that flies the same manoeuvre."""
    c, big = load([]), load(X500)
    for name in ("rise_t", "close_t", "hover_duration"):
        assert getattr(big, name) == pytest.approx(getattr(c, name) * np.sqrt(describe.describe("holybro_x500_v2").length), rel=0.01), name
    assert load([*X500, "--rise_t", "3"]).rise_t == 3


def test_the_rating_of_a_battery_counts():
    """C times the capacity is the current at which a cell falls from 4.2 to 3.5 V."""
    pack = lambda **more: values(drone_file(drone_mass=0.7, drone_arm=0.12, prop_radius=0.065, battery_cells=6, battery_capacity_mah=1500,       # noqa: E731
                                            parts=[dict(part="battery", at=[0, 0, 0], mass_g=240, size_mm=[76, 39, 44], source="Data sheet. x", **more)]))
    ohm = lambda v: v["battery_r0"] + v["battery_r1"]                                                                                             # noqa: E731
    assert ohm(pack(c_rating=100)) == pytest.approx(6 * 0.7 / 150, rel=0.01) and ohm(pack()) == pytest.approx(6 * 0.7 / 60, rel=0.01)


def test_two_x500_dock_with_no_other_setting(tmp_path):
    assert run(load(["--scenario", "scenarios/box/pair.yaml", *X500, "--layers", "none", "--output_folder", str(tmp_path)])) == 0


# ------------------------------------------------------------------ task: drone
def test_a_drone_is_shown_and_its_uncertain_numbers_are_named(tmp_path, capsys):
    """What a maker's table gives is good. What comes from estimated parts, a formula or the size is flown with other values."""
    from modular_uav.config import describe
    from modular_uav.tasks import drone
    asked = {name: [row[0][0] for row in drone.uncertain(describe.report(describe.describe(name)))] for name in ("crazyflie", "holybro_x500_v2")}
    assert "drone_mass" not in asked["crazyflie"] and "drone_inertia" not in asked["crazyflie"], "both are measured"
    assert {"drone_mass", "drone_inertia", "motor_tau_rise"} <= set(asked["holybro_x500_v2"]) and "rotor_kf" not in asked["holybro_x500_v2"]
    assert run(load(["--task", "drone", "--drone", "holybro_x500_v2", "--drone_test", "none", "--output_folder", str(tmp_path)])) == 0
    said, kept = capsys.readouterr().out, json.loads((tmp_path / "drone.json").read_text())
    assert "weighs 1.5 kg" in said and "the maker says 18 min" in said and "box_size" in said
    assert kept["report"]["name"] == "Holybro X500 V2" and kept["flights"] == kept["estimates"] == []


def test_an_estimate_decides_when_fewer_flights_pass_without_it(tmp_path, monkeypatch):
    from modular_uav.tasks import drone

    def fly(specs, *_, on_done=None, **__):
        """Two dock, except with half of the inertia, where seed 1 fails."""
        out = [{**s, "exit_code": int(s["what"] == ("drone_inertia", 0.5) and s["overrides"]["seed"] == 1),
                "summary": {"missions": [{"log": {"final" if s["what"] == "hover" else "hover": {"err_cm": 1.5}}}]}} for s in specs]
        return [on_done(r) or r for r in out]
    monkeypatch.setattr(drone, "run_many", fly)
    assert run(load(["--task", "drone", "--drone", "holybro_x500_v2", "--engines", "mujoco", "--output_folder", str(tmp_path)])) == 0
    kept = json.loads((tmp_path / "drone.json").read_text())
    assert kept["flights"] == [dict(what=w, passed=3, of=3, error_cm=1.5) for w in ("hover", "dock")]
    assert [e["name"] for e in kept["estimates"] if e["matters"]] == ["drone_inertia"] and len(kept["advice"]) == 1
    assert next(e["names"] for e in kept["estimates"] if e["name"] == "battery_r0") == ["battery_r0", "battery_r1"] and kept["version"] == __version__
    assert "0.5 times the value only 2 of 3 dock" in kept["advice"][0] and "stopwatch" in kept["advice"][0]


@pytest.mark.parametrize("name", drones.names())
def test_a_shipped_drone_brings_its_test_along(name, tmp_path):
    """It was flown with the numbers that its file gives today (else: python -m modular_uav.tasks.drone NAME), and somebody who never flew it sees the result."""
    from modular_uav.tasks import drone
    from modular_uav.viz import hangar
    came = hangar.tested(name, tmp_path)
    assert came and all(f["passed"] == f["of"] >= 3 for f in came["flights"]) and came["version"]
    flown = {n for e in came["estimates"] for n in e["names"]}
    left = {v["name"] for v in describe.report(describe.describe(name))["values"] if v["how"] == "estimated" and not v["ideal"]} - flown
    assert name.startswith("crazyflie") or left <= {"pwm_bits", "pwm_battery_compensation"}, "every estimate was flown with other values"
    mine = tmp_path / "again" / "drone.json"
    mine.parent.mkdir()
    mine.write_text(json.dumps(dict(report=describe.report(describe.describe(name)), flights=[], estimates=[], advice=["mine"])))
    assert hangar.tested(name, tmp_path)["advice"] == ["mine"]
    drone.keep(name, dict(version="9", report=dict(values=[]), flights=[], estimates=[], advice=[]), tmp_path / "record.json")
    assert json.loads((tmp_path / "record.json").read_text())[name]["version"] == "9"


def test_a_record_of_other_numbers_is_not_shown(tmp_path, monkeypatch):
    from modular_uav.tasks import drone
    from modular_uav.viz import hangar
    kept = drone.shipped()
    kept["holybro_x500_v2"]["values"]["drone_inertia"][0] *= 1.01
    monkeypatch.setattr(hangar, "shipped", lambda: kept)
    assert hangar.tested("holybro_x500_v2", tmp_path) is None and hangar.tested("holybro_x650", tmp_path)
