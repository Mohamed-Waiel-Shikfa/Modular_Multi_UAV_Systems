"""The library of parts (modular_uav/drones/parts/): every record is complete, and a choice of parts gives a drone file that can fly."""
import json
import math
import re

import numpy as np
import pytest

from modular_uav.config import parts
from modular_uav.config.fields import ConfigError

LIB = parts.library()
BY_ID = {kind: {r["id"]: r for r in rows} for kind, rows in LIB.items()}
TRUST = {"Measured", "Data sheet", "Derived", "Estimated"}
G = 9.81
NEEDED = {                                                     # kind: {key: (smallest, largest)}
    "propellers": dict(diameter_mm=(40, 508), pitch_mm=(10, 400), blades=(2, 6), ct=(0.02, 0.35), cp=(0.005, 0.3)),
    "motors": dict(kv=(80, 30000), mass_g=(1, 300), max_current_a=(0.5, 100)),
    "batteries": dict(cells=(1, 12), capacity_mah=(100, 30000), mass_g=(3, 4000)),
    "frames": dict(arm_mm=(30, 800), mass_g=(0.5, 5000), electronics_g=(1, 2000)),
    "tests": {}}
MAY = {"motors": dict(resistance_ohm=(0.01, 5), idle_current_a=(0, 5), idle_voltage_v=(1, 30)), "propellers": dict(mass_g=(0.1, 200))}
SIZES = {"motors": 2, "batteries": 3, "frames": 3}
GOOD = {                                                       # the smallest to the largest: frame, motor, propeller, battery
    "thumb": ("crazyflie-2", "bitcraze-7x16", "crazyflie-45-35", "bitcraze-1s-250"),
    "brushless": ("crazyflie-brushless", "bitcraze-08028-kv10000", "crazyflie-55-35", "bitcraze-1s-350"),
    "2 inch": ("iflight-titan-x2", "t-motor-m1002-kv14000", "gemfan-2015-2", "tattu-2s-650"),
    "3 inch": ("iflight-titan-x3", "t-motor-f1404-kv2900", "gemfan-3028-3", "tattu-4s-850"),
    "5 inch": ("iflight-evoque-f5", "t-motor-v2208-kv1950", "t-motor-t5146", "tattu-6s-1300"),
    "7 inch": ("iflight-titan-x7", "t-motor-v2812-kv925", "t-motor-t7546", "gens-ace-6s-4000"),
    "X500": ("holybro-x500-v2", "holybro-air2216ii-kv920", "holybro-t1045ii", "tattu-4s-5200"),
    "X650": ("holybro-x650", "t-motor-mn4014-kv330", "t-motor-p15x5", "tattu-6s-10000"),
    "20 inch": ({"arm_mm": 400, "mass_g": 1500}, "t-motor-mn501-s-kv300", "t-motor-p20x6", {"cells": 6, "capacity_mah": 16000, "mass_g": 1974})}


def choice(name, **change):
    return dict(zip(("frame", "motor", "propeller", "battery"), GOOD[name]), name=name) | change


def column(bench, name):
    return np.array([r[[c.split()[0] for c in bench["columns"]].index(name)] for r in bench["rows"]], float)


def grams(drone):
    return sum(p["mass_g"] * p.get("count", 1) for p in drone["parts"])


# ------------------------------------------------------------------ the records
@pytest.mark.parametrize("kind", NEEDED)
def test_every_record_is_complete(kind):
    rows = LIB[kind]
    assert len({r["id"] for r in rows}) == len(rows)
    for r in rows:
        assert re.fullmatch(r"[a-z0-9.-]+", r["id"]) and r["name"], r
        assert r["source"].split(".")[0] in TRUST, r["id"]
        assert kind == "propellers" or "https://" in r["source"], r["id"]
        for key, (low, high) in NEEDED[kind].items():
            assert low <= r[key] <= high, (r["id"], key)
        for key, (low, high) in MAY.get(kind, {}).items():
            assert low <= r.get(key, low) <= high, (r["id"], key)
        if kind in SIZES:
            assert len(r["size_mm"]) == SIZES[kind] and min(r["size_mm"]) > 0, r["id"]
    json.dumps(rows)


def test_propellers_are_possible():
    """No propeller turns more power into thrust than an ideal one (momentum theory), and all UIUC data is cited."""
    for p in LIB["propellers"]:
        assert p["ct"] ** 1.5 * math.sqrt(2 / math.pi) / p["cp"] < 0.9, p["id"]
    head = (parts.FOLDER / "propellers.yaml").read_text().split("\n- ")[0]
    assert "UIUC Propeller Database, Vols 1-4" in head and "no licence" in head


def test_tests_name_known_parts_and_rise():
    for t in LIB["tests"]:
        assert t["motor"] in BY_ID["motors"] and t["propeller"] in BY_ID["propellers"], t["id"]
        for name in ("throttle", "thrust", "speed", "current"):
            assert (np.diff(column(t["bench"], name)) > 0).all(), (t["id"], name)


# ------------------------------------------------------------------ from a choice to a drone file
@pytest.mark.parametrize("name", GOOD)
def test_a_sensible_choice_gives_a_drone_that_lifts(name):
    d = parts.assemble(choice(name))
    json.dumps(d)
    assert d["name"] == name
    for key, unit in (("drone_arm", "m"), ("prop_radius", "m"), ("battery_cells", None), ("battery_capacity_mah", "mAh")):
        assert set(d[key]) == {"value", "unit", "source"} and d[key]["unit"] == unit and d[key]["value"] > 0
    found = {p["part"]: p for p in d["parts"]}
    assert set(found) == {"arm", "middle", "motor", "propeller", "battery", "electronics"}
    assert found["motor"]["count"] == found["propeller"]["count"] == found["arm"]["count"] == 4
    assert found["motor"]["kv"] > 0 and found["propeller"]["pitch_mm"] > 0
    for p in d["parts"]:
        assert p["mass_g"] > 0 and len(p["size_mm"]) == 3 and p["source"].split(".")[0] in TRUST and p["at"], p
    bench = d["bench"]
    assert bench["source"].split(".")[0] in TRUST
    assert 4 * column(bench, "thrust").max() > 1.3 * grams(d)
    for word in ("throttle", "thrust", "speed", "current"):
        assert (np.diff(column(bench, word)) > 0).all(), word


def test_the_crazyflies_and_the_x500_weigh_what_they_weigh():
    assert grams(parts.assemble(choice("thumb"))) == pytest.approx(27, abs=0.3)
    assert grams(parts.assemble(choice("brushless"))) == pytest.approx(34, abs=0.3)
    assert 1500 < grams(parts.assemble(choice("X500"))) < 2100


def test_the_makers_table_beats_the_computation():
    d = parts.assemble(choice("X500"))
    assert d["bench"]["voltage"] == 16 and d["bench"]["rows"][0] == [30, 210, 0.03, 1.44, 4042, 23]
    assert d["bench"]["source"].startswith("Data sheet. Holybro")
    three = parts.assemble(choice("X500", battery="gens-ace-3s-2200"))["bench"]       # measured at 16 V, which 3 cells never give
    assert three["source"].startswith("Derived.") and three["voltage"] == pytest.approx(11.1)


def test_extra_weight_and_own_parts():
    plain, loaded = parts.assemble(choice("20 inch")), parts.assemble(choice("20 inch", extra_g=300))
    assert grams(loaded) - grams(plain) == pytest.approx(300)
    assert plain["drone_arm"]["value"] == 0.4 and plain["battery_cells"]["value"] == 6
    assert "name" in parts.assemble({k: v for k, v in choice("X500").items() if k != "name"})


@pytest.mark.parametrize("base, change, says", [
    ("X500", dict(propeller="t-motor-p18x6.1"), "overlap"),
    ("5 inch", dict(battery="tattu-4s-1550", motor="bitcraze-7x16"), "cell"),
    ("20 inch", dict(motor="t-motor-v2208-kv1950"), "its maker allows 43.2 A"),
    ("brushless", dict(frame={"arm_mm": 150, "mass_g": 20}, propeller="gws-slow-flyer-8x4.3"), "speed"),
    ("X500", dict(motor="warp-drive"), "warp-drive"),
    ("X500", dict(frame={"arm_mm": -1, "mass_g": 100}), "arm_mm"),
    ("X500", dict(battery={"cells": 4}), "capacity_mah"),
    ("X500", dict(extra_g=-5), "extra_g"),
    ("X500", dict(colour="red"), "colour")])
def test_nonsense_is_refused_in_one_sentence(base, change, says):
    with pytest.raises(ConfigError, match=re.escape(says)) as e:
        parts.assemble(choice(base, **change))
    assert "\n" not in str(e.value)


# ------------------------------------------------------------------ the motor model
def test_the_model_agrees_with_the_makers():
    """At hover, half throttle: the thrust within 15 % for the middle of the makers' tests, and never off by more than a quarter."""
    off = []
    for t in LIB["tests"]:
        motor, propeller, b = BY_ID["motors"][t["motor"]], BY_ID["propellers"][t["propeller"]], t["bench"]
        throttle = column(b, "throttle") / 100
        volts = column(b, "voltage") if "voltage V" in b["columns"] else np.full(len(throttle), b["voltage"])
        i = int(abs(throttle - 0.5).argmin())
        thrust = parts.motor_model(motor, propeller, throttle[i], volts[i])[0]
        off.append(abs(thrust / (column(b, "thrust")[i] * G / 1000) - 1))
    assert np.median(off) < 0.15 and max(off) < 0.25
