"""When a setting has an effect: one rule per field (`Field.when` in fields.py), read by everything that shows settings.

A rule is a small dictionary, so the Fly page gets it as JSON and hides what is not used (viz/replay/settings.js
`rule`). text() says the same rule in words, for --help and the pages. Rules look at the model that
is really chosen: `aero: auto` counts as analytic under realism: full.
"""


def eq(field, value):
    return {"field": field, "eq": value}


def neq(field, value):
    return {"field": field, "neq": value}


def isin(field, *values):
    return {"field": field, "in": list(values)}


def includes(field, item):
    """One effect or layer of a list is switched on."""
    return {"field": field, "includes": item}


def is_set(field):
    """Neither null nor an empty list."""
    return {"field": field, "set": True}


def all_(*rules):
    return {"all": list(rules)}


def any_(*rules):
    return {"any": list(rules)}


def on(field):
    return eq(field, True)


# ---------------------------------------------------------------- the choices most rules are about
DOCK, HOVER, REPLAY, ROS2 = (eq("task", t) for t in ("dock", "hover", "replay", "ros2"))
ASSEMBLY = neq("task", "hover")                       # every task that docks modules
BENCHMARK = eq("task", "physics_benchmark")
ABLATION, TESTBENCH, BATCH = eq("task", "ablation"), eq("task", "testbench"), eq("task", "batch")
FLIGHTS, DRONE = eq("task", "real_flights"), eq("task", "drone")
GATE, SCORECARD = isin("task", "gate", "testbench"), isin("task", "scorecard", "testbench")
JUDGED = isin("task", "gate", "scorecard", "testbench")                # the studies with a pass or fail
ENSEMBLE = isin("task", "gate", "scorecard", "testbench", "ablation")  # every study made of many flights

ANALYTIC, REGULARISED, NS = (eq("aero", a) for a in ("analytic", "regularised", "navier_stokes"))
FITTED = isin("aero", "upstream", "regularised")
COMPLIANT, ELASTIC = eq("structure", "compliant"), eq("structure", "elastic")
WELDS = all_(ASSEMBLY, COMPLIANT)                      # the springs between rigid cages
BREAKABLE = all_(ASSEMBLY, isin("structure", "compliant", "elastic"))        # joints between docked modules that can break
CRAZYFLIE, ONBOARD = eq("actuators", "crazyflie"), eq("sensing", "onboard")
WIND = isin("wind", "mean", "ou", "dryden")
MOCAP, LIGHTHOUSE, UWB = (all_(ONBOARD, eq("positioning", p)) for p in ("mocap", "lighthouse", "uwb"))
RECORDS = neq("layers", ["none"])


def aero(*effects):
    return all_(ANALYTIC, *(includes("aero_effects", e) for e in effects))


def motor(effect):
    return all_(CRAZYFLIE, includes("actuator_effects", effect))


def sensor(effect, model=ONBOARD):
    return all_(model, includes("sensor_effects", effect))


# ---------------------------------------------------------------- reading rules
def parts(rule):
    """The conditions that must all hold, nested `all` flattened."""
    if not rule:
        return []
    return [p for r in rule["all"] for p in parts(r)] if "all" in rule else [rule]


def fields(rule):
    """Every field a rule looks at."""
    if not rule:
        return set()
    nested = rule.get("all", []) + rule.get("any", [])
    return set().union(*map(fields, nested)) if nested else {rule["field"]}


def value_text(v):
    """A value as it is written in a scenario file or as a flag."""
    if isinstance(v, bool):
        return "true" if v else "false"
    if v is None:
        return "null"
    if isinstance(v, (list, tuple)):
        return ",".join(str(x) for x in v)
    return str(v)


def text(rule):
    """In words: `aero: analytic and jets in aero_effects`."""
    if "all" in rule:
        said, items = [], {}
        for p in parts(rule):
            if "includes" in p:                                # several effects of one list: say the list once
                items.setdefault(p["field"], []).append(p["includes"])
            else:
                said.append(f"({text(p)})" if "any" in p else text(p))
        return " and ".join(said + [f"{' and '.join(names)} in {f}" for f, names in items.items()])
    if "any" in rule:
        return " or ".join(text(r) for r in rule["any"])
    f = rule["field"]
    if "includes" in rule:
        return f"{rule['includes']} in {f}"
    if "eq" in rule:
        return f"{f}: {value_text(rule['eq'])}"
    if "neq" in rule:
        return f"{f} other than {value_text(rule['neq'])}"
    if "in" in rule:
        *most, last = map(value_text, rule["in"])
        return f"{f}: {', '.join(most)} or {last}"
    return f"{f} set"
