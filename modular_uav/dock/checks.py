"""Self-checks of a dock run: every phase reached, and each did what it should.

log: what mission.run recorded per phase. Thresholds are the check_* fields.
"""


def evaluate(cfg, log, n, failing, rest_z):
    """Ordered {description: passed}. failing: the fail mask (None without a failure segment)."""
    c = cfg
    checks = {
        f"all {n} modules snapped within snap_gap ({100 * c.snap_gap:g} cm)": "snap" in log,
        f"assembly hovers (< {c.check_hover_cm:g} cm) and stays rigid (< {c.check_slot_cm:g} cm slot error)":
            "hover" in log and log["hover"]["held"],
    }
    if "stopped" in log:                                     # only then: log["stopped"]["reason"] says why
        checks["flew to the end without being stopped"] = False
    if failing is not None:
        if failing.any() and c.outage < 1:
            # The cause is checked, not how the assembly takes it: a large one hardly moves when a few modules fail.
            # Nearer to the set share than to full thrust, because real motors need time to get there.
            checks["the failure happened (its modules gave less thrust than was asked of them)"] = \
                "failure" in log and log["failure"]["kept"] < (1 + c.outage) / 2
        checks["recovered to a stable hover without touching the ground"] = \
            "recover" in log and log["recover"]["z_min"] > rest_z + c.check_recover_margin
        checks[f"final hover holds (< {c.check_final_cm:g} cm)"] = \
            "final" in log and log["final"]["held"]
    if c.circle:
        checks[f"circle flown (worst tracking error < {c.check_circle_cm:g} cm)"] = \
            "circle" in log and log["circle"]["err_cm"] < c.check_circle_cm
    if c.waypoints:
        checks[f"path flown (worst tracking error < {c.check_path_cm:g} cm)"] = \
            "path" in log and log["path"]["err_cm"] < c.check_path_cm
    checks["landed upright and at rest"] = (
        "land" in log and log["land"]["z"] < rest_z + c.check_land_cm / 100
        and log["land"]["tilt"] < c.check_land_tilt_deg and log["land"]["speed"] < c.check_land_speed)
    return checks


def report(checks):
    """Print PASS/FAIL lines; exit code 0 if all passed."""
    print()
    for name, ok in checks.items():
        print(f"  [{'PASS' if ok else 'FAIL'}] {name}")
    return 0 if all(checks.values()) else 1
