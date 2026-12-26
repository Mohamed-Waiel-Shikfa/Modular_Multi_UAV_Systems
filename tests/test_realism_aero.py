"""Analytic aerodynamics (aero: analytic): jets, ground, drag, wind, on a test stand (evidence/benches.py).

Targets are published Crazyflie measurements (docs/dev/realism/aero.md):
  Kiran, Ayanian and Breuer 2025 (arXiv 2507.09463): stacked pair, lateral decay, fluctuation ratio;
  Carter, Bouchard and Quinn 2021 (AIAA J. 59(4)): ground effect; RotorPy (Folk 2023): rotor drag.
"""
import os
import time

import numpy as np
import pytest

from modular_uav.config.loader import load
from modular_uav.evidence import benches
from modular_uav.evidence.benches import Stand
from modular_uav.models.drone import G

CALM = ["--wind", "off", "--aero_effects", "-turbulence"]


def cfg_of(*extra, cage="none"):
    return load(["--task", "hover", "--cage", cage, *extra])


def stand(pos, *extra, cage="none", **state):
    """Modules at fixed rotor speeds in the analytic air."""
    c = cfg_of("--actuators", "ideal", "--sensing", "truth", "--structure", "rigid", *extra, cage=cage)
    return Stand(c, pos, **state)


# ---------------------------------------------------------------- exactness and switches
def test_zero_inflow_is_exactly_kf_omega2():
    s = stand([[0, 0, 5.0]], "--wind", "off")
    s.run(1 / s.freq)
    assert np.array_equal(s.result.thrust, s.result.still_thrust)


def test_no_air_is_thrust_only():
    s = stand([[0, 0, 1.0], [0, 0, 0.87]], "--aero", "none", vel=[[1, 0, 0], [0, 0, 0]])
    s.run(0.1)
    r = s.result
    assert np.array_equal(r.thrust, r.still_thrust) and not r.body_air.any() and not r.rotor_drag.any()
    assert np.allclose(r.wrench[:, :3], [0, 0, s.vehicle.mass[0] * G]) and np.allclose(r.wrench[:, 3:], 0, atol=1e-15)


def test_analytic_effect_list_defaults():
    from modular_uav.config.fields import EFFECTS
    from modular_uav.config.resolve import effects
    cfg = cfg_of()
    assert cfg.aero == "analytic" and effects(cfg, "aero_effects") == set(EFFECTS["aero_effects"])


# ---------------------------------------------------------------- Kiran 2025 stacked pair
@pytest.fixture(scope="module")
def stacked():
    return benches.bench_stacked_pair(cfg_of("--wind", "off"))


def test_stacked_pair_lower_near(stacked):
    """Lower module at dz = 13 cm (dz/l = 4) keeps 65% +/- 7% of hover thrust (Kiran 2025)."""
    assert abs(stacked["value"] - 0.65) <= 0.07, stacked["value"]
    # aero_blade_slope is identified on this value; if it moves, identify it again (docs/dev/realism/aero.md)
    assert abs(stacked["value"] - 0.645) <= 0.005, stacked["value"]


@pytest.mark.xfail(strict=True, reason=(
    "measured 0.94 at 62 cm: with b identified from the 13 cm point, Kiran's merged-jet law (fitted to PIV up to z/l ~ 12, "
    "extrapolated to 19) still gives ~0.85 m/s inflow at the lower rotors plus ~0.7% W of drag on the frame (area "
    "*unverified*); the analytic model over-predicts the far loss by ~0.5 points"))
def test_stacked_pair_lower_far(stacked):
    """Beyond dz/l = 19 (62 cm) the lower module keeps 95-98% (Kiran 2025)."""
    s = stacked["series"]
    far = np.array(s["lower"])[np.array(s["dz"]) >= 0.62]
    assert len(far) and np.all((far >= 0.95) & (far <= 0.985)), far


@pytest.mark.xfail(strict=True, reason=(
    "measured 0.9998: the analytic model has no mechanism by which the lower module lowers the upper one's thrust "
    "(the lower rotors' upstream induced velocity at 5.6 R above is ~1.5% of v_i and is not modelled); Kiran 2025 "
    "measured 0.90. Needs the vortex level (M3) or a fitted interaction term"))
def test_stacked_pair_upper_near(stacked):
    """Upper module at dz = 13 cm keeps 90% +/- 5% (Kiran 2025)."""
    s = stacked["series"]
    up = float(np.interp(0.13, s["dz"], s["upper"]))
    assert abs(up - 0.90) <= 0.05, up


def test_lateral_offset_decay():
    """The effect on the lower module is under 5% beyond dx/l = 3.7 (Kiran 2025)."""
    r = benches.bench_offset_decay(cfg_of("--wind", "off"))
    assert r["value"] > 0.95, r


def test_fluctuation_ratio():
    """Lower vs upper force fluctuation (std) at dz/l = 4. Kiran 2025 Figs. 5b and 6b colour bars: lower peak
    2.1e-2 W, upper peak 1.3e-3 W, a ratio of about 16 (the text says 'about two orders of magnitude'); the
    scorecard band is a factor of 2 either side (8-32), the precision of a value read from a colour bar."""
    r = benches.bench_fluctuation_ratio(cfg_of())
    assert 8 <= r["value"] <= 32, r


def test_bench_ignores_cage():
    """Kiran's drones were bare Crazyflies: the benches fly the bare module whatever cage the config names."""
    a, b = (benches.bench_far_pair(cfg_of(cage=x)) for x in ("box", "none"))
    assert a["value"] == b["value"]


def test_transport_delay():
    """A step in source thrust reaches a receiver 30 cm below after 84 ms +/- 25% (derived from the jet law). For modules four
    times the size everything takes twice as long, and without the delay it is there at once."""
    t = benches.transport_delay(cfg_of(*CALM), 0.30)
    assert abs(t - 0.084) <= 0.25 * 0.084, t
    big = cfg_of(*CALM)
    big.drone_scale = "4"                         # task: hover refuses k != 1; the bench needs no PID
    assert abs(benches.transport_delay(big, 1.20) / t - 2.0) < 0.05
    assert benches.transport_delay(cfg_of("--wind", "off", "--aero_effects", "-turbulence", "-jet_delay"), 0.30) <= 2 / 960


# ---------------------------------------------------------------- ground, ceiling, drag
def test_ground_effect_curve():
    """+20% +/- 4% at the lowest z/r of Carter 2021 (z/r = 1), < 1% above z/r = 8, monotone."""
    s = benches.bench_ground_effect(cfg_of())["series"]
    zr, gain = np.array(s["z_over_r"]), np.array(s["gain"])
    assert abs(np.interp(1.0, zr, gain) - 0.20) <= 0.04 and np.all(gain[zr >= 8] < 0.01) and np.all(np.diff(gain) <= 1e-12)


def test_ceiling_only_when_set():
    free = stand([[0, 0, 1.0]], "--wind", "off", "--aero_effects", "-ground")
    near = stand([[0, 0, 1.0]], "--wind", "off", "--aero_effects", "-ground",
                 "--ceiling_z", str(1.0 + 0.2 * free.vehicle.prop_radius[0]))          # z/r = 0.2: Carter 2021 measured up to +60% this close
    for s in (free, near):
        s.run(1 / s.freq)
    assert np.array_equal(free.result.thrust, free.result.still_thrust)
    assert np.all(near.result.thrust > 1.2 * free.result.thrust) and np.all(near.result.thrust <= 1.6 * free.result.thrust + 1e-12)


def test_drag_deceleration():
    """Lateral deceleration of a bare module at 1 m/s matches the RotorPy rotor-drag model within 5%."""
    r = benches.bench_drag_decel(cfg_of())
    assert r["value"] < 0.05, r


# ---------------------------------------------------------------- jets in unusual places
def test_tilted_source_axis():
    """A source tilted 90 deg puts no downwash on a module directly below it, and does blow on a module along its
    (horizontal) axis."""
    tilt = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float)      # body z -> world -x
    for at, blown in (([0, 0, 0.87], False), ([-0.13, 0, 1.0], True)):
        s = stand([[0, 0, 1.0], at], *CALM, R=[tilt, np.eye(3)])
        s.run(0.2)
        u = s.velocity_at(s.result.rotor_pos[1])
        if blown:
            assert np.linalg.norm(u, axis=1).max() > 1.0 and u[:, 0].min() < -1.0
        else:
            assert abs(s.result.thrust[1].sum() / s.result.still_thrust[1].sum() - 1) < 1e-3 and np.abs(u).max() < 0.2


@pytest.mark.parametrize("cage", ["none", "tetra", "box"])
def test_motors_off_is_finite(cage):
    """Source and receiver without thrust: no jet, and no NaN or inf anywhere."""
    s = stand([[0, 0, 1.0], [0, 0, 0.8], [0.02, 0, 0.0]], cage=cage, vel=[[0, 0, -1.0], [0.3, 0, 0], [0, 0, 0]])
    for rpm in (np.zeros((3, 4)), s.hover * [[0], [1], [0]]):
        s.run(0.05, rpm)
        assert np.isfinite(s.result.wrench).all() and np.isfinite(s.velocity_at(s.result.rotor_pos.reshape(-1, 3))).all()


def test_partial_overlap_makes_torque():
    """A receiver half under a source's jet gets a rolling/pitching torque (CoM-only downwash cannot)."""
    s = stand([[0, 0, 1.0], [0.06, 0, 0.8]], *CALM, cage="box")
    s.run(0.3)
    # the jet hits the receiver's -x rotors: thrust lost there, so tau_y = 0.028 (T_minus - T_plus) < 0
    assert s.result.wrench[1, 4] < -1e-4, s.result.wrench[1]


def test_seeded_and_reproducible():
    runs = [stand([[0, 0, 1.0], [0, 0, 0.85]], "--seed", str(seed), cage="tetra").run(0.1, read=lambda s: s.result.thrust) for seed in (5, 5, 6)]
    assert np.array_equal(runs[0], runs[1]) and not np.array_equal(runs[0], runs[2])


def test_far_field_follows_kiran():
    """Below a hovering module the air speed on the axis follows the merged-jet law (Kiran 2025, Eq. 4)."""
    s = stand([[0, 0, 2.0]], *CALM)
    s.run(1.0)
    c, zeta = s.cfg, np.array([8.0, 12.0, 16.0])
    u = s.velocity_at(np.column_stack([np.zeros(3), np.zeros(3), 2.0 - zeta * c.jet_length]))
    Ui = np.sqrt(s.vehicle.mass[0] * G / (2 * c.air_density * np.pi * s.vehicle.prop_radius[0] ** 2 * 4))
    assert np.allclose(-u[:, 2], Ui * c.jet_bd / (zeta - c.jet_z0), rtol=0.05)


@pytest.mark.parametrize("cage", ["box", "tetra"])
def test_cage_blockage_is_small_and_downward(cage):
    """A module's own jets on its own cage rods: a small downward load (Sugihara 2025: about 6% for a housing)."""
    s = stand([[0, 0, 2.0]], *CALM, cage=cage)
    s.run(0.1)
    assert 0 <= -s.result.body_air[0, 2] / s.result.thrust.sum() < 0.10


def test_jet_gain_scales_stacked_pair_loss():
    """jet_gain 1 -> 0.5 -> 0: the lower module's thrust loss shrinks monotonically; gain 0 equals jets off."""
    low = lambda *extra: benches.stacked_sweep(cfg_of("--wind", "off", *extra), [0.13])[0][0]          # noqa: E731
    v1, v5, v0 = low(), low("--jet_gain", "0.5"), low("--jet_gain", "0")
    assert v1 < v5 < v0 <= 1.0 + 1e-9, (v1, v5, v0)
    assert abs(v0 - low("--aero_effects", "-jets", "-jet_delay")) < 1e-9


# ---------------------------------------------------------------- wind, also without the analytic air
@pytest.mark.parametrize("wind", ["ou", "dryden", "mean"])
def test_wind_pushes_with_every_air_model(wind):
    """The fitted models know the drag of still air only; what the wind adds comes on top."""
    push = {}
    for aero in ("analytic", "regularised"):
        s = stand([[0, 0, 2.0]], "--aero", aero, "--wind", wind, "--wind_mean", "2", "0", "0", cage="box")
        push[aero] = s.run(0.5, read=lambda s: s.result.wrench[0, 0]).mean()
    assert 0 < push["regularised"] < push["analytic"] < 0.2                             # N; only the analytic air has drag on the rotors


def test_the_air_is_a_number_while_rotors_run_down():
    """Their jets get so weak that the square of the speed is 0 in single precision, and a direction from it 0 / 0."""
    s, below = stand([[0, 0, 5.0]]), np.column_stack([np.zeros((9, 2)), np.linspace(4.5, 4.98, 9)])
    for rpm in 10.0 ** -np.arange(12):
        s.run(0.3, np.full((1, 4), rpm))
        assert np.isfinite(s.velocity_at(below)).all(), rpm


@pytest.mark.skipif("CI" in os.environ, reason="a speed limit for the development laptop, not for a shared runner")
@pytest.mark.timing
def test_64_module_cost():
    """One step of the whole physics for 64 modules with stiff cages in a 4x4x4 stack takes 3.3 ms on one core, and up to 9 ms
    beside other tests."""
    g = np.arange(4) * 0.15
    s = stand([[x, y, 1.0 + z] for x in g for y in g for z in g], cage="box")
    s.run(0.01)
    times = []
    for _ in range(30):
        t0 = time.perf_counter()
        s.step(s.hover)
        times.append(time.perf_counter() - t0)
    assert np.median(times) < 15e-3, np.median(times)
