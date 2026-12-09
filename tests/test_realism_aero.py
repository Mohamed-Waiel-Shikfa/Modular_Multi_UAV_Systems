"""Analytic aerodynamics (Task 5, aero: analytic): physics/aero.py, jet.py, wind.py.

Every test drives Aero.forces directly with synthetic kinematics (no simulator), so the suite is fast.
Targets are published Crazyflie measurements (docs/dev/realism/realism_aero.md):
  Kiran, Ayanian and Breuer 2025 (arXiv 2507.09463): stacked pair, lateral decay, fluctuation ratio;
  Carter, Bouchard and Quinn 2021 (AIAA J. 59(4)): ground effect; RotorPy (Folk 2023): rotor drag.
"""
import time

import numpy as np
import pytest

from modular_uav.config.loader import load
from modular_uav.physics import aero as A
from modular_uav.physics.realism import Kin


def cfg_of(*extra, cage="none"):
    return load(["--task", "hover", "--cage", cage, *extra])


def kin_of(pos, R=None, vel=None, w=None, t=0.0):
    pos = np.asarray(pos, float)
    n = len(pos)
    R = np.repeat(np.eye(3)[None], n, 0) if R is None else np.asarray(R, float)
    vel = np.zeros((n, 3)) if vel is None else np.asarray(vel, float)
    w = np.zeros((n, 3)) if w is None else np.asarray(w, float)
    return Kin(t, pos, vel, R, w, np.zeros((n, 3)))


def frames(v, kin):
    axes = np.einsum("nij,rj->nri", kin.R, np.array([0.0, 0.0, 1.0])[None].repeat(4, 0))
    arms = np.einsum("nij,nrj->nri", kin.R, v.rotor_body)
    return axes, kin.pos[:, None, :] + arms, arms


def hover_omega(v):
    return np.repeat(np.sqrt(v.mass * 9.81 / (4 * v.kf))[:, None], 4, axis=1)


# ---------------------------------------------------------------- exactness and switches

def test_zero_inflow_is_exactly_kf_omega2():
    cfg = cfg_of("--wind", "off")
    v = A.bench_vehicle(cfg, 1)
    aero = A.Aero(cfg, v, np.random.default_rng(0))
    kin = kin_of([[0, 0, 5.0]])
    axes, rp, _ = frames(v, kin)
    om = hover_omega(v)
    kf = np.repeat(v.kf[:, None], 4, 1)
    thrust, *_ = aero.forces(kin, om, kf, axes, rp, 1 / 960)
    assert np.array_equal(thrust, kf * om ** 2)


def test_ideal_fidelity_is_the_stub():
    cfg = cfg_of("--aero", "none")
    v = A.bench_vehicle(cfg, 2)
    aero = A.Aero(cfg, v, np.random.default_rng(0))
    kin = kin_of([[0, 0, 1.0], [0, 0, 0.87]], vel=[[1, 0, 0], [0, 0, 0]])
    axes, rp, _ = frames(v, kin)
    om = hover_omega(v)
    kf = np.repeat(v.kf[:, None], 4, 1)
    thrust, F_r, F_b, tau = aero.forces(kin, om, kf, axes, rp, 1 / 960)
    assert np.array_equal(thrust, kf * om ** 2)
    assert not F_r.any() and not F_b.any() and not tau.any()


def test_analytic_effect_list_defaults():
    from modular_uav.config.fields import EFFECTS
    from modular_uav.config.loader import effects

    cfg = cfg_of()
    assert cfg.aero == "analytic"
    assert effects(cfg, "aero_effects") == set(EFFECTS["aero_effects"])


# ---------------------------------------------------------------- Kiran 2025 stacked pair

@pytest.fixture(scope="module")
def stacked():
    return A.bench_stacked_pair(cfg_of())


def test_stacked_pair_lower_near(stacked):
    """Lower module at dz = 13 cm (dz/l = 4) keeps 65% +/- 7% of hover thrust (Kiran 2025)."""
    assert abs(stacked["value"] - 0.65) <= 0.07, stacked["value"]


@pytest.mark.xfail(strict=True, reason=(
    "measured 0.945 at 62 cm (0.958 at 0.8 m, 0.969 at 1 m): with b identified from the 13 cm point, Kiran's merged-jet "
    "law (fitted to PIV up to z/l ~ 12, extrapolated to 19) still gives ~0.85 m/s inflow at the lower rotors plus "
    "~0.7% W of drag on the frame (area *unverified*); the analytic model over-predicts the far loss by ~0.5 points"))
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
    r = A.bench_offset_decay(cfg_of())
    assert r["value"] > 0.95, r


def test_fluctuation_ratio():
    """Lower vs upper force fluctuation (std) at dz/l = 4. Kiran 2025 Figs. 5b and 6b colour bars: lower peak
    2.1e-2 W, upper peak 1.3e-3 W, a ratio of about 16 (the text says 'about two orders of magnitude'); the
    scorecard band is a factor of 2 either side (8-32), the precision of a value read from a colour bar."""
    r = A.bench_fluctuation_ratio(cfg_of())
    assert 8 <= r["value"] <= 32, r


def test_bench_ignores_cage():
    """Kiran's drones were bare Crazyflies: the benches fly the bare module whatever cage the config names."""
    a, b = A.bench_far_pair(cfg_of(cage="box")), A.bench_far_pair(cfg_of(cage="none"))
    assert a["value"] == b["value"]


def test_transport_delay():
    """A step in source thrust reaches a receiver 30 cm below after 84 ms +/- 25% (derived from the jet law)."""
    cfg = cfg_of("--wind", "off", "--aero_effects", "-turbulence")
    t = A.transport_delay(cfg, 0.30)
    assert abs(t - 0.084) <= 0.25 * 0.084, t


def test_jet_delay_off_is_instantaneous():
    cfg = cfg_of("--wind", "off", "--aero_effects", "-turbulence", "-jet_delay")
    assert A.transport_delay(cfg, 0.30) <= 2 / 960


# ---------------------------------------------------------------- ground, drag

def test_ground_effect_curve():
    """+20% +/- 4% at the lowest z/r of Carter 2021 (z/r = 1), < 1% above z/r = 8, monotone."""
    r = A.bench_ground_effect(cfg_of())
    s = r["series"]
    zr, gain = np.array(s["z_over_r"]), np.array(s["gain"])
    assert abs(np.interp(1.0, zr, gain) - 0.20) <= 0.04
    assert np.all(gain[zr >= 8] < 0.01)
    assert np.all(np.diff(gain) <= 1e-12)


def test_ceiling_only_when_set():
    cfg = cfg_of("--wind", "off", "--aero_effects", "-ground")
    v = A.bench_vehicle(cfg, 1)
    om = hover_omega(v)
    kf = np.repeat(v.kf[:, None], 4, 1)
    kin = kin_of([[0, 0, 1.0]])
    axes, rp, _ = frames(v, kin)
    free, *_ = A.Aero(cfg, v, np.random.default_rng(0)).forces(kin, om, kf, axes, rp, 1 / 960)
    cfg.ceiling_z = 1.0 + 0.2 * v.prop_radius[0]          # z/r = 0.2: Carter 2021 measured up to +60% this close
    near, *_ = A.Aero(cfg, v, np.random.default_rng(0)).forces(kin, om, kf, axes, rp, 1 / 960)
    assert np.array_equal(free, kf * om ** 2)
    assert np.all(near > 1.2 * free) and np.all(near <= 1.6 * free + 1e-12)


def test_drag_deceleration():
    """Lateral deceleration of a bare module at 1 m/s matches the RotorPy rotor-drag model within 5%."""
    r = A.bench_drag_decel(cfg_of())
    assert r["value"] < 0.05, r


# ---------------------------------------------------------------- review focus

def test_tilted_source_axis():
    """Review focus 2: a source tilted 90 deg puts no downwash on a module directly below it,
    and does blow on a module along its (horizontal) axis."""
    cfg = cfg_of("--wind", "off", "--aero_effects", "-turbulence")
    v = A.bench_vehicle(cfg, 2)
    om = hover_omega(v)
    kf = np.repeat(v.kf[:, None], 4, 1)
    tilt = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float)      # body z -> world -x
    for recv, expect in (([0, 0, 0.87], False), ([-0.13, 0, 1.0], True)):
        kin = kin_of([[0, 0, 1.0], recv], R=[tilt, np.eye(3)])
        axes, rp, _ = frames(v, kin)
        aero = A.Aero(cfg, v, np.random.default_rng(0))
        for _ in range(200):
            thrust, F_r, F_b, tau = aero.forces(kin, om, kf, axes, rp, 1 / 960)
        lower = thrust[1].sum() / (kf[1] * om[1] ** 2).sum()
        vel = aero.velocity_at(rp[1], 0.0)
        if expect:
            assert np.linalg.norm(vel, axis=1).max() > 1.0 and vel[:, 0].min() < -1.0
        else:
            assert abs(lower - 1) < 1e-3 and np.abs(vel).max() < 0.2


def test_zero_thrust_finite():
    """Review focus 3: motors off (source and receiver), U_i = 0, no NaN or inf anywhere."""
    for cage in ("none", "tetra", "box"):
        cfg = cfg_of(cage=cage)
        v = A.bench_vehicle(cfg, 3)
        aero = A.Aero(cfg, v, np.random.default_rng(1))
        kin = kin_of([[0, 0, 1.0], [0, 0, 0.8], [0.02, 0, 0.0]], vel=[[0, 0, -1.0], [0.3, 0, 0], [0, 0, 0]])
        axes, rp, _ = frames(v, kin)
        kf = np.repeat(v.kf[:, None], 4, 1)
        for om in (np.zeros((3, 4)), np.array([[0.0] * 4, hover_omega(v)[1], [0.0] * 4])):
            for _ in range(50):
                out = aero.forces(kin, om, kf, axes, rp, 1 / 960)
            assert all(np.all(np.isfinite(x)) for x in out)
            assert np.all(np.isfinite(aero.velocity_at(rp.reshape(-1, 3), 0.0)))


def test_partial_overlap_makes_torque():
    """A receiver half under a source's jet gets a rolling/pitching torque (CoM-only downwash cannot)."""
    cfg = cfg_of("--wind", "off", "--aero_effects", "-turbulence", cage="box")
    v = A.bench_vehicle(cfg, 2)
    om = hover_omega(v)
    kf = np.repeat(v.kf[:, None], 4, 1)
    kin = kin_of([[0, 0, 1.0], [0.06, 0, 0.8]])
    axes, rp, arms = frames(v, kin)
    aero = A.Aero(cfg, v, np.random.default_rng(0))
    for _ in range(300):
        thrust, F_r, F_b, tau_b = aero.forces(kin, om, kf, axes, rp, 1 / 960)
    F = thrust[..., None] * axes + F_r
    tau = np.cross(arms, F).sum(1) + tau_b
    # the jet hits the receiver's -x rotors: thrust lost there, so tau_y = 0.028 (T_minus - T_plus) < 0
    assert tau[1, 1] < -1e-4, tau[1]


def test_seeded_and_reproducible():
    cfg = cfg_of(cage="tetra")
    v = A.bench_vehicle(cfg, 2)
    om = hover_omega(v)
    kf = np.repeat(v.kf[:, None], 4, 1)
    kin = kin_of([[0, 0, 1.0], [0, 0, 0.85]])
    axes, rp, _ = frames(v, kin)
    runs = []
    for seed in (5, 5, 6):
        aero = A.Aero(cfg, v, np.random.default_rng(seed))
        runs.append(np.array([aero.forces(kin, om, kf, axes, rp, 1 / 960)[0] for _ in range(100)]))
    assert np.array_equal(runs[0], runs[1]) and not np.array_equal(runs[0], runs[2])


def test_velocity_at_far_field_follows_kiran():
    """Below a hovering module the air speed on the axis follows the merged-jet law (Kiran 2025, Eq. 4)."""
    cfg = cfg_of("--wind", "off", "--aero_effects", "-turbulence")
    v = A.bench_vehicle(cfg, 1)
    om = hover_omega(v)
    kf = np.repeat(v.kf[:, None], 4, 1)
    kin = kin_of([[0, 0, 2.0]])
    axes, rp, _ = frames(v, kin)
    aero = A.Aero(cfg, v, np.random.default_rng(0))
    for _ in range(960):
        aero.forces(kin, om, kf, axes, rp, 1 / 960)
    l = cfg.jet_length
    zeta = np.array([8.0, 12.0, 16.0])
    pts = np.column_stack([np.zeros(3), np.zeros(3), 2.0 - zeta * l])
    u = aero.velocity_at(pts, 1.0)
    Ui = np.sqrt(v.mass[0] * 9.81 / (2 * cfg.air_density * np.pi * v.prop_radius[0] ** 2 * 4))
    expect = Ui * cfg.jet_bd / (zeta - cfg.jet_z0)
    assert np.allclose(-u[:, 2], expect, rtol=0.05), (-u[:, 2], expect)


def test_cage_blockage_is_small_and_downward():
    """A module's own jets on its own cage rods: a small downward load (Sugihara 2025: about 6% for a housing)."""
    for cage in ("box", "tetra"):
        cfg = cfg_of("--wind", "off", "--aero_effects", "-turbulence", cage=cage)
        v = A.bench_vehicle(cfg, 1)
        om = hover_omega(v)
        kf = np.repeat(v.kf[:, None], 4, 1)
        kin = kin_of([[0, 0, 2.0]])
        axes, rp, _ = frames(v, kin)
        aero = A.Aero(cfg, v, np.random.default_rng(0))
        for _ in range(100):
            thrust, F_r, F_b, tau = aero.forces(kin, om, kf, axes, rp, 1 / 960)
        frac = -F_b[0, 2] / thrust.sum()
        assert 0 <= frac < 0.10, (cage, frac)


def test_froude_scaled_delay():
    """Times scale with sqrt(k) for a Froude-scaled module (lengths x k): delay at 30 cm x k."""
    t1 = A.transport_delay(cfg_of("--wind", "off", "--aero_effects", "-turbulence"), 0.30)
    c4 = cfg_of("--wind", "off", "--aero_effects", "-turbulence")
    c4.drone_scale = "4"                          # task: hover refuses k != 1; the bench needs no PID
    t4 = A.transport_delay(c4, 1.20)
    assert abs(t4 / t1 - 2.0) < 0.05, (t1, t4)


def test_64_module_cost():
    """Review focus 5: one forces() call for 64 caged modules in a 4x4x4 stack < 5 ms on one thread."""
    import numba
    cfg = cfg_of(cage="box")
    v = A.bench_vehicle(cfg, 64)
    g = np.arange(4) * 0.15
    pos = np.array([[x, y, 1.0 + z] for x in g for y in g for z in g])
    kin = kin_of(pos)
    axes, rp, _ = frames(v, kin)
    om = hover_omega(v)
    kf = np.repeat(v.kf[:, None], 4, 1)
    aero = A.Aero(cfg, v, np.random.default_rng(0))
    old = numba.get_num_threads()
    numba.set_num_threads(1)
    try:
        for _ in range(5):
            aero.forces(kin, om, kf, axes, rp, 1 / 960)
        ts = []
        for _ in range(30):
            t0 = time.perf_counter()
            aero.forces(kin, om, kf, axes, rp, 1 / 960)
            ts.append(time.perf_counter() - t0)
    finally:
        numba.set_num_threads(old)
    assert np.median(ts) < 5e-3, np.median(ts)


def test_jet_gain_scales_stacked_pair_loss():
    """jet_gain 1 -> 0.5 -> 0: the lower module's thrust loss shrinks monotonically; gain 0 equals jets off."""
    def low(*extra):
        return A.bench_stacked_pair(cfg_of(*extra))["value"]
    v1, v5, v0 = low(), low("--jet_gain", "0.5"), low("--jet_gain", "0")
    off = low("--aero_effects", "-jets", "-jet_delay")
    assert v1 < v5 < v0 <= 1.0 + 1e-9, (v1, v5, v0)
    assert abs(v0 - off) < 1e-9, (v0, off)
