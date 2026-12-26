"""Cage model, layouts and downwash: pure functions, no simulator."""
from types import SimpleNamespace

import numpy as np
import pytest

from modular_uav.batch.stiff import push_below
from modular_uav.config import load
from modular_uav.dock import layouts
from modular_uav.models import cage, module


def cfg(*argv):
    return load(list(argv))


def test_tetra_cage_inertia_closed_form():
    """A regular tetrahedral rod frame (edge a, mass m) has I = 5 m a^2 / 36 on every axis."""
    c = cfg("--cage", "tetra", "--layout", "pyramid")
    np.testing.assert_allclose(cage.rods_inertia(cage.edges(c), 0.003), 5 * 0.003 * c.tetra_edge ** 2 / 36 * np.eye(3),
                               atol=1e-12)


@pytest.mark.parametrize("name, rods, struts", [("box", 8 * 0.12 + 4 * 0.05, 4 * (np.hypot(0.12 / 2 ** 0.5, 0.025) - 0.015)),
                                                ("tetra", 6 * 0.31, 3 * (0.31 * 0.375 ** 0.5 - 0.015))])
def test_a_module_weighs_its_parts(name, rods, struts):
    """rods, struts: m in all. Printed PLA 2 mm thick, carbon rod 2 mm thick, and the drone's 27 g."""
    t = module.types(cfg("--cage", name, "--layout", "pyramid" if name == "tetra" else "square"), [0])[0]
    area = np.pi * 0.001 ** 2
    assert t.strut_mass == pytest.approx(1500 * area * struts)
    assert t.cage_mass == pytest.approx(1240 * area * rods + t.strut_mass) and t.mass == pytest.approx(0.027 + t.cage_mass)
    J = np.diag([1.4e-5, 1.4e-5, 2.17e-5])                      # the drone, plus every rod cut into 1000 points
    for ends, density in ((t.rods, 1240), (t.struts, 1500)):
        for a, b in ends:
            r = a + (b - a) * ((np.arange(1000) + 0.5) / 1000)[:, None]
            m = density * area * np.linalg.norm(b - a) / 1000
            J += m * (np.sum(r ** 2) * np.eye(3) - r.T @ r)
    np.testing.assert_allclose(t.J, J, rtol=1e-4, atol=1e-10)


def test_a_heavier_cage_does_not_get_stronger_motors():
    light, heavy = (module.types(cfg("--cage_mass", m), [0])[0] for m in ("0.003", "0.02"))
    assert (light.mass, heavy.mass) == (pytest.approx(0.030), pytest.approx(0.047))
    a, b = module.coefficients(light), module.coefficients(heavy)
    assert a.MAX_RPM == b.MAX_RPM and 4 * a.KF * a.MAX_RPM ** 2 == pytest.approx(2.25 * 0.027 * 9.81)


def test_dodeca_cage():
    """Regular dodecahedron (Garanger 2026): 20 vertices, 30 rods, a vertex straight up (rotor axis),
    isotropic inertia, and every lattice neighbour shares exactly two vertices."""
    c = cfg("--cage", "dodeca", "--layout", "rows")
    v, rods = cage.vertices(c), cage.edges(c)
    assert (len(v), len(rods)) == (20, 30)
    np.testing.assert_allclose(v[np.argmax(v[:, 2])], [0, 0, np.linalg.norm(v[0])], atol=1e-12)
    J = cage.rods_inertia(rods, 0.003)
    np.testing.assert_allclose(J, J[0, 0] * np.eye(3), atol=1e-12)
    for d in cage.lattice(c):
        assert np.isclose(np.linalg.norm(v[:, None] + d - v[None], axis=2), 0).sum() == 2


def test_clearance():
    assert cage.check_clearance(cfg()) is None
    for name, layout in (("tetra", "pyramid"), ("triangle", "triangle"), ("hex", "rows"), ("dodeca", "rows")):
        assert cage.check_clearance(cfg("--cage", name, "--layout", layout)) is None
    assert "bigger" in cage.check_clearance(cfg("--cage", "dodeca", "--layout", "rows", "--dodeca_edge", "0.05"))
    assert "bigger" in cage.check_clearance(cfg("--box_size", "0.1", "0.1", "0.05"))
    assert "bigger" in cage.check_clearance(cfg("--cage", "tetra", "--layout", "pyramid", "--tetra_edge", "0.25"))


@pytest.mark.parametrize("argv, n, pairs", [
    (("--layout", "rows", "--rows", "2"), 2, 1), ((), 9, 12), (("--layout", "rhombus"), 9, 16),
    (("--layout", "rows", "--rows", "3,2,2,3"), 10, 16),        # brick, face, brick
    (("--layout", "square", "--fill", "frame"), 8, 8),
    (("--layout", "square", "--fill", "frame", "--fractal", "2"), 64, 88),     # Sierpinski carpet
    (("--layout", "triangle", "--size", "2", "--fractal", "3"), 27, 39),        # brick Sierpinski triangle
    (("--cage", "tetra", "--layout", "pyramid", "--size", "2"), 4, 6),
    (("--cage", "tetra", "--layout", "pyramid", "--size", "3"), 10, 24),
    (("--cage", "tetra", "--layout", "pyramid", "--size", "4"), 20, 60),
    (("--cage", "tetra", "--layout", "pyramid", "--size", "5"), 35, 120),
    (("--cage", "tetra", "--layout", "pyramid", "--size", "2", "--fractal", "2"), 16, 30),
    (("--cage", "tetra", "--layout", "pyramid", "--size", "5", "--fill", "hollow"), 34, 108),   # one interior module dropped
    (("--cage", "tetra", "--layout", "pyramid", "--size", "4", "--fill", "frame"), 16, 30),
    (("--cage", "triangle", "--layout", "triangle", "--size", "3"), 6, 9),
    (("--cage", "triangle", "--triangle_connect", "face", "--layout", "triangle", "--size", "3"), 9, 9),
    (("--cage", "triangle", "--triangle_connect", "face", "--layout", "hexagon", "--size", "1"), 6, 6),
    (("--cage", "triangle", "--triangle_connect", "face", "--layout", "hexagon", "--size", "2"), 24, 30),
    (("--cage", "hex", "--layout", "rows", "--rows", "2"), 2, 1),
    (("--cage", "hex", "--layout", "hexagon", "--size", "2"), 7, 12),
    (("--cage", "hex", "--layout", "triangle", "--size", "2", "--fractal", "2"), 9, 12),
    (("--cage", "hex", "--layout", "hexagon", "--size", "2", "--fill", "frame", "--fractal", "2"), 36, 42),
    (("--cage", "dodeca", "--layout", "rhombus", "--size", "2"), 4, 5),
    (("--cage", "dodeca", "--layout", "hexagon", "--size", "2", "--fill", "frame"), 6, 6),
    (("--cage", "dodeca", "--layout", "pyramid", "--size", "3"), 10, 24),
    (("--cage", "dodeca", "--layout", "pyramid", "--size", "2", "--fractal", "3"), 64, 126)])
def test_layout_sizes(argv, n, pairs):
    p, pr, _, _ = layouts.build(cfg(*argv))
    assert (len(p), len(pr)) == (n, pairs)
    np.testing.assert_allclose(p.mean(0)[:2], 0, atol=1e-12)


def test_face_triangles_alternate_and_tilts_are_fully_actuated():
    p, _, Q, _ = layouts.build(cfg("--cage", "triangle", "--triangle_connect", "face", "--layout", "hexagon", "--size", "1"))
    assert np.isclose(Q[:, 0, 0], -1).tolist() == [False, True, False, True, False, True]   # up, down, up / down, up, down
    p, _, Q, _ = layouts.build(cfg("--cage", "dodeca", "--layout", "hexagon", "--size", "2", "--fill", "frame", "--tilt", "alternate"))
    np.testing.assert_allclose(np.degrees(np.arccos(Q[:, 2, 2])), 41.81, atol=0.01)
    a = Q[:, :, 2]                                                       # one thrust axis per module
    B6 = np.vstack([a.T, np.cross(p, a).T])
    assert np.linalg.matrix_rank(B6) == 6                                # 6-DOF
    np.testing.assert_allclose(a.sum(0)[:2], 0, atol=1e-12)             # no net side force at equal thrust


def test_disconnected_layout_exits():
    with pytest.raises(SystemExit):
        layouts.build(cfg("--cage", "triangle", "--triangle_connect", "face", "--layout", "triangle", "--fill", "frame"))


def test_grid_numbering_and_edge_mask():
    p, _, _, _ = layouts.build(cfg())
    np.testing.assert_allclose(p[:3, :2], [[-0.12, 0.12], [0, 0.12], [0.12, 0.12]])   # +y row first, -x to +x
    assert layouts.failure_selection("edge", p).astype(int).tolist() == [1, 0, 0, 1, 0, 0, 1, 0, 0]
    assert layouts.failure_selection([1], p).sum() == 1


ENV = SimpleNamespace(DW_COEFF_1=2267.18, DW_COEFF_2=0.16, DW_COEFF_3=-0.11, PROP_RADIUS=2.31348e-2, DW_MIN_WIDTH=0.0397, scale=1.0)


def test_downwash_upstream_is_the_published_formula():
    c = cfg("--aero", "upstream")
    dz, dxy = 0.3, 0.05
    a = ENV.DW_COEFF_1 * (ENV.PROP_RADIUS / (4 * dz)) ** 2
    b = ENV.DW_COEFF_2 * dz + ENV.DW_COEFF_3
    assert push_below(c, ENV, 0.3, [dz], dxy)[0] == pytest.approx(a * np.exp(-0.5 * (dxy / b) ** 2))
    assert push_below(c, ENV, 0.3, [-0.1, 0.0]).tolist() == [0, 0] and push_below(c, ENV, 0.3, [0.1], 11)[0] == 0


def test_downwash_regularised_bounds():
    c, T = cfg("--aero", "regularised"), 0.294
    F = push_below(c, ENV, T, [1e-9, 1e-3, 0.02, 0.05, 0.2, 1.0])
    assert np.all(np.isfinite(F)) and F.max() <= T + 1e-12                      # capped at the upper thrust
    assert F[0] < 1e-6                                                          # ramps to 0 at the rotor plane
    assert push_below(c, ENV, T, [0.03], 0.12)[0] < 0.01 * T                    # neighbour slightly higher, one slot away
    assert push_below(c, ENV, T, [0.2], lower=0.5)[0] == pytest.approx(0.25 * F[4])        # half the size catches a quarter of the jet
    off = cfg("--aero", "regularised", "--dw_thrust_cap", "false", "--dw_dz_ramp", "0", "--dw_min_width", "0")
    assert push_below(off, ENV, T, [0.02])[0] == pytest.approx(push_below(cfg("--aero", "upstream"), ENV, T, [0.02])[0])


@pytest.mark.parametrize("name", __import__("modular_uav.dock.tilings", fromlist=["NAMES"]).NAMES)
def test_tilings_have_their_vertex_configuration(name):
    """Every vertex near the origin is surrounded by exactly the polygons the name lists."""
    from modular_uav.dock import tilings
    want = sorted(int(x) for x in name.split("."))
    confs = tilings.vertex_configurations(name)
    assert confs and all(c == want for c in confs)
    assert all(sum(180 * (n - 2) / n for n in c) == pytest.approx(360) for c in confs)


def test_tiling_layout_and_froude_scaled_types():
    c = cfg("--cage", "tiling", "--layout", "rings", "--size", "2", "--drone_scale", "fit")
    lay = layouts.build(c)
    T = module.types(c, lay.kinds)
    assert sorted(T) == [3, 4, 6] and len(lay.p) == 19 and len(lay.pairs) == 24
    assert module.check(c, T) is None
    k = {n: t.scale for n, t in T.items()}
    assert k[3] < k[4] < k[6]                                    # bigger tiles carry bigger drones
    tri, hexa = T[3], T[6]
    drone = lambda t: t.mass - t.cage_mass
    assert drone(hexa) / drone(tri) == pytest.approx((hexa.scale / tri.scale) ** 3)   # Froude: mass x k^3


def test_undocked_contact_pairs():
    """Docked neighbours and corner-touching boxes never collide; boxes two slots apart do."""
    from modular_uav.dock import contact
    c = cfg()                                                   # 3 x 3 box grid
    lay = layouts.build(c)
    T = [module.types(c, [0])[0]] * len(lay.p)
    off = set(contact.touching(lay.p, lay.Q, T))
    assert set(lay.pairs) <= off                                # 12 face neighbours
    assert (0, 4) in off and (0, 2) not in off and len(off) == 12 + 8   # + 8 diagonal corner pairs


def test_capacity_allocation_shares_hover_by_capacity():
    """Two rotors of different strength under the CoM-balanced hover: each runs at the same fraction."""
    from modular_uav.control.geometric import Controller
    c = cfg()
    f_max = np.array([1.0, 1.0, 1.0, 1.0, 4.0, 4.0, 4.0, 4.0])
    xy = np.array([[-1.2, .1], [-1.2, -.1], [-1, -.1], [-1, .1], [.3, .1], [.3, -.1], [.1, -.1], [.1, .1]])
    xy[:, 0] -= (f_max @ xy[:, 0]) / f_max.sum()                 # CoM where capacity-weighted thrust balances
    ctrl = Controller(c, xy, np.tile([-1, 1, -1, 1], 2) * 0.01, 1.0, np.eye(3) * 0.01, f_max, 2.5, 0.01)
    assert not ctrl.law["priority"][0]
    t = ctrl(np.zeros(3), np.zeros(3), np.eye(3), np.zeros(3), np.zeros(3), 0.0)[0]
    np.testing.assert_allclose(t / f_max, (t / f_max)[0], rtol=1e-6)
    assert t.sum() == pytest.approx(9.81)


@pytest.mark.parametrize("tiling", ["3.4.6.4", "4.4.4.4", "3.3.3.3.3.3", "6.6.6", "4.6.12", "3.12.12"])
@pytest.mark.parametrize("fill", ["hollow", "frame"])
def test_tiling_shell_stays_docked(tiling, fill):
    """fill hollow/frame on a tiling keeps a connected outline (the hull test kept corner-touching tiles)."""
    solid, *_ = layouts.build(cfg("--cage", "tiling", "--layout", "rings", "--tiling", tiling, "--size", "3"))
    p, pairs, _, _ = layouts.build(cfg("--cage", "tiling", "--layout", "rings", "--tiling", tiling, "--size", "3", "--fill", fill))
    assert 2 <= len(p) < len(solid) and len(pairs) >= len(p) - 1      # build() exits if not connected
