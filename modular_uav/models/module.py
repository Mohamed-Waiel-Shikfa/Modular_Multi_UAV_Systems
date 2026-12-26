"""Module types: one cage around one drone, scaled by Froude similarity. Level: L0 rigid frame.

A layout can mix module types (tilings mix triangles, squares, hexagons, ...; several scenarios
in one simulation mix cages). Each type is a cage (rods in the body frame) and the drone (models/drone.py) scaled by k:

    lengths (arm L, propeller radius, mesh, rotor positions)   x k
    mass x k^3, inertia x k^5, kf x k^4, km x k^5, drag coefficient x k^3,
    downwash DW_COEFF_1 x k^3, DW_COEFF_3 x k, ground-effect clip height x k,
    MAX_RPM = sqrt(T_max / kf) x k^-1/2, T_max the most the drone asks of a motor, whatever its cage weighs

so the drone's thrust-to-weight, the ground-effect and downwash shapes and the docking manoeuvre are
dynamically similar at any size (time scales as sqrt(k)). k = 1 is the drone itself, and every
coefficient is then the one in its file. drone_scale: fit picks, for each type, the largest k
that still clears its cage by cage_clearance.

The cage does not scale with the drone, its mount does: struts from a plate under the drone to vertices of the cage.
Rods and struts weigh what their volume weighs in their materials (models/materials.py), and every gram takes
from the thrust the drone has to spare.

Body frame: x forward, z up, origin at the CoM. Units: m, kg, s.
"""
from dataclasses import dataclass
from functools import cached_property
from types import SimpleNamespace

import numpy as np

from modular_uav.models import cage
from modular_uav.models.drone import G, constants

# exponent of k for each coefficient that depends on size
FROUDE = dict(MAX_THRUST=3, KF=4, KM=5, L=1, PROP_RADIUS=1, DRAG_COEFF=3, GND_EFF_H_CLIP=1, DW_COEFF_1=3, DW_COEFF_3=1,
              DW_MIN_WIDTH=1)
# default cage colours, one per module type (RGBA); cage_color overrides them all
PALETTE = [(0.96, 0.62, 0.16, 1), (0.16, 0.66, 0.72, 1), (0.86, 0.33, 0.52, 1), (0.52, 0.74, 0.22, 1),
           (0.36, 0.50, 0.92, 1), (0.70, 0.70, 0.74, 1)]


@dataclass
class ModuleType:
    name: str            # e.g. "box", "hex", "6-gon"
    vertices: np.ndarray  # cage vertices, body frame, m
    rods: list           # cage rods [(a, b)], body frame, m
    cage_mass: float     # kg, rods and struts
    scale: float         # k, drone length scale (1 = the drone itself)
    color: tuple         # cage RGBA
    rod_radius: float    # m
    drone: SimpleNamespace   # models/drone.constants, at scale 1
    struts: list = ()    # [(centre plate, cage vertex)], body frame, m: what holds the drone in its cage
    strut_radius: float = 0.0     # m
    strut_mass: float = 0.0       # kg, the struts' part of cage_mass
    rod_inside: float = 0.0       # m, radius of the hole in a rod, 0: solid
    strut_inside: float = 0.0     # m

    @property
    def drone_mass(self):
        return self.drone.mass * self.scale ** 3

    @property
    def mass(self):
        return self.drone_mass + (self.cage_mass if self.rods else 0)

    @cached_property
    def J(self):
        """Inertia about the CoM, kg m^2 (3, 3)."""
        J = self.drone.J * self.scale ** 5 + cage.rods_inertia(self.rods, self.cage_mass - self.strut_mass) \
            + cage.rods_inertia(self.struts, self.strut_mass)
        assert np.allclose(J, np.diag(np.diag(J)), atol=1e-12)   # symmetric cage, no products of inertia
        return J

    @property
    def mesh_scale(self):
        """Size of the drone's picture against the meshes in assets/cf2."""
        return self.drone.MESH_SCALE * self.scale

    @property
    def bottom(self):
        """m, lowest point below the CoM (the CoM height when resting on the ground)."""
        if not self.rods:
            return -cage.CF2_MESH_BOX[0, 2] * self.mesh_scale
        return -self.vertices[:, 2].min()

    @property
    def radius(self):
        """m, horizontal radius of the cage (or the drone mesh) about the CoM."""
        pts = self.vertices if self.rods else cage.mesh_vertices() * self.mesh_scale
        return float(np.linalg.norm(pts[:, :2], axis=1).max())


def coefficients(t):
    """Everything a load or a controller needs to know about one module of type t: M kg, J kg m^2, G m/s^2, scale k, KF N/RPM^2, KM N m/RPM^2, MAX_THRUST N per rotor, MAX_RPM,
    L and PROP_RADIUS m, ROTORS (4, 2) m, and the fitted air model's GND_EFF_*, DRAG_COEFF, DW_COEFF_*."""
    c = {a: getattr(t.drone, a) for a in ("MAX_THRUST", "KF", "KM", "L", "PROP_RADIUS", "GND_EFF_COEFF", "DRAG_COEFF",
                                          "DW_COEFF_1", "DW_COEFF_2", "DW_COEFF_3", "DW_MIN_WIDTH")}
    c["GND_EFF_H_CLIP"] = 0.25 * c["PROP_RADIUS"] * np.sqrt(15 * c["GND_EFF_COEFF"] / 4)
    c.update({a: c[a] * t.scale ** e for a, e in FROUDE.items()})
    max_rpm = np.sqrt(c["MAX_THRUST"] / c["KF"])
    return SimpleNamespace(M=t.mass, J=t.J, G=G, scale=t.scale, MAX_RPM=max_rpm,
                           ROTORS=t.drone.ROTORS * t.scale, **c)


def margin(vertices, mesh_scale):
    """m, clearance of the drone's picture inside the convex cage (negative: it sticks out)."""
    return cage.hull_margin(vertices, cage.mesh_vertices() * mesh_scale)


def fit_scale(vertices_of_k, clearance, mesh_scale):
    """Largest k (to 0.01) whose drone clears the cage vertices_of_k(k) by clearance."""
    lo, hi = 0.1, 20.0
    for _ in range(40):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if margin(vertices_of_k(mid), mesh_scale * mid) >= clearance else (lo, mid)
    return np.floor(lo * 100) / 100


def drone_scale(cfg, vertices_of_k):
    if cfg.drone_scale == "fit":
        return fit_scale(vertices_of_k, cfg.cage_clearance, constants(cfg).MESH_SCALE)
    return float(cfg.drone_scale)


def volume(rods, radius, inside=0.0):
    """m^3, of round rods [(a, b)] with a hole of radius `inside`."""
    return np.pi * (radius ** 2 - inside ** 2) * sum(np.linalg.norm(b - a) for a, b in rods)


def struts(cfg, vertices, k):
    """The struts that hold a drone of scale k in its cage."""
    if any(i >= len(vertices) for i in cfg.strut_corners):
        raise ValueError(f"strut_corners: this cage has {len(vertices)} vertices")
    return cage.struts(vertices, cfg.strut_plate_radius * k, cfg.strut_corners)


def types(cfg, kinds):
    """One ModuleType per kind in kinds (layout.kinds): cfg's own cage (kind 0), or the n-gon prism
    of a tiling (kind n)."""
    out, drone = {}, constants(cfg)
    for n, kind in enumerate(sorted(set(kinds))):
        color = tuple(cfg.cage_color) if cfg.cage_color else PALETTE[n % len(PALETTE)]
        if cfg.cage == "tiling":
            # prism grows with its drone (height prism_height x k), so a big drone still fits inside
            verts = lambda k, n=kind: cage.prism_vertices(cage.polygon(n, cfg.tile_edge / (2 * np.sin(np.pi / n)),
                                                                       np.pi / 2), cfg.prism_height * max(k, 1))
            k = drone_scale(cfg, verts)
            v = verts(k)
            name, rods, given = f"{kind}-gon", cage.prism_edges(v), None
        else:
            v = cage.vertices(cfg) if cfg.cage != "none" else np.zeros((0, 3))
            k = drone_scale(cfg, lambda k: v) if cfg.cage != "none" else float(cfg.drone_scale.replace("fit", "1"))
            name, rods, given = cfg.cage, cage.edges(cfg), cfg.cage_mass
        mounts = struts(cfg, v, k) if rods else ()
        inside = [0.0, 0.0] if cfg.rod_wall is None else [max(cfg.cage_rod_radius - cfg.rod_wall, 0.0), max(cfg.strut_radius - cfg.rod_wall, 0.0) * k]
        weight = np.array([cfg.cage_density * volume(rods, cfg.cage_rod_radius, inside[0]),
                           cfg.strut_density * volume(mounts, cfg.strut_radius * k, inside[1])])
        if rods and given is not None:
            weight *= given / weight.sum()
        out[kind] = ModuleType(name, v, rods, weight.sum(), k, color, cfg.cage_rod_radius, drone, mounts,
                               cfg.strut_radius * k, weight[1], *inside)
    return out


def check(cfg, mtypes):
    """Error message if a module type's drone sticks out of its cage by less than cage_clearance."""
    for t in mtypes.values():
        if not t.rods:
            continue
        m = margin(t.vertices, t.mesh_scale)
        if m < cfg.cage_clearance - 1e-9:
            return (f"{t.name} cage clears its drone (scale {t.scale:g}) by {1000 * m:.1f} mm, less than "
                    f"cage_clearance = {1000 * cfg.cage_clearance:.1f} mm: make the cage bigger or the drone smaller")
    return None


def describe(mtypes, counts=None):
    """One line per type: name, count, scale, mass, and how much it could lift at full thrust."""
    lines = []
    for kind, t in mtypes.items():
        number, c = f"{counts[kind]} x " if counts is not None else "", coefficients(t)
        lines.append(f"  {number}{t.name}: drone scale {t.scale:g}, module mass {1000 * t.mass:.0f} g (cage "
                     f"{1000 * (t.mass - t.drone_mass):.1f} g), full thrust {4 * c.MAX_THRUST / (t.mass * G):.2f} "
                     f"times its weight, cage radius {100 * t.radius:.1f} cm")
    return "\n".join(lines)
