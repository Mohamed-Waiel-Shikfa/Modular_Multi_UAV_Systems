"""One cage as a small beam frame, and its vibration modes. Level: L1 (small strains, SI units).

The drone sits on a rigid plate at the centre of its cage. Struts run from the plate to cage vertices, as in the
Dodecacopter, where carbon tubes run from vertices to the motor at the centre (Epps 2022; Garanger 2026, Fig. 15).
Rods and struts are Euler-Bernoulli beams with two elements each: stretching, bending and twisting stiffness, and
consistent mass. Their ends are rigidly joined at the vertices and clamped to the plate.

With the drone held still, the lowest `elastic_modes` vibration modes Phi describe the bending: K Phi = M Phi omega^2.
The drone is not held still. With L = (rigid motions)^T M Phi, the momentum of the cage per unit of modal speed, and H
the mass matrix of the whole module, drone and cage together,

    H a + L q'' = W                 a: acceleration of the drone, W: every load on the module
    L^T a + q'' + omega^2 q = f     f: the loads on the cage, on the modes

Taking a out of the second line gives oscillators again, with mass matrix 1 - L^T H^-1 L. They are what BeamModel
returns, and cages.py integrates them. A free drone is moved by its cage: a = H^-1 (W - L q'').
"""

import numpy as np
from scipy.linalg import block_diag, eigh


def beam_matrices(a, b, radius, young, shear, line_density, inside=0.0):
    """12 × 12 stiffness and mass matrices of the beam from a to b (m); [x, y, z, rx, ry, rz] at each end.
    young, shear: Pa, against stretching and twisting. line_density: kg/m. inside: m, radius of the hole in a tube."""
    length = np.linalg.norm(b - a)
    ex = (b - a) / length
    seed = np.eye(3)[np.argmin(np.abs(ex))]
    ey = np.cross(seed, ex)
    ey /= np.linalg.norm(ey)
    frame = np.array([ex, ey, np.cross(ex, ey)])
    transform = block_diag(frame, frame, frame, frame)
    area, inertia = np.pi * (radius**2 - inside**2), np.pi * (radius**4 - inside**4) / 4
    polar = 2 * inertia
    k, m = np.zeros((12, 12)), np.zeros((12, 12))

    def add(mat, ids, values):
        mat[np.ix_(ids, ids)] += values

    pair = np.array([[1.0, -1.0], [-1.0, 1.0]])
    add(k, [0, 6], young * area / length * pair)
    add(k, [3, 9], shear * polar / length * pair)
    add(m, [0, 6], line_density * length / 6 * np.array([[2.0, 1.0], [1.0, 2.0]]))
    add(m, [3, 9], line_density * polar / area * length / 6 * np.array([[2.0, 1.0], [1.0, 2.0]]))
    l = length
    kb = (
        young
        * inertia
        / l**3
        * np.array(
            [
                [12, 6 * l, -12, 6 * l],
                [6 * l, 4 * l * l, -6 * l, 2 * l * l],
                [-12, -6 * l, 12, -6 * l],
                [6 * l, 2 * l * l, -6 * l, 4 * l * l],
            ]
        )
    )
    mb = (
        line_density
        * l
        / 420
        * np.array(
            [
                [156, 22 * l, 54, -13 * l],
                [22 * l, 4 * l * l, 13 * l, -3 * l * l],
                [54, 13 * l, 156, -22 * l],
                [-13 * l, -3 * l * l, -22 * l, 4 * l * l],
            ]
        )
    )
    add(k, [1, 5, 7, 11], kb)
    add(m, [1, 5, 7, 11], mb)
    sign = np.diag([1.0, -1.0, 1.0, -1.0])
    add(k, [2, 4, 8, 10], sign @ kb @ sign)
    add(m, [2, 4, 8, 10], sign @ mb @ sign)
    return transform.T @ k @ transform, transform.T @ m @ transform


class BeamModel:
    """The modes of one ModuleType's cage. Nodes: vertices, middles of the rods, middles of the struts, and last the
    struts' ends on the plate, which do not move."""

    def __init__(self, module, cfg):
        corners = np.asarray(module.vertices)
        rods, struts = np.array(module.rods), np.array(module.struts).reshape(-1, 2, 3)
        self.nodes = np.vstack([corners, rods.mean(axis=1), struts.mean(axis=1), struts[:, 0]])
        self.vertices, self.cage_nodes = len(corners), len(self.nodes) - len(struts)
        self.segments = self._halves(rods, len(corners))
        size, free = 6 * len(self.nodes), 6 * self.cage_nodes
        self.K, self.M = K, M = np.zeros((size, size)), np.zeros((size, size))
        cage = (module.rod_radius, cfg.elastic_young, cfg.elastic_shear)
        mount = (module.strut_radius, cfg.strut_young, cfg.strut_shear)
        for ends, segments, beam, mass, inside in (
                (rods, self.segments, cage, module.cage_mass - module.strut_mass, module.rod_inside),
                (struts, self._halves(struts, len(corners) + len(rods)), mount, module.strut_mass, module.strut_inside)):
            line_density = mass / np.linalg.norm(ends[:, 1] - ends[:, 0], axis=1).sum()                           # kg/m
            for a, b in segments:
                k, m = beam_matrices(self.nodes[a], self.nodes[b], *beam, line_density, inside)
                ids = np.r_[6 * a:6 * a + 6, 6 * b:6 * b + 6]
                K[np.ix_(ids, ids)] += k
                M[np.ix_(ids, ids)] += m
        count = min(cfg.elastic_modes, free)
        squares, modes = eigh(K[:free, :free], M[:free, :free], subset_by_index=[0, count - 1])
        if squares[0] <= 0:
            raise ValueError("the cage can move without bending: too few struts (strut_corners)")
        rigid = np.zeros((size, 6))                          # velocity of every node per unit velocity of the drone
        for i, (x, y, z) in enumerate(self.nodes):
            rigid[6 * i:6 * i + 6] = np.eye(6)
            rigid[6 * i:6 * i + 3, 3:] = [[0, z, -y], [-z, 0, x], [y, -x, 0]]
        coupling = rigid.T @ M[:, :free] @ modes
        H = block_diag(np.eye(3) * module.mass, module.J)
        squares, turn = eigh(np.diag(squares), np.eye(count) - coupling.T @ np.linalg.solve(H, coupling))
        modes, self.coupling, self.omega = modes @ turn, coupling @ turn, np.sqrt(squares)
        self.translation, self.rotation = modes.reshape(-1, 6, count)[:, :3], modes.reshape(-1, 6, count)[:, 3:]
        self.mass_shape = (M[:free, :free] @ modes).reshape(-1, 6, count)[:, :3]

    def _halves(self, rods, middles):
        """(2 len(rods), 2) nodes at the ends of each half of a rod; middles: the node in the middle of the first one."""
        at = lambda p: int(np.argmin(np.linalg.norm(self.nodes - p, axis=1)))
        return np.array([half for n, (a, b) in enumerate(rods)
                         for half in ((at(a), middles + n), (middles + n, at(b)))], dtype=int).reshape(-1, 2)
