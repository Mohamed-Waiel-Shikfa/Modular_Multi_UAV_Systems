"""Small-strain Euler–Bernoulli frames in a floating body frame (SI units).

Each cage edge has two beam elements, including axial, bending and torsional
stiffness and consistent mass. The lowest fixed-interface modes are retained.
A Schur complement couples their inertia to the module's rigid translation and
rotation. Linear modal oscillators are integrated analytically for held loads.
Large body rotations are allowed; large cage strains are explicitly rejected.
"""
import numpy as np
from scipy.linalg import block_diag, eigh


def beam_matrices(a, b, radius, young, poisson, line_density):
    """12 x 12 world stiffness/mass; dofs [x,y,z,rx,ry,rz] at each end."""
    length = np.linalg.norm(b - a)
    ex = (b - a) / length
    seed = np.eye(3)[np.argmin(np.abs(ex))]
    ey = np.cross(seed, ex); ey /= np.linalg.norm(ey)
    frame = np.array([ex, ey, np.cross(ex, ey)])
    transform = block_diag(frame, frame, frame, frame)
    area, inertia = np.pi * radius**2, np.pi * radius**4 / 4
    polar, shear = 2 * inertia, young / (2 * (1 + poisson))
    k, m = np.zeros((12, 12)), np.zeros((12, 12))
    def add(mat, ids, values):
        mat[np.ix_(ids, ids)] += values
    pair = np.array([[1., -1.], [-1., 1.]])
    add(k, [0, 6], young * area / length * pair)
    add(k, [3, 9], shear * polar / length * pair)
    add(m, [0, 6], line_density * length / 6 * np.array([[2., 1.], [1., 2.]]))
    add(m, [3, 9], line_density * polar / area * length / 6 * np.array([[2., 1.], [1., 2.]]))
    l = length
    kb = young * inertia / l**3 * np.array([
        [12, 6*l, -12, 6*l], [6*l, 4*l*l, -6*l, 2*l*l],
        [-12, -6*l, 12, -6*l], [6*l, 2*l*l, -6*l, 4*l*l]])
    mb = line_density * l / 420 * np.array([
        [156, 22*l, 54, -13*l], [22*l, 4*l*l, 13*l, -3*l*l],
        [54, 13*l, 156, -22*l], [-13*l, -3*l*l, -22*l, 4*l*l]])
    add(k, [1, 5, 7, 11], kb); add(m, [1, 5, 7, 11], mb)
    sign = np.diag([1., -1., 1., -1.])
    add(k, [2, 4, 8, 10], sign @ kb @ sign)
    add(m, [2, 4, 8, 10], sign @ mb @ sign)
    return transform.T @ k @ transform, transform.T @ m @ transform


class BeamModel:
    def __init__(self, module, cfg):
        self.module = module
        vertices = np.asarray(module.vertices)
        mids = np.array([(a + b) / 2 for a, b in module.rods])
        self.nodes = np.vstack([vertices, mids])
        segments = []
        for i, (a, b) in enumerate(module.rods):
            ia, ib = [np.argmin(np.linalg.norm(vertices - p, axis=1)) for p in (a, b)]
            segments.extend([(ia, len(vertices) + i), (len(vertices) + i, ib)])
        self.segments = np.array(segments, dtype=int)
        self.lengths = np.linalg.norm(np.diff(self.nodes[self.segments], axis=1)[:, 0], axis=1)
        ndof = 6 * len(self.nodes)
        self.K, self.M = np.zeros((ndof, ndof)), np.zeros((ndof, ndof))
        density = module.cage_mass / self.lengths.sum()
        for ia, ib in segments:
            k, m = beam_matrices(self.nodes[ia], self.nodes[ib], module.rod_radius,
                                 cfg.elastic_young, cfg.elastic_poisson, density)
            ids = np.r_[np.arange(6*ia, 6*ia+6), np.arange(6*ib, 6*ib+6)]
            self.K[np.ix_(ids, ids)] += k; self.M[np.ix_(ids, ids)] += m
        mounts = list(cfg.elastic_mounts) or np.flatnonzero(
            np.isclose(vertices[:, 2], vertices[:, 2].min())).tolist()
        if any(i >= len(vertices) for i in mounts):
            raise ValueError(f"elastic_mounts outside {module.name}'s {len(vertices)} vertices")
        fixed = np.concatenate([np.arange(6*i, 6*i+6) for i in mounts])
        free = np.setdiff1d(np.arange(ndof), fixed)
        count = min(cfg.elastic_modes, len(free))
        eig, phi = eigh(self.K[np.ix_(free, free)], self.M[np.ix_(free, free)],
                        subset_by_index=[0, count-1])
        if eig[0] <= 0:
            raise ValueError("cage beam frame has an unconstrained mode; check elastic_mounts")
        modes = np.zeros((ndof, count)); modes[free] = phi
        # Velocity generated at the beam nodes by each rigid body velocity.
        rigid = np.zeros((ndof, 6))
        for i, r in enumerate(self.nodes):
            rigid[6*i:6*i+3, :3] = np.eye(3)
            rigid[6*i:6*i+3, 3:] = -np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])
            rigid[6*i+3:6*i+6, 3:] = np.eye(3)
        self.Hinv = block_diag(np.eye(3) / module.mass, np.linalg.inv(module.J))
        coupling = rigid.T @ self.M @ modes
        schur = np.eye(count) - coupling.T @ self.Hinv @ coupling
        eig, transform = eigh(np.diag(eig), schur)
        self.modes = modes @ transform
        self.coupling = coupling @ transform
        self.omega = np.sqrt(eig)
        self.translation = self.modes.reshape(-1, 6, count)[:, :3]
        self.rotation = self.modes.reshape(-1, 6, count)[:, 3:]
        self.damping, self.limit = cfg.elastic_damping, cfg.elastic_strain_limit
        self.span = np.ptp(self.nodes, axis=0).max()

    def state(self, count=1):
        return BeamState(self, count)


class BeamState:
    """Batch of identical cages; matrix operations share a factorisation."""
    def __init__(self, model, count):
        self.model = model
        self.q = np.zeros((count, len(model.omega)))
        self.v = np.zeros_like(self.q)

    def positions(self):
        return self.model.nodes + np.einsum('ncm,bm->bnc', self.model.translation, self.q)

    def velocities(self):
        return np.einsum('ncm,bm->bnc', self.model.translation, self.v)

    def advance(self, nodal_load, external_wrench, dt, implicit=False):
        """Body-frame loads. Returns mean recoil wrench on the aggregate body.

        external_wrench includes ALL external forces on frame and cage (rotors,
        contact, drag), excluding uniform gravity which cancels in free fall.
        """
        m = self.model
        f = nodal_load.reshape(len(self.q), -1) @ m.modes - external_wrench @ m.Hinv @ m.coupling
        omega, zeta = m.omega, m.damping
        wd = omega * np.sqrt(1 - zeta*zeta)
        decay, co, si = np.exp(-zeta*omega*dt), np.cos(wd*dt), np.sin(wd*dt)
        eq = f / omega**2
        x, v0 = self.q - eq, self.v.copy()
        if implicit:
            # Stiff contact/connector feedback must share a dissipative time
            # discretisation; exact FREE oscillators can alias that feedback.
            self.v[:] = (v0 + dt*(f-omega**2*self.q))/(1+2*zeta*omega*dt+(omega*dt)**2)
            self.q[:] += dt*self.v
        else:
            self.q[:] = eq + decay * (x*co + (v0 + zeta*omega*x) * si/wd)
            self.v[:] = decay * (v0*co - (zeta*omega*v0 + omega**2*x) * si/wd)
        p = self.positions()
        seg = p[:, m.segments]
        strain = np.max(np.abs(np.linalg.norm(seg[:, :, 1] - seg[:, :, 0], axis=2) / m.lengths - 1))
        displacement = np.max(np.linalg.norm(p - m.nodes, axis=2)) / m.span
        if not np.isfinite(p).all() or max(strain, displacement) > m.limit:
            raise RuntimeError(f"elastic cage exceeded small-deformation limit {m.limit:g}; "
                               f"axial strain={strain:g}, displacement/span={displacement:g}. "
                               "A nonlinear structural model is required for this load.")
        return -(self.v - v0) @ m.coupling.T / dt
