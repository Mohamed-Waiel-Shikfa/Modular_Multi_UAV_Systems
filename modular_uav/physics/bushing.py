"""Compliant, breakable welds between docked modules (`structure: compliant`). Level: L1 (lumped joint).

Each weld (i, j, o, q) (module j's pose in module i's frame) is a 6-DOF spring-damper at the midpoint of the two
CoMs (the shared face or vertex of the cages): an explicit, equal-and-opposite wrench pair, applied at that
point, on top of the engine's rigid-body dynamics (no engine weld: engine_weld = False).

    delta  = [R_i^T (a_j - a_i), R_i^T rotvec(R_j R_q^T R_i^T)]     a_i, a_j: the joint point on each module
    f      = K (delta - e0 s(t)) + C (delta' - e0 s'(t))           in module i's frame, [N, N m]
    K = w_b^2 W^-1,  C = 2 zeta w_b W^-1                           W = G_i M_i^-1 G_i^T + G_j M_j^-1 G_j^T

W is the docked pair's inverse inertia at the joint (G_b maps body b's velocity to the joint's), with each module's
mass and inertia divided by its number of welds. Then every relative mode of a pair sits at w_b with damping
ratio zeta, and no mode of any structure exceeds w_b (q^T K q <= w_b^2 q^T M q, an M-orthogonal projection
bound), so the explicit wrench stays stable at physics_hz (w_b dt = 0.52 at 80 Hz, 960 Hz). Module i receives
+f at the joint point, module j receives -f. e0 is the error at the snap, pulled out over bushing_capture_t
(smootherstep s: 1 -> 0) as a latch would. A weld breaks, for good, when |f_force| or |f_moment| passes the
pull-off limits; breakaways are logged in `broken` as (i, j, t).
Froude scale per weld k = max(k_i, k_j): w_b x k^-1/2, capture time x k^1/2, pull-off force x k^3, moment x k^4.
Frames: world z up; wrench (N, 6) world [F, tau about each CoM], N and N m.
"""
import numpy as np
from scipy.spatial.transform import Rotation


def _skew(r):
    """(..., 3) -> (..., 3, 3) cross-product matrices."""
    z = np.zeros(r.shape[:-1])
    return np.stack([np.stack([z, -r[..., 2], r[..., 1]], -1), np.stack([r[..., 2], z, -r[..., 0]], -1),
                     np.stack([-r[..., 1], r[..., 0], z], -1)], -2)


class Bushing:
    engine_weld = False                      # Sim.snap does not activate the engine weld

    def __init__(self, cfg, vehicle, welds, rng):
        """welds: (i, j, offset, quat_xyzw) per docked pair (module j's pose in module i's frame)."""
        self.cfg, self.v, self.welds, self.rng = cfg, vehicle, list(welds), rng
        nw = len(self.welds)
        self.active = np.zeros(nw, bool)
        self.broken = []                      # (i, j, t) per breakaway
        self.deflection = np.zeros((nw, 6))   # e, weld i frame: m and rad
        self.load = np.zeros((nw, 6))         # f, weld i frame: N and N m (transmitted)
        self.K = np.zeros((nw, 6, 6))
        self.C = np.zeros((nw, 6, 6))
        if not nw:
            return
        self.i = np.array([w[0] for w in self.welds])
        self.j = np.array([w[1] for w in self.welds])
        self.o = np.array([np.asarray(w[2], float) for w in self.welds])                   # (W, 3) m, i frame
        self.Rq = Rotation.from_quat(np.array([w[3] for w in self.welds])).as_matrix()      # (W, 3, 3) j -> i
        deg = np.bincount(np.r_[self.i, self.j], minlength=vehicle.n).astype(float)
        k = np.maximum(vehicle.scale[self.i], vehicle.scale[self.j])
        wb = 2 * np.pi * cfg.bushing_freq_hz / np.sqrt(k)
        I3 = np.eye(3)

        def inv_inertia(b, J, r):
            """G M^-1 G^T of one module (mass and inertia shared among its welds), weld i frame."""
            m = vehicle.mass[b] / deg[b]
            Jinv = np.linalg.inv(J / deg[b][:, None, None])
            S = _skew(r)
            G = np.zeros((len(b), 6, 6))
            G[:, :3, :3], G[:, :3, 3:], G[:, 3:, 3:] = I3, -S, I3
            Minv = np.zeros((len(b), 6, 6))
            Minv[:, :3, :3] = I3 / m[:, None, None]
            Minv[:, 3:, 3:] = Jinv
            return G @ Minv @ np.swapaxes(G, 1, 2)
        Jj = self.Rq @ vehicle.J[self.j] @ np.swapaxes(self.Rq, 1, 2)
        W = inv_inertia(self.i, vehicle.J[self.i], self.o / 2) + inv_inertia(self.j, Jj, -self.o / 2)
        Winv = np.linalg.inv(W)
        self.K = wb[:, None, None] ** 2 * Winv
        self.C = 2 * cfg.bushing_damping_ratio * wb[:, None, None] * Winv
        self.f_max = cfg.bushing_pull_off_force * k ** 3
        self.m_max = cfg.bushing_pull_off_moment * k ** 4
        self.t_cap = cfg.bushing_capture_t * np.sqrt(k)
        self.t0 = np.full(nw, np.nan)
        self.e0 = np.zeros((nw, 6))

    def snap(self, which=None):
        idx = np.arange(len(self.welds)) if which is None else np.asarray(list(which), int)
        gone = {(i, j) for i, j, _ in self.broken}
        idx = np.array([n for n in idx if not self.active[n] and (self.i[n], self.j[n]) not in gone], int)
        self.active[idx] = True
        self.t0[idx] = np.nan                 # latched at the next wrench call (the first substep after the snap)

    def _state(self, kin, a):
        """Joint errors of welds a: delta, delta' (A, 6) i frame; joint midpoint (A, 3) world; R_i (A, 3, 3)."""
        i, j, o, Rq = self.i[a], self.j[a], self.o[a], self.Rq[a]
        Ri, Rj = kin.R[i], kin.R[j]
        ai = kin.pos[i] + np.einsum("aij,aj->ai", Ri, o / 2)
        aj = kin.pos[j] + np.einsum("aij,aj->ai", Rj @ np.swapaxes(Rq, 1, 2), -o / 2)
        E = Rj @ np.swapaxes(Rq, 1, 2) @ np.swapaxes(Ri, 1, 2)
        phi = Rotation.from_matrix(E).as_rotvec()
        wi, wj = np.einsum("aij,aj->ai", Ri, kin.w[i]), np.einsum("aij,aj->ai", Rj, kin.w[j])
        dv = (kin.vel[j] + np.cross(wj, aj - kin.pos[j])) - (kin.vel[i] + np.cross(wi, ai - kin.pos[i]))
        to_i = lambda x: np.einsum("aji,aj->ai", Ri, x)
        return (np.c_[to_i(aj - ai), to_i(phi)], np.c_[to_i(dv), to_i(wj - wi)], (ai + aj) / 2, Ri)

    def _errors(self, kin, a):
        d, dd, mid, Ri = self._state(kin, a)
        new = np.isnan(self.t0[a])
        self.t0[a[new]], self.e0[a[new]] = kin.t, d[new]
        tc = self.t_cap[a]
        safe = np.where(tc > 0, tc, 1.0)
        tau = np.where(tc > 0, np.clip((kin.t - self.t0[a]) / safe, 0, 1), 1.0)      # capture progress 0 -> 1
        s = 1 - tau ** 3 * (10 - 15 * tau + 6 * tau ** 2)                            # smootherstep, 1 -> 0
        ds = np.where(tau < 1, -30 * tau ** 2 * (1 - tau) ** 2 / safe, 0.0)          # ds/dt, 1/s
        return d - self.e0[a] * s[:, None], dd - self.e0[a] * ds[:, None], mid, Ri

    def wrench(self, kin):
        """-> (N, 6) world [F, tau about each CoM], N and N m."""
        out = np.zeros((self.v.n, 6))
        a = np.flatnonzero(self.active)
        if not len(a):
            return out
        e, de, mid, Ri = self._errors(kin, a)
        f = np.einsum("aij,aj->ai", self.K[a], e) + np.einsum("aij,aj->ai", self.C[a], de)
        self.deflection[a], self.load[a] = e, f
        if self.cfg.bushing_break:
            snap = (np.linalg.norm(f[:, :3], axis=1) > self.f_max[a]) | (np.linalg.norm(f[:, 3:], axis=1) > self.m_max[a])
            for n in a[snap]:
                self.broken.append((int(self.i[n]), int(self.j[n]), float(kin.t)))
                print(f"t={kin.t:6.3f}s WELD BROKEN: modules {self.i[n]}-{self.j[n]}, load "
                      f"{np.linalg.norm(self.load[n, :3]):.2f} N / {np.linalg.norm(self.load[n, 3:]):.3f} N m")
            self.active[a[snap]] = False
            keep = ~snap
            a, f, mid, Ri = a[keep], f[keep], mid[keep], Ri[keep]
        F = np.einsum("aij,aj->ai", Ri, f[:, :3])
        T = np.einsum("aij,aj->ai", Ri, f[:, 3:])
        i, j = self.i[a], self.j[a]
        np.add.at(out, i, np.c_[F, np.cross(mid - kin.pos[i], F) + T])
        np.add.at(out, j, np.c_[-F, np.cross(mid - kin.pos[j], -F) - T])
        return out

    def potential(self, kin):
        """J, elastic energy 1/2 e^T K e stored in the active welds (diagnostics and the energy test)."""
        a = np.flatnonzero(self.active)
        if not len(a):
            return 0.0
        e = self._errors(kin, a)[0]
        return float(0.5 * np.einsum("ai,aij,aj->", e, self.K[a], e))
