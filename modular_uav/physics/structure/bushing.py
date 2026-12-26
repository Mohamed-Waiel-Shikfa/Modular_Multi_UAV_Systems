"""Compliant, breakable welds between docked modules (`structure: compliant`). Level: L1 (lumped joint).

Each weld (i, j, o, q) (module j's pose in module i's frame) is a 6-DOF spring-damper at the midpoint of the two
CoMs (the shared face or vertex of the cages): an explicit, equal-and-opposite wrench pair, applied at that
point, on top of the engine's rigid-body dynamics (no weld of the engine). This file has the stiffness, batch/stiff.py the step.

    delta  = [R_i^T (a_j - a_i), R_i^T rotvec(R_j R_q^T R_i^T)]     a_i, a_j: the joint point on each module
    f      = K (delta - e0 s(t)) + C (delta' - e0 s'(t))           in module i's frame, [N, N m]
    K = w_b^2 W^-1,  C = 2 zeta w_b W^-1                           W = G_i M_i^-1 G_i^T + G_j M_j^-1 G_j^T

W is the docked pair's inverse inertia at the joint (G_b maps body b's velocity to the joint's), with each module's
mass and inertia divided by its number of welds. Then every relative mode of a pair sits at w_b with damping
ratio zeta, and no mode of any structure exceeds w_b (q^T K q <= w_b^2 q^T M q, an M-orthogonal projection
bound), so the explicit wrench stays stable at physics_hz (w_b dt = 0.52 at 80 Hz, 960 Hz). Module i receives
+f at the joint point, module j receives -f. e0 is the error at the snap, pulled out over bushing_capture_t
(smootherstep s: 1 -> 0) as a latch would. A weld breaks, for good, when |f_force| or |f_moment| passes the
pull-off limits.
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
    def __init__(self, cfg, vehicle, welds):
        """welds: (i, j, offset, quat_xyzw) per docked pair (module j's pose in module i's frame)."""
        self.K, self.C = np.zeros((len(welds), 6, 6)), np.zeros((len(welds), 6, 6))         # N/m, N m/rad and the damping, i's frame
        if not len(welds):
            return
        i, j = np.array([w[:2] for w in welds]).T
        o = np.array([w[2] for w in welds], float)                                         # (W, 3) m, i frame
        Rq = Rotation.from_quat(np.array([w[3] for w in welds])).as_matrix()                # (W, 3, 3) j -> i
        deg = np.bincount(np.r_[i, j], minlength=vehicle.n).astype(float)
        k = np.maximum(vehicle.scale[i], vehicle.scale[j])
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
        W = inv_inertia(i, vehicle.J[i], o / 2) + inv_inertia(j, Rq @ vehicle.J[j] @ np.swapaxes(Rq, 1, 2), -o / 2)
        Winv = np.linalg.inv(W)
        self.K = wb[:, None, None] ** 2 * Winv
        self.C = 2 * cfg.bushing_damping_ratio * wb[:, None, None] * Winv
        self.f_max = cfg.bushing_pull_off_force * k ** 3
        self.m_max = cfg.bushing_pull_off_moment * k ** 4
        self.t_cap = cfg.bushing_capture_t * np.sqrt(k)
