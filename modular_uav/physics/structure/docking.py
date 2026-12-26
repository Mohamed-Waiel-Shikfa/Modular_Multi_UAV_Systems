"""Latches between flexible cages (`structure: elastic`). Level: L1 (lumped joint). The forces: batch/joints.py.

Two docked cages touch at a few points: the four corners of a shared face, the two vertices neighbouring dodecahedra
share, the one of tetrahedra. A latch holds the modules together at all of them. Its place on a cage is the rigid
motion that fits those points best (the interpolating coupling of finite-element codes, RBE3): with r_p the points
from their mean, u_p their displacements and phi_p their rotations,

    t = mean(u_p),    theta = (sum_p [r_p]^T [r_p] + s^2 I)^-1 sum_p (r_p x u_p + s^2 phi_p)

s is the size of a corner connector: it only matters where fewer than three points leave a rotation open. A force and
a moment on the latch spread over the points in the same proportions.

The latch keeps the two places together with a stiff spring and critical damping in all six directions. At the snap
it takes over the error e0 and the speed v0 it finds, and draws them out over T = elastic_capture_t, so that nothing
jumps: with x = t / T, the smoothest path (quintic) from e0 and v0 to rest is

    e = e0 (1 - 10 x^3 + 15 x^4 - 6 x^5) + v0 T (x - 6 x^3 + 8 x^4 - 3 x^5)

It breaks, for good, above bushing_pull_off_force or bushing_pull_off_moment, as with `structure: compliant`.
Scale per latch k = max(k_i, k_j): capture time x k^1/2, pull-off force x k^3, moment x k^4.
"""
from typing import NamedTuple

import numpy as np
from scipy.spatial.transform import Rotation

CONNECTOR = 0.005          # m, s above: half a corner connector (ModQuad's magnets are 6.35 mm wide, Saldana 2018)


class Latches(NamedTuple):
    """One row per pair that docks; side 0 is the first module of the pair."""
    pair: np.ndarray       # (W, 2)
    centre: np.ndarray     # (W, 2, 3) m, the latch's place on each cage at rest, body frame
    shape: np.ndarray      # (W, 2, 6, m) its displacement (m) and rotation (rad) per mode, body frame
    docked: np.ndarray     # (W, 3, 3) attitude of the second module in the first one's frame
    offset: np.ndarray     # (W, 3) m, its position there
    face: np.ndarray       # (W,) m, radius of the face they share; 0: they share a vertex or an edge
    capture: np.ndarray    # (W,) s
    limit: np.ndarray      # (W, 2) N and N m, what it holds


def closest(A, B, C, D):
    """Where the segments A-B and C-D come closest, as fractions of their lengths."""
    u, v, w = B - A, D - C, A - C
    aa, bb, cc, dd, ee = u @ u, u @ v, v @ v, u @ w, v @ w
    den = aa * cc - bb * bb
    s = min(max((bb * ee - cc * dd) / den, 0.0), 1.0) if den > 1e-20 else 0.0
    t = min(max((bb * s + ee) / cc, 0.0), 1.0)
    return min(max((bb * t - dd) / aa, 0.0), 1.0), t


def latches(cages, types, welds, cfg):
    """The Latches of (i, j, offset, quaternion x y z w) per pair."""
    W, modes = len(welds), cages.frames.shape.shape[2]
    centre, shape, face = np.zeros((W, 2, 3)), np.zeros((W, 2, 6, modes)), np.zeros(W)
    Q = Rotation.from_quat([w[3] for w in welds]).as_matrix() if W else np.zeros((0, 3, 3))
    offset = np.array([w[2] for w in welds], float).reshape(-1, 3)
    pair = np.array([w[:2] for w in welds], np.int64).reshape(-1, 2)
    known = {}                                               # equal pairs of equal cages
    for n, (i, j) in enumerate(pair):
        key = id(types[i]), id(types[j]), tuple(np.round(np.r_[offset[n], Q[n].ravel()], 6))
        if key not in known:
            known[key] = grips(cages.of[i], cages.of[j], offset[n], Q[n], types[i].rod_radius + types[j].rod_radius)
        sides, face[n] = known[key]
        for side, (c, s) in enumerate(sides):
            centre[n, side], shape[n, side, :, :s.shape[1]] = c, s
    k = np.array([max(types[i].scale, types[j].scale) for i, j in pair])
    strength = [cfg.bushing_pull_off_force, cfg.bushing_pull_off_moment] if cfg.bushing_break else [np.inf, np.inf]
    return Latches(pair=pair, centre=centre, shape=shape, docked=Q, offset=offset, face=face, capture=cfg.elastic_capture_t * np.sqrt(k),
                   limit=np.reshape(strength, (1, 2)) * np.column_stack([k ** 3, k ** 4]))


def grips(a, b, offset, Q, tolerance):
    """Where a latch holds two cages (BeamModel a and b): [(centre, shape)] of each side, and the radius (m) of the face
    they share, 0 without one. offset, Q: pose of b in a's frame, docked. tolerance: m, cages closer than this touch."""
    points = shared_points(a, b, offset, Q, tolerance)
    sides = [fit(model, own) for model, own in zip((a, b), zip(*points))]
    reach = max(np.linalg.norm(w @ a.nodes[n] - sides[0][0]) for (n, w), _ in points)
    return sides, reach if len(points) >= 3 else 0.0


def shared_points(a, b, offset, Q, tolerance):
    """The points two docked cages share, as [(point on a, point on b)]: every vertex of one that lies on the other.
    A point on a cage is (nodes, weights). Cages that share no vertex meet where they come closest."""
    A, B = a.nodes, b.nodes @ Q.T + offset
    found, best = [], (np.inf, None)
    for mine, theirs, model, other, turned in ((A, B, a, b, False), (B, A, b, a, True)):
        for v in range(model.vertices):
            if any(np.linalg.norm(mine[v] - p) < tolerance for p, _ in found):
                continue
            ends = theirs[other.segments]
            along = ends[:, 1] - ends[:, 0]
            t = np.clip(((mine[v] - ends[:, 0]) * along).sum(1) / (along ** 2).sum(1), 0, 1)
            gaps = np.linalg.norm(ends[:, 0] + t[:, None] * along - mine[v], axis=1)
            s = int(np.argmin(gaps))
            points = (np.array([v]), np.ones(1)), (other.segments[s], np.array([1 - t[s], t[s]]))
            if gaps[s] < tolerance:
                found.append((mine[v], points[::-1] if turned else points))
    if found:
        return [points for _, points in found]
    for p in a.segments:
        for q in b.segments:
            s, t = closest(*A[p], *B[q])
            gap = np.linalg.norm((1 - s) * A[p[0]] + s * A[p[1]] - (1 - t) * B[q[0]] - t * B[q[1]])
            if gap < best[0]:
                best = gap, ((p, np.array([1 - s, s])), (q, np.array([1 - t, t])))
    return [best[1]]


def fit(model, points):
    """(centre (3,) m, shape (6, m)) of the rigid motion that follows the points best (module docstring)."""
    at = np.array([w @ model.nodes[n] for n, w in points])
    moves = np.array([np.einsum("n,ncm->cm", w, model.translation[n]) for n, w in points])
    turns = np.array([np.einsum("n,ncm->cm", w, model.rotation[n]) for n, w in points])
    centre = at.mean(axis=0)
    arms = at - centre
    spread = sum(r @ r * np.eye(3) - np.outer(r, r) for r in arms) + len(arms) * CONNECTOR ** 2 * np.eye(3)
    twist = sum(np.cross(r, u, axisb=0, axisc=0) + CONNECTOR ** 2 * p for r, u, p in zip(arms, moves, turns))
    return centre, np.vstack([moves.mean(axis=0), np.linalg.solve(spread, twist)])
