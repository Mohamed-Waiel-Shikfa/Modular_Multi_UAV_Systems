"""External positioning (motion capture, Lighthouse, UWB) with rate, latency, jitter, bias and dropouts.
Level L1 (published magnitudes; no occlusion geometry, no sweep-angle model).

`positioning` picks the system (fields.py, sensing section):
    mocap       pose of every module in one broadcast frame at mocap_hz (Crazyswarm), latency mocap_latency
                (Gronauer 2022), per-axis white jitter, small attitude noise, per-module Bernoulli dropouts.
    lighthouse  onboard pose per module at lighthouse_hz with a random phase (Taffanel 2021), white jitter
                plus a slowly varying, position-dependent bias field shared by all modules (base-station
                calibration error): b(p) = sum_j a_j sin(k_j . p + phi_j), |k_j| = 2 pi / lighthouse_bias_length.
    uwb         position only (quat None), uwb_std per axis, uwb_hz.
    none        nothing is delivered (the estimator dead-reckons).

Timing: clocks run on simulated time kin.t (s). A measurement samples the truth at the first substep at or
after its due time, is timestamped then (t_measured), and is released at the first poll with
kin.t >= t_measured + latency (so latency is quantised up to one substep, 1/physics_hz). Jitter fields
are Taffanel's metric (RMS of successive 3-D differences); per-axis sigma = jitter / sqrt(6) for white noise.
Noise and bias are selected independently. Randomness only from the "positioning" stream.
Frames: world z up, m; quaternions x, y, z, w, body -> world.
"""
from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation
from modular_uav.config.loader import effects

N_BIAS_MODES = 16           # Fourier modes of the Lighthouse bias field (enough for a near-Gaussian field)


class Positioning:
    def __init__(self, cfg, vehicle, rng):
        """vehicle: physics.vehicle.Vehicle. rng: stream "positioning"."""
        self.cfg, self.v, self.rng = cfg, vehicle, rng
        self.kind = kind = cfg.positioning
        n = vehicle.n
        enabled = effects(cfg, "sensor_effects")
        noise = float("pos_noise" in enabled)
        if kind == "mocap":
            hz, lat, sp, sa, drop = cfg.mocap_hz, cfg.mocap_latency, cfg.mocap_jitter / np.sqrt(6), cfg.mocap_att_std, cfg.mocap_dropout
        elif kind == "lighthouse":
            hz, lat, sp, sa, drop = (cfg.lighthouse_hz, cfg.lighthouse_latency, cfg.lighthouse_jitter / np.sqrt(6),
                                     cfg.lighthouse_att_std, cfg.lighthouse_dropout)
        elif kind == "uwb":
            hz, lat, sp, sa, drop = cfg.uwb_hz, cfg.uwb_latency, cfg.uwb_std, None, 0.0
        else:
            hz, lat, sp, sa, drop = 1.0, 0.0, 0.0, 0.0, 0.0
        self.period = 1.0 / hz
        self.latency = lat if "pos_latency" in enabled else 0.0
        self.sigma_pos = noise * sp                                             # m, per axis
        self.sigma_att = None if sa is None else noise * sa                     # rad, per axis (None: no attitude)
        self.dropout = drop if "pos_dropouts" in enabled else 0.0
        # phases: mocap frames are one broadcast for all modules; onboard systems run unsynchronised
        phase = rng.uniform(0.0, self.period, n)
        self.next_t = np.zeros(n) if kind == "mocap" else phase
        # Lighthouse bias field (drawn always, so the draws do not depend on the switches)
        u = rng.standard_normal((N_BIAS_MODES, 3))
        self._k = 2 * np.pi / cfg.lighthouse_bias_length * u / np.linalg.norm(u, axis=1, keepdims=True)
        self._phi = rng.uniform(0.0, 2 * np.pi, N_BIAS_MODES)
        a = rng.standard_normal((N_BIAS_MODES, 3))
        rms = np.sqrt(np.sum(a * a) / 2)                                        # E|b|^2 = sum |a_j|^2 / 2
        on = kind == "lighthouse" and ("pos_bias" in enabled)
        self._a = a * (cfg.lighthouse_bias / rms if on else 0.0)
        self._queue = deque()                    # (release_t, t_measured, idx (k,), pos (k, 3), quat (k, 4) | None)

    def bias_at(self, p):
        """Lighthouse bias (P, 3) m at world points p (P, 3) m (zero for the other systems)."""
        return np.sin(np.asarray(p, float) @ self._k.T + self._phi) @ self._a

    def poll(self, kin):
        """-> list of (i, t_measured, pos (3,), quat_xyzw (4,) or None) delivered during this substep."""
        t = kin.t
        if self.kind != "none":
            due = np.flatnonzero(self.next_t <= t + 1e-9)
            if due.size:
                z = self.rng.standard_normal((due.size, 6))
                keep = self.rng.uniform(size=due.size) >= self.dropout
                self.next_t[due] += self.period
                late = self.next_t[due] <= t                 # far behind (should not happen): resync
                self.next_t[due[late]] = t + self.period
                idx = due[keep]
                if idx.size:
                    p = kin.pos[idx] + self.sigma_pos * z[keep, :3] + self.bias_at(kin.pos[idx])
                    q = None
                    if self.sigma_att is not None:
                        R = kin.R[idx] @ Rotation.from_rotvec(self.sigma_att * z[keep, 3:]).as_matrix()
                        q = Rotation.from_matrix(R).as_quat()
                    self._queue.append((t + self.latency, t, idx, p, q))
        out = []
        while self._queue and self._queue[0][0] <= t + 1e-9:
            _, tm, idx, p, q = self._queue.popleft()
            out += [(int(i), tm, p[k], None if q is None else q[k]) for k, i in enumerate(idx)]
        return out
