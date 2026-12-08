"""Per-module onboard state estimator, batched over modules (Numba). Level L1.

`sensing: onboard` (the full preset): an error-state extended Kalman filter after the Crazyflie firmware's
(Mueller, Hehn and D'Andrea; kalman_core.c), one per module, with the firmware's default noises:

    nominal state   p (world, m), v (world, m/s), q (body -> world)        firmware: v in the body frame
    error state     dx = [dp, dv, dtheta, dba] (12), R_true = R Exp(dtheta), dtheta in the body frame;
                    dba = accelerometer bias (body), only with ekf_acc_bias (PX4 EKF2 does this; the firmware
                    does not: ekf_acc_bias false gives its 9-state filter exactly)
    predict         every physics substep with the filtered IMU (firmware: every 10 ms with averaged
                    samples, process noise every 1 kHz loop), f = acc - ba (ekf_acc_model: full, the firmware's
                    on-ground branch; docked modules feel weld forces) or (0, 0, f_z - ba_z) (thrust_axis, the
                    firmware's in-flight branch):
                        a = R f + g,  p += v dt + a dt^2 / 2,  v += a dt,  q = q (x) exp(w dt)
                        F = [[I, I dt, B dt/2, D dt/2], [0, I, B, D], [0, 0, Exp(-w dt), 0], [0, 0, 0, I]],
                        B = -R [f]x dt,  D = -R dt
                    process noise added each substep as in kalmanCoreAddProcessNoise:
                        P_pos += (q_acc dt^2)^2, P_vel += R diag((q_acc dt)^2) R^T (firmware: body frame),
                        P_att += (q_gyro dt)^2,  P_ba += walk^2 dt
    update          each delivered pose AS IF CURRENT (the firmware has no latency compensation): three scalar
                    position updates (std ekf_pos_std, or uwb_std) and three scalar attitude updates on
                    2 vec(q^-1 (x) q_meas) / w (std ekf_quat_std), as kalmanCoreUpdateWithPose
    finalize        inject dx, rotate the covariance by I - [dtheta/2]x, bound P (diagonal >= 1e-6,
                    entries <= 100: MIN_COVARIANCE / MAX_COVARIANCE in kalman_core.c)

`state(i)` returns pos, vel (world), R (body -> world) and w = the filtered gyro (body), which is what the
firmware's rate controller uses. `sensing: truth` returns the true state (no estimation error).
Updates are buffered and fused in one batched call before the next predict or read, which is exactly
equivalent to fusing them at once (nothing happens in between).
"""
import numpy as np
from numba import njit
from scipy.spatial.transform import Rotation

from modular_uav.sensing.imu import G

MIN_COVARIANCE, MAX_COVARIANCE = 1e-6, 100.0       # kalman_core.c


@njit(cache=True)
def _quat_to_mat(q, R):
    w, x, y, z = q[0], q[1], q[2], q[3]
    R[0, 0] = 1 - 2 * (y * y + z * z); R[0, 1] = 2 * (x * y - w * z); R[0, 2] = 2 * (x * z + w * y)
    R[1, 0] = 2 * (x * y + w * z); R[1, 1] = 1 - 2 * (x * x + z * z); R[1, 2] = 2 * (y * z - w * x)
    R[2, 0] = 2 * (x * z - w * y); R[2, 1] = 2 * (y * z + w * x); R[2, 2] = 1 - 2 * (x * x + y * y)


@njit(cache=True)
def _qmul_into(a, b0, b1, b2, b3, out):
    """out = a (x) b, both w, x, y, z; out normalised."""
    w = a[0] * b0 - a[1] * b1 - a[2] * b2 - a[3] * b3
    x = a[0] * b1 + a[1] * b0 + a[2] * b3 - a[3] * b2
    y = a[0] * b2 - a[1] * b3 + a[2] * b0 + a[3] * b1
    z = a[0] * b3 + a[1] * b2 - a[2] * b1 + a[3] * b0
    s = np.sqrt(w * w + x * x + y * y + z * z)
    if s > 0:
        out[0] = w / s; out[1] = x / s; out[2] = y / s; out[3] = z / s


NX = 12                                            # dp, dv, dtheta, dba


@njit(cache=True)
def _bound(P, nx):
    """Symmetrise and bound as kalman_core.c does (the first nx states; the rest stay exactly 0)."""
    for r in range(nx):
        for c in range(r, nx):
            x = 0.5 * (P[r, c] + P[c, r])
            if np.isnan(x) or x > MAX_COVARIANCE:
                x = MAX_COVARIANCE
            elif r == c and x < MIN_COVARIANCE:
                x = MIN_COVARIANCE
            P[r, c] = x
            P[c, r] = x


@njit(cache=True)
def _predict(p, v, q, Rm, ba, P, gyro, acc, dt, g, qn, thrust_axis, nx):
    """qn = (acc_xy, acc_z, gyro_rp, gyro_yaw, acc_bias_walk). nx = 12 with bias states, 9 without."""
    n = p.shape[0]
    A, B, C = np.empty((3, 3)), np.empty((3, 3)), np.empty((3, 3))
    D, E = np.zeros((3, 3)), np.zeros((3, 3))
    M, Pn = np.empty((NX, NX)), np.empty((NX, NX))
    for i in range(n):
        R, Pi = Rm[i], P[i]
        f0 = 0.0 if thrust_axis else acc[i, 0] - ba[i, 0]
        f1 = 0.0 if thrust_axis else acc[i, 1] - ba[i, 1]
        f2 = acc[i, 2] - ba[i, 2]
        for r in range(3):                                  # B = -R [f]x dt, A = B dt / 2
            B[r, 0] = -(R[r, 1] * f2 - R[r, 2] * f1) * dt
            B[r, 1] = -(R[r, 2] * f0 - R[r, 0] * f2) * dt
            B[r, 2] = -(R[r, 0] * f1 - R[r, 1] * f0) * dt
            for c in range(3):
                A[r, c] = 0.5 * dt * B[r, c]
                if nx > 9 and (c == 2 or not thrust_axis):  # D = -R dt (dv / dba), E = D dt / 2
                    D[r, c] = -R[r, c] * dt
                    E[r, c] = 0.5 * dt * D[r, c]
        # C = Exp(-w dt) (Rodrigues)
        rx, ry, rz = -gyro[i, 0] * dt, -gyro[i, 1] * dt, -gyro[i, 2] * dt
        th = np.sqrt(rx * rx + ry * ry + rz * rz)
        if th > 1e-12:
            s1, c1 = np.sin(th) / th, (1 - np.cos(th)) / (th * th)
        else:
            s1, c1 = 1.0, 0.5
        C[0, 0] = 1 - c1 * (ry * ry + rz * rz); C[0, 1] = -s1 * rz + c1 * rx * ry; C[0, 2] = s1 * ry + c1 * rx * rz
        C[1, 0] = s1 * rz + c1 * rx * ry; C[1, 1] = 1 - c1 * (rx * rx + rz * rz); C[1, 2] = -s1 * rx + c1 * ry * rz
        C[2, 0] = -s1 * ry + c1 * rx * rz; C[2, 1] = s1 * rx + c1 * ry * rz; C[2, 2] = 1 - c1 * (rx * rx + ry * ry)
        # F = [[I, I dt, A, E], [0, I, B, D], [0, 0, C, 0], [0, 0, 0, I]]
        for c in range(NX):                                 # M = F P
            for r in range(3):
                M[r, c] = (Pi[r, c] + dt * Pi[3 + r, c] + A[r, 0] * Pi[6, c] + A[r, 1] * Pi[7, c] + A[r, 2] * Pi[8, c]
                           + E[r, 0] * Pi[9, c] + E[r, 1] * Pi[10, c] + E[r, 2] * Pi[11, c])
                M[3 + r, c] = (Pi[3 + r, c] + B[r, 0] * Pi[6, c] + B[r, 1] * Pi[7, c] + B[r, 2] * Pi[8, c]
                               + D[r, 0] * Pi[9, c] + D[r, 1] * Pi[10, c] + D[r, 2] * Pi[11, c])
                M[6 + r, c] = C[r, 0] * Pi[6, c] + C[r, 1] * Pi[7, c] + C[r, 2] * Pi[8, c]
                M[9 + r, c] = Pi[9 + r, c]
        for r in range(NX):                                 # Pn = M F^T
            for c in range(3):
                Pn[r, c] = (M[r, c] + dt * M[r, 3 + c] + A[c, 0] * M[r, 6] + A[c, 1] * M[r, 7] + A[c, 2] * M[r, 8]
                            + E[c, 0] * M[r, 9] + E[c, 1] * M[r, 10] + E[c, 2] * M[r, 11])
                Pn[r, 3 + c] = (M[r, 3 + c] + B[c, 0] * M[r, 6] + B[c, 1] * M[r, 7] + B[c, 2] * M[r, 8]
                                + D[c, 0] * M[r, 9] + D[c, 1] * M[r, 10] + D[c, 2] * M[r, 11])
                Pn[r, 6 + c] = C[c, 0] * M[r, 6] + C[c, 1] * M[r, 7] + C[c, 2] * M[r, 8]
                Pn[r, 9 + c] = M[r, 9 + c]
        pxy, pz = (qn[0] * dt * dt) ** 2, (qn[1] * dt * dt) ** 2
        vxy, vz = (qn[0] * dt) ** 2, (qn[1] * dt) ** 2
        Pn[0, 0] += pxy; Pn[1, 1] += pxy; Pn[2, 2] += pz
        for r in range(3):
            for c in range(3):
                Pn[3 + r, 3 + c] += R[r, 0] * vxy * R[c, 0] + R[r, 1] * vxy * R[c, 1] + R[r, 2] * vz * R[c, 2]
        Pn[6, 6] += (qn[2] * dt) ** 2; Pn[7, 7] += (qn[2] * dt) ** 2; Pn[8, 8] += (qn[3] * dt) ** 2
        if nx > 9:
            for r in range(9, 12):
                Pn[r, r] += qn[4] * qn[4] * dt
        _bound(Pn, nx)
        Pi[:, :] = Pn
        # nominal state
        for r in range(3):
            a = R[r, 0] * f0 + R[r, 1] * f1 + R[r, 2] * f2 - (g if r == 2 else 0.0)
            p[i, r] += v[i, r] * dt + 0.5 * a * dt * dt
            v[i, r] += a * dt
        rx, ry, rz = gyro[i, 0] * dt, gyro[i, 1] * dt, gyro[i, 2] * dt
        th = np.sqrt(rx * rx + ry * ry + rz * rz)
        s = np.sin(0.5 * th) / th if th > 1e-12 else 0.5
        _qmul_into(q[i], np.cos(0.5 * th), s * rx, s * ry, s * rz, q[i])
        _quat_to_mat(q[i], Rm[i])


@njit(cache=True)
def _scalar(Pi, dx, k, res, r):
    """Scalar update of state k (H = e_k) with innovation res and variance r."""
    S = Pi[k, k] + r
    K = Pi[:, k] / S
    row = Pi[k, :].copy()
    for a in range(NX):
        dx[a] += K[a] * res
        for b in range(NX):
            Pi[a, b] -= K[a] * row[b]


@njit(cache=True)
def _update(p, v, q, Rm, ba, P, idx, zpos, zq, has_q, r_pos, r_att, reset_angle, att_var0, nx):
    dx = np.zeros(NX)
    M = np.empty((NX, NX))
    for m in range(idx.shape[0]):
        i = idx[m]
        Pi = P[i]
        dx[:] = 0.0
        for k in range(3):
            _scalar(Pi, dx, k, zpos[m, k] - p[i, k] - dx[k], r_pos)
        if has_q[m]:
            a = q[i]
            b = zq[m]                                        # residual a^-1 (x) b
            w = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]
            x = a[0] * b[1] - a[1] * b[0] - a[2] * b[3] + a[3] * b[2]
            y = a[0] * b[2] + a[1] * b[3] - a[2] * b[0] - a[3] * b[1]
            z = a[0] * b[3] - a[1] * b[2] + a[2] * b[1] - a[3] * b[0]
            if w < 0:
                w, x, y, z = -w, -x, -y, -z
            angle = 2.0 * np.arctan2(np.sqrt(x * x + y * y + z * z), w)
            if angle > reset_angle:                          # re-initialise attitude from the pose
                q[i, :] = b
                for r in range(NX):
                    for c in range(6, 9):
                        Pi[r, c] = 0.0
                        Pi[c, r] = 0.0
                for c in range(6, 9):
                    Pi[c, c] = att_var0
                dx[6] = dx[7] = dx[8] = 0.0
            else:
                e = (2 * x / w, 2 * y / w, 2 * z / w)        # small angle, as the firmware
                for k in range(3):
                    _scalar(Pi, dx, 6 + k, e[k] - dx[6 + k], r_att)
        for r in range(3):
            p[i, r] += dx[r]
            v[i, r] += dx[3 + r]
            ba[i, r] += dx[9 + r]
        d0, d1, d2 = 0.5 * dx[6], 0.5 * dx[7], 0.5 * dx[8]
        if d0 != 0.0 or d1 != 0.0 or d2 != 0.0:
            _qmul_into(q[i], 1.0, d0, d1, d2, q[i])
            # P = Gm P Gm^T, Gm = blockdiag(I6, I - [d]x, I3)
            M[:, :] = Pi
            for c in range(NX):
                M[6, c] = Pi[6, c] + d2 * Pi[7, c] - d1 * Pi[8, c]
                M[7, c] = -d2 * Pi[6, c] + Pi[7, c] + d0 * Pi[8, c]
                M[8, c] = d1 * Pi[6, c] - d0 * Pi[7, c] + Pi[8, c]
            Pi[:, :] = M
            for r in range(NX):
                Pi[r, 6] = M[r, 6] + d2 * M[r, 7] - d1 * M[r, 8]
                Pi[r, 7] = -d2 * M[r, 6] + M[r, 7] + d0 * M[r, 8]
                Pi[r, 8] = d1 * M[r, 6] - d0 * M[r, 7] + M[r, 8]
        _quat_to_mat(q[i], Rm[i])
        _bound(Pi, nx)


class Estimator:
    def __init__(self, cfg, vehicle, rng):
        """vehicle: physics.vehicle.Vehicle. rng: stream "estimator" (the EKF is deterministic; kept for
        the contract)."""
        self.cfg, self.v, self.rng = cfg, vehicle, rng
        self.kind = cfg.sensing
        n = vehicle.n
        self.p, self.vel = np.zeros((n, 3)), np.zeros((n, 3))
        self.q = np.tile([1.0, 0.0, 0.0, 0.0], (n, 1))            # w, x, y, z, body -> world
        self.R = np.tile(np.eye(3), (n, 1, 1))
        self.ba = np.zeros((n, 3))                                   # m/s^2, accelerometer bias estimate, body
        self.P = np.zeros((n, NX, NX))
        self._nx = NX if cfg.ekf_acc_bias else 9
        self._qn = np.array([cfg.ekf_proc_acc_xy, cfg.ekf_proc_acc_z, cfg.ekf_gyro_rp, cfg.ekf_gyro_yaw,
                             cfg.ekf_acc_bias_walk], float)
        self._r_pos = (cfg.uwb_std if cfg.positioning == "uwb" else cfg.ekf_pos_std) ** 2
        self._r_att = cfg.ekf_quat_std ** 2
        self._thrust_axis = cfg.ekf_acc_model == "thrust_axis"
        self._pending = []
        self._kin = None
        self._gyro = None

    def reset(self, kin):
        """Start every module's estimate at the truth kin (Kin), with the firmware's initial covariance."""
        c = self.cfg
        self._kin, self._gyro = kin, np.array(kin.w, float)
        self.p[:], self.vel[:] = kin.pos, kin.vel
        self.q[:] = np.roll(Rotation.from_matrix(kin.R).as_quat(), 1, axis=-1)
        for i in range(self.v.n):
            _quat_to_mat(self.q[i], self.R[i])
        d = np.array([c.ekf_init_pos_xy, c.ekf_init_pos_xy, c.ekf_init_pos_z] + [c.ekf_init_vel] * 3
                     + [c.ekf_init_att] * 3 + [c.ekf_init_acc_bias if self._nx > 9 else 0.0] * 3)
        self.P[:] = np.diag(d ** 2)
        self.ba[:] = 0.0
        self._pending = []

    def predict(self, gyro, acc, dt, kin):
        """IMU propagation over dt s: gyro (N, 3) rad/s and acc (N, 3) m/s^2, body, filtered (Imu.sample).
        kin (truth) is used only by `sensing: truth`."""
        self._flush()
        self._kin, self._gyro = kin, gyro
        if self.kind == "onboard":
            _predict(self.p, self.vel, self.q, self.R, self.ba, self.P, np.asarray(gyro, float),
                     np.asarray(acc, float), float(dt), G, self._qn, self._thrust_axis, self._nx)

    def update_pose(self, i, t_measured, pos, quat_xyzw):
        """Fuse one pose of module i (quat_xyzw None: position only), as if it were current."""
        if self.kind == "onboard":
            self._pending.append((i, pos, quat_xyzw))

    def _flush(self):
        if not self._pending:
            return
        m = self._pending
        self._pending = []
        idx = np.array([x[0] for x in m], np.int64)
        zpos = np.array([x[1] for x in m], float)
        has_q = np.array([x[2] is not None for x in m])
        zq = np.zeros((len(m), 4))
        if has_q.any():
            zq[has_q] = np.roll(np.array([x[2] for x in m if x[2] is not None], float), 1, axis=1)
        _update(self.p, self.vel, self.q, self.R, self.ba, self.P, idx, zpos, zq, has_q, self._r_pos, self._r_att,
                float(self.cfg.ekf_att_reset), float(self.cfg.ekf_init_att) ** 2, self._nx)

    def state(self, i):
        """-> pos (3,) world m, vel (3,) world m/s, R (3, 3) body->world, w (3,) body rad/s."""
        if self.kind == "truth":
            k = self._kin
            return k.pos[i].copy(), k.vel[i].copy(), k.R[i].copy(), k.w[i].copy()
        self._flush()
        return self.p[i].copy(), self.vel[i].copy(), self.R[i].copy(), self._gyro[i].copy()

    def states(self):
        """All modules at once: pos (N, 3), vel (N, 3), R (N, 3, 3), w (N, 3)."""
        if self.kind == "truth":
            k = self._kin
            return np.array(k.pos, float), np.array(k.vel, float), np.array(k.R, float), np.array(k.w, float)
        self._flush()
        return self.p.copy(), self.vel.copy(), self.R.copy(), np.array(self._gyro, float)


# ------------------------------------------------------------------------------------------------ benches
def bench_estimate_jitter(cfg, duration=20.0, settle=2.0):
    """Scorecard 'Positioning-estimate jitter': one module held still in hover (truth static, thrust =
    weight), the full sensing chain at physics_hz, the EKF estimate logged at 100 Hz as in Taffanel 2021.
    value = jitter in Taffanel's metric (RMS of successive 3-D differences, eq. 15), mm; target 0.7 (LH2)
    to 3.9 mm (LH1) through the onboard EKF (Taffanel 2021, Table III, Lighthouse, stationary)."""
    from modular_uav.sensing.bench import drive, hover_truth, taffanel_jitter
    r = drive(cfg, 1, duration, hover_truth(1))
    keep = r["t"] > settle
    est = r["est_pos"][keep, 0]
    return dict(value=1e3 * taffanel_jitter(est), unit="mm",
                series=dict(t=r["t"][keep], est_pos=est, true_pos=r["true_pos"][keep, 0],
                            std_mm=1e3 * est.std(axis=0), positioning=cfg.positioning, band_mm=(0.7, 3.9)))
