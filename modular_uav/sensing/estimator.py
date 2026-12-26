"""Per-module onboard state estimator. Level L1.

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

Controllers read pos, vel (world), R (body -> world) and w = the filtered gyro (body), which is what the
firmware's rate controller uses. `sensing: truth` gives them the true state (no estimation error).
This file has the filter's settings and its start; batch/sensors.py has the step.
"""
import numpy as np
from scipy.spatial.transform import Rotation

NX = 12  # dp, dv, dtheta, dba


class Estimator:
    def __init__(self, cfg, vehicle, pos, vel, R):
        """Every module starts at the truth, pos (N, 3) m, vel (N, 3) m/s and R (N, 3, 3), with the firmware's initial covariance."""
        c, n = cfg, vehicle.n
        self.p, self.vel, self.R = np.array(pos, float), np.array(vel, float), np.array(R, float)
        self.q = Rotation.from_matrix(R).as_quat()          # x, y, z, w, body -> world
        self.ba = np.zeros((n, 3))                          # m/s^2, accelerometer bias estimate, body
        self._nx = NX if c.ekf_acc_bias else 9
        d = np.array([c.ekf_init_pos_xy, c.ekf_init_pos_xy, c.ekf_init_pos_z] + [c.ekf_init_vel] * 3 + [c.ekf_init_att] * 3
                     + [c.ekf_init_acc_bias if self._nx > 9 else 0.0] * 3)
        self.P = np.repeat(np.diag(d ** 2)[None], n, 0)
        self._qn = np.array([c.ekf_proc_acc_xy, c.ekf_proc_acc_z, c.ekf_gyro_rp, c.ekf_gyro_yaw, c.ekf_acc_bias_walk], float)
        self._r_pos = (c.uwb_std if c.positioning == "uwb" else c.ekf_pos_std) ** 2
        self._r_att = c.ekf_quat_std ** 2
        self._thrust_axis = c.ekf_acc_model == "thrust_axis"
