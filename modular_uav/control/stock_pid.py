"""The stock Crazyflie PID: the "untouched controller" baseline of `task: hover`.

Adapted from DSLPIDControl in gym-pybullet-drones (commit f83fbdd; MIT licence, Copyright (c) 2020
Jacopo Panerati; written at the Dynamic Systems Lab by S. Zhou, J. Xu, T. Du, M. Vukosavljev, C. Ngan
and J. Hou). Gains and structure are unchanged. The mixer follows the rotor order of models/drone.py.

Cascade: position PID -> desired thrust vector -> attitude PID -> motor PWM -> RPM.

The licence of the original:

Copyright (c) 2020 Jacopo Panerati

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
"""
import numpy as np
from scipy.spatial.transform import Rotation

from modular_uav.models.drone import YAW_SIGN

P_POS, I_POS, D_POS = np.array([0.4, 0.4, 1.25]), np.array([0.05, 0.05, 0.05]), np.array([0.2, 0.2, 0.5])
P_ATT, I_ATT, D_ATT = np.array([70000., 70000., 60000.]), np.array([0., 0., 500.]), np.array([20000., 20000., 12000.])
PWM_TO_RPM, RPM_OFFSET = 0.2685, 4070.3
PWM_MIN, PWM_MAX, TORQUE_MAX = 20000, 65535, 3200


class StockPID:
    def __init__(self, drone):
        """drone: one module's coefficients (models/module.coefficients)."""
        self.weight, self.kf = drone.M * drone.G, drone.KF
        x, y = np.sign(drone.ROTORS).T
        self.mixer = np.column_stack([0.5 * y, -0.5 * x, YAW_SIGN])
        self.pos_integral, self.att_integral, self.last_rpy = np.zeros(3), np.zeros(3), np.zeros(3)

    def __call__(self, dt, pos, vel, R, target):
        """pos, vel, target: world, m and m/s; R: body to world -> (4,) RPM. Holds yaw 0."""
        error = target - pos
        self.pos_integral = np.clip(self.pos_integral + error * dt, -2, 2)
        self.pos_integral[2] = np.clip(self.pos_integral[2], -0.15, 0.15)
        force = P_POS * error + I_POS * self.pos_integral - D_POS * vel + [0, 0, self.weight]

        thrust = max(0.0, force @ R[:, 2])
        z = force / np.linalg.norm(force)
        y = np.cross(z, [1.0, 0.0, 0.0])
        y /= np.linalg.norm(y)
        desired = np.column_stack([np.cross(y, z), y, z])

        skew = desired.T @ R - R.T @ desired
        att_error = np.array([skew[2, 1], skew[0, 2], skew[1, 0]])
        rpy = Rotation.from_matrix(R).as_euler("xyz")
        rate, self.last_rpy = (rpy - self.last_rpy) / dt, rpy
        self.att_integral = np.clip(self.att_integral - att_error * dt, [-1, -1, -1500], [1, 1, 1500])
        torque = np.clip(-P_ATT * att_error - D_ATT * rate + I_ATT * self.att_integral, -TORQUE_MAX, TORQUE_MAX)

        pwm = (np.sqrt(thrust / (4 * self.kf)) - RPM_OFFSET) / PWM_TO_RPM + self.mixer @ torque
        return PWM_TO_RPM * np.clip(pwm, PWM_MIN, PWM_MAX) + RPM_OFFSET
