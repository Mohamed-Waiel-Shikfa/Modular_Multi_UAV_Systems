"""The composable substep models: one batched pass per physics substep.

Called from PerDrone._physics(nth_drone == 0) (sims/scaling.py), it turns the commanded RPM of
every module into one world-frame wrench per module, and runs every module's sensors and
onboard estimator:

    actuators   cmd RPM -> rotor speed omega, battery, extra rotor loads   (physics/actuators.py)
    aero        omega + air -> thrust, rotor drag, body/cage drag, wakes   (physics/aero.py, jet.py, wind.py)
    connectors  compliant, breakable welds                                 (physics/bushing.py)
    sensing     IMU -> estimator <- delayed positioning                    (sensing/)

Truth is what the engine integrates (Sim.true_state); controllers see the estimate (Sim.state).
The preset resolves the model choices before this object is built.
Frames: world z up; body as upstream; wrench = [F (3), tau (3)] world frame about each CoM, N and N m.
Timing: one call per physics substep, dt = 1 / physics_hz, s.
"""
from dataclasses import dataclass

import numpy as np

from modular_uav.physics.actuators import Actuators
from modular_uav.physics.aero import Aero
from modular_uav.physics.bushing import Bushing
from modular_uav.physics.vehicle import RPM, from_sim
from modular_uav.physics.wind import Wind
from modular_uav.sensing.estimator import Estimator
from modular_uav.sensing.imu import Imu
from modular_uav.sensing.positioning import Positioning
from modular_uav.utils.rng import Rng


@dataclass
class Kin:
    """Truth at the start of a substep (N modules)."""
    t: float              # s, simulated time
    pos: np.ndarray       # (N, 3) world, m (CoM)
    vel: np.ndarray       # (N, 3) world, m/s
    R: np.ndarray         # (N, 3, 3) body -> world
    w: np.ndarray         # (N, 3) body rates, body frame, rad/s
    acc: np.ndarray       # (N, 3) world, m/s^2: finite difference of vel over the last substep


class RealismPhysics:
    def __init__(self, sim, cfg, welds):
        self.cfg = cfg
        self.rng = Rng(cfg.seed)
        self.vehicle = v = from_sim(sim)
        self.act = Actuators(cfg, v, self.rng.stream("actuators")) if cfg.actuators == "crazyflie" else None
        self.aero = Aero(cfg, v, self.rng.stream("aero")) if cfg.aero == "analytic" else None
        self.wind = (Wind(cfg, v.n, self.rng.stream("aero").spawn(2)[0])
                     if self.aero is None and cfg.wind != "off" else None)
        self.bushing = (Bushing(cfg, v, welds, self.rng.stream("bushing"))
                        if cfg.structure == "compliant" else None)
        onboard = cfg.sensing == "onboard"
        self.imu = Imu(cfg, v, self.rng.stream("imu")) if onboard else None
        self.positioning = Positioning(cfg, v, self.rng.stream("positioning")) if onboard else None
        self.estimator = Estimator(cfg, v, self.rng.stream("estimator")) if onboard else None
        self.t, self._vel = 0.0, None
        self.kin = None
        self.wrench = np.zeros((v.n, 6))
        self.diagnostics, self.viz = {}, {}

    def truth(self, pos, vel, R, w, dt):
        """Kin from the engine arrays (copied); acc by finite difference."""
        acc = np.zeros_like(vel) if self._vel is None else (vel - self._vel) / dt
        self._vel = np.array(vel, float)
        return Kin(self.t, np.array(pos, float), self._vel.copy(), np.array(R, float), np.array(w, float), acc)

    def start(self, kin):
        """Before the first step: modules sit at known poses, so the estimators start there (as the
        firmware's does at take-off position)."""
        self.kin = kin
        if self.estimator is not None:
            self.estimator.reset(kin)

    def prepare(self, cmd_rpm, kin, dt):
        """cmd_rpm (N, 4) RPM, kin: Kin, dt: s -> wrench (N, 6) world [F, tau about CoM]."""
        self.kin, v, R = kin, self.vehicle, kin.R
        arms = np.einsum("nij,nrj->nri", R, v.rotor_body)
        rotor_pos = kin.pos[:, None, :] + arms
        if self.act is None:
            omega = cmd_rpm * RPM
            axes = np.broadcast_to(R[:, None, :, 2], arms.shape)
            kf = np.broadcast_to(v.kf[:, None], omega.shape)
            yaw = v.yaw_sign * v.km[:, None] * omega ** 2
            F_extra_body = np.zeros_like(arms)
            tau_extra_body = np.column_stack([np.zeros((v.n, 2)), yaw.sum(axis=1)])
        else:
            omega, omega_dot, v_bat, current = self.act.step(cmd_rpm, dt)
            axes = np.einsum("nij,nrj->nri", R, self.act.tilt)
            kf = self.act.true_kf
            yaw = v.yaw_sign * self.act.true_km * omega ** 2
            F_extra_body, tau_extra_body = self.act.rotor_wrench(omega, omega_dot, kin)

        if self.aero is None:
            thrust, F_rotor, F_body, tau_aero = kf * omega ** 2, np.zeros_like(arms), np.zeros_like(kin.pos), np.zeros_like(kin.pos)
            velocity_at = None
            if self.wind is not None:
                self.wind.step(kin.pos, kin.vel, dt)
                velocity_at = self.wind_velocity
        else:
            thrust, F_rotor, F_body, tau_aero = self.aero.forces(kin, omega, kf, axes, rotor_pos, dt)
            velocity_at = self.aero.velocity_at
        F_r = thrust[..., None] * axes + F_rotor + np.einsum("nij,nrj->nri", R, F_extra_body)
        F = F_r.sum(axis=1) + F_body
        tau = np.cross(arms, F_r).sum(axis=1) + np.einsum("nij,nj->ni", R, tau_extra_body) + tau_aero
        bushing = self.bushing.wrench(kin) if self.bushing is not None else np.zeros_like(self.wrench)
        self.wrench = np.concatenate([F, tau], axis=1) + bushing

        if self.estimator is not None:
            vibration = self.act.vibration_body() if self.act is not None else np.zeros_like(kin.pos)
            gyro, acc = self.imu.sample(kin, vibration, dt)
            self.estimator.predict(gyro, acc, dt, kin)
            for i, t_meas, p, q in self.positioning.poll(kin):
                self.estimator.update_pose(i, t_meas, p, q)

        self.t += dt
        self.diagnostics = {}
        self.viz = {"thrust": thrust, "axes": axes, "rotor_pos": rotor_pos, "yaw": yaw,
                    "aero_force": F_body, "velocity_at": velocity_at, "omega": omega, "kf": kf,
                    "rotor_force": F_rotor, "cmd_rpm": cmd_rpm, "rotor_total": F_r,
                    "wrench": self.wrench, "bushing": bushing}
        if self.act is not None:
            self.diagnostics["v_bat_min"] = float(np.min(v_bat))
            self.viz.update(v_bat=v_bat, current=current)
        if self.bushing is not None:
            self.diagnostics["broken_welds"] = len(self.bushing.broken)
        if self.estimator is not None:
            self.viz.update(gyro=gyro, acc=acc)
        return self.wrench

    def wind_velocity(self, points, t=None):
        return self.wind.at(points)

    def estimate(self, i):
        """What module i believes: pos (3,) world m, vel (3,) world m/s, R (3, 3) body->world, w (3,) body rad/s."""
        return self.estimator.state(i)

    def snap(self, which=None):
        self.bushing.snap(which)
