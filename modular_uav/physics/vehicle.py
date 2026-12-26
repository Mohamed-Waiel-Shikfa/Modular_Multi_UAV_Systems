"""Nominal per-module geometry and coefficients for the realism layer (what a controller believes).

Batched over N modules. Units SI; rotor speed in rad/s (models/drone.py has N/RPM^2:
kf = KF (60 / 2 pi)^2). Body frame (x forward, z up, rotors in the body x-y plane).
Rotor order and reaction-torque signs are the Crazyflie firmware's (models/drone.py): the yaw torque on the body is
sum_r YAW_SIGN[r] km omega_r^2. True per-unit values (manufacturing spread) live in
physics/actuators.py, never here.
"""
from dataclasses import dataclass

import numpy as np

from modular_uav.models.drone import YAW_SIGN, constants

RPM = 2 * np.pi / 60                  # rad/s per RPM


@dataclass(frozen=True)
class Vehicle:
    mass: np.ndarray          # (N,) kg
    J: np.ndarray             # (N, 3, 3) kg m^2, body
    rotor_xy: np.ndarray      # (N, 4, 2) m, body, rotor order of models/drone.py
    yaw_sign: np.ndarray      # (4,) sign of each rotor's reaction yaw torque on the body
    kf: np.ndarray            # (N,) N / (rad/s)^2, nominal thrust coefficient
    km: np.ndarray            # (N,) N m / (rad/s)^2, nominal yaw-moment coefficient
    prop_radius: np.ndarray   # (N,) m
    arm: np.ndarray           # (N,) m, centre to rotor
    scale: np.ndarray         # (N,) Froude scale k (1 = the drone itself)
    rods: tuple               # N arrays (M_i, 2, 3): cage rod endpoints, body frame, m
    rod_radius: np.ndarray    # (N,) m

    @property
    def n(self):
        return len(self.mass)

    @property
    def rotor_body(self):
        """(N, 4, 3) rotor centres in the body frame, m (rotor plane z = 0)."""
        return np.concatenate([self.rotor_xy, np.zeros(self.rotor_xy.shape[:2] + (1,))], axis=2)


def from_sim(sim):
    """Vehicle of every module of a backend Sim (sims/__init__.py interface)."""
    ds = [sim.drone(i) for i in range(len(sim.kinds))]
    types = [sim.mtypes[k] for k in sim.kinds]
    return Vehicle(
        mass=np.array([d.M for d in ds], float),
        J=np.array([np.diag(np.asarray(t.J, float)) if np.ndim(t.J) == 1 else np.asarray(t.J, float) for t in types]),
        rotor_xy=np.array([d.ROTORS for d in ds], float),
        yaw_sign=YAW_SIGN.copy(),
        kf=np.array([d.KF for d in ds], float) / RPM ** 2,
        km=np.array([d.KM for d in ds], float) / RPM ** 2,
        prop_radius=np.array([d.PROP_RADIUS for d in ds], float),
        arm=np.array([d.L for d in ds], float),
        scale=np.array([t.scale for t in types], float),
        rods=tuple(np.asarray(t.rods, float).reshape(-1, 2, 3) for t in types),
        rod_radius=np.array([t.rod_radius for t in types], float),
    )


def bench_vehicle(cfg, n=1, k=1.0, mass=None, J=None, rods=(), rod_radius=0.0):
    """n identical modules around cfg's drone at Froude scale k, without a simulator: for benches and tests.
    mass (kg) and J (kg m^2) of the whole module; None: the bare drone's."""
    d = constants(cfg)
    m = d.mass * k ** 3 if mass is None else mass
    kf = d.KF * k ** 4
    return Vehicle(
        mass=np.full(n, float(m)), J=np.repeat((d.J * k ** 5 if J is None else np.asarray(J, float))[None], n, 0),
        rotor_xy=np.repeat(d.ROTORS[None] * k, n, 0), yaw_sign=YAW_SIGN.copy(), kf=np.full(n, kf / RPM ** 2),
        km=np.full(n, d.KM * k ** 5 / RPM ** 2), prop_radius=np.full(n, d.PROP_RADIUS * k), arm=np.full(n, d.L * k),
        scale=np.full(n, float(k)),
        rods=tuple(np.asarray(rods, float).reshape(-1, 2, 3) for _ in range(n)), rod_radius=np.full(n, float(rod_radius)))
