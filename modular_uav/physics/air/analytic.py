"""Aerodynamics, `aero: analytic`: per-rotor inflow thrust, rotor drag, ground/ceiling effect,
inter-rotor jets with transport delay and wake turbulence (physics/air/jet.py), body and cage drag, ambient
wind (physics/air/wind.py). `aero: none` keeps thrust = kf omega^2 and nothing else.

Level: L1 (quasi-steady closed form, measured constants). Frames: world z up; body (rotor
plane z = 0). Units SI; rotor speed rad/s. Equations, parameters and sources: docs/dev/realism/aero.md.

This file has what is known before the flight; batch/air.py has the step. Per substep, for all modules:
  1. ambient wind at every module (batch/air.py), jets of every other module at every receiving point
     (rotor centres, frame centres, cage-rod segments) from the delayed source history, wake turbulence
     (Ornstein-Uhlenbeck per point with the jet's turbulence statistics);
  2. per rotor: airspeed V = v_rotor - u_air (v_rotor = v + R (w x r)); axial V_c = V . a, edgewise V_e;
     thrust from blade-element momentum theory at fixed omega (below), times the ground/ceiling gain;
     rotor drag (H force) -k_d omega V_e and flapping moment -k_flap omega (a x V) (RotorPy);
  3. frame drag (flat plate, C_D 1.18) and cage-rod drag (cylinder, normal component only) from the
     relative air at each point: partial overlap of a jet gives a torque;
  4. the rotor thrusts, centres and axes go into the jet history (they leave as wakes).
A module's own jets load its own cage rods (cage blockage) but not its own rotors or frame (the
measured kf already contains those; Epps 2022: no rotor-rotor interaction beyond x/D > 1).

Thrust at fixed omega (uniform inflow, one blade parameter b = sigma a / 4):
    C_T = b (theta (1 + 1.5 mu^2) - lambda_c - lambda_i),  lambda_c = V_c / (omega R),  mu = V_e / (omega R)
    lambda_i = lambda_h f(lambda_c / lambda_h) / sqrt(1 + (mu / lambda_h)^2),  lambda_h = sqrt(C_T / 2)
    f: climb -x/2 + sqrt(x^2/4 + 1); vortex ring state (-2 < x < 0) Leishman's empirical curve / 1.15
       (normalised so f(0) = 1); windmill (x <= -2) -x/2 - sqrt(x^2/4 - 1)
    theta from hover: C_T0 = kf / (rho A R^2), theta = C_T0 / b + sqrt(C_T0 / 2)
  so with zero inflow T = kf omega^2 exactly (the controllers' nominal model), and T = kf omega^2 C_T / C_T0.
"""
from dataclasses import replace

import numpy as np

from modular_uav.models.drone import G
from modular_uav.physics.air import jet as J
from modular_uav.physics.air.wind import Wind


def sanchez_cuevas(zh, spacing, kb):
    """Sanchez-Cuevas, Heredia and Ollero 2017 multirotor ground-effect term D(z/r), T/T_inf = 1 / (1 - D).
    spacing = rotor distance / r (Carter 2021: 3.9 for a Crazyflie); fountain term at spacing / sqrt(2)."""
    d2, b2, z2 = spacing ** 2, spacing ** 2 / 2, 4 * zh ** 2
    return (1 / (16 * zh ** 2) + zh / (d2 + z2) ** 1.5 + 0.5 * zh / (2 * d2 + z2) ** 1.5
            + 2 * kb * zh / (b2 + z2) ** 1.5)


def _rod_segments(v, nseg):
    """Cage rods cut into nseg pieces: midpoints (S, 3) body, unit directions (S, 3) body, lengths (S,),
    radii (S,), owner module (S,)."""
    mids, dirs, lens, rads, own = [], [], [], [], []
    for i, rods in enumerate(v.rods):
        for a, b in np.asarray(rods, float).reshape(-1, 2, 3):
            L = np.linalg.norm(b - a)
            if L <= 0:
                continue
            t = (np.arange(nseg) + 0.5) / nseg
            mids.append(a[None] + t[:, None] * (b - a)[None])
            dirs.append(np.repeat(((b - a) / L)[None], nseg, 0))
            lens.append(np.full(nseg, L / nseg))
            rads.append(np.full(nseg, v.rod_radius[i]))
            own.append(np.full(nseg, i))
    if not mids:
        return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros(0), np.zeros(0), np.zeros(0, np.int64)
    return (np.concatenate(mids), np.concatenate(dirs), np.concatenate(lens), np.concatenate(rads),
            np.concatenate(own).astype(np.int64))


class Aero:
    def __init__(self, cfg, vehicle, rng):
        """rng: np.random.Generator (stream "aero"). Child generators (wind, wake turbulence) are spawned
        from it deterministically, so turning one effect off never changes the other's draws."""
        self.cfg = cfg
        n, k = vehicle.n, np.asarray(vehicle.scale, float)
        wind_rng, turb_rng = rng.spawn(2)
        self.length = cfg.jet_length * k                              # m, Kiran's l, Froude-scaled (derived)
        self.radius = np.asarray(vehicle.prop_radius, float)
        size = np.round(self.radius / self.length, 9).tolist()
        tables = {x: J.delay_table(x, cfg) for x in set(size)}
        self.travel = [tables[x] for x in size]                       # (step, travel times) of each module's jet
        self.kd = cfg.aero_rotor_drag_kd * k ** 3                     # Froude: force ~ k^3, omega v ~ k^0
        self.kflap = cfg.aero_flap_k * k ** 4
        self.frame_area = np.asarray(cfg.drag_frame_area, float)[None] * (k ** 2)[:, None]   # (N, 3) m^2, body axes
        # pieces of the rods of stiff cages; elastic ones sample the air where they are bent to (batch/cages.py)
        self.rods = _rod_segments(replace(vehicle, rods=()) if cfg.structure == "elastic" else vehicle, max(int(cfg.drag_rod_segments), 1))
        self.wind = Wind(cfg, wind_rng)
        self.turb = turb_rng.standard_normal((5 * n + len(self.rods[0]), 3))       # unit OU states of rotors, frames, rods: stationary start
        self.push = np.asarray(vehicle.mass, float) * G               # N, what the jets begin with
