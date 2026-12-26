"""The cages of all modules, as nodes joined by straight pieces of rod. Level: L1. batch/cages.py moves and bends them.

Every cage hangs on its drone. The drone is the body the engine moves: rotors, IMU and positioning sit on it, so its
pose, velocity and acceleration are theirs. Relative to the drone the cage takes the shape

    r = nodes + shape q          (body frame, m), with q the modes of elastic.py

so with the drone at p, turned by R and moving at v, w, a node is at p + R r and moves at v + w x R r + R shape q'.
All forces on a cage are collected per module, as a wrench on the module and as a load on the modes. `bend` turns the
load into new q, and returns the cage's inertia to the drone: the recoil -coupling q'' (elastic.py). The recoil is
internal, so it moves drone and cage against each other and leaves their momentum alone.

Nodes of all modules are rows of one table, whatever the cages, so mixed structures cost no more than equal ones.
"""
from typing import NamedTuple

import numpy as np

from modular_uav.physics.structure.elastic import BeamModel


class Frames(NamedTuple):
    """What does not change in a flight. N modules, P nodes and S pieces of rod in all, m modes."""
    first: np.ndarray          # (N + 1,) nodes of module i: first[i] to first[i + 1]
    row: np.ndarray            # (P,) row of each node in the tables below, which hold every kind of cage once
    nodes: np.ndarray          # (rows, 3) m, body frame, at rest
    shape: np.ndarray          # (rows, 3, m) displacement per unit of q
    mass_shape: np.ndarray     # (rows, 3, m) kg, the cage's mass matrix times the modes: load of a node's acceleration
    rods: np.ndarray           # (S, 2) nodes at the ends of each piece
    owner: np.ndarray          # (S,) module of each piece
    first_rod: np.ndarray      # (N + 1,)
    length: np.ndarray         # (S,) m, at rest
    radius: np.ndarray         # (N,) m, of the rods
    span: np.ndarray           # (N,) m, size of the cage
    mass: np.ndarray           # (N,) kg, module
    J: np.ndarray              # (N, 3) kg m^2, module, body axes
    coupling: np.ndarray       # (N, 6, m) momentum of the cage per unit of q', body frame
    omega: np.ndarray          # (N, m) rad/s
    damping: float


class Cages:
    def __init__(self, types, cfg, elastic):
        """types: the ModuleType of every module. elastic: cages bend; else the nodes are fixed to the drones."""
        kinds = {id(t): t for t in types}
        self.models = {key: BeamModel(t, cfg) if elastic and t.rods else None for key, t in kinds.items()}
        self.of = [self.models[id(t)] for t in types]
        modes = max((len(m.omega) for m in self.models.values() if m), default=0)

        def padded(x):                                       # kinds with fewer modes: the rest never move
            return np.concatenate([x, np.zeros((*x.shape[:-1], modes - x.shape[-1]))], axis=-1)

        start, tables, pieces = {}, [], {}
        for key, t in kinds.items():
            model, ends = self.models[key], np.array(t.rods).reshape(-1, 3)
            start[key] = sum(len(x[0]) for x in tables)
            if model:
                n = model.cage_nodes
                tables.append((model.nodes[:n], padded(model.translation[:n]), padded(model.mass_shape[:n])))
                pieces[key] = model.segments
            else:
                still = np.zeros((len(ends), 3, modes))
                tables.append((ends, still, still))
                pieces[key] = np.arange(len(ends)).reshape(-1, 2)
        nodes, shape, mass_shape = (np.concatenate(x) for x in zip(*tables))
        count = [len(m.nodes[:m.cage_nodes]) if m else 2 * len(t.rods) for m, t in zip(self.of, types)]
        first = np.cumsum([0, *count])
        rods = [pieces[id(t)] + a for t, a in zip(types, first)]
        row = np.concatenate([start[id(t)] + np.arange(n) for t, n in zip(types, count)]).astype(np.int64)
        all_rods = np.concatenate(rods)
        ends = nodes[row][all_rods]
        self.rods = rods                                     # per module, for the viewers
        self.frames = Frames(
            first=first, row=row, nodes=nodes, shape=shape, mass_shape=mass_shape, rods=all_rods,
            owner=np.repeat(np.arange(len(types)), [len(x) for x in rods]),
            first_rod=np.cumsum([0, *(len(x) for x in rods)]),
            length=np.linalg.norm(ends[:, 1] - ends[:, 0], axis=1),
            radius=np.array([t.rod_radius for t in types], float),
            span=np.array([np.ptp(t.vertices, axis=0).max() if len(t.vertices) else 1.0 for t in types]),
            mass=np.array([t.mass for t in types], float), J=np.array([np.diag(t.J) for t in types], float),
            coupling=np.array([padded(m.coupling) if m else np.zeros((6, modes)) for m in self.of]),
            omega=np.array([np.r_[m.omega if m else [], np.ones(modes - (len(m.omega) if m else 0))] for m in self.of]),
            damping=float(cfg.elastic_damping))
