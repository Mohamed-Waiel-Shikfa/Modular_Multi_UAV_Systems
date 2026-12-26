"""PyBullet backend. See base.py for the interface and everything the engines share.

One body per module, loaded from a URDF generated per module type (inertia, a collision cylinder, the
cage rods as cylinders, the CF2 meshes as visuals), and a fixed joint per docked pair, created by
snap(). PyBullet reports angular velocity in the world frame; read() turns it into body rates.
"""
import hashlib
import os
import tempfile
from pathlib import Path

import numpy as np
import pybullet as p
import pybullet_data
from scipy.spatial.transform import Rotation

from modular_uav.models.drone import MESH_COLORS, MESH_DIR, G
from modular_uav.sims.base import BaseSim


def urdf(t, rods=True):
    """Write the URDF of module type t (cached by content) and return its path. rods: whether the cage
    is part of the rigid body."""
    k, J = t.mesh_scale, np.diag(t.J)
    cylinder = f'<cylinder radius="{t.drone.BODY_RADIUS * t.scale:g}" length="{t.drone.BODY_HEIGHT * t.scale:g}"/>'
    parts = [f'<inertial><mass value="{t.mass:.12g}"/><inertia ixx="{J[0]:.12g}" iyy="{J[1]:.12g}" izz="{J[2]:.12g}" '
             'ixy="0" ixz="0" iyz="0"/></inertial>',
             f"<collision><geometry>{cylinder}</geometry></collision>"]
    parts += [f'<visual><geometry><mesh filename="{MESH_DIR / f"cf2_{m}.obj"}" scale="{k:g} {k:g} {k:g}"/></geometry>'
              f'<material name="cf2_{m}"><color rgba="{r} {g} {b} 1"/></material></visual>'
              for m, (r, g, b) in enumerate(MESH_COLORS)]
    cage_color = " ".join(f"{c:g}" for c in t.color)
    for a, b in (t.rods if rods else []):
        length, mid = np.linalg.norm(b - a), (a + b) / 2
        u = (b - a) / length
        pitch, yaw = np.arccos(np.clip(u[2], -1, 1)), np.arctan2(u[1], u[0])       # Rz(yaw) Ry(pitch) z = u
        shape = (f'<origin rpy="0 {pitch:.6f} {yaw:.6f}" xyz="{mid[0]:.6f} {mid[1]:.6f} {mid[2]:.6f}"/>'
                 f'<geometry><cylinder radius="{t.rod_radius}" length="{length:.6f}"/></geometry>')
        parts += [f'<visual>{shape}<material name="cage"><color rgba="{cage_color}"/></material></visual>',
                  f"<collision>{shape}</collision>"]
    text = (f'<?xml version="1.0"?>\n<robot name="{t.name}">\n  <link name="module">\n    '
            + "\n    ".join(parts) + "\n  </link>\n</robot>\n")
    path = Path(tempfile.gettempdir()) / "modular_uav" / f"{t.name}_{hashlib.sha1(text.encode()).hexdigest()[:10]}.urdf"
    if not path.exists():
        path.parent.mkdir(exist_ok=True)
        partial = path.with_suffix(f".{os.getpid()}")     # parallel runs may write the same type at once
        partial.write_text(text)
        partial.replace(path)
    return path


class Sim(BaseSim):
    client = None

    def build(self, starts, rpys, no_contact):
        cfg = self.cfg
        self.client = c = p.connect(p.GUI if cfg.gui else p.DIRECT)
        p.setGravity(0, 0, -G, physicsClientId=c)
        p.setTimeStep(self.physics_dt, physicsClientId=c)
        p.loadURDF(os.path.join(pybullet_data.getDataPath(), "plane.urdf"), physicsClientId=c)
        files = {k: str(urdf(t, rods=cfg.structure != "elastic")) for k, t in self.mtypes.items()}
        self.bodies = [p.loadURDF(files[k], x.tolist(), Rotation.from_euler("xyz", rpy).as_quat().tolist(),
                                  flags=p.URDF_USE_INERTIA_FROM_FILE, physicsClientId=c)
                       for k, x, rpy in zip(self.kinds, starts, rpys)]
        for body in self.bodies:                              # PyBullet damps every body unless told not to
            p.changeDynamics(body, -1, linearDamping=0, angularDamping=0, physicsClientId=c)
        for i, j in no_contact:
            p.setCollisionFilterPair(self.bodies[i], self.bodies[j], -1, -1, 0, physicsClientId=c)
        if cfg.gui:
            from modular_uav.sims.pybullet_view import View
            self.view = View(self, starts)

    def read(self):
        poses = [p.getBasePositionAndOrientation(b, physicsClientId=self.client) for b in self.bodies]
        twists = [p.getBaseVelocity(b, physicsClientId=self.client) for b in self.bodies]
        pos, quat = (np.array(x) for x in zip(*poses))
        vel, w_world = (np.array(x) for x in zip(*twists))
        return pos, quat, vel, np.einsum("nji,nj->ni", Rotation.from_quat(quat).as_matrix(), w_world)

    def apply(self, wrench):
        for body, x, W in zip(self.bodies, self.pos.tolist(), wrench.tolist()):
            p.applyExternalForce(body, -1, W[:3], x, p.WORLD_FRAME, physicsClientId=self.client)
            p.applyExternalTorque(body, -1, W[3:], p.WORLD_FRAME, physicsClientId=self.client)

    def advance(self):
        p.stepSimulation(physicsClientId=self.client)

    def weld(self, n):
        i, j, offset, quat = self.welds[n]
        p.createConstraint(self.bodies[i], -1, self.bodies[j], -1, p.JOINT_FIXED, [0, 0, 0],
                           parentFramePosition=list(offset), childFramePosition=[0, 0, 0],
                           parentFrameOrientation=list(quat), physicsClientId=self.client)

    def set_attitude(self, i, R):
        p.resetBasePositionAndOrientation(self.bodies[i], self.pos[i].tolist(),
                                          Rotation.from_matrix(R).as_quat().tolist(), physicsClientId=self.client)
        p.resetBaseVelocity(self.bodies[i], self.vel[i].tolist(), [0, 0, 0], physicsClientId=self.client)
        self._refresh()

    def put(self, pos, quat, vel, w):
        turning = Rotation.from_quat(quat).apply(w)
        for body, x, q, v, u in zip(self.bodies, pos.tolist(), quat.tolist(), vel.tolist(), turning.tolist()):
            p.resetBasePositionAndOrientation(body, x, q, physicsClientId=self.client)
            p.resetBaseVelocity(body, v, u, physicsClientId=self.client)

    def disconnect(self):
        if self.client is not None and p.isConnected(self.client):
            p.disconnect(physicsClientId=self.client)
