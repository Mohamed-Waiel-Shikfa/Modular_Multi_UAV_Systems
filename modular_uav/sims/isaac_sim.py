"""Isaac Sim backend (PhysX). See base.py for the interface and everything the engines share.

Isaac Sim needs its own Python, so it runs in its own process: isaac_server.py builds the world and steps it, and
this class sends it one request per physics step through a pipe. PhysX integrates in single precision, semi-implicit
Euler, on the CPU: for one flight that is several times faster than its GPU mode (docs/dev/engines.md). There is no
window; watch the replay instead. PhysX reports angular velocity in the world frame; read() turns it into body rates.
"""
import json
import struct
import subprocess
import tempfile
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from modular_uav.models.drone import G
from modular_uav.physics.result import NotFinite
from modular_uav.sims import isaac_python
from modular_uav.sims.base import BaseSim

SERVER = Path(__file__).with_name("isaac_server.py")


def shapes(t, rods):
    """Collision shapes of module type t in its body frame, axis along the shape's own z: m, and x y z w."""
    out = [dict(kind="Cylinder", radius=t.drone.BODY_RADIUS * t.scale, height=t.drone.BODY_HEIGHT * t.scale,
                pos=[0, 0, 0], quat=[0, 0, 0, 1])]
    for a, b in (t.rods if rods else []):
        length = np.linalg.norm(b - a)
        u = (b - a) / length
        turn = Rotation.from_euler("ZY", [np.arctan2(u[1], u[0]), np.arccos(np.clip(u[2], -1, 1))])       # z -> u
        out.append(dict(kind="Capsule", radius=t.rod_radius, height=length, pos=((a + b) / 2).tolist(),
                        quat=turn.as_quat().tolist()))
    return out


def world(sim, starts, rpys, no_contact):
    """Everything isaac_server.py needs, ready for JSON. m, kg, kg m^2, s; quaternions x y z w."""
    rods = sim.cfg.structure != "elastic"             # elastic cages do their own contact (batch/joints.py)
    types = {k: dict(mass=t.mass, inertia=np.diag(t.J).tolist(), shapes=shapes(t, rods)) for k, t in sim.mtypes.items()}
    return dict(dt=sim.physics_dt, gravity=G, no_contact=[[int(i), int(j)] for i, j in no_contact],
                bodies=[dict(types[k], pos=x.tolist(), quat=Rotation.from_euler("xyz", rpy).as_quat().tolist())
                        for k, x, rpy in zip(sim.kinds, starts, rpys)],
                welds=[dict(i=int(i), j=int(j), pos=np.asarray(o, float).tolist(), quat=np.asarray(q, float).tolist())
                       for i, j, o, q in sim.welds])


class Sim(BaseSim):
    server = None

    def build(self, starts, rpys, no_contact):
        self.folder = tempfile.TemporaryDirectory(prefix="modular_uav_isaac_")          # Kit's caches, and its log
        self.log = Path(self.folder.name) / "server.log"
        with self.log.open("w") as log:
            self.server = subprocess.Popen([isaac_python(), SERVER, self.folder.name],
                                           stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log)
        self._send(json.dumps(world(self, starts, rpys, no_contact)).encode() + b"\n")
        self.integrates = json.loads(self.server.stdout.readline() or self._failed())   # mass, inertia, damping
        self._receive()

    def _send(self, request):
        try:
            self.server.stdin.write(request)
            self.server.stdin.flush()
        except BrokenPipeError:
            self._failed()

    def _receive(self):
        data = self.server.stdout.read(52 * self.n)
        if len(data) < 52 * self.n:
            self._failed()
        self.bodies = np.frombuffer(data, np.float32).reshape(self.n, 13).astype(float)

    def _failed(self):
        self.server.wait()
        tail = "\n".join(self.log.read_text(errors="replace").splitlines()[-15:])
        raise RuntimeError(f"Isaac Sim stopped (exit {self.server.returncode}). The end of its log:\n{tail}")

    def read(self):
        pos, quat, vel, w_world = np.split(self.bodies, [3, 7, 10], axis=1)
        return pos, quat, vel, np.einsum("nji,nj->ni", Rotation.from_quat(quat).as_matrix(), w_world)

    def apply(self, wrench):
        if np.abs(wrench).max() > np.finfo(np.float32).max:      # infinite in PhysX, which then ignores it
            raise NotFinite
        self.wrench = wrench

    def advance(self):
        self._send(b"s" + self.wrench.tobytes())
        self._receive()

    def weld(self, n):
        self._send(b"w" + struct.pack("<i", n))
        self._receive()

    def set_attitude(self, i, R):
        pose = np.hstack([self.pos[i], Rotation.from_matrix(R).as_quat(), self.vel[i], np.zeros(3)])
        self._send(b"p" + struct.pack("<i", i) + pose.tobytes())
        self._receive()
        self._refresh()

    def put(self, pos, quat, vel, w):
        states = np.hstack([pos, quat, vel, Rotation.from_quat(quat).apply(w)])
        for i, state in enumerate(states):
            self._send(b"p" + struct.pack("<i", i) + state.tobytes())
            self._receive()

    def disconnect(self):
        if self.server is not None:
            self.server.stdin.close()                 # its loop ends when the pipe does
            self.server.wait()
            self.server.stdout.close()
            self.folder.cleanup()
            self.server = None
