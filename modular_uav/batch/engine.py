"""MuJoCo on the card (MuJoCo Warp), for the flights of a batch whose modules it moves: those with rigid or compliant welds, where
cages touch and joints hold. Flights with cages that bend do their own (cages.py, joints.py). Single precision."""
import mujoco
import numpy as np
import warp as wp

from modular_uav.batch.joints import Latches
from modular_uav.batch.stiff import RIGID
from modular_uav.batch.tables import Bodies, f8, quat, v3
from modular_uav.sims.mujoco_sim import mjcf


@wp.kernel
def hand_over(b: Bodies, l: Latches, flights: wp.array(dtype=int), first: wp.array(dtype=int), how: wp.array(dtype=int), qpos: wp.array2d(dtype=float),
              qvel: wp.array2d(dtype=float), load: wp.array2d(dtype=wp.spatial_vectorf), active: wp.array2d(dtype=bool)):
    """State and loads of our modules into MuJoCo's worlds, and the welds that are closed."""
    world, n = wp.tid()
    f = flights[world]
    i = first[f] + n
    for k in range(3):
        qpos[world, 7 * n + k] = float(b.pos[i][k])
        qpos[world, 7 * n + 4 + k] = float(b.q[i][k])
        qvel[world, 6 * n + k] = float(b.vel[i][k])
        qvel[world, 6 * n + 3 + k] = float(b.w[i][k])
    qpos[world, 7 * n + 3] = float(b.q[i][3])
    F, T = b.force[i], b.torque[i]
    load[world, n + 1] = wp.spatial_vectorf(float(F[0]), float(F[1]), float(F[2]), float(T[0]), float(T[1]), float(T[2]))
    if n == 0:
        for k in range(l.first[f], l.first[f + 1]):
            active[world, k - l.first[f]] = l.closed[k] == 1 and how[f] == RIGID


@wp.kernel
def take_back(b: Bodies, flights: wp.array(dtype=int), first: wp.array(dtype=int), qpos: wp.array2d(dtype=float), qvel: wp.array2d(dtype=float)):
    world, n = wp.tid()
    i, p, v = first[flights[world]] + n, 7 * n, 6 * n
    b.pos[i] = v3(f8(qpos[world, p]), f8(qpos[world, p + 1]), f8(qpos[world, p + 2]))
    b.q[i] = wp.normalize(quat(f8(qpos[world, p + 4]), f8(qpos[world, p + 5]), f8(qpos[world, p + 6]), f8(qpos[world, p + 3])))
    b.vel[i] = v3(f8(qvel[world, v]), f8(qvel[world, v + 1]), f8(qvel[world, v + 2]))
    b.w[i] = v3(f8(qvel[world, v + 3]), f8(qvel[world, v + 4]), f8(qvel[world, v + 5]))


class MuJoCo:
    """MuJoCo Warp for the flights of one structure: it moves the modules, and holds what is welded or touches."""

    def __init__(self, plan, flights):
        import mujoco_warp
        self.warp, starts, rpys = mujoco_warp, plan.pos, np.zeros((plan.n, 3))
        rpys[:, 2] = 2 * np.arctan2(plan.quat[:, 2], plan.quat[:, 3])
        model = mujoco.MjModel.from_xml_string(mjcf(plan, starts, rpys, plan.start[2]))
        data = mujoco.MjData(model)
        data.qpos[2::7] -= data.qpos[2::7].min() - 0.0                                     # everything half in the ground: the most it can touch
        mujoco.mj_forward(model, data)
        contacts = 2 * data.ncon + 16
        mujoco.mj_resetData(model, data)
        mujoco.mj_forward(model, data)
        self.flights, self.n = wp.array(flights, dtype=int), plan.n
        self.model = mujoco_warp.put_model(model)
        self.data = mujoco_warp.put_data(model, data, nworld=len(flights), nconmax=contacts, njmax=4 * contacts + 6 * len(plan.welds))

    def step(self, run, b, l, first, how):
        d, dim = self.data, (self.flights.shape[0], self.n)
        run(hand_over, dim, b, l, self.flights, first, how, d.qpos, d.qvel, d.xfrc_applied, d.eq_active)
        self.warp.step(self.model, d)
        run(take_back, dim, b, self.flights, first, d.qpos, d.qvel)


