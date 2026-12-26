"""MuJoCo backend. See base.py for the interface and everything the engines share.

One free body per module (inertia, a collision cylinder, the cage rods as capsules, the CF2 meshes as
visuals), an inactive weld per docked pair that snap() switches on, and one contact exclusion per pair
that must not collide. RK4 integrator. On its own, MuJoCo answers a number that is not finite or above 1e10 by starting again
from the first state; that is off, and ends the flight instead. Free-joint angular velocity is already in the body frame.
"""
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from modular_uav.models.drone import MESH_COLORS, MESH_DIR, G
from modular_uav.physics.result import NotFinite
from modular_uav.sims.base import BaseSim

WORLD = """<mujoco model="modules">
  <option integrator="RK4" timestep="{dt}" gravity="0 0 -{g}" density="0" viscosity="0"/>
  <compiler inertiafromgeom="false" autolimits="true" meshdir="{meshes}"/>
  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3" specular="0 0 0"/>
    <rgba haze="0.15 0.25 0.35 1"/>
    <quality shadowsize="2048"/>
  </visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.3 0.5 0.7" rgb2="0 0 0" width="512" height="3072"/>
    <texture name="ground" type="2d" builtin="checker" mark="edge" rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3"
             markrgb="0.8 0.8 0.8" width="300" height="300"/>
    <material name="ground" texture="ground" texuniform="true" texrepeat="5 5" reflectance="0.2"/>
{assets}
  </asset>
  <worldbody>
    <light pos="0 0 3" dir="0 0 -1" directional="true" castshadow="false"/>
    <geom name="floor" type="plane" size="10 10 0.05" material="ground"/>
{bodies}
  </worldbody>
  <equality>
{welds}
  </equality>
  <contact>
{excludes}
  </contact>
</mujoco>"""


def _nums(*values):
    return " ".join(str(v) for v in values)


def _body(i, t, pos, rpy, rods):
    """MJCF of module i of type t. rods: whether the cage collides as rigid rods."""
    w = Rotation.from_euler("xyz", rpy).as_quat(scalar_first=True)
    J = np.diag(t.J)
    parts = [f'<body name="module{i}" pos="{_nums(*pos)}" quat="{_nums(*w)}">', "<freejoint/>",
             f'<inertial pos="0 0 0" mass="{t.mass:.12g}" diaginertia="{J[0]:.12g} {J[1]:.12g} {J[2]:.12g}"/>',
             f'<geom type="cylinder" size="{t.drone.BODY_RADIUS * t.scale:g} {t.drone.BODY_HEIGHT / 2 * t.scale:g}" '
             'rgba="0 0 0 0"/>']
    parts += [f'<geom type="mesh" mesh="cf2_{m}_{t.mesh_scale:g}" rgba="{_nums(*c, 1)}" group="2" contype="0" conaffinity="0"/>'
              for m, c in enumerate(MESH_COLORS)]
    parts += [f'<geom type="capsule" size="{t.rod_radius}" fromto="{_nums(*a, *b)}" rgba="{_nums(*t.color)}"/>'
              for a, b in (t.rods if rods else [])]
    return "    " + "\n      ".join(parts) + "\n    </body>"


def mjcf(sim, starts, rpys, no_contact):
    """The whole world as MJCF text."""
    types = [sim.mtypes[k] for k in sim.kinds]
    rods = sim.cfg.structure != "elastic"             # elastic cages do their own contact (batch/joints.py)
    # relpose = module j's pose in module i's frame: x y z qw qx qy qz
    welds = [f'    <weld body1="module{i}" body2="module{j}" active="false" solref="0.01 1" '
             f'relpose="{_nums(*o, q[3], q[0], q[1], q[2])}"/>' for i, j, o, q in sim.welds]
    return WORLD.format(
        dt=sim.physics_dt, g=G, meshes=MESH_DIR,
        assets="\n".join(f'    <mesh name="cf2_{m}_{k:g}" file="cf2_{m}.obj" scale="{k:g} {k:g} {k:g}"/>'
                         for k in sorted({t.mesh_scale for t in types}) for m in range(len(MESH_COLORS))),
        bodies="\n".join(_body(i, t, starts[i], rpys[i], rods) for i, t in enumerate(types)),
        welds="\n".join(welds),
        excludes="\n".join(f'    <exclude body1="module{i}" body2="module{j}"/>' for i, j in no_contact))


BLOWN_UP = [int(w) for w in (mujoco.mjtWarning.mjWARN_BADQPOS, mujoco.mjtWarning.mjWARN_BADQVEL, mujoco.mjtWarning.mjWARN_BADQACC)]


class Sim(BaseSim):
    def build(self, starts, rpys, no_contact):
        self.model = mujoco.MjModel.from_xml_string(mjcf(self, starts, rpys, no_contact))
        self.model.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_AUTORESET
        self.data = mujoco.MjData(self.model)
        self._warnings = self.data.warning.number      # a view: how often MuJoCo warned, per kind
        self.bodies = np.array([self.model.body(f"module{i}").id for i in range(self.n)])
        joints = self.model.body_jntadr[self.bodies]
        self._qpos = self.model.jnt_qposadr[joints][:, None] + np.arange(7)
        self._qvel = self.model.jnt_dofadr[joints][:, None] + np.arange(6)
        mujoco.mj_forward(self.model, self.data)
        if self.cfg.gui or self.cfg.record:
            from modular_uav.sims.mujoco_view import View
            self.view = View(self, starts)

    def read(self):
        q, v = self.data.qpos[self._qpos], self.data.qvel[self._qvel]
        return q[:, :3], q[:, [4, 5, 6, 3]], v[:, :3], v[:, 3:]

    def apply(self, wrench):
        self.data.xfrc_applied[self.bodies] = wrench

    def advance(self):
        mujoco.mj_step(self.model, self.data)
        if self._warnings[BLOWN_UP].any():
            raise NotFinite

    def weld(self, n):
        self.data.eq_active[n] = 1

    def set_attitude(self, i, R):
        self.data.qpos[self._qpos[i, 3:]] = Rotation.from_matrix(R).as_quat(scalar_first=True)
        self.data.qvel[self._qvel[i, 3:]] = 0
        mujoco.mj_forward(self.model, self.data)
        self._refresh()

    def put(self, pos, quat, vel, w):
        self.data.qpos[self._qpos] = np.hstack([pos, quat[:, [3, 0, 1, 2]]])
        self.data.qvel[self._qvel] = np.hstack([vel, w])
        mujoco.mj_forward(self.model, self.data)

    def disconnect(self):
        pass                                          # model and data are garbage collected
