"""PyBullet backend: upstream gym-pybullet-drones, extended by subclassing only.

CagedAviary(PerDrone, CtrlAviary) changes, all from the config:
  - the module model: one URDF per module type, generated at run time from the upstream
    cf2x.urdf: the type's mass, inertia and cage rods, the drone scaled by its Froude scale k, and
    the CF2X drawn from the seven coloured CF2 meshes MuJoCo uses (the upstream cf2.dae renders
    black). drone_model stays DroneModel.CF2X, so every CF2X branch upstream (mixer, torques, PID)
    applies; drones whose type differs from drone 0's are reloaded with their own URDF;
  - per-drone coefficients and RPM limits (sims/scaling.py); identical to upstream for k = 1;
  - _downwash: `original` calls the upstream method; `regularised` uses physics/downwash.py.
Sim wraps it in the backend interface used by the tasks (see sims/__init__.py).

PyBullet: quaternion x, y, z, w; ang_v in the world frame; prop links mirrored in y
relative to MuJoCo's _physics(), hence the ROTORS table below.
"""
import hashlib
import re
import tempfile
import time
from importlib.resources import files
from pathlib import Path

import numpy as np
import pybullet as p
from scipy.spatial.transform import Rotation

from gym_pybullet_drones.envs.CtrlAviary import CtrlAviary
from gym_pybullet_drones.utils.enums import DroneModel, Physics

from modular_uav.models import cage
from modular_uav.sims import explicit_drag, upstream_aero
from modular_uav.sims.scaling import PerDrone
from modular_uav.utils.utils import sync

PHYSICS = {"base": Physics.PYB, "gnd": Physics.PYB_GND, "drag": Physics.PYB_DRAG, "dw": Physics.PYB_DW,
           "gnd_drag_dw": Physics.PYB_GND_DRAG_DW}
ASSETS = Path(str(files("gym_pybullet_drones") / "assets"))
CF2_OBJ = Path(str(files("multi_drone_mujoco") / "assets" / "cf2"))
# the seven CF2 mesh parts and their MuJoCo-drones-gym material colours (base_aviary.py)
CF2_PARTS = [(0.792, 0.820, 0.933), (0.109, 0.184, 0.0), (0.969, 0.878, 0.6), (0.631, 0.659, 0.678),
             (0.898, 0.898, 0.898), (0.102, 0.102, 0.102), (1, 1, 1)]
DITHER = np.random.default_rng(0).uniform(-0.5, 0.5, (8, 3))   # colour bar swatch points, x swatch size
POINTS_PER_SEG = 4          # isoline drawn as dots: PyBullet has one call for many points, not lines


def caged_urdf(mtype, elastic=False):
    """Write the URDF of a module type (cached by content) and return its absolute path."""
    src = (ASSETS / "cf2x.urdf").read_text()
    old = ('<mass value="0.027"/>\n'
           '      <inertia ixx="1.4e-5" ixy="0.0" ixz="0.0" iyy="1.4e-5" iyz="0.0" izz="2.17e-5"/>')
    assert old in src and cage.CF2X["mass"] == 0.027, "upstream cf2x.urdf inertial changed: update pybullet_sim.caged_urdf"
    k, J = mtype.scale, np.diag(mtype.J)
    new = (f'<!-- CF2X at scale {k:g} + {1000 * mtype.cage_mass:g} g {mtype.name} cage (models/module.py) -->\n'
           f'      <mass value="{mtype.mass:g}"/>\n'
           f'      <inertia ixx="{J[0]:.6e}" ixy="0.0" ixz="0.0" iyy="{J[1]:.6e}" iyz="0.0" izz="{J[2]:.6e}"/>')
    rgba = " ".join(f"{c:g}" for c in mtype.color)
    rods = f"\n    <!-- {mtype.name} cage: {len(mtype.rods)} rods -->\n"
    for a, b in ([] if elastic else mtype.rods):
        u = b - a
        length = np.linalg.norm(u)
        u, mid = u / length, (a + b) / 2
        pitch, yaw = np.arccos(np.clip(u[2], -1, 1)), np.arctan2(u[1], u[0])   # Rz(yaw) Ry(pitch) z = u
        origin = f'<origin rpy="0 {pitch:.6f} {yaw:.6f}" xyz="{mid[0]:.6f} {mid[1]:.6f} {mid[2]:.6f}"/>'
        geom = f'<geometry><cylinder radius="{mtype.rod_radius}" length="{length:.6f}"/></geometry>'
        rods += (f'    <visual>{origin}{geom}<material name="cage"><color rgba="{rgba}"/></material></visual>\n'
                 f'    <collision>{origin}{geom}</collision>\n')
    parts = [f'    <visual><origin rpy="0 0 0" xyz="0 0 0"/><geometry><mesh filename="{CF2_OBJ / f"cf2_{i}.obj"}" '
             f'scale="{k:g} {k:g} {k:g}"/></geometry><material name="cf2_{i}"><color rgba="{r} {g} {b} 1"/>'
             f'</material></visual>\n' for i, (r, g, b) in enumerate(CF2_PARTS)]
    out, n = re.subn(r"    <visual>.*?</visual>\n", parts[0], src, count=1, flags=re.S)
    assert n == 1, "upstream cf2x.urdf visual changed: update pybullet_sim.caged_urdf"
    # Upstream _parseURDFParameters reads base_link's children by index (inertial, visual, collision),
    # so the other mesh parts and the rods go after its own collision element.
    out = (out.replace(old, new).replace('<cylinder radius=".06" length=".025"/>',
                                         f'<cylinder radius="{0.06 * k:g}" length="{0.025 * k:g}"/>')
           .replace("  </link>", "".join(parts[1:]) + rods + "  </link>", 1)
           .replace('<robot name="cf2">', f'<robot name="cf2x_{mtype.name}">'))
    for s in ("0.028 -0.028", "-0.028 -0.028", "-0.028 0.028", "0.028 0.028"):   # rotor arms x k
        x, y = (float(v) * k for v in s.split())
        out = out.replace(f'xyz="{s} 0"', f'xyz="{x:g} {y:g} 0"')
    path = Path(tempfile.gettempdir()) / "modular_uav" / f"cf2x_{mtype.name}_{hashlib.sha1(out.encode()).hexdigest()[:10]}.urdf"
    path.parent.mkdir(exist_ok=True)
    if not path.exists():
        path.write_text(out)
    return path


class CagedAviary(PerDrone, CtrlAviary):
    def __init__(self, cfg, mtypes, kinds, **kw):
        self.cfg, self._kinds = cfg, list(kinds)
        self._urdfs = {kind: caged_urdf(t, cfg.structure == "elastic") for kind, t in mtypes.items()}
        physics = PHYSICS["gnd_drag_dw" if upstream_aero(cfg) else "base"]
        super().__init__(drone_model=DroneModel.CF2X, physics=physics, **kw)
        self._setup_drones(mtypes, kinds)

    def _parseURDFParameters(self):
        # Upstream joins assets/ with self.URDF; joining an absolute path yields that path.
        self.URDF = str(self._urdfs[self._kinds[0]])
        return super()._parseURDFParameters()

    def _housekeeping(self):
        super()._housekeeping()            # loads every drone from drone 0's URDF
        for i, kind in enumerate(self._kinds):
            if kind != self._kinds[0]:
                p.removeBody(int(self.DRONE_IDS[i]), physicsClientId=self.CLIENT)
                self.DRONE_IDS[i] = p.loadURDF(str(self._urdfs[kind]), self.INIT_XYZS[i, :],
                                               p.getQuaternionFromEuler(self.INIT_RPYS[i, :]),
                                               flags=p.URDF_USE_INERTIA_FROM_FILE, physicsClientId=self.CLIENT)
        if explicit_drag(self.cfg):
            # PyBullet's default body damping is non-physical drag (docs/dev/simulators.md, hidden-drag test);
            # explicit models own fluid drag.
            for body in self.DRONE_IDS:
                p.changeDynamics(int(body), -1, linearDamping=0, angularDamping=0, physicsClientId=self.CLIENT)

    def _truth(self):
        """pos (N, 3) world m, vel (N, 3) world m/s, R (N, 3, 3) body->world, w (N, 3) body rad/s."""
        R = Rotation.from_quat(self.quat).as_matrix()
        return self.pos, self.vel, R, np.einsum("nji,nj->ni", R, self.ang_v)

    @property
    def _physics_dt(self):
        return self.PYB_TIMESTEP

    def _apply_realism_wrench(self, i, wrench):
        """wrench (6,) world [F, tau about the CoM], N and N m."""
        body = int(self.DRONE_IDS[i])
        p.applyExternalForce(body, -1, forceObj=wrench[:3].tolist(), posObj=self.pos[i].tolist(),
                             flags=p.WORLD_FRAME, physicsClientId=self.CLIENT)
        p.applyExternalTorque(body, -1, torqueObj=wrench[3:].tolist(), flags=p.WORLD_FRAME, physicsClientId=self.CLIENT)

    def _downwash(self, nth_drone):
        if self.cfg.aero == "upstream":
            with self._previous_motor_speed():
                return super()._downwash(nth_drone)
        F = self._dw_force(nth_drone)
        if F > 0:
            p.applyExternalForce(self.DRONE_IDS[nth_drone], 4, forceObj=[0, 0, -F], posObj=[0, 0, 0],
                                 flags=p.LINK_FRAME, physicsClientId=self.CLIENT)

    def _apply_advanced_wrench(self, i, wrench):
        p.applyExternalForce(self.DRONE_IDS[i], -1, wrench[:3], self.pos[i], p.WORLD_FRAME,
                             physicsClientId=self.CLIENT)
        p.applyExternalTorque(self.DRONE_IDS[i], -1, wrench[3:], p.WORLD_FRAME, physicsClientId=self.CLIENT)


class Sim:
    """N modules, welded pairs on snap(). See sims/__init__.py for the interface."""
    ROTORS = 0.028 * np.array([[1, -1], [-1, -1], [-1, 1], [1, 1]])   # prop links of cf2x.urdf, body x, y, m

    realism = None                     # physics/realism.RealismPhysics for active substep models (set by sims.make)

    def __init__(self, cfg, starts, welds, freq, rpys=None, mtypes=None, kinds=None, no_contact=(), physics_freq=None):
        self.gui, self.freq, self.welds = cfg.gui, freq, welds
        self.mtypes, self.kinds = mtypes, kinds
        self.env = e = CagedAviary(cfg, mtypes, kinds, num_drones=len(starts), gui=cfg.gui, record=cfg.record,
                                   initial_xyzs=np.asarray(starts), pyb_freq=physics_freq or freq, ctrl_freq=freq,
                                   initial_rpys=None if rpys is None else np.asarray(rpys, float),
                                   user_debug_gui=False, output_folder=cfg.output_folder)
        self.obs, _ = e.reset()
        self.M, self.J, self.G, self.KF, self.KM, self.MAX_RPM = e.M, e.J, e.G, e.KF, e.KM, e.MAX_RPM
        self.ids = e.getDroneIds()
        for i, j in no_contact:
            p.setCollisionFilterPair(self.ids[i], self.ids[j], -1, -1, 0, physicsClientId=e.CLIENT)
        if cfg.gui:
            # Set once, then the mouse owns the camera: re-setting it from getDebugVisualizerCamera
            # every step (which reads back a frame late) fought the mouse.
            starts = np.asarray(starts)
            p.resetDebugVisualizerCamera(min(1.5 + 4 * np.ptp(starts[:, :2]), 8), 30, -25,
                                         [*starts[:, :2].mean(0), 0.5], physicsClientId=e.CLIENT)
        self.start, self.k = time.time(), 0
        self.plume_ids = []
        self._cage_lines = []

    def drone(self, i):
        return self.env.drone(i, self.mtypes[self.kinds[i]], self.ROTORS)

    def state(self, i):
        """What module i's controller sees: its onboard estimate with onboard sensing, else engine truth."""
        return self.true_state(i) if self.cfg.sensing == "truth" else self.realism.estimate(i)

    def states(self, indices=None):
        if self.cfg.sensing == "truth":
            return self.true_states(indices)
        ids = range(len(self.kinds)) if indices is None else indices
        return tuple(np.array(x) for x in zip(*(self.realism.estimate(i) for i in ids)))

    def true_state(self, i):
        e = self.env
        R = Rotation.from_quat(e.quat[i]).as_matrix()
        return e.pos[i].copy(), e.vel[i].copy(), R, R.T @ e.ang_v[i]

    def true_states(self,indices=None):
        ids=slice(None) if indices is None else indices
        e=self.env;R=Rotation.from_quat(e.quat[ids]).as_matrix()
        return e.pos[ids].copy(),e.vel[ids].copy(),R,np.einsum('nji,nj->ni',R,e.ang_v[ids])

    def quat_xyzw(self, i):
        return np.asarray(self.env.quat[i], float)

    def step(self, rpm):
        self.obs, *_ = self.env.step(np.asarray(rpm).reshape(-1, 4))
        if self.gui and getattr(self, "advanced", None) is not None and self.advanced.elastic:
            lines = []
            n = 0
            for i, points in enumerate(self.advanced.points):
                for a, b in self.advanced.edges[i]:
                    previous = self._cage_lines[n] if n < len(self._cage_lines) else -1
                    lines.append(p.addUserDebugLine(points[a], points[b], self.advanced.types[i].color[:3],
                                 lineWidth=2, replaceItemUniqueId=previous, physicsClientId=self.env.CLIENT))
                    n += 1
            self._cage_lines = lines
        if self.gui:
            sync(self.k, self.start, 1 / self.freq)
        self.k += 1

    def stock_pid(self):
        """Upstream DSLPIDControl (gains untouched) -> f(i, dt, target_pos) = rpm (4,)."""
        from gym_pybullet_drones.control.DSLPIDControl import DSLPIDControl
        e = self.env
        ctrls = [DSLPIDControl(drone_model=DroneModel.CF2X) for _ in range(e.NUM_DRONES)]
        for c in ctrls:
            c.GRAVITY = e.GRAVITY       # weight of the caged module; upstream reads the bare cf2x.urdf mass
        if self.cfg.sensing == "truth":
            return lambda i, dt, target: ctrls[i].computeControl(dt, e.pos[i], e.quat[i], e.vel[i], e.ang_v[i],
                                                                 np.asarray(target, float))[0]

        def from_estimate(i, dt, target):
            pos, vel, R, w = self.state(i)
            return ctrls[i].computeControl(dt, pos, Rotation.from_matrix(R).as_quat(), vel, R @ w,
                                           np.asarray(target, float))[0]
        return from_estimate

    def snap(self, which=None):
        """Weld the docked pairs: all of them, or the weld indices in `which`."""
        if getattr(self, "advanced", None) is not None and self.advanced.elastic:
            self.advanced.snap(which)
            return
        if self.realism is not None and self.cfg.structure == "compliant":
            self.realism.snap(which)
            if not self.realism.bushing.engine_weld:
                return
        for n in range(len(self.welds)) if which is None else which:
            i, j, o, q = self.welds[n]
            p.createConstraint(self.ids[i], -1, self.ids[j], -1, p.JOINT_FIXED, [0, 0, 0],
                               parentFramePosition=list(o), childFramePosition=[0, 0, 0],
                               parentFrameOrientation=list(q), physicsClientId=self.env.CLIENT)

    def set_attitude(self, i, R):
        e = self.env
        p.resetBasePositionAndOrientation(self.ids[i], e.pos[i].tolist(), Rotation.from_matrix(R).as_quat().tolist(),
                                          physicsClientId=e.CLIENT)
        p.resetBaseVelocity(self.ids[i], e.vel[i].tolist(), [0, 0, 0], physicsClientId=e.CLIENT)
        e._updateAndStoreKinematicInformation()

    def draw_plume(self, segs, rgb, legend):
        """Isolines as debug points, POINTS_PER_SEG per segment, all in one call
        (one debug line per segment would be thousands of calls per redraw)."""
        if not self.gui:
            return
        t = np.linspace(0, 1, POINTS_PER_SEG)[None, :, None]
        xyz = (segs[:, :1] + t * (segs[:, 1:] - segs[:, :1])).reshape(-1, 3)
        pos, labels = legend
        bar = (pos[:, None] + 0.04 * DITHER[None]).reshape(-1, 3)        # colour bar swatches
        cols = np.vstack([np.repeat(rgb, POINTS_PER_SEG, 0),
                          np.repeat([c for _, _, c in labels[:len(pos)]], len(DITHER), 0)])
        ids = self.plume_ids or [-1] * (1 + len(labels))
        c = self.env.CLIENT
        self.plume_ids = [p.addUserDebugPoints(np.vstack([xyz, bar]).tolist(), cols.tolist(), pointSize=3,
                                               replaceItemUniqueId=ids[0], physicsClientId=c)]
        self.plume_ids += [p.addUserDebugText(t, list(q), list(col), textSize=1.1, replaceItemUniqueId=i,
                                              physicsClientId=c) for (q, t, col), i in zip(labels, ids[1:])]

    def draw_overlay(self, smoke, arrows, legend):
        """Live air overlay (viz/overlay.py) with debug items: smoke as one set of points (no alpha in
        PyBullet: faded tracers blend into the background colour), arrows as lines with a two-line head,
        a speed colour bar with labels. Arguments as in mujoco_sim.Sim.draw_overlay."""
        from modular_uav.viz.overlay import RAMP_LIGHT, ramp
        if not self.gui:
            return
        c, bg = self.env.CLIENT, np.array([0.72, 0.76, 0.80])
        x0, y0, z0, vmax = legend
        ov = getattr(self, "_overlay", None) or dict(points=-1, lines=[], text=[])
        bar = np.column_stack([np.full(6, x0), np.full(6, y0), z0 + 0.04 * np.arange(6)])
        bar = (bar[:, None] + 0.012 * DITHER[None]).reshape(-1, 3)
        cols = np.repeat(ramp(np.linspace(0, 1, 6), RAMP_LIGHT), len(DITHER), 0)
        if smoke is not None and len(smoke[0]):
            pts, v, alpha, _ = smoke
            rgb = bg + alpha[:, None] * (ramp(v, RAMP_LIGHT) - bg)
            bar, cols = np.vstack([bar, pts]), np.vstack([cols, rgb])
        ov["points"] = p.addUserDebugPoints(bar.tolist(), cols.tolist(), pointSize=4,
                                            replaceItemUniqueId=ov["points"], physicsClientId=c)
        segs = []
        for a, b, rgba, w in arrows:
            for p0, p1 in zip(a, b):
                d = p1 - p0
                L = np.linalg.norm(d)
                if L < 1e-3:
                    continue
                side = np.cross(d / L, [0, 0, 1] if abs(d[2]) < 0.9 * L else [1, 0, 0])
                side *= 0.25 * min(L, 0.04) / np.linalg.norm(side)
                width = 4 if w > 0.004 else 2
                segs += [(p0, p1, rgba[:3], width), (p1, p1 - 0.3 * min(L, 0.04) * d / L + side, rgba[:3], width),
                         (p1, p1 - 0.3 * min(L, 0.04) * d / L - side, rgba[:3], width)]
        ids = ov["lines"]
        for k, (a, b, col, w) in enumerate(segs):
            ids_k = ids[k] if k < len(ids) else -1
            new = p.addUserDebugLine(list(a), list(b), list(col), lineWidth=w, replaceItemUniqueId=ids_k,
                                     physicsClientId=c)
            if k < len(ids):
                ids[k] = new
            else:
                ids.append(new)
        for extra in ids[len(segs):]:
            p.removeUserDebugItem(extra, physicsClientId=c)
        ov["lines"] = ids[:len(segs)]
        labels = [(bar[0] + [0.05, 0, 0], "0 m/s"), (bar[5 * len(DITHER)] + [0.05, 0, 0], f"{vmax:g} m/s"),
                  (bar[5 * len(DITHER)] + [0, 0, 0.08], "wake smoke: air speed")]
        tid = ov["text"] or [-1] * len(labels)
        ov["text"] = [p.addUserDebugText(t, list(q), [0.1, 0.1, 0.12], textSize=1.1, replaceItemUniqueId=i,
                                         physicsClientId=c) for (q, t), i in zip(labels, tid)]
        self._overlay = ov

    def close(self):
        self.env.close()
