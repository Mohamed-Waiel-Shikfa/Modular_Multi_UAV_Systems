"""task: dock. Caged modules take off, dock into cfg.layout in the air, fly the mission, land.

Level: L0 docking ("magic glue": every docked neighbour pair is welded at its exact slot
offset once all pairs are within snap_gap of it). Aerodynamics follow cfg.aero. World frame: z up. Units: m, s, rad.

Phases: APPROACH (each module flies its own geometric controller: from the ground to a
staging point, the layout spread out by stage_spacing and stage_gap, then contract to
the slots) -> SNAP -> HOVER, then optionally
  failure: CLIMB to fail_z -> FAILURE (masked modules at `outage` x their commanded
           thrust for outage_t; nobody is told) -> RECOVER (hover where it ends up, heading
           free until it is upright) -> FINAL hover
  circle:  CIRCLE (laps of a circle of `radius` starting at the hover point, speed ramped up
           and down so it starts and ends at rest)
  waypoints: PATH (through the points of `waypoints`, on the way that dock/path.py has planned before the start)
-> LAND (land_speed, land_speed_low below land_slow_below, motors off on touchdown).
The experiment judges its own timings (Judge): a phase ends when it has done what it is for and has held, and is given up
when it stops getting better. A mission that is given up, in any phase, keeps the reason in log["stopped"] and flies home:
phase HOME. Modules that never docked go back the way they came, each to its own start; a docked structure goes back
over its start and lands as one. How that ends is in log["home"].
After snap, `controller` chooses the original assembly wrench allocator, retained module
PIDs with neighbour error exchange (distributed), or retained PIDs without messages
(decentralised). Local PID modes currently require upright rotor axes.

A Mission is one scenario. Several missions can share one simulation (`include`, dock/world.py),
each at its own offset, with its own phases, controllers and checks. With `include_order: in_turn` two phases are added:
READY (on the ground, until the mission before it is through) and WAIT (hovering before the landing, until all are).

Module orientation Q_i (body -> assembly, from the layout): a module turned about z (face-docked
triangles, tiles) flies its whole approach at that heading. A tilted module (tilt: alternate) cannot
hover tilted on its own, so it approaches upright and is turned to Q_i at the snap, in place ("magic
glue", L0: the real system would assemble on the ground or with an actuated connector).

Mixed modules (tilings, drone_scale): the hover point is the mass-weighted CoM, each module flies
the approach with its own mass, inertia and rotors, and the assembly controller shares thrust by
`allocation`.
"""
import itertools
import sys
from types import SimpleNamespace
from typing import NamedTuple

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation

from modular_uav.control.geometric import Controller, position_gains, settling_time
from modular_uav.dock import checks, contact, layouts, path
from modular_uav.models import module
from modular_uav.models.drone import YAW_SIGN

# When a flight is given up. The limits come from recorded flights (docs/dev/dock.md, "When a flight is given up").
LAB = 50.0          # m, from its start and from its target: a module this far out was thrown away, it did not drift
DOWN_TILT = 60.0    # deg: holding height here takes twice the weight in thrust, more than the modules have
LIE_TILT = 30.0     # deg: nothing stands still in the air like this
LIE_SPEED = 0.05    # m/s: still
DOWN_Z = 0.05       # m above the resting height: on the floor
STUCK = {"APPROACH": "did not dock", "CLIMB": "did not reach the failure height", "RECOVER": "did not recover", "LAND": "did not land",
         "HOME": "did not get home"}
HOME_TOL = 0.3      # m, how far from its start a module may land and still be home
TOUCH_Z = 0.015     # m above the resting height: touched down, once it also stops sinking. For a Crazyflie; it follows the size of the drone
REST_T = 1.0        # s, still on the floor before a landing is judged: a cage that tips over falls faster
SHOW_T = 3.0        # s, how long the recording goes on after a failure has ended a flight, for whoever watches it


def tilt_deg(R):
    return np.degrees(np.arccos(np.clip(R[2, 2], -1, 1)))


def _fallen(tilt, speed, floor):
    """How a body lies (deg, m/s, on the floor although it should be higher), or None: it may be flying."""
    if tilt > DOWN_TILT or tilt > LIE_TILT and speed < LIE_SPEED:
        return "upside down" if tilt > 120 else "tipped over"
    return "lying on the floor" if floor else None


def _rests(tilt, away):
    """Why a body that touched down is not home (deg, m from its start), or None. A dodecahedron on its own cannot stand
    on the vertex below its rotors and rolls onto a face, at 37 deg."""
    return _fallen(tilt, np.inf, False) or (f"landed {away:.1f} m from its start" if away > HOME_TOL else None)


def yaw_of(R):
    return np.arctan2(R[1, 0], R[0, 0])


def cruise_height(c):
    """m, where the docked structure hovers when its circle or its path begins."""
    return max(c.meet_z, c.fail_z) if c.failure else c.meet_z


def smooth(s):
    """0 to 1 as s goes from 0 to 1, starting and ending at rest: the speed follows 1 - cos, with a peak of twice the
    average. A target that stops at once makes the controller cut its command, and the motor-lag compensation turns
    that step into a dip below half of hover."""
    s = np.clip(s, 0, 1)
    return s - np.sin(2 * np.pi * s) / (2 * np.pi)


def with_room(cfg, names, rest, tag=""):
    """cfg whose heights leave room for a tall cage or structure, which rests on the ground at a height of `rest` m. One that nobody chose
    is raised until the lowest cage hangs stage_clearance above the ground. One that was chosen only has to keep it off the ground."""
    source, higher = getattr(cfg, "_source", {}), {}
    for name in names:
        value = getattr(cfg, name)
        *place, z = value if isinstance(value, (list, tuple)) else (value,)                             # a height, or x, y and height
        if source.get(name, "default") == "default":
            z = max(z, float(np.ceil(100 * (rest + cfg.stage_clearance)) / 100))
        elif name != "land_slow_below" and z <= rest:
            sys.exit(f"config error: {tag}{name}: {z:g} m is too low. Standing on the ground this one is already {rest:.2f} m up")
        higher[name] = [*place, z] if place else z
    return SimpleNamespace(**{**vars(cfg), **higher})


def start_height(cfg, bottom=None):
    """z0, or the module resting on its cage bottom, rounded up to the cm above a 5 mm gap."""
    if cfg.z0 is not None:
        return cfg.z0
    if bottom is None:
        bottom = next(iter(module.types(cfg, [0]).values())).bottom
    return np.ceil(round((bottom + 0.005) * 100, 6)) / 100     # box, triangle, hex 0.03; tetra 0.07; dodeca 0.09


def hover_point(cfg):
    """(3,) m, where the one module of task: hover goes."""
    bottom = next(iter(module.types(cfg, [0]).values())).bottom
    return np.array(with_room(cfg, ("hover_target",), bottom).hover_target, float)


class Judge:
    """Decides when a phase is over, from how far it is from done. Its patience is one settling time of the loop that does
    the work, s. It smooths what it sees over a sixteenth of that: a cage that rings, or a noisy sensor, is not a change.

      held       good enough for one patience without a break: the phase has done what it is for
      no better  not good enough, and now as bad as the worst of one patience: waiting longer will not help
    """
    PARTS = 8                                                # of the patience; the worst is kept for each
    SMOOTH = 1 / 16                                          # share of the patience, time constant of the smoothing
    BETTER = 0.05                                            # share by which it has to improve to count as getting better

    def __init__(self, patience):
        self.patience = patience
        self.start(0.0)

    def start(self, t):
        self.t0 = self.t = self.bad = t                      # bad: when it was last not good enough
        self.now, self.worst = None, [0.0]

    def __call__(self, t, *off):
        """off: each measure as a share of what is good enough, 1 being just good enough."""
        off = np.array(off, float)
        self.now = off if self.now is None else self.now + (off - self.now) * -np.expm1((self.t - t) / (self.SMOOTH * self.patience))
        self.t, off = t, self.now.max()
        if off > 1:
            self.bad = t
        elif t - self.bad >= self.patience:
            return "held"
        part = int((t - self.t0) / self.patience * self.PARTS)
        while len(self.worst) <= part:
            self.worst.append(0.0)
        self.worst[part] = max(self.worst[part], off)
        if off > 1 and part >= self.PARTS and off >= (1 - self.BETTER) * max(self.worst[-self.PARTS - 1:]):
            return "no better"
        return None


def _sum(A, B):
    """Sum of A[n] @ B[n] over the modules, (N, 3, 3) each."""
    return A.transpose(1, 0, 2).reshape(3, -1) @ B.reshape(-1, 3)


def _nearest(B):
    """The rotation R that makes tr(R^T B) largest: the one nearest to a sum of rotations, or the one that lays a plan over a structure
    best when B is the sum of mass times place times planned place."""
    U, _, V = np.linalg.svd(B)
    R = U @ V
    (a, b, c), (d, e, f), (g, h, i) = R.tolist()
    return R if a * (e * i - f * h) + b * (f * g - d * i) + c * (d * h - e * g) > 0 else R - 2 * np.outer(U[:, 2], V[2])


def _twist(X):
    """The three numbers in the skew part of X, twice."""
    return np.array([X[2, 1] - X[1, 2], X[0, 2] - X[2, 0], X[1, 0] - X[0, 1]])


class Motion(NamedTuple):
    """The docked assembly at one instant, world frame."""
    P: np.ndarray      # (N, 3) m, the modules
    pos: np.ndarray    # (3,) m, centre of mass
    vel: np.ndarray    # (3,) m/s
    R: np.ndarray      # (3, 3) assembly -> world
    w: np.ndarray      # (3,) rad/s, assembly frame
    error: float       # m, from the setpoint of the previous step


class Mission:
    """One scenario: where every module goes (__init__), and flying it (attach, step).

    step() calls the method of the current phase, which moves the setpoint and decides when the phase ends.
    Phase methods get the time and two Motions: what the modules believe, used for every decision, and the
    truth, used only for logs and self-checks.
    """
    SLOW_HZ = 1.0                      # _seen: slower turning than this is taken from the mean of the modules

    def __init__(self, cfg, name=""):
        c = self.cfg = cfg
        self.name, self.tag = name, f"[{name}] " if name else ""
        lay = layouts.build(c)
        self.mtypes = module.types(c, lay.kinds)
        msg = module.check(c, self.mtypes)
        if msg:
            sys.exit(f"config error: {self.tag}{msg}")
        self.kinds, self.Q, self.pairs = lay.kinds, lay.Q, lay.pairs
        types = [self.mtypes[k] for k in lay.kinds]
        self.m = np.array([t.mass for t in types])           # kg
        self.p = lay.p - (self.m @ lay.p) / self.m.sum()     # (N, 3) m, slots about the centre of mass
        self.N = len(self.p)
        # For the turning of the whole (_motion): mass times slot (kg m), the second moments of each module's own mass (kg m^2), from
        # assembly to module axes, and how they change per rad about each of its axes. For the mean: each module's share of it
        J, I, share = np.array([t.J for t in types]), np.eye(3), self.m / self.m.sum()
        self.lever = self.m[:, None] * self.p
        self.spread = (np.trace(J, axis1=1, axis2=2)[:, None, None] / 2 * I - J) @ self.Q.transpose(0, 2, 1)
        self.swing = np.cross(I[None, :, None], self.spread[:, None], axisb=2, axisc=2).reshape(self.N, 3, 9)
        self.share, self.back = share, share[:, None, None] * self.Q.transpose(0, 2, 1)
        self.slow = np.zeros((2, 3))                         # rad and rad/s, the slow part of what whole and mean differ by (_seen)
        self.follow = 1 - np.exp(-2 * np.pi * self.SLOW_HZ / c.freq)         # how much of the way it goes per control step
        self.offs = [self.p[j] - self.p[i] for i, j in self.pairs]      # m, slot of j from i, assembly frame
        self.mask = layouts.failure_selection(c.fail_modules, self.p) if c.failure else None
        self.upright = np.isclose(self.Q[:, 2, 2], 1)
        # Approach orientation: Q itself if upright (a heading), else upright at heading 0, turned at the snap
        self.A = np.where(self.upright[:, None, None], self.Q, np.eye(3))
        self.yaws = np.arctan2(self.A[:, 1, 0], self.A[:, 0, 0])
        self.radius = np.array([t.radius for t in types])
        self.offset = np.zeros(2)                            # m, where dock/world.py places this mission
        self._stage(types)
        # welds in module i's frame: j's position and orientation relative to i
        self.welds = [(i, j, self.Q[i].T @ o, Rotation.from_matrix(self.Q[i].T @ self.Q[j]).as_quat())
                      for (i, j), o in zip(self.pairs, self.offs)]
        self.no_contact = contact.pairs(c, self.p, self.Q, types)

        # The flight. attach() fills in what needs the simulation.
        self.sim = self.ids = self.weld_ids = self.first = None
        self.solo = self.ctrl = self.shares = None           # controllers: one per module, the assembly's, its parts
        self.seq = (["HOVER"] + (["CLIMB", "FAILURE", "RECOVER", "FINAL"] if self.mask is not None else [])
                    + (["CIRCLE"] if c.circle else []) + (["PATH"] if self.path else []) + ["LAND", "DONE"])
        self.phase, self.t_phase, self.done = "APPROACH", 0.0, False
        self.before, self.crew = None, []                    # flown in turn: the mission before this one, and all of them
        self.p_d = self.v_d = self.a_d = np.zeros(3)         # setpoint of the centre of mass, world
        self.yaw_d = 0.0
        self.now = self.t_up = 0.0                           # s, when it last flew (_down)
        settles = lambda wn, scale: settling_time(*position_gains(c, wn, scale))                         # noqa: E731
        self.judge = Judge(settles(c.pos_wn, self.m @ [t.scale for t in types] / self.m.sum()))         # the docked structure
        self.judge_apart = Judge(max(settles(c.module_wn, t.scale) for t in self.mtypes.values()))      # modules on their own
        self.ended = None                                    # why the last phase ended, for the replay
        self.leg = None                                      # HOME, docked: (start, end, duration) of the way back
        self.t_off = np.full(self.N, np.inf)                 # s, when each module's motors stopped on the way home
        self.missed = {}                                     # {module: why it did not get home}
        self.events = []                                     # (t, label), what the replay marks besides the phases
        self.log = {}                                        # what checks.py judges, per phase
        self.max_tilt, self.fail_start_z, self.lowest_z = 0.0, 0.0, np.inf
        self.asked, self.failed = 0.0, np.zeros(2)           # N, thrust of the failing modules: asked now; sums asked, given
        self.circle_centre, self.circle_error = None, 0.0
        self.astray, self.path_error = None, 0.0             # PATH: (m, rad, s) how far from its beginning it was, and the time to get there
        self.trace = []                                      # (t, phase, pos, p_d, rpy, P) at log_rate
        self.print_steps = int(round(c.print_every * c.freq))
        self.log_steps = max(1, int(round(c.freq / c.log_rate)))

    # ------------------------------------------------------------------ the plan

    def _stage(self, types):
        """Starting and staging points: the layout scaled by stage_scale around (0, 0, stage_z), with the lowest
        cage at least stage_clearance up. Big modules spread further, so no two cages overlap on the way in."""
        c, p = self.cfg, self.p
        reach = np.array([np.linalg.norm(t.vertices, axis=1).max() if t.rods else t.radius for t in types])
        bottom = np.array([t.bottom for t in types])
        spans = [np.linalg.norm(o) for o in self.offs]
        # neighbours' bounding spheres stage_gap apart (inactive for one cage type)
        self.stage_scale = max([c.stage_spacing / min(spans) if spans else 1.0]
                               + [(reach[i] + reach[j] + c.stage_gap) / s for (i, j), s in zip(self.pairs, spans)])
        self.rest_z = np.max(bottom - p[:, 2])               # centre of mass with the lowest cages on the ground
        c = self.cfg = with_room(c, ("meet_z", "land_slow_below") + (("fail_z",) if c.failure else ()), self.rest_z, self.tag)
        self.stage_z = max(c.meet_z, c.stage_clearance + np.max(bottom - self.stage_scale * p[:, 2]))
        self.ground = self.stage_scale * p[:, :2]            # a flat layout rises straight up
        if np.ptp(p[:, 2]) != 0:
            # Stacked layout: start on a square grid, each module on the cell nearest its staging point.
            n = int(np.ceil(np.sqrt(self.N)))
            pitch = max(c.start_spacing, 2 * self.radius.max() + 0.05)
            cells = pitch * (np.array(list(itertools.product(range(n), repeat=2)), float) - (n - 1) / 2)
            rows, cols = linear_sum_assignment(np.linalg.norm(self.ground[:, None] - cells[None], axis=2))
            self.ground = cells[cols[np.argsort(rows)]]
        self.z0 = np.array([start_height(c, b) for b in bottom])
        self.touch_z = TOUCH_Z * types[0].drone.MESH_SCALE   # a wide structure that leans by a degree stands higher
        self.turn = 0.0                                      # rad/s^2, how fast the rotors can turn the docked structure
        self.path = self._plan_path(types) if c.waypoints else None

    def _plan_path(self, types):
        c, parts = self.cfg, [module.coefficients(t) for t in types]
        inertia = sum((q @ t.J @ q.T)[2, 2] + t.M * (r[:2] @ r[:2]) for q, t, r in zip(self.Q, parts, self.p))
        self.turn = path.turning(self.m, np.array([t.KM / t.KF for t in parts]), inertia)
        way = path.plan([0, 0, cruise_height(c)], np.reshape(c.waypoints, (-1, 3)), c.path_speed, c.path_pause, c.path_heading == "along",
                        c.max_tilt_deg, self.turn, 1 / c.freq)
        low, least = way.pos[:, 2].min(), self.rest_z + c.check_path_cm / 100               # as far off as the check allows, and still in the air
        if low < least:
            sys.exit(f"config error: {self.tag}the path comes down to {low:.2f} m, and this structure needs {least:.2f} m to keep its cages "
                     "off the ground: raise the waypoints")
        return way

    def footprint(self):
        """xy box (min, max) the mission uses about its own origin: ground, staging, circle, path, plus cage radii."""
        r = self.radius.max()
        pts = [self.ground, self.stage_scale * self.p[:, :2], self.p[:, :2]]
        if self.cfg.circle:
            ext = np.abs(self.p[:, :2]).max()
            pts.append(np.array([[-2 * self.cfg.radius - ext, -self.cfg.radius - ext], [ext, self.cfg.radius + ext]]))
        if self.path:
            ext, way = np.linalg.norm(self.p[:, :2], axis=1).max(), self.path.pos[:, :2]       # it may turn on the way
            pts += [way - ext, way + ext]
        pts = np.vstack(pts)
        return pts.min(0) - r, pts.max(0) + r

    def describe(self):
        c = self.cfg
        what = f"{c.tiling} tiling" if c.cage == "tiling" else f"{c.cage} cages"
        lines = [f"{self.tag}{c.layout} of {what} on {c.sim}: {self.N} modules, {len(self.pairs)} docked neighbour "
                 f"pairs (index map, +y up, +x right)\n{layouts.layout_map(self.p, self.Q)}"]
        counts = {k: int(np.sum(self.kinds == k)) for k in self.mtypes}
        lines.append(f"{self.tag}module types:\n" + module.describe(self.mtypes, counts))
        turned = ~np.isclose(self.yaws, 0) & (self.cfg.cage != "tiling")
        if turned.any():
            lines.append(f"{self.tag}turned 180 deg about z: {np.flatnonzero(turned).tolist()}")
        if not self.upright.all():
            lines.append(f"{self.tag}rotor axis tilted {np.degrees(np.arccos(self.Q[~self.upright, 2, 2].min())):.1f} "
                         f"deg, turned at the snap: {np.flatnonzero(~self.upright).tolist()}")
        if self.mask is not None:
            lines.append(f"{self.tag}failing modules: {np.flatnonzero(self.mask).tolist()} at {c.outage:.0%} "
                         f"thrust for {c.outage_t} s")
        if self.offset.any():
            lines.append(f"{self.tag}placed at x {self.offset[0]:+.2f} m, y {self.offset[1]:+.2f} m")
        return "\n".join(lines)

    def starts(self):
        return np.column_stack([self.ground + self.offset, self.z0])

    def approach_targets(self, t):
        """(N, 3) m, t seconds after take-off: ground -> staging over rise_t, then contract to the slots over close_t."""
        c, p = self.cfg, self.p
        rise, close = smooth(t / c.rise_t), smooth((t - c.rise_t) / c.close_t)
        scale = self.stage_scale - (self.stage_scale - 1) * close
        z = self.stage_z + (c.meet_z - self.stage_z) * close
        xy = (1 - rise) * self.ground + rise * scale * p[:, :2] + self.offset
        return np.column_stack([xy, (1 - rise) * self.z0 + rise * (z + scale * p[:, 2])])

    # ------------------------------------------------------------------ one after the other

    def in_turn(self, before, crew):
        """Take off when the mission `before` is through (None: at once), and land together with the whole `crew`."""
        self.before, self.crew = before, crew
        self.seq.insert(self.seq.index("LAND"), "WAIT")
        if before:
            self.phase = "READY"

    @property
    def through(self):
        """It has done what it came for, or was given up."""
        return self.done or self.phase in ("WAIT", "LAND", "DONE", "HOME")

    def _wait(self, t, seen, true):
        """Hover where it is until everyone is through, and has been for as long as the slowest of them takes to settle."""
        if not all(m.through for m in self.crew):
            self.t_phase = t                                 # the wait starts when the last one is there
        elif t - self.t_phase >= max(m.judge.patience for m in self.crew):
            self._next(t, "everyone is there")

    # ------------------------------------------------------------------ the flight

    def attach(self, sim, first, weld_first):
        """Bind to modules first .. first + N - 1 and welds weld_first .. of a shared simulation."""
        c, self.sim, self.first = self.cfg, sim, first
        self.ids = list(range(first, first + self.N))
        self.weld_ids = list(range(weld_first, weld_first + len(self.welds)))
        self.p_d = np.array([*self.offset, c.meet_z])
        self.home = self.targets = self.starts()             # (N, 3) m, where each module started; its last target
        sim.hold = True                                      # a cage at its limit fails the mission (_watch), not the run
        drones = [sim.drone(i) for i in self.ids]
        self.rotors = len(drones[0].ROTORS)
        self.kf = np.array([d.KF for d in drones])
        # One per module, each with its own integral. Stiffer than the assembly loop: a module docking
        # under another feels more downwash the closer it gets (about 0.73 W/m in a depth-4 pyramid),
        # which beats the wn = 2.5 spring (0.64 W/m) and leaves only the slow integral to close the gap.
        self.solo = Controller.stack([
            Controller(c, d.ROTORS, YAW_SIGN * d.KM / d.KF, d.M, d.J, d.KF * d.MAX_RPM ** 2,
                       c.module_wn, 1 / c.freq, att_scale=d.scale, rolloff_hz=c.module_rolloff_hz) for d in drones])
        self.ctrl = self._assembly_controller(drones)
        if c.controller != "centralised":
            self.shares = self.ctrl.split(self.rotors, c.local_att_wn / c.att_wn_rp, self.p, self.Q,
                                          self.pairs if c.controller == "distributed" else (), c.coordination_kp, c.coordination_kd)

    def _assembly_controller(self, drones):
        """One controller for the docked structure: its mass, its inertia, all its rotors."""
        c, Q = self.cfg, self.Q
        J = sum(q @ d.J @ q.T + d.M * (r @ r * np.eye(3) - np.outer(r, r)) for q, d, r in zip(Q, drones, self.p))
        rotors = np.vstack([r + np.column_stack([d.ROTORS, np.zeros(self.rotors)]) @ q.T
                            for r, q, d in zip(self.p, Q, drones)])
        upright = self.upright.all()
        return Controller(
            c, rotors[:, :2] if upright else rotors, np.concatenate([YAW_SIGN * d.KM / d.KF for d in drones]),
            self.m.sum(), J, np.repeat([d.KF * d.MAX_RPM ** 2 for d in drones], self.rotors),
            c.pos_wn, 1 / c.freq, axes=None if upright else np.repeat(Q[:, :, 2], self.rotors, axis=0),
            att_scale=float(self.m @ np.array([d.scale for d in drones]) / self.m.sum()),
            rolloff_hz=c.assembly_rolloff_hz)

    def step(self, k):
        """Rotor RPM (N, 4) and per-module targets (N, 3) for control step k, or None once done."""
        if self.done:
            return None
        t = self.now = k / self.cfg.freq
        self._watch(t)
        if self.done:
            return None
        if self.phase == "READY":
            if not self.before.through:
                return np.zeros((self.N, self.rotors)), self.home
            self._enter(t, "APPROACH", "its turn")
        if self.phase == "APPROACH":
            command = self._approach(k, t)
            if self.phase == "APPROACH":
                return command
        if self.phase == "HOME" and "snap" not in self.log:
            return self._home_apart(k, t)
        states = self.sim.states(self.ids)                   # what the modules believe
        seen = self._seen(states)
        true = self._motion(states if self.cfg.sensing == "truth" else self.sim.true_states(self.ids))
        getattr(self, "_" + self.phase.lower())(t, seen, true)
        if self.done:
            return None
        if reason := self._down(t, true):
            self._give_up(t, reason)
            if self.done:
                return None
        rpm = np.sqrt(self._thrust(states, seen) / self.kf[:, None])
        if self.print_steps and k % self.print_steps == 0:
            self._say(t, f"{self.phase:8s} pos={np.round(seen.pos, 3)} tilt={tilt_deg(seen.R):5.1f} deg")
        self._record(k, t, states, self.p_d, seen.R)
        self.targets = self.p_d + self.p @ seen.R.T
        return rpm, self.targets

    def com(self, states):
        """(positions (N, 3), centre of mass, its velocity) from the modules' (pos, vel, R, w)."""
        P, V = states[:2]
        return P, self.share @ P, self.share @ V

    def _motion(self, states, view="whole"):
        """The assembly's Motion from its modules' (pos, vel, R, w), with the attitude and the rate of
        first: module 0,
        mean: all modules on average, by mass,
        whole: the structure. The plan is laid over it as well as it goes, by the places and the attitudes of all its modules.

        Only the last one does not see the structure bend. Its modules then turn one way and move the other, so that its angular
        momentum stays as it is."""
        P, pos, vel = self.com(states)
        _, V, R, rates = states
        if view == "whole":
            B = (P - pos).T @ self.lever + _sum(R, self.spread)
            change = (V - vel).T @ self.lever + _sum(R, rates[:, None] @ self.swing)
            A = _nearest(B)
            M = A.T @ B                                      # symmetric, and it stays so while A turns along with the structure:
            w = np.linalg.solve(np.trace(M) * np.eye(3) - M, _twist(A.T @ change))
        elif view == "mean":
            A, w = _nearest(_sum(R, self.back)), self.back.reshape(-1, 3).T @ rates.reshape(-1)
        else:
            A, w = R[0] @ self.Q[0].T, self.Q[0] @ rates[0]
        return Motion(P, pos, vel, A, w, np.linalg.norm(pos - self.p_d))

    def _seen(self, states):
        """The assembly as its controller sees it (assembly_rate). A controller that sees it bend answers with rotors that lag, and
        shakes it harder and harder (docs/dev/realism/control.md). So whole takes the fast part of the turning from the best fit, and the
        slow part from the mean: a module can be wrong about its place by centimetres for seconds, but not about its attitude."""
        if self.cfg.assembly_rate != "whole":
            return self._motion(states, self.cfg.assembly_rate)
        mean, fit = self._motion(states, "mean"), self._motion(states)
        turn = _twist(mean.R.T @ fit.R) / 2                                  # rad: bending turns by a few degrees at most
        off = np.array([turn, fit.w - mean.w])
        self.slow += self.follow * (off - self.slow)
        turn, rate = off - self.slow
        return mean._replace(R=mean.R @ Rotation.from_rotvec(turn).as_matrix(), w=mean.w + rate)

    def _thrust(self, states, seen):
        """(N, rotors) N, from the chosen controller."""
        c = self.cfg
        if self.phase == "DONE" or self.t_off[0] <= self.now:
            return np.zeros((self.N, self.rotors))
        if c.controller == "centralised":
            thrust = self.ctrl(seen.pos, seen.vel, seen.R, seen.w, self.p_d, self.yaw_d, self.v_d, self.a_d)
        else:
            # The trajectory and heading were assigned before docking; recovery holds that heading.
            thrust = self.shares(*states, self.p_d, self.yaw_d, self.v_d, self.a_d)
        thrust = thrust.reshape(self.N, self.rotors)
        if self.phase != "FAILURE":
            return thrust
        self.asked = thrust[self.mask].sum()
        return thrust * np.where(self.mask, c.outage, 1.0)[:, None]

    def _next(self, t, why):
        self._enter(t, self.seq[self.seq.index(self.phase) + 1], why)

    def _enter(self, t, phase, why):
        """Start a phase. why: what ended the one before, as the replay shows it."""
        self.phase, self.t_phase, self.ended = phase, t, why
        self.judge.start(t)

    def _say(self, t, text):
        print(f"{self.tag}t={t:5.2f}s {text}")

    # ------------------------------------------------------------------ giving up: judged on the truth, never felt by a flight

    def _give_up(self, t, reason, event="GAVE UP"):
        """The mission has failed. The first time: fly home. On the way home: that failed too, so the run ends."""
        if "stopped" in self.log:
            return self._end(t, reason)
        self.log["stopped"] = dict(t=t, phase=self.phase, reason=reason)
        self._say(t, f"GAVE UP: {reason}. Flying home")
        self.events.append((t, event))
        self.t_left = t - self.t_phase if self.phase == "APPROACH" else 0.0                     # s, how far it was on the way in
        self.landing, self.t_up = self.phase in ("LAND", "DONE"), np.full(self.N, t) if "snap" not in self.log else t
        self._enter(t, "HOME", reason)

    def _stuck(self, judge):
        return f"stuck: {STUCK[self.phase]}, and no better for {judge.patience:.1f} s"

    def _end(self, t, reason=None, landed=0):
        """The way home is over. reason: why not everything got there."""
        self.log.setdefault("stopped", dict(t=t, phase=self.phase, reason=reason))
        if self.phase == "HOME":
            self.log["home"] = dict(t=t, landed=landed, of=self.N, reason=reason)
        if reason:
            self.events.append((t, "STOPPED"))
        where = "" if self.phase == "HOME" and self.landing else " where they started"
        self._say(t, f"STOPPED: {reason}" if reason else f"HOME: all {self.N} modules landed{where}")
        self.done, self.ended = True, reason or "landed"

    def _watch(self, t):
        """Give up when the simulation itself has come apart: a module thrown out of the lab, a cage bent further than its
        model goes. A number that is not finite never gets here: it stops the step (sims/base.py)."""
        P = self.sim.true_states(self.ids)[0]
        far = np.minimum(np.linalg.norm(P - self.home, axis=1), np.linalg.norm(P - self.targets, axis=1)) > LAB
        for i in np.flatnonzero(far):
            if i not in self.missed:
                self.missed[int(i)] = f"module {i} left the lab"
                if "snap" not in self.log:
                    self.t_off[i] = t
                if "stopped" not in self.log:
                    self._give_up(t, f"crashed: module {i} left the lab")
        if "stopped" not in self.log and self.sim.bent:
            if bent := [self.sim.bent[i] for i in self.ids if i in self.sim.bent]:
                self._give_up(t, f"model limit: {bent[0]}")

    def _down(self, t, true):
        """Why the docked assembly will not fly again, or None. A failure may throw it on the floor: what counts is
        whether it gets up afterwards."""
        higher = self.p_d[2] > true.pos[2] + 0.1             # where it should be
        fallen = _fallen(tilt_deg(true.R), np.linalg.norm(true.vel), true.pos[2] < self.rest_z + DOWN_Z and higher)
        if self.phase == "FAILURE" or not fallen or self.t_off[0] <= t:
            self.t_up = t
        elif t - self.t_up > self.judge.patience:
            return f"crashed: {fallen}"

    # ------------------------------------------------------------------ the way home

    def _home(self, t, seen, true):
        """Docked: back over the start as one, then down. A structure that was landing already only goes down."""
        c = self.cfg
        if self.leg is None:
            goal = np.array([*(seen.pos[:2] if self.landing else self.offset),
                             seen.pos[2] if self.landing else max(seen.pos[2], c.meet_z)])
            self.yaw_d, self.a_d = yaw_of(seen.R), np.zeros(3)
            self.leg = seen.pos, goal, max(2 * np.linalg.norm(goal - seen.pos) / c.land_speed, 1.0)      # s, peak: land_speed
        start, goal, T = self.leg
        s = (t - self.t_phase) / T
        if self.t_off[0] < np.inf:
            if t - self.t_off[0] >= REST_T:
                bad = _rests(tilt_deg(true.R), 0.0 if self.landing else np.linalg.norm(true.pos[:2] - self.offset))
                self._end(t, bad, 0 if bad else self.N)
        elif self.missed:                                    # torn apart: only shown
            if t - self.t_phase > SHOW_T:
                self._end(t, ", ".join(self.missed.values()))
        elif s < 1:
            self.judge.start(t)
            self.p_d = start + (goal - start) * smooth(s)
            self.v_d = (goal - start) / T * (1 - np.cos(2 * np.pi * s))
        else:
            self.v_d = np.zeros(3)
            if self._descend(seen) and tilt_deg(seen.R) < LIE_TILT:
                self.t_off[:] = t
            elif self.judge(t, (seen.pos[2] - self.rest_z) / self.touch_z):
                self._end(t, self._stuck(self.judge))

    def _home_apart(self, k, t):
        """Not docked: every module goes back the way it came, on its own controller, and lands at its own start. The
        way in keeps the modules clear of each other, so the way out does too."""
        c = self.cfg
        left = min(self.t_left, c.rise_t + c.close_t) - (t - self.t_phase)                      # s, still to go
        target = self.approach_targets(max(left, 0.0))
        velocity = (self.approach_targets(max(left - 1 / c.freq, 0.0)) - target) * c.freq
        target[:, 2] = np.maximum(target[:, 2] + min(left, 0.0) * c.land_speed_low, 0.0)        # then onto the ground
        self.targets = target
        states = self.sim.states(self.ids)
        thrust = self.solo(*states, target, self.yaws, velocity)
        P, V, R, _ = self.sim.true_states(self.ids)
        flying = np.flatnonzero(self.t_off == np.inf)
        if left > 0:
            self.judge_apart.start(t)
        stuck = left <= 0 and len(flying) and self.judge_apart(t, (P[flying, 2] - self.z0[flying]).max() / self.touch_z)
        for i in flying:
            low = P[i, 2] < self.z0[i] + DOWN_Z
            fallen = _fallen(tilt_deg(R[i]), np.linalg.norm(V[i]), low and target[i, 2] > P[i, 2] + 0.1)
            if not fallen:
                self.t_up[i] = t
            if left <= 0 and states[0][i, 2] < self.z0[i] + self.touch_z and abs(states[1][i, 2]) < 0.1 and not fallen:
                self.t_off[i] = t
            elif t - self.t_up[i] > self.judge_apart.patience:
                self.t_off[i], self.missed[int(i)] = t, f"module {i} {fallen}"
            elif stuck:
                self.t_off[i], self.missed[int(i)] = t, f"module {i} did not land"
        if t - self.t_off.max() >= (SHOW_T if self.missed else REST_T):
            for i in range(self.N):
                why = _rests(tilt_deg(R[i]), np.linalg.norm(P[i, :2] - self.home[i, :2]))
                if why and i not in self.missed:
                    self.missed[i] = f"module {i} {why}"
            why = [self.missed[i] for i in sorted(self.missed)]
            more = f" and {len(why) - 2} more" if len(why) > 2 else ""
            self._end(t, ", ".join(why[:2]) + more if why else None, self.N - len(why))
            return None
        self._record(k, t, states, target.mean(0), states[2][0] @ self.A[0].T)
        if self.print_steps and k % self.print_steps == 0:
            self._say(t, f"HOME     {np.sum(self.t_off < np.inf)} of {self.N} modules down")
        return np.sqrt(thrust / self.kf[:, None]) * (self.t_off == np.inf)[:, None], target

    # ------------------------------------------------------------------ before docking

    def _approach(self, k, t):
        """Fly every module to its slot on its own controller. Snap once all pairs are within snap_gap: the one
        docking rule, for every structure."""
        c = self.cfg
        P = np.array([self.sim.true_state(i)[0] for i in self.ids])      # docking is physical: true poses
        errors = [P[j] - P[i] - o for (i, j), o in zip(self.pairs, self.offs)]
        gap, flown = max((np.linalg.norm(e) for e in errors), default=0.0), t - self.t_phase
        if gap < c.snap_gap and flown > c.rise_t:
            self._snap(t, P, gap)
            return None
        if flown <= c.rise_t + c.close_t:
            self.judge_apart.start(t)                        # they are still on the way in
        elif self.judge_apart(t, gap / c.snap_gap):
            worst = int(np.argmax([np.linalg.norm(e) for e in errors]))
            i, j = self.pairs[worst]
            self._say(t, f"NO SNAP: worst neighbour offset error still {100 * gap:.1f} cm, "
                         f"modules {i} and {j}, error {np.round(100 * errors[worst], 1)} cm")
            self._give_up(t, self._stuck(self.judge_apart), "NO SNAP")
            return None
        target = self.targets = self.approach_targets(flown)
        velocity = (self.approach_targets(flown + 1 / c.freq) - target) * c.freq
        states = self.sim.states(self.ids)
        thrust = self.solo(*states, target, self.yaws, velocity)
        self._record(k, t, states, target.mean(0), states[2][0] @ self.A[0].T)
        if self.print_steps and k % self.print_steps == 0:   # also the progress on the Fly page
            self._say(t, f"APPROACH worst gap {100 * gap:5.1f} cm")
        return np.sqrt(thrust / self.kf[:, None]), target

    def _snap(self, t, P, gap):
        """Close every weld, turning tilted modules to their docked attitude first."""
        c = self.cfg
        R = self.sim.state(self.ids[0])[2] @ self.A[0].T     # assembly attitude as the modules fly it
        for i in np.flatnonzero(~self.upright):
            self.sim.turn(self.ids[i], R @ self.Q[i])
        self.sim.snap(self.weld_ids)
        if c.carry_integral and c.ki_ratio > 0:              # keep what the approach learnt about the downwash
            learnt = self.solo.law["KI"][:, None] * self.solo.i_err / self.ctrl.law["KI"]
            self.ctrl.i_err[:] = self.m @ learnt / self.m.sum()
            if self.shares is not None:
                self.shares.i_err[:] = learnt
        if self.shares is not None:
            self.shares.trim[:] = self.solo.attitude_trim()
        self.log["snap"] = dict(t=t, gap_cm=100 * gap)
        self._say(t, f"SNAP: all {len(self.pairs)} neighbour offsets within {100 * gap:.1f} cm "
                     f"at CoM z={(self.m @ P[:, 2]) / self.m.sum():.3f} m")
        self._enter(t, self.seq[0], "docked")

    # ------------------------------------------------------------------ one method per phase of the assembly

    def _hover(self, t, seen, true):
        """Until place and shape have held, or stop getting better."""
        slots = (true.P - true.P[0]) @ true.R - (self.p - self.p[0])
        good = np.array([self.cfg.check_hover_cm, self.cfg.check_slot_cm])
        if why := self.judge(t, *(100 * np.array([true.error, np.linalg.norm(slots, axis=1).max()]) / good)):
            err, slot = self.judge.now * good                # cm, smoothed
            self.log["hover"] = dict(err_cm=err, slot_cm=slot, held=why == "held")
            self._say(t, f"HOVER {why} for {self.judge.patience:.1f} s: error {err:.1f} cm, worst slot error {slot:.2f} cm")
            self._next(t, why)

    def _climb(self, t, seen, true):
        c = self.cfg
        dz = c.fail_z - c.meet_z
        climbed = min(c.climb_rate * (t - self.t_phase), abs(dz))
        self.p_d = np.array([*self.offset, c.meet_z + np.sign(dz) * climbed])
        off = max(seen.error / 0.03, np.linalg.norm(seen.vel) / 0.05)
        if self.p_d[2] != c.fail_z:
            self.judge.start(t)                              # still on the way
        elif off < 1:
            self._say(t, f"FAILURE: modules {np.flatnonzero(self.mask).tolist()} at {c.outage:.0%} thrust "
                         f"for {c.outage_t} s, z={seen.pos[2]:.3f} m")
            self.fail_start_z = true.pos[2]
            self._next(t, "still")
        elif self.judge(t, off):
            self._give_up(t, self._stuck(self.judge))

    def _failure(self, t, seen, true):
        """The masked modules get `outage` x their commanded thrust (_thrust); nobody is told."""
        c = self.cfg
        self.max_tilt = max(self.max_tilt, tilt_deg(true.R))
        self.lowest_z = min(self.lowest_z, true.pos[2])
        self.failed += self.asked, self.sim.result.thrust[self.ids][self.mask].sum()
        if t - self.t_phase < c.outage_t:
            return
        if c.controller == "centralised":
            self.p_d, self.yaw_d = np.array([seen.pos[0], seen.pos[1], max(seen.pos[2], c.meet_z)]), yaw_of(seen.R)
        # Local controllers keep their preassigned hold trajectories through recovery;
        # a new reference computed from the assembly CoM would leak global feedback.
        asked, given = self.failed
        self.log["failure"] = dict(max_tilt=self.max_tilt, drop=self.fail_start_z - self.lowest_z,
                                   kept=given / asked if asked else 1.0)
        self._say(t, f"RECOVER: tilt {tilt_deg(seen.R):.0f} deg (max {self.max_tilt:.0f}), "
                     f"speed {np.linalg.norm(seen.vel):.2f} m/s, pos {np.round(seen.pos, 2)}, hold z={self.p_d[2]:.2f} m")
        self._next(t, "the thrust is back")

    def _recover(self, t, seen, true):
        """Hover where the failure ended, until stable. The heading is free while the structure is tilted. Then it is held:
        the twists of the rotors never cancel exactly, and without a heading to hold they would turn it on and on."""
        c = self.cfg
        if c.controller == "centralised" and tilt_deg(seen.R) > c.recover_tilt_deg:
            self.yaw_d = yaw_of(seen.R)
        self.lowest_z = min(self.lowest_z, true.pos[2])
        off = max(seen.error / c.recover_pos_tol, np.linalg.norm(seen.vel) / c.recover_vel_tol,
                  tilt_deg(seen.R) / c.recover_tilt_deg, np.linalg.norm(seen.w) / c.recover_rate_tol)
        if off < 1:
            took = t - self.t_phase
            self.log["recover"] = dict(time=took, z_min=self.lowest_z)
            self._say(t, f"STABLE after {took:.2f} s of recovery (lowest CoM z {self.lowest_z:.2f} m)")
            self._next(t, "stable")
        elif self.judge(t, off):
            self._give_up(t, self._stuck(self.judge))

    def _final(self, t, seen, true):
        """Hover after the recovery, judged as the first one."""
        if why := self.judge(t, 100 * true.error / self.cfg.check_final_cm):
            err, = self.judge.now * self.cfg.check_final_cm  # cm, smoothed
            self.log["final"] = dict(err_cm=err, held=why == "held")
            self._say(t, f"FINAL hover {why} for {self.judge.patience:.1f} s: error {err:.1f} cm")
            self._next(t, why)

    def _circle(self, t, seen, true):
        """Laps from angle 0 of a circle through the hover point, starting and ending at rest."""
        c = self.cfg
        if self.circle_centre is None:
            self.circle_centre = self.p_d - [c.radius, 0, 0]
            self._say(t, f"CIRCLE: {c.laps:g} laps, radius {c.radius} m, about {c.laps * c.lap_t:.0f} s")
        T = c.laps * c.lap_t
        s = min((t - self.t_phase) / T, 1)
        turn = 2 * np.pi
        th = turn * c.laps * smooth(s)                                                        # rad
        thd = turn * c.laps / T * (1 - np.cos(turn * s)) if s < 1 else 0.0                    # rad/s
        thdd = turn ** 2 * c.laps / T ** 2 * np.sin(turn * s) if s < 1 else 0.0               # rad/s^2
        along, out = np.array([-np.sin(th), np.cos(th), 0]), np.array([np.cos(th), np.sin(th), 0])
        self.p_d = self.circle_centre + c.radius * out
        self.v_d = c.radius * thd * along
        self.a_d = c.radius * (thdd * along - thd ** 2 * out)
        self.circle_error = max(self.circle_error, np.linalg.norm(true.pos - self.p_d))
        if s >= 1:
            self.log["circle"] = dict(err_cm=100 * self.circle_error)
            self._say(t, f"CIRCLE done: worst tracking error {100 * self.circle_error:.1f} cm")
            self._next(t, "the laps are flown")

    def _path(self, t, seen, true):
        """Along the planned way. It begins over the place where the structure docked; what a failure has left of a distance or a
        turn to there is worked off first."""
        way, c, home = self.path, self.cfg, np.array([*self.offset, 0.0])
        if self.astray is None:
            off, turn = self.p_d - home - way.pos[0], np.arctan2(np.sin(self.yaw_d), np.cos(self.yaw_d))
            far, lead = np.linalg.norm(off), 0.0
            if max(far, abs(turn)) > 1e-6:                   # m and rad: more than a rounding
                lead = max(2 * far / c.land_speed, path.turn_time(turn, self.turn), 1.0)                 # s, peak: land_speed
            self.astray = off, turn, lead
            self._say(t, f"PATH: {len(c.waypoints) // 3} points, {np.linalg.norm(np.diff(way.pos, axis=0), axis=1).sum():.1f} m, "
                         f"about {lead + len(way.pos) / c.freq:.0f} s")
        (off, turn, lead), spent = self.astray, t - self.t_phase
        k = min(max(int(np.rint((spent - lead) * c.freq)), 0), len(way.pos) - 1)
        self.p_d, self.v_d, self.a_d, self.yaw_d = home + way.pos[k], way.vel[k], way.acc[k], way.yaw[k]
        if spent < lead:
            s = spent / lead
            left = 1 - smooth(s)
            self.p_d, self.yaw_d = self.p_d + off * left, self.yaw_d + turn * left
            self.v_d, self.a_d = -off / lead * (1 - np.cos(2 * np.pi * s)), -off * 2 * np.pi / lead ** 2 * np.sin(2 * np.pi * s)
        self.path_error = max(self.path_error, np.linalg.norm(true.pos - self.p_d))
        if k == len(way.pos) - 1:
            self.log["path"] = dict(err_cm=100 * self.path_error)
            self._say(t, f"PATH done: worst tracking error {100 * self.path_error:.1f} cm")
            self._next(t, "the path is flown")

    def _land(self, t, seen, true):
        """Descend, slower near the ground, until touchdown."""
        if self._descend(seen):
            self._say(t, f"LANDED at {np.round(seen.pos, 3)}; motors off")
            self._next(t, "landed")
        elif self.judge(t, (seen.pos[2] - self.rest_z) / self.touch_z):
            self._give_up(t, self._stuck(self.judge))

    def _descend(self, seen):
        """Lower the setpoint by one step. True on touchdown."""
        c = self.cfg
        speed = c.land_speed if self.p_d[2] > c.land_slow_below else c.land_speed_low
        self.p_d = np.array([*self.p_d[:2], max(self.p_d[2] - speed / c.freq, 0.0)])
        return seen.pos[2] < self.rest_z + self.touch_z and abs(seen.vel[2]) < 0.1

    def _done(self, t, seen, true):
        """Motors off. Judge the landing once the structure lies still."""
        speed = np.linalg.norm(true.vel)
        ended = self.judge(t, speed / self.cfg.check_land_speed)
        if t - self.t_phase >= REST_T and (speed < self.cfg.check_land_speed or ended):
            self.log["land"] = dict(z=true.pos[2], tilt=tilt_deg(true.R), speed=speed)
            self.done, self.ended = True, "lies still" if speed < self.cfg.check_land_speed else "does not come to rest"

    # ------------------------------------------------------------------ results

    def _record(self, k, t, states, target, R):
        """Assembly trace at log_rate, for the live plot and the comparison of engines (viz/diff.py)."""
        if k % self.log_steps == 0:
            P, com, _ = self.com(states)
            self.trace.append((t, self.phase, com, np.array(target, float), Rotation.from_matrix(R).as_euler("xyz"), P))

    def report(self):
        if self.tag:
            print(f"\n{self.tag.strip()}", end="")
        code = checks.report(checks.evaluate(self.cfg, self.log, self.N, self.mask, self.rest_z))
        failed = self.log.get("stopped", {})
        if self.events and failed["reason"].startswith("model limit"):
            print(f"  The motion after t={failed['t']:.2f} s is not a prediction: cages were held at the limit of their model")
        return code
