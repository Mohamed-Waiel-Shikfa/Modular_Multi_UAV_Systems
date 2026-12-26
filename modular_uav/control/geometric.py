"""Geometric SE(3) controller (Lee et al. 2010) for one module or N rigidly joined modules.

Attitude error = rotation vector of R_d^T R, so it pushes hardest when upside down
instead of vanishing at 180 deg. The wrench [f, Mx, My, Mz] is mapped to rotor thrusts
through the allocation matrix B: roll/pitch torque first, then collective, then yaw with
what is left. A roll/pitch demand beyond reach goes bang-bang (rotors on the pushing side
full, the rest off).

That prioritised split assumes identical upright rotors placed symmetrically about the CoM. Any
other assembly (tilted rotors, mixed drone sizes, an off-centre CoM) takes the general path: B is the
wrench map ([Fz, M] for upright rotors, the full 6 x n with [R^T F, M] for tilted ones), and the
thrusts are the weighted least-norm solution t = W^1/2 pinv(B W^1/2) w, clipped to [0, f_max].
allocation: capacity weights each rotor by its maximum thrust (every rotor works at the same fraction
of its capacity, so big drones carry big loads); equal uses W = I. The attitude loop is unchanged, so
a tilted assembly still flies like an underactuated vehicle (the sixth DOF is not used yet).

Attitude gains are Froude-scaled with the drone (att_scale = k): natural frequencies x k^-1/2, so a
big, slow module is not asked for more angular acceleration than its rotors give.

Under realism: full (docs/dev/realism/control.md) three additions, all off under realism: ideal: an attitude
integral (att_ki_ratio, clamped by att_i_max_deg) for constant torque biases; rotor-lag compensation, a
lead-lag (tau s + 1) / (tau s / gain + 1) on every rotor command (motor_lag_comp, motor_lag_comp_gain),
without which wn_att = 20 rad/s is past the 2 zeta / tau = 22 rad/s edge of a 72 ms rotor; for assemblies a
first-order roll-off after it (rolloff_hz) to keep the lead off the compliant-weld modes. pos_froude scales
the position loop by k^-1/2 like the attitude loop. With flexible cages (structure: elastic) a first-order roll-off
of the yaw moment (yaw_rolloff_hz): rotors turn a module by their reaction torque, which acts on the drone's own small
inertia first, and at the full gain the drones twist to and fro inside their cages.

Without a central controller. A docked module knows from the plan where its slot is in the assembly. That turns its own
pose into the pose of the whole: with slot r and docked orientation Q, both in the assembly frame,

    R_asm = R Q^T,    p_com = p - R_asm r,    v_com = v - omega x (R_asm r)

It runs the assembly's controller on that, with integrals of its own, and commands its own rotors only (Controller.split).
`controller: decentralised` is exactly this: no messages. `distributed` adds one message per docking edge, the sender's
tracking error, and pulls neighbours together. Steering by its own slot height and its own inertia instead does not work.
An outer module then takes the assembly's tilt for a height error, and gains made to turn one module are too weak to turn
all of them: the attitude loop of a 3 × 3 grid drops from 20 to 5.5 rad/s, next to the position loop, and the assembly
swings. Rigid docking and the mission phases are shared with the centralised mode. No module receives another's pose,
integrals or rotor commands. Level: L1.

This file works out the gains, and each rotor's share, before the flight. The law itself is `steer` in batch/control.py,
the same for one flight and for thousands. One Controller object holds a batch of controllers with the same number of
rotors: the docked assembly is a batch of one with every rotor, its modules are a batch of N with four rotors each.

Frame: origin at the (assembly) CoM, axes = the assembly axes. Units: m, s, N.
"""
import numpy as np
import warp as wp
from scipy.spatial.transform import Rotation

from modular_uav.batch import control
from modular_uav.batch.tables import fill, grips


def position_gains(cfg, wn, scale):
    """(KP, KD, KI) of a position loop with natural frequency wn, rad/s, for drones of this scale. KI (s^-3) on the
    integral of the position error removes the steady sag under downwash; 0.256 wn^3 (4 at wn = 2.5) stays well inside
    KI < KP KD."""
    if cfg.pos_froude:                                      # Froude-scaled like the attitude loop (keeps wn_att / wn_pos)
        wn = wn / np.sqrt(scale)
    return wn ** 2, 2 * cfg.pos_zeta * wn, cfg.ki_ratio * wn ** 3


def settling_time(kp, kd, ki):
    """s, how long a position loop with these gains needs to work off a push: until a tenth of its slowest mode is left."""
    return -np.log(10) / np.roots([1, kd, kp, ki]).real.max()


class Controller:
    def __init__(self, cfg, rotor_xy, yaw_coef, m, J, f_max, wn, dt, axes=None, att_scale=1.0, rolloff_hz=0.0):
        """A batch of one. rotor_xy: (n, 2) or (n, 3) rotor positions, m. yaw_coef: (n,) reaction torque per newton of
        thrust, signed (km / kf x spin sign), m. f_max: N, scalar or (n,). axes: (n, 3) rotor thrust axes
        (None: all +z). wn: position loop natural frequency, rad/s. dt: s per call. rolloff_hz: 0 for none."""
        n = len(rotor_xy)
        law = np.zeros(1, control.Gains.numpy_dtype())
        att = np.array([cfg.att_wn_rp, cfg.att_wn_rp, cfg.att_wn_yaw]) / np.sqrt(att_scale)
        law["mass"], law["J"], law["rotors"] = m, J, n
        law["KR"], law["KW"] = att ** 2, 2 * cfg.att_zeta * att
        # Attitude integral (s^-3) on the body-frame attitude error: trims constant torque biases (CoM offset,
        # rotor tilt, kf/km spread) as the firmware's attitude/rate integrals do. Anti-windup: |KiR iR| <= KR a_max.
        KiR = cfg.att_ki_ratio * att ** 3
        law["KiR"] = KiR
        law["iR_max"] = np.where(KiR > 0, att ** 2 * np.radians(cfg.att_i_max_deg) / np.maximum(KiR, 1e-12), 0)
        law["tan_tilt"] = np.tan(np.radians(cfg.max_tilt_deg))
        law["KP"], law["KD"], law["KI"] = position_gains(cfg, wn, att_scale)
        law["lag"], law["lag_gain"] = cfg.motor_lag_comp * np.sqrt(att_scale), cfg.motor_lag_comp_gain   # like the rotor
        # Share of a first-order roll-off per step: after the compensation (assemblies), and of the yaw moment
        law["roll_off"], law["yaw_roll_off"] = (1 - np.exp(-2 * np.pi * f / np.sqrt(att_scale) * dt)
                                                for f in (rolloff_hz, cfg.yaw_rolloff_hz))

        f_max = np.broadcast_to(np.asarray(f_max, float), (n,)).copy()
        yaw_coef = np.asarray(yaw_coef, float)
        shares = np.zeros((n, 6))                            # N of each rotor per unit of body wrench [F, M]
        if axes is None or np.allclose(axes, [0, 0, 1]):
            B = np.vstack([np.ones(n), rotor_xy[:, 1], -rotor_xy[:, 0], yaw_coef])
            shares[:, 2:] = np.linalg.pinv(B)
            # Identical rotors symmetric about the CoM: collective spreads evenly, so torque and
            # collective can be traded off separately (the prioritised path).
            law["priority"] = np.allclose(shares[:, 2], 1 / n) and np.ptp(f_max) == 0
            rows = slice(2, 6)
        else:
            r = np.column_stack([rotor_xy, np.zeros(n)]) if rotor_xy.shape[1] == 2 else rotor_xy
            B, rows = np.vstack([axes.T, (np.cross(r, axes) + yaw_coef[:, None] * axes).T]), slice(0, 6)
        if not law["priority"]:
            sw = np.sqrt(f_max if cfg.allocation == "capacity" else np.ones(n))
            shares[:, rows] = sw[:, None] * np.linalg.pinv(B * sw)       # weighted least-norm: t = shares @ wrench
        else:
            shares[:, 2] = 1 / n
        self._set(law, shares[None], f_max[None], dt)

    def _set(self, law, shares, f_max, dt, crew=None):
        """law (M,): the rows of control.Gains; shares (M, n, 6) N per N and per N m; f_max (M, n) N; crew: see split."""
        self.law, self.shares, self.f_max, self.dt = law, shares, f_max, dt
        M, n = f_max.shape
        gains, memory = control.steering([self])
        x = fill(control.Seen, **{k: np.zeros((M, 3)) for k in ("pos", "vel", "w", "aim", "aim_vel", "aim_acc")}, R=np.zeros((M, 3, 3)), aim_yaw=np.zeros(M))
        with wp.ScopedCapture(device="cpu") as step:
            if crew is None:
                wp.launch(control.steer_all, M, [gains, memory, x, dt], device="cpu")
            else:
                wp.launch(control.look_at, M, [x, crew], device="cpu")
                wp.launch(control.steer_as_crew, M, [gains, memory, x, crew, dt], device="cpu")
        # On a processor these are the tables themselves, seen by numpy
        self._step, self._tables = step.graph, (gains, memory, x, crew)
        self._inputs = [a.numpy() for a in (x.pos, x.vel, x.R, x.w, x.aim, x.aim_yaw, x.aim_vel, x.aim_acc)]
        self.i_err, self.iR = memory.sum_pos.numpy(), memory.sum_turn.numpy()         # (M, 3) m s and rad s, the integrals
        self.trim = memory.trim.numpy().reshape(M, n)       # N, constant extra thrust of each rotor (attitude_trim)
        self.thrust = memory.thrust.numpy().reshape(M, n)   # N, the last answer

    @classmethod
    def _of(cls, *parts, **more):
        out = cls.__new__(cls)
        out._set(*parts, **more)
        return out

    @classmethod
    def stack(cls, controllers):
        """One batch from several controllers with as many rotors each."""
        return cls._of(*(np.concatenate([getattr(c, a) for c in controllers]) for a in ("law", "shares", "f_max")), controllers[0].dt)

    def split(self, rotors, att_ratio, slots, Q, pairs=(), kp=0.0, kd=0.0):
        """This controller divided among modules with `rotors` rotors each: a batch with one controller per module,
        each with a position integral of its own. They are then called with the modules' own states.

        slots (N, 3) m and Q (N, 3, 3), module -> assembly: the plan. pairs: (E, 2) docked neighbours that exchange
        messages, with gains kp (1/s^2) and kd (1/s); none: no messages at all.

        att_ratio: their roll and pitch natural frequency over this one's. A module steers by its own gyro, which also
        feels the assembly bend; centralised control averages that out over all gyros. The local loop has to stay
        below the lowest bending mode (12 Hz for a 3 × 3 grid on compliant welds), or it feeds it.
        No attitude integral: docked modules never agree exactly on the attitude, so their integrals would drift
        apart until some rotors stop and others saturate. A module's own torque bias stays trimmed by what it learnt
        while flying alone (trim), and the position integral takes care of the rest."""
        law, pairs = np.repeat(self.law, self.f_max.shape[1] // rotors), np.reshape(pairs, (-1, 2)).astype(int)
        law["rotors"] = rotors
        law["KR"] *= [att_ratio ** 2, att_ratio ** 2, 1]
        law["KW"] *= [att_ratio, att_ratio, 1]
        law["KiR"] = 0
        first, grip = grips(pairs, len(law))
        crew = fill(control.Crew, slot=slots, Q=Rotation.from_matrix(Q).as_quat(), pair=pairs, first=first, grip=grip, off=np.zeros((len(law), 3)), drift=np.zeros((len(law), 3)),
                    kp=kp, kd=kd, neighbours=int(np.diff(first).max()))
        return self._of(law, self.shares.reshape(len(law), rotors, 6), self.f_max.reshape(len(law), rotors), self.dt, crew=crew)

    def attitude_trim(self):
        """(M, n) N, what the attitude integrals add to each rotor: the torque biases these controllers have learnt."""
        torque = -np.einsum("mij,mj->mi", self.law["J"], self.law["KiR"] * self.iR)
        return np.einsum("mrk,mk->mr", self.shares[:, :, 3:], torque)

    def __call__(self, pos, vel, R, w, p_d, yaw_d, v_d=0.0, a_d=0.0):
        """Rotor thrusts (M, n), N, valid until the next call. Every argument has one row per controller, or is shared
        by all: pos, vel, p_d, v_d, a_d (3,) world; R (3, 3) body to world; w (3,) body rad/s; yaw_d rad."""
        for table, value in zip(self._inputs, (pos, vel, R, w, p_d, yaw_d, v_d, a_d)):
            table[:] = value
        wp.capture_launch(self._step)
        return self.thrust
