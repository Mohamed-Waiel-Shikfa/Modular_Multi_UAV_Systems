"""The controllers: one per module on the way in, one for the docked structure, or one per docked module. The equations, and
how the gains and the shares of the rotors are worked out before the flight: control/geometric.py.

One row is one controller, and it owns a run of rotors."""
import numpy as np
import warp as wp

from modular_uav.batch.tables import G, f8, fill, m33, quat, v3


@wp.struct
class Gains:
    """One row per controller."""
    mass: f8                               # kg
    J: m33                                 # kg m^2
    KP: f8                                 # 1/s^2
    KD: f8                                 # 1/s
    KI: f8                                 # 1/s^3
    tan_tilt: f8
    KR: v3                                 # 1/s^2, on the error of attitude
    KW: v3                                 # 1/s
    KiR: v3                                # 1/s^3
    iR_max: v3                             # rad s
    lag: f8                                # s, of the rotors, made up for; 0: not
    lag_gain: f8
    roll_off: f8                           # share per step of a first-order roll-off, 0: none
    yaw_roll_off: f8
    priority: int                          # torque first, then lift, then yaw: rotors all alike and upright
    first: int                             # its rotors: first .. first + rotors
    rotors: int


@wp.struct
class Steering:
    """What a set of controllers remembers. Rows of controllers, then rows of rotors."""
    sum_pos: wp.array(dtype=v3)            # m s
    sum_turn: wp.array(dtype=v3)           # rad s
    yaw: wp.array(dtype=f8)                # N m, rolled off
    started: wp.array(dtype=int)
    lift: wp.array(dtype=v3)               # N of each rotor per newton of wanted force, and per newton metre of torque
    turn: wp.array(dtype=v3)
    most: wp.array(dtype=f8)               # N
    trim: wp.array(dtype=f8)               # N, a constant extra
    slow: wp.array(dtype=f8)               # N, filters
    rolled: wp.array(dtype=f8)
    thrust: wp.array(dtype=f8)             # N, asked for


@wp.struct
class Aim:
    """Where to be."""
    pos: v3                                # m
    vel: v3                                # m/s
    acc: v3                                # m/s^2
    yaw: f8                                # rad


@wp.func
def rotation_between(wanted: m33, actual: m33):
    """rad, the rotation vector of wanted^T actual, right at every angle."""
    q = wp.quat_from_matrix(wp.transpose(wanted) @ actual)
    v, w = v3(q[0], q[1], q[2]), q[3]
    if w < f8(0.0):
        v, w = -v, -w
    size = wp.length(v)
    if size > f8(1e-12):
        return v * (f8(2.0) * wp.atan2(size, w) / size)
    return v * f8(2.0)


@wp.func
def steer(c: Gains, s: Steering, j: int, pos: v3, vel: v3, R: m33, w: v3, aim: Aim, dt: f8):
    """One controller, one step: writes the thrust of its rotors."""
    zero, one = f8(0.0), f8(1.0)
    off = pos - aim.pos
    if c.KI > zero:
        most = v3(G / c.KI)
        s.sum_pos[j] = wp.min(wp.max(s.sum_pos[j] + off * dt, -most), most)
    a = aim.acc - off * c.KP - (vel - aim.vel) * c.KD - s.sum_pos[j] * c.KI
    side, side_max = wp.sqrt(a[0] * a[0] + a[1] * a[1]), wp.max(a[2] + G, zero) * c.tan_tilt
    if side > side_max:                                       # tilted no further than max_tilt
        a = v3(a[0] * side_max / side, a[1] * side_max / side, a[2])
    F = (a + v3(zero, zero, G)) * c.mass

    b3 = wp.normalize(F)
    b2 = wp.normalize(wp.cross(b3, v3(wp.cos(aim.yaw), wp.sin(aim.yaw), zero)))
    e = rotation_between(wp.matrix_from_cols(wp.cross(b2, b3), b2, b3), R)
    total = s.sum_turn[j] + e * dt
    for k in range(3):
        if c.KiR[k] > zero:
            s.sum_turn[j][k] = wp.clamp(total[k], -c.iR_max[k], c.iR_max[k])
    spin_up = -wp.cw_mul(c.KR, e) - wp.cw_mul(c.KW, w) - wp.cw_mul(c.KiR, s.sum_turn[j])
    M = c.J @ spin_up + wp.cross(w, c.J @ w)
    if c.yaw_roll_off > zero:
        s.yaw[j] = s.yaw[j] + (M[2] - s.yaw[j]) * c.yaw_roll_off
        M = v3(M[0], M[1], s.yaw[j])
    push = wp.transpose(R) @ F

    first, last = c.first, c.first + c.rotors
    if c.priority == 1:
        limit, lo, hi = f8(s.most[first]), f8(wp.inf), f8(-wp.inf)
        for r in range(first, last):
            t = s.turn[r][0] * M[0] + s.turn[r][1] * M[1]
            s.thrust[r] = t
            lo, hi = wp.min(lo, t), wp.max(hi, t)
        if hi - lo > limit:                                   # beyond reach: one side full, the other off
            for r in range(first, last):
                s.thrust[r] = wp.where(s.thrust[r] > zero, limit, zero)
        else:
            lift = wp.clamp(push[2] * s.lift[first][2], -lo, limit - hi)
            for r in range(first, last):
                s.thrust[r] = s.thrust[r] + lift
        room = f8(1.0)
        for r in range(first, last):
            t = s.turn[r][2] * M[2]
            if t != zero:
                room = wp.min(room, (wp.where(t > zero, limit, zero) - s.thrust[r]) / t)
        room = wp.max(room, zero)
        for r in range(first, last):
            s.thrust[r] = wp.clamp(s.thrust[r] + room * s.turn[r][2] * M[2] + s.trim[r], zero, limit)
    else:
        for r in range(first, last):
            s.thrust[r] = wp.clamp(wp.dot(s.lift[r], push) + wp.dot(s.turn[r], M) + s.trim[r], zero, s.most[r])

    if c.lag > zero:                                          # a lead against the lag of the rotors, then a roll-off
        blend = wp.min(one, dt * c.lag_gain / c.lag)
        for r in range(first, last):
            t = f8(s.thrust[r])
            if s.started[j] == 0:
                s.slow[r] = t
                s.rolled[r] = t
            s.slow[r] = s.slow[r] + (t - s.slow[r]) * blend
            y = s.slow[r] + (t - s.slow[r]) * c.lag_gain
            if c.roll_off > zero:
                s.rolled[r] = s.rolled[r] + (y - s.rolled[r]) * c.roll_off
                y = f8(s.rolled[r])
            s.thrust[r] = wp.clamp(y, zero, s.most[r])
    s.started[j] = 1


@wp.func
def centre_from(slot: v3, Q: quat, R: m33):
    """m, world: from the structure's centre to a docked module that knows its slot and its attitude Q in the plan."""
    return R @ wp.quat_rotate_inv(Q, slot)


@wp.func
def pull_together(i: int, pair: wp.array(dtype=wp.vec2i), first: wp.array(dtype=int), grip: wp.array(dtype=wp.vec2i), off: wp.array(dtype=v3),
                  drift: wp.array(dtype=v3), kp: f8, kd: f8, neighbours: int):
    """m/s^2: how far off its docked neighbours see the structure, against what module i sees. The corrections of all modules sum
    to zero: every edge counts once each way, divided by the largest number of neighbours anywhere. first, grip: tables.grips."""
    out = v3()
    for k in range(first[i], first[i + 1]):
        j = pair[grip[k][0]][1 - grip[k][1]]
        out = out + ((off[j] - off[i]) * kp + (drift[j] - drift[i]) * kd) / f8(neighbours)
    return out


# ------------------------------------------------------------------ one flight, whose mission is not a kernel
@wp.struct
class Seen:
    """What a set of controllers goes by in this step, and where they should be. One row per controller."""
    pos: wp.array(dtype=v3)
    vel: wp.array(dtype=v3)
    R: wp.array(dtype=m33)
    w: wp.array(dtype=v3)
    aim: wp.array(dtype=v3)                # m, m/s, m/s^2, rad
    aim_vel: wp.array(dtype=v3)
    aim_acc: wp.array(dtype=v3)
    aim_yaw: wp.array(dtype=f8)


@wp.struct
class Crew:
    """Docked modules that fly the structure without a central controller: what the plan tells each, and what each sees."""
    slot: wp.array(dtype=v3)               # m, in the structure
    Q: wp.array(dtype=quat)                # module -> structure
    pair: wp.array(dtype=wp.vec2i)         # neighbours that exchange messages
    first: wp.array(dtype=int)             # (N + 1,) each module's own pairs, see tables.grips
    grip: wp.array(dtype=wp.vec2i)
    off: wp.array(dtype=v3)                # m and m/s, the structure from its setpoint, as this module sees it
    drift: wp.array(dtype=v3)
    kp: f8
    kd: f8
    neighbours: int


@wp.kernel
def steer_all(c: wp.array(dtype=Gains), s: Steering, x: Seen, dt: f8):
    j = wp.tid()
    aim = Aim()
    aim.pos = x.aim[j]
    aim.vel = x.aim_vel[j]
    aim.acc = x.aim_acc[j]
    aim.yaw = x.aim_yaw[j]
    steer(c[j], s, j, x.pos[j], x.vel[j], x.R[j], x.w[j], aim, dt)


@wp.kernel
def look_at(x: Seen, crew: Crew):
    i = wp.tid()
    arm = centre_from(crew.slot[i], crew.Q[i], x.R[i])
    crew.off[i] = x.pos[i] - arm - x.aim[i]
    crew.drift[i] = x.vel[i] - wp.cross(x.R[i] @ x.w[i], arm) - x.aim_vel[i]


@wp.kernel
def steer_as_crew(c: wp.array(dtype=Gains), s: Steering, x: Seen, crew: Crew, dt: f8):
    i = wp.tid()
    aim, Q = Aim(), wp.quat_to_matrix(crew.Q[i])
    aim.pos = x.aim[i]
    aim.vel = x.aim_vel[i]
    aim.acc = x.aim_acc[i]
    aim.yaw = x.aim_yaw[i]
    if crew.neighbours > 0:
        aim.acc = aim.acc + pull_together(i, crew.pair, crew.first, crew.grip, crew.off, crew.drift, crew.kp, crew.kd, crew.neighbours)
    steer(c[i], s, i, crew.off[i] + x.aim[i], crew.drift[i] + x.aim_vel[i], x.R[i] @ wp.transpose(Q), Q @ x.w[i], aim, dt)


# ------------------------------------------------------------------ tables
def steering(controllers):
    """The gains and the memory of a set of controllers (control/geometric.Controller), one after the other."""
    law = np.concatenate([c.law for c in controllers]).astype(Gains.numpy_dtype())        # concatenate packs the rows tighter
    law["first"] = np.cumsum(law["rotors"]) - law["rotors"]
    shares, n, r = np.concatenate([c.shares.reshape(-1, 6) for c in controllers]), len(law), law["rotors"].sum()
    return wp.array(law, dtype=Gains), fill(
        Steering, sum_pos=np.zeros((n, 3)), sum_turn=np.zeros((n, 3)), yaw=np.zeros(n), started=np.zeros(n), lift=shares[:, :3], turn=shares[:, 3:],
        most=np.concatenate([c.f_max.ravel() for c in controllers]), trim=np.zeros(r), slow=np.zeros(r), rolled=np.zeros(r), thrust=np.zeros(r))
