"""The mission: take-off, docking, hover, failure, circle, path, landing, and the way home of a flight that has failed. The rules
are those of dock/mission.py, one row per flight; what each flight does is planned there before the start.

Once per control step `decide` looks at what the modules believe and moves the setpoint; the truth is used only for judging
a flight. Then every module flies on its own controller (`alone`) until its flight has docked, and after that the docked
structure flies on one controller (`together`) or each module on its share of it (`apart`)."""
import warp as wp

from modular_uav.batch.air import Wings
from modular_uav.batch.bodies import turned
from modular_uav.batch.cages import Cages
from modular_uav.batch.control import Aim, Gains, Steering, centre_from, pull_together, steer
from modular_uav.batch.joints import Latches, Touches
from modular_uav.batch.sensors import Belief, Sensors, turn_along
from modular_uav.batch.tables import Bodies, f8, m33, quat, seconds, v3, v4
from modular_uav.dock import mission as rules
from modular_uav.dock import path

APPROACH, HOVER, CLIMB, FAILURE, RECOVER, FINAL, CIRCLE, PATH, LAND, DONE, HOME = range(11)
PHASES = ("APPROACH", "HOVER", "CLIMB", "FAILURE", "RECOVER", "FINAL", "CIRCLE", "PATH", "LAND", "DONE", "HOME")
NOT_YET = f8(-1.0)
FULL = f8(6.283185307179586)
MAX_TURN = f8(path.MAX_TURN)
LAB, DOWN_TILT, LIE_TILT, LIE_SPEED, DOWN_Z, HOME_TOL, REST_T, SHOW_T = (
    f8(getattr(rules, x)) for x in ("LAB", "DOWN_TILT", "LIE_TILT", "LIE_SPEED", "DOWN_Z", "HOME_TOL", "REST_T", "SHOW_T"))
PARTS, BETTER, SMOOTH = rules.Judge.PARTS, f8(rules.Judge.BETTER), f8(rules.Judge.SMOOTH)
SLOW_HZ = f8(rules.Mission.SLOW_HZ)
UNDECIDED, HELD, NO_BETTER = range(3)
FIRST, MEAN, WHOLE = range(3)                        # whose attitude and rate the controller sees: dock/mission.py, _seen
VIEWS = ("first", "mean", "whole")
# Why a flight, or one of its modules, was given up
NOT_A_NUMBER, LEFT, LIMIT, OVER, TIPPED, FLOOR, STUCK, AWAY, NO_LANDING = range(1, 10)
GROUND, NOTHING = -1, -2                             # what a bent cage hit, if not another module


def reason(why, phase, module, hit=NOTHING):
    """The words of dock/mission.py for a reason. module, and the module that it hit: within the flight."""
    how = "" if hit == NOTHING else " when it hit the ground" if hit == GROUND else f" when modules {min(module, hit)} and {max(module, hit)} collided"
    return {NOT_A_NUMBER: "crashed: a position or force is not a number", LEFT: f"crashed: module {module} left the lab",
            LIMIT: f"model limit: a cage bent too far{how}", OVER: "crashed: upside down",
            TIPPED: "crashed: tipped over", FLOOR: "crashed: lying on the floor", STUCK: f"stuck: {rules.STUCK.get(phase, '')}",
            AWAY: "landed away from its start", NO_LANDING: "did not land"}[why]


@wp.struct
class Route:
    """The plan of one flight."""
    offset: v3                             # m, where it takes place
    meet_z: f8                             # m
    rise_t: f8                             # s
    close_t: f8
    stage_scale: f8                        # how far the modules spread before they close in
    stage_z: f8                            # m
    snap_gap: f8                           # m
    patience: f8                           # s, settling time of the docked structure, and of the modules on their own
    patience_apart: f8
    check_hover: f8                        # m, what is good enough for the place and the shape in the hover, ...
    check_slot: f8
    check_final: f8                        # ... for the place after a failure ...
    check_land: f8                         # m/s, ... and for the landing
    fails: int
    fail_z: f8                             # m
    climb_rate: f8                         # m/s
    outage: f8                             # thrust left
    outage_t: f8                           # s
    recover_pos: f8                        # m
    recover_vel: f8                        # m/s
    recover_tilt: f8                       # deg
    recover_rate: f8                       # rad/s
    circles: int
    radius: f8                             # m
    laps: f8
    lap_t: f8                              # s
    way: int                               # the rows of Ways with its path, and how many; 0: none
    steps: int
    turn: f8                               # rad/s^2, how fast the rotors can turn the structure
    land_speed: f8                         # m/s
    land_low: f8
    land_slow: f8                          # m
    rest_z: f8                             # m, centre of mass on the ground
    touch_z: f8                            # m, above it: touched down
    mass: f8                               # kg
    central: int
    view: int                              # FIRST, MEAN or WHOLE
    carry: int                             # the docked controllers begin with what the modules learnt
    kp: f8                                 # exchange between neighbours
    kd: f8
    messages: int                          # the largest number of neighbours anywhere; 0: no messages


@wp.struct
class Ways:
    """Planned paths, one row per control step (dock/path.py)."""
    pos: wp.array(dtype=v3)                # m, from the place where the flight docks
    vel: wp.array(dtype=v3)
    acc: wp.array(dtype=v3)
    yaw: wp.array(dtype=f8)                # rad


@wp.struct
class Seats:
    """One row per module."""
    slot: wp.array(dtype=v3)               # m, from the centre of mass, assembly frame
    Q: wp.array(dtype=quat)                # module -> assembly
    lever: wp.array(dtype=v3)              # kg m, mass times slot
    spread: wp.array(dtype=m33)            # kg m^2, second moments of its own mass, assembly -> module
    start: wp.array(dtype=v3)              # m, on the ground
    yaw: wp.array(dtype=f8)                # rad, heading on the way in
    upright: wp.array(dtype=int)
    fails: wp.array(dtype=int)
    target: wp.array(dtype=v3)             # m, where it should be now
    off: wp.array(dtype=f8)                # s, when its motors stopped on the way home; negative: they run
    up: wp.array(dtype=f8)                 # s, when it last flew
    missed: wp.array(dtype=int)            # why it did not get home


@wp.struct
class Flights:
    """One row per flight: where it is in its mission, and what checks.py wants to know."""
    phase: wp.array(dtype=int)
    since: wp.array(dtype=f8)              # s
    over: wp.array(dtype=int)
    slow_turn: wp.array(dtype=v3)          # rad and rad/s, the slow part of what WHOLE and MEAN differ by
    slow_rate: wp.array(dtype=v3)
    pos: wp.array(dtype=v3)                # the setpoint
    vel: wp.array(dtype=v3)
    acc: wp.array(dtype=v3)
    yaw: wp.array(dtype=f8)
    up: wp.array(dtype=f8)                 # s, when it last flew
    judged: wp.array(dtype=f8)             # s, since when the judge watches, when it looked last, and when it was last not good enough
    looked: wp.array(dtype=f8)
    bad: wp.array(dtype=f8)
    now: wp.array(dtype=wp.vec2d)          # how far from done, smoothed
    part: wp.array(dtype=int)              # which part of its patience is on, and the worst of the last ones
    worst_of: wp.array2d(dtype=f8)
    centre: wp.array(dtype=v3)             # m, of the circle
    astray: wp.array(dtype=v4)             # m and rad, how far from the beginning of its path it was
    lead: wp.array(dtype=f8)               # s, to get there; negative: not yet on the path
    left: wp.array(dtype=f8)               # s, when it turned home, and whether it was landing already
    landing: wp.array(dtype=int)
    leg_from: wp.array(dtype=v3)
    leg_to: wp.array(dtype=v3)
    leg_time: wp.array(dtype=f8)           # s, 0: none yet
    off: wp.array(dtype=f8)                # s, motors of the docked structure off on the way home
    # what happened
    ended: wp.array(dtype=f8)              # s
    snap: wp.array(dtype=wp.vec2d)         # s and m, negative: never
    hover: wp.array(dtype=v3)              # m, error of the place and of the slots; 1: it held
    tilt: wp.array(dtype=f8)               # deg, worst in the failure
    before: wp.array(dtype=f8)             # m, height before the failure, and the lowest since
    lowest: wp.array(dtype=f8)
    failed: wp.array(dtype=wp.vec2d)       # sums of the thrust asked of the failing modules and given by them
    dropped: wp.array(dtype=wp.vec2d)      # m, fall during the failure; share of the thrust that was left
    recover: wp.array(dtype=wp.vec2d)      # s, m
    final: wp.array(dtype=wp.vec2d)        # m; 1: it held
    circle: wp.array(dtype=f8)             # m, worst; negative: not flown to the end
    worst: wp.array(dtype=f8)              # m, so far
    path: wp.array(dtype=f8)               # m, worst; negative: not flown to the end
    path_worst: wp.array(dtype=f8)         # m, so far
    land: wp.array(dtype=v3)               # m, deg, m/s
    gave_up: wp.array(dtype=f8)            # s
    why: wp.array(dtype=wp.vec4i)          # reason, phase, module, and what a bent cage hit
    home: wp.array(dtype=wp.vec2i)         # modules that got home, reason why not all did


@wp.struct
class Motion:
    pos: v3
    vel: v3
    R: m33
    w: v3


@wp.func
def tilt_of(R: m33):
    return wp.degrees(wp.acos(wp.clamp(R[2, 2], f8(-1.0), f8(1.0))))


@wp.func
def heading(R: m33):
    return wp.atan2(R[1, 0], R[0, 0])


@wp.func
def smooth(x: f8):
    s = wp.clamp(x, f8(0.0), f8(1.0))
    return s - wp.sin(FULL * s) / FULL


@wp.func
def fallen(tilt: f8, speed: f8, floor: bool):
    """How a body lies, or 0: it may be flying."""
    if tilt > DOWN_TILT or (tilt > LIE_TILT and speed < LIE_SPEED):
        return wp.where(tilt > f8(120.0), OVER, TIPPED)
    return wp.where(floor, FLOOR, 0)


@wp.func
def rests(tilt: f8, away: f8):
    """Why a body that touched down is not home, or 0."""
    how = fallen(tilt, f8(1e9), False)
    return wp.where(how != 0, how, wp.where(away > HOME_TOL, AWAY, 0))


@wp.func
def way_in(r: Route, s: Seats, i: int, t: f8):
    """Where module i should be at time t of the approach: up to a staging point, then into its slot."""
    rise, close, one = smooth(t / r.rise_t), smooth((t - r.rise_t) / r.close_t), f8(1.0)
    scale, z = r.stage_scale - (r.stage_scale - one) * close, r.stage_z + (r.meet_z - r.stage_z) * close
    p, g = s.slot[i], s.start[i] - r.offset
    return r.offset + v3((one - rise) * g[0] + rise * scale * p[0], (one - rise) * g[1] + rise * scale * p[1],
                         (one - rise) * g[2] + rise * (z + scale * p[2]))


@wp.func
def turning(M: m33, X: m33):
    """rad or rad/s: how far the rotation nearest to B has to turn from R for M = R^T B to take up the skew part of X."""
    skew = v3(X[2, 1] - X[1, 2], X[0, 2] - X[2, 0], X[1, 0] - X[0, 1])
    return wp.inverse(wp.trace(M) * wp.identity(n=3, dtype=f8) - f8(0.5) * (M + wp.transpose(M))) @ skew


@wp.func
def nearest(B: m33, q: quat):
    """The rotation that makes tr(R^T B) largest (dock/mission.py, _nearest), by Newton's method from one nearby."""
    for _ in range(4):
        M = wp.transpose(wp.quat_to_matrix(q)) @ B
        q = turned(q, turning(M, M), f8(1.0))
    return wp.normalize(q)


@wp.func
def believed(b: Bodies, e: Belief, s: Seats, m: Flights, r: Route, f: int, first: int, last: int, share_of_slow: f8):
    """The docked structure as its controller sees it: dock/mission.py, _seen. share_of_slow: how much of the way the slow part follows
    now; once per control step, then 0."""
    out, Q, mean, B, change = Motion(), wp.quat_to_matrix(s.Q[first]), m33(), m33(), m33()
    for i in range(first, last):
        share = b.mass[i] / r.mass
        out.pos = out.pos + e.pos[i] * share
        out.vel = out.vel + e.vel[i] * share
        if r.view != FIRST:
            out.w = out.w + wp.quat_rotate(s.Q[i], e.w[i]) * share
            mean = mean + e.R[i] @ wp.transpose(wp.quat_to_matrix(s.Q[i])) * share
            B = B + wp.outer(e.pos[i] - e.pos[first], s.lever[i]) + e.R[i] @ s.spread[i]
            change = change + wp.outer(e.vel[i] - e.vel[first], s.lever[i]) + e.R[i] @ wp.skew(e.w[i]) @ s.spread[i]
    out.R = e.R[first] @ wp.transpose(Q)
    if r.view == FIRST:
        out.w = Q @ e.w[first]
        return out
    q = nearest(mean, wp.quat_from_matrix(out.R))
    out.R = wp.quat_to_matrix(q)
    if r.view == WHOLE:
        R = wp.quat_to_matrix(nearest(B, q))
        D = wp.transpose(out.R) @ R
        turn = v3(D[2, 1] - D[1, 2], D[0, 2] - D[2, 0], D[1, 0] - D[0, 1]) * f8(0.5)
        rate = turning(wp.transpose(R) @ B, wp.transpose(R) @ change) - out.w
        m.slow_turn[f] = m.slow_turn[f] + (turn - m.slow_turn[f]) * share_of_slow
        m.slow_rate[f] = m.slow_rate[f] + (rate - m.slow_rate[f]) * share_of_slow
        out.R = wp.quat_to_matrix(turned(q, turn - m.slow_turn[f], f8(1.0)))
        out.w = out.w + rate - m.slow_rate[f]
    return out


@wp.func
def true_motion(b: Bodies, s: Seats, r: Route, first: int, last: int):
    """Where the structure really is, as a whole: what a flight is judged by."""
    out, B = Motion(), m33()
    for i in range(first, last):
        share = b.mass[i] / r.mass
        out.pos = out.pos + b.pos[i] * share
        out.vel = out.vel + b.vel[i] * share
        B = B + wp.outer(b.pos[i] - b.pos[first], s.lever[i]) + wp.quat_to_matrix(b.q[i]) @ s.spread[i]
    out.R = wp.quat_to_matrix(nearest(B, b.q[first] * wp.quat_inverse(s.Q[first])))
    return out


@wp.func
def watch_from(m: Flights, f: int, t: f8):
    """The judge begins anew."""
    m.judged[f] = t
    m.looked[f] = NOT_YET
    m.bad[f] = t
    m.part[f] = 0
    m.worst_of[f, 0] = f8(0.0)


@wp.func
def judge(m: Flights, f: int, t: f8, off: wp.vec2d, patience: f8):
    """Is the phase over? off: two measures of how far it is from done, as shares of good enough. The rule: dock/mission.py, Judge."""
    if m.looked[f] < f8(0.0):
        m.now[f] = off
    else:
        m.now[f] = m.now[f] + (off - m.now[f]) * (f8(1.0) - wp.exp((m.looked[f] - t) / (SMOOTH * patience)))
    m.looked[f] = t
    y = wp.max(m.now[f][0], m.now[f][1])
    if y > f8(1.0):
        m.bad[f] = t
    elif t - m.bad[f] >= patience:
        return HELD
    part = int((t - m.judged[f]) / patience * f8(PARTS))
    while m.part[f] < part:
        m.part[f] = m.part[f] + 1
        m.worst_of[f, m.part[f] % (PARTS + 1)] = f8(0.0)
    here = part % (PARTS + 1)
    m.worst_of[f, here] = wp.max(m.worst_of[f, here], y)
    if y <= f8(1.0) or part < PARTS:
        return UNDECIDED
    worst = f8(0.0)
    for k in range(PARTS + 1):
        worst = wp.max(worst, m.worst_of[f, k])
    return wp.where(y >= (f8(1.0) - BETTER) * worst, NO_BETTER, UNDECIDED)


@wp.func
def share(off: f8):
    """One measure for the judge."""
    return wp.vec2d(off, f8(0.0))


@wp.func
def enter(m: Flights, f: int, phase: int, t: f8):
    m.phase[f] = phase
    m.since[f] = t
    watch_from(m, f, t)


@wp.func
def onward(m: Flights, r: Route, f: int, t: f8):
    """The next phase of the plan."""
    p = m.phase[f] + 1
    if p == CLIMB and r.fails == 0:
        p = CIRCLE
    if p == CIRCLE and r.circles == 0:
        p = PATH
    if p == PATH and r.steps == 0:
        p = LAND
    enter(m, f, p, t)


@wp.func
def finish(m: Flights, f: int, t: f8, why: int, module: int, landed: int):
    """The flight is over. why: 0, or the reason that not everything got home."""
    if m.gave_up[f] < f8(0.0):
        m.gave_up[f] = t
        m.why[f] = wp.vec4i(why, m.phase[f], module, NOTHING)
    if m.phase[f] == HOME:
        m.home[f] = wp.vec2i(landed, why)
    m.over[f] = 1
    m.ended[f] = t


@wp.func
def give_up(m: Flights, s: Seats, f: int, first: int, last: int, t: f8, why: int, module: int):
    """The mission has failed. The first time: fly home. On the way home: that failed too."""
    if m.gave_up[f] >= f8(0.0):
        finish(m, f, t, why, module, 0)
        return
    m.gave_up[f] = t
    m.why[f] = wp.vec4i(why, m.phase[f], module, NOTHING)
    m.left[f] = t
    m.landing[f] = wp.where(m.phase[f] == LAND or m.phase[f] == DONE, 1, 0)
    m.up[f] = t
    for i in range(first, last):
        s.up[i] = t
    enter(m, f, HOME, t)


@wp.func
def struck(hits: Touches, f: int, module: int):
    """What a module presses against hardest in this step: a module, the ground or nothing."""
    other, deepest = int(NOTHING), f8(-1.0)
    for k in range(hits.first[f], hits.first[f] + hits.count[f]):
        pair = hits.module[k]
        if (pair[0] == module or pair[1] == module) and hits.depth[k] > deepest:
            deepest = hits.depth[k]
            other = wp.where(pair[0] == module, pair[1], pair[0])
    return other


@wp.func
def watch_over(b: Bodies, c: Cages, hits: Touches, s: Seats, m: Flights, f: int, first: int, last: int, t: f8):
    """Give up when the simulation has come apart: numbers that are none, a module thrown out of the lab, a cage bent
    further than its model goes."""
    bent = int(-1)
    for i in range(first, last):
        if not (wp.isfinite(b.pos[i]) and wp.isfinite(b.vel[i]) and wp.isfinite(b.force[i]) and wp.isfinite(b.torque[i])):
            finish(m, f, t, NOT_A_NUMBER, i, 0)
            return
        if bent < 0 and c.bent[i] == 1:
            bent = i
    for i in range(first, last):
        if s.missed[i] == 0 and wp.min(wp.length(b.pos[i] - s.start[i]), wp.length(b.pos[i] - s.target[i])) > LAB:
            s.missed[i] = LEFT
            if m.snap[f][0] < f8(0.0):
                s.off[i] = t
            if m.gave_up[f] < f8(0.0):
                give_up(m, s, f, first, last, t, LEFT, i)
    if m.gave_up[f] < f8(0.0) and bent >= 0:
        give_up(m, s, f, first, last, t, LIMIT, bent)
        m.why[f][3] = struck(hits, f, bent)


@wp.func
def dock(b: Bodies, z: Sensors, e: Belief, l: Latches, s: Seats, m: Flights, r: Route, f: int, first: int, last: int, alone: wp.array(dtype=Gains),
         mine: Steering, central: wp.array(dtype=Gains), ours: Steering, shared: wp.array(dtype=Gains), parts: Steering, t: f8, gap: f8):
    """Close every latch, turning tilted modules first; and hand over what the modules learnt on the way in."""
    R = e.R[first] @ wp.transpose(wp.quat_to_matrix(wp.quat_from_axis_angle(v3(f8(0.0), f8(0.0), f8(1.0)), s.yaw[first])))
    for i in range(first, last):
        if s.upright[i] == 0:
            q = wp.normalize(wp.quat_from_matrix(R @ wp.quat_to_matrix(s.Q[i])))
            turn_along(z, e, i, b.q[i], q)
            b.q[i] = q
            b.w[i] = v3()
    for k in range(l.first[f], l.first[f + 1]):
        l.closed[k] = 1
    learnt = v3()
    for i in range(first, last):
        if r.carry == 1:
            own = mine.sum_pos[i] * (alone[i].KI / central[f].KI)
            learnt = learnt + own * (b.mass[i] / r.mass)
            parts.sum_pos[i] = own
        g = alone[i]
        torque = -(g.J @ wp.cw_mul(g.KiR, mine.sum_turn[i]))
        for n in range(g.rotors):
            parts.trim[shared[i].first + n] = wp.dot(mine.turn[g.first + n], torque)
    if r.carry == 1:
        ours.sum_pos[f] = learnt
    m.snap[f] = wp.vec2d(t, gap)
    enter(m, f, HOVER, t)


@wp.func
def descend(m: Flights, r: Route, f: int, seen: Motion, dt: f8):
    """Lower the setpoint by one step. True on touchdown."""
    p = m.pos[f]
    speed = wp.where(p[2] > r.land_slow, r.land_speed, r.land_low)
    m.pos[f] = v3(p[0], p[1], wp.max(p[2] - speed * dt, f8(0.0)))
    return seen.pos[2] < r.rest_z + r.touch_z and wp.abs(seen.vel[2]) < f8(0.1)


@wp.func
def follow(m: Flights, ways: Ways, r: Route, f: int, t: f8, dt: f8):
    """One step along the planned path, after the structure has got to its beginning. True at its end."""
    zero, one = f8(0.0), f8(1.0)
    if m.lead[f] < zero:
        d, turn = m.pos[f] - r.offset - ways.pos[r.way], wp.atan2(wp.sin(m.yaw[f]), wp.cos(m.yaw[f]))
        far, angle = wp.length(d), wp.abs(turn)
        m.astray[f] = v4(d[0], d[1], d[2], turn)
        m.lead[f] = zero
        if wp.max(far, angle) > f8(1e-6):
            m.lead[f] = wp.max(wp.max(f8(2.0) * far / r.land_speed, one), wp.max(f8(2.0) * angle / MAX_TURN, wp.sqrt(FULL * angle / r.turn)))
    spent, lead = t - m.since[f], m.lead[f]
    k = wp.clamp(int(wp.rint((spent - lead) / dt)), 0, r.steps - 1)
    m.pos[f] = r.offset + ways.pos[r.way + k]
    m.vel[f] = ways.vel[r.way + k]
    m.acc[f] = ways.acc[r.way + k]
    m.yaw[f] = ways.yaw[r.way + k]
    if spent < lead:
        x = spent / lead
        left, d = one - smooth(x), v3(m.astray[f][0], m.astray[f][1], m.astray[f][2])
        m.pos[f] = m.pos[f] + d * left
        m.yaw[f] = m.yaw[f] + m.astray[f][3] * left
        m.vel[f] = d * (-(one - wp.cos(FULL * x)) / lead)
        m.acc[f] = d * (-FULL / (lead * lead) * wp.sin(FULL * x))
    return k == r.steps - 1


@wp.func
def go_home(m: Flights, s: Seats, r: Route, f: int, first: int, last: int, seen: Motion, true: Motion, t: f8, dt: f8):
    """Docked: back over the start as one, then down. One that was landing already only goes down."""
    zero, one, missed = f8(0.0), f8(1.0), int(0)
    if m.leg_time[f] == zero:
        goal = v3(r.offset[0], r.offset[1], wp.max(seen.pos[2], r.meet_z))
        if m.landing[f] == 1:
            goal = seen.pos
        m.yaw[f] = heading(seen.R)
        m.acc[f] = v3()
        m.leg_from[f] = seen.pos
        m.leg_to[f] = goal
        m.leg_time[f] = wp.max(f8(2.0) * wp.length(goal - seen.pos) / r.land_speed, one)
    for i in range(first, last):
        missed = wp.max(missed, s.missed[i])
    way, T = m.leg_to[f] - m.leg_from[f], m.leg_time[f]
    x = (t - m.since[f]) / T
    if m.off[f] >= zero:
        if t - m.off[f] >= REST_T:
            away = wp.length(v3(true.pos[0] - r.offset[0], true.pos[1] - r.offset[1], zero))
            bad = rests(tilt_of(true.R), wp.where(m.landing[f] == 1, zero, away))
            finish(m, f, t, bad, -1, wp.where(bad == 0, last - first, 0))
    elif missed != 0:                                         # torn apart: only shown
        if t - m.since[f] > SHOW_T:
            finish(m, f, t, missed, -1, 0)
    elif x < one:
        watch_from(m, f, t)
        m.pos[f] = m.leg_from[f] + way * smooth(x)
        m.vel[f] = way * ((one - wp.cos(FULL * x)) / T)
    else:
        m.vel[f] = v3()
        if descend(m, r, f, seen, dt) and tilt_of(seen.R) < LIE_TILT:
            m.off[f] = t
        elif judge(m, f, t, share((seen.pos[2] - r.rest_z) / r.touch_z), r.patience) != UNDECIDED:
            finish(m, f, t, STUCK, -1, 0)


@wp.func
def go_home_apart(b: Bodies, e: Belief, m: Flights, s: Seats, r: Route, f: int, first: int, last: int, t: f8):
    """Not docked: each module flies back the way it came and lands where it started. Which ones are down?"""
    left, latest, flying, bad = wp.min(m.left[f], r.rise_t + r.close_t) - (t - m.since[f]), f8(0.0), int(0), int(0)
    high, verdict = f8(0.0), int(UNDECIDED)
    for i in range(first, last):
        if s.off[i] < f8(0.0):
            high = wp.max(high, (b.pos[i][2] - s.start[i][2]) / r.touch_z)
            flying += 1
    if left > f8(0.0):
        watch_from(m, f, t)
    elif flying > 0:
        verdict = judge(m, f, t, share(high), r.patience_apart)
    flying = int(0)
    for i in range(first, last):
        if s.off[i] < f8(0.0):
            z, low = b.pos[i][2], b.pos[i][2] < s.start[i][2] + DOWN_Z
            target = way_in(r, s, i, wp.max(left, f8(0.0)))[2] + wp.min(left, f8(0.0)) * r.land_low
            how = fallen(tilt_of(wp.quat_to_matrix(b.q[i])), wp.length(b.vel[i]), low and wp.max(target, f8(0.0)) > z + f8(0.1))
            if how == 0:
                s.up[i] = t
            if left <= f8(0.0) and e.pos[i][2] < s.start[i][2] + r.touch_z and wp.abs(e.vel[i][2]) < f8(0.1) and how == 0:
                s.off[i] = t
            elif t - s.up[i] > r.patience_apart:
                s.off[i] = t
                s.missed[i] = how
            elif verdict != UNDECIDED:
                s.off[i] = t
                s.missed[i] = NO_LANDING
        if s.off[i] < f8(0.0):
            flying += 1
        latest = wp.max(latest, s.off[i])
        bad = wp.max(bad, s.missed[i])
    if flying == 0 and t - latest >= wp.where(bad != 0, SHOW_T, REST_T):
        home, which = int(0), int(-1)
        for i in range(first, last):
            d = b.pos[i] - s.start[i]
            how = rests(tilt_of(wp.quat_to_matrix(b.q[i])), wp.length(v3(d[0], d[1], f8(0.0))))
            if how != 0 and s.missed[i] == 0:
                s.missed[i] = how
            if s.missed[i] == 0:
                home += 1
            elif which < 0:
                which = i
                bad = s.missed[i]
        finish(m, f, t, bad, which, home)


@wp.kernel
def decide(b: Bodies, a: Wings, c: Cages, l: Latches, z: Sensors, e: Belief, s: Seats, m: Flights, route: wp.array(dtype=Route), first: wp.array(dtype=int),
           alone: wp.array(dtype=Gains), mine: Steering, central: wp.array(dtype=Gains), ours: Steering,
           shared: wp.array(dtype=Gains), parts: Steering, hits: Touches, ways: Ways, clock: wp.array(dtype=int), dt: f8, control_dt: f8):
    f = wp.tid()
    if m.over[f] == 1:
        return
    r, t, begin, end, zero, one = route[f], seconds(clock, dt), first[f], first[f + 1], f8(0.0), f8(1.0)
    watch_over(b, c, hits, s, m, f, begin, end, t)
    if m.over[f] == 1:
        return
    if m.phase[f] == APPROACH:
        gap = f8(0.0)
        for k in range(l.first[f], l.first[f + 1]):
            i, j = l.pair[k][0], l.pair[k][1]
            gap = wp.max(gap, wp.length(b.pos[j] - b.pos[i] - (s.slot[j] - s.slot[i])))
        if gap < r.snap_gap and t > r.rise_t:
            dock(b, z, e, l, s, m, r, f, begin, end, alone, mine, central, ours, shared, parts, t, gap)
        elif t <= r.rise_t + r.close_t:
            watch_from(m, f, t)                               # they are still on the way in
        elif judge(m, f, t, share(gap / r.snap_gap), r.patience_apart) != UNDECIDED:
            give_up(m, s, f, begin, end, t, STUCK, -1)
    if m.phase[f] == APPROACH:
        return
    if m.phase[f] == HOME and m.snap[f][0] < zero:
        go_home_apart(b, e, m, s, r, f, begin, end, t)
        return

    seen = believed(b, e, s, m, r, f, begin, end, one - wp.exp(-FULL * SLOW_HZ * control_dt))
    true, was = true_motion(b, s, r, begin, end), v3(m.pos[f])
    error, off, phase, spent = wp.length(seen.pos - was), wp.length(true.pos - was), m.phase[f] + 0, t - m.since[f]
    if phase == HOVER:
        worst, R0 = f8(0.0), wp.transpose(true.R)
        for i in range(begin, end):
            worst = wp.max(worst, wp.length(R0 @ (b.pos[i] - b.pos[begin]) - (s.slot[i] - s.slot[begin])))
        verdict = judge(m, f, t, wp.vec2d(off / r.check_hover, worst / r.check_slot), r.patience)
        if verdict != UNDECIDED:
            m.hover[f] = v3(m.now[f][0] * r.check_hover, m.now[f][1] * r.check_slot, wp.where(verdict == HELD, one, zero))
            onward(m, r, f, t)
    elif phase == CLIMB:
        dz = r.fail_z - r.meet_z
        climbed = wp.min(r.climb_rate * spent, wp.abs(dz))
        m.pos[f] = v3(r.offset[0], r.offset[1], r.meet_z + wp.sign(dz) * climbed)
        still = wp.max(wp.length(seen.pos - m.pos[f]) / f8(0.03), wp.length(seen.vel) / f8(0.05))
        if climbed < wp.abs(dz):
            watch_from(m, f, t)                               # still on the way
        elif still < one:
            m.before[f] = true.pos[2]
            onward(m, r, f, t)
        elif judge(m, f, t, share(still), r.patience) != UNDECIDED:
            give_up(m, s, f, begin, end, t, STUCK, -1)
    elif phase == FAILURE:
        m.tilt[f] = wp.max(m.tilt[f], tilt_of(true.R))
        m.lowest[f] = wp.min(m.lowest[f], true.pos[2])
        asked, given = f8(0.0), f8(0.0)
        for i in range(begin, end):
            if s.fails[i] == 1:
                now, g = a.thrust[i], alone[i]
                given = given + now[0] + now[1] + now[2] + now[3]
                for n in range(g.rotors):
                    asked = asked + wp.where(r.central == 1, ours.thrust[central[f].first + g.first - alone[begin].first + n],
                                             parts.thrust[shared[i].first + n])
        m.failed[f] = m.failed[f] + wp.vec2d(asked, given)
        if spent >= r.outage_t:
            if r.central == 1:
                m.pos[f] = v3(seen.pos[0], seen.pos[1], wp.max(seen.pos[2], r.meet_z))
                m.yaw[f] = heading(seen.R)
            m.dropped[f] = wp.vec2d(m.before[f] - m.lowest[f], wp.where(m.failed[f][0] != zero, m.failed[f][1] / m.failed[f][0], one))
            onward(m, r, f, t)
    elif phase == RECOVER:
        if r.central == 1 and tilt_of(seen.R) > r.recover_tilt:          # the heading is free while it is tilted
            m.yaw[f] = heading(seen.R)
        m.lowest[f] = wp.min(m.lowest[f], true.pos[2])
        still = wp.max(wp.max(error / r.recover_pos, wp.length(seen.vel) / r.recover_vel),
                       wp.max(tilt_of(seen.R) / r.recover_tilt, wp.length(seen.w) / r.recover_rate))
        if still < one:
            m.recover[f] = wp.vec2d(spent, m.lowest[f])
            onward(m, r, f, t)
        elif judge(m, f, t, share(still), r.patience) != UNDECIDED:
            give_up(m, s, f, begin, end, t, STUCK, -1)
    elif phase == FINAL:
        verdict = judge(m, f, t, share(off / r.check_final), r.patience)
        if verdict != UNDECIDED:
            m.final[f] = wp.vec2d(m.now[f][0] * r.check_final, wp.where(verdict == HELD, one, zero))
            onward(m, r, f, t)
    elif phase == CIRCLE:
        if m.worst[f] < zero:
            m.worst[f] = zero
            m.centre[f] = m.pos[f] - v3(r.radius, zero, zero)
        T = r.laps * r.lap_t
        x = wp.min(spent / T, one)
        turns, speed, gain = FULL * r.laps * smooth(x), f8(0.0), f8(0.0)
        if x < one:
            speed = FULL * r.laps / T * (one - wp.cos(FULL * x))
            gain = FULL * FULL * r.laps / (T * T) * wp.sin(FULL * x)
        along, out = v3(-wp.sin(turns), wp.cos(turns), zero), v3(wp.cos(turns), wp.sin(turns), zero)
        m.pos[f] = m.centre[f] + out * r.radius
        m.vel[f] = along * (r.radius * speed)
        m.acc[f] = (along * gain - out * (speed * speed)) * r.radius
        m.worst[f] = wp.max(m.worst[f], wp.length(true.pos - m.pos[f]))
        if x >= one:
            m.circle[f] = m.worst[f]
            onward(m, r, f, t)
    elif phase == PATH:
        there = follow(m, ways, r, f, t, control_dt)
        m.path_worst[f] = wp.max(m.path_worst[f], wp.length(true.pos - m.pos[f]))
        if there:
            m.path[f] = m.path_worst[f]
            onward(m, r, f, t)
    elif phase == LAND:
        if descend(m, r, f, seen, control_dt):
            onward(m, r, f, t)
        elif judge(m, f, t, share((seen.pos[2] - r.rest_z) / r.touch_z), r.patience) != UNDECIDED:
            give_up(m, s, f, begin, end, t, STUCK, -1)
    elif phase == DONE:                                       # motors off: judged once it lies still
        speed = wp.length(true.vel)
        verdict = judge(m, f, t, share(speed / r.check_land), r.patience)
        if spent >= REST_T and (speed < r.check_land or verdict != UNDECIDED):
            m.land[f] = v3(true.pos[2], tilt_of(true.R), speed)
            m.over[f] = 1
            m.ended[f] = t
    elif phase == HOME:
        go_home(m, s, r, f, begin, end, seen, true, t, control_dt)
    if m.over[f] == 1:
        return

    # will it fly again? A failure may throw it on the floor: what counts is whether it gets up afterwards
    phase = m.phase[f]
    low = true.pos[2] < r.rest_z + DOWN_Z and m.pos[f][2] > true.pos[2] + f8(0.1)
    how, why = fallen(tilt_of(true.R), wp.length(true.vel), low), int(0)
    if phase == FAILURE or how == 0 or m.off[f] >= zero:
        m.up[f] = t
    elif t - m.up[f] > r.patience:
        why = how
    if why != 0:
        give_up(m, s, f, begin, end, t, why, -1)
    for i in range(begin, end):
        s.target[i] = m.pos[f] + seen.R @ s.slot[i]


@wp.kernel
def fly_alone(b: Bodies, e: Belief, s: Seats, m: Flights, route: wp.array(dtype=Route), gains: wp.array(dtype=Gains), mine: Steering,
              clock: wp.array(dtype=int), dt: f8, control_dt: f8):
    """Before docking, and home again if it never docked."""
    i = wp.tid()
    f = b.flight[i]
    if m.over[f] == 1 or m.snap[f][0] >= f8(0.0):
        return
    r, t, zero, aim = route[f], seconds(clock, dt), f8(0.0), Aim()
    if m.phase[f] == APPROACH:
        aim.pos = way_in(r, s, i, t)
        aim.vel = (way_in(r, s, i, t + control_dt) - aim.pos) / control_dt
    else:
        left = wp.min(m.left[f], r.rise_t + r.close_t) - (t - m.since[f])
        p = way_in(r, s, i, wp.max(left, zero))
        aim.vel = (way_in(r, s, i, wp.max(left - control_dt, zero)) - p) / control_dt
        aim.pos = v3(p[0], p[1], wp.max(p[2] + wp.min(left, zero) * r.land_low, zero))
    aim.yaw = s.yaw[i]
    s.target[i] = aim.pos
    steer(gains[i], mine, i, e.pos[i], e.vel[i], e.R[i], e.w[i], aim, control_dt)


@wp.kernel
def fly_together(b: Bodies, e: Belief, s: Seats, m: Flights, route: wp.array(dtype=Route), first: wp.array(dtype=int), gains: wp.array(dtype=Gains),
                 ours: Steering, control_dt: f8):
    """One controller for the docked structure."""
    f = wp.tid()
    if m.over[f] == 1 or m.snap[f][0] < f8(0.0) or route[f].central == 0 or m.phase[f] == DONE or m.off[f] >= f8(0.0):
        return
    seen, aim = believed(b, e, s, m, route[f], f, first[f], first[f + 1], f8(0.0)), Aim()
    aim.pos = m.pos[f]
    aim.vel = m.vel[f]
    aim.acc = m.acc[f]
    aim.yaw = m.yaw[f]
    steer(gains[f], ours, f, seen.pos, seen.vel, seen.R, seen.w, aim, control_dt)


@wp.kernel
def look_around(e: Belief, s: Seats, b: Bodies, m: Flights, place: wp.array(dtype=v3), speed: wp.array(dtype=v3)):
    """How far the structure is off its setpoint, as each docked module sees it from its own place in it."""
    i = wp.tid()
    f = b.flight[i]
    arm = centre_from(s.slot[i], s.Q[i], e.R[i])
    place[i] = e.pos[i] - arm - m.pos[f]
    speed[i] = e.vel[i] - wp.cross(e.R[i] @ e.w[i], arm) - m.vel[f]


@wp.kernel
def fly_apart(b: Bodies, e: Belief, l: Latches, s: Seats, m: Flights, route: wp.array(dtype=Route), gains: wp.array(dtype=Gains), parts: Steering,
              place: wp.array(dtype=v3), speed: wp.array(dtype=v3), control_dt: f8):
    """Every docked module on its share of the controller; neighbours may tell each other how far off they are."""
    i = wp.tid()
    f = b.flight[i]
    r = route[f]
    if m.over[f] == 1 or m.snap[f][0] < f8(0.0) or r.central == 1 or m.phase[f] == DONE or m.off[f] >= f8(0.0):
        return
    aim, Q = Aim(), wp.quat_to_matrix(s.Q[i])
    aim.pos = m.pos[f]
    aim.vel = m.vel[f]
    aim.acc = m.acc[f]
    aim.yaw = m.yaw[f]
    if r.messages > 0:
        aim.acc = aim.acc + pull_together(i, l.pair, l.grip_first, l.grip, place, speed, r.kp, r.kd, r.messages)
    steer(gains[i], parts, i, place[i] + m.pos[f], speed[i] + m.vel[f], e.R[i] @ wp.transpose(Q), Q @ e.w[i], aim, control_dt)


@wp.kernel
def ask(b: Bodies, s: Seats, m: Flights, route: wp.array(dtype=Route), kf: wp.array(dtype=f8), alone: wp.array(dtype=Gains), mine: Steering,
        central: wp.array(dtype=Gains), ours: Steering, first: wp.array(dtype=int), shared: wp.array(dtype=Gains), parts: Steering, rpm: wp.array(dtype=v4)):
    """Thrust asked for -> rotor speeds. kf: N per rpm^2. A failing module gives less than it is asked, and nobody is told."""
    i = wp.tid()
    f = b.flight[i]
    out, docked, r = v4(), m.snap[f][0] >= f8(0.0), route[f]
    if m.over[f] == 0 and not (docked and (m.phase[f] == DONE or m.off[f] >= f8(0.0))) and not (not docked and s.off[i] >= f8(0.0)):
        for n in range(4):
            T = f8(mine.thrust[alone[i].first + n])
            if docked:
                if r.central == 1:
                    T = ours.thrust[central[f].first + alone[i].first - alone[first[f]].first + n]
                else:
                    T = parts.thrust[shared[i].first + n]
                if m.phase[f] == FAILURE and s.fails[i] == 1:
                    T = T * r.outage
            out[n] = wp.sqrt(T / kf[i])
    rpm[i] = out
