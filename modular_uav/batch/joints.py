"""Contacts between cages and with the ground, and the latches between docked cages, solved together. Level: L1.
Equations and sources: physics/structure/{compliance,contact,docking}.py.

The same system as there, cut into independent pieces. A closed latch is a block of six rows. How two latches answer to each
other through the cage they share is a sum over its modes; with a = move - lead / m, t = turn - b, b = swing / J per mode,
and c the place of a latch on its cage, both in the cage's frame,

    offset - offset      dt^2 (1 / m + [c]^T J^-1 [c']) + sum w^2 (a + [c] b) (a' + [c'] b)^T
    offset - rotation    dt^2 [c]^T J^-1                + sum w^2 (a + [c] b) t'^T
    rotation - rotation  dt^2 J^-1                      + sum w^2 t t'^T            w^2 = dt^2 / held(omega)

and the sums over the modes of a a'^T, a b^T, b b^T, a t'^T, t b^T and t t'^T do not change during a flight.

Latches that share no cage are eliminated at the same time, in an order worked out before the flight (build.elimination).
Contacts only push, so they come last: the latches are eliminated from their rows, and what is left is solved in blocks of four
contacts, by guessing which of them push, solving for those, and correcting the guess until it holds."""
import warp as wp

from modular_uav.batch.cages import CageLaw, Cages, held
from modular_uav.batch.sensors import cross_matrix
from modular_uav.batch.tables import Bodies, f8, m33, quat, seconds, v3, v4

FACE_SLACK, FACE_DEPTH = f8(0.0005), f8(0.01)                 # m, see physics/structure/contact.py
RODS, NEVER = -2, -1                                          # Pairs.meet: rods can touch, nothing can; else the latch whose face can
v6 = wp.types.vector(length=6, dtype=wp.float64)
m66 = wp.types.matrix(shape=(6, 6), dtype=wp.float64)
m44 = wp.mat44d
ROUNDS = 12                                                   # guesses at most; three have always been enough


@wp.struct
class JointLaw:
    """One row per flight."""
    hold: f8                               # N/m, a latch
    hold_turn: f8                          # N m/rad
    push: f8                               # N/m, a contact
    damp: f8                               # N s/m
    friction: f8


@wp.struct
class Latches:
    """One row per pair that docks; side 0 is the first module of the pair."""
    first: wp.array(dtype=int)             # (F + 1,)
    flight: wp.array(dtype=int)
    pair: wp.array(dtype=wp.vec2i)
    centre: wp.array2d(dtype=v3)           # (L, 2) m, its place on each cage at rest, body frame
    move: wp.array3d(dtype=v3)             # (L, 2, modes) m per mode, body frame
    turn: wp.array3d(dtype=v3)             # (L, 2, modes) rad per mode
    ab: wp.array2d(dtype=m33)              # (L, 2) sums over the modes, see above
    tb: wp.array2d(dtype=m33)
    aa: wp.array2d(dtype=m33)              # of a side with itself
    at: wp.array2d(dtype=m33)
    tt: wp.array2d(dtype=m33)
    bb: wp.array(dtype=m33)                # (M,) of a module
    docked: wp.array(dtype=quat)           # attitude of the second module in the first one's frame
    offset: wp.array(dtype=v3)             # m, its place there
    face: wp.array(dtype=f8)               # m, radius of the face they share, 0: none
    capture: wp.array(dtype=f8)            # s
    most: wp.array(dtype=wp.vec2d)         # N and N m, what it holds
    grip_first: wp.array(dtype=int)        # (M + 1,) the latches of a module: (latch, side)
    grip: wp.array(dtype=wp.vec2i)
    # what changes
    closed: wp.array(dtype=int)
    start: wp.array(dtype=f8)              # s, first step after it closed; negative: not yet
    begin: wp.array2d(dtype=v3)            # (L, 4) m, rad and their rates it closed with, first module's frame
    place: wp.array2d(dtype=v3)            # (L, 2) m, its place on each cage now, body frame
    scale: wp.array(dtype=wp.vec2d)        # of its rows of offset and rotation
    force: wp.array(dtype=v3)              # N and N m on the first module, world
    moment: wp.array(dtype=v3)
    broke: wp.array(dtype=f8)              # s, when it broke; negative: it did not
    pull: wp.array2d(dtype=v3)             # (M, 2) N and N m, world: all latches of a module together


@wp.struct
class System:
    """The latches' equations in blocks of six. Blocks 0 to L - 1 are the diagonal."""
    # latches that share a cage
    block: wp.array(dtype=int)
    latch: wp.array(dtype=wp.vec2i)        # row and column: the row is eliminated first
    side: wp.array(dtype=wp.vec2i)
    module: wp.array(dtype=int)
    aa: wp.array(dtype=m33)
    at: wp.array(dtype=m33)
    ta: wp.array(dtype=m33)
    tt: wp.array(dtype=m33)
    # the order: lists sorted by level, all latches of a level are eliminated at once
    pivot: wp.array(dtype=int)             # latch
    row: wp.array(dtype=wp.vec2i)          # block to the right of a pivot, and the pivot
    target: wp.array(dtype=wp.vec3i)       # block that changes, and its share of `source`
    source: wp.array(dtype=wp.vec2i)       # minus A[first]^T U[second]
    drain: wp.array(dtype=wp.vec3i)        # latch whose right-hand side changes, and its share of `from_`
    from_: wp.array(dtype=wp.vec2i)        # minus U[first]^T b[second]
    right_first: wp.array(dtype=int)       # (L + 1,) the blocks right of a latch: (block, column)
    right: wp.array(dtype=wp.vec2i)
    # numbers
    A: wp.array(dtype=m66)
    U: wp.array(dtype=m66)                 # inverse of the pivot times the block
    D: wp.array(dtype=m66)                 # (L,) inverse of the pivots
    b: wp.array(dtype=v6)                  # (L,)
    x: wp.array(dtype=v6)


@wp.struct
class Pairs:
    """What can touch: one square table per flight."""
    first: wp.array(dtype=int)             # (F,)
    meet: wp.array(dtype=int)


@wp.struct
class Touches:
    """The contacts of this step. Side 0 is pushed along the normal, side 1 against it."""
    first: wp.array(dtype=int)             # (F + 1,) room for each flight
    flight: wp.array(dtype=int)            # (C,)
    count: wp.array(dtype=int)             # (F,)
    joined: wp.array(dtype=int)            # (F,) 1: contacts or latches act
    module: wp.array(dtype=wp.vec2i)       # -1: the ground
    node: wp.array2d(dtype=wp.vec2i)       # (C, 2) between which nodes it is; (-1 - latch, side): where a latch is
    part: wp.array2d(dtype=f8)             # (C, 2) how far from the first to the second
    at: wp.array2d(dtype=v3)               # (C, 2) m, world
    depth: wp.array(dtype=f8)              # m
    normal: wp.array(dtype=v3)
    ground_first: wp.array(dtype=int)      # (M,) a module's contacts with the ground: they come first, module by module
    ground: wp.array(dtype=int)            # (M,) how many
    others: wp.array(dtype=int)            # (F,) where the contacts between modules begin
    # per module
    reach: wp.array(dtype=f8)              # m, from the drone to its furthest node
    low: wp.array(dtype=v3)                # m, box around the cage
    high: wp.array(dtype=v3)
    mark: wp.array(dtype=int)              # work: docked; group of modules that stop together; contacts in it
    tally: wp.array(dtype=int)
    # their rows
    push: wp.array2d(dtype=v3)             # (C, 2) responses: force, torque and modes
    turn: wp.array2d(dtype=v3)
    load: wp.array3d(dtype=f8)             # (C, 2, modes)
    b: wp.array(dtype=f8)                  # (C,)
    x: wp.array(dtype=f8)
    before: wp.array(dtype=int)            # (F,) how many there were a step ago
    rounds: wp.array(dtype=int)            # (F,) guesses that the last solution took
    cell: wp.array(dtype=int)              # (F,) where a flight's square table S begins, and its table X of latches and contacts
    column: wp.array(dtype=int)
    S: wp.array(dtype=m44)                 # in blocks of 4 × 4
    K: wp.array(dtype=m44)                 # the same while it is solved, without the contacts that do not push
    D: wp.array(dtype=m44)                 # (C / 4,) inverse of the pivots
    y: wp.array(dtype=v4)                  # (C / 4,) the forces while they are solved for
    trying: wp.array(dtype=int)            # (F,) 1: the guess does not hold yet
    # (1,) each: contacts in any flight, most blocks of a flight, block in hand, 1 while the loops go on
    some: wp.array(dtype=int)
    most: wp.array(dtype=int)
    at_block: wp.array(dtype=int)
    going: wp.array(dtype=int)
    guessing: wp.array(dtype=int)
    pushes: wp.array(dtype=int)            # (C,) 1: this contact pushes
    X: wp.array(dtype=v6)
    Y: wp.array(dtype=v6)                  # the same, divided by the pivots
    force: wp.array(dtype=v3)              # (C,) N, world, on side 0


# ------------------------------------------------------------------ who touches whom
@wp.kernel
def outline(b: Bodies, c: Cages, t: Touches):
    i = wp.tid()
    low, high, reach, edge, count = v3(b.pos[i]), v3(b.pos[i]), f8(0.0), v3(c.radius[i]), int(0)
    for n in range(c.first[i], c.first[i + 1]):
        p = c.point[n]
        low, high, reach = wp.min(low, p), wp.max(high, p), wp.max(reach, wp.length_sq(p - b.pos[i]))
        if p[2] < c.radius[i]:
            count += 1
    t.reach[i] = wp.sqrt(reach)
    t.low[i] = low - edge
    t.high[i] = high + edge
    t.ground[i] = count


@wp.func
def boxes_meet(low: v3, high: v3, low2: v3, high2: v3):
    return (low[0] <= high2[0] and low[1] <= high2[1] and low[2] <= high2[2]
            and low2[0] <= high[0] and low2[1] <= high[1] and low2[2] <= high[2])


@wp.func
def closest(A: v3, B: v3, C: v3, D: v3):
    """Where the segments A-B and C-D come closest, as fractions of their lengths."""
    zero, one = f8(0.0), f8(1.0)
    u, v, w = B - A, D - C, A - C
    aa, bb, cc, dd, ee = wp.dot(u, u), wp.dot(u, v), wp.dot(v, v), wp.dot(u, w), wp.dot(v, w)
    den, s = aa * cc - bb * bb, f8(0.0)
    if den > f8(1e-20):
        s = wp.clamp((bb * ee - cc * dd) / den, zero, one)
    r = wp.clamp((bb * s + ee) / cc, zero, one)
    return wp.clamp((bb * r - dd) / aa, zero, one), r


@wp.kernel
def find(b: Bodies, c: Cages, l: Latches, pairs: Pairs, t: Touches, first: wp.array(dtype=int), law: wp.array(dtype=CageLaw)):
    """Room for the contacts of a flight with the ground, then those between modules: rods against rods, and faces that keep
    neighbours apart until they dock."""
    f = wp.tid()
    t.count[f] = 0
    t.joined[f] = 0
    if law[f].bends == 0:
        return
    begin, end, start = first[f], first[f + 1], t.first[f]
    room, count, joined = t.first[f + 1] - start, int(0), int(0)
    for i in range(begin, end):
        t.mark[i] = 0                                         # 1: docked
        t.ground_first[i] = start + count
        if count + t.ground[i] > room:
            t.ground[i] = room - count
        count += t.ground[i]
    t.others[f] = start + count
    for k in range(l.first[f], l.first[f + 1]):
        if l.closed[k] == 1:
            joined = 1
            t.mark[l.pair[k][0]] = 1
            t.mark[l.pair[k][1]] = 1
    for i in range(begin, end):
        for j in range(i + 1, end):
            meet = pairs.meet[pairs.first[f] + (i - begin) * (end - begin) + j - begin]
            if meet == NEVER or count >= room:
                continue
            at = start + count
            if meet >= 0:
                if t.mark[i] == 1 and t.mark[j] == 1:
                    continue
                i0, j0 = l.pair[meet][0], l.pair[meet][1]
                out, d = b.R[i0] @ l.offset[meet], b.pos[j0] - b.pos[i0]
                span = wp.length(out)
                out = out / span
                along = wp.dot(d, out)
                depth = span - FACE_SLACK - along
                if depth <= f8(0.0) or depth >= FACE_DEPTH or wp.length(d - out * along) >= l.face[meet]:
                    continue
                t.module[at] = l.pair[meet]
                for side in range(2):
                    who, place = l.pair[meet][side], v3(l.centre[meet, side])
                    for m in range(c.q.shape[1]):
                        place = place + l.move[meet, side, m] * c.q[who, m]
                    t.node[at, side] = wp.vec2i(-1 - meet, side)
                    t.at[at, side] = b.pos[who] + b.R[who] @ place
                t.depth[at] = depth
                t.normal[at] = -out
                count += 1
                continue
            if wp.length(b.pos[i] - b.pos[j]) > t.reach[i] + t.reach[j] + c.radius[i] + c.radius[j]:
                continue
            if not boxes_meet(t.low[i], t.high[i], t.low[j], t.high[j]):
                continue
            touch, ri, rj = c.radius[i] + c.radius[j], v3(c.radius[i]), v3(c.radius[j])
            for s in range(c.first_rod[i], c.first_rod[i + 1]):
                A, B = c.point[c.rods[s][0]], c.point[c.rods[s][1]]
                if not boxes_meet(wp.min(A, B) - ri, wp.max(A, B) + ri, t.low[j], t.high[j]):
                    continue
                for r in range(c.first_rod[j], c.first_rod[j + 1]):
                    C, D = c.point[c.rods[r][0]], c.point[c.rods[r][1]]
                    if count >= room or not boxes_meet(wp.min(C, D) - rj, wp.max(C, D) + rj, t.low[i], t.high[i]):
                        continue
                    x, y = closest(A, B, C, D)
                    p, q = A * (f8(1.0) - x) + B * x, C * (f8(1.0) - y) + D * y
                    apart, gap = p - q, wp.length(p - q)
                    if gap >= touch:
                        continue
                    if gap < f8(1e-12):                       # the rods cross: push the modules apart
                        apart = b.pos[i] - b.pos[j]
                    if wp.length(apart) < f8(1e-12):
                        apart = v3(f8(0.0), f8(0.0), f8(1.0))
                    at = start + count
                    t.normal[at] = wp.normalize(apart)
                    t.module[at] = wp.vec2i(i, j)
                    t.depth[at] = touch - gap
                    t.node[at, 0] = c.rods[s]
                    t.node[at, 1] = c.rods[r]
                    t.part[at, 0] = x
                    t.part[at, 1] = y
                    t.at[at, 0] = p
                    t.at[at, 1] = q
                    count += 1
    t.count[f] = count
    if count > 0:
        joined = 1
    t.joined[f] = joined


@wp.kernel
def ground(b: Bodies, c: Cages, t: Touches):
    """The nodes of a module that are in the ground."""
    i = wp.tid()
    at, last = t.ground_first[i] + 0, t.ground_first[i] + t.ground[i]
    if t.ground[i] == 0 or t.joined[b.flight[i]] == 0:
        return
    for n in range(c.first[i], c.first[i + 1]):
        p = c.point[n]
        if p[2] < c.radius[i] and at < last:
            t.module[at] = wp.vec2i(i, -1)
            t.node[at, 0] = wp.vec2i(n, n)
            t.part[at, 0] = f8(0.0)
            t.at[at, 0] = p
            t.depth[at] = c.radius[i] - p[2]
            t.normal[at] = v3(f8(0.0), f8(0.0), f8(1.0))
            at += 1


@wp.func
def reach_of(c: Cages, l: Latches, t: Touches, n: int, side: int, m: int):
    """How the point of a contact moves per unit of mode m, body frame."""
    p, q = t.node[n, side][0], t.node[n, side][1]
    if p < 0:
        return l.move[-1 - p, q, m]
    return c.shape[c.row[p], m] * (f8(1.0) - t.part[n, side]) + c.shape[c.row[q], m] * t.part[n, side]


# ------------------------------------------------------------------ the rows of the latches
@wp.func
def soft(J: v3, mass: f8, p: v3):
    """How far a stiff module gives way at the point p under a unit force and a unit torque, per axis."""
    x, y, z = p[0] * p[0], p[1] * p[1], p[2] * p[2]
    return wp.vec2d(f8(1.0) / mass + ((y + z) / J[0] + (x + z) / J[1] + (x + y) / J[2]) / f8(3.0),
                    (f8(1.0) / J[0] + f8(1.0) / J[1] + f8(1.0) / J[2]) / f8(3.0))


@wp.kernel
def stretch(b: Bodies, c: Cages, l: Latches, t: Touches, s: System, law: wp.array(dtype=JointLaw), clock: wp.array(dtype=int), dt: f8):
    """How far each closed latch is off and how fast, its springs and dampers, and with them its right-hand side."""
    k = wp.tid()
    if l.closed[k] == 0 or t.joined[l.flight[k]] == 0:
        s.b[k] = v6()
        l.scale[k] = wp.vec2d()
        l.force[k] = v3()
        l.moment[k] = v3()
        return
    o, now, one = law[l.flight[k]], seconds(clock, dt), f8(1.0)
    e, turned, speed, spinning, give = v3(), v3(), v3(), v3(), wp.vec2d()
    for h in range(2):
        i, sign = l.pair[k][h], f8(1 - 2 * h)
        p, angle, u, w = v3(l.centre[k, h]), v3(), v3(), v3()
        for m in range(c.q.shape[1]):
            p = p + l.move[k, h, m] * c.q[i, m]
            angle = angle + l.turn[k, h, m] * c.q[i, m]
            u = u + l.move[k, h, m] * c.rate[i, m]
            w = w + l.turn[k, h, m] * c.rate[i, m]
        l.place[k, h] = p
        r = b.R[i] @ p
        e = e - (b.pos[i] + r) * sign
        turned = turned - b.R[i] @ angle * sign
        speed = speed - (c.twist[i] + wp.cross(c.whirl[i], r) + b.R[i] @ u) * sign
        spinning = spinning - (c.whirl[i] + b.R[i] @ w) * sign
        give = give + soft(b.J[i], b.mass[i], p)
    want = b.q[l.pair[k][0]] * l.docked[k]
    d = wp.quat_inverse(want) * b.q[l.pair[k][1]]
    if d[3] < f8(0.0):
        d = -d
    v = v3(d[0], d[1], d[2])
    size, share = wp.length(v), f8(2.0)
    if size > f8(1e-12):
        share = f8(2.0) * wp.atan2(size, d[3]) / size
    turned = turned + wp.quat_rotate(want, v * share)

    # A latch that has just closed draws its two sides together along a smooth path
    T, R = l.capture[k], b.R[l.pair[k][0]]
    if l.start[k] < f8(0.0):
        l.start[k] = now
        l.begin[k, 0] = wp.transpose(R) @ e
        l.begin[k, 1] = wp.transpose(R) @ turned
        l.begin[k, 2] = wp.transpose(R) @ speed
        l.begin[k, 3] = wp.transpose(R) @ spinning
    if now - l.start[k] < T:
        x = (now - l.start[k]) / T
        gap = one - x * x * x * (f8(10.0) - f8(15.0) * x + f8(6.0) * x * x)
        gap_rate = f8(-30.0) * x * x * (one - x) * (one - x) / T
        glide = T * (x - x * x * x * (f8(6.0) - f8(8.0) * x + f8(3.0) * x * x))
        glide_rate = one - x * x * (f8(18.0) - f8(32.0) * x + f8(15.0) * x * x)
        e = e - R @ (l.begin[k, 0] * gap + l.begin[k, 2] * glide)
        turned = turned - R @ (l.begin[k, 1] * gap + l.begin[k, 3] * glide)
        speed = speed - R @ (l.begin[k, 0] * gap_rate + l.begin[k, 2] * glide_rate)
        spinning = spinning - R @ (l.begin[k, 1] * gap_rate + l.begin[k, 3] * glide_rate)
    c0, c1 = f8(2.0) * wp.sqrt(o.hold / give[0]), f8(2.0) * wp.sqrt(o.hold_turn / give[1])     # critical damping
    s0, s1 = wp.sqrt(o.hold + c0 / dt), wp.sqrt(o.hold_turn + c1 / dt)
    e = (e * o.hold + speed * (o.hold * dt + c0)) / s0
    turned = (turned * o.hold_turn + spinning * (o.hold_turn * dt + c1)) / s1
    l.scale[k] = wp.vec2d(s0, s1)
    s.b[k] = v6(e[0], e[1], e[2], turned[0], turned[1], turned[2])


@wp.func
def six(oo: m33, ot: m33, to: m33, tt: m33):
    out = m66()
    for r in range(3):
        for k in range(3):
            out[r, k] = oo[r, k]
            out[r, 3 + k] = ot[r, k]
            out[3 + r, k] = to[r, k]
            out[3 + r, 3 + k] = tt[r, k]
    return out


@wp.func
def answer(b: Bodies, l: Latches, i: int, k: int, g: int, n: int, h: int, aa: m33, at: m33, ta: m33, tt: m33, sign: f8, dt: f8):
    """How side g of latch k and side h of latch n answer to each other through module i, scaled and in world axes."""
    p, q, R, d2 = cross_matrix(l.place[k, g]), cross_matrix(l.place[n, h]), b.R[i], dt * dt
    pt, qt, Rt = wp.transpose(p), wp.transpose(q), wp.transpose(R)
    J = wp.diag(v3(d2 / b.J[i][0], d2 / b.J[i][1], d2 / b.J[i][2]))
    oo = (wp.identity(n=3, dtype=wp.float64) * (d2 / b.mass[i]) + pt @ J @ q + aa + l.ab[k, g] @ qt + p @ wp.transpose(l.ab[n, h])
          + p @ l.bb[i] @ qt)
    ot = pt @ J + at + p @ wp.transpose(l.tb[n, h])
    to = J @ q + ta + l.tb[k, g] @ qt
    s, z = l.scale[k], l.scale[n]
    return six(R @ oo @ Rt * (sign * s[0] * z[0]), R @ ot @ Rt * (sign * s[0] * z[1]), R @ to @ Rt * (sign * s[1] * z[0]),
               R @ (J + tt) @ Rt * (sign * s[1] * z[1]))


@wp.kernel
def own(b: Bodies, l: Latches, s: System, dt: f8):
    """The diagonal blocks: a latch through its own two cages."""
    k = wp.tid()
    out = wp.identity(n=6, dtype=wp.float64)
    if l.scale[k][0] > f8(0.0):
        for h in range(2):
            out = out + answer(b, l, l.pair[k][h], k, h, k, h, l.aa[k, h], l.at[k, h], wp.transpose(l.at[k, h]), l.tt[k, h], f8(1.0), dt)
    s.A[k] = out


@wp.kernel
def shared(b: Bodies, l: Latches, s: System, dt: f8):
    """The blocks of two latches that hold the same cage. Those of open latches stay zero."""
    n = wp.tid()
    k, j, g, h = s.latch[n][0], s.latch[n][1], s.side[n][0], s.side[n][1]
    if l.scale[k][0] > f8(0.0) and l.scale[j][0] > f8(0.0):
        s.A[s.block[n]] = answer(b, l, s.module[n], k, g, j, h, s.aa[n], s.at[n], s.ta[n], s.tt[n], f8((1 - 2 * g) * (1 - 2 * h)), dt)


# ------------------------------------------------------------------ elimination, level by level
@wp.func
def inverse(A: m66):
    """Of a symmetric positive definite matrix, by blocks."""
    P, Q, S = m33(), m33(), m33()
    for r in range(3):
        for k in range(3):
            P[r, k] = A[r, k]
            Q[r, k] = A[r, 3 + k]
            S[r, k] = A[3 + r, 3 + k]
    Pi = wp.inverse(P)
    PQ = Pi @ Q
    Si = wp.inverse(S - wp.transpose(Q) @ PQ)
    corner = PQ @ Si
    return six(Pi + corner @ wp.transpose(PQ), corner * f8(-1.0), wp.transpose(corner) * f8(-1.0), Si)


@wp.kernel
def pivots(s: System, start: int):
    k = s.pivot[start + wp.tid()]
    s.D[k] = inverse(s.A[k])


@wp.kernel
def rights(s: System, start: int):
    n = s.row[start + wp.tid()]
    s.U[n[0]] = s.D[n[1]] @ s.A[n[0]]


@wp.kernel
def fills(s: System, start: int):
    """What the eliminated latches take from the blocks of those they were coupled to."""
    n = s.target[start + wp.tid()]
    A = s.A[n[0]] + m66()
    for k in range(n[1], n[2]):
        A = A - wp.transpose(s.A[s.source[k][0]]) @ s.U[s.source[k][1]]
    s.A[n[0]] = A


@wp.kernel
def drains(s: System, start: int):
    n = s.drain[start + wp.tid()]
    b = s.b[n[0]] + v6()
    for k in range(n[1], n[2]):
        b = b - wp.transpose(s.U[s.from_[k][0]]) @ s.b[s.from_[k][1]]
    s.b[n[0]] = b


@wp.kernel
def divide(s: System):
    k = wp.tid()
    s.x[k] = s.D[k] @ s.b[k]


@wp.kernel
def backwards(s: System, start: int):
    k = s.pivot[start + wp.tid()]
    x = s.x[k] + v6()
    for n in range(s.right_first[k], s.right_first[k + 1]):
        x = x - s.U[s.right[n][0]] @ s.x[s.right[n][1]]
    s.x[k] = x


# ------------------------------------------------------------------ the rows of the contacts
@wp.kernel
def press(b: Bodies, c: Cages, l: Latches, t: Touches, cage: wp.array(dtype=CageLaw), law: wp.array(dtype=JointLaw), dt: f8):
    """One row per contact: how its modules answer to a push along the normal, and its right-hand side."""
    n = wp.tid()
    f = t.flight[n]
    if n - t.first[f] >= t.count[f]:
        return
    o, zeta, speed = law[f], cage[f].damping, f8(0.0)
    scale = wp.sqrt(o.push + o.damp / dt)
    for h in range(2):
        i = t.module[n][h]
        if i < 0:
            continue
        R, J, kind = wp.transpose(b.R[i]), v3(b.J[i]), c.kind[i] + 0
        normal = t.normal[n] * f8(1 - 2 * h)
        arm = t.at[n, h] - b.pos[i]
        force, torque = R @ normal, R @ wp.cross(arm, normal)
        speed = speed - wp.dot(normal, c.twist[i] + wp.cross(c.whirl[i], arm))
        t.push[n, h] = force * (scale * dt / wp.sqrt(b.mass[i]))
        t.turn[n, h] = v3(torque[0] / wp.sqrt(J[0]), torque[1] / wp.sqrt(J[1]), torque[2] / wp.sqrt(J[2])) * (scale * dt)
        a, spin = force / b.mass[i], wp.cw_div(torque, J)
        for m in range(c.q.shape[1]):
            own_load = wp.dot(reach_of(c, l, t, n, h, m), force)
            speed = speed - own_load * c.rate[i, m]
            t.load[n, h, m] = ((own_load - wp.dot(c.lead[kind, m], a) - wp.dot(c.swing[kind, m], spin))
                               * (scale * dt / wp.sqrt(held(c.omega[kind, m], zeta, dt))))
    t.b[n] = (o.push * t.depth[n] + (o.push * dt + o.damp) * speed) / scale


@wp.func
def column(l: Latches, t: Touches, f: int, k: int, n: int):
    """Where the table X keeps latch k and contact n of flight f."""
    return t.column[f] + (k - l.first[f]) * (t.first[f + 1] - t.first[f]) + n - t.first[f]


@wp.kernel
def notice(t: Touches):
    """Is there any contact at all in the batch?"""
    f = wp.tid()
    wp.atomic_max(t.some, 0, t.count[f])
    wp.atomic_max(t.most, 0, (t.count[f] + 3) // 4)


@wp.kernel
def lean(b: Bodies, c: Cages, l: Latches, t: Touches, cage: wp.array(dtype=CageLaw), dt: f8):
    """How a contact and a latch on the same cage answer to each other. The table X begins empty."""
    n, h, g = wp.tid()
    f, i = t.flight[n], t.module[n][h]
    if n - t.first[f] >= t.count[f] or i < 0:
        return
    g = l.grip_first[i] + g
    if g >= l.grip_first[i + 1]:
        return
    k, side = l.grip[g][0], l.grip[g][1]
    if l.closed[k] == 0:
        return
    zeta, push, turn = cage[f].damping, t.push[n, h] * (dt / wp.sqrt(b.mass[i])), v3()
    for x in range(3):
        turn[x] = t.turn[n, h][x] * dt / wp.sqrt(b.J[i][x])
    place, kind = l.place[k, side], c.kind[i]
    offset, angle = push - wp.cross(place, turn), turn + v3()                     # [c]^T x = - c x x
    for m in range(c.q.shape[1]):
        w = t.load[n, h, m] * dt / wp.sqrt(held(c.omega[kind, m], zeta, dt))
        own_spin = wp.cw_div(c.swing[kind, m], b.J[i])
        offset = offset + (l.move[k, side, m] - c.lead[kind, m] / b.mass[i] + wp.cross(place, own_spin)) * w
        angle = angle + (l.turn[k, side, m] - own_spin) * w
    sign = f8(1 - 2 * side)
    offset = b.R[i] @ offset * (sign * l.scale[k][0])
    angle = b.R[i] @ angle * (sign * l.scale[k][1])
    wp.atomic_add(t.X, column(l, t, f, k, n), v6(offset[0], offset[1], offset[2], angle[0], angle[1], angle[2]))


@wp.kernel
def leans(s: System, l: Latches, t: Touches, start: int):
    """The latches of a level are eliminated from the contacts' rows too."""
    d, c = wp.tid()
    n = s.drain[start + d]
    f = l.flight[n[0]]
    if c >= t.count[f]:
        return
    c = t.first[f] + c
    x = t.X[column(l, t, f, n[0], c)] + v6()
    for k in range(n[1], n[2]):
        x = x - wp.transpose(s.U[s.from_[k][0]]) @ t.X[column(l, t, f, s.from_[k][1], c)]
    t.X[column(l, t, f, n[0], c)] = x


@wp.kernel
def divide_contacts(s: System, l: Latches, t: Touches):
    k, c = wp.tid()
    f = l.flight[k]
    if c < t.count[f] and l.scale[k][0] > f8(0.0):
        t.Y[column(l, t, f, k, t.first[f] + c)] = s.D[k] @ t.X[column(l, t, f, k, t.first[f] + c)]


@wp.kernel
def meet_right(s: System, l: Latches, t: Touches):
    n = wp.tid()
    f, right = t.flight[n], f8(t.b[n])
    if n - t.first[f] >= t.count[f]:
        return
    for k in range(l.first[f], l.first[f + 1]):
        if l.scale[k][0] > f8(0.0):
            right = right - wp.dot(t.Y[column(l, t, f, k, n)], s.b[k])
    t.b[n] = right


@wp.kernel
def meet(l: Latches, t: Touches):
    """What is left between four contacts and four others once the latches are eliminated."""
    row, q = wp.tid()
    f = t.flight[4 * row]
    start, count, p = t.first[f], t.count[f], row - t.first[f] // 4
    if q < p or 4 * q >= count:
        return
    out, wide = m44(), (t.first[f + 1] - start) // 4
    for r in range(4):
        for k in range(4):
            n, j = start + 4 * p + r, start + 4 * q + k
            if n == j:
                out[r, k] = f8(1.0)
            if n >= start + count or j >= start + count:
                continue
            for g in range(2):
                for h in range(2):
                    if t.module[n][g] >= 0 and t.module[n][g] == t.module[j][h]:
                        x = wp.dot(t.push[n, g], t.push[j, h]) + wp.dot(t.turn[n, g], t.turn[j, h])
                        for m in range(t.load.shape[2]):
                            x = x + t.load[n, g, m] * t.load[j, h, m]
                        out[r, k] = out[r, k] + x
    for k in range(l.first[f], l.first[f + 1]):
        if l.scale[k][0] == f8(0.0):
            continue
        for u in range(4):
            if 4 * p + u < count:
                y = t.Y[column(l, t, f, k, start + 4 * p + u)]
                for z in range(4):
                    if 4 * q + z < count:
                        out[u, z] = out[u, z] - wp.dot(y, t.X[column(l, t, f, k, start + 4 * q + z)])
    t.S[t.cell[f] + p * wide + q] = out
    t.S[t.cell[f] + q * wide + p] = wp.transpose(out)


# Which contacts push? Guess, solve, correct. The first guess is who pushed a step ago
@wp.kernel
def guess(t: Touches):
    f = wp.tid()
    if t.count[f] != t.before[f]:
        for n in range(t.first[f], t.first[f] + t.count[f]):
            t.pushes[n] = 1
    t.before[f] = t.count[f]
    t.trying[f] = wp.min(t.count[f], 1)
    t.rounds[f] = 0
    t.guessing[0] = 1


@wp.func
def in_hand(t: Touches, row: int):
    """The flight of a row of blocks, and which of its rows it is; -1 when the flight has no such row or is solved."""
    f = t.flight[4 * row]
    p = row - t.first[f] // 4
    if t.trying[f] == 0 or 4 * p >= t.count[f]:
        p = -1
    return f, p


@wp.kernel
def lay_out(t: Touches):
    """The table without the contacts that do not push: a row of the unit matrix each."""
    row = wp.tid()
    f, p = in_hand(t, row)
    t.at_block[0] = 0
    t.going[0] = 1
    if p < 0:
        return
    y, start, wide = v4(), t.first[f], (t.first[f + 1] - t.first[f]) // 4
    for r in range(4):
        n = start + 4 * p + r
        if 4 * p + r < t.count[f] and t.pushes[n] == 1:
            y[r] = t.b[n]
    t.y[row] = y
    for q in range(p, (t.count[f] + 3) // 4):
        A = t.S[t.cell[f] + p * wide + q] + m44()
        for r in range(4):
            for k in range(4):
                n, j = 4 * p + r, 4 * q + k
                if n >= t.count[f] or j >= t.count[f] or t.pushes[start + n] == 0 or t.pushes[start + j] == 0:
                    A[r, k] = f8(0.0)
                if n == j and (n >= t.count[f] or t.pushes[start + n] == 0):
                    A[r, k] = f8(1.0)
        t.K[t.cell[f] + p * wide + q] = A


@wp.kernel
def pivot_four(t: Touches):
    f = wp.tid()
    k = t.at_block[0]
    if t.trying[f] == 1 and 4 * k < t.count[f]:
        t.D[t.first[f] // 4 + k] = wp.inverse(t.K[t.cell[f] + k * ((t.first[f + 1] - t.first[f]) // 4) + k])


@wp.kernel
def fill_four(t: Touches):
    row = wp.tid()
    f, p = in_hand(t, row)
    k = t.at_block[0]
    if p <= k:
        return
    base, wide = t.first[f] // 4, (t.first[f + 1] - t.first[f]) // 4
    up = t.cell[f] + k * wide
    M = wp.transpose(t.K[up + p]) @ t.D[base + k]
    t.y[row] = t.y[row] - M @ t.y[base + k]
    for q in range(p, (t.count[f] + 3) // 4):
        t.K[t.cell[f] + p * wide + q] = t.K[t.cell[f] + p * wide + q] - M @ t.K[up + q]


@wp.kernel
def onwards(t: Touches):
    t.at_block[0] = t.at_block[0] + 1
    if t.at_block[0] >= t.most[0]:
        t.going[0] = 0


@wp.kernel
def turn_back(t: Touches):
    t.at_block[0] = t.most[0] - 1
    t.going[0] = 1


@wp.kernel
def solve_four(t: Touches):
    f = wp.tid()
    k = t.at_block[0]
    if t.trying[f] == 1 and 4 * k < t.count[f]:
        t.y[t.first[f] // 4 + k] = t.D[t.first[f] // 4 + k] @ t.y[t.first[f] // 4 + k]


@wp.kernel
def spread_four(t: Touches):
    row = wp.tid()
    f, p = in_hand(t, row)
    k = t.at_block[0]
    if p >= 0 and p < k and 4 * k < t.count[f]:
        t.y[row] = t.y[row] - t.K[t.cell[f] + p * ((t.first[f + 1] - t.first[f]) // 4) + k] @ t.y[t.first[f] // 4 + k]


@wp.kernel
def back(t: Touches):
    t.at_block[0] = t.at_block[0] - 1
    if t.at_block[0] < 0:
        t.going[0] = 0
        t.guessing[0] = 0


@wp.kernel
def judge(t: Touches):
    """Does the guess hold? A force that pulls, or a contact that would sink in, corrects it."""
    row = wp.tid()
    f, p = in_hand(t, row)
    if p < 0:
        return
    left, wide = v4(), (t.first[f + 1] - t.first[f]) // 4
    for q in range((t.count[f] + 3) // 4):
        left = left - t.S[t.cell[f] + p * wide + q] @ t.y[t.first[f] // 4 + q]
    for r in range(4):
        n = t.first[f] + 4 * p + r
        if 4 * p + r >= t.count[f]:
            continue
        x = t.y[row][r]
        t.x[n] = wp.max(x, f8(0.0))
        if t.pushes[n] == 1 and x < f8(0.0):
            t.pushes[n] = 0
            wp.atomic_add(t.rounds, f, ROUNDS)
        elif t.pushes[n] == 0 and t.b[n] + left[r] > f8(1e-10):
            t.pushes[n] = 1
            wp.atomic_add(t.rounds, f, ROUNDS)


@wp.kernel
def settled(t: Touches):
    """rounds counts the guesses, plus ROUNDS for every correction of the last one."""
    f = wp.tid()
    if t.trying[f] == 0:
        return
    done = t.rounds[f] % ROUNDS + 1
    if t.rounds[f] >= ROUNDS and done < ROUNDS:
        wp.atomic_max(t.guessing, 0, 1)
    else:
        t.trying[f] = 0
    t.rounds[f] = done


@wp.kernel
def relieve(s: System, l: Latches, t: Touches):
    """What the contacts carry is taken off the latches."""
    k = wp.tid()
    f = l.flight[k]
    if l.closed[k] == 0 or t.count[f] == 0:
        return
    b = s.b[k] + v6()
    for n in range(t.first[f], t.first[f] + t.count[f]):
        b = b - t.X[column(l, t, f, k, n)] * t.x[n]
    s.b[k] = b


# ------------------------------------------------------------------ the forces
@wp.kernel
def tear(s: System, l: Latches, clock: wp.array(dtype=int), dt: f8):
    """The force and moment of every closed latch. One that holds too much opens, for good."""
    k = wp.tid()
    if l.scale[k][0] == f8(0.0):
        return
    x, z = s.x[k], l.scale[k]
    F, M = v3(x[0], x[1], x[2]) * z[0], v3(x[3], x[4], x[5]) * z[1]
    l.force[k] = F
    l.moment[k] = M
    if wp.length(F) > l.most[k][0] or wp.length(M) > l.most[k][1]:
        l.closed[k] = 0
        l.broke[k] = seconds(clock, dt)


@wp.func
def root_of(t: Touches, i: int):
    r = int(i)
    while t.mark[r] != r:
        r = t.mark[r]
    return r


@wp.kernel
def share(l: Latches, t: Touches, first: wp.array(dtype=int)):
    """Contacts that stop the same modules together share the friction: how many do so with each module?"""
    f = wp.tid()
    if t.count[f] == 0:
        return
    for i in range(first[f], first[f + 1]):
        t.mark[i] = i
        t.tally[i] = 0
    for k in range(l.first[f], l.first[f + 1]):
        if l.closed[k] == 1 or l.broke[k] >= f8(0.0) and wp.length_sq(l.force[k]) > f8(0.0):
            t.mark[root_of(t, l.pair[k][1])] = root_of(t, l.pair[k][0])
    for n in range(t.others[f], t.first[f] + t.count[f]):
        t.mark[root_of(t, t.module[n][1])] = root_of(t, t.module[n][0])
    for n in range(t.first[f], t.first[f] + t.count[f]):
        i = root_of(t, t.module[n][0])
        t.tally[i] = t.tally[i] + 1


@wp.kernel
def rub(b: Bodies, c: Cages, l: Latches, t: Touches, law: wp.array(dtype=JointLaw), dt: f8):
    """The force of a contact: its push, and friction up to what stops the sliding within the step."""
    n = wp.tid()
    f = t.flight[n]
    if n - t.first[f] >= t.count[f]:
        return
    o, normal, slide = law[f], t.normal[n], v3()
    press_force, light = t.x[n] * wp.sqrt(o.push + o.damp / dt), f8(0.0)
    for h in range(2):
        i = t.module[n][h]
        if i < 0:
            continue
        bending = v3()
        for m in range(c.q.shape[1]):
            bending = bending + reach_of(c, l, t, n, h, m) * c.rate[i, m]
        slide = slide + (c.twist[i] + wp.cross(c.whirl[i], t.at[n, h] - b.pos[i]) + b.R[i] @ bending) * f8(1 - 2 * h)
        light = light + f8(1.0) / b.mass[i]
    slide = slide - normal * wp.dot(slide, normal)
    speed = wp.length(slide)
    light = light * f8(t.tally[root_of(t, t.module[n][0])])
    t.force[n] = normal * press_force - slide * (wp.min(o.friction * press_force, speed / (dt * light)) / wp.max(speed, f8(1e-15)))


@wp.kernel
def pull(b: Bodies, l: Latches, t: Touches):
    """Forces of latches and contacts on every module."""
    i = wp.tid()
    f = b.flight[i]
    if t.joined[f] == 0:
        return
    before, turn, force, torque = v3(b.force[i]), v3(b.torque[i]), v3(b.force[i]), v3(b.torque[i])
    for g in range(l.grip_first[i], l.grip_first[i + 1]):
        k, h = l.grip[g][0], l.grip[g][1]
        if l.closed[k] == 1:
            sign = f8(1 - 2 * h)
            force = force + l.force[k] * sign
            torque = torque + (wp.cross(b.R[i] @ l.place[k, h], l.force[k]) + l.moment[k]) * sign
    l.pull[i, 0] = force - before
    l.pull[i, 1] = torque - turn
    for n in range(t.ground_first[i], t.ground_first[i] + t.ground[i]):
        force = force + t.force[n]
        torque = torque + wp.cross(t.at[n, 0] - b.pos[i], t.force[n])
    for n in range(t.others[f], t.first[f] + t.count[f]):
        for h in range(2):
            if t.module[n][h] == i:
                F = t.force[n] * f8(1 - 2 * h)
                force = force + F
                torque = torque + wp.cross(t.at[n, h] - b.pos[i], F)
    b.force[i] = force
    b.torque[i] = torque


@wp.kernel
def pull_modes(b: Bodies, c: Cages, l: Latches, t: Touches):
    """The same forces as loads on the modes of its cage."""
    i, m = wp.tid()
    f = b.flight[i]
    if t.joined[f] == 0:
        return
    load, R = c.load[i, m] + f8(0.0), wp.transpose(b.R[i])
    for g in range(l.grip_first[i], l.grip_first[i + 1]):
        k, h = l.grip[g][0], l.grip[g][1]
        if l.closed[k] == 1:
            load = load + (wp.dot(l.move[k, h, m], R @ l.force[k]) + wp.dot(l.turn[k, h, m], R @ l.moment[k])) * f8(1 - 2 * h)
    for n in range(t.ground_first[i], t.ground_first[i] + t.ground[i]):
        load = load + wp.dot(reach_of(c, l, t, n, 0, m), R @ t.force[n])
    for n in range(t.others[f], t.first[f] + t.count[f]):
        for h in range(2):
            if t.module[n][h] == i:
                load = load + wp.dot(reach_of(c, l, t, n, h, m), R @ t.force[n]) * f8(1 - 2 * h)
    c.load[i, m] = load
