"""Cages that bend, and the air's drag on their rods. Level: L1. Equations and sources: physics/structure/{cages,elastic}.py.

Relative to its drone a cage takes the shape  nodes + shape q  with q the sizes of its modes. The nodes of all modules are
rows of one table; `row` finds a node in the tables of its kind of cage. What a node or rod gives to its module is added up
by the module, in order, so a flight comes out the same every time."""
import warp as wp

from modular_uav.batch.air import AirLaw, Field, Wakes, Wings, double, jets_at, wind_there
from modular_uav.batch.tables import Bodies, G, f8, v3


@wp.struct
class CageLaw:
    """One row per flight."""
    damping: f8                            # damping ratio of the modes
    limit: f8                              # largest strain, and bend over size, that the model is good for
    bends: int                             # 0: the cage follows the drone, and holds nothing up
    drag: int                              # 0: none, 1: air drag, 2: only what the wind adds to it


@wp.struct
class Cages:
    # per kind of cage
    node: wp.array(dtype=v3)               # (rows,) m, body frame, at rest
    shape: wp.array2d(dtype=v3)            # (rows, modes) displacement per unit of q
    weight: wp.array2d(dtype=v3)           # (rows, modes) kg, load on the modes per acceleration of the node
    # per module
    first: wp.array(dtype=int)             # (M + 1,) nodes
    first_rod: wp.array(dtype=int)         # (M + 1,) pieces of rod
    kind: wp.array(dtype=int)
    radius: wp.array(dtype=f8)             # m, of the rods
    span: wp.array(dtype=f8)               # m, size of the cage
    lead: wp.array2d(dtype=v3)             # (kinds, modes) momentum of the cage per unit of q', body frame
    swing: wp.array2d(dtype=v3)            # its angular momentum
    omega: wp.array2d(dtype=f8)            # (kinds, modes) rad/s
    # per node and piece of rod
    owner: wp.array(dtype=int)
    row: wp.array(dtype=int)
    rods: wp.array(dtype=wp.vec2i)         # nodes at the ends of each piece
    rod_owner: wp.array(dtype=int)
    length: wp.array(dtype=f8)             # m, at rest
    # what changes
    q: wp.array2d(dtype=f8)                # (M, modes)
    v: wp.array2d(dtype=f8)
    load: wp.array2d(dtype=f8)             # this step's load on the modes
    change: wp.array2d(dtype=f8)           # change of v in this step, 1/s^2
    spin: wp.array(dtype=v3)               # (M,) rad/s, world
    at: wp.array(dtype=v3)                 # (nodes,) m, body frame
    slip: wp.array(dtype=v3)               # (nodes,) m/s, relative to the drone, body frame
    swirl: wp.array(dtype=v3)              # (nodes,) m/s^2, centrifugal and Coriolis, body frame
    point: wp.array(dtype=v3)              # (nodes,) m, world
    speed: wp.array(dtype=v3)              # (nodes,) m/s, world
    air: wp.array(dtype=v3)                # (pieces,) m/s, at the middle of each
    drag: wp.array(dtype=v3)               # (pieces,) N, world
    bend: wp.array(dtype=f8)               # (M,) largest displacement of a node over the size of the cage
    strain: wp.array(dtype=f8)             # (M,) of the rods
    bent: wp.array(dtype=int)              # (M,) 1: it reached the limit of the model
    bent_by: wp.array(dtype=wp.vec2d)      # bend and strain when it first did
    speed_up: wp.array(dtype=v3)           # (M,) m/s^2 and rad/s^2, body frame, of the module if its cage were stiff
    spin_up: wp.array(dtype=v3)
    twist: wp.array(dtype=v3)              # (M,) m/s and rad/s, world, and the modes: speeds at the end of the step
    whirl: wp.array(dtype=v3)              #   if nothing touched and no latch held
    rate: wp.array2d(dtype=f8)


@wp.kernel
def follow(b: Bodies, c: Cages):
    i = wp.tid()
    c.spin[i] = b.R[i] @ b.w[i]


@wp.func
def carry(b: Bodies, c: Cages, n: int):
    """A node goes along with its drone."""
    i, k, d, u = c.owner[n], c.row[n], v3(), v3()
    for m in range(c.q.shape[1]):
        d = d + c.shape[k, m] * c.q[i, m]
        u = u + c.shape[k, m] * c.v[i, m]
    R = b.R[i]
    arm = R @ (c.node[k] + d)
    c.at[n] = c.node[k] + d
    c.slip[n] = u
    c.swirl[n] = -wp.cross(b.w[i], wp.cross(b.w[i], c.node[k] + d) + u * f8(2.0))
    c.point[n] = b.pos[i] + arm
    c.speed[n] = b.vel[i] + wp.cross(c.spin[i], arm) + R @ u


@wp.kernel
def place(b: Bodies, c: Cages):
    carry(b, c, wp.tid())


@wp.kernel
def watch(b: Bodies, c: Cages, law: wp.array(dtype=CageLaw)):
    """How far the cages are bent and their rods stretched. One past the limit of the model is put back onto it, at rest: that
    keeps a crash stable, but it is not how a cage bends or breaks, and the mission is given up."""
    i = wp.tid()
    worst, strain = f8(0.0), f8(0.0)
    for n in range(c.first[i], c.first[i + 1]):
        worst = wp.max(worst, wp.length_sq(c.at[n] - c.node[c.row[n]]))
    for s in range(c.first_rod[i], c.first_rod[i + 1]):
        ends = c.rods[s]
        strain = wp.max(strain, wp.abs(wp.length(c.at[ends[1]] - c.at[ends[0]]) / c.length[s] - f8(1.0)))
    c.bend[i] = wp.sqrt(worst) / c.span[i]
    c.strain[i] = strain
    most, limit = wp.max(c.bend[i], strain), law[b.flight[i]].limit
    if most > limit:
        if c.bent[i] == 0:
            c.bent_by[i] = wp.vec2d(c.bend[i], strain)
        c.bent[i] = 1
        for m in range(c.q.shape[1]):
            c.q[i, m] = c.q[i, m] * (limit / most)
            c.v[i, m] = f8(0.0)
        for n in range(c.first[i], c.first[i + 1]):
            carry(b, c, n)


@wp.kernel
def around_rods(b: Bodies, a: Wings, w: Wakes, c: Cages, law: wp.array(dtype=AirLaw), field: Field, first: wp.array(dtype=int), dt: f8):
    """The air at the middle of every piece of rod: wind, and all jets, those of its own module too."""
    s = wp.tid()
    f = b.flight[c.rod_owner[s]]
    l, ends = law[f], c.rods[s]
    if l.given == 1:
        return
    p = (c.point[ends[0]] + c.point[ends[1]]) * f8(0.5)
    u = wind_there(b, a, l, field, first[f], first[f + 1], p)
    if l.jets == 1:
        u = u + double(jets_at(a, w, l, first[f], first[f + 1], p, -1, 0.0, 0.0, float(dt)).u)
    c.air[s] = u


@wp.func
def across(u: v3, along: v3):
    """|v| v of the part of u across the unit vector `along`."""
    v = u - along * wp.dot(u, along)
    return v * wp.length(v)


@wp.kernel
def rod_drag(b: Bodies, c: Cages, law: wp.array(dtype=CageLaw), air: wp.array(dtype=AirLaw)):
    """On every piece of rod."""
    s = wp.tid()
    i, half = c.rod_owner[s], f8(0.5)
    f = b.flight[i]
    if law[f].drag == 0:
        c.drag[s] = v3()
        return
    n, m = c.rods[s][0], c.rods[s][1]
    along = c.point[m] - c.point[n]
    size, own = wp.length(along), (c.speed[n] + c.speed[m]) * half
    along = along / size
    F = across(c.air[s] - own, along)
    if law[f].drag == 2:
        F = F - across(-own, along)
    c.drag[s] = F * (half * air[f].density * air[f].rod_cd * f8(2.0) * c.radius[i] * size)


@wp.kernel
def cage_drag(b: Bodies, a: Wings, c: Cages):
    i = wp.tid()
    force, torque = v3(), v3()
    for s in range(c.first_rod[i], c.first_rod[i + 1]):
        force = force + c.drag[s]
        torque = torque + wp.cross((c.point[c.rods[s][0]] + c.point[c.rods[s][1]]) * f8(0.5) - b.pos[i], c.drag[s])
    b.force[i] = b.force[i] + force
    b.torque[i] = b.torque[i] + torque
    a.drag[i] = a.drag[i] + force


@wp.kernel
def loads(b: Bodies, c: Cages):
    """What bends a cage: drag on its rods, and its own mass going round with the drone."""
    i, m = wp.tid()
    R, load = wp.transpose(b.R[i]), f8(0.0)
    for s in range(c.first_rod[i], c.first_rod[i + 1]):
        load = load + wp.dot(c.shape[c.row[c.rods[s][0]], m] + c.shape[c.row[c.rods[s][1]], m], R @ c.drag[s]) * f8(0.5)
    for n in range(c.first[i], c.first[i + 1]):
        load = load + wp.dot(c.weight[c.row[n], m], c.swirl[n])
    c.load[i, m] = load


@wp.func
def held(o: f8, zeta: f8, dt: f8):
    """What divides the speed of an oscillator (o rad/s, damping ratio zeta) in a backward Euler step."""
    return f8(1.0) + f8(2.0) * zeta * o * dt + (o * dt) * (o * dt)


@wp.kernel
def stiff(b: Bodies, c: Cages):
    """How each module would speed up if its cage were stiff."""
    i = wp.tid()
    R, J, w = wp.transpose(b.R[i]), b.J[i], b.w[i]
    c.speed_up[i] = R @ b.force[i] / b.mass[i]
    c.spin_up[i] = wp.cw_div(R @ b.torque[i] - wp.cross(w, wp.cw_mul(J, w)), J)


@wp.func
def left_over(c: Cages, i: int, m: int):
    """The load on a mode while its drone speeds up with it."""
    k = c.kind[i]
    return c.load[i, m] - wp.dot(c.lead[k, m], c.speed_up[i]) - wp.dot(c.swing[k, m], c.spin_up[i])


@wp.kernel
def coast(b: Bodies, c: Cages, law: wp.array(dtype=CageLaw), dt: f8):
    """Speeds of the modes at the end of the step without contacts and latches."""
    i, m = wp.tid()
    o = c.omega[c.kind[i], m]
    c.rate[i, m] = (c.v[i, m] + dt * (left_over(c, i, m) - o * o * c.q[i, m])) / held(o, law[b.flight[i]].damping, dt)
    c.change[i, m] = (c.rate[i, m] - c.v[i, m]) / dt


@wp.func
def recoil(c: Cages, i: int):
    """N and N m, body frame: how the cage pushes its drone while it bends."""
    force, torque, k = v3(), v3(), c.kind[i]
    for m in range(c.q.shape[1]):
        force = force - c.lead[k, m] * c.change[i, m]
        torque = torque - c.swing[k, m] * c.change[i, m]
    return force, torque


@wp.kernel
def drift(b: Bodies, c: Cages, dt: f8):
    """Speeds of the modules at the end of the step without contacts and latches."""
    i = wp.tid()
    force, torque = recoil(c, i)
    c.twist[i] = b.vel[i] + (b.R[i] @ (c.speed_up[i] + force / b.mass[i]) - v3(f8(0.0), f8(0.0), G)) * dt
    c.whirl[i] = c.spin[i] + b.R[i] @ (c.spin_up[i] + wp.cw_div(torque, b.J[i])) * dt


@wp.kernel
def bend(b: Bodies, c: Cages, law: wp.array(dtype=CageLaw), touched: wp.array(dtype=int), dt: f8):
    """The modes move on. touched: whether contacts or latches act in this flight."""
    i, m = wp.tid()
    f, one = b.flight[i], f8(1.0)
    if law[f].bends == 0:
        return
    o, q, v, zeta, load = c.omega[c.kind[i], m], f8(c.q[i, m]), f8(c.v[i, m]), law[f].damping, left_over(c, i, m)
    if touched[f] == 1:                                      # the stiff feedback of contacts needs the same damped step
        new = (v + dt * (load - o * o * q)) / held(o, zeta, dt)
        c.q[i, m] = q + dt * new
    else:                                                    # exact step of a free oscillator
        damped, still = o * wp.sqrt(one - zeta * zeta), load / (o * o)
        decay, co, si, x = wp.exp(-zeta * o * dt), wp.cos(damped * dt), wp.sin(damped * dt), q - still
        c.q[i, m] = still + decay * (x * co + (v + zeta * o * x) * si / damped)
        new = decay * (v * co - (zeta * o * v + o * o * x) * si / damped)
    c.v[i, m] = new
    c.change[i, m] = (new - v) / dt


@wp.kernel
def push_back(b: Bodies, c: Cages, law: wp.array(dtype=CageLaw)):
    i = wp.tid()
    if law[b.flight[i]].bends == 1:
        force, torque = recoil(c, i)
        b.force[i] = b.force[i] + b.R[i] @ force
        b.torque[i] = b.torque[i] + b.R[i] @ torque
