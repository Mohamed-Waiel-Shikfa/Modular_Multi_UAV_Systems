"""What `structure: rigid` and `structure: compliant` need: the fitted air of the ideal preset, drag on cages that do not bend,
compliant welds, and MuJoCo itself for what holds and touches. Level: L1. Equations and sources: docs/dev/dock.md (the fitted air),
physics/air/analytic.py, physics/structure/bushing.py."""
import warp as wp

from modular_uav.batch.air import AirLaw, Wakes, Wings, double, jets_at
from modular_uav.batch.joints import Latches, m66, v6
from modular_uav.batch.motors import Motors
from modular_uav.batch.tables import Bodies, f8, seconds, v3

BENDING, RIGID, COMPLIANT = 0, 1, 2                           # how docked modules are held


# ------------------------------------------------------------------ the fitted air of gym-pybullet-drones
@wp.struct
class FittedLaw:
    """One row per flight."""
    on: int
    bounded: int                           # `regularised`: with the three bounds below
    capped: int                            # no jet pushes harder than its rotors
    ramp: f8                               # m, over which the push fades beside a rotor plane
    width: f8                              # m, least width of a jet; negative: the drone's own


@wp.struct
class Fitted:
    """One row per module."""
    ground: wp.array(dtype=f8)
    lowest: wp.array(dtype=f8)             # m, heights below this count as this
    drag: wp.array(dtype=v3)               # N s^2/m, body axes
    fit: wp.array(dtype=wp.vec4d)          # the three numbers of the downwash and the least width of the jet
    scale: wp.array(dtype=f8)


@wp.func
def downwash(c: FittedLaw, fit: wp.vec4d, radius: f8, thrust: f8, dz: f8, side2: f8, upper: f8, lower: f8):
    """N, how hard a module that gives `thrust` pushes one dz (m) below it, sqrt(side2) (m) beside it, down. fit: the three
    numbers of the published fit and the least width of a jet; upper, lower: Froude scales of the two.

    The published fit (S. Zhou, shipped with gym-pybullet-drones) is  peak exp(-side^2 / 2 wide^2)  with the peak growing like
    1 / dz^2 without end: roundoff between modules at equal height gave forces of 1e12 N. `regularised` bounds it: no jet pushes
    harder than its rotors, beside a rotor plane the push fades over `ramp`, no jet is narrower than the rotors that make it,
    and a module smaller than the upper one catches only a part of the jet."""
    zero, one = f8(0.0), f8(1.0)
    if dz <= zero or side2 >= f8(100.0):
        return zero
    ratio = radius / (f8(4.0) * dz)
    peak, wide = fit[0] * ratio * ratio, fit[1] * dz + fit[2]
    if c.bounded == 1:
        least = wp.where(c.width < zero, fit[3], c.width)
        if least > zero:
            wide = wp.max(wide, least)
        if c.capped == 1:
            peak = wp.min(peak, thrust)
        if c.ramp > zero:
            peak = peak * wp.min(dz / (c.ramp * upper), one)
        size = lower / upper
        peak = peak * wp.min(one, size * size)
    return peak * wp.exp(f8(-0.5) * side2 / (wide * wide))


@wp.kernel
def below(c: FittedLaw, fit: wp.vec4d, radius: f8, thrust: f8, upper: f8, lower: f8, beside: f8, dz: wp.array(dtype=f8), out: wp.array(dtype=f8)):
    """The downwash of one module, for whoever draws it."""
    i = wp.tid()
    out[i] = downwash(c, fit, radius, thrust, dz[i], beside * beside, upper, lower)


def fitted_law(c):
    """The FittedLaw of a flight's settings, as a dict."""
    return dict(on=c.aero in ("regularised", "upstream"), bounded=c.aero == "regularised", capped=c.dw_thrust_cap, ramp=c.dw_dz_ramp,
                width=-1.0 if c.dw_min_width is None else c.dw_min_width)


def push_below(cfg, drone, thrust, dz, beside=0.0, lower=None):
    """(K,) N, the downwash dz (K,) m below and `beside` m beside a module (models/module.coefficients) that gives `thrust` N.
    lower: scale of the module that feels it, by default the same."""
    law, dz = FittedLaw(), wp.array(dz, dtype=f8, device="cpu")
    for name, value in fitted_law(cfg).items():
        setattr(law, name, value)
    out = wp.empty_like(dz)
    fit = wp.vec4d(drone.DW_COEFF_1, drone.DW_COEFF_2, drone.DW_COEFF_3, drone.DW_MIN_WIDTH)
    wp.launch(below, len(dz), [law, fit, drone.PROP_RADIUS, thrust, drone.scale, lower or drone.scale, beside, dz, out], device="cpu")
    return out.numpy()


@wp.kernel
def fitted(b: Bodies, m: Motors, a: Wings, p: Fitted, law: wp.array(dtype=FittedLaw), first: wp.array(dtype=int)):
    i = wp.tid()
    f = b.flight[i]
    c, R, zero = law[f], b.R[i], f8(0.0)
    if c.on == 0:
        return
    lift, turn, spin, push = f8(0.0), v3(), f8(0.0), f8(0.0)
    for r in range(4):
        arm, w = v3(a.rotors[i, r]), m.omega[i][r]
        height = wp.max(b.pos[i][2] + (R @ arm)[2], p.lowest[i])
        ratio = a.radius[i] / (f8(4.0) * height)
        if R[2, 2] > zero:                                    # no ground effect upside down
            T = m.kf[i] * w * w * p.ground[i] * ratio * ratio
            lift = lift + T
            turn = turn + v3(arm[1] * T, -arm[0] * T, zero)
        spin = spin + m.before[i][r]
    for j in range(first[f], first[f + 1]):                   # from every module above
        x, y, n = b.pos[j][0] - b.pos[i][0], b.pos[j][1] - b.pos[i][1], m.before[j]
        push = push + downwash(c, p.fit[j], a.radius[j], m.kf[j] * wp.dot(n, n), b.pos[j][2] - b.pos[i][2], x * x + y * y, p.scale[j], p.scale[i])
    drag = wp.cw_mul(p.drag[i], wp.transpose(R) @ b.vel[i]) * -spin
    force = R @ (drag + v3(zero, zero, lift - push))
    b.force[i] = b.force[i] + force
    b.torque[i] = b.torque[i] + R @ turn
    a.drag[i] = a.drag[i] + force


# ------------------------------------------------------------------ rods that do not bend, in the measured air
@wp.struct
class Rods:
    """One row per piece of rod."""
    owner: wp.array(dtype=int)
    first: wp.array(dtype=int)             # (M + 1,)
    middle: wp.array(dtype=v3)             # m, body frame
    along: wp.array(dtype=v3)
    size: wp.array(dtype=f8)               # m^2, its length times its thickness
    swirl: wp.array(dtype=v3)              # wake turbulence, unit variance
    drag: wp.array(dtype=v3)               # N, world


@wp.kernel
def stiff_rods(b: Bodies, a: Wings, w: Wakes, o: Rods, law: wp.array(dtype=AirLaw), first: wp.array(dtype=int), z: wp.array2d(dtype=f8), dt: f8):
    s = wp.tid()
    i = o.owner[s]
    f = b.flight[i]
    c, u, R = law[f], v3(a.wind[i]), b.R[i]
    if c.jets == 1:
        jet = jets_at(a, w, c, first[f], first[f + 1], b.pos[i] + R @ o.middle[s], -1, 0.0, 1.0, float(dt))
        u, axis = u + double(jet.u), double(jet.axis)
        if c.turbulence == 1:
            e = wp.exp(-dt / wp.max(f8(jet.time), dt))
            swirl = o.swirl[s] * e + v3(z[s, 0], z[s, 1], z[s, 2]) * wp.sqrt(f8(1.0) - e * e)
            o.swirl[s] = swirl
            u = u + swirl * f8(jet.lateral) + axis * (f8(jet.axial - jet.lateral) * wp.dot(swirl, axis))
    v = wp.transpose(R) @ (u - b.vel[i]) - wp.cross(b.w[i], o.middle[s])
    v = v - o.along[s] * wp.dot(v, o.along[s])
    o.drag[s] = R @ v * (f8(0.5) * c.density * c.rod_cd * o.size[s] * wp.length(v) * f8(c.frame_drag))


@wp.kernel
def stiff_drag(b: Bodies, a: Wings, o: Rods):
    i = wp.tid()
    force, torque = v3(), v3()
    for s in range(o.first[i], o.first[i + 1]):
        force = force + o.drag[s]
        torque = torque + wp.cross(b.R[i] @ o.middle[s], o.drag[s])
    b.force[i] = b.force[i] + force
    b.torque[i] = b.torque[i] + torque
    a.drag[i] = a.drag[i] + force


# ------------------------------------------------------------------ compliant welds
@wp.struct
class Welds:
    """One row per pair that docks, as in joints.Latches; empty rows where the cages bend."""
    K: wp.array(dtype=m66)                 # N/m, N m/rad, first module's frame
    C: wp.array(dtype=m66)
    middle: wp.array(dtype=v3)             # m, world, where it acts
    e0: wp.array(dtype=v6)                 # error it closed with


@wp.kernel
def weld(b: Bodies, l: Latches, w: Welds, how: wp.array(dtype=int), clock: wp.array(dtype=int), dt: f8):
    """A spring and damper halfway between two docked modules."""
    k = wp.tid()
    if how[l.flight[k]] != COMPLIANT:
        return
    l.force[k] = v3()
    l.moment[k] = v3()
    if l.closed[k] == 0:
        return
    i, j, t, half, one = l.pair[k][0], l.pair[k][1], seconds(clock, dt), f8(0.5), f8(1.0)
    R, Rj, o = b.R[i], b.R[j], l.offset[k]
    turn = b.q[j] * wp.quat_inverse(l.docked[k])                                          # attitude of j's joint, as i's frame
    p, q = b.pos[i] + R @ o * half, b.pos[j] - wp.quat_rotate(turn, o) * half
    d = wp.quat_inverse(b.q[i]) * turn
    if d[3] < f8(0.0):
        d = -d
    v = v3(d[0], d[1], d[2])
    size, share = wp.length(v), f8(2.0)
    if size > f8(1e-12):
        share = f8(2.0) * wp.atan2(size, d[3]) / size
    wi, wj, Rt = R @ b.w[i], Rj @ b.w[j], wp.transpose(R)
    away, angle = Rt @ (q - p), v * share
    speed = Rt @ (b.vel[j] + wp.cross(wj, q - b.pos[j]) - b.vel[i] - wp.cross(wi, p - b.pos[i]))
    spin = Rt @ (wj - wi)
    e, de = v6(away[0], away[1], away[2], angle[0], angle[1], angle[2]), v6(speed[0], speed[1], speed[2], spin[0], spin[1], spin[2])
    if l.start[k] < f8(0.0):
        l.start[k] = t
        w.e0[k] = e
    T = l.capture[k]
    if T > f8(0.0):
        x = wp.clamp((t - l.start[k]) / T, f8(0.0), one)
        gap, rate = one - x * x * x * (f8(10.0) - f8(15.0) * x + f8(6.0) * x * x), f8(-30.0) * x * x * (one - x) * (one - x) / T
        e = e - w.e0[k] * gap
        de = de - w.e0[k] * rate
    f = w.K[k] @ e + w.C[k] @ de
    F, M = v3(f[0], f[1], f[2]), v3(f[3], f[4], f[5])
    if wp.length(F) > l.most[k][0] or wp.length(M) > l.most[k][1]:
        l.closed[k] = 0
        l.broke[k] = t
        return
    w.middle[k] = (p + q) * half
    l.force[k] = R @ F
    l.moment[k] = R @ M


@wp.kernel
def welded(b: Bodies, l: Latches, w: Welds, how: wp.array(dtype=int)):
    i = wp.tid()
    if how[b.flight[i]] != COMPLIANT:
        return
    force, torque = v3(), v3()
    for g in range(l.grip_first[i], l.grip_first[i + 1]):
        k = l.grip[g][0]
        sign = f8(1 - 2 * l.grip[g][1])
        force = force + l.force[k] * sign
        torque = torque + (wp.cross(w.middle[k] - b.pos[i], l.force[k]) + l.moment[k]) * sign
    l.pull[i, 0] = force
    l.pull[i, 1] = torque
    b.force[i] = b.force[i] + force
    b.torque[i] = b.torque[i] + torque
