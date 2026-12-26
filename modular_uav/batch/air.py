"""The air: wind, the jets of the rotors with their travel time, the ground, and what they do to rotors and frames.
Level: L1. Equations and sources: physics/air/{analytic,jet,wind}.py, docs/dev/realism/aero.md.

Wind and jets are computed in single precision, from distances taken in double: the models are good to a few per cent, and
a card is several times faster this way."""
import numpy as np
import warp as wp

from modular_uav.batch.motors import Motors
from modular_uav.batch.tables import Bodies, G, f8, m33, v3, v4

v3f, v4f = wp.vec3f, wp.vec4f
PI = f8(np.pi)
SHAPE = float(np.sqrt(2.0) - 1.0)                               # of a jet's profile: u = u_c / (1 + SHAPE xi^2)^2
CONTRACTED = float(np.sqrt(3.0 * (np.sqrt(2.0) - 1.0) / 4.0) * np.sqrt(2.0))      # half radius at the rotor / rotor radius
FOOT = f8(0.3048)                                            # m
OFF, MEAN, FIELD, DRYDEN = 0, 1, 2, 3                        # wind models


@wp.struct
class AirLaw:
    """One row per flight."""
    density: f8                            # kg/m^3
    slope: f8                              # blade parameter sigma a / 4
    inflow: int
    vortex_ring: int
    jets: int
    delay: int
    turbulence: int
    ground: int
    rotor_drag: int
    frame_drag: int                        # 1: all of it; 2: only what the wind adds, where the fitted model has the rest
    given: int                             # 1: a flow solver says how the air moves at frames and rods
    # ground and ceiling
    ground_range: f8                       # rotor radii
    ground_spacing: f8
    ground_kb: f8
    ground_far: f8                         # the ground term at ground_range, so that it ends without a step
    ground_max: f8
    ceiling: f8                            # m, inf: none
    ceiling_max: f8
    # jets
    spread: float
    bd: float
    z0: float
    merge_start: float
    merge_end: float
    reach: float
    cutoff: float
    max_delay: float                       # s
    disk: float                            # kg/m^3, 8 pi density: what a jet's speed follows from
    axial: float                              # turbulence intensities
    lateral: float
    time_scale: float
    settle: f8                             # s, of the speed at which a jet travels
    gain: float
    # drag
    frame_cd: f8
    rod_cd: f8
    # wind
    wind: int
    mean: v3                               # m/s
    sigma: f8                              # m/s
    tau: f8                                # s
    modes: int
    w20: f8                                # m/s, wind at 20 ft
    slowest: f8                            # m/s, airspeed of the Dryden filters in hover


@wp.struct
class Wings:
    """What the air acts on, and what it remembers. One row per module."""
    radius: wp.array(dtype=f8)             # m, propeller
    length: wp.array(dtype=f8)             # m, the jets' length scale
    kd: wp.array(dtype=f8)                 # N s^2/m, rotor drag
    flap: wp.array(dtype=f8)
    frame: wp.array(dtype=v3)              # m^2, frontal areas along the body axes
    rotors: wp.array2d(dtype=v3)           # (M, 4) m, body frame
    table: wp.array(dtype=int)             # row of `travel` for its size of jet
    travel: wp.array2d(dtype=float)        # (kinds, 2048) travel time over distance
    travel_step: wp.array(dtype=float)     # (kinds,)
    # what changes
    push: wp.array(dtype=f8)               # N, thrust that sets the jet's speed, settling slowly
    pace: wp.array(dtype=float)            # m/s, speed at which its jet sets off
    own: wp.array(dtype=float)             # m/s, how fast the module moves, and how fast the wind there
    breeze: wp.array(dtype=v3f)
    swirl: wp.array2d(dtype=v3)            # (M, 5) wake turbulence at the rotors and at the frame, unit variance
    wind: wp.array(dtype=v3)               # m/s, at the module
    dryden: wp.array2d(dtype=f8)           # (M, 5) filter states
    air: wp.array2d(dtype=v3)              # (M, 5) m/s, at the rotors and at the frame
    thrust: wp.array(dtype=v4)             # N, along each rotor's axis
    drag: wp.array(dtype=v3)               # N, on the frame and, from cages.py, on the cage
    side: wp.array2d(dtype=v3)             # (M, 4) N, world, the air's pull on each rotor across its axis


@wp.struct
class Field:
    """Wind as a sum of waves whose sizes change at random: (flights, modes)."""
    k: wp.array2d(dtype=v3f)               # rad/m
    a: wp.array2d(dtype=v3f)
    b: wp.array2d(dtype=v3f)


@wp.struct
class Wakes:
    """What every module's rotors blew away in the last steps: (steps, modules), a ring."""
    head: wp.array(dtype=int)              # (1,) the newest row
    thrust: wp.array2d(dtype=v4f)          # N
    centre: wp.array3d(dtype=v3)           # (steps, M, 4) m
    axis: wp.array3d(dtype=v3f)
    origin: wp.array2d(dtype=v3)           # m, of the merged jet of the four, its axis and thrust
    along: wp.array2d(dtype=v3f)
    total: wp.array2d(dtype=float)         # N


@wp.struct
class Breath:
    """The jets at one point."""
    u: v3f                                 # m/s
    axial: float                           # m/s, fluctuation along the strongest jet and across it
    lateral: float
    axis: v3f
    time: float                               # s, how fast it changes


@wp.func
def single(v: v3):
    return v3f(float(v[0]), float(v[1]), float(v[2]))


@wp.func
def double(v: v3f):
    return v3(f8(v[0]), f8(v[1]), f8(v[2]))


# ------------------------------------------------------------------ wind
@wp.kernel
def gusts(law: wp.array(dtype=AirLaw), field: Field, z: wp.array2d(dtype=f8), dt: f8):
    """The waves of the wind field change: an Ornstein-Uhlenbeck process each."""
    f, m = wp.tid()
    c = law[f]
    if c.wind == FIELD and m < c.modes:
        decay = wp.exp(-dt / c.tau)
        e, s = float(decay), float(wp.sqrt(f8(1.0) - decay * decay))
        field.a[f, m] = field.a[f, m] * e + single(v3(z[f, 6 * m], z[f, 6 * m + 1], z[f, 6 * m + 2])) * s
        field.b[f, m] = field.b[f, m] * e + single(v3(z[f, 6 * m + 3], z[f, 6 * m + 4], z[f, 6 * m + 5])) * s


@wp.func
def wind_at(c: AirLaw, field: Field, f: int, p: v3):
    u, q = v3f(), single(p)
    for m in range(c.modes):
        angle = wp.dot(field.k[f, m], q)
        u = u + field.a[f, m] * wp.cos(angle) + field.b[f, m] * wp.sin(angle)
    return c.mean + double(u) * (c.sigma / wp.sqrt(f8(c.modes)))


@wp.func
def filtered(x1: f8, x2: f8, T: f8, z: f8, dt: f8):
    """Dryden's lateral filter (1 + sqrt3 T s) / (1 + T s)^2, unit variance."""
    y1 = x1 + dt * (wp.sqrt(T / dt) * z - x1) / T
    return y1, x2 + dt * (y1 - x2) / T


@wp.kernel
def wind(b: Bodies, a: Wings, law: wp.array(dtype=AirLaw), field: Field, z: wp.array2d(dtype=f8), dt: f8):
    """At every module. z: (M, 4) normals for the Dryden filters."""
    i = wp.tid()
    f = b.flight[i]
    c, one = law[f], f8(1.0)
    if c.wind == FIELD:
        a.wind[i] = wind_at(c, field, f, b.pos[i])
    elif c.wind == DRYDEN:
        h = wp.clamp(b.pos[i][2] / FOOT, f8(10.0), f8(1000.0))
        g = f8(0.177) + f8(0.000823) * h
        along, up, strong = h / wp.pow(g, f8(1.2)) * FOOT, h * FOOT, f8(0.1) * c.w20
        side = strong / wp.pow(g, f8(0.4))
        V = wp.max(wp.length(c.mean - b.vel[i]), c.slowest)
        e = wp.exp(-dt * V / along)
        x = a.dryden[i, 0] * e + wp.sqrt(one - e * e) * z[i, 0]
        y1, y2 = filtered(a.dryden[i, 1], a.dryden[i, 2], along / V, z[i, 1], dt)
        z1, z2 = filtered(a.dryden[i, 3], a.dryden[i, 4], up / V, z[i, 2], dt)
        a.dryden[i, 0] = x
        a.dryden[i, 1] = y1
        a.dryden[i, 2] = y2
        a.dryden[i, 3] = z1
        a.dryden[i, 4] = z2
        root = wp.sqrt(f8(3.0))
        a.wind[i] = c.mean + v3(side * x, side * (y2 + root * (y1 - y2)), strong * (z2 + root * (z1 - z2)))
    elif c.wind == MEAN:
        a.wind[i] = c.mean


@wp.func
def wind_there(b: Bodies, a: Wings, c: AirLaw, field: Field, first: int, last: int, p: v3):
    """At any point. The Dryden filters know the wind at the modules only: their average."""
    if c.wind == FIELD:
        return wind_at(c, field, b.flight[first], p)
    if c.wind != DRYDEN:
        return c.mean
    u = v3()
    for i in range(first, last):
        u = u + a.wind[i]
    return u / f8(last - first)


# ------------------------------------------------------------------ jets
@wp.func
def smooth(x: float):
    y = wp.clamp(x, 0.0, 1.0)
    return y * y * (3.0 - 2.0 * y)


@wp.func
def travelled(a: Wings, j: int, zeta: float):
    """Travel time over a distance of zeta jet lengths, in jet lengths over the speed of the jet at its start."""
    row = a.table[j]
    x, last = zeta / a.travel_step[row], a.travel.shape[1] - 1
    n = wp.min(int(x), last - 1)
    part = wp.min(x - float(n), 1.0)
    return a.travel[row, n] * (1.0 - part) + a.travel[row, n + 1] * part


@wp.func
def jets_at(a: Wings, w: Wakes, c: AirLaw, first: int, last: int, p: v3, owner: int, disk: float, moving: float, dt: float):
    """The jets of modules first .. last at the point p, but for those of `owner` (-1: none to leave out). disk: m, radius of
    the rotor that the air is averaged over, 0 for a point. moving: 1 to allow for the sources' own speed in the search."""
    H, head, area = w.thrust.shape[0], w.head[0], SHAPE * disk * disk
    out = Breath()
    out.time = 1.0
    ax2, lat2, best = float(0.0), float(0.0), float(0.0)
    for j in range(first, last):
        if j == owner:
            continue
        l, R = float(a.length[j]), float(a.radius[j])
        d, axis = single(p - w.origin[head, j]), v3f(w.along[head, j])
        below = -wp.dot(d, axis)                              # the jet moves along -axis
        tau = float(0.0)
        if c.delay == 1:
            tau = wp.min(travelled(a, j, wp.max(below, 0.0) / l) * l / a.pace[j], c.max_delay)
        skew = (moving * a.own[j] + wp.length(a.breeze[j])) * tau
        if below < -skew - 2.0 * R or below > c.reach * l + skew:
            continue
        zeta = wp.max(below, 0.0) / l
        wide = wp.max(c.spread * (zeta - c.z0) * l, CONTRACTED * R + c.spread * zeta * l)
        far = c.cutoff * wp.sqrt(wide * wide + area) + 2.0 * R + skew
        if wp.dot(d, d) - below * below > far * far:
            continue
        # the jet that arrives now left at t - tau, and has drifted with the wind since
        back = tau / dt
        n = wp.min(int(back), H - 1)
        part = back - float(n)
        ia = head - n
        if ia < 0:
            ia = ia + H
        ib = ia - 1
        if ib < 0:
            ib = ib + H
        if n + 1 > H - 1:
            ib = ia
            part = 0.0
        g, drift = 1.0 - part, a.breeze[j] * tau
        axis = wp.normalize(w.along[ia, j] * g + w.along[ib, j] * part)
        total = w.total[ia, j] * g + w.total[ib, j] * part
        d = single(p - w.origin[ia, j]) * g + single(p - w.origin[ib, j]) * part - drift
        below = -wp.dot(d, axis)
        zeta = below / l
        merged = smooth((zeta - c.merge_start) / (c.merge_end - c.merge_start))
        if merged > 0.0 and zeta > 0.0 and total > 0.0 and zeta <= c.reach:         # far away: one jet per module
            uc = wp.sqrt(total / c.disk) / R * c.bd / (zeta - c.z0)
            half = c.spread * (zeta - c.z0) * l
            seen = half * half + area
            q = 1.0 + SHAPE * wp.max(wp.dot(d, d) - below * below, 0.0) / seen
            peak = merged * uc * half * half / seen
            out.u = out.u - axis * (peak / (q * q))
            s = peak / q / wp.sqrt(1.0 + disk * disk / (half * half))
            ax2 = ax2 + (c.axial * s) * (c.axial * s)
            lat2 = lat2 + (c.lateral * s) * (c.lateral * s)
            if s > best:
                best = s
                out.axis = axis
                out.time = c.time_scale * half / uc
        if merged < 1.0:                                      # near by: one jet per rotor, joined by their momentum
            way, sum2 = v3f(), float(0.0)
            for r in range(4):
                T = w.thrust[ia, j][r] * g + w.thrust[ib, j][r] * part
                if T <= 0.0:
                    continue
                axis = wp.normalize(w.axis[ia, j, r] * g + w.axis[ib, j, r] * part)
                d = single(p - w.centre[ia, j, r]) * g + single(p - w.centre[ib, j, r]) * part - drift
                below = -wp.dot(d, axis)
                if below <= 0.0:
                    continue
                start = CONTRACTED * R
                half = start + c.spread * below
                uc = 4.0 * wp.sqrt(T / c.disk) / R * start / half
                seen = half * half + area
                q = 1.0 + SHAPE * wp.max(wp.dot(d, d) - below * below, 0.0) / seen
                peak = (1.0 - merged) * uc * half * half / seen
                u2 = (peak / (q * q)) * (peak / (q * q))
                sum2 = sum2 + u2
                way = way + axis * u2
                s = peak / q / wp.sqrt(1.0 + disk * disk / (half * half))
                ax2 = ax2 + (c.axial * s) * (c.axial * s)
                lat2 = lat2 + (c.lateral * s) * (c.lateral * s)
                if s > best:
                    best = s
                    out.axis = axis
                    out.time = c.time_scale * half / uc
            # normalize answers 0 when the square of the sum is 0 in single precision: rotors that run down come through there
            out.u = out.u - wp.normalize(way) * wp.sqrt(sum2)
    out.u = out.u * c.gain
    out.axial = wp.sqrt(ax2) * c.gain
    out.lateral = wp.sqrt(lat2) * c.gain
    return out


@wp.kernel
def settle(b: Bodies, a: Wings, w: Wakes, law: wp.array(dtype=AirLaw), dt: f8):
    """The speed of a jet follows its thrust slowly, so that a motor that stops does not freeze its jet in mid-air."""
    i = wp.tid()
    T = w.thrust[w.head[0], i]
    a.push[i] = a.push[i] + (f8(1.0) - wp.exp(-dt / law[b.flight[i]].settle)) * (f8(T[0] + T[1] + T[2] + T[3]) - a.push[i])
    a.pace[i] = float(wp.sqrt(wp.max(a.push[i], f8(0.01) * b.mass[i] * G) / (f8(8.0) * law[b.flight[i]].density * PI)) / a.radius[i])
    a.own[i] = float(wp.length(b.vel[i]))
    a.breeze[i] = single(a.wind[i])


@wp.kernel
def around(b: Bodies, a: Wings, w: Wakes, law: wp.array(dtype=AirLaw), first: wp.array(dtype=int), z: wp.array2d(dtype=f8), dt: f8):
    """The air at every rotor and frame. z: (M, 16) normals."""
    i, n = wp.tid()
    f = b.flight[i]
    c, u, p, disk = law[f], v3(), v3(b.pos[i]), float(0.0)
    if n == 4 and c.given == 1:
        return
    if n < 4:
        p = p + b.R[i] @ a.rotors[i, n]
        disk = float(a.radius[i])
    if c.jets == 1:
        jet = jets_at(a, w, c, first[f], first[f + 1], p, i, disk, 1.0, float(dt))
        u, along = double(jet.u), double(jet.axis)
        if c.turbulence == 1:
            e = wp.exp(-dt / wp.max(f8(jet.time), dt))
            swirl = a.swirl[i, n] * e + v3(z[i, 3 * n], z[i, 3 * n + 1], z[i, 3 * n + 2]) * wp.sqrt(f8(1.0) - e * e)
            a.swirl[i, n] = swirl
            u = u + swirl * f8(jet.lateral) + along * (f8(jet.axial - jet.lateral) * wp.dot(swirl, along))
    a.air[i, n] = u + a.wind[i]


# ------------------------------------------------------------------ rotors and frames
@wp.func
def loaded(c: AirLaw, w: f8, kf: f8, R: f8, climb: f8, side: f8):
    """N, thrust of a rotor at w rad/s that moves through the air: along its axis and across it, m/s (momentum theory)."""
    zero, one, two = f8(0.0), f8(1.0), f8(2.0)
    still = kf * w * w
    if w <= f8(1e-6) or kf <= zero or (climb == zero and side == zero):
        return still
    A, tip = PI * R * R, w * R
    C0 = kf / (c.density * A * R * R)
    theta = C0 / c.slope + wp.sqrt(C0 / two)
    lc, mu = climb / tip, side / tip
    top = theta * (one + f8(1.5) * mu * mu) - lc
    C = C0
    for _ in range(60):
        li = f8(0.0)
        if C > f8(1e-12):
            lh = wp.sqrt(C / two)
            x = lc / lh
            if x >= zero:
                g = f8(-0.5) * x + wp.sqrt(f8(0.25) * x * x + one)
            elif x <= -two:
                g = f8(-0.5) * x - wp.sqrt(f8(0.25) * x * x - one)
            elif c.vortex_ring == 1:
                g = (f8(1.15) - x * (f8(1.125) + x * (f8(1.372) + x * (f8(1.718) + x * f8(0.655))))) / f8(1.15)
            else:
                g = one
            li = lh * g / wp.sqrt(one + (mu / lh) * (mu / lh))
        d = wp.max(c.slope * (top - li), zero) - C
        C = C + f8(0.6) * d
        if wp.abs(d) < f8(1e-10) * C0:
            break
    return still * (C / C0)


@wp.func
def ground_term(z: f8, spacing: f8, kb: f8):
    """Sanchez-Cuevas, Heredia and Ollero 2017, at z rotor radii."""
    d2, z2 = spacing * spacing, f8(4.0) * z * z
    return (f8(1.0) / (f8(16.0) * z * z) + z / wp.pow(d2 + z2, f8(1.5)) + f8(0.5) * z / wp.pow(f8(2.0) * d2 + z2, f8(1.5))
            + f8(2.0) * kb * z / wp.pow(d2 / f8(2.0) + z2, f8(1.5)))


@wp.func
def near_surface(c: AirLaw, height: f8, up: f8, R: f8):
    """How much more a rotor gives near the ground or a ceiling. up: vertical part of its axis."""
    one, gain = f8(1.0), f8(1.0)
    if up <= f8(0.05):                                        # tilted by more than 87 degrees
        return gain
    if c.ground == 1:
        z = wp.max(wp.max(height, f8(0.0)) / up / R, f8(0.25))
        if z < c.ground_range:
            D = wp.max(ground_term(z, c.ground_spacing, c.ground_kb) - c.ground_far, f8(0.0))
            gain = gain / wp.max(one - D, one / c.ground_max)
    if wp.isfinite(c.ceiling):
        z = wp.max(wp.max(c.ceiling - height, f8(0.0)) / up / R, f8(1e-3))
        gain = gain * wp.min(f8(0.5) + f8(0.5) * wp.sqrt(one + one / (f8(8.0) * z * z)), c.ceiling_max)
    return gain


@wp.func
def frame_drag(c: AirLaw, area: v3, R: m33, relative: v3):
    """N, world, for air moving at `relative` past a frame."""
    u = wp.transpose(R) @ relative
    return relative * (f8(0.5) * c.density * c.frame_cd * (area[0] * wp.abs(u[0]) + area[1] * wp.abs(u[1]) + area[2] * wp.abs(u[2])))


@wp.kernel
def rotors(b: Bodies, m: Motors, a: Wings, w: Wakes, law: wp.array(dtype=AirLaw)):
    """Thrust and drag of every rotor, drag of every frame; and the thrusts leave as jets."""
    i = wp.tid()
    c, R, vel = law[b.flight[i]], b.R[i], b.vel[i]
    head = (w.head[0] + 1) % w.thrust.shape[0]
    force, torque, thrust, middle, net, axes = v3(), v3(), v4(), v3(), v3(), v3()
    for r in range(4):
        omega, arm, axis = m.omega[i][r], R @ a.rotors[i, r], R @ m.tilt[i, r]
        V = vel + R @ wp.cross(b.w[i], a.rotors[i, r]) - a.air[i, r]
        climb = wp.dot(V, axis)
        across = V - axis * climb
        kf = m.true_kf[i][r]
        T = kf * omega * omega
        if c.inflow == 1:
            T = loaded(c, omega, kf, a.radius[i], climb, wp.length(across))
        at = b.pos[i] + arm
        T = T * near_surface(c, at[2], axis[2], a.radius[i])
        F, side = axis * T + m.pull[i] / f8(4.0), v3()
        if c.rotor_drag == 1:
            side = -across * (a.kd[i] * omega)
            F = F + side
            torque = torque - wp.cross(axis, V) * (a.flap[i] * omega)
        force = force + F
        torque = torque + wp.cross(arm, F)
        thrust[r] = T
        a.side[i, r] = side
        w.centre[head, i, r] = at
        w.axis[head, i, r] = single(axis)
        middle, net, axes = middle + at, net + axis * T, axes + axis
    size = wp.length(net)
    w.thrust[head, i] = v4f(float(thrust[0]), float(thrust[1]), float(thrust[2]), float(thrust[3]))
    w.origin[head, i] = middle / f8(4.0)
    w.along[head, i] = single(wp.where(size > f8(1e-12), net / wp.max(size, f8(1e-300)), wp.normalize(axes)))
    w.total[head, i] = float(size)
    a.thrust[i] = thrust
    drag = v3()
    if c.frame_drag > 0:
        drag = frame_drag(c, a.frame[i], R, a.air[i, 4] - vel)
    if c.frame_drag == 2:
        drag = drag - frame_drag(c, a.frame[i], R, -vel)
    a.drag[i] = drag
    b.force[i] = b.force[i] + force + drag
    b.torque[i] = b.torque[i] + torque


@wp.kernel
def turn_ring(w: Wakes):
    w.head[0] = (w.head[0] + 1) % w.thrust.shape[0]


@wp.kernel
def sample(b: Bodies, a: Wings, w: Wakes, law: wp.array(dtype=AirLaw), field: Field, first: wp.array(dtype=int), dt: f8, flight: int,
           points: wp.array(dtype=v3), out: wp.array(dtype=v3)):
    """The air at any points of one flight, for whoever draws it."""
    n = wp.tid()
    c, begin, end, p = law[flight], first[flight], first[flight + 1], points[n]
    u = wind_there(b, a, c, field, begin, end, p)
    if c.jets == 1:
        u = u + double(jets_at(a, w, c, begin, end, p, -1, 0.0, 0.0, float(dt)).u)
    out[n] = u
