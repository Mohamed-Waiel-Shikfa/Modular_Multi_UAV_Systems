"""Motors, battery and what differs between one unit and the next. Level: L1. Equations and sources: physics/actuators.py,
docs/dev/realism/actuators.md."""
import warp as wp

from modular_uav.batch.tables import Bodies, G, f8, interp, v3, v4

TURN = f8(6.283185307179586)


@wp.struct
class MotorLaw:
    """One row per flight, for a drone of scale 1."""
    thrust: v4                             # N at v volts: c0 + c1 v + c2 v^2 + c3 v^3
    power: v3                              # W at a thrust of t newtons: p0 + p1 t + p2 t^2
    volts_first: int                       # rows of Curves.thrust and Curves.volts
    volts_count: int
    charge_first: int                      # 11 rows of Curves.charge and Curves.open
    sign: v4                               # of each rotor's reaction torque on the drone
    nominal: f8                            # V
    levels: f8                             # steps of the duty, 0: any value
    rise: f8                               # s
    fall: f8                               # 1/rad
    slew: f8                               # rad/s^2
    noise: f8                              # share of the thrust
    noise_time: f8                         # s
    r0: f8                                 # ohm
    r1: f8                                 # ohm
    relax: f8                              # s, of r1
    capacity: f8                           # A s
    idle: f8                               # A
    ideal: int                             # the rotors turn exactly as asked
    compensated: int                       # the duty makes up for a low battery
    lag: int
    battery: int
    inertia: int                           # of the rotors
    spread: int                            # between units
    imbalance: int


@wp.struct
class Curves:
    thrust: wp.array(dtype=f8)             # N, rising, and the volts that give it
    volts: wp.array(dtype=f8)
    charge: wp.array(dtype=f8)             # 0 to 1, and the battery's open-circuit volts
    open: wp.array(dtype=f8)


@wp.struct
class Motors:
    """One row per module; a v4 holds its four rotors."""
    scale: wp.array(dtype=f8)
    kf: wp.array(dtype=f8)                 # N s^2, the controllers' value, and the true ones
    true_kf: wp.array(dtype=v4)
    true_km: wp.array(dtype=v4)            # N m s^2
    tilt: wp.array2d(dtype=v3)             # (M, 4) rotor axes, body frame, and two directions across each
    across: wp.array2d(dtype=v3)
    beside: wp.array2d(dtype=v3)
    extra_mass: wp.array(dtype=f8)         # kg, what the module weighs more than the controllers think
    centre: wp.array(dtype=v3)             # m, body frame, the true centre of mass
    imbalance: wp.array(dtype=f8)          # kg m
    inertia: wp.array(dtype=f8)            # kg m^2 of one rotor
    # what changes
    lagged: wp.array(dtype=v4)             # rad/s, before the noise
    omega: wp.array(dtype=v4)              # rad/s
    before: wp.array(dtype=v4)             # rad/s, omega a step ago
    omega_dot: wp.array(dtype=v4)          # rad/s^2
    phase: wp.array(dtype=v4)              # rad
    noise: wp.array(dtype=v4)
    volts: wp.array(dtype=f8)              # V
    charge: wp.array(dtype=f8)             # 0 to 1
    drop: wp.array(dtype=f8)               # V across r1
    current: wp.array(dtype=f8)            # A
    pull: wp.array(dtype=v3)               # N, world: force of the extra mass, spread evenly over the rotors
    shake: wp.array(dtype=v3)              # m/s^2, body frame: the rotors' imbalance, felt by the IMU only


@wp.func
def speed(c: MotorLaw, curves: Curves, asked: f8, kf: f8, k: f8, k3: f8, ks: f8, volts: f8, w: f8, dt: f8):
    """rad/s of a rotor after dt, from w and the asked speed (rad/s)."""
    zero, one = f8(0.0), f8(1.0)
    c0, c1, c2, c3 = c.thrust[0], c.thrust[1], c.thrust[2], c.thrust[3]
    wanted, duty = kf * asked * asked, f8(0.0)
    if wanted > zero and not (c.compensated == 1 and volts < f8(2.0)):       # the firmware stops compensating below 2 V
        t = wanted / k3
        v = interp(t, curves.thrust, curves.volts, c.volts_first, c.volts_count)
        if t < curves.thrust[c.volts_first + c.volts_count - 1]:
            for _ in range(3):                                               # Newton on the cubic
                v = v - (((c3 * v + c2) * v + c1) * v + c0 - t) / ((f8(3.0) * c3 * v + f8(2.0) * c2) * v + c1)
        duty = wp.min(v / wp.where(c.compensated == 1, volts, c.nominal), one)
        if c.levels > zero:                                                  # a 16-bit ratio of which the high bits count
            duty = wp.floor(wp.floor(duty * f8(65535.0)) / (f8(65536.0) / c.levels)) / c.levels
    v = duty * volts
    steady = wp.sqrt(k3 * wp.max(((c3 * v + c2) * v + c1) * v + c0, zero) / kf)
    if c.lag == 0:
        return steady
    if steady >= w:
        new = steady + (w - steady) * wp.exp(-dt / (c.rise * ks))
    elif steady <= zero:                                                     # drag alone slows it: exact solutions
        new = w / (one + c.fall * w * dt)
    else:
        g = (w - steady) / (w + steady) * wp.exp(f8(-2.0) * c.fall * steady * dt)
        new = steady * (one + g) / (one - g)
    most = c.slew / k * dt
    return wp.clamp(new, w - most, w + most)


@wp.kernel
def motors(b: Bodies, m: Motors, law: wp.array(dtype=MotorLaw), curves: Curves, rpm: wp.array(dtype=v4), z: wp.array2d(dtype=f8), dt: f8):
    """rpm asked for -> speeds of the rotors, battery, and the loads that the rotors put on the module besides the air's."""
    i = wp.tid()
    c, k, kf, R = law[b.flight[i]], m.scale[i], m.kf[i], b.R[i]
    zero, one = f8(0.0), f8(1.0)
    k3, ks = k * k * k, wp.sqrt(k)
    k35, volts, power = k3 * ks, m.volts[i], f8(0.0)
    lagged, omega, omega_dot, phase, noise = v4(m.lagged[i]), v4(), v4(), v4(m.phase[i]), v4(m.noise[i])
    decay = wp.exp(-dt / (c.noise_time * ks))
    torque, momentum, shake = v3(), v3(), v3()                               # body frame
    for r in range(4):
        w = lagged[r]
        new = rpm[i][r] * (TURN / f8(60.0))
        if c.ideal == 0:
            new = speed(c, curves, new, kf, k, k3, ks, volts, w, dt)
        lagged[r] = new
        omega_dot[r] = (new - w) / dt
        if c.noise > zero:                                                   # Ornstein-Uhlenbeck, exact step
            noise[r] = decay * noise[r] + wp.sqrt(one - decay * decay) * z[i, r]
            new = new * wp.sqrt(wp.max(one + c.noise * noise[r], zero))
        omega[r] = new
        angle = phase[r] - c.sign[r] * new * dt
        phase[r] = angle - TURN * wp.floor(angle / TURN)
        if new > zero:
            t = kf * new * new / k3
            power = power + k35 * ((c.power[2] * t + c.power[1]) * t + c.power[0])
        along = c.sign[r] * m.true_km[i][r] * new * new
        if c.inertia == 1:
            along = along + c.sign[r] * m.inertia[i] * omega_dot[r]
            momentum = momentum - m.tilt[i, r] * (c.sign[r] * m.inertia[i] * new)
        torque = torque + m.tilt[i, r] * along
        if c.imbalance == 1:
            shake = shake + (m.across[i, r] * wp.cos(phase[r]) + m.beside[i, r] * wp.sin(phase[r])) * (m.imbalance[i] * new * new)
    m.lagged[i] = lagged
    m.before[i] = m.omega[i]
    m.omega[i] = omega
    m.omega_dot[i] = omega_dot
    m.phase[i] = phase
    m.noise[i] = noise
    m.shake[i] = shake / b.mass[i]
    if c.inertia == 1:
        torque = torque - wp.cross(b.w[i], momentum)
    if c.spread == 1:                                                        # weight and inertia of what the engine does not know
        felt = b.acc[i] + v3(zero, zero, G)
        m.pull[i] = felt * (-m.extra_mass[i])
        torque = torque - wp.cross(m.centre[i], wp.transpose(R) @ felt) * (b.mass[i] + m.extra_mass[i])
    b.torque[i] = b.torque[i] + R @ torque

    current = c.idle * k35 + power / wp.max(volts, f8(0.1))
    m.current[i] = current
    if c.battery == 1:
        a = wp.exp(-dt / (c.relax * ks))
        drop = a * m.drop[i] + (one - a) * (c.r1 / k35) * current
        charge = wp.max(m.charge[i] - current * dt / (c.capacity * k * k3), zero)
        m.drop[i] = drop
        m.charge[i] = charge
        m.volts[i] = wp.max(interp(charge, curves.charge, curves.open, c.charge_first, 11) - (c.r0 / k35) * current - drop, f8(0.1))
    else:
        m.volts[i] = c.nominal
