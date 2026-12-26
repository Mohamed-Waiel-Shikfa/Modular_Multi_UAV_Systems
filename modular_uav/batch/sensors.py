"""What each module believes: IMU, positioning system and the extended Kalman filter of the firmware. Level: L1.
Equations and sources: sensing/{imu,positioning,estimator}.py.

The filter's covariance is kept as 4 × 4 blocks of 3 × 3, for the errors of position (world), speed (world), attitude (body)
and accelerometer bias (body). Its step F is mostly unit and zero blocks, so F P F^T is a handful of block products."""
import warp as wp

from modular_uav.batch.bodies import turned
from modular_uav.batch.motors import Motors
from modular_uav.batch.tables import Bodies, G, f8, m33, quat, seconds, v3

v5 = wp.types.vector(length=5, dtype=wp.float64)
LEAST, MOST = f8(1e-6), f8(100.0)                             # bounds of the covariance (kalman_core.c)


@wp.struct
class SensorLaw:
    """One row per flight."""
    onboard: int                           # 0: the controllers see the truth
    # IMU
    gyro_white: f8                         # standard deviations per step
    acc_white: f8
    gyro_walk: f8
    acc_walk: f8
    gyro_range: f8                         # rad/s
    acc_range: f8                          # m/s^2
    gyro_step: f8                          # smallest step of the converter, 0: any value
    acc_step: f8
    vibration: int
    gyro_filter: v5            # b0 b1 b2 a1 a2; b0 = 0: no filter
    acc_filter: v5
    # positioning
    positioning: int                       # 0: none
    period: f8                             # s
    latency: f8                            # s
    place: f8                              # m, standard deviation per axis
    angle: f8                              # rad, negative: it gives no attitude
    lost: f8                               # a measurement whose normal falls below this never arrives
    # filter
    q_acc: v3                              # process noise: accelerometer, body axes, m/s^2
    q_gyro: v3                             # rad/s
    q_bias: f8                             # m/s^2 / s^1/2
    r_place: f8                            # variances of a measurement: m^2, rad^2
    r_angle: f8
    start: f8                              # rad^2, variance of the attitude at the start and after a reset
    reset: f8                              # rad, a measured attitude further off than this replaces the estimate
    thrust_axis: int                       # use the accelerometer along the rotor axis only
    bias: int                              # estimate the accelerometer's bias


@wp.struct
class Sensors:
    """One row per module."""
    gyro_mix: wp.array(dtype=m33)          # scale and misalignment
    acc_mix: wp.array(dtype=m33)
    acc_unit: wp.array(dtype=f8)           # what the calibration at rest divides by
    # what changes
    gyro_bias: wp.array(dtype=v3)          # rad/s
    acc_bias: wp.array(dtype=v3)           # m/s^2
    memory: wp.array2d(dtype=v3)           # (M, 4) filter states: gyro, gyro, accelerometer, accelerometer
    raw: wp.array2d(dtype=v3)              # (M, 2) rad/s and m/s^2, before the filters
    gyro: wp.array(dtype=v3)               # rad/s, body, as the filter gets it
    acc: wp.array(dtype=v3)                # m/s^2
    due: wp.array(dtype=f8)                # s, next measurement of the positioning system
    sent: wp.array(dtype=int)              # measurements taken and delivered so far
    read: wp.array(dtype=int)
    arrives: wp.array2d(dtype=f8)          # (M, waiting) s, measurements on their way: a ring
    seen_at: wp.array2d(dtype=v3)          # m
    seen_q: wp.array2d(dtype=quat)
    # the bias of the positioning system: a sum of waves, (flights, modes)
    wave: wp.array2d(dtype=v3)             # rad/m
    shift: wp.array2d(dtype=f8)            # rad
    size: wp.array2d(dtype=v3)             # m


@wp.struct
class Belief:
    """One row per module: its own estimate of where it is."""
    pos: wp.array(dtype=v3)
    vel: wp.array(dtype=v3)
    q: wp.array(dtype=quat)
    R: wp.array(dtype=m33)
    w: wp.array(dtype=v3)                  # rad/s, body: the filtered gyro
    bias: wp.array(dtype=v3)               # m/s^2, of the accelerometer
    P: wp.array3d(dtype=m33)               # (M, 4, 4) covariance


@wp.func
def converted(x: v3, most: f8, step: f8):
    """Saturated and rounded as by the sensor's converter."""
    if step <= f8(0.0):
        return x
    return v3(wp.rint(wp.clamp(x[0], -most, most) / step) * step, wp.rint(wp.clamp(x[1], -most, most) / step) * step,
              wp.rint(wp.clamp(x[2], -most, most) / step) * step)


@wp.func
def turn_along(s: Sensors, e: Belief, i: int, was: quat, now: quat):
    """A latch turns module i from attitude `was` to `now` in no time. What its filters hold, what it believes and the measurements on
    their way turn with it. Otherwise it takes gravity for a push to the side until the next pose arrives, and is lost by centimetres."""
    world, body = now * wp.quat_inverse(was), wp.quat_inverse(now) * was
    for n in range(s.memory.shape[1]):
        s.memory[i, n] = wp.quat_rotate(body, s.memory[i, n])
    for n in range(s.seen_q.shape[1]):
        s.seen_q[i, n] = world * s.seen_q[i, n]
    e.q[i] = wp.normalize(world * e.q[i])
    e.R[i] = wp.quat_to_matrix(e.q[i])


@wp.kernel
def turn_module(s: Sensors, e: Belief, i: int, was: quat, now: quat):
    turn_along(s, e, i, was, now)


@wp.kernel
def imu(b: Bodies, m: Motors, s: Sensors, law: wp.array(dtype=SensorLaw), z: wp.array2d(dtype=f8), begin: int):
    """begin: 1 in the first step, where the filters start settled. z: (M, 12) normals."""
    i = wp.tid()
    c = law[b.flight[i]]
    if c.onboard == 0:
        return
    f = wp.transpose(b.R[i]) @ (b.acc[i] + v3(f8(0.0), f8(0.0), G))
    if c.vibration == 1:
        f = f + m.shake[i]
    gyro_bias = s.gyro_bias[i] + v3(z[i, 6], z[i, 7], z[i, 8]) * c.gyro_walk
    acc_bias = s.acc_bias[i] + v3(z[i, 9], z[i, 10], z[i, 11]) * c.acc_walk
    s.gyro_bias[i] = gyro_bias
    s.acc_bias[i] = acc_bias
    gyro = converted(gyro_bias + v3(z[i, 0], z[i, 1], z[i, 2]) * c.gyro_white + s.gyro_mix[i] @ b.w[i], c.gyro_range, c.gyro_step)
    acc = converted(acc_bias + v3(z[i, 3], z[i, 4], z[i, 5]) * c.acc_white + s.acc_mix[i] @ f, c.acc_range, c.acc_step) / s.acc_unit[i]
    s.raw[i, 0] = gyro
    s.raw[i, 1] = acc
    if c.gyro_filter[0] > f8(0.0):                            # second-order low-pass, direct form II
        k, one = c.gyro_filter, f8(1.0)
        if begin == 1:
            s.memory[i, 0] = gyro / (one + k[3] + k[4])
            s.memory[i, 1] = s.memory[i, 0]
        now = gyro - s.memory[i, 0] * k[3] - s.memory[i, 1] * k[4]
        gyro = now * k[0] + s.memory[i, 0] * k[1] + s.memory[i, 1] * k[2]
        s.memory[i, 1] = s.memory[i, 0]
        s.memory[i, 0] = now
        h = c.acc_filter
        if begin == 1:
            s.memory[i, 2] = acc / (one + h[3] + h[4])
            s.memory[i, 3] = s.memory[i, 2]
        now = acc - s.memory[i, 2] * h[3] - s.memory[i, 3] * h[4]
        acc = now * h[0] + s.memory[i, 2] * h[1] + s.memory[i, 3] * h[2]
        s.memory[i, 3] = s.memory[i, 2]
        s.memory[i, 2] = now
    s.gyro[i] = gyro
    s.acc[i] = acc


@wp.func
def cross_matrix(a: v3):
    o = f8(0.0)
    return m33(o, -a[2], a[1], a[2], o, -a[0], -a[1], a[0], o)


@wp.func
def turn(a: v3):
    """The rotation by the vector a (rad), Rodrigues."""
    angle = wp.length(a)
    s, c = f8(1.0), f8(0.5)
    if angle > f8(1e-12):
        s, c = wp.sin(angle) / angle, (f8(1.0) - wp.cos(angle)) / (angle * angle)
    S = cross_matrix(a)
    return wp.identity(n=3, dtype=wp.float64) + S * s + S @ S * c


@wp.func
def bounded(x: f8):
    return wp.where(wp.isnan(x) or x > MOST, MOST, x)


@wp.func
def keep(e: Belief, i: int, r: int, c: int, block: m33, mirror: m33):
    """Store a block of the covariance and its mirror image: symmetric and within the bounds."""
    B = (block + wp.transpose(mirror)) * f8(0.5)
    for a in range(3):
        for k in range(3):
            B[a, k] = bounded(B[a, k])
        if r == c:
            B[a, a] = wp.max(B[a, a], LEAST)
    e.P[i, r, c] = B
    e.P[i, c, r] = wp.transpose(B)


@wp.kernel
def know(b: Bodies, e: Belief, law: wp.array(dtype=SensorLaw)):
    """Before the controllers look: without onboard sensing the modules know the truth."""
    i = wp.tid()
    if law[b.flight[i]].onboard == 0:
        e.pos[i] = b.pos[i]
        e.vel[i] = b.vel[i]
        e.R[i] = wp.quat_to_matrix(b.q[i])
        e.w[i] = b.w[i]


@wp.kernel
def predict(s: Sensors, e: Belief, b: Bodies, law: wp.array(dtype=SensorLaw), dt: f8):
    """The estimate moves on with the IMU."""
    i = wp.tid()
    c = law[b.flight[i]]
    if c.onboard == 0:
        return
    zero, half, gyro, R = f8(0.0), f8(0.5), s.gyro[i], e.R[i]
    f, D = s.acc[i] - e.bias[i], m33()
    if c.bias == 1:
        D = R * -dt
    if c.thrust_axis == 1:
        f = v3(zero, zero, f[2])
        for a in range(3):
            D[a, 0] = zero
            D[a, 1] = zero
    B, C = R @ cross_matrix(f) * -dt, turn(gyro * -dt)
    # F = [[1, dt, B dt/2, D dt/2], [0, 1, B, D], [0, 0, C, 0], [0, 0, 0, 1]];  M = F P, then M F^T
    M = wp.zeros((4, 4), dtype=m33)
    for k in range(4):
        P1, bend = wp.copy(e.P[i, 1, k]), B @ e.P[i, 2, k] + D @ e.P[i, 3, k]
        M[0, k] = e.P[i, 0, k] + P1 * dt + bend * (half * dt)
        M[1, k] = P1 + bend
        M[2, k] = C @ e.P[i, 2, k]
        M[3, k] = e.P[i, 3, k]
    Bt, Ct, Dt = wp.transpose(B), wp.transpose(C), wp.transpose(D)
    for r in range(4):
        bend = M[r, 2] @ Bt + M[r, 3] @ Dt
        N1 = M[r, 1] + bend
        M[r, 0] = M[r, 0] + M[r, 1] * dt + bend * (half * dt)
        M[r, 1] = N1
        M[r, 2] = M[r, 2] @ Ct
    q = c.q_acc * dt
    q = wp.cw_mul(q, q)
    M[0, 0] = M[0, 0] + wp.diag(q * (dt * dt))
    M[1, 1] = M[1, 1] + R @ wp.diag(q) @ wp.transpose(R)
    q = c.q_gyro * dt
    M[2, 2] = M[2, 2] + wp.diag(wp.cw_mul(q, q))
    blocks = 3 + c.bias
    if c.bias == 1:
        q = v3(c.q_bias * c.q_bias * dt)
        M[3, 3] = M[3, 3] + wp.diag(q)
    for r in range(blocks):
        for k in range(r, blocks):
            keep(e, i, r, k, M[r, k], M[k, r])
    acc = R @ f - v3(zero, zero, G)
    e.pos[i] = e.pos[i] + e.vel[i] * dt + acc * (half * dt * dt)
    e.vel[i] = e.vel[i] + acc * dt
    e.q[i] = wp.normalize(turned(e.q[i], gyro, dt))
    e.R[i] = wp.quat_to_matrix(e.q[i])
    e.w[i] = gyro


@wp.kernel
def position(b: Bodies, s: Sensors, law: wp.array(dtype=SensorLaw), z: wp.array2d(dtype=f8), clock: wp.array(dtype=int), dt: f8):
    """The positioning system takes a measurement when one is due. z: (M, 8) normals."""
    i = wp.tid()
    f = b.flight[i]
    c, t = law[f], seconds(clock, dt)
    if c.positioning == 0 or s.due[i] > t + f8(1e-9):
        return
    s.due[i] = wp.where(s.due[i] + c.period <= t, t + c.period, s.due[i] + c.period)
    if z[i, 6] < c.lost:
        return
    p, bias, n = b.pos[i], v3(), s.sent[i] % s.arrives.shape[1]
    for k in range(s.wave.shape[1]):
        bias = bias + s.size[f, k] * wp.sin(wp.dot(s.wave[f, k], p) + s.shift[f, k])
    s.seen_at[i, n] = p + v3(z[i, 0], z[i, 1], z[i, 2]) * c.place + bias
    if c.angle >= f8(0.0):
        s.seen_q[i, n] = turned(b.q[i], v3(z[i, 3], z[i, 4], z[i, 5]) * c.angle, f8(1.0))
    s.arrives[i, n] = t + c.latency
    s.sent[i] = s.sent[i] + 1


@wp.func
def learn(e: Belief, i: int, block: int, axis: int, off: f8, variance: f8, dx: wp.array(dtype=v3)):
    """One number measured: `off` from what the filter expects in the given error state. Updates dx and the covariance."""
    S = e.P[i, block, block][axis, axis] + variance
    row = wp.zeros(4, dtype=v3)                               # the state's row of P, before the update
    for k in range(4):
        row[k] = e.P[i, block, k][axis]
    for r in range(4):
        gain = row[r] / S                                     # P is symmetric: its column is its row
        dx[r] = dx[r] + gain * off
        for k in range(4):
            e.P[i, r, k] = e.P[i, r, k] - wp.outer(gain, row[k])


@wp.kernel
def correct(b: Bodies, s: Sensors, e: Belief, law: wp.array(dtype=SensorLaw), clock: wp.array(dtype=int), dt: f8):
    """Measurements that arrive now correct the estimate, as if they were from now (the firmware does not know better)."""
    i = wp.tid()
    c, t = law[b.flight[i]], seconds(clock, dt)
    waiting = s.arrives.shape[1]
    while s.read[i] < s.sent[i] and s.arrives[i, s.read[i] % waiting] <= t + f8(1e-9):
        n = s.read[i] % waiting
        s.read[i] = s.read[i] + 1
        dx = wp.zeros(4, dtype=v3)
        for a in range(3):
            learn(e, i, 0, a, s.seen_at[i, n][a] - e.pos[i][a] - dx[0][a], c.r_place, dx)
        if c.angle >= f8(0.0):
            d = wp.quat_inverse(e.q[i]) * s.seen_q[i, n]
            if d[3] < f8(0.0):
                d = -d
            v = v3(d[0], d[1], d[2])
            if f8(2.0) * wp.atan2(wp.length(v), d[3]) > c.reset:              # far off: start again from the measurement
                e.q[i] = s.seen_q[i, n]
                for k in range(4):
                    e.P[i, 2, k] = m33()
                    e.P[i, k, 2] = m33()
                e.P[i, 2, 2] = wp.identity(n=3, dtype=wp.float64) * c.start
                dx[2] = v3()
            else:
                v = v * (f8(2.0) / d[3])                      # small angle, as the firmware
                for a in range(3):
                    learn(e, i, 2, a, v[a] - dx[2][a], c.r_angle, dx)
        e.pos[i] = e.pos[i] + dx[0]
        e.vel[i] = e.vel[i] + dx[1]
        e.bias[i] = e.bias[i] + dx[3]
        half = dx[2] * f8(0.5)
        e.q[i] = wp.normalize(e.q[i] * quat(half[0], half[1], half[2], f8(1.0)))
        A = wp.identity(n=3, dtype=wp.float64) - cross_matrix(half)           # the attitude error is now seen from the new attitude
        for k in range(4):
            e.P[i, 2, k] = A @ e.P[i, 2, k]
        for k in range(4):
            e.P[i, k, 2] = e.P[i, k, 2] @ wp.transpose(A)
        e.R[i] = wp.quat_to_matrix(e.q[i])
        for r in range(3 + c.bias):
            for k in range(r, 3 + c.bias):
                keep(e, i, r, k, e.P[i, r, k], e.P[i, k, r])
