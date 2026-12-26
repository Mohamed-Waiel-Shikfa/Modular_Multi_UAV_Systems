"""Random numbers without a state: Philox 4x32-10 (Salmon et al., SC 2011) turns (seed, stream, step, place) into 128 random
bits. A flight therefore gets the same noise on every machine and in every batch, and switching one effect off leaves the
others' numbers unchanged."""
import warp as wp

from modular_uav.batch.tables import f8

MOTORS, WIND, AIR, IMU, POSITION = range(1, 6)           # streams
M0, M1 = wp.constant(wp.uint64(0xD2511F53)), wp.constant(wp.uint64(0xCD9E8D57))
W0, W1 = wp.constant(wp.uint32(0x9E3779B9)), wp.constant(wp.uint32(0xBB67AE85))


@wp.func
def philox(seed: wp.uint32, stream: wp.uint32, a: wp.uint32, b: wp.uint32):
    x0, x1, x2, x3 = a, b, wp.uint32(0), wp.uint32(0)
    k0, k1, low = seed, stream, wp.uint64(32)
    for _ in range(10):
        p = M0 * wp.uint64(x0)
        q = M1 * wp.uint64(x2)
        x0, x1, x2, x3 = wp.uint32(q >> low) ^ x1 ^ k0, wp.uint32(q), wp.uint32(p >> low) ^ x3 ^ k1, wp.uint32(p)
        k0, k1 = k0 + W0, k1 + W1
    return x0, x1, x2, x3


@wp.func
def two_normals(a: wp.uint32, b: wp.uint32):
    """Two independent standard normals (Box and Muller), up to 6.8 sigma."""
    size = wp.sqrt(-2.0 * wp.log((float(a) + 0.5) * 2.3283064365386963e-10))
    angle = float(b) * 2.3283064365386963e-10 * 6.283185307179586
    return f8(size * wp.cos(angle)), f8(size * wp.sin(angle))


@wp.kernel
def draw(seed: wp.array(dtype=wp.uint32), flight: wp.array(dtype=int), first: wp.array(dtype=int), stream: int,
         clock: wp.array(dtype=int), out: wp.array2d(dtype=f8)):
    """Standard normals for every row of a table: (rows, 4 n). flight: of each row. first: the first row of each flight."""
    row, block = wp.tid()
    f = flight[row]
    a, b, c, d = philox(seed[f], wp.uint32(stream), wp.uint32((row - first[f]) * (out.shape[1] // 4) + block), wp.uint32(clock[0]))
    x, y = two_normals(a, b)
    z, w = two_normals(c, d)
    out[row, 4 * block] = x
    out[row, 4 * block + 1] = y
    out[row, 4 * block + 2] = z
    out[row, 4 * block + 3] = w
