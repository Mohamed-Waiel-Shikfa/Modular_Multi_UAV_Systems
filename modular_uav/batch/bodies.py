"""Motion of the modules as rigid bodies. Loads are constant over a step (sims/base.py).

`free` is what MuJoCo's RK4 integrator does to a body that nothing holds: with flexible cages every load, contacts and
latches included, comes from our models, and an engine has nothing else to add."""
import warp as wp

from modular_uav.batch.tables import Bodies, G, f8, quat, v3


@wp.kernel
def look(b: Bodies, dt: f8):
    """At the start of a step: attitude as a matrix, acceleration over the last step, and loads cleared."""
    i = wp.tid()
    b.R[i] = wp.quat_to_matrix(b.q[i])
    b.acc[i] = (b.vel[i] - b.before[i]) / dt
    b.before[i] = b.vel[i]
    b.force[i] = v3()
    b.torque[i] = v3()


@wp.func
def turned(q: quat, w: v3, dt: f8):
    """q after turning at w (rad/s, body frame) for dt."""
    speed = wp.length(w)
    s = wp.sin(f8(0.5) * speed * dt) / speed if speed > f8(0.0) else f8(0.0)
    return q * quat(w[0] * s, w[1] * s, w[2] * s, wp.cos(f8(0.5) * speed * dt))


@wp.func
def spin_up(q: quat, w: v3, J: v3, torque: v3):
    """rad/s^2, body frame. torque: world."""
    return wp.cw_div(wp.quat_rotate_inv(q, torque) - wp.cross(w, wp.cw_mul(J, w)), J)


@wp.kernel
def free(b: Bodies, how: wp.array(dtype=int), dt: f8):
    """One step of the classical Runge-Kutta method. how: 0 for the flights that no engine moves."""
    i = wp.tid()
    if how[b.flight[i]] != 0:
        return
    J, torque, q, w, half = b.J[i], b.torque[i], b.q[i], b.w[i], f8(0.5) * dt
    a = b.force[i] / b.mass[i] - v3(f8(0.0), f8(0.0), G)
    b.pos[i] = b.pos[i] + (b.vel[i] + a * half) * dt
    b.vel[i] = b.vel[i] + a * dt
    k0 = spin_up(q, w, J, torque)
    w1 = w + k0 * half
    k1 = spin_up(turned(q, w, half), w1, J, torque)
    w2 = w + k1 * half
    k2 = spin_up(turned(q, w1, half), w2, J, torque)
    w3 = w + k2 * dt
    k3 = spin_up(turned(q, w2, dt), w3, J, torque)
    two, six = f8(2.0), f8(6.0)
    b.q[i] = wp.normalize(turned(q, (w + (w1 + w2) * two + w3) / six, dt))
    b.w[i] = w + (k0 + (k1 + k2) * two + k3) * (dt / six)
