"""The physics of some flights: everything that pushes on their modules in one step, whoever moves the modules then.

One table holds all flights: a flight is a run of consecutive modules. A single flight has one, on the processor, and an
engine moves its modules (sims/base.py). A batch has thousands, on a graphics card, and moves them itself (batch.py)."""
import sys
import threading
from typing import NamedTuple

import numpy as np
import warp as wp

from modular_uav.batch import air, bodies, build, cages, joints, motors, noise, sensors, stiff
from modular_uav.batch.tables import f8


class Noise(NamedTuple):
    """Standard normals of one step: one row per module, for the wind one per flight."""
    motors: wp.array                       # (M, 4)
    wind: wp.array                         # (F, 8 blocks) waves of the wind field
    gusts: wp.array                        # (M, 4) Dryden filters
    air: wp.array                          # (M, 16) wake turbulence
    imu: wp.array                          # (M, 12)
    position: wp.array                     # (M, 8)
    rods: wp.array                         # (stiff rods, 4) wake turbulence


def ready(device="cpu"):
    """Every kernel compiled and loaded. That takes 10 to 20 s after a change of the code, and nothing later. Whoever starts
    many flights at once calls this first, so that they do not all compile the same."""
    note = threading.Timer(1, print, ["compiling the physics, only this once: up to a minute"], {"file": sys.stderr, "flush": True})
    note.start()
    wp.load_module("modular_uav.batch", device, recursive=True, max_workers=8)
    note.cancel()


@wp.kernel
def tick(clock: wp.array(dtype=int)):
    clock[0] = clock[0] + 1


@wp.kernel
def fill_ring(w: air.Wakes, m: motors.Motors, b: bodies.Bodies, a: air.Wings):
    """Before the first step: every jet has been blowing for ever, from where its module stands."""
    h, i = wp.tid()
    middle, net, axes, thrust = wp.vec3d(), wp.vec3d(), wp.vec3d(), wp.vec4d()
    for r in range(4):
        at, axis, T = b.pos[i] + b.R[i] @ a.rotors[i, r], b.R[i] @ m.tilt[i, r], m.true_kf[i][r] * m.omega[i][r] * m.omega[i][r]
        w.centre[h, i, r] = at
        w.axis[h, i, r] = air.single(axis)
        thrust[r] = T
        middle, net, axes = middle + at, net + axis * T, axes + axis
    size = wp.length(net)
    w.thrust[h, i] = wp.vec4f(float(thrust[0]), float(thrust[1]), float(thrust[2]), float(thrust[3]))
    w.origin[h, i] = middle / f8(4.0)
    w.along[h, i] = air.single(wp.where(size > f8(1e-12), net / wp.max(size, f8(1e-300)), wp.normalize(axes)))
    w.total[h, i] = float(size)


class Physics:
    def __init__(self, plans, device="cpu"):
        """plans: what each flight is made of (build.complete), all with the same clocks."""
        self.plans, self.device = plans, wp.get_device(device)
        ready(self.device)
        self.dt = plans[0].physics_dt
        assert all(p.physics_dt == self.dt for p in plans), "the flights of a batch share the clocks"
        start = build.offsets(p.n for p in plans)
        self.F, self.M = len(plans), int(start[-1])
        with wp.ScopedDevice(self.device):
            self.first = wp.array(start, dtype=int)
            self.bodies = build.bodies(plans, start)
            self.motors, self.motor_law, self.curves = build.motors(plans)
            self.wings, self.air_law, self.field, self.wakes = build.air(plans, self.dt)
            self.sensors, self.sensor_law, self.belief = build.sensors(plans, self.dt)
            self.cages, self.cage_law = build.cages(plans)
            self.latches, self.joint_law, self.pairs, self.touches, self.system, self.levels = build.joints(plans, start, self.cages, self.dt)
            self.most_contacts = int(np.diff(self.touches.first.numpy()).max())           # that a flight has room for
            self.most_grips = int(np.diff(self.latches.grip_first.numpy()).max())         # latches on one module
            self.fitted_law, self.fitted, self.rods, self.welds, self.how = build.stiff(plans, self.dt)
            self.rod_flight = wp.array(self.bodies.flight.numpy()[self.rods.owner.numpy()], dtype=int)
            self.rod_first = wp.array(self.rods.first.numpy()[start[:-1]], dtype=int)
            self.rpm = wp.zeros(self.M, dtype=wp.vec4d)                  # asked of the rotors
            self.clock = wp.zeros(1, dtype=int)                          # steps done
            self.seed = wp.array([p.seed % 2 ** 32 for p in plans], dtype=wp.uint32)
            self.numbers = wp.array(np.arange(self.F), dtype=int)
            waves = self.field.k.shape[1]
            table = lambda n, width: wp.zeros((n, width), dtype=f8)      # noqa: E731
            self.z = Noise(table(self.M, 4), table(self.F, 8 * -(-6 * waves // 8)), table(self.M, 4), table(self.M, 16), table(self.M, 12),
                           table(self.M, 8), table(self.rods.owner.shape[0], 4))
        self.begun, self.recorded = False, None

    def bytes(self):
        """How much memory the tables take."""
        def size(x):
            if isinstance(x, wp.array):
                return x.capacity
            if isinstance(x, tuple):
                return sum(map(size, x))
            return sum(size(getattr(x, k)) for k in x._cls.vars) if hasattr(x, "_cls") else 0
        return sum(size(x) for x in vars(self).values())

    def draw(self):
        """New random numbers for this step."""
        b, z = self.bodies, self.z
        for stream, out in enumerate(z, 1):
            of, first = (self.numbers, self.numbers) if out is z.wind else (self.rod_flight, self.rod_first) if out is z.rods else (b.flight, self.first)
            if out.shape[1]:
                wp.launch(noise.draw, (out.shape[0], out.shape[1] // 4), [self.seed, of, first, stream, self.clock, out], device=self.device)

    def work(self):
        """One step's loads. The first step also fills the wakes; the second is recorded, and replayed from then on."""
        if not self.begun:
            self.loads()
            return
        if self.recorded is None:
            with wp.ScopedCapture(device=self.device) as step:
                self.loads()
            self.recorded = step.graph
        wp.capture_launch(self.recorded)

    def restart(self, omega):
        """The flights go on from where their plans are now, with the rotors at omega (M, 4) rad/s, as if they began here."""
        self.bodies.before.assign(build.cat(p.vel for p in self.plans))
        for turning in (self.motors.omega, self.motors.lagged, self.motors.before):
            turning.assign(omega)
        for name, value in build.beliefs(self.plans).items():
            getattr(self.belief, name).assign(value)
        self.begun = False

    def turn(self, i, was, now):
        """Module i is turned in no time from one attitude (x, y, z, w) to another: its instruments turn with it."""
        wp.launch(sensors.turn_module, 1, [self.sensors, self.belief, i, wp.quatd(*was), wp.quatd(*now)], device=self.device)

    def velocity_at(self, points, t=None, flight=0):
        """(K, 3) m/s, the air of one flight at the points (K, 3) m, now. t: for those who ask a flow at other times; not used."""
        points = wp.array(np.asarray(points, float), dtype=wp.vec3d, device=self.device)
        out = wp.empty_like(points)
        wp.launch(air.sample, len(points), [self.bodies, self.wings, self.wakes, self.air_law, self.field, self.first, self.dt, flight, points, out],
                  device=self.device)
        return out.numpy()

    def loads(self):
        """One step of the physics (dt) with new random numbers, from the rotor speeds asked for in `rpm`: `bodies.force` and `bodies.torque`."""
        b, m, a, w, s, e, c, l, t = (self.bodies, self.motors, self.wings, self.wakes, self.sensors, self.belief, self.cages, self.latches, self.touches)
        F, M, dt, z, clock, first, begin = self.F, self.M, self.dt, self.z, self.clock, self.first, int(not self.begun)

        def run(kernel, dim, *inputs):
            wp.launch(kernel, dim, list(inputs), device=self.device)

        self.draw()
        run(bodies.look, M, b, dt)
        run(motors.motors, M, b, m, self.motor_law, self.curves, self.rpm, z.motors, dt)
        if begin:
            run(fill_ring, w.total.shape, w, m, b, a)
        run(air.gusts, self.field.k.shape, self.air_law, self.field, z.wind, dt)
        run(air.wind, M, b, a, self.air_law, self.field, z.gusts, dt)
        run(air.settle, M, b, a, w, self.air_law, dt)
        run(air.around, (M, 5), b, a, w, self.air_law, first, z.air, dt)
        run(stiff.stiff_rods, self.rods.owner.shape[0], b, a, w, self.rods, self.air_law, first, z.rods, dt)
        run(air.rotors, M, b, m, a, w, self.air_law)
        run(stiff.stiff_drag, M, b, a, self.rods)
        run(stiff.fitted, M, b, m, a, self.fitted, self.fitted_law, first)
        run(stiff.weld, l.pair.shape[0], b, l, self.welds, self.how, clock, dt)
        run(stiff.welded, M, b, l, self.welds, self.how)
        run(air.turn_ring, 1, w)
        run(sensors.imu, M, b, m, s, self.sensor_law, z.imu, begin)
        run(sensors.predict, M, s, e, b, self.sensor_law, dt)
        run(sensors.position, M, b, s, self.sensor_law, z.position, clock, dt)
        run(sensors.correct, M, b, s, e, self.sensor_law, clock, dt)
        run(cages.follow, M, b, c)
        run(cages.place, c.row.shape[0], b, c)
        run(cages.watch, M, b, c, self.cage_law)
        run(cages.around_rods, c.rods.shape[0], b, a, w, c, self.air_law, self.field, first, dt)
        run(cages.rod_drag, c.rods.shape[0], b, c, self.cage_law, self.air_law)
        run(cages.cage_drag, M, b, a, c)
        run(cages.loads, c.load.shape, b, c)
        run(joints.outline, M, b, c, t)
        run(joints.find, F, b, c, l, self.pairs, t, first, self.cage_law)
        run(joints.ground, M, b, c, t)
        run(cages.stiff, M, b, c)
        run(cages.coast, c.load.shape, b, c, self.cage_law, dt)
        run(cages.drift, M, b, c, dt)
        self.join(run)
        run(cages.stiff, M, b, c)
        run(cages.bend, c.load.shape, b, c, self.cage_law, t.joined, dt)
        run(cages.push_back, M, b, c, self.cage_law)
        run(tick, 1, clock)

        self.begun = True

    def join(self, run):
        """Contacts and latches (joints.py)."""
        b, c, l, t, s, clock, dt = self.bodies, self.cages, self.latches, self.touches, self.system, self.clock, self.dt
        L, C, levels = l.pair.shape[0], t.flight.shape[0], self.levels
        run(joints.stretch, L, b, c, l, t, s, self.joint_law, clock, dt)
        s.A.zero_()
        run(joints.own, L, b, l, s, dt)
        run(joints.shared, s.block.shape[0], b, l, s, dt)
        for pivots, rights, targets, drains in zip(*levels):
            run(joints.pivots, pivots[1], s, pivots[0])
            run(joints.rights, rights[1], s, rights[0])
            run(joints.fills, targets[1], s, targets[0])
            run(joints.drains, drains[1], s, drains[0])
        t.some.zero_()
        t.most.zero_()
        run(joints.notice, self.F, t)
        wp.capture_if(t.some, lambda: self.touch(run))
        run(joints.divide, L, s)
        for start, count in reversed(levels.pivots):
            run(joints.backwards, count, s, start)
        run(joints.tear, L, s, l, clock, dt)
        wp.capture_if(t.some, lambda: (run(joints.share, self.F, l, t, self.first), run(joints.rub, C, b, c, l, t, self.joint_law, dt)))
        run(joints.pull, self.M, b, l, t)
        run(joints.pull_modes, c.load.shape, b, c, l, t)

    def touch(self, run):
        """Forces of the contacts, once the latches are eliminated. Only recorded steps with a contact somewhere come here."""
        l, t, s, dt = self.latches, self.touches, self.system, self.dt
        F, L, C, most = self.F, l.pair.shape[0], t.flight.shape[0], self.most_contacts
        run(joints.press, C, self.bodies, self.cages, l, t, self.cage_law, self.joint_law, dt)
        if L:
            t.X.zero_()
            run(joints.lean, (C, 2, self.most_grips), self.bodies, self.cages, l, t, self.cage_law, dt)
            for start, count in self.levels.drains:
                run(joints.leans, (count, most), s, l, t, start)
            run(joints.divide_contacts, (L, most), s, l, t)
            run(joints.meet_right, C, s, l, t)
        run(joints.meet, (C // 4, most // 4), l, t)
        run(joints.guess, F, t)

        def forward():
            run(joints.pivot_four, F, t)
            run(joints.fill_four, C // 4, t)
            run(joints.onwards, 1, t)

        def backward():
            run(joints.solve_four, F, t)
            run(joints.spread_four, C // 4, t)
            run(joints.back, 1, t)

        def round_():
            run(joints.lay_out, C // 4, t)
            wp.capture_while(t.going, forward)
            run(joints.turn_back, 1, t)
            wp.capture_while(t.going, backward)
            run(joints.judge, C // 4, t)
            run(joints.settled, F, t)

        wp.capture_while(t.guessing, round_)
        run(joints.relieve, L, s, l, t)

