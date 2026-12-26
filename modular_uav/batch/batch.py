"""Many flights at once: their missions, their controllers, their physics (physics.py), and the modules move without an engine."""
import numpy as np
import warp as wp

from modular_uav.batch import bodies, build, engine, mission, sensors, stiff
from modular_uav.batch.control import steering
from modular_uav.batch.physics import Physics
from modular_uav.batch.tables import f8


class Batch(Physics):
    def __init__(self, configs, device="cpu"):
        """configs: the settings of each flight, all with the same clocks."""
        self.missions, plans = build.plans(configs)
        super().__init__(plans, device)
        self.control_dt = 1.0 / plans[0].freq
        assert all(p.freq == plans[0].freq for p in plans), "the flights of a batch share the clocks"
        with wp.ScopedDevice(self.device):
            ms = self.missions
            self.route, self.seats, self.flights, self.ways = build.missions(ms)
            self.alone, self.mine = steering([m.solo for m in ms])
            self.central, self.ours = steering([m.ctrl for m in ms])
            self.shared, self.parts = steering([m.ctrl.split(m.rotors, m.cfg.local_att_wn / m.cfg.att_wn_rp, m.p, m.Q) for m in ms])
            self.local = any(m.cfg.controller != "centralised" for m in ms)
            self.kf = wp.array(np.concatenate([m.kf for m in ms]), dtype=f8)                 # N per rpm^2
            self.place, self.speed = wp.zeros(self.M, dtype=wp.vec3d), wp.zeros(self.M, dtype=wp.vec3d)
            self.engines = [engine.MuJoCo(plans[f[0]], f) for f in self.alike()]

    def alike(self):
        """Flights that MuJoCo moves, by structure: one list each."""
        groups = {}
        for f, p in enumerate(self.plans):
            if p.how != stiff.BENDING:
                groups.setdefault(engine.mjcf(p, p.pos, np.zeros((p.n, 3)), p.start[2]), []).append(f)
        return list(groups.values())

    def step(self):
        """One step of the physics, and the modules move."""
        def run(kernel, dim, *inputs):
            wp.launch(kernel, dim, list(inputs), device=self.device)

        self.loads()
        run(bodies.free, self.M, self.bodies, self.how, self.dt)
        with wp.ScopedDevice(self.device):                   # MuJoCo Warp runs on the present device
            for moved in self.engines:
                moved.step(run, self.bodies, self.latches, self.first, self.how)

    def control(self):
        """What the missions want, and the rotor speeds that the controllers ask for: once per control step."""
        b, s, m, e, l, clock, first, now, later = (self.bodies, self.seats, self.flights, self.belief, self.latches, self.clock, self.first, self.dt,
                                                   self.control_dt)
        alone, mine, central, ours, shared, parts = self.alone, self.mine, self.central, self.ours, self.shared, self.parts

        def run(kernel, dim, *inputs):
            wp.launch(kernel, dim, list(inputs), device=self.device)

        run(sensors.know, self.M, b, e, self.sensor_law)
        run(mission.decide, self.F, b, self.wings, self.cages, l, self.sensors, e, s, m, self.route, first, alone, mine, central, ours, shared, parts,
            self.touches, self.ways, clock, now, later)
        run(mission.fly_alone, self.M, b, e, s, m, self.route, alone, mine, clock, now, later)
        run(mission.fly_together, self.F, b, e, s, m, self.route, first, central, ours, later)
        if self.local:
            run(mission.look_around, self.M, e, s, b, m, self.place, self.speed)
            run(mission.fly_apart, self.M, b, e, l, s, m, self.route, shared, parts, self.place, self.speed, later)
        run(mission.ask, self.M, b, s, m, self.route, self.kf, alone, mine, central, ours, first, shared, parts, self.rpm)

    def advance(self):
        """One control step."""
        self.control()
        for _ in range(round(self.control_dt / self.dt)):
            self.step()

    def fly(self, seconds=900.0, watch=None, every=0.5):
        """Fly every mission to its end, `seconds` at most. A control step is recorded once and then replayed without Python.
        watch(batch) is called at the start and then every `every` s, to look at the flights on their way."""
        if watch:
            watch(self)
        self.advance()                                       # the first one also fills the wakes
        with wp.ScopedCapture(device=self.device) as step:
            self.advance()
        every = round(every / self.control_dt)
        while self.clock.numpy()[0] * self.dt < seconds and not self.flights.over.numpy().all():
            for _ in range(every):
                wp.capture_launch(step.graph)
            if watch:
                watch(self)
        return self.logs()

    def logs(self):
        """What dock/mission.py keeps of a flight, per flight: the values that dock/checks.py judges."""
        table = {name: getattr(self.flights, name).numpy() for name in mission.Flights.vars}
        out = []
        for f, m in enumerate(self.missions):
            x, log = {k: v[f] for k, v in table.items()}, {}
            if x["snap"][0] >= 0:
                log["snap"] = dict(t=x["snap"][0], gap_cm=100 * x["snap"][1])
            if x["hover"][0] >= 0:
                log["hover"] = dict(err_cm=100 * x["hover"][0], slot_cm=100 * x["hover"][1], held=x["hover"][2] == 1)
            if x["dropped"][1] >= 0:
                log["failure"] = dict(max_tilt=x["tilt"], drop=x["dropped"][0], kept=x["dropped"][1])
            if x["recover"][0] >= 0:
                log["recover"] = dict(time=x["recover"][0], z_min=x["recover"][1])
            if x["final"][0] >= 0:
                log["final"] = dict(err_cm=100 * x["final"][0], held=x["final"][1] == 1)
            if x["circle"] >= 0:
                log["circle"] = dict(err_cm=100 * x["circle"])
            if x["path"] >= 0:
                log["path"] = dict(err_cm=100 * x["path"])
            if x["land"][1] >= 0:
                log["land"] = dict(z=x["land"][0], tilt=x["land"][1], speed=x["land"][2])
            if x["gave_up"] >= 0:
                (why, phase, who, hit), first = (int(n) for n in x["why"]), int(self.first.numpy()[f])
                log["stopped"] = dict(t=x["gave_up"], phase=mission.PHASES[phase], reason=mission.reason(why, mission.PHASES[phase], who - first, hit - first if hit >= 0 else hit))
            if x["home"][0] >= 0:
                log["home"] = dict(t=x["ended"], landed=int(x["home"][0]), of=m.N, reason=int(x["home"][1]) or None)
            out.append(log)
        return out
