"""What the engines share: the step loop, the loads on every module, and the state the tasks read.

An engine backend (mujoco_sim.py, pybullet_sim.py, isaac_sim.py) only knows rigid bodies. It fills in:

    build(starts, rpys, no_contact)   create the world, the modules and any viewer
    read() -> pos, quat, vel, w       (N, 3) world m; (N, 4) x y z w; (N, 3) world m/s; (N, 3) body rad/s
    apply(wrench)                     (N, 6) world [F, tau about the CoM], N and N m, for the next step
    advance()                         one physics step; an engine that notices a blow-up itself raises NotFinite
    weld(n)                           rigidly join weld pair n
    set_attitude(i, R)                turn module i in place, body rates zeroed
    put(pos, quat, vel, w)            put every module into a state, given as read() returns it
    disconnect()

Everything that pushes on a module is computed once, for every engine, by the kernels of modular_uav/batch (physics.py). They
run compiled on one processor core. A step is recorded once and then replayed.
"""
import numpy as np
from scipy.spatial.transform import Rotation

from modular_uav.config.resolve import needs_substeps
from modular_uav.control.stock_pid import StockPID
from modular_uav.models import module
from modular_uav.physics.result import ModelLimit, NotFinite, StepResult
from modular_uav.physics.vehicle import RPM
from modular_uav.sensing.estimator import Estimator


class BaseSim:
    view = None                        # live viewer, with gui: true
    alone = True                       # False: only a plan, for a batch (batch/build.py)
    hold = False                       # a cage at the limit of its model: go on, and leave it to whoever flies (True), or stop

    def __init__(self, cfg, starts, welds, rpys, mtypes, kinds, no_contact):
        self.cfg, self.welds, self.mtypes, self.kinds, self.no_contact = cfg, welds, mtypes, kinds, no_contact
        self.freq = cfg.freq
        self.physics_freq = cfg.physics_hz if needs_substeps(cfg) else cfg.freq     # a multiple of freq (loader)
        self.physics_dt = 1.0 / self.physics_freq
        self.n = len(starts)
        self.drones = [module.coefficients(mtypes[k]) for k in kinds]
        self._rpm_max = np.array([d.MAX_RPM for d in self.drones])[:, None]
        self.steps = 0                  # control steps done
        self.drawings = []              # (every how many control steps, callback); draw_at() adds one
        self.broken, self.bent = [], {}
        self.physics = self.flow = self._result = None

        starts = np.asarray(starts, float)
        try:
            self.build(starts, np.zeros((self.n, 3)) if rpys is None else np.asarray(rpys, float), no_contact)
            self._refresh()
            if self.alone:
                self._prepare()
            if self.view is not None:
                self.drawings.append((1, self.view.draw))
        except Exception:
            self.close()
            raise

    def _prepare(self):
        """The tables of its physics. On a processor their numpy views are the tables themselves."""
        from modular_uav.batch.build import complete
        from modular_uav.batch.physics import Physics
        from modular_uav.physics.cfd.coupling import Flow
        complete(self)
        if self.cfg.seed is None:
            print(f"realism seed: {self.seed}")
        p = self.physics = Physics([self])
        self._state = [x.numpy() for x in (p.bodies.pos, p.bodies.q, p.bodies.vel, p.bodies.w)]
        self._wrench = [x.numpy() for x in (p.bodies.force, p.bodies.torque)]
        self._belief = [x.numpy() for x in (p.belief.pos, p.belief.vel, p.belief.R, p.belief.w)]
        self._command, self._closed, self._bent, self._broke = (x.numpy() for x in (p.rpm, p.latches.closed, p.cages.bent, p.latches.broke))
        self.flow = Flow(self) if self.cfg.aero == "navier_stokes" else None

    # ------------------------------------------------------------------ stepping

    def step(self, rpm):
        """One control step: hold the commanded rpm (N, 4) over the physics substeps, then draw. Raises NotFinite when the
        simulation blows up, and keeps the last good state."""
        self._command[:] = np.clip(np.reshape(rpm, (self.n, 4)), 0, self._rpm_max)
        for _ in range(self.physics_freq // self.freq):
            self._refresh()
            for table, value in zip(self._state, (self.pos, self.quat, self.vel, self.w)):
                table[:] = value
            if self.flow is not None:
                self.flow.look()
            self.physics.work()
            self._result = None
            if self.flow is not None:
                self.flow.advance()
            if not (np.isfinite(self._wrench[0]).all() and np.isfinite(self._wrench[1]).all()):
                raise NotFinite
            self.apply(np.hstack(self._wrench))
            self.advance()
        self._refresh()
        self._watch()
        for every, draw in self.drawings:
            if self.steps % every == 0:
                draw()
        self.steps += 1

    def _watch(self):
        """Joints that broke in this step, and cages that bent further than their model goes."""
        if self._bent.any():
            by = self.physics.cages.bent_by.numpy()
            for i in np.flatnonzero(self._bent):
                if i not in self.bent:
                    self.bent[int(i)] = f"a cage bent by {100 * by[i, 0]:.1f} % of its size and a rod stretched by {100 * by[i, 1]:.1f} %{self._struck(i)}"
                    if not self.hold:
                        raise ModelLimit(f"{self.bent[int(i)]}. Its model is good for {100 * self.cfg.elastic_strain_limit:g} %")
        for k in np.flatnonzero(self._broke >= 0):
            i, j, *_ = self.welds[k]
            t = float(self._broke[k])
            if (i, j, t) not in self.broken:
                load = [np.linalg.norm(x.numpy()[k]) for x in (self.physics.latches.force, self.physics.latches.moment)]
                self.broken.append((i, j, t))
                print(f"t={t:6.3f}s WELD BROKEN: modules {i}-{j}, load {load[0]:.2f} N / {load[1]:.3f} N m")

    def _struck(self, i):
        """What module i presses against hardest, as the end of a sentence; empty when it touches nothing."""
        t = self.physics.touches
        pairs, depth = (x.numpy()[:t.count.numpy()[0]] for x in (t.module, t.depth))
        mine = np.flatnonzero((pairs == i).any(axis=1))
        if not len(mine):
            return ""
        other = pairs[mine[np.argmax(depth[mine])]].sum() - i
        return " when it hit the ground" if other < 0 else f" when modules {min(i, other)} and {max(i, other)} collided"

    def place(self, pos, vel, R, w, rpm):
        """Put every module into a state in the middle of a flight: what true_states() returns, and the speed its rotors
        turn at, (N, 4) RPM. The next step goes on from there, and every module knows where it is."""
        self.put(np.asarray(pos, float), Rotation.from_matrix(R).as_quat(), np.asarray(vel, float), np.asarray(w, float))
        self._refresh()
        self.estimator = Estimator(self.cfg, self.vehicle, self.pos, self.vel, self.R)
        self.physics.restart(np.asarray(rpm) * RPM)

    def turn(self, i, R):
        """Turn module i to attitude R in place, as its latch does when it closes. What it believes turns with it."""
        if self.cfg.sensing == "onboard":
            self.physics.turn(i, self.quat[i], Rotation.from_matrix(R).as_quat())
        self.set_attitude(i, R)

    def draw_at(self, rate, draw):
        """Call draw() after a control step, `rate` times per simulated second, before the window refreshes."""
        self.drawings.insert(0, (max(1, int(self.freq // rate)), draw))

    @property
    def result(self):
        """What the last physics step worked out (StepResult)."""
        if self._result is None:
            p, v, onboard = self.physics, self.vehicle, self.cfg.sensing == "onboard" and self.physics.begun
            m, a, w, real = p.motors, p.wings, p.wakes, self.cfg.actuators == "crazyflie"
            head, omega, true_kf = w.head.numpy()[0], m.omega.numpy(), m.true_kf.numpy()
            axes, thrust, side = w.axis.numpy()[head].astype(float), a.thrust.numpy().copy(), a.side.numpy().copy()
            self._result = StepResult(
                command=self._command.copy(), rpm=omega / RPM, rotor_pos=w.centre.numpy()[head].copy(), axes=axes, thrust=thrust,
                still_thrust=true_kf * omega ** 2, yaw=v.yaw_sign * m.true_km.numpy() * omega ** 2,
                rotor_force=thrust[..., None] * axes + side + m.pull.numpy()[:, None] / 4, rotor_drag=side, body_air=a.drag.numpy().copy(),
                wrench=np.hstack(self._wrench), welds=p.latches.pull.numpy().reshape(self.n, 6).copy() if self.cfg.structure != "rigid" else None,
                battery=m.volts.numpy().copy() if real else None, current=m.current.numpy().copy() if real else None,
                gyro=p.sensors.gyro.numpy().copy() if onboard else None, acc=p.sensors.acc.numpy().copy() if onboard else None)
        return self._result

    @property
    def diagnostics(self):
        """Scalars for the run summary, as of the last step."""
        p, out = self.physics, {}
        if self.cfg.actuators == "crazyflie":
            out["v_bat_min"] = float(p.motors.volts.numpy().min())
        if self.cfg.structure != "rigid":
            out["broken_welds"] = len(self.broken)
        if self.bends:
            out["max_deformation_m"] = float((p.cages.bend.numpy() * p.cages.span.numpy()).max())
        return out | (self.flow.diagnostics if self.flow is not None else {})

    def _refresh(self):
        state = self.read()
        if not (np.isfinite(state[0]).all() and np.isfinite(state[2]).all()):
            raise NotFinite
        self.pos, self.quat, self.vel, self.w = state
        self.R = Rotation.from_quat(self.quat).as_matrix()

    # ------------------------------------------------------------------ what tasks and controllers read

    def drone(self, i):
        """Module i's coefficients (models/module.coefficients)."""
        return self.drones[i]

    def true_state(self, i):
        """Engine truth: pos (world, m), vel (world, m/s), R (body to world), w (body rates, rad/s)."""
        return self.pos[i].copy(), self.vel[i].copy(), self.R[i].copy(), self.w[i].copy()

    def true_states(self, indices=None):
        ids = slice(None) if indices is None else indices
        return self.pos[ids].copy(), self.vel[ids].copy(), self.R[ids].copy(), self.w[ids].copy()

    def state(self, i):
        """What module i's controller sees: its onboard estimate with onboard sensing, else the truth."""
        return tuple(x[0] for x in self.states([i]))

    def states(self, indices=None):
        if self.cfg.sensing == "truth":
            return self.true_states(indices)
        ids = slice(None) if indices is None else indices
        return tuple(x[ids].copy() for x in self._belief)

    @property
    def velocity_at(self):
        """f(points (K, 3) m) -> (K, 3) m/s, the air this run simulates; None without an air field."""
        if self.flow is not None:
            return self.flow.sample
        return self.physics.velocity_at if self.cfg.aero == "analytic" or self.cfg.wind != "off" else None

    @property
    def cage_nodes(self):
        """(P, 3) m, world, of cages that bend."""
        return self.physics.cages.point.numpy()

    @property
    def cage_rods(self):
        """Per module: (pairs of nodes that its rods join, its ModuleType)."""
        return zip(self.cages.rods, (self.mtypes[k] for k in self.kinds))

    def stock_pid(self):
        """The stock Crazyflie PID of every module -> f(i, dt, target_pos) = rpm (4,)."""
        pids = [StockPID(d) for d in self.drones]

        def control(i, dt, target):
            pos, vel, R, _ = self.state(i)
            return pids[i](dt, pos, vel, R, np.asarray(target, float))
        return control

    # ------------------------------------------------------------------ docking, drawing, shutdown

    def snap(self, which=None):
        """Join the docked pairs: all of them, or the weld indices in `which`."""
        which = range(len(self.welds)) if which is None else which
        self._closed[list(which)] = 1
        if self.cfg.structure == "rigid":
            for n in which:
                self.weld(n)

    def draw_plume(self, segs, rgb, legend):
        if self.view is not None:
            self.view.plume(segs, rgb, legend)

    def draw_overlay(self, smoke, arrows, legend):
        if self.view is not None:
            self.view.overlay(smoke, arrows, legend)

    def close(self):
        """Release threads, windows and the engine. Safe to call twice, and after a failed construction."""
        try:
            for part in (self.flow, self.view):
                if part is not None:
                    part.close()
        finally:
            self.disconnect()
