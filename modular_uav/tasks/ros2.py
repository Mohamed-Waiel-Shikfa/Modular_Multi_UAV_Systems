"""task: ros2. Programs outside the simulator fly the modules, over ROS 2 (Robot Operating System 2). docs/ros2.md

Every 1 / ros2_rate s of simulated time is a tick: the modules' states go out, a setpoint per module comes in, and the
modules hold it until the next tick, as a Crazyflie does. The controllers of the dock task stay on board. They turn the
setpoints into rotor speeds at `freq`: one controller per module before docking, the assembly's (`controller`) after it.

This file has everything except ROS 2 itself, which is in ros2/bridge.py: Tick and Setpoints are what crosses the
boundary, Exchange decides when it does, Guided flies it.
"""
import sys
import time
from typing import NamedTuple

import numpy as np
from scipy.spatial.transform import Rotation

from modular_uav import sims
from modular_uav.dock.mission import Mission
from modular_uav.models.drone import G
from modular_uav.physics.result import ModelLimit
from modular_uav.utils.flight_log import FlightLog

NAME = "cf{}"                      # module i in topics and frames, as Crazyswarm2 names its drones
REPEAT = 0.5                       # s of wall time between repeats of the first tick


class Tick(NamedTuple):
    """What the N modules report at one instant. World frame: x east, y north, z up. Body frame: x forward, y left, z up."""
    t: float               # s, simulated time
    pos: np.ndarray        # (N, 3) m, world: the onboard estimate, or the truth with sensing: truth
    quat: np.ndarray       # (N, 4) x y z w, body -> world, same source
    vel: np.ndarray        # (N, 3) m/s, world, same source
    omega: np.ndarray      # (N, 3) rad/s, world, same source
    gyro: np.ndarray       # (N, 3) rad/s, body
    acc: np.ndarray        # (N, 3) m/s^2, body, specific force: +9.81 on z at rest
    volts: np.ndarray      # (N,) V, nan without a battery model
    amps: np.ndarray       # (N,) A drawn from the battery, nan without a battery model
    docked: np.ndarray     # (N,) bool: all connectors of the module are latched


class Setpoints(NamedTuple):
    """Where the N modules should be. World frame."""
    pos: np.ndarray        # (N, 3) m
    yaw: np.ndarray        # (N,) rad about world z, 0 along x
    vel: np.ndarray        # (N, 3) m/s
    acc: np.ndarray        # (N, 3) m/s^2


class Exchange:
    """Ticks out, setpoints in.

    ros2_lockstep: true    a tick waits until every module has a setpoint with the stamp of this tick, so what a node
                           computes decides the flight, and not how fast it does.
    ros2_lockstep: false   ticks keep pace with the wall clock and fly the latest setpoints.

    Either way the simulation starts once every module has a setpoint. The first tick is repeated until then: nodes
    find each other in their own time and may miss it. ros2_timeout s of wall time without a setpoint end the run.

    connect(n, on_setpoint, on_dock) makes the link to the outside, with
        publish(stamp, tick)   send a Tick stamped `stamp` ns
        spin(s)                handle one incoming message, waiting at most s seconds for it
        close()
    on_setpoint is receive(); on_dock() -> (docked, what happened)."""

    def __init__(self, cfg, n, connect, on_dock):
        self.lockstep, self.timeout = cfg.ros2_lockstep, cfg.ros2_timeout
        self.setpoints = Setpoints(np.zeros((n, 3)), np.zeros(n), np.zeros((n, 3)), np.zeros((n, 3)))
        self.stamp = self.start = None                       # ns, the tick; s, wall time at simulated time 0
        self.answered = np.zeros(n, bool)                    # modules with a setpoint for this tick
        self.heard = np.zeros(n)                             # s, wall time of each module's last setpoint
        self.received = 0
        self.link = connect(n, self.receive, on_dock)

    def receive(self, i, stamp, pos, yaw, vel, acc):
        """A setpoint for module i. stamp: ns, the tick it answers. In lockstep, an answer to another tick is ignored."""
        if not np.isfinite([*pos, yaw, *vel, *acc]).all():
            sys.exit(f"ros2: the setpoint of {NAME.format(i)} has a value that is not finite: "
                     f"position {pos}, yaw {yaw}, velocity {vel}, acceleration {acc}")
        if self.lockstep and stamp != self.stamp:
            return
        for held, new in zip(self.setpoints, (pos, yaw, vel, acc)):
            held[i] = new
        self.answered[i], self.heard[i] = True, time.monotonic()
        self.received += 1

    def __call__(self, tick):
        """Send a tick -> the Setpoints to fly until the next one."""
        first, self.stamp = self.start is None, round(tick.t * 1e9)
        if first or self.lockstep:
            self._ask(tick, first)
        else:
            self._keep_pace(tick)
        if first:
            self.start = time.monotonic() - tick.t
        return self.setpoints

    def _ask(self, tick, first):
        """Send the tick and wait for the setpoint of every module."""
        self.answered[:] = False
        begin = sent = time.monotonic()
        self.link.publish(self.stamp, tick)
        while not self.answered.all():
            self.link.spin(REPEAT)
            now = time.monotonic()
            if now - begin > self.timeout and not self.answered.all():
                self._give_up(~self.answered, tick.t)
            if first and now - sent > REPEAT:
                self.link.publish(self.stamp, tick)
                sent = now

    def _keep_pace(self, tick):
        """Handle messages until the wall clock reaches the tick, then send it."""
        while True:
            left, before = self.start + tick.t - time.monotonic(), self.received
            self.link.spin(max(left, 0.0))
            if left <= 0 and self.received == before:
                break
        self.link.publish(self.stamp, tick)
        silent = time.monotonic() - self.heard > self.timeout
        if silent.any():
            self._give_up(silent, tick.t)

    def _give_up(self, missing, t):
        names = ", ".join(NAME.format(i) for i in np.flatnonzero(missing))
        what = f"with the stamp of the pose it answers ({t:.3f} s)" if self.lockstep else "at all"
        sys.exit(f"ros2: no setpoint for {names} within {self.timeout:g} s (ros2_timeout) at t={t:.3f} s. A node has to "
                 f"publish one on <name>/cmd_full_state {what}: see docs/ros2.md")


class Guided(Mission):
    """A mission flown from outside: the setpoints say where every module goes, the docking command when to latch.

    After docking the assembly flies to the centre of mass of its modules' setpoints, so the outside goes on commanding
    modules and never needs to know which controller holds them. After docking the hover is judged once it has held (dock/mission.py, Judge). Setpoints
    that lead the assembly to the ground end the flight: the motors stop once it rests there."""

    def __init__(self, cfg, connect):
        super().__init__(cfg)
        self.seq = ["HOVER", "FLY", "DONE"]                  # after APPROACH
        self.hold = cfg.freq // cfg.ros2_rate                # control steps per tick
        self.exchange = Exchange(cfg, self.N, connect, self.dock)
        self.t = 0.0                                         # s, the current tick
        self.last_vel = np.zeros((self.N, 3))

    def step(self, k):
        if k % self.hold == 0:
            self.t = k / self.cfg.freq
            self.setpoints = s = self.exchange(self.tick(self.t))
            if self.phase != "APPROACH":
                self.p_d, self.v_d, self.a_d = (self.m @ x / self.m.sum() for x in (s.pos, s.vel, s.acc))
                self.yaw_d = s.yaw[0] - self.yaws[0]         # module 0 carries the assembly's heading (_motion)
        return super().step(k)

    def tick(self, t):
        """The Tick at time t. With sensing: truth there is no sensor model: the IMU then reads the true rates and
        the specific force averaged over the last tick."""
        pos, vel, R, w = self.sim.states(self.ids)
        now = self.sim.result
        gyro, acc = now.gyro, now.acc
        if gyro is None:
            gyro = w
            acc = np.einsum("nji,nj->ni", R, (vel - self.last_vel) * self.cfg.ros2_rate + [0, 0, G])
        self.last_vel = vel
        unknown = np.full(self.N, np.nan)
        return Tick(t, pos, Rotation.from_matrix(R).as_quat(), vel, np.einsum("nij,nj->ni", R, w), gyro, acc,
                    unknown if now.battery is None else now.battery, unknown if now.current is None else now.current,
                    self.docked())

    def docked(self):
        """(N,) bool: every connector of the module is latched, and none has broken since."""
        out = np.full(self.N, "snap" in self.log)
        for i, j, _ in self.sim.broken:
            out[[i, j]] = False
        return out

    def dock(self):
        """The docking command: latch every connector if all pairs are within snap_gap of their slots at this moment.
        Docking is physical, so the true poses decide. -> (docked, what happened)."""
        if self.phase != "APPROACH":
            return True, "already docked"
        P = self.sim.true_states(self.ids)[0]
        gaps = [np.linalg.norm(P[j] - P[i] - o) for (i, j), o in zip(self.pairs, self.offs)]
        worst = int(np.argmax(gaps))
        i, j = (NAME.format(m) for m in self.pairs[worst])
        found = f"{i} and {j} are {100 * gaps[worst]:.1f} cm from their docked position"
        if gaps[worst] >= self.cfg.snap_gap:
            return False, f"not docked: {found}, snap_gap is {100 * self.cfg.snap_gap:g} cm"
        self._snap(self.t, P, gaps[worst])
        return True, f"docked: {found}, the worst pair"

    def _approach(self, k, t):
        """Every module flies to its own setpoint on its own controller, until the docking command."""
        s, states = self.setpoints, self.sim.states(self.ids)
        self.targets = s.pos
        thrust = self.solo(*states, s.pos, s.yaw, s.vel, s.acc)
        self._record(k, t, states, s.pos.mean(0), states[2][0] @ self.A[0].T)
        if self.print_steps and k % self.print_steps == 0:
            self._say(t, f"APPROACH pos={np.round(states[0], 3).tolist()}")
        return np.sqrt(thrust / self.kf[:, None]), s.pos

    def _give_up(self, t, reason, event=None):
        """Only the outside knows the way home, so the flight ends. A bent cage fails it, and the outside flies on."""
        if "stopped" in self.log or not reason.startswith("model limit"):
            return self._end(t, reason)
        self.log["stopped"] = dict(t=t, phase=self.phase, reason=reason)
        self._say(t, f"MODEL LIMIT: {reason}")
        self.events.append((t, "MODEL LIMIT"))

    def _fly(self, t, seen, true):
        """Wherever the setpoints lead. On the ground, with a setpoint that asks for it: motors off."""
        if self.p_d[2] <= self.rest_z and seen.pos[2] < self.rest_z + 0.015 and abs(seen.vel[2]) < 0.1:
            self._say(t, f"LANDED at {np.round(seen.pos, 3)}; motors off")
            self._next(t, "landed")


def fly(cfg, connect):
    """One flight with the outside behind connect (Exchange) -> exit code."""
    m = Guided(cfg, connect)
    print(m.describe())
    sim = sims.make(cfg, m.starts(), m.welds, m.yaws, m.mtypes, m.kinds, m.no_contact)
    try:
        m.attach(sim, 0, 0)
        flog = FlightLog(cfg, m.N, cfg.freq, missions=[m])
        k = 0
        while k < cfg.max_t * cfg.freq and (command := m.step(k)) is not None:
            flog.log(k, sim, *command)
            try:
                sim.step(command[0])
            except ModelLimit as reason:
                flog.stopped(k, reason)
                break
            k += 1
    finally:
        m.exchange.link.close()
        sim.close()
    flog.finish()
    return m.report()


def run(cfg):
    try:
        from modular_uav.ros2.bridge import Bridge
    except ImportError as e:
        sys.exit(f"task: ros2 needs ROS 2 Jazzy with rclpy and crazyflie_interfaces ({e}): build the container in "
                 "modular_uav/ros2/Dockerfile, or install both and source ROS 2's setup.bash (docs/ros2.md)")
    return fly(cfg, Bridge)
