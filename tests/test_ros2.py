"""task: ros2. The tests fly its example plan without ROS 2; the last one goes through ROS 2 and runs only where it is
installed (docs/ros2.md has the command for the container)."""
import importlib.util
import os
import subprocess
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest

from modular_uav.config import load
from modular_uav.ros2.pair_plan import PairPlan
from modular_uav.tasks import ros2

PAIR = ["--scenario", "scenarios/box/pair.yaml", "--task", "ros2", "--layers", "none", "--print_every", "0"]


class Direct:
    """The link of ros2.Exchange without ROS 2: the plan answers every tick in this process."""

    def __init__(self, n, on_setpoint, on_dock):
        self.on_setpoint, self.on_dock, self.plan, self.ticks = on_setpoint, on_dock, PairPlan(), []
        Direct.last = self

    def publish(self, stamp, tick):
        self.ticks.append(tick)
        t = stamp // 10 ** 9 + stamp % 10 ** 9 * 1e-9        # s, as a node reads it
        if self.plan.time_to_dock(t, tick.pos) and self.on_dock()[0]:
            self.plan.docked = t
        for i, (position, velocity, acceleration) in enumerate(zip(*self.plan.setpoints(t))):
            self.on_setpoint(i, stamp, position, 0.0, velocity, acceleration)

    def spin(self, seconds):
        pass

    def close(self):
        pass


def test_a_plan_from_outside_docks_the_pair(capsys):
    assert ros2.fly(load([*PAIR, "--realism", "ideal"]), Direct) == 0
    assert "docked neighbour pairs" in capsys.readouterr().out
    ticks = Direct.last.ticks
    assert np.allclose(np.diff([x.t for x in ticks]), 1 / 48)
    docked = np.array([x.docked for x in ticks])
    assert not docked[0].any() and docked[-1].all()


@pytest.mark.parametrize("realism", ["ideal", "full"])
def test_tick_content(realism):
    """At rest on the ground, then 0.2 s of climb."""
    ros2.fly(load([*PAIR, "--realism", realism, "--max_t", "0.2"]), Direct)
    first, last = Direct.last.ticks[0], Direct.last.ticks[-1]
    assert np.allclose(first.pos[1] - first.pos[0], [2 * 0.1135, 0, 0], atol=1e-3)            # module 1 is to the east
    assert np.allclose(np.abs(first.quat), [0, 0, 0, 1], atol=1e-6)                           # x y z w
    assert np.allclose(first.acc, [0, 0, 9.81]) and not first.docked.any()
    assert np.isfinite(np.hstack([last.pos, last.quat, last.vel, last.omega, last.gyro, last.acc])).all()
    if realism == "full":
        assert (last.volts > 3.5).all() and (last.volts < 4.3).all() and (last.amps > 0).all()
    else:
        assert np.isnan([last.volts, last.amps]).all() and np.array_equal(last.gyro, last.omega)


def test_rates_and_specific_force_have_the_right_frames():
    """A module turned 90 deg about z and accelerating east: its own right is east, so the force shows on -y."""
    m = ros2.Guided(load([*PAIR, "--realism", "ideal"]), Direct)
    turned = np.repeat([[[0.0, -1, 0], [1, 0, 0], [0, 0, 1]]], 2, axis=0)
    state = np.zeros((2, 3)), np.array([[0.1, 0, 0]] * 2), turned, np.array([[1.0, 0, 0]] * 2)
    m.ids = [0, 1]
    m.sim = SimpleNamespace(states=lambda ids: state, broken=[], result=SimpleNamespace(gyro=None, acc=None, battery=None, current=None))
    x = m.tick(0.0)
    assert np.allclose(x.quat[0], [0, 0, 0.5 ** 0.5, 0.5 ** 0.5])
    assert np.allclose(x.omega[0], [0, 1, 0]) and np.allclose(x.gyro[0], [1, 0, 0])           # roll rate, facing north
    assert np.allclose(x.acc[0], [0, -4.8, 9.81])                                             # 0.1 m/s within 1/48 s


# ------------------------------------------------------------------ when ticks and setpoints cross
class Script:
    """A link that hands over one prepared answer per spin: (module, stamp in ns)."""

    def __init__(self, answers):
        self.answers, self.sent, self.spins = list(answers), [], 0

    def __call__(self, n, on_setpoint, on_dock):
        self.on_setpoint = on_setpoint
        return self

    def publish(self, stamp, tick):
        self.sent.append(stamp)

    def spin(self, seconds):
        self.spins += 1
        if not self.answers:
            time.sleep(min(seconds, 0.01))
            return
        i, stamp = self.answers.pop(0)
        self.on_setpoint(i, stamp, (self.spins, 0, 0), 0.0, (0, 0, 0), (0, 0, 0))


def exchange(answers, *flags):
    link = Script(answers)
    return ros2.Exchange(load([*PAIR, *flags]), 2, link, None), link


def test_lockstep_waits_for_the_answer_to_this_tick():
    ns = 10 ** 9
    ask, link = exchange([(0, 0), (0, 0), (1, 0), (0, 0), (1, ns), (1, 0), (0, ns), (1, 7)])
    assert ask(SimpleNamespace(t=0.0)).pos[:, 0].tolist() == [2, 3]                     # the latest answer of each
    assert ask(SimpleNamespace(t=1.0)).pos[:, 0].tolist() == [7, 5]                     # 4 and 6 answered the last tick
    assert link.sent == [0, ns] and link.answers == [(1, 7)]


def test_the_first_tick_is_repeated_until_the_nodes_are_there(monkeypatch):
    monkeypatch.setattr(ros2, "REPEAT", 0.02)
    ask, link = exchange([])
    link.spin = lambda s: time.sleep(s) if len(link.sent) < 3 else [link.on_setpoint(i, 0, (0, 0, 1), 0, (0, 0, 0), (0, 0, 0))
                                                                    for i in (0, 1)]
    ask(SimpleNamespace(t=0.0))
    assert link.sent == [0, 0, 0]


def test_free_running_keeps_pace_and_flies_the_latest_setpoint():
    ask, link = exchange([(0, 5), (1, 5), (0, 6)], "--ros2_lockstep", "false")
    ask(SimpleNamespace(t=0.0))
    begin = time.monotonic()
    assert ask(SimpleNamespace(t=0.1)).pos[:, 0].tolist() == [3, 2]                     # any stamp, nothing new for cf1
    assert 0.08 < time.monotonic() - begin < 0.5


@pytest.mark.parametrize("flags", [[], ["--ros2_lockstep", "false"]])
def test_a_silent_node_ends_the_run_with_the_reason(flags):
    ask, link = exchange([(0, 0), (1, 0), (0, 10 ** 9)], "--ros2_timeout", "0.05", *flags)
    ask(SimpleNamespace(t=0.0))
    with pytest.raises(SystemExit, match=r"no setpoint for .*cf1 within 0.05 s \(ros2_timeout\) at t=1.000 s"):
        ask(SimpleNamespace(t=1.0))


def test_a_setpoint_that_is_not_finite_is_refused():
    ask, link = exchange([])
    with pytest.raises(SystemExit, match="cf1 has a value that is not finite"):
        ask.receive(1, 0, (0, 0, float("nan")), 0.0, (0, 0, 0), (0, 0, 0))


# ------------------------------------------------------------------ asking for it
def test_without_ros2_it_says_what_to_install(monkeypatch):
    monkeypatch.setitem(sys.modules, "rclpy", None)
    monkeypatch.delitem(sys.modules, "modular_uav.ros2.bridge", raising=False)
    with pytest.raises(SystemExit, match="needs ROS 2 Jazzy with rclpy and crazyflie_interfaces"):
        ros2.run(load(PAIR))


@pytest.mark.parametrize("flags", [["--circle", "true"], ["--sim", "mujoco", "pybullet"], ["--ros2_rate", "100"]])
def test_settings_that_do_not_fit_are_refused(flags):
    with pytest.raises(SystemExit):
        load([*PAIR, *flags])


# ------------------------------------------------------------------ through ROS 2
needs_ros2 = pytest.mark.skipif(importlib.util.find_spec("rclpy") is None, reason="needs ROS 2: run it in the container")


@needs_ros2
def test_every_value_lands_in_its_field():
    """A tick and a setpoint in which every number is different, sent through ROS 2."""
    from crazyflie_interfaces.msg import FullState
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from rclpy.node import Node
    from sensor_msgs.msg import BatteryState, Imu
    from std_msgs.msg import Bool

    from modular_uav.ros2.bridge import Bridge
    arrived, seen = [], {}
    bridge = Bridge(2, lambda *setpoint: arrived.append(setpoint), None)
    try:
        node = Node("outside")
        bridge.executor.add_node(node)
        for name, kind in dict(pose=PoseStamped, velocity=TwistStamped, imu=Imu, battery=BatteryState, docked=Bool).items():
            node.create_subscription(kind, f"cf1/{name}", lambda m, name=name: seen.update({name: m}), 10)
        send = node.create_publisher(FullState, "cf1/cmd_full_state", 10)
        m = FullState()
        m.header.stamp.sec, m.header.stamp.nanosec = 3, 500
        m.pose.position.x, m.pose.position.y, m.pose.position.z = 1.1, 1.2, 1.3
        m.pose.orientation.z, m.pose.orientation.w = np.sin(0.35), np.cos(0.35)
        m.twist.linear.x, m.twist.linear.y, m.twist.linear.z = 2.1, 2.2, 2.3
        m.acc.x, m.acc.y, m.acc.z = 3.1, 3.2, 3.3
        v = np.arange(1.0, 47.0).reshape(2, 23) / 7                                      # row 1 is module cf1
        tick = ros2.Tick(3.5, v[:, :3], v[:, 3:7], v[:, 7:10], v[:, 10:13], v[:, 13:16], v[:, 16:19], v[:, 19], v[:, 20],
                         np.array([False, True]))
        end = time.monotonic() + 10
        while (len(seen) < 5 or not arrived) and time.monotonic() < end:
            bridge.publish(3_500_000_000, tick)
            send.publish(m)
            for _ in range(10):
                bridge.spin(0.02)
    finally:
        bridge.close()
    i, stamp, pos, yaw, vel, acc = arrived[0]
    assert (i, stamp, pos, vel, acc) == (1, 3_000_000_500, (1.1, 1.2, 1.3), (2.1, 2.2, 2.3), (3.1, 3.2, 3.3))
    assert yaw == pytest.approx(0.7)
    read = lambda part, names="xyz": [getattr(part, a) for a in names]
    pose, twist, imu, battery = seen["pose"], seen["velocity"].twist, seen["imu"], seen["battery"]
    assert (pose.header.stamp.sec, pose.header.stamp.nanosec, pose.header.frame_id) == (3, 500_000_000, "world")
    assert imu.header.frame_id == "cf1" and seen["docked"].data is True and battery.present
    assert [*read(pose.pose.position), *read(pose.pose.orientation, "xyzw"), *read(twist.linear), *read(twist.angular),
            *read(imu.angular_velocity), *read(imu.linear_acceleration)] == v[1, :19].tolist()
    assert np.allclose([battery.voltage, battery.current], [v[1, 19], -v[1, 20]])       # 32-bit


@needs_ros2
def test_an_outside_node_docks_the_pair_and_lockstep_matches_the_direct_flight(tmp_path):
    log = ["--save_log", "true", "--log_rate", "480", "--layers", "none"]
    flags = " ".join([*log, "--output_folder", str(tmp_path / "ros2")])
    begin = time.monotonic()
    out = subprocess.run(["ros2", "launch", "modular_uav/ros2/dock_pair.launch.py", f"flags:={flags}"], text=True,
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=600,
                         env={**os.environ, "ROS_DOMAIN_ID": "77"}).stdout
    print(out)
    assert out.count("[PASS]") == 3 and "[FAIL]" not in out and "[simulator-1]: process has finished cleanly" in out
    middle = time.monotonic()
    assert ros2.fly(load([*PAIR, *log, "--output_folder", str(tmp_path / "direct")]), Direct) == 0
    end = time.monotonic()
    a, b = (np.load(next((tmp_path / d).glob("save-flight-*.npy"))) for d in ("ros2", "direct"))
    assert a["states"].shape == b["states"].shape
    worst = np.abs(a["states"] - b["states"]).max()
    print(f"largest difference in any state of any module at any control step: {worst:g}; "
          f"{a['states'].shape[2] / 480:.1f} s of flight took {middle - begin:.1f} s with ROS 2, {end - middle:.1f} s without")
    assert worst < 1e-9
