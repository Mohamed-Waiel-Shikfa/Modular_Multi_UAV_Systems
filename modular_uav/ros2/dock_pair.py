"""Example of a program outside the simulator: a ROS 2 node that flies cf0 and cf1 to each other and docks them.

It knows the topics of docs/ros2.md and nothing else of the simulator. Start it together with the simulator:

    ros2 launch modular_uav/ros2/dock_pair.launch.py

It answers every tick of the simulator: once both modules have reported a pose with the same time stamp, it sends both a
setpoint with that stamp. When they are close enough it calls the docking service first and waits for the answer, so the
docking always falls into the same tick.
"""
from functools import partial

import numpy as np
import rclpy
from crazyflie_interfaces.msg import FullState
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Trigger

from modular_uav.ros2.pair_plan import PairPlan

MODULES = ("cf0", "cf1")


class DockPair(Node):
    def __init__(self):
        super().__init__("dock_pair")
        self.plan = PairPlan()
        self.poses = [None for _ in MODULES]                 # the last pose of each
        self.commands = [self.create_publisher(FullState, f"{m}/cmd_full_state", 10) for m in MODULES]
        self.dock = self.create_client(Trigger, "dock")
        self.dock.wait_for_service()                         # the simulator is up
        for i, m in enumerate(MODULES):
            self.create_subscription(PoseStamped, f"{m}/pose", partial(self.on_pose, i), 10)

    def on_pose(self, i, pose):
        self.poses[i] = pose
        stamp = pose.header.stamp
        if any(p is None or p.header.stamp != stamp for p in self.poses):
            return                                           # the other module's pose of this tick is on its way
        t = stamp.sec + stamp.nanosec * 1e-9
        at = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in self.poses])
        if self.plan.time_to_dock(t, at):
            self.dock.call_async(Trigger.Request()).add_done_callback(partial(self.on_docked, stamp, t))
        else:
            self.send(stamp, t)

    def on_docked(self, stamp, t, future):
        answer = future.result()
        self.get_logger().info(f"t={t:.3f} s: {answer.message}")
        if answer.success and self.plan.docked is None:
            self.plan.docked = t
        self.send(stamp, t)

    def send(self, stamp, t):
        for publisher, position, velocity, acceleration in zip(self.commands, *self.plan.setpoints(t)):
            m = FullState()                                  # its default orientation is yaw 0
            m.header.stamp, m.header.frame_id = stamp, "world"
            for part, values in ((m.pose.position, position), (m.twist.linear, velocity), (m.acc, acceleration)):
                part.x, part.y, part.z = values.tolist()
            publisher.publish(m)


def main():
    rclpy.init()
    try:
        rclpy.spin(DockPair())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                                                 # Ctrl-C, or the launch file ends the flight
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
