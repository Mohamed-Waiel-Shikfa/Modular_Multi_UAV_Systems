"""The simulator's ROS 2 node: it copies ticks into messages and messages into setpoints, nothing else.

When a tick is sent and what a setpoint does is decided in tasks/ros2.py. docs/ros2.md lists every topic with its frame,
unit and rate. This is the only file of the simulator that imports ROS 2.
"""
from functools import partial
from math import atan2, isfinite, nan

import rclpy
from crazyflie_interfaces.msg import FullState
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import BatteryState, Imu
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from modular_uav.tasks.ros2 import NAME

WORLD = "world"                                    # frame_id: x east, y north, z up
QUEUE = 10                                         # messages kept per topic, delivered reliably


def _xyz(message, values):
    message.x, message.y, message.z = values


class Bridge:
    """The link that tasks/ros2.Exchange asks for. Everything runs in the simulator's thread, inside spin()."""

    def __init__(self, n, on_setpoint, on_dock):
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)     # Ctrl-C stops the simulator as usual
        self.node = Node("modular_uav")
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.on_setpoint, self.on_dock = on_setpoint, on_dock
        topic = self.node.create_publisher
        self.clock = topic(Clock, "/clock", QUEUE)
        self.modules = []
        for i in range(n):
            name = NAME.format(i)
            self.modules.append([topic(kind, f"{name}/{what}", QUEUE) for kind, what in (
                (PoseStamped, "pose"), (TwistStamped, "velocity"), (Imu, "imu"), (BatteryState, "battery"),
                (Bool, "docked"))])
            self.node.create_subscription(FullState, f"{name}/cmd_full_state", partial(self._setpoint, i), QUEUE)
        self.node.create_service(Trigger, "dock", self._dock)

    def publish(self, stamp, tick):
        clock = Clock()
        clock.clock.sec, clock.clock.nanosec = divmod(stamp, 10 ** 9)
        self.clock.publish(clock)
        for i, publishers in enumerate(self.modules):
            pose, velocity, imu, battery = PoseStamped(), TwistStamped(), Imu(), BatteryState()
            for message, frame in ((pose, WORLD), (velocity, WORLD), (imu, NAME.format(i)), (battery, NAME.format(i))):
                message.header.stamp, message.header.frame_id = clock.clock, frame
            _xyz(pose.pose.position, tick.pos[i].tolist())
            q = pose.pose.orientation
            q.x, q.y, q.z, q.w = tick.quat[i].tolist()
            _xyz(velocity.twist.linear, tick.vel[i].tolist())
            _xyz(velocity.twist.angular, tick.omega[i].tolist())
            imu.orientation_covariance[0] = -1.0             # no orientation in this message, as in Crazyswarm2
            _xyz(imu.angular_velocity, tick.gyro[i].tolist())
            _xyz(imu.linear_acceleration, tick.acc[i].tolist())
            battery.voltage, battery.current = float(tick.volts[i]), -float(tick.amps[i])      # negative: discharging
            battery.present = isfinite(battery.voltage)      # with ideal rotors there is no battery model
            battery.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
            battery.charge = battery.capacity = battery.design_capacity = battery.percentage = battery.temperature = nan
            for publisher, message in zip(publishers, (pose, velocity, imu, battery, Bool(data=bool(tick.docked[i])))):
                publisher.publish(message)

    def spin(self, seconds):
        self.executor.spin_once(timeout_sec=seconds)

    def _setpoint(self, i, message):
        p, q, v, a = message.pose.position, message.pose.orientation, message.twist.linear, message.acc
        yaw = atan2(2 * (q.w * q.z + q.x * q.y), q.w ** 2 + q.x ** 2 - q.y ** 2 - q.z ** 2)
        stamp = message.header.stamp.sec * 10 ** 9 + message.header.stamp.nanosec
        self.on_setpoint(i, stamp, (p.x, p.y, p.z), yaw, (v.x, v.y, v.z), (a.x, a.y, a.z))

    def _dock(self, request, response):
        response.success, response.message = self.on_dock()
        self.node.get_logger().info(response.message)
        return response

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown()
