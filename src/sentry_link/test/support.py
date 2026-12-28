"""Shared by the launch tests: run sentry_link against a fake board, and watch its topics."""

import os
import sys
import time

import launch
import launch_ros.actions
import launch_testing
import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from sentry_link_msgs.msg import LinkStatus

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))


def describe(board, **parameters):
    return (
        launch.LaunchDescription([
            launch_ros.actions.Node(package="sentry_link", executable="sentry_link",
                                    parameters=[{"fake_board_port": board.port, **parameters}]),
            launch_testing.actions.ReadyToTest(),
        ]),
        {"board": board},
    )


class Client:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node("sentry_link_test_client")
        self.imus, self.joints, self.wheels, self.statuses = [], [], [], []
        self.node.create_subscription(Imu, "/gimbal/imu", self.imus.append, 200)
        self.node.create_subscription(JointState, "/gimbal/joint_states", self.joints.append, qos_profile_sensor_data)
        self.node.create_subscription(
            TwistStamped, "/chassis/wheel_velocity", self.wheels.append, qos_profile_sensor_data)
        self.node.create_subscription(LinkStatus, "/chassis/link_status", self.statuses.append, 10)
        self.cmd = self.node.create_publisher(TwistStamped, "/cmd_vel", 10)

    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def spin(self, seconds):
        self.spin_until(lambda: False, seconds)

    def spin_until(self, predicate, timeout=5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if predicate():
                return True
        return False

    def ready(self):
        return self.spin_until(lambda: self.cmd.get_subscription_count() == 1
                               and any(s.clock_synced and s.ack_received for s in self.statuses))

    def age_s(self, stamp):
        return (self.node.get_clock().now().nanoseconds - stamp.sec * 10**9 - stamp.nanosec) * 1e-9


def moving(command):
    """Whether a recorded command asks for enable or any velocity."""
    _, _, flags, _, vx, vy, wz, _ = command
    return bool(flags & 1) or (vx, vy, wz) != (0.0, 0.0, 0.0)
