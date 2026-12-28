"""Drive sim_robot with a trivial controller and judge it with goal_tour."""
import math
import os
from pathlib import Path
import tempfile
import unittest

from geometry_msgs.msg import PoseStamped, TwistStamped
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
import launch_testing
from launch_testing.actions import ReadyToTest
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool

# Set before launch reads the environment, so that a robot or simulation next to this test stays out.
os.environ.setdefault('ROS_DOMAIN_ID', '74')
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'

MAPS = Path(__file__).resolve().parent.parent / 'maps'
START = (1.5, 1.5)
YAW, YAW_IN_ODOM = 0.5, 2.0     # of base_link at the start


@pytest.mark.launch_test
def generate_test_description():
    # The gimbal turns all the time, so a velocity turned with the wrong yaw would miss the goals.
    sim = Node(package='nav_bringup', executable='sim_robot', output='screen', parameters=[{
        'map': str(MAPS / 'test.yaml'), 'start': [*START, YAW], 'start_yaw_in_odom': YAW_IN_ODOM,
        'gimbal_rate': 2.0}])
    return LaunchDescription([sim, ReadyToTest()]), {'sim': sim}


class StraightLine:
    """Head straight for the goal. The simplest thing that can use the interface."""

    def __init__(self, node):
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.goal = None
        self.command = node.create_publisher(TwistStamped, '/cmd_vel', 1)
        self.arrived = node.create_publisher(Bool, '/nav/arrived', latched)
        node.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 1)
        node.create_subscription(Odometry, '/chassis/odometry', self.on_odometry, 1)

    def on_goal(self, message):
        # odom's origin is the start.
        x, y = message.pose.position.x - START[0], message.pose.position.y - START[1]
        c, s = math.cos(YAW_IN_ODOM - YAW), math.sin(YAW_IN_ODOM - YAW)
        self.goal = c * x - s * y, s * x + c * y
        self.arrived.publish(Bool(data=False))

    def on_odometry(self, message):
        if not self.goal:
            return
        pose = message.pose.pose
        dx, dy = self.goal[0] - pose.position.x, self.goal[1] - pose.position.y
        distance, yaw = math.hypot(dx, dy), 2 * math.atan2(pose.orientation.z, pose.orientation.w)
        command = TwistStamped(header=message.header)
        command.header.frame_id = 'base_link'
        scale = min(1.2, 2 * distance) / max(distance, 1e-3)
        command.twist.linear.x = scale * (math.cos(yaw) * dx + math.sin(yaw) * dy)
        command.twist.linear.y = scale * (math.cos(yaw) * dy - math.sin(yaw) * dx)
        self.command.publish(command)
        if distance < 0.05:
            self.arrived.publish(Bool(data=True))


class TestTour(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('straight_line')
        cls.controller = StraightLine(cls.node)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def tour(self, launch_service, proc_info, proc_output, goals, timeout):
        file = tempfile.NamedTemporaryFile('w', suffix='.yaml')
        self.addCleanup(file.close)
        file.write(f'timeout: {timeout}\ntolerance: 0.1\ngoals: {goals}\n')
        file.flush()
        process = ExecuteProcess(cmd=['ros2', 'run', 'nav_bringup', 'goal_tour', file.name])
        with launch_testing.tools.launch_process(launch_service, process, proc_info, proc_output) as tour:
            end = self.node.get_clock().now().nanoseconds + 60e9
            while not tour.terminated and self.node.get_clock().now().nanoseconds < end:
                rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertTrue(tour.terminated)
        print(tour.output)
        return tour.exit_code, tour.output

    def test_open_goals_pass(self, launch_service, proc_info, proc_output):
        code, output = self.tour(launch_service, proc_info, proc_output, [[1.5, 5.0], [2.5, 6.5], [1.5, 1.5]], 10.0)
        self.assertEqual(code, 0, output)
        self.assertIn('3 of 3 goals', output)

    def test_wall_fails(self, launch_service, proc_info, proc_output):
        code, output = self.tour(launch_service, proc_info, proc_output, [[4.7, 1.5]], 4.0)
        self.assertEqual(code, 1, output)
        self.assertIn('MISSED', output)
        self.assertRegex(output, r'MISSED.* 1\n')
