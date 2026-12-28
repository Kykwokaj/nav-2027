"""The node with a synthetic map, odometry and cloud. The robot moves as /cmd_vel tells it."""
import math
import os
import time
import unittest

from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from launch import LaunchDescription
from launch_ros.actions import Node as LaunchNode
import launch_testing.actions
import launch_testing.asserts
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool
from tf2_ros import StaticTransformBroadcaster

RESOLUTION = 0.05
WIDTH, HEIGHT = 10.0, 6.0
WALL = 5.0                      # x of a wall across the map, with a gap above GAP
GAP = 4.0
ODOM_IN_MAP = (2.0, 2.0, 1.2)   # x, y, yaw, so a mixed-up frame shows
GROUND = -0.5                   # the floor in odom, which starts at the LiDAR
TURN_RATE = 1.0                 # rad/s of base_link, as when the gimbal turns


def rotate(yaw, x, y):
    c, s = math.cos(yaw), math.sin(yaw)
    return c * x - s * y, s * x + c * y


def generate_test_description():
    return LaunchDescription([
        LaunchNode(package='nav_planner', executable='nav_planner', output='screen',
                   parameters=[os.environ['NAV_PLANNER_CONFIG']]),
        launch_testing.actions.ReadyToTest(),
    ])


class World:
    """Everything around the planner. Positions are in the map frame."""

    def __init__(self):
        self.node = rclpy.create_node('test_world')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map = self.node.create_publisher(OccupancyGrid, '/map', latched)
        self.goal = self.node.create_publisher(PoseStamped, '/goal_pose', 1)
        self.odometry = self.node.create_publisher(Odometry, '/chassis/odometry', 10)
        self.cloud = self.node.create_publisher(PointCloud2, '/trilio/cloud_registered', 5)
        self.node.create_subscription(TwistStamped, '/cmd_vel', self.on_command, 10)
        self.node.create_subscription(Bool, '/nav/arrived', self.on_arrived, latched)
        self.tf = StaticTransformBroadcaster(self.node)

        self.x, self.y, self.yaw = 2.0, 2.0, 0.0
        self.velocity = (0.0, 0.0)
        self.commands = []          # receive time, message, velocity in the map frame
        self.arrived = None
        self.poses = {}             # stamp: yaw in the map frame
        self.send_cloud = self.send_odometry = True
        self.drive = False          # follow /cmd_vel
        self.period, self.ticks = 0.02, 0
        self.node.create_timer(self.period, self.tick)
        self.publish_map()

    def publish_map(self):
        grid = np.zeros((round(HEIGHT / RESOLUTION), round(WIDTH / RESOLUTION)), np.int8)
        grid[[0, -1], :] = grid[:, [0, -1]] = 100
        wall = round(WALL / RESOLUTION)
        grid[:round(GAP / RESOLUTION), wall:wall + 3] = 100
        message = OccupancyGrid()
        message.header.frame_id = 'map'
        message.info.resolution = RESOLUTION
        message.info.height, message.info.width = grid.shape
        message.info.origin.orientation.w = 1.0
        message.data = grid.flatten().tolist()
        self.map.publish(message)

        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = 'map', 'odom'
        t, q = transform.transform.translation, transform.transform.rotation
        t.x, t.y = ODOM_IN_MAP[:2]
        q.z, q.w = math.sin(ODOM_IN_MAP[2] / 2), math.cos(ODOM_IN_MAP[2] / 2)
        self.tf.sendTransform(transform)

    def in_odom(self, x, y):
        return rotate(-ODOM_IN_MAP[2], x - ODOM_IN_MAP[0], y - ODOM_IN_MAP[1])

    def tick(self):
        self.x += self.velocity[0] * self.period
        self.y += self.velocity[1] * self.period
        self.yaw += TURN_RATE * self.period
        stamp = self.node.get_clock().now().to_msg()
        x, y = self.in_odom(self.x, self.y)
        if self.send_odometry:
            self.poses[(stamp.sec, stamp.nanosec)] = self.yaw
            message = Odometry()
            message.header.stamp, message.header.frame_id, message.child_frame_id = stamp, 'odom', 'base_link'
            position, q = message.pose.pose.position, message.pose.pose.orientation
            position.x, position.y, position.z = x, y, GROUND
            yaw = self.yaw - ODOM_IN_MAP[2]
            q.z, q.w = math.sin(yaw / 2), math.cos(yaw / 2)
            linear = message.twist.twist.linear
            linear.x, linear.y = rotate(-self.yaw, *self.velocity)
            self.odometry.publish(message)
        self.ticks += 1
        if self.send_cloud and self.ticks % 2 == 0:
            self.publish_cloud(stamp, x, y)

    def publish_cloud(self, stamp, x, y):
        """The floor only, so a wrong height filter puts obstacles everywhere."""
        side = np.arange(-4, 4, 0.1)
        points = np.zeros((len(side) ** 2, 3), np.float32)
        points[:, 0], points[:, 1] = (axis.ravel() for axis in np.meshgrid(side + x, side + y))
        points[:, 2] = GROUND + 0.02
        cloud = PointCloud2(height=1, width=len(points), point_step=12, row_step=points.nbytes, is_dense=True)
        cloud.fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                        for i, name in enumerate('xyz')]
        cloud.header.stamp, cloud.header.frame_id = stamp, 'odom'
        cloud.data = points.tobytes()
        self.cloud.publish(cloud)

    def on_command(self, message):
        linear, stamp = message.twist.linear, message.header.stamp
        yaw = self.poses.get((stamp.sec, stamp.nanosec))    # the pose the planner turned it with
        velocity = rotate(yaw, linear.x, linear.y) if yaw is not None else None
        self.commands.append((time.monotonic(), message, velocity))
        self.velocity = velocity if self.drive and velocity else (0.0, 0.0)

    def on_arrived(self, message):
        self.arrived = message.data

    def send_goal(self, x, y):
        message = PoseStamped()
        message.header.frame_id = 'map'
        message.pose.position.x, message.pose.position.y, message.pose.orientation.w = x, y, 1.0
        self.goal.publish(message)

    def spin(self, seconds, until=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.executor.spin_once(timeout_sec=0.05)
            if until():
                return True
        return False

    def speed(self):
        linear = self.commands[-1][1].twist.linear
        return math.hypot(linear.x, linear.y)

    def moving(self):
        return self.spin(5, lambda: bool(self.commands) and self.speed() > 0.3)


class TestNode(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.world = World()
        self.assertTrue(self.world.spin(20, lambda: self.world.goal.get_subscription_count() > 0
                                        and self.world.map.get_subscription_count() > 0
                                        and bool(self.world.commands)), 'the planner did not start')
        self.world.spin(1.0)

    def tearDown(self):
        self.world.executor.remove_node(self.world.node)
        self.world.node.destroy_node()

    def assert_stops(self, within):
        world = self.world
        self.assertTrue(world.spin(within, lambda: world.speed() == 0.0), f'still moving after {within} s')
        world.commands.clear()
        world.spin(0.5)
        self.assertGreater(len(world.commands), 5)
        self.assertTrue(all(m.twist.linear.x == m.twist.linear.y == m.twist.angular.z == 0.0
                            for _, m, _ in world.commands))

    def test_1_drives_through_the_gap_and_arrives(self):
        world = self.world
        self.assertFalse(world.arrived)
        self.assertEqual(world.speed(), 0.0)        # no goal yet
        goal = (8.0, 2.0)
        world.drive = True
        world.send_goal(*goal)
        self.assertTrue(world.moving())
        self.assertGreater(world.commands[-1][2][1], 0.0, 'the gap is up and to the right')
        self.assertTrue(world.spin(20, lambda: bool(world.arrived)), f'stuck at {world.x:.2f}, {world.y:.2f}')
        self.assertLess(math.hypot(world.x - goal[0], world.y - goal[1]), 0.3)

        # Zero velocity goes on at the control rate. Last season's loop stopped sleeping here.
        world.spin(0.2)
        self.assert_stops(0.5)
        world.commands.clear()
        world.spin(2.0)
        self.assertAlmostEqual(len(world.commands) / 2.0, 20.0, delta=3.0)

    def forget_the_last_goal(self):
        """The planner still has the last test's goal. Send one that it is already at."""
        world = self.world
        world.send_goal(world.x, world.y)
        self.assertTrue(world.spin(2, lambda: bool(world.arrived) and world.speed() == 0.0))

    def test_2_heads_straight_for_a_goal_in_sight(self):
        world = self.world
        self.forget_the_last_goal()
        world.send_goal(2.0, 4.5)
        self.assertTrue(world.moving())
        world.commands.clear()
        world.spin(1.0)
        self.assertGreater(len(world.commands), 10)
        for _, message, velocity in world.commands:
            self.assertIsNotNone(velocity, 'the stamp is not that of an odometry message')
            # The path runs through cell centres: half a cell to the side over a 0.25 m lookahead is 0.1 rad.
            self.assertLess(abs(math.atan2(-velocity[0], velocity[1])), 0.15)
            self.assertEqual(message.header.frame_id, 'base_link')
            self.assertEqual(message.twist.angular.z, 0.0)

    def test_3_stops_when_the_cloud_goes_stale(self):
        world = self.world
        self.forget_the_last_goal()
        world.send_goal(2.0, 4.5)
        self.assertTrue(world.moving())
        world.send_cloud = False
        self.assert_stops(0.6)
        world.send_cloud = True
        self.assertTrue(world.moving(), 'did not go on')

    def test_4_stops_when_the_odometry_goes_stale(self):
        world = self.world
        self.forget_the_last_goal()
        world.send_goal(2.0, 4.5)
        self.assertTrue(world.moving())
        world.send_odometry = False
        self.assert_stops(0.6)
        world.send_odometry = True
        self.assertTrue(world.moving(), 'did not go on')

        # Nor does it claim to be at a goal while it cannot tell.
        self.forget_the_last_goal()
        world.send_odometry = False
        self.assertTrue(world.spin(1, lambda: world.arrived is False))
        world.send_odometry = True
        self.assertTrue(world.spin(1, lambda: bool(world.arrived)))

    def set_parameter(self, name, value):
        client = AsyncParameterClient(self.world.node, 'nav_planner')
        self.assertTrue(client.wait_for_services(5))
        future = client.set_parameters([Parameter(name, value=value)])
        self.assertTrue(self.world.spin(3, future.done))
        return future.result().results[0]

    def test_4b_parameters_apply_while_driving(self):
        world = self.world
        self.forget_the_last_goal()
        world.send_goal(2.0, 4.5)
        self.assertTrue(world.moving())
        self.assertTrue(self.set_parameter('max_speed', 0.2).successful)
        self.assertTrue(world.spin(1, lambda: world.speed() < 0.21))
        for name, value in (('max_speed', -1.0), ('rog_map.lidar_height', 0.4)):
            result = self.set_parameter(name, value)
            self.assertFalse(result.successful)
            self.assertTrue(result.reason)
        self.assertTrue(self.set_parameter('max_speed', 1.5).successful)
        self.assertTrue(world.moving())

    def test_5_stops_for_a_goal_in_a_wall(self):
        world = self.world
        self.forget_the_last_goal()
        world.send_goal(2.0, 4.5)
        self.assertTrue(world.moving())
        world.send_goal(5.05, 2.0)
        self.assert_stops(0.5)

    def test_6_logs_why_it_stopped(self, proc_output):
        for text in ('cloud_registered is missing, empty or old', '/chassis/odometry is missing or old',
                     'the goal is outside the map or too close to an obstacle'):
            proc_output.assertWaitFor(text, timeout=1)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
