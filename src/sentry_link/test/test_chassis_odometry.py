"""chassis_odometry's topics: converted odometry and TF, only while the yaw is fresh."""

import math
import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage


def generate_test_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package="sentry_link", executable="chassis_odometry",
            parameters=[{"yaw_axis_in_chassis": [0.1, 0.0, 0.0], "imu_in_gimbal": [0.0, 0.0, 0.5]}]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestChassisOdometry(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("chassis_odometry_test_client")
        cls.outputs, cls.transforms = [], []
        cls.node.create_subscription(Odometry, "/chassis/odometry", cls.outputs.append, 20)
        cls.node.create_subscription(TFMessage, "/tf", lambda m: cls.transforms.extend(m.transforms), 20)
        cls.joint = cls.node.create_publisher(JointState, "/gimbal/joint_states", qos_profile_sensor_data)
        cls.lio = cls.node.create_publisher(Odometry, "/trilio/odometry", 20)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_until(self, predicate, timeout=5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            if predicate():
                return True
        return False

    def odometry(self, stamp):
        """The gimbal faces +y in odom and moves that way at 0.7 m/s. Its IMU is upside down (the
        default mounting): R_z(pi/2) R_x(pi)."""
        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = "odom"
        message.child_frame_id = "trilio_imu"
        message.pose.pose.position.x, message.pose.pose.position.y, message.pose.pose.position.z = 1.0, 2.0, 0.5
        q = message.pose.pose.orientation
        q.w, q.x, q.y, q.z = 0.0, math.sqrt(0.5), math.sqrt(0.5), 0.0
        message.twist.twist.linear.x = 0.7
        return message

    def test_converts_with_a_fresh_yaw_and_stays_silent_without(self):
        self.assertTrue(self.spin_until(
            lambda: self.lio.get_subscription_count() == 1 and self.joint.get_subscription_count() == 1))
        self.lio.publish(self.odometry(self.node.get_clock().now().to_msg()))
        self.spin_until(lambda: False, timeout=0.3)
        self.assertEqual(self.outputs, [])

        # The gimbal is turned 90 degrees left of the chassis, so the chassis faces +x and its centre
        # is 0.1 m behind the yaw axis along x.
        def converted():
            stamp = self.node.get_clock().now().to_msg()
            joint = JointState()
            joint.header.stamp = stamp
            joint.name, joint.position, joint.velocity = ["gimbal_yaw"], [math.pi / 2], [0.0]
            self.joint.publish(joint)
            rclpy.spin_once(self.node, timeout_sec=0.005)
            self.lio.publish(self.odometry(stamp))
            return self.outputs and self.transforms

        self.assertTrue(self.spin_until(converted), "no chassis odometry with a fresh yaw")
        out = self.outputs[-1]
        self.assertEqual((out.header.frame_id, out.child_frame_id), ("odom", "base_link"))
        p, q, v = out.pose.pose.position, out.pose.pose.orientation, out.twist.twist.linear
        for actual, expected in zip((p.x, p.y, p.z, abs(q.w), abs(q.z), v.x, v.y, v.z),
                                    (0.9, 2.0, 0.0, math.sqrt(0.5), math.sqrt(0.5), 0.7, 0.0, 0.0)):
            self.assertAlmostEqual(actual, expected, places=6)
        tf = self.transforms[-1]
        self.assertEqual((tf.header.frame_id, tf.child_frame_id), ("odom", "base_link"))
        self.assertAlmostEqual(tf.transform.translation.x, 0.9, places=6)

        # A lost TriLIO keeps publishing with a variance of 1e6. Its pose must not pass, fresh yaw or not.
        self.spin_until(lambda: False, timeout=0.3)
        count = len(self.outputs)

        def publish_pair(variance):
            stamp = self.node.get_clock().now().to_msg()
            joint = JointState()
            joint.header.stamp = stamp
            joint.name, joint.position, joint.velocity = ["gimbal_yaw"], [math.pi / 2], [0.0]
            self.joint.publish(joint)
            self.spin_until(lambda: False, timeout=0.005)
            message = self.odometry(stamp)
            message.pose.covariance[0] = variance
            self.lio.publish(message)

        for _ in range(20):
            publish_pair(1e6)
        self.spin_until(lambda: False, timeout=0.3)
        self.assertEqual(len(self.outputs), count, "a lost pose passed")
        self.assertTrue(self.spin_until(lambda: publish_pair(0.0) or len(self.outputs) > count),
                        "chassis odometry did not resume")

        # A stamp well past the last yaw sample is refused. Let replies to the retries land first.
        self.spin_until(lambda: False, timeout=0.3)
        count = len(self.outputs)
        late = self.node.get_clock().now() + rclpy.duration.Duration(seconds=1.0)
        self.lio.publish(self.odometry(late.to_msg()))
        self.spin_until(lambda: False, timeout=0.3)
        self.assertEqual(len(self.outputs), count)


@launch_testing.post_shutdown_test()
class TestChassisOdometryShutdown(unittest.TestCase):
    def test_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
