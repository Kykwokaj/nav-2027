"""sentry_link with motion output, against a fake board that only answers."""

import os
import struct
import sys
import unittest

import launch_testing
from geometry_msgs.msg import TwistStamped
from rclpy.duration import Duration
from sentry_link_msgs.msg import LinkStatus

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from support import Client, describe, moving  # noqa: E402
from fake_board import FakeBoard, board_now_us  # noqa: E402


def generate_test_description():
    # Mode 1, so that a stop also has to cancel the spin.
    return describe(FakeBoard(telemetry=False), allow_motion_output=True, rotation_mode=1)


class TestLinkUdp(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.client = Client()

    @classmethod
    def tearDownClass(cls):
        cls.client.close()

    def test_board_messages_reach_ros(self, board):
        c = self.client
        self.assertTrue(c.ready(), "clock sync never became fresh")

        board.send(struct.pack("<BQ10f", 0x10, board_now_us() - 2000, 0.5, -0.5, 0.25, 0.75, 1, 2, 3, 4, 5, 6))
        self.assertTrue(c.spin_until(lambda: c.imus), "no Imu")
        imu = c.imus[-1]
        q, w, a = imu.orientation, imu.angular_velocity, imu.linear_acceleration
        self.assertEqual((q.w, q.x, q.y, q.z), (0.5, -0.5, 0.25, 0.75))
        self.assertEqual((w.x, w.y, w.z, a.x, a.y, a.z), (1, 2, 3, 4, 5, 6))
        self.assertGreater(c.age_s(imu.header.stamp), 0.0015)
        self.assertLess(c.age_s(imu.header.stamp), 0.5)

        board.send(struct.pack("<BQ6fB", 0x11, board_now_us() - 2000, 0.75, -0.1, 1.5, 0, 0, 0, 1))
        self.assertTrue(c.spin_until(lambda: c.joints), "no JointState")
        joint = c.joints[-1]
        self.assertEqual((list(joint.name), list(joint.position), list(joint.velocity)), (["gimbal_yaw"], [0.75], [1.5]))
        self.assertGreater(c.age_s(joint.header.stamp), 0.0015)

        # Only a wheel velocity flagged valid is published.
        board.send(struct.pack("<BQfffB", 0x21, board_now_us() - 1000, 9, 9, 9, 0))
        board.send(struct.pack("<BQfffB", 0x21, board_now_us() - 1000, 0.5, -0.25, 0.125, 1))
        self.assertTrue(c.spin_until(lambda: c.wheels), "no wheel velocity")
        twist = c.wheels[0].twist
        self.assertEqual((twist.linear.x, twist.linear.y, twist.angular.z), (0.5, -0.25, 0.125))

        # The board's own ack for a refused command.
        def refused():
            board.send(struct.pack("<BQHBBBHBB", 0x20, board_now_us(), 60000, 1, 3, 1, 0, 2, 0))
            return any(s.last_sequence == 60000 for s in c.statuses)

        self.assertTrue(c.spin_until(refused), "NavAck not published")
        status = [s for s in c.statuses if s.last_sequence == 60000][-1]
        self.assertTrue(status.connected)
        self.assertEqual(status.result, LinkStatus.RESULT_NO_CHASSIS_CONTROL)
        self.assertEqual(status.chassis_owner, LinkStatus.OWNER_REMOTE)
        self.assertEqual(status.rotation_mode, LinkStatus.ROTATION_FOLLOW_GIMBAL)

    def publish_until(self, board, message, predicate, pose_age_s=None):
        """Repeats `message`, stamped `pose_age_s` ago, until the board gets a command that matches."""
        def step():
            if pose_age_s is not None:
                now = self.client.node.get_clock().now()
                message.header.stamp = (now - Duration(seconds=pose_age_s)).to_msg()
            self.client.cmd.publish(message)
            return any(predicate(c) for c in board.commands)

        self.assertTrue(self.client.spin_until(step), "/cmd_vel never reached the board as expected")
        return [c for c in board.commands if predicate(c)][-1]

    def test_cmd_vel_becomes_velocity_then_zero(self, board):
        self.assertTrue(self.client.ready())
        command = TwistStamped()
        command.twist.linear.x, command.twist.linear.y, command.twist.angular.z = 1.25, -0.5, 0.75
        # Without a stamp there is no pose time, so the reference time is not valid.
        _, _, flags, mode, _, vy, wz, _ = self.publish_until(board, command, lambda c: c[4] == 1.25)
        self.assertEqual((flags, mode, vy, wz), (0b01, 1, -0.5, 0.75))

        # A pose 30 ms old becomes a reference time at least 30 ms before the frame arrived.
        command.twist.linear.x = 0.5
        sent = self.publish_until(board, command, lambda c: c[4] == 0.5 and c[2] == 0b11, pose_age_s=0.03)
        self.assertGreater(sent[0] - sent[7], 28_000)
        self.assertLess(sent[0] - sent[7], 80_000)

        # NaN is not a velocity to follow, and the board would drop the frame.
        command.twist.linear.x = float("nan")
        until_us = board_now_us() + 100_000
        self.publish_until(board, command, lambda c: c[0] > until_us)
        self.assertFalse(moving(board.commands[-1]))

        # Once /cmd_vel stops, zero velocity without the spin goes on at 50 Hz. The board spins the
        # chassis in battle if frames are ever 100 ms apart.
        command.twist.linear.x = 0.5
        self.publish_until(board, command, lambda c: c[4] == 0.5)
        self.client.spin(0.4)
        start = len(board.commands)
        self.client.spin(1.0)
        stale = board.commands[start:]
        self.assertGreaterEqual(len(stale), 40)
        self.assertEqual([c for c in stale if moving(c) or c[3] != 0], [])
        self.assertTrue(all(b[1] == a[1] + 1 for a, b in zip(stale, stale[1:])))
        self.assertLess(max(b[0] - a[0] for a, b in zip(stale, stale[1:])), 100_000)


@launch_testing.post_shutdown_test()
class TestLinkUdpShutdown(unittest.TestCase):
    def test_exits_cleanly_with_a_stop(self, board, proc_info):
        board.close()
        launch_testing.asserts.assertExitCodes(proc_info)
        self.assertFalse(moving(board.commands[-1]))
