"""sentry_link driving the fake chassis in battle, under a gimbal that keeps turning."""

import math
import os
import sys
import unittest

import launch_testing
from geometry_msgs.msg import TwistStamped
from rclpy.duration import Duration

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from support import Client, describe  # noqa: E402
from fake_board import FakeBoard, board_now_us  # noqa: E402

GIMBAL_RATE = 3.0
POSE_AGE_S = 0.06


def generate_test_description():
    return describe(FakeBoard(in_battle=True, gimbal_rate=GIMBAL_RATE), allow_motion_output=True)


class TestLinkDrive(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.client = Client()

    @classmethod
    def tearDownClass(cls):
        cls.client.close()

    def test_keeps_its_world_direction_then_stands_still(self, board):
        c = self.client
        self.assertTrue(c.ready())
        c.spin(0.2)
        x, y, yaw = board.x, board.y, board.chassis_yaw
        for _ in range(100):
            # 1 m/s along the world's x, in base_link as it was at a pose 60 ms old. Without the
            # reference time the drive would be 0.18 rad off.
            heading = board.gimbal_yaw(board_now_us() - POSE_AGE_S * 1e6)
            command = TwistStamped()
            command.header.stamp = (c.node.get_clock().now() - Duration(seconds=POSE_AGE_S)).to_msg()
            command.twist.linear.x, command.twist.linear.y = math.cos(heading), -math.sin(heading)
            c.cmd.publish(command)
            c.spin(0.02)
        self.assertGreater(board.x - x, 1.0)
        self.assertLess(abs(board.y - y) / (board.x - x), 0.03)

        # /cmd_vel has stopped. The chassis stands still, and never falls into the battle spin.
        c.spin(0.4)
        x, y = board.x, board.y
        c.spin(0.5)
        self.assertEqual((board.x, board.y, board.chassis_yaw), (x, y, yaw))


@launch_testing.post_shutdown_test()
class TestLinkDriveShutdown(unittest.TestCase):
    def test_exits_cleanly(self, board, proc_info):
        board.close()
        launch_testing.asserts.assertExitCodes(proc_info)
