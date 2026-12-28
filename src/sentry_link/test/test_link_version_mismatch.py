"""sentry_link facing a board on another navigation protocol version only sends zero velocity."""

import os
import sys
import unittest

import launch_testing
from geometry_msgs.msg import TwistStamped

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from support import Client, describe, moving  # noqa: E402
from fake_board import FakeBoard  # noqa: E402


def generate_test_description():
    return describe(FakeBoard(telemetry=False, nav_version=2), allow_motion_output=True)


class TestLinkVersionMismatch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.client = Client()

    @classmethod
    def tearDownClass(cls):
        cls.client.close()

    def test_a_mismatched_board_only_gets_zero_velocity(self, board):
        self.assertTrue(self.client.ready())
        command = TwistStamped()
        command.twist.linear.x = 1.0
        for _ in range(20):
            self.client.cmd.publish(command)
            self.client.spin(0.05)
        self.assertEqual(self.client.statuses[-1].protocol_version, 2)
        self.assertGreaterEqual(len(board.commands), 20)
        self.assertEqual([c for c in board.commands if moving(c)], [])


@launch_testing.post_shutdown_test()
class TestLinkVersionMismatchShutdown(unittest.TestCase):
    def test_exits_cleanly(self, board, proc_info):
        board.close()
        launch_testing.asserts.assertExitCodes(proc_info)
