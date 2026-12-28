"""sentry_link by default, against a fake board in battle that sends everything: it reports all of
it at rate and never sends a velocity."""

import os
import sys
import unittest

import launch_testing
from geometry_msgs.msg import TwistStamped

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from support import Client, describe  # noqa: E402
from fake_board import FakeBoard  # noqa: E402


def generate_test_description():
    return describe(FakeBoard(in_battle=True, gimbal_rate=1.0))


class TestLinkReceiveOnly(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.client = Client()

    @classmethod
    def tearDownClass(cls):
        cls.client.close()

    def test_reports_the_board_but_sends_no_velocity(self, board):
        c = self.client
        self.assertTrue(c.ready())
        command = TwistStamped()
        command.twist.linear.x = 1.0
        for topic in (c.imus, c.joints, c.wheels):
            topic.clear()
        for _ in range(20):
            c.cmd.publish(command)
            c.spin(0.1)
        rates = [len(topic) / 2.0 for topic in (c.imus, c.joints, c.wheels)]
        self.assertGreater(rates[0], 800)
        self.assertGreater(rates[1], 150)
        self.assertGreater(rates[2], 150)
        stamps = [m.header.stamp.sec * 10**9 + m.header.stamp.nanosec for m in c.imus]
        self.assertTrue(all(b > a for a, b in zip(stamps, stamps[1:])), "IMU stamps do not increase")
        # The gimbal turns left on a chassis that spins right.
        self.assertAlmostEqual(c.joints[-1].velocity[0], 1.0 + 9.42, places=1)
        self.assertEqual(board.commands, [])


@launch_testing.post_shutdown_test()
class TestLinkReceiveOnlyShutdown(unittest.TestCase):
    def test_sends_no_stop_either(self, board, proc_info):
        board.close()
        launch_testing.asserts.assertExitCodes(proc_info)
        self.assertEqual(board.commands, [])
