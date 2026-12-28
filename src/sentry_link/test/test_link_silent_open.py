"""sentry_link reopens a link that never delivers a packet, and recovers once the board talks."""

import os
import sys
import unittest

import launch_testing

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from support import Client, describe  # noqa: E402
from fake_board import FakeBoard  # noqa: E402


class MuteBoard(FakeBoard):
    """Accepts packets and stays silent until `mute` is cleared, as with fleet-2027 issue 146."""

    def __init__(self):
        self.mute = True
        self.peers = set()  # every reopen binds a new source port
        super().__init__()

    def send(self, packet):
        self.peers.add(self.peer)
        if not self.mute:
            super().send(packet)


def generate_test_description():
    return describe(MuteBoard())


class TestLinkSilentOpen(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.client = Client()

    @classmethod
    def tearDownClass(cls):
        cls.client.close()

    def test_reopens_until_the_board_talks(self, board):
        c = self.client
        self.assertTrue(c.spin_until(lambda: len(board.peers) >= 3, timeout=10.0), "a silent link was never reopened")
        self.assertFalse(any(s.connected for s in c.statuses))
        board.mute = False
        self.assertTrue(c.spin_until(lambda: c.joints and c.statuses[-1].connected), "the link did not recover")


@launch_testing.post_shutdown_test()
class TestLinkSilentOpenShutdown(unittest.TestCase):
    def test_exits_cleanly(self, board, proc_info):
        board.close()
        launch_testing.asserts.assertExitCodes(proc_info)
