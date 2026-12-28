#!/usr/bin/env python3
"""A stand-in for the sentry's chassis board, over UDP on this machine.

It sends and accepts the packets that fleet-2027's robots/sentry/chassis-board exchanges over USB,
and drives an ideal chassis with them: velocity and turn rate follow the command at once, within the
board's limits. The remote is always in the navigation mode. Start sentry_link with
`fake_board_port` set to the same port.
"""

import argparse
import math
import select
import socket
import struct
import threading
import time

DEFAULT_PORT = 47100
SPEED_MAX_MPS = 1.5
WZ_MAX_RADPS = 4.7
SPIN_RADPS = 1.5 * math.pi  # rotation mode 1; twice this in battle without a command
COMMAND_TIMEOUT_US = 100_000
HOST_TIMEOUT_US = 200_000
# The board clock runs this far ahead of the PC's monotonic clock.
CLOCK_OFFSET_US = 5_000_000


def board_now_us() -> int:
    return time.monotonic_ns() // 1000 + CLOCK_OFFSET_US


def rotate(angle, x, y):
    c, s = math.cos(angle), math.sin(angle)
    return x * c - y * s, x * s + y * c


class FakeBoard:
    """Runs in its own thread until close(). With telemetry=False it only answers, so a test can
    send() the packets it wants to check."""

    def __init__(self, port=0, telemetry=True, nav_version=1, in_battle=False, gimbal_rate=0.0):
        self.telemetry = telemetry
        self.nav_version = nav_version
        self.in_battle = in_battle
        self.gimbal_rate = gimbal_rate  # rad/s in the world
        self.commands = []  # (arrival us, sequence, flags, mode, vx, vy, wz, reference us)
        # The chassis centre and heading in the world.
        self.x = self.y = self.chassis_yaw = 0.0
        self.velocity = (0.0, 0.0)  # world
        self.wz = 0.0
        self.peer = None
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", port))
        self.port = self.sock.getsockname()[1]
        self.started_us = board_now_us()
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def close(self):
        self.running = False
        self.thread.join()
        self.sock.close()

    def send(self, packet: bytes):
        if self.peer is not None:
            try:
                self.sock.sendto(packet, self.peer)
            except OSError:
                pass  # the node has gone

    def gimbal_yaw(self, time_us):
        """In the world, and so in the IMU's reference."""
        return self.gimbal_rate * (time_us - self.started_us) * 1e-6

    def _run(self):
        self.last_host_us = 0
        next_us, tick = board_now_us(), 0
        while self.running:
            if select.select([self.sock], [], [], max((next_us - board_now_us()) * 1e-6, 0.0))[0]:
                try:
                    packet, peer = self.sock.recvfrom(64)
                    self._receive(packet, peer, board_now_us())
                except ConnectionError:
                    pass  # the node has gone
            # 1 kHz on average, whatever the scheduler does.
            now_us = board_now_us()
            while next_us <= now_us:
                self._drive(next_us, 1e-3)
                tick += 1
                if self.telemetry and next_us - self.last_host_us <= HOST_TIMEOUT_US:
                    self._send_telemetry(next_us, tick)
                next_us += 1000

    def _receive(self, packet, peer, now_us):
        if len(packet) == 2 and packet[0] == 0x80:
            self.peer, self.last_host_us = peer, now_us
            self.send(struct.pack("<BBQQ", 0x01, packet[1], now_us, board_now_us()))
        elif len(packet) == 25 and packet[0] == 0xA0:
            self.peer, self.last_host_us = peer, now_us
            self.commands.append((now_us, *struct.unpack("<HBBfffQ", packet[1:])))
            self._send_ack(now_us)

    def _fresh_command(self, now_us):
        last = self.commands[-1] if self.commands else None
        return last if last and now_us - last[0] < COMMAND_TIMEOUT_US else None

    def _drive(self, now_us, dt):
        command = self._fresh_command(now_us)
        if command is None:
            self.velocity, self.wz = (0.0, 0.0), -2 * SPIN_RADPS if self.in_battle else 0.0
        else:
            arrival_us, _, flags, mode, vx, vy, wz, reference_us = command
            if not flags & 1:
                vx = vy = wz = 0.0
            scale = min(1.0, SPEED_MAX_MPS / max(math.hypot(vx, vy), 1e-9))
            # base_link's heading at the reference time fixes the direction in the world.
            heading = self.gimbal_yaw(reference_us if flags & 2 else arrival_us)
            self.velocity = rotate(heading, vx * scale, vy * scale)
            error = math.remainder(self.gimbal_yaw(now_us) - self.chassis_yaw, math.tau)
            self.wz = {
                0: max(-WZ_MAX_RADPS, min(WZ_MAX_RADPS, wz)),
                1: -SPIN_RADPS,
                2: max(-WZ_MAX_RADPS, min(WZ_MAX_RADPS, 10.0 * error)),
            }.get(mode, 0.0)
        self.x += self.velocity[0] * dt
        self.y += self.velocity[1] * dt
        self.chassis_yaw += self.wz * dt

    def _send_ack(self, now_us):
        last = self.commands[-1] if self.commands else (0,) * 8
        result = 0 if self._fresh_command(now_us) else 5  # executing, or command expired
        self.send(struct.pack("<BQHBBBHBB", 0x20, now_us, last[1], result, 1, self.nav_version, 0, last[3], 0))

    def _send_telemetry(self, now_us, tick):
        yaw = self.gimbal_yaw(now_us)
        self.send(struct.pack("<BQ10f", 0x10, now_us, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2),
                              0, 0, self.gimbal_rate, 0, 0, 9.81))
        self.send(struct.pack("<BQ6fB", 0x11, now_us, math.remainder(yaw - self.chassis_yaw, math.tau), 0,
                              self.gimbal_rate - self.wz, 0, 0, 0, 0))
        if tick % 10 == 0:
            self.send(struct.pack("<BHBB", 0x12, 0, 0, 0))  # Robot, which navigation ignores
        if tick % 50 == 0:
            self._send_ack(now_us)
        if tick % 5 == 0:
            self.send(struct.pack("<BQfffB", 0x21, now_us, *rotate(-self.chassis_yaw, *self.velocity), self.wz, 1))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--in-battle", action="store_true", help="spin when commands stop, as in a match")
    parser.add_argument("--gimbal-rate", type=float, default=0.0, help="turn the gimbal, rad/s")
    args, _ = parser.parse_known_args()  # a launch file adds --ros-args
    board = FakeBoard(args.port, in_battle=args.in_battle, gimbal_rate=args.gimbal_rate)
    print(f"fake board on UDP port {board.port}", flush=True)
    try:
        while True:
            time.sleep(1.0)
            print(f"{len(board.commands)} commands, x {board.x:.2f} y {board.y:.2f} m, "
                  f"chassis yaw {board.chassis_yaw:.2f} rad, last {board.commands[-1][1:] if board.commands else None}",
                  flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        board.close()


if __name__ == "__main__":
    main()
