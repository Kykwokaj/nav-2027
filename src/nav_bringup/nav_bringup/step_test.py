"""Drive out and back at set speeds and measure how the chassis starts and brakes.

THE ROBOT DRIVES WITHOUT LOOKING. It needs free floor: 3.5 m ahead of the barrel, or to its left with
--sideways. Start the stack with planner:=false, and with motion:=true on the robot.
"""
import argparse
import math
import sys
import time

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.time import Time

RATE = 20           # Hz, as the planner
STILL = 0.05        # m/s


def first(times, reached):
    """The time from which `reached` first holds for three samples, or nan."""
    three = reached[:-2] & reached[1:-1] & reached[2:]
    return times[np.argmax(three)] if three.any() else math.nan


def measure(times, speeds, places, stop, wanted):
    """Judge one run. Times start at the first command, and `stop` is when the zero command went out."""
    go = times < stop
    steady = np.median(speeds[(times > stop - 0.3) & go])
    result = {'steady': steady}
    for part in (10, 50, 90):
        result[f't{part}'] = first(times[go], speeds[go] >= steady * part / 100)
    after = times >= stop
    result['stop_time'] = first(times[after], speeds[after] < STILL) - stop
    start = np.interp(stop, times, places)
    result['stop_distance'] = abs(places[-1] - start)
    # What the planner has to assume: `latency` at full speed, then an even braking_deceleration.
    begins = first(times[after], speeds[after] < 0.9 * steady) - stop
    fall = after & (speeds < 0.9 * steady) & (speeds > 0.2 * steady) & (times < stop + result['stop_time'])
    slope = -np.polyfit(times[fall], speeds[fall], 1)[0] if fall.sum() >= 5 else math.nan
    result['brake_delay'], result['deceleration'] = begins, slope
    result['gain'] = steady / wanted
    return result


class StepTest:
    def __init__(self, node, sideways):
        self.node, self.sideways, self.samples = node, sideways, []
        self.commands = node.create_publisher(TwistStamped, '/cmd_vel', 1)
        node.create_subscription(Odometry, '/chassis/odometry', self.on_odometry, 50)
        self.stamp = None

    def on_odometry(self, message):
        self.stamp = message.header.stamp
        p, v = message.pose.pose.position, message.twist.twist.linear
        self.samples.append((Time.from_msg(self.stamp).nanoseconds * 1e-9, p.x, p.y, v.y if self.sideways else v.x))

    def send(self, speed, seconds):
        """Hold a command. Return the time of its first message."""
        begin = self.node.get_clock().now().nanoseconds * 1e-9
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            message = TwistStamped()
            message.header.stamp, message.header.frame_id = self.stamp, 'base_link'
            axis = 'y' if self.sideways else 'x'
            setattr(message.twist.linear, axis, float(speed))
            self.commands.publish(message)
            next_time = time.monotonic() + 1 / RATE
            while time.monotonic() < next_time:
                rclpy.spin_once(self.node, timeout_sec=max(0, next_time - time.monotonic()))
        return begin

    def run(self, speed, seconds):
        self.samples.clear()
        self.send(0.0, 0.3)
        begin = self.send(speed, seconds)
        stop = self.send(0.0, 2.0)
        t, x, y, v = np.array(self.samples).T
        return measure(t - begin, v * math.copysign(1, speed), np.hypot(x - x[0], y - y[0]), stop - begin, abs(speed))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--speeds', type=float, nargs='+', default=[0.5, 1.0, 1.5], help='m/s')
    parser.add_argument('--distance', type=float, default=2.0, help='m, about how far before it brakes')
    parser.add_argument('--sideways', action='store_true', help='to the left of the barrel, not ahead')
    parser.add_argument('--yes', action='store_true', help='do not wait for Enter. For the simulator')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if not all(0 < speed <= 1.5 for speed in args.speeds) or not 0 < args.distance <= 4:
        parser.error('speeds go up to 1.5 m/s and the distance up to 4 m')

    rclpy.init()
    node = rclpy.create_node('step_test')
    test = StepTest(node, args.sideways)
    end = time.monotonic() + 20
    while test.stamp is None and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    try:
        if test.stamp is None:
            print('FAIL: nothing on /chassis/odometry')
            return 1
        if node.count_publishers('/cmd_vel') > 1:
            print('FAIL: something else publishes /cmd_vel. Start the stack with planner:=false')
            return 1
        lines = []
        for speed in args.speeds:
            if not args.yes:
                input(f'\n{speed} m/s, {args.distance} m {"to the left" if args.sideways else "ahead"} and back. '
                      'Is the floor free, and a hand on the remote? Enter drives, Ctrl-C ends: ')
                test.send(0.0, 0.5)     # read what arrived while waiting
            for sign in (1, -1):
                r = test.run(sign * speed, args.distance / speed + 0.3)
                lines.append(f'{sign * speed:>5.1f}  {r["steady"]:>6.2f} {r["gain"]:>5.2f}  {r["t10"]:>5.2f} {r["t50"]:>5.2f} '
                             f'{r["t90"]:>5.2f}  {r["brake_delay"]:>6.2f} {r["deceleration"]:>8.1f} {r["stop_time"]:>6.2f} '
                             f'{r["stop_distance"]:>6.2f}')
                print(lines[-1], flush=True)
        print('\n          reached       s to part of speed          braking\n'
              '  m/s     m/s  gain    10%   50%   90%   delay s   m/s^2      s      m')
        print('\n'.join(lines))
        return 0
    except KeyboardInterrupt:
        return 1
    finally:
        if test.stamp is not None and rclpy.ok():
            test.send(0.0, 0.3)
        node.destroy_node()
        rclpy.try_shutdown()
