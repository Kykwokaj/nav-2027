"""Send a list of goals and judge the drive to each. Exits non-zero when one fails."""
import argparse
import math
import sys
import time

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, Float32
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

MOVING, STILL = 0.5, 0.05      # m/s
STOP_TIME = 1.5     # s allowed from losing an input to standing still
SETTLE = 0.5        # s between /nav/arrived and measuring the error, so an overshoot counts


class GoalTour(Node):
    def __init__(self):
        super().__init__('goal_tour')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.goal = self.create_publisher(PoseStamped, '/goal_pose', 1)
        self.create_subscription(Bool, '/nav/arrived', self.on_arrived, latched)
        self.create_subscription(Bool, '/sim/collision', self.on_collision, latched)
        self.create_subscription(Float32, '/sim/clearance', self.on_clearance, 10)
        self.create_subscription(Float32, '/sim/speed', self.on_speed, 10)
        self.sim = AsyncParameterClient(self, 'sim_robot')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.contact, self.speed = False, 0.0
        self.reset()

    def reset(self):
        self.arrived = self.left = False
        # A contact that goes on into this goal counts against it too.
        self.collisions, self.clearance = int(self.contact), math.inf

    def on_arrived(self, message):
        self.arrived = message.data
        self.left |= not message.data

    def on_collision(self, message):
        self.collisions += message.data and not self.contact
        self.contact = message.data

    def on_clearance(self, message):
        self.clearance = min(self.clearance, message.data)

    def on_speed(self, message):
        self.speed = message.data

    def spin(self, seconds, until=lambda: False):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not until():
            rclpy.spin_once(self, timeout_sec=0.05)
        return until()

    def distance(self, goal):
        """From base_link to the goal, or inf without a pose."""
        try:
            t = self.buffer.lookup_transform('map', 'base_link', Time()).transform.translation
        except TransformException:
            return math.inf
        return math.hypot(goal[0] - t.x, goal[1] - t.y)

    def send(self, goal):
        self.reset()
        message = PoseStamped()
        message.header.stamp, message.header.frame_id = self.get_clock().now().to_msg(), 'map'
        message.pose.position.x, message.pose.position.y = map(float, goal)
        message.pose.orientation.w = 1.0
        self.goal.publish(message)

    def drive(self, goal, timeout, tolerance):
        """Return whether the goal was reached, the seconds taken and the final distance to it."""
        self.send(goal)
        begin = time.monotonic()
        # A true left over from the last goal counts only if the robot is at this one already.
        arrived = self.spin(timeout, lambda: self.arrived and (self.left or self.distance(goal) <= tolerance))
        seconds = time.monotonic() - begin
        self.spin(SETTLE)
        error = self.distance(goal)
        return arrived and error <= tolerance, seconds, error

    def set_output(self, name, on):
        """Turn one of the simulated robot's outputs on or off."""
        future = self.sim.set_parameters([Parameter(name, value=on)])
        return self.spin(3.0, future.done) and future.result().results[0].successful

    def cut(self, goal, name):
        """Stop an input of the planner on the way to a goal. Return whether the robot stopped, and what happened."""
        self.send(goal)
        if not self.spin(5.0, lambda: self.speed > MOVING):
            return False, 'the robot did not set off'
        try:
            if not self.set_output(name, False):
                return False, f'/sim_robot did not accept {name}'
            begin = time.monotonic()
            stopped = self.spin(STOP_TIME, lambda: self.speed < STILL)
            seconds = time.monotonic() - begin
            # Standing still once is not enough: it must not creep on.
            stopped = stopped and not self.spin(1.0, lambda: self.speed > STILL)
        finally:
            self.set_output(name, True)
        return stopped, f'stopped after {seconds:.1f} s' if stopped else f'still at {self.speed:.2f} m/s'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('tour', help='YAML with goals, timeout and tolerance')
    parser.add_argument('--timeout', type=float, help='s per goal, instead of the file\'s')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    with open(args.tour) as stream:
        tour = yaml.safe_load(stream)
    timeout, tolerance = args.timeout or tour['timeout'], tour['tolerance']

    rclpy.init()
    node = GoalTour()
    try:
        if not node.spin(15.0, lambda: node.goal.get_subscription_count() and node.distance((0, 0)) < math.inf):
            print('FAIL: no planner on /goal_pose, or no transform from map to base_link')
            return 1
        failed = 0
        print(f'{"goal":>14}  {"result":<7} {"time":>6} {"error":>7} {"closest":>8} {"collisions":>10}')
        for goal in tour['goals']:
            reached, seconds, error = node.drive(goal, timeout, tolerance)
            failed += not reached or node.collisions > 0
            closest = f'{node.clearance:.2f} m' if math.isfinite(node.clearance) else '-'   # simulation only
            print(f'{goal[0]:>6.2f}, {goal[1]:>6.2f}  {"reached" if reached else "MISSED":<7} {seconds:>4.1f} s '
                  f'{error:>5.2f} m {closest:>8} {node.collisions:>10}', flush=True)
        total = len(tour['goals'])
        print(f'{total - failed} of {total} goals reached without a collision')
        # Then lose each input on the way to a goal. The robot must stop, and go on when it returns.
        for name, goal in zip(tour.get('cut', ()), tour['goals']):
            stopped, what = node.cut(goal, name)
            arrived = node.spin(timeout, lambda: node.arrived)
            node.spin(SETTLE)
            reached = arrived and node.distance(goal) <= tolerance
            passed = stopped and reached and not node.collisions
            failed += not passed
            print(f'without {name[len("send_"):]}: {what}, then {"reached" if reached else "MISSED"} the goal, '
                  f'{node.collisions} collisions', flush=True)
        print('FAIL' if failed else 'PASS')
        return 1 if failed else 0
    except KeyboardInterrupt:
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
