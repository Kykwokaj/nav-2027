"""Exit once the LiDAR has streamed without a gap for 5 s. TriLIO starts after that.

The Livox driver reconfigures the LiDAR when it starts, and the stream stops: always for 1.4 s, and
once for 4.4 s more, 3.5 s later. TriLIO does not recover from a gap that long.
"""
import sys

import rclpy
from livox_ros_driver2.msg import CustomMsg
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

STEADY = 5.0    # s
LONGEST_GAP = 0.1   # s


class Stream:
    """Whether stamps have come without a gap for STEADY seconds."""

    def __init__(self):
        self.start = self.last = None

    def add(self, stamp):
        if self.last is None or not 0 <= stamp - self.last <= LONGEST_GAP:
            self.start = stamp
        self.last = stamp

    def steady(self):
        return self.last is not None and self.last - self.start >= STEADY


def main():
    rclpy.init()
    node = rclpy.create_node('wait_for_lidar')
    streams = []
    for kind, topic in ((CustomMsg, '/livox/lidar'), (Imu, '/livox/imu')):
        stream = Stream()
        streams.append(stream)
        node.create_subscription(kind, topic, lambda m, s=stream: s.add(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9),
                                 qos_profile_sensor_data)
    node.create_timer(10.0, lambda: node.get_logger().warn('still waiting for a steady LiDAR: check its power and cable'))
    try:
        while not all(s.steady() for s in streams):
            rclpy.spin_once(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        sys.exit(1)
    node.get_logger().info('the LiDAR is steady')


if __name__ == '__main__':
    main()
