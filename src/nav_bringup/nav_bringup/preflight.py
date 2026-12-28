"""Check a running robot.launch.py before driving. It only listens, and prints pass or fail lines."""
import argparse
from collections import deque
import json
from statistics import median
import struct
import sys
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from sentry_link_msgs.msg import LinkStatus
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

LINK_RESULTS = {getattr(LinkStatus, 'RESULT_' + name): name.lower().replace('_', ' ') for name in (
    'EXECUTING', 'NO_CHASSIS_CONTROL', 'ROBOT_DISABLED', 'CHASSIS_BOARD_OFFLINE', 'CHASSIS_FAULT',
    'COMMAND_EXPIRED', 'PROTOCOL_MISMATCH')}
FIT_DISTANCE = 0.1      # m from a wall that still counts as on it
MIN_FIT = 0.75


def check_rate(count, seconds, nominal):
    hz = count / seconds
    return hz >= 0.9 * nominal, f'{hz:.0f} Hz, expected {nominal:.0f} Hz'


def check_delay(delays, low, high):
    """Receive time minus stamp. A sensor on another clock is far outside."""
    if not delays:
        return False, 'no data'
    delay = median(delays)
    return low <= delay <= high, f'{delay * 1e3:.0f} ms old on arrival, allowed {low * 1e3:.0f} to {high * 1e3:.0f} ms'


def check_trilio(levels):
    """The /diagnostics levels of the watched period: Ok, Degraded, Lost."""
    if not levels:
        return False, 'nothing on /diagnostics (TriLIO needs a still start and both sensors)'
    bad = sum(level != DiagnosticStatus.OK for level in levels)
    return not bad, f'{len(levels) - bad} of {len(levels)} reports ok'


def check_mount(imu_in_gimbal):
    """The LiDAR's place on the robot. The configuration ships with zeros until somebody measures it."""
    if imu_in_gimbal is None:
        return False, 'chassis_odometry does not answer'
    height = imu_in_gimbal[2]
    return height > 0, f'IMU {height:.2f} m above the ground' if height > 0 else (
        "imu_in_gimbal's z in sentry_link.yaml is not measured, so base_link would not be on the ground")


def check_localization(status):
    """The JSON on /trilio/localization/status."""
    if status is None:
        return False, 'nothing on /trilio/localization/status'
    state = json.loads(status).get('status')
    return state == 'Tracking', str(state)


def check_fit(points, grid):
    """Points at wall height (N x 2, map frame) against the walls of the /map grid.

    TriLIO also reports Tracking at a wrong place, for example when the robot started outside
    start_zone. On the first drive 76 to 95 % fitted at the right place, and at most 72 % at the best
    wrong place near where it started. In a long corridor a wrong place can fit as well."""
    if len(points) < 200:
        return False, 'too few points at wall height'
    info = grid.info
    walls = np.array(grid.data, np.int8).reshape(info.height, info.width) >= 65
    reach = round(FIT_DISTANCE / info.resolution)
    padded = np.pad(walls, reach)
    near = np.zeros_like(walls)
    for dy in range(-reach, reach + 1):
        for dx in range(-reach, reach + 1):
            if dx * dx + dy * dy <= reach * reach:
                near |= padded[reach + dy:, reach + dx:][:info.height, :info.width]
    cells = np.floor((points - (info.origin.position.x, info.origin.position.y)) / info.resolution).astype(int)
    cells = cells[((cells >= 0) & (cells < (info.width, info.height))).all(1)]
    part = near[cells[:, 1], cells[:, 0]].sum() / len(points)
    return bool(part >= MIN_FIT), f'{part:.0%} of the points at wall height are on a wall, needs {MIN_FIT:.0%}' + (
        '' if part >= MIN_FIT else '. Check the scan against the map in Foxglove. Did the robot start inside start_zone?')


def wall_points(clouds, buffer):
    """The points of the clouds 0.2 to 0.6 m above the ground, as x and y in the map frame."""
    ground = buffer.lookup_transform('map', 'base_link', Time()).transform.translation.z
    points = []
    for cloud in clouds:
        transform = buffer.lookup_transform('map', cloud.header.frame_id, Time()).transform
        x, y, z, w = (getattr(transform.rotation, k) for k in 'xyzw')
        rotation = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                             [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                             [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        read = read_points(cloud, ('x', 'y', 'z'), skip_nans=True)
        shift = [getattr(transform.translation, k) for k in 'xyz']
        points.append(np.stack([read[k] for k in 'xyz'], 1) @ rotation.T + shift)
    points = np.concatenate(points) if points else np.empty((0, 3))
    height = points[:, 2] - ground
    return points[(height > 0.2) & (height < 0.6), :2]


def check_link(status):
    if status is None:
        return False, 'nothing on /chassis/link_status'
    if not status.connected:
        return False, 'not connected'
    if not status.clock_synced:
        return False, 'connected, but the clock is not synced'
    if not status.ack_received:
        return True, 'connected, clock synced, no answer to a command yet'
    return True, f'connected, clock synced, last command: {LINK_RESULTS.get(status.result, status.result)}'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mapping', action='store_true', help='no prior map: skip the map and localization checks')
    parser.add_argument('--seconds', type=float, default=5.0)
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = rclpy.create_node('preflight')
    now = lambda: node.get_clock().now().nanoseconds
    delays = {name: [] for name in ('lidar', 'imu', 'yaw', 'odometry')}
    levels, latest, clouds = [], {}, deque(maxlen=40)

    def delay_of(name):
        return lambda message: delays[name].append(
            (now() - Time.from_msg(message.header.stamp).nanoseconds) * 1e-9)

    def on_lidar(data):
        # Decoding thousands of points in Python would slow the clock comparison down. The stamp
        # follows the 4-byte CDR header.
        sec, nanosec = struct.unpack_from('<iI', data, 4)
        delays['lidar'].append(now() * 1e-9 - sec - nanosec * 1e-9)

    def on_diagnostics(message):
        levels.extend(status.level for status in message.status if status.name == 'trilio/health')

    listen = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(CustomMsg, '/livox/lidar', on_lidar, listen, raw=True)
    node.create_subscription(Imu, '/livox/imu', delay_of('imu'), listen)
    node.create_subscription(JointState, '/gimbal/joint_states', delay_of('yaw'), listen)
    node.create_subscription(Odometry, '/chassis/odometry', delay_of('odometry'), listen)
    node.create_subscription(DiagnosticArray, '/diagnostics', on_diagnostics, listen)
    node.create_subscription(LinkStatus, '/chassis/link_status', lambda m: latest.update(link=m), listen)
    node.create_subscription(String, '/trilio/localization/status', lambda m: latest.update(localization=m.data), 10)
    node.create_subscription(OccupancyGrid, '/map', lambda m: latest.update(map=m), latched)
    if not args.mapping:
        # A lambda: rclpy cannot inspect a built-in method.
        node.create_subscription(PointCloud2, '/trilio/cloud_registered', lambda m: clouds.append(m), listen, raw=True)
    buffer = Buffer()
    odometry = AsyncParameterClient(node, 'chassis_odometry')
    listener = TransformListener(buffer, node)      # noqa: F841, it must stay alive

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    try:
        spin(1.5)       # discovery
        for samples in (*delays.values(), levels):
            samples.clear()
        mount = odometry.get_parameters(['imu_in_gimbal']) if odometry.services_are_ready() else None
        begin = time.monotonic()
        spin(args.seconds)
        seconds = time.monotonic() - begin
        grid = latest.get('map')
        values = mount.result().values if mount and mount.done() else []
        mount = values[0].double_array_value if values else None
        results = [
            ('LiDAR rate', check_rate(len(delays['lidar']), seconds, 40)),
            ('LiDAR clock', check_delay(delays['lidar'], -0.005, 0.1)),
            ('LiDAR IMU rate', check_rate(len(delays['imu']), seconds, 200)),
            ('LiDAR IMU clock', check_delay(delays['imu'], -0.005, 0.05)),
            ('TriLIO', check_trilio(levels)),
            ('Board link', check_link(latest.get('link'))),
            ('Gimbal yaw', check_delay(delays['yaw'], -0.005, 0.05)),
            ('Chassis odometry', check_delay(delays['odometry'], -0.005, 0.1)),
            ('LiDAR mounting', check_mount(mount or None)),
        ]
        if not args.mapping:
            results.append(('Map', (True, f'{grid.info.width} x {grid.info.height} cells') if grid
                            else (False, 'nothing on /map')))
            results.append(('Localization', check_localization(latest.get('localization'))))
        placed = buffer.can_transform('map', 'base_link', Time())
        results.append(('Position in the map', (placed, 'map to base_link ' + ('known' if placed else 'missing'))))
        if not args.mapping and placed and grid:
            read = [deserialize_message(cloud, PointCloud2) for cloud in clouds]
            results.append(('Scan on the map', check_fit(wall_points(read, buffer), grid)))
    except KeyboardInterrupt:
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    for name, (passed, detail) in results:
        print(f'{"PASS" if passed else "FAIL"}  {name}: {detail}')
    return 0 if all(passed for _, (passed, _) in results) else 1
