from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import TransformStamped
from nav_bringup.preflight import (
    check_delay, check_fit, check_link, check_localization, check_mount, check_rate, check_trilio, wall_points)
from nav_msgs.msg import OccupancyGrid
import numpy as np
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import Buffer
from sentry_link_msgs.msg import LinkStatus


def test_checks():
    assert check_rate(200, 5.0, 40)[0]
    assert not check_rate(50, 5.0, 40)[0]      # the driver's own default of 10 Hz
    assert check_delay([0.02, 0.03, 0.5], 0, 0.1)[0]
    assert not check_delay([], 0, 0.1)[0]
    assert not check_delay([1.7e9], 0, 0.1)[0]
    assert not check_delay([-0.5], 0, 0.1)[0]
    assert check_trilio([DiagnosticStatus.OK])[0]
    assert not check_trilio([DiagnosticStatus.OK, DiagnosticStatus.ERROR])[0]
    assert not check_trilio([])[0]
    assert not check_mount(None)[0]
    assert not check_mount([0.1, 0.0, 0.0])[0]      # the placeholder
    assert check_mount([0.1, 0.0, 0.45])[0]
    assert not check_localization(None)[0]
    assert not check_localization('{"status": "Lost", "cause": "estimator_health"}')[0]
    assert check_localization('{"t_ns": 1, "status": "Tracking"}')[0]
    assert not check_link(None)[0]
    assert not check_link(LinkStatus(connected=True))[0]
    assert check_link(LinkStatus(connected=True, clock_synced=True))[0]
    status = LinkStatus(connected=True, clock_synced=True, ack_received=True, result=1)
    assert 'no chassis control' in check_link(status)[1]


def test_scan_fits_the_map_only_at_the_right_place():
    # A 6 x 4 m room whose map starts at (-1, -2). odom is 1 m off map and turned by 90 degrees.
    grid = OccupancyGrid()
    grid.info.width, grid.info.height, grid.info.resolution = 120, 80, 0.05
    grid.info.origin.position.x, grid.info.origin.position.y = -1.0, -2.0
    cells = np.zeros((80, 120), np.int8)
    cells[[0, -1]] = cells[:, [0, -1]] = 100
    grid.data = cells.ravel().tolist()
    x, y = np.linspace(-1, 5, 300), np.linspace(-2, 2, 200)
    walls = np.concatenate([np.stack([x, 0 * x - 1.98], 1), np.stack([x, 0 * x + 1.98], 1),
                            np.stack([0 * y - 0.98, y], 1), np.stack([0 * y + 4.98, y], 1)])
    buffer = Buffer()

    def place(child, x, qz, qw, z=0.0):
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = 'map', child
        transform.transform.translation.x, transform.transform.translation.z = x, z
        transform.transform.rotation.z, transform.transform.rotation.w = qz, qw
        buffer.set_transform_static(transform, 'test')

    place('base_link', 0.0, 0.0, 1.0, -0.5)
    in_odom = np.stack([walls[:, 1], -(walls[:, 0] - 1.0), np.full(len(walls), -0.1)], 1)
    floor = in_odom + (0.3, 0.3, -0.4)          # must not count
    cloud = create_cloud_xyz32(Header(frame_id='odom'), np.concatenate([in_odom, floor]))
    place('odom', 1.0, 0.5 ** 0.5, 0.5 ** 0.5)
    points = wall_points([cloud], buffer)
    assert len(points) == len(walls)
    assert check_fit(points, grid)[0]
    assert not check_fit(points + (0.4, 0.4), grid)[0]
    assert not check_fit(points[:50], grid)[0]
    assert not check_fit(wall_points([], buffer), grid)[0]
