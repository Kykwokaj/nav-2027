import math
from pathlib import Path

from builtin_interfaces.msg import Time
from livox_ros_driver2.msg import CustomMsg
from nav_bringup.mujoco_robot import merged, MujocoRobot, RAYS
from nav_bringup.mujoco_sim import lidar_message
import numpy as np
import pytest
from rclpy.serialization import deserialize_message

OPEN = Path(__file__).parents[1] / 'worlds/open.xml'
MAP = Path(__file__).parents[1] / 'maps/test.yaml'


def drive(robot, seconds, vx, vy):
    """Command a base_link velocity at 20 Hz."""
    for i in range(int(seconds * 1000)):
        if i % 50 == 0:
            robot.command(robot.time, robot.time, vx, vy)
        robot.step()


def test_stands_still_and_level():
    robot = MujocoRobot(OPEN, [-9, 0, 0.5])
    samples = []
    for i in range(500):
        robot.step()
        if i >= 300:
            samples.append(robot.imu()[1])
    assert robot.data.qpos[:3] == pytest.approx([-9, 0, 0], abs=1e-3)
    assert robot.yaw == pytest.approx(0.5, abs=1e-3)
    # The IMU hangs upside down.
    assert np.mean(samples, 0) == pytest.approx([0, 0, -9.80665], abs=0.02)


def test_follows_a_command_in_gimbal_axes_while_both_turn():
    robot = MujocoRobot(OPEN, [-9, 0, math.pi / 2], gimbal_rate=0.0, spin_rate=3.0)
    drive(robot, 2.0, 0.0, -1.0)        # to the gimbal's right, which is +x in the world
    assert robot.velocity == pytest.approx([1.0, 0.0], abs=0.03)
    assert robot.yaw == pytest.approx(math.pi / 2, abs=0.02)
    assert robot.gimbal_angle[1] == pytest.approx(-3.0, abs=0.1)
    for _ in range(1500):       # silence: the board stops the chassis
        robot.step()
    assert np.hypot(*robot.velocity) < 0.02


def test_drives_over_the_platform():
    robot = MujocoRobot(OPEN, [-3.5, 5.5, 0])
    highest = 0
    for _ in range(18):
        drive(robot, 0.5, 1.0, 0.0)
        highest = max(highest, robot.data.qpos[2])
    assert highest == pytest.approx(0.3, abs=0.02)
    assert robot.data.qpos[2] == pytest.approx(0, abs=0.01) and robot.data.qpos[0] > 1
    assert not robot.collisions


@pytest.mark.parametrize('world, start, wall', [(OPEN, [10.5, 0, 0], 12.0), (MAP, [1.5, 1.5, math.pi], -0.1)])
def test_a_wall_stops_the_robot_and_the_lidar_sees_it(world, start, wall):
    robot = MujocoRobot(world, start)
    robot.step()
    robot.rays()
    points = []
    for _ in range(200):
        robot.step()
        rays = robot.rays()
        points.append(rays[rays.any(1)] @ robot.data.site('lidar').xmat.reshape(3, 3).T + robot.data.site('lidar').xpos)
    points = np.concatenate(points)
    ahead = points[(np.abs(points[:, 1] - start[1]) < 0.3) & (points[:, 2] > 0.3)
                   & ((points[:, 0] - start[0]) * math.cos(start[2]) > 0.5)]
    seen = np.median(ahead[:, 0])
    assert len(ahead) > 20
    if world == OPEN:
        assert seen == pytest.approx(wall, abs=0.01)
    drive(robot, 3.0, 1.0, 0.0)
    assert robot.collisions == 1 and robot.contact
    assert abs(robot.data.qpos[0] - seen) == pytest.approx(0.25, abs=0.03)
    assert robot.clearance() < 0.02


def test_people_walk_there_and_back():
    robot = MujocoRobot(OPEN, [-9, 0, 0], people=[(0, 0, 2, 0, 1.0)])
    where = []
    for i in range(4000):
        robot.step()
        if i % 1000 == 999:
            where.append(robot.data.mocap_pos[0][0])
    assert where == pytest.approx([1, 2, 1, 0], abs=0.01)


def test_rectangles_cover_the_cells_once():
    cells = np.random.default_rng(0).random((30, 40)) < 0.6
    count = np.zeros(cells.shape, int)
    for row, column, rows, columns in merged(cells):
        count[row:row + rows, column:column + columns] += 1
    assert (count == cells).all()


def test_lidar_message_reads_as_the_drivers():
    rays = np.arange(3 * RAYS, dtype=np.float32).reshape(-1, 3)
    message = deserialize_message(lidar_message(Time(sec=5, nanosec=7), 5_000_000_007, rays), CustomMsg)
    assert (message.header.stamp.sec, message.timebase, message.point_num) == (5, 5_000_000_007, RAYS)
    assert len(message.points) == RAYS
    last = message.points[-1]
    assert (last.offset_time, last.x, last.y, last.z, last.line) == (5000 * (RAYS - 1), 597, 598, 599, 3)
