"""The simulated robot's ray casting, dynamics, reference time and collisions."""
import math
from pathlib import Path

from nav_bringup.robot import Robot
from nav_bringup.world import load_map, RAYS, World
import numpy as np
import pytest

MAPS = Path(__file__).resolve().parent.parent / 'maps'


def room(size=10.0, resolution=0.05):
    """An empty square room centred on the origin, with walls one cell thick."""
    cells = round(size / resolution)
    occupied = np.zeros((cells, cells), bool)
    occupied[[0, -1]] = occupied[:, [0, -1]] = True
    return World(occupied, resolution, (-size / 2, -size / 2))


def drive(robot, seconds, vx=0.0, vy=0.0, now=0.0, latency=0.0):
    """Send the command at 50 Hz, stamped `latency` before it is sent."""
    for i in range(round(seconds * 50)):
        t = now + i / 50
        robot.advance(t)
        robot.command(t, t - latency, vx, vy)
    robot.advance(now + seconds)


@pytest.mark.parametrize('name, start', [('test', (1.5, 1.5)), ('innowing', (-1.1, 0.2))])
def test_maps_load_the_right_way_up(name, start):
    world = World(*load_map(MAPS / f'{name}.yaml'))
    assert world.clearance(*start) > 0.35
    if name == 'test':
        assert world.clearance(3.5, 2.0) == 0       # the stub wall is in the lower half
        assert world.clearance(3.5, 6.0) > 1
        assert world.clearance(6.0, 4.0) == pytest.approx(0.5, abs=0.03)       # the 1.0 m gap


def test_rays_measure_walls():
    world = room()
    ranges = world.ranges(1.0, 0.0)
    assert ranges[0] == pytest.approx(3.95, abs=0.05)
    assert ranges[RAYS // 2] == pytest.approx(5.95, abs=0.05)
    assert ranges[RAYS // 4] == pytest.approx(4.95, abs=0.05)


def test_rays_measure_obstacles_and_miss_past_the_map():
    world = room()
    world.occupied[:] = world.padded[:] = False
    assert np.isinf(world.ranges(0.0, 0.0)).all()
    world.obstacles = np.array([[2.0, 0.0, 0.5]])
    ranges = world.ranges(0.0, 0.0)
    assert ranges[0] == pytest.approx(1.5)
    assert np.isinf(ranges[RAYS // 2])


def test_scan_has_floor_and_wall_points():
    points = room().scan(0.0, 0.0, 0.5)
    x, y, z = points.T
    floor = np.isclose(z, -0.5)
    assert floor.any() and (~floor).any()
    assert len(np.unique(z[~floor].round(2))) > 5
    # Everything off the floor is on a wall, and nothing is above one.
    assert np.maximum(abs(x), abs(y))[~floor].min() > 4.8
    assert z.max() <= 0.5


def test_delay_then_acceleration_then_command_speed():
    robot = Robot(room(), (0, 0, 0), 0.0, delay=0.1, acceleration=2.0)
    drive(robot, 0.08, vx=1.0)
    assert robot.velocity == (0.0, 0.0)
    drive(robot, 0.26, vx=1.0, now=0.08)
    assert robot.velocity[0] == pytest.approx(0.48, abs=0.02)
    drive(robot, 0.5, vx=1.0, now=0.34)
    assert robot.velocity[0] == pytest.approx(1.0)


def test_speed_cap_keeps_the_direction():
    robot = Robot(room(), (0, 0, 0), 0.0, acceleration=100.0)
    drive(robot, 0.5, vx=3.0, vy=4.0)
    assert robot.velocity == pytest.approx((0.9, 1.2))


def test_silence_stops_the_robot():
    robot = Robot(room(), (0, 0, 0), 0.0, delay=0.0, acceleration=100.0)
    robot.command(0.0, 0.0, 1.0, 0.0)
    robot.advance(0.09)
    assert robot.velocity[0] == pytest.approx(1.0)
    robot.advance(0.12)
    assert robot.velocity == (0.0, 0.0)


def test_velocity_uses_the_yaw_at_the_stamp():
    """With the pose's stamp a turning gimbal does not bend the path. With the send time it would."""
    rate, latency = 4.0, 0.1
    robot = Robot(room(), (0, 0, 0), 0.0, delay=0.0, acceleration=100.0, gimbal_rate=rate)
    robot.advance(0.5)
    yaw = rate * (0.5 - latency)
    robot.command(0.5, 0.5 - latency, math.cos(-yaw), math.sin(-yaw))   # map +x, seen at the stamp
    robot.advance(0.55)
    assert robot.velocity == pytest.approx((1.0, 0.0), abs=1e-6)
    yaw = rate * (0.55 - latency)
    robot.command(0.55, 0.55, math.cos(-yaw), math.sin(-yaw))           # the same, stamped too late
    robot.advance(0.6)
    assert math.atan2(*reversed(robot.velocity)) == pytest.approx(rate * latency)


@pytest.mark.parametrize('stamp', [0.5, 2.1])
def test_unknown_reference_time_cancels_the_command(stamp):
    robot = Robot(room(), (0, 0, 0), 0.0, delay=0.0, acceleration=100.0)
    drive(robot, 2.0, vx=1.0)
    robot.command(2.0, stamp, 1.0, 0.0)
    robot.advance(2.02)
    assert robot.velocity == (0.0, 0.0)


def test_wall_holds_the_robot_and_counts_once():
    robot = Robot(room(), (4.0, 0, 0), 0.0)
    drive(robot, 2.0, vx=1.0)
    assert robot.contact and robot.collisions == 1
    assert robot.x == pytest.approx(4.95 - 0.35, abs=0.01)
    drive(robot, 1.0, vx=-1.0, now=2.0)
    assert not robot.contact and robot.collisions == 1
    assert robot.clearance > 0.3


def test_obstacle_moved_onto_a_standing_robot():
    robot = Robot(room(), (0, 0, 0), 0.0)
    robot.world.obstacles = np.array([[0.6, 0.0, 0.2]])
    robot.advance(0.1)
    assert robot.collisions == 0 and robot.clearance == pytest.approx(0.05)
    robot.world.obstacles = np.array([[0.5, 0.0, 0.2]])
    robot.advance(0.2)
    assert robot.contact and robot.collisions == 1
