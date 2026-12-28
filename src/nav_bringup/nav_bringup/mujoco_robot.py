"""The sentry in MuJoCo: a chassis with physics, and the MID360 that turns with the gimbal. No ROS here.

The scan pattern and the ray casting come from github.com/hxyulin/mid360-sim.
"""
import math
from pathlib import Path

from mid360_sim.mujoco import MujocoSensor
import mujoco
import numpy as np

from nav_bringup.robot import Board
from nav_bringup.world import load_map

STEP_NS = 1_000_000
STEP = STEP_NS * 1e-9
RAYS = 200                  # per step: the MID360 sends 200,000 per second
# Geom groups. The walls of a map are there twice: as one mesh, which is fast to cast rays at, and as
# boxes, which the robot can hit.
OBSTACLE, ROBOT, GROUND, SEEN_WALLS, SOLID_WALLS = range(5)
MASS = 20.0                 # kg
GRIP = 6.0                  # m/s^2 that the wheels can give, for driving, braking and slopes together
SERVO = 0.03                # s, how fast the wheels correct a speed error
GRAVITY = 9.80665
# The MID360's IMU in gimbal axes, upside down, and its optical centre in IMU axes. As in
# sentry_link.yaml and in TriLIO's extrinsic_translation.
IMU = 0.091, 0.088, 0.522
LIDAR_IN_IMU = -0.011, -0.02329, 0.04412
RANGE_NOISE = 0.015         # m
OWN_ECHO = 0.1              # the part of the rays at the robot itself that return an echo
GYRO_NOISE, ACCEL_NOISE = 0.004, 0.05                   # rad/s, m/s^2 per 200 Hz sample
GYRO_BIAS = np.array([0.012, -0.015, 0.02])             # rad/s


def merged(cells):
    """Cover the occupied cells with rectangles: (row, column, rows, columns)."""
    left, found = cells.copy(), []
    for row, column in np.argwhere(cells):
        if not left[row, column]:
            continue
        free = np.nonzero(~left[row, column:])[0]
        columns = free[0] if len(free) else left.shape[1] - column
        rows = 1
        while row + rows < len(left) and left[row + rows, column:column + columns].all():
            rows += 1
        left[row:row + rows, column:column + columns] = False
        found.append((row, column, rows, columns))
    return found


def wall_mesh(cells, resolution, origin, height):
    """Vertices and triangles of the vertical faces between occupied and free cells."""
    corners = []
    for turned in (False, True):
        grid = np.pad(cells.T if turned else cells, 1)
        for line, change in enumerate(grid[1:] != grid[:-1]):
            ends = np.nonzero(np.diff(np.concatenate([[False], change, [False]]).astype(int)))[0]
            for a, b in ends.reshape(-1, 2) - 1:        # less the padding
                corners.append([(line, a), (line, b)] if turned else [(a, line), (b, line)])
    corners = np.array(corners) * resolution + origin
    low = np.concatenate([corners, np.zeros((len(corners), 2, 1))], 2)
    vertices = np.concatenate([low, low + [0, 0, height]], 1).reshape(-1, 3)
    first = 4 * np.arange(len(corners))[:, None]
    return vertices, np.concatenate([first + [0, 1, 3], first + [0, 3, 2]])


def build(world, start, obstacles=(), people=(), wall_height=2.0):
    """Compile `world`, an occupancy map (.yaml) or an MJCF scene (.xml), with the robot at x, y, yaw."""
    if Path(world).suffix == '.xml':
        spec = mujoco.MjSpec.from_file(str(world))
    else:
        spec = mujoco.MjSpec()
        spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[50, 50, 1], group=GROUND)
        cells, resolution, origin = load_map(world)
        solid_walls = spec.worldbody.add_body(name='solid_walls')
        for row, column, rows, columns in merged(cells):
            half = np.array([columns, rows]) * resolution / 2
            solid_walls.add_geom(
                type=mujoco.mjtGeom.mjGEOM_BOX, group=SOLID_WALLS, size=[*half, wall_height / 2],
                pos=[*(np.array([column, row]) * resolution + origin + half), wall_height / 2])
        vertices, faces = wall_mesh(cells, resolution, origin, wall_height)
        spec.add_mesh(name='walls', uservert=vertices.ravel(), userface=faces.ravel(),
                      inertia=mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL)
        spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname='walls', group=SEEN_WALLS,
                                contype=0, conaffinity=0)
    spec.option.timestep = STEP
    spec.option.gravity = [0, 0, -GRAVITY]
    cylinder = mujoco.mjtGeom.mjGEOM_CYLINDER
    for x, y, radius in obstacles:
        spec.worldbody.add_geom(type=cylinder, group=OBSTACLE, size=[radius, 0.5, 0], pos=[x, y, 0.5])
    for i, (x, y, *_) in enumerate(people):
        body = spec.worldbody.add_body(name=f'person_{i}', mocap=True, pos=[x, y, 0.85])
        body.add_geom(type=cylinder, group=OBSTACLE, size=[0.2, 0.85, 0])

    def solid(body, kind, size, pos, mass):
        # Without friction: the drive below moves the robot, as omni wheels would.
        return body.add_geom(type=kind, group=ROBOT, size=size, pos=pos, mass=mass, condim=1, friction=[0, 0, 0],
                             priority=1)

    box, sphere = mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_SPHERE
    x, y, yaw = start
    chassis = spec.worldbody.add_body(name='chassis', pos=[x, y, 0.002], quat=[math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])
    chassis.add_freejoint()
    solid(chassis, box, [0.25, 0.25, 0.06], [0, 0, 0.14], MASS * 0.7).name = 'chassis'
    for sx in (-1, 1):
        for sy in (-1, 1):
            solid(chassis, sphere, [0.05, 0, 0], [0.2 * sx, 0.2 * sy, 0.05], 0.1)
    gimbal = chassis.add_body(name='gimbal')
    gimbal.add_joint(name='gimbal_yaw', type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 0, 1])
    # What blocks the LiDAR's view: the turret behind it and to its right, and the barrel.
    solid(gimbal, box, [0.08, 0.10, 0.15], [-0.10, 0.0, 0.38], MASS * 0.2)
    solid(gimbal, box, [0.07, 0.05, 0.12], [0.03, -0.07, 0.40], MASS * 0.1)
    solid(gimbal, mujoco.mjtGeom.mjGEOM_CAPSULE, [0.015, 0.1, 0], [0.22, -0.02, 0.42], 0.1).quat = [
        math.sqrt(0.5), 0, math.sqrt(0.5), 0]
    gimbal.add_site(name='imu', pos=IMU, quat=[0, 1, 0, 0])
    gimbal.add_site(name='lidar', pos=np.array(IMU) + np.array([1, -1, -1]) * LIDAR_IN_IMU, quat=[0, 1, 0, 0])
    for name, kind in (('gyro', mujoco.mjtSensor.mjSENS_GYRO), ('accelerometer', mujoco.mjtSensor.mjSENS_ACCELEROMETER)):
        spec.add_sensor(name=name, type=kind, objtype=mujoco.mjtObj.mjOBJ_SITE, objname='imu')
    return spec.compile()


class MujocoRobot(Board):
    """Advance with step(). Times are in seconds since the start, `steps` of 1 ms."""

    def __init__(self, world, start, obstacles=(), people=(), gimbal_rate=0.0, spin_rate=0.0,
                 delay=0.02, lag=0.25, acceleration=5.0, seed=0):
        super().__init__(start[2], 0.0, delay)
        self.model = build(world, start, obstacles, people)
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)
        self.people, self.gimbal_rate, self.spin_rate = people, gimbal_rate, spin_rate
        self.lag, self.acceleration = lag, acceleration
        unseen = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, 'solid_walls')     # -1 without a map
        self.lidar = MujocoSensor(self.model, self.data, 'lidar', body_exclude=unseen)
        self.random = np.random.default_rng(seed)
        self.steps, self.yaw = 0, start[2]
        self.heading = start[2]         # where the gimbal motor holds the gimbal, in the world
        self.wanted = np.zeros(2)       # the speed that the lagging chassis has reached, map axes
        self.gimbal = self.model.joint('gimbal_yaw')
        self.chassis = self.model.body('chassis').id
        self.inertia = float(self.model.body('chassis').inertia[2] + self.model.body('gimbal').inertia[2]) * 2
        groups = self.model.geom_group
        self.robot_geoms = groups == ROBOT
        self.is_obstacle = (groups == OBSTACLE) | (groups == SOLID_WALLS)
        self.obstacles = np.nonzero(self.is_obstacle)[0]
        self.pose = self.lidar_pose()
        self.contact, self.collisions = False, 0

    @property
    def time(self):
        return self.steps * STEP

    @property
    def velocity(self):
        return self.data.qvel[:2]

    @property
    def gimbal_angle(self):
        """The gimbal's yaw on the chassis and its rate."""
        return float(self.data.qpos[self.gimbal.qposadr[0]]), float(self.data.qvel[self.gimbal.dofadr[0]])

    def lidar_pose(self):
        quat = np.empty(4)
        mujoco.mju_mat2Quat(quat, self.data.site('lidar').xmat)
        return self.data.site('lidar').xpos.copy(), quat[[1, 2, 3, 0]]

    def imu_pose(self):
        """Rotation matrix and position in the map."""
        return self.data.site('imu').xmat.reshape(3, 3).copy(), self.data.site('imu').xpos.copy()

    def imu(self):
        """Angular rate in rad/s and specific force in m/s^2, in IMU axes."""
        gyro = self.data.sensor('gyro').data + GYRO_BIAS + self.random.normal(size=3) * GYRO_NOISE
        return gyro, self.data.sensor('accelerometer').data + self.random.normal(size=3) * ACCEL_NOISE

    def step(self):
        model, data = self.model, self.data
        for i, (x0, y0, x1, y1, speed) in enumerate(self.people):
            length = math.hypot(x1 - x0, y1 - y0)
            part = self.time * speed / length % 2 if length else 0
            part = min(part, 2 - part)      # there and back
            data.mocap_pos[i][:2] = x0 + (x1 - x0) * part, y0 + (y1 - y0) * part
        self.drive()
        mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)      # mj_step leaves positions and sensors one step behind
        self.steps += 1
        turned = data.site('imu').xmat.reshape(3, 3)[:, 0]
        yaw = math.atan2(turned[1], turned[0])
        self.yaw += (yaw - self.yaw + math.pi) % (2 * math.pi) - math.pi
        self.turned(self.time, self.yaw)
        self.look_for_contact()

    def drive(self):
        """The wheels push the chassis to its speed, and the gimbal motor turns the gimbal."""
        data = self.data
        change = (np.array(self.target(self.time)) - self.wanted) / self.lag
        size = np.hypot(*change)
        self.wanted += change * min(1, self.acceleration / size if size else 1) * STEP
        push = (self.wanted - data.qvel[:2]) / SERVO
        size = np.hypot(*push)
        # Wheels off the ground do not push.
        touching = data.ncon > 0
        push *= touching * min(1, GRIP / size if size else 1) * self.model.body_subtreemass[self.chassis]
        data.xfrc_applied[self.chassis, :2] = push
        data.xfrc_applied[self.chassis, 5] = touching * (self.spin_rate - data.qvel[5]) / SERVO * self.inertia
        dof = self.gimbal.dofadr[0]
        self.heading += self.gimbal_rate * STEP
        rate = self.gimbal_rate + (self.heading - self.yaw) / 0.05 - data.qvel[5] - data.qvel[dof]
        data.qfrc_applied[dof] = rate / 0.01 * self.model.body('gimbal').inertia[2]

    def look_for_contact(self):
        pairs = self.data.contact.geom
        mine = self.robot_geoms[pairs]
        other = np.where(mine[:, 0], pairs[:, 1], pairs[:, 0])
        touching = bool((mine.any(1) & self.is_obstacle[other]).any())
        self.collisions += touching and not self.contact
        self.contact = touching

    def clearance(self, far=1.0):
        """Free distance around the chassis' box, at most `far`."""
        chassis = self.model.geom('chassis').id
        centre = self.data.geom_xpos[self.obstacles] - self.data.geom_xpos[chassis]
        # A box is never closer than its centre less its half diagonal.
        near = np.linalg.norm(centre, axis=1) - self.model.geom_rbound[self.obstacles] < far + 0.4
        return min((mujoco.mj_geomDistance(self.model, self.data, chassis, int(g), far, None)
                    for g in self.obstacles[near]), default=far)

    def rays(self):
        """The rays of the last step in LiDAR axes, 200 x 3. No echo gives zeros, as the driver sends them."""
        pose = self.lidar_pose()
        frame = self.lidar.scan_rolling((self.steps - 1) * RAYS, RAYS, self.pose, pose)
        self.pose = pose
        hit = (frame.ranges_m > 0) & (~self.robot_geoms[frame.geom_ids] | (self.random.random(RAYS) < OWN_ECHO))
        ranges = np.where(hit, frame.ranges_m + self.random.normal(size=RAYS) * RANGE_NOISE, 0)
        return (frame.directions * ranges[:, None]).astype(np.float32)
