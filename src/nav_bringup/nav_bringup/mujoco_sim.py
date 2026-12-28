"""Stand in for the Livox driver and the gimbal board, with the robot in MuJoCo.

TriLIO, chassis_odometry and the planner run as on the robot, on the simulated LiDAR and IMU. The
simulation follows the wall clock. The map frame is the simulated world.
"""
from collections import deque
import math

from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import Odometry
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.serialization import serialize_message
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState
from sentry_link_msgs.msg import LinkStatus
from std_msgs.msg import Bool, Float32
from tf2_ros import StaticTransformBroadcaster

from nav_bringup.mujoco_robot import GRAVITY, MujocoRobot, RAYS, STEP_NS
from nav_bringup.robot import rotate

SAMPLE = 5          # steps between IMU and board messages, which gives 200 Hz
SCAN = 25           # steps in a LiDAR message, which gives 40 Hz
POINT = np.dtype([('offset_time', '<u4'), ('xyz', '<f4', 3), ('reflectivity', 'u1'), ('tag', 'u1'),
                  ('line', 'u1'), ('padding', 'u1')])


def lidar_message(stamp, start_ns, rays):
    """A serialized CustomMsg. Filling 5000 Python points 40 times a second would be too slow."""
    message = CustomMsg(timebase=start_ns, point_num=len(rays))
    message.header.stamp, message.header.frame_id = stamp, 'livox_frame'
    points = np.zeros(len(rays), POINT)
    points['offset_time'] = np.arange(len(rays)) * (STEP_NS // RAYS)
    points['xyz'] = rays
    points['reflectivity'] = 100
    points['line'] = np.arange(len(rays)) % 4
    # The message ends with the length of its empty list of points. The last point has no padding.
    empty = serialize_message(message)
    return empty[:-4] + np.uint32(len(rays)).tobytes() + points.tobytes()[:-1]


def heading(rotation):
    return math.atan2(rotation[1, 0], rotation[0, 0])


def rotation_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class MujocoSim(Node):
    def __init__(self):
        super().__init__('sim_robot')       # goal_tour looks for this name
        anything = ParameterDescriptor(dynamic_typing=True)     # an empty list has no type
        get = lambda name, default, *options: self.declare_parameter(name, default, *options).value

        def rows(name, width):
            values = get(name, [], anything)
            if len(values) % width:
                raise ValueError(f'{name} must be a flat list of {width} numbers each')
            return np.array(values, float).reshape(-1, width).tolist()

        self.robot = MujocoRobot(
            get('world', ''), [float(v) for v in get('start', [0.0, 0.0, 0.0])],
            rows('obstacles', 3), rows('people', 5), delay=get('command_delay', 0.02), lag=get('lag', 0.25))
        # TriLIO starts only while the robot is still, so the turning waits for its first position.
        self.rates = {name: get(name, 0.0) for name in ('gimbal_rate', 'spin_rate')}
        # Silence from the board, which stops chassis_odometry, and from the LiDAR.
        self.sends = {name: get(name, True) for name in ('send_odometry', 'send_cloud')}
        self.begin = self.get_clock().now().nanoseconds
        self.rays, self.truth = [], deque(maxlen=400)        # 2 s of (ns, rotation, position) of the IMU
        self.map_from_odom = None
        self.late = False
        self.contact = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sensor = qos_profile_sensor_data
        self.lidar = self.create_publisher(CustomMsg, '/livox/lidar', 10)
        self.imu = self.create_publisher(Imu, '/livox/imu', 100)
        self.joints = self.create_publisher(JointState, '/gimbal/joint_states', sensor)
        self.wheels = self.create_publisher(TwistStamped, '/chassis/wheel_velocity', sensor)
        self.link = self.create_publisher(LinkStatus, '/chassis/link_status', 10)
        self.collision = self.create_publisher(Bool, '/sim/collision', latched)
        self.clearance = self.create_publisher(Float32, '/sim/clearance', 10)
        self.speed = self.create_publisher(Float32, '/sim/speed', 10)
        self.pose = self.create_publisher(PoseStamped, '/sim/pose', 10)
        self.error = self.create_publisher(Float32, '/sim/localization_error', 10)
        self.static_tf = StaticTransformBroadcaster(self)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_command, 1)
        self.create_subscription(Odometry, '/trilio/odometry', self.on_odometry, sensor)
        self.add_on_set_parameters_callback(self.on_parameters)
        self.create_timer(SAMPLE * STEP_NS * 1e-9, self.tick)

    def on_command(self, message):
        now = (self.get_clock().now().nanoseconds - self.begin) * 1e-9
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        linear = message.twist.linear
        # The board knows its yaw up to now. The simulation can be a step behind the clock.
        self.robot.command(min(now, self.robot.time), min((stamp - self.begin) * 1e-9 if stamp else now, self.robot.time),
                           linear.x, linear.y)

    def on_parameters(self, parameters):
        for parameter in parameters:
            if parameter.name in self.rates:
                self.rates[parameter.name] = float(parameter.value)
            elif parameter.name in self.sends:
                self.sends[parameter.name] = bool(parameter.value)
            else:
                return SetParametersResult(successful=False, reason='set this one at launch')
        return SetParametersResult(successful=True)

    def tick(self):
        robot = self.robot
        behind = self.get_clock().now().nanoseconds - self.begin - robot.steps * STEP_NS
        if behind > 200_000_000 and not self.late:
            self.late = True
            self.get_logger().error('slower than real time: TriLIO and the planner see old data. '
                                    'Use a smaller world or a faster computer')
        if self.map_from_odom is not None:
            robot.gimbal_rate, robot.spin_rate = self.rates['gimbal_rate'], self.rates['spin_rate']
        # At most 50 ms at once, so that commands still get in.
        for _ in range(min(behind // (SAMPLE * STEP_NS), 10)):
            for _ in range(SAMPLE):
                robot.step()
                self.rays.append(robot.rays())
            self.sample()

    def sample(self):
        robot = self.robot
        ns = self.begin + robot.steps * STEP_NS
        stamp = Time(nanoseconds=ns).to_msg()
        self.truth.append((ns, *robot.imu_pose()))

        gyro, force = robot.imu()
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, 'livox_frame'
        rate, acceleration = imu.angular_velocity, imu.linear_acceleration
        rate.x, rate.y, rate.z = gyro.tolist()
        acceleration.x, acceleration.y, acceleration.z = (force / GRAVITY).tolist()    # g, like the driver
        self.imu.publish(imu)

        if self.sends['send_odometry']:
            self.report_board(stamp)
        if robot.steps % SCAN == 0:
            start = ns - SCAN * STEP_NS
            if self.sends['send_cloud']:
                self.lidar.publish(lidar_message(Time(nanoseconds=start).to_msg(), start, np.concatenate(self.rays)))
            self.rays.clear()
            self.report(stamp)

    def report_board(self, stamp):
        robot = self.robot
        angle, turning = robot.gimbal_angle
        joints = JointState(name=['gimbal_yaw'], position=[angle], velocity=[turning])
        joints.header.stamp = stamp
        self.joints.publish(joints)

        wheels = TwistStamped()
        wheels.header.stamp, wheels.header.frame_id = stamp, 'chassis'
        wheels.twist.linear.x, wheels.twist.linear.y = rotate(angle - robot.yaw, *map(float, robot.velocity))
        self.wheels.publish(wheels)

    def report(self, stamp):
        robot = self.robot
        link = LinkStatus(connected=True, clock_synced=True, ack_received=True, result=LinkStatus.RESULT_EXECUTING,
                          chassis_owner=LinkStatus.OWNER_PC, protocol_version=1)
        link.header.stamp = stamp
        self.link.publish(link)
        self.clearance.publish(Float32(data=float(robot.clearance())))
        self.speed.publish(Float32(data=float(np.hypot(*robot.velocity))))
        pose = PoseStamped()
        pose.header.stamp, pose.header.frame_id = stamp, 'map'
        position = pose.pose.position
        position.x, position.y, position.z = robot.data.qpos[:3].tolist()
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(robot.yaw / 2), math.cos(robot.yaw / 2)
        self.pose.publish(pose)
        if robot.contact != self.contact:
            self.contact = robot.contact
            self.collision.publish(Bool(data=robot.contact))
            if robot.contact:
                self.get_logger().error(f'collision {robot.collisions} at map ({position.x:.2f}, {position.y:.2f})')

    def on_odometry(self, message):
        """Place TriLIO's odom in the world once, then compare it with the truth."""
        ns = Time.from_msg(message.header.stamp).nanoseconds
        if not self.truth or ns < self.truth[0][0]:
            return
        _, rotation, position = min(self.truth, key=lambda sample: abs(sample[0] - ns))
        p, q = message.pose.pose.position, message.pose.pose.orientation
        seen = np.array([p.x, p.y, p.z])
        if self.map_from_odom is None:
            # Both have z up, so only the heading differs.
            yaw = heading(rotation @ rotation_matrix(q).T)
            self.map_from_odom = yaw, position - [*rotate(yaw, p.x, p.y), p.z]
            transform = TransformStamped()
            transform.header.stamp, transform.header.frame_id = message.header.stamp, 'map'
            transform.child_frame_id = 'odom'
            t = transform.transform.translation
            t.x, t.y, t.z = self.map_from_odom[1].tolist()
            transform.transform.rotation.z, transform.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            self.static_tf.sendTransform(transform)
        yaw, shift = self.map_from_odom
        error = np.array([*rotate(yaw, *seen[:2]), seen[2]]) + shift - position
        self.error.publish(Float32(data=float(np.linalg.norm(error))))


def main():
    rclpy.init()
    try:
        rclpy.spin(MujocoSim())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():      # else Ctrl-C arrived in the middle of a publish
            raise
