"""Stand in for the robot, the LiDAR, TriLIO and the board link, so the planner runs closed loop."""
import math

from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, Float32
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from nav_bringup.robot import Robot, rotate
from nav_bringup.world import load_map, PHASES, World

ODOMETRY_HZ = 200
SCAN_EVERY = 5      # odometry periods, which gives 40 Hz
FIELDS = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
          for i, name in enumerate(('x', 'y', 'z', 'intensity'))]


def transform(stamp, parent, child, x, y, z, yaw):
    message = TransformStamped()
    message.header.stamp, message.header.frame_id, message.child_frame_id = stamp, parent, child
    t, q = message.transform.translation, message.transform.rotation
    t.x, t.y, t.z = x, y, z
    q.z, q.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return message


def triples(values):
    if len(values) % 3:
        raise ValueError('obstacles must be a flat list of x, y, radius')
    return np.array(values, float).reshape(-1, 3)


class SimRobot(Node):
    def __init__(self):
        super().__init__('sim_robot')
        anything = ParameterDescriptor(dynamic_typing=True)     # an empty list has no type
        get = lambda name, default, *options: self.declare_parameter(name, default, *options).value
        self.start = [float(v) for v in get('start', [1.0, 1.0, 0.0])]      # map frame: x, y, yaw
        # TriLIO's odom points anywhere at the start, because the LiDAR is upside down.
        self.odom_yaw = self.start[2] - get('start_yaw_in_odom', 2.0)       # in the map
        self.lidar_height = get('lidar_height', 0.5)
        self.noise = get('odometry_noise', 0.0), get('odometry_noise_yaw', 0.0)     # m, rad
        self.world = World(*load_map(get('map', '')))
        self.world.obstacles = triples(get('obstacles', [], anything))
        self.robot = Robot(self.world, self.start, self.now(), radius=get('radius', 0.35),
                           delay=get('command_delay', 0.05), acceleration=get('acceleration', 3.0),
                           gimbal_rate=get('gimbal_rate', 0.0))
        # What TriLIO and chassis_odometry stop sending when they lose track.
        self.sends = {name: get(name, True) for name in ('send_odometry', 'send_cloud')}
        self.random = np.random.default_rng(0)
        self.ticks = self.collisions = 0
        self.contact = None

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.odometry = self.create_publisher(Odometry, '/chassis/odometry', 10)
        self.cloud = self.create_publisher(PointCloud2, '/trilio/cloud_registered', 5)
        self.collision = self.create_publisher(Bool, '/sim/collision', latched)
        self.clearance = self.create_publisher(Float32, '/sim/clearance', 10)
        self.speed = self.create_publisher(Float32, '/sim/speed', 10)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        # Odometry starts at the LiDAR, so in both frames the floor is lidar_height below zero.
        self.static_tf.sendTransform(transform(
            self.get_clock().now().to_msg(), 'map', 'odom', self.start[0], self.start[1], 0.0, self.odom_yaw))
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_command, 1)
        self.add_on_set_parameters_callback(self.on_parameters)
        self.create_timer(1 / ODOMETRY_HZ, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_command(self, message):
        now = self.now()
        self.robot.advance(now)
        stamp = Time.from_msg(message.header.stamp).nanoseconds * 1e-9
        linear = message.twist.linear
        self.robot.command(now, stamp or now, linear.x, linear.y)

    def on_parameters(self, parameters):
        """Move obstacles, turn the gimbal and cut outputs while running."""
        for parameter in parameters:
            if parameter.name == 'obstacles':
                try:
                    self.world.obstacles = triples(parameter.value)
                except (TypeError, ValueError) as error:
                    return SetParametersResult(successful=False, reason=str(error))
            elif parameter.name == 'gimbal_rate':
                self.robot.gimbal_rate = float(parameter.value)
            elif parameter.name in self.sends:
                self.sends[parameter.name] = bool(parameter.value)
            else:
                return SetParametersResult(successful=False, reason='set this one at launch')
        return SetParametersResult(successful=True)

    def tick(self):
        clock = self.get_clock().now()
        robot, stamp = self.robot, clock.to_msg()
        robot.advance(clock.nanoseconds * 1e-9)
        self.report_contact()

        x, y = rotate(-self.odom_yaw, robot.x - self.start[0], robot.y - self.start[1])
        yaw = robot.yaw - self.odom_yaw
        if any(self.noise):
            ex, ey, eyaw = self.random.normal(size=3) * (self.noise[0], self.noise[0], self.noise[1])
            x, y, yaw = x + ex, y + ey, yaw + eyaw
        if self.sends['send_odometry']:
            self.publish_odometry(stamp, x, y, yaw)

        self.ticks += 1
        if self.ticks % SCAN_EVERY == 0:
            self.clearance.publish(Float32(data=robot.clearance))
            self.speed.publish(Float32(data=math.hypot(*robot.velocity)))
            if self.sends['send_cloud']:
                self.publish_scan(stamp, x, y, yaw)

    def publish_odometry(self, stamp, x, y, yaw):
        robot = self.robot
        pose = transform(stamp, 'odom', 'base_link', x, y, -self.lidar_height, yaw)
        self.tf.sendTransform(pose)
        odometry = Odometry(header=pose.header, child_frame_id='base_link')
        position, twist = odometry.pose.pose.position, odometry.twist.twist
        position.x, position.y, position.z = x, y, -self.lidar_height
        odometry.pose.pose.orientation = pose.transform.rotation
        twist.linear.x, twist.linear.y = rotate(-robot.yaw, *robot.velocity)
        twist.angular.z = robot.gimbal_rate
        self.odometry.publish(odometry)

    def publish_scan(self, stamp, x, y, yaw):
        """Register the scan with the published pose, so its error moves the cloud as TriLIO's would."""
        points = self.world.scan(self.robot.x, self.robot.y, self.lidar_height, self.ticks // SCAN_EVERY % PHASES)
        turn = yaw - self.robot.yaw
        c, s = math.cos(turn), math.sin(turn)
        data = np.zeros((len(points), len(FIELDS)), np.float32)
        data[:, 0] = c * points[:, 0] - s * points[:, 1] + x
        data[:, 1] = s * points[:, 0] + c * points[:, 1] + y
        data[:, 2] = points[:, 2]
        cloud = PointCloud2(height=1, width=len(data), fields=FIELDS, point_step=data.itemsize * data.shape[1],
                            row_step=data.nbytes, is_dense=True)
        cloud.header.stamp, cloud.header.frame_id = stamp, 'odom'
        cloud.data.frombytes(data.tobytes())
        self.cloud.publish(cloud)

    def report_contact(self):
        robot = self.robot
        if robot.contact == self.contact and robot.collisions == self.collisions:
            return
        self.contact, self.collisions = robot.contact, robot.collisions
        self.collision.publish(Bool(data=robot.contact))
        if robot.contact:
            self.get_logger().error(f'collision {robot.collisions} at map ({robot.x:.2f}, {robot.y:.2f})')


def main():
    rclpy.init()
    try:
        rclpy.spin(SimRobot())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():      # else Ctrl-C arrived in the middle of a publish
            raise
