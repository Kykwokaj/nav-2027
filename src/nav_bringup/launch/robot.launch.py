"""Everything on the robot. The chassis does not move without motion:=true.

ros2 launch nav_bringup robot.launch.py mode:=mapping
ros2 launch nav_bringup robot.launch.py mode:=match map:=localization/maps/arena.yaml motion:=true
"""
from datetime import datetime
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from nav_bringup.launch_parts import ROOT, foxglove, map_server, nav_planner

# Raw sensor data, so that a run can be replayed through a changed TriLIO or planner. The registered
# cloud is only here at 5 Hz, for viewing, when Foxglove runs: TriLIO makes it again from the raw data.
RECORDED = [
    '/livox/lidar', '/livox/imu', '/gimbal/joint_states', '/chassis/wheel_velocity',
    '/chassis/link_status', '/trilio/odometry', '/trilio/odometry/corrected', '/trilio/localization/status',
    '/trilio/localization/pose', '/chassis/odometry', '/diagnostics', '/tf', '/tf_static', '/map', '/goal_pose',
    '/cmd_vel', '/nav/path', '/nav/costmap', '/nav/arrived', '/trilio/cloud_registered_throttle', '/rosout',
]


def include(package, name, **arguments):
    path = Path(get_package_share_directory(package)) / 'launch' / name
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items())


def livox_driver(lidar_ip, host_ip):
    template = Path(get_package_share_directory('nav_bringup')) / 'config/mid360.json'
    with tempfile.NamedTemporaryFile('w', prefix='mid360_', suffix='.json', delete=False) as config:
        config.write(template.read_text().replace('LIDAR_IP', lidar_ip).replace('HOST_IP', host_ip))
    return Node(
        package='livox_ros_driver2', executable='livox_ros_driver2_node', output='screen',
        parameters=[{
            'user_config_path': config.name,
            'xfer_format': 1,           # CustomMsg, which TriLIO reads
            'publish_freq': 40.0,       # Hz. TriLIO corrects every 25 ms
            'multi_topic': 0, 'data_src': 0, 'output_data_type': 0, 'frame_id': 'livox_frame',
        }],
        sigterm_timeout='2', sigkill_timeout='2')       # the driver ignores SIGINT


def start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    mode = value('mode')
    trilio_config = Path(value('localization_dir')).resolve() / f'{mode}.toml'
    if not trilio_config.is_file():
        raise RuntimeError(f'no TriLIO configuration at {trilio_config}: run from the repository root, '
                           'or set localization_dir')
    if mode == 'match':
        yaml_path = Path(value('map')).resolve()
        if not yaml_path.is_file():
            raise RuntimeError(f'no map at {yaml_path}: make one with localization/make_grid.py')
        frame = []       # TriLIO publishes map to odom
    else:
        # The planner needs a map. This one is empty, so only what the LiDAR sees now is an obstacle.
        yaml_path = Path(get_package_share_directory('nav_bringup')) / 'maps/empty.yaml'
        frame = [Node(package='tf2_ros', executable='static_transform_publisher',
                      arguments=['--frame-id', 'map', '--child-frame-id', 'odom'])]

    wait = Node(package='nav_bringup', executable='wait_for_lidar', output='screen')
    trilio = include('trilio_ros', 'trilio.launch.py', config=str(trilio_config))

    bags = Path(value('record_dir')).expanduser()
    bags.mkdir(parents=True, exist_ok=True)
    bag = bags / f'{datetime.now():%Y%m%d_%H%M%S}_{mode}'
    return [
        livox_driver(value('lidar_ip'), value('host_ip')),
        wait,
        RegisterEventHandler(OnProcessExit(
            target_action=wait, on_exit=lambda event, _: [trilio] if event.returncode == 0 else [])),
        include('sentry_link', 'sentry_link.launch.py', allow_motion_output=value('motion')),
        map_server(yaml_path),
        *frame,
        *([nav_planner()] if value('planner') == 'true' else []),
        # A new file every minute, so a power cut costs little.
        ExecuteProcess(cmd=['ros2', 'bag', 'record', '--storage', 'mcap', '--storage-preset-profile', 'zstd_fast',
                            '--max-bag-duration', '60', '--output', str(bag), '--topics', *RECORDED],
                       output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', choices=['mapping', 'match'],
                              description='mapping records a new map, match localizes in one'),
        DeclareLaunchArgument('map', default_value=str(ROOT / 'localization/maps/arena.yaml'),
                              description='obstacle map for match mode. TriLIO\'s own map is named in match.toml'),
        DeclareLaunchArgument('motion', default_value='false', choices=['true', 'false'],
                              description='send velocities to the chassis'),
        DeclareLaunchArgument('planner', default_value='true', choices=['true', 'false'],
                              description='false leaves /cmd_vel to step_test'),
        DeclareLaunchArgument('lidar_ip', default_value='192.168.1.107'),
        DeclareLaunchArgument('host_ip', default_value='192.168.1.50', description="this PC's address"),
        DeclareLaunchArgument('localization_dir', default_value=str(ROOT / 'localization')),
        DeclareLaunchArgument('record_dir', default_value='~/nav_bags'),
        *foxglove(),
        OpaqueFunction(function=start),
    ])
