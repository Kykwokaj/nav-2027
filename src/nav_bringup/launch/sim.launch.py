"""The planner in closed loop with a simulated robot. No hardware.

ros2 launch nav_bringup sim.launch.py map:=test start:="1.5 1.5 0" foxglove:=true
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from nav_bringup.launch_parts import map_server, nav_planner


def start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    def numbers(name):
        return [float(v) for v in value(name).split()]

    yaml_path = Path(value('map'))
    if yaml_path.suffix != '.yaml':
        yaml_path = Path(get_package_share_directory('nav_bringup')) / 'maps' / f'{yaml_path}.yaml'
    if not yaml_path.is_file():
        raise RuntimeError(f'no map at {yaml_path}')
    robot = {'map': str(yaml_path), 'start': numbers('start'), 'gimbal_rate': float(value('gimbal_rate')),
             'odometry_noise': float(value('odometry_noise'))}
    if value('obstacles').strip():
        robot['obstacles'] = numbers('obstacles')
    return [
        map_server(yaml_path),
        Node(package='nav_bringup', executable='sim_robot', output='screen', parameters=[robot]),
        nav_planner(),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='test', description='a name in maps/ or a path to a .yaml'),
        DeclareLaunchArgument('start', default_value='1.5 1.5 0', description='x y yaw in the map, m and rad'),
        DeclareLaunchArgument('gimbal_rate', default_value='0.0', description="base_link's turning rate, rad/s"),
        DeclareLaunchArgument('odometry_noise', default_value='0.0', description='standard deviation, m'),
        DeclareLaunchArgument('obstacles', default_value='', description='extra discs: x y radius x y radius ...'),
        DeclareLaunchArgument('foxglove', default_value='false', description='serve ws://localhost:8765'),
        OpaqueFunction(function=start),
        Node(package='foxglove_bridge', executable='foxglove_bridge', parameters=[{'address': '127.0.0.1'}],
             condition=IfCondition(LaunchConfiguration('foxglove'))),
    ])
