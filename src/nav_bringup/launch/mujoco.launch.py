"""TriLIO, chassis_odometry and the planner, as on the robot, on a simulated LiDAR and IMU. No hardware.

ros2 launch nav_bringup mujoco.launch.py world:=open foxglove:=true
"""
from pathlib import Path
import re
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from nav_bringup.launch_parts import ROOT, foxglove, map_server, nav_planner

NUMBERS = {'start': 3, 'obstacles': 3, 'people': 5}


def trilio():
    """The robot's own configuration for mapping, but without saving a map over the robot's."""
    text = (ROOT / 'localization/mapping.toml').read_text()
    with tempfile.NamedTemporaryFile('w', prefix='trilio_sim_', suffix='.toml', delete=False) as config:
        config.write(re.sub(r'(?m)^save *=.*$', '', text))
    path = Path(get_package_share_directory('trilio_ros')) / 'launch/trilio.launch.py'
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                    launch_arguments={'config': config.name}.items())


def start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    share = Path(get_package_share_directory('nav_bringup'))
    world = Path(value('world'))
    if not world.suffix:
        world = next((p for p in (share / f'worlds/{world}.xml', share / f'maps/{world}.yaml') if p.is_file()), world)
    if not world.is_file():
        raise RuntimeError(f'no world {world}: use a name in worlds/ or maps/, or a path to an .xml or .yaml')
    # A scene has no map, so there the planner knows only what the LiDAR sees.
    known = world.suffix == '.yaml' and value('known_map') == 'true'
    robot = {'world': str(world.resolve()), 'gimbal_rate': float(value('gimbal_rate')), 'spin_rate': float(value('spin_rate'))}
    for name, width in NUMBERS.items():
        numbers = [float(v) for v in value(name).split()]
        if len(numbers) % width:
            raise RuntimeError(f'{name} needs {width} numbers each')
        if numbers:
            robot[name] = numbers
    return [
        Node(package='nav_bringup', executable='mujoco_sim', output='screen', parameters=[robot]),
        trilio(),
        Node(package='sentry_link', executable='chassis_odometry', output='screen',
             parameters=[str(Path(get_package_share_directory('sentry_link')) / 'config/sentry_link.yaml')]),
        map_server(world.resolve() if known else share / 'maps/empty.yaml'),
        *([nav_planner()] if value('planner') == 'true' else []),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='open',
                              description='a name in worlds/ or maps/, or a path to an MJCF .xml or a map .yaml'),
        DeclareLaunchArgument('known_map', default_value='true', choices=['true', 'false'],
                              description='give the planner the map of a .yaml world'),
        DeclareLaunchArgument('planner', default_value='true', choices=['true', 'false'],
                              description='false leaves /cmd_vel to step_test'),
        DeclareLaunchArgument('start', default_value='-9 0 0', description='x y yaw in the world, m and rad'),
        DeclareLaunchArgument('gimbal_rate', default_value='0.0', description="the gimbal's turning rate in the world, rad/s"),
        DeclareLaunchArgument('spin_rate', default_value='0.0', description="the chassis' turning rate, rad/s"),
        DeclareLaunchArgument('obstacles', default_value='', description='extra cylinders: x y radius ...'),
        DeclareLaunchArgument('people', default_value='',
                              description='people who walk there and back: x0 y0 x1 y1 speed ...'),
        OpaqueFunction(function=start),
        *foxglove(),
    ])
