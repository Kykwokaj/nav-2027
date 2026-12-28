"""Nodes that sim.launch.py and robot.launch.py both start."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(os.environ.get('PIXI_PROJECT_ROOT', '.'))


def map_server(yaml_path):
    """Serve /map. The node activates itself: launch's own autostart sometimes left it inactive, without a map."""
    return Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
                parameters=[{'yaml_filename': str(yaml_path), 'autostart_node': True}])


def nav_planner():
    config = Path(get_package_share_directory('nav_planner')) / 'config/nav_planner.yaml'
    return Node(package='nav_planner', executable='nav_planner', output='screen', parameters=[str(config)])


def foxglove():
    """The operator view, with foxglove:=true. Its rules on what a client may publish are in foxglove/."""
    return [
        DeclareLaunchArgument('foxglove', default_value='false', choices=['true', 'false'],
                              description='serve ws://<this PC>:8766 without a password'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(ROOT / 'foxglove/bridge.launch.py')),
                                 condition=IfCondition(LaunchConfiguration('foxglove'))),
    ]
