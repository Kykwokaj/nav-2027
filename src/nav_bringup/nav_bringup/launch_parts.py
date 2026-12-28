"""Nodes that sim.launch.py and robot.launch.py both start."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import LifecycleNode, Node


def map_server(yaml_path):
    """Serve /map. autostart configures and activates it, so no lifecycle manager is needed."""
    return LifecycleNode(package='nav2_map_server', executable='map_server', name='map_server', namespace='',
                         autostart=True, output='screen', parameters=[{'yaml_filename': str(yaml_path)}])


def nav_planner():
    config = Path(get_package_share_directory('nav_planner')) / 'config/nav_planner.yaml'
    return Node(package='nav_planner', executable='nav_planner', output='screen', parameters=[str(config)])
