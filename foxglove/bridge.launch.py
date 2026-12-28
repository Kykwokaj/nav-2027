"""Serve the nav topics to Foxglove at ws://<robot>:8766.

ros2 launch foxglove/bridge.launch.py
"""
from pathlib import Path
import xml.etree.ElementTree as ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

CLOUD = '/trilio/cloud_registered'


def enforces_client_topics():
    """Before 3.7.0 the bridge ignores client_topic_whitelist, so any client could publish /cmd_vel."""
    package = Path(get_package_share_directory('foxglove_bridge')) / 'package.xml'
    version = ElementTree.parse(package).findtext('version')
    return tuple(int(part) for part in version.split('.')) >= (3, 7, 0)


def generate_launch_description():
    parameters = [str(Path(__file__).with_name('bridge.yaml')),
                  {'port': ParameterValue(LaunchConfiguration('port'), value_type=int)}]
    notes = []
    if not enforces_client_topics():
        parameters.append({'capabilities': ['parameters', 'parametersSubscribe']})
        notes.append(LogInfo(msg='foxglove_bridge is older than 3.7.0, so clicking a goal or a pose is off. '
                                 'Run foxglove/install.sh to turn it on.'))
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='8766', description='vision-2027 uses 8765'),
        *notes,
        # Lazy: it does not read the 40 Hz cloud until a client is watching.
        Node(package='topic_tools', executable='throttle', name='cloud_throttle', output='screen',
             arguments=['messages', CLOUD, '5.0'], parameters=[{'lazy': True}]),
        Node(package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge', output='screen',
             parameters=parameters),
    ])
