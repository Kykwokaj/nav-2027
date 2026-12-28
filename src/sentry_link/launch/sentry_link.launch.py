from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params_file = LaunchConfiguration("params_file")
    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=PathJoinSubstitution([FindPackageShare("sentry_link"), "config", "sentry_link.yaml"])),
        DeclareLaunchArgument(
            "allow_motion_output", default_value="false", description="Send velocities to the board."),
        DeclareLaunchArgument(
            "fake_board_port", default_value="0", description="UDP port of fake_board.py. 0 uses the USB board."),
        Node(
            package="sentry_link", executable="sentry_link", output="screen",
            parameters=[params_file, {
                "allow_motion_output": ParameterValue(LaunchConfiguration("allow_motion_output"), value_type=bool),
                "fake_board_port": ParameterValue(LaunchConfiguration("fake_board_port"), value_type=int),
            }]),
        Node(package="sentry_link", executable="chassis_odometry", output="screen", parameters=[params_file]),
    ])
