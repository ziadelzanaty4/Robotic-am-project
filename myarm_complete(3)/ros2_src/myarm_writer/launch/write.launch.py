from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("start_delay", default_value="8.0", description="seconds to wait before moving"),
        Node(package="myarm_writer", executable="write_node", output="screen",
             parameters=[{"execute": True, "start_delay": LaunchConfiguration("start_delay")}]),
    ])
