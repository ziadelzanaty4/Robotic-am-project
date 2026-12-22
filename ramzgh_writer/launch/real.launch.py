import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    moveit = [IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(share('my_robot_moveit_config'), 'launch', f)))
        for f in ('rsp.launch.py', 'move_group.launch.py', 'moveit_rviz.launch.py')]
    config = os.path.join(share('ramzgh_writer'), 'config', 'robot.yaml')
    return LaunchDescription(moveit + [Node(package='ramzgh_writer', executable='driver',
                                            parameters=[config], output='screen')])
