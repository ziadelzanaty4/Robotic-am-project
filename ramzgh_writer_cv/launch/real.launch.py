import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import (
    generate_move_group_launch,
    generate_moveit_rviz_launch,
    generate_rsp_launch,
)


def generate_launch_description():
    # pen_z=-0.120 lets the arm reach your robot.yaml height (paper_z=-0.05, pen_down_z=-0.02 -> z=-0.07)
    # without modifying my_robot_moveit_config or robot.yaml.
    moveit_config = (
        MoveItConfigsBuilder('myarm_280', package_name='my_robot_moveit_config')
        .robot_description(mappings={'pen_z': '-0.120'})
        .to_moveit_configs()
    )
    config = os.path.join(share('ramzgh_writer_cv'), 'config', 'robot.yaml')
    return LaunchDescription([
        *generate_rsp_launch(moveit_config).entities,
        *generate_move_group_launch(moveit_config).entities,
        *generate_moveit_rviz_launch(moveit_config).entities,
        Node(
            package='ramzgh_writer_cv',
            executable='driver',
            parameters=[config],
            output='screen',
        ),
    ])
