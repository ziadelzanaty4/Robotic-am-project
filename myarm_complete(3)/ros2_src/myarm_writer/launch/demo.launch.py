import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    pkg = get_package_share_directory("myarm_writer")
    mc = (MoveItConfigsBuilder("myarm", package_name="myarm_writer")
          .robot_description(file_path="config/myarm.urdf")
          .robot_description_semantic(file_path="config/myarm.srdf")
          .robot_description_kinematics(file_path="config/kinematics.yaml")
          .joint_limits(file_path="config/joint_limits.yaml")
          .trajectory_execution(file_path="config/moveit_controllers.yaml")
          .planning_pipelines(pipelines=["ompl"])
          .to_moveit_configs())
    ctrl_yaml = os.path.join(pkg, "config", "ros2_controllers.yaml")
    calib = os.path.join(pkg, "config", "servo_calibration.yaml")

    nodes = [
        DeclareLaunchArgument("bridge", default_value="off", description="off | dry | real"),
        DeclareLaunchArgument("port", default_value="/dev/ttyACM0", description="Arduino serial port"),
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--frame-id", "world", "--child-frame-id", "base_link"]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[mc.robot_description], output="screen"),
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[mc.robot_description, ctrl_yaml], output="screen"),
        Node(package="moveit_ros_move_group", executable="move_group", output="screen",
             parameters=[mc.to_dict(), {"publish_robot_description_semantic": True}]),
        Node(package="rviz2", executable="rviz2", output="log",
             arguments=["-d", os.path.join(pkg, "rviz", "moveit.rviz")],
             parameters=[mc.robot_description, mc.robot_description_semantic,
                         mc.planning_pipelines, mc.robot_description_kinematics, mc.joint_limits]),
    ]
    for c in ["joint_state_broadcaster", "arm_controller", "gripper_controller"]:
        nodes.append(Node(package="controller_manager", executable="spawner",
                          arguments=[c, "--controller-manager", "/controller_manager"]))
    # real arm bridge (bridge:=real) or print-only test (bridge:=dry)
    for mode, dry in (("real", False), ("dry", True)):
        nodes.append(Node(package="myarm_writer", executable="serial_bridge", name="serial_bridge", output="screen",
                          parameters=[calib, {"port": LaunchConfiguration("port"), "dry": dry}],
                          condition=IfCondition(PythonExpression(["'", LaunchConfiguration("bridge"), f"' == '{mode}'"]))))
    return LaunchDescription(nodes)
