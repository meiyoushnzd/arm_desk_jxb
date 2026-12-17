"""实物规划：展开模型，启动 move_group，再把位姿规划结果经 CAN 发出。

  ros2 launch jxb_can can_plan.launch.py
  ros2 launch jxb_can can_plan.launch.py dry_run:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _description_xml(moveit_config):
    description = moveit_config.robot_description
    if isinstance(description, dict):
        return description.get("robot_description", "")
    return description


def launch_setup(context, *_args, **_kwargs):
    dry_run = LaunchConfiguration("dry_run").perform(context).lower() == "true"
    use_rviz = LaunchConfiguration("use_rviz").perform(context).lower() == "true"
    max_delta = float(LaunchConfiguration("max_delta_deg").perform(context))
    interface = LaunchConfiguration("can_interface").perform(context)
    vision_socket = LaunchConfiguration("vision_socket").perform(context)
    moveit_config = (
        MoveItConfigsBuilder("jxb", package_name="jxb_moveit_config")
        .robot_description_kinematics(file_path="config/kinematics_pose.yaml")
        .to_moveit_configs()
    )
    actions = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[moveit_config.robot_description, {"use_sim_time": False}],
        ),
    ]
    if dry_run:
        controllers = os.path.join(
            get_package_share_directory("jxb_description"), "config", "ros2_controllers.yaml")
        actions.extend([
            Node(
                package="controller_manager",
                executable="ros2_control_node",
                parameters=[moveit_config.robot_description, controllers, {"use_sim_time": False}],
                output="screen",
            ),
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "joint_state_broadcaster",
                    "arm_controller",
                    "--controller-manager-timeout", "30",
                    "--param-file", controllers,
                ],
                output="screen",
            ),
        ])
    actions.extend([
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            output="screen",
            parameters=[
                moveit_config.to_dict(),
                {
                    "use_sim_time": False,
                    "publish_robot_description_semantic": True,
                    "allow_trajectory_execution": dry_run,
                    "moveit_manage_controllers": dry_run,
                },
            ],
        ),
        Node(
            package="jxb_can",
            executable="can_plan_node.py",
            output="screen",
            parameters=[{
                "robot_description": _description_xml(moveit_config),
                "can_interface": interface,
                "dry_run": dry_run,
                "publish_telemetry": True,
                "stream_waypoints": False,
                "require_feedback": True,
                "require_mode_feedback": True,
                "max_delta_deg": max_delta,
                "joint_sign": [1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
                "vision_socket": vision_socket,
                "use_sim_time": False,
            }],
        ),
    ])
    if use_rviz:
        rviz_config = os.path.join(
            get_package_share_directory("jxb_moveit_config"), "launch", "moveit.rviz")
        actions.append(Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_config],
            parameters=[moveit_config.to_dict(), {"use_sim_time": False}],
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("can_interface", default_value="can0"),
        DeclareLaunchArgument("vision_socket", default_value="/tmp/jxb_vision.sock"),
        DeclareLaunchArgument("dry_run", default_value="false"),
        DeclareLaunchArgument("use_rviz", default_value="false"),
        DeclareLaunchArgument("max_delta_deg", default_value="0.0"),
        OpaqueFunction(function=launch_setup),
    ])
