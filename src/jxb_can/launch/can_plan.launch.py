"""实物规划：展开模型，启动 move_group，再把位姿规划结果经 CAN 发出。

  ros2 launch jxb_can can_plan.launch.py dry_run:=true use_rviz:=true
  ros2 launch jxb_can can_plan.launch.py dry_run:=true use_rviz:=true payload:=false
  ros2 launch jxb_can can_plan.launch.py dry_run:=true use_rviz:=true payload:=true payload_length:=0.03 payload_width:=0.20 payload_height:=0.15

不改长宽高时，用原来的负载模型。改了以后，盒子贴着轴 6 端面往外长。
"""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

sys.path.insert(0, os.path.join(get_package_share_directory("jxb_moveit_config"), "launch"))
from humble_planning import humble_planning


def _description_xml(moveit_config):
    description = moveit_config.robot_description
    if isinstance(description, dict):
        return description.get("robot_description", "")
    return description


def _bool_text(name, text):
    value = text.strip().lower()
    if value in ("true", "1", "yes"):
        return "true"
    if value in ("false", "0", "no"):
        return "false"
    raise RuntimeError("%s 只能是 true 或 false，当前是 %s" % (name, text))


def _positive_text(name, text):
    try:
        value = float(text)
    except ValueError as exc:
        raise RuntimeError("%s 需要是米为单位的数字，当前是 %s" % (name, text)) from exc
    if value <= 0:
        raise RuntimeError("%s 需要大于 0，当前是 %s" % (name, text))
    return value


def _near(value, default):
    return abs(value - default) < 1e-6


def launch_setup(context, *_args, **_kwargs):
    dry_run = LaunchConfiguration("dry_run").perform(context).lower() == "true"
    use_rviz = LaunchConfiguration("use_rviz").perform(context).lower() == "true"
    max_delta = float(LaunchConfiguration("max_delta_deg").perform(context))
    interface = LaunchConfiguration("can_interface").perform(context)
    vision_socket = LaunchConfiguration("vision_socket").perform(context)
    payload = _bool_text("payload", LaunchConfiguration("payload").perform(context))
    payload_length = _positive_text(
        "payload_length", LaunchConfiguration("payload_length").perform(context))
    payload_width = _positive_text(
        "payload_width", LaunchConfiguration("payload_width").perform(context))
    payload_height = _positive_text(
        "payload_height", LaunchConfiguration("payload_height").perform(context))
    # 默认尺寸就是原来的屏幕。不改时用原来的网格，避免用外框实心盒子把空隙填上。
    payload_shape = "box"
    if _near(payload_length, 0.008) and _near(payload_width, 0.485) and _near(payload_height, 0.676):
        payload_shape = "mesh"
    moveit_config = (
        MoveItConfigsBuilder("jxb", package_name="jxb_moveit_config")
        .robot_description(mappings={
            "payload": payload,
            "payload_shape": payload_shape,
            "payload_length": "%.6f" % payload_length,
            "payload_width": "%.6f" % payload_width,
            "payload_height": "%.6f" % payload_height,
        })
        .robot_description_kinematics(file_path="config/kinematics_pose.yaml")
        .to_moveit_configs()
    )
    humble_planning(moveit_config)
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
                "camera_hfov_deg": float(LaunchConfiguration("camera_hfov_deg").perform(context)),
                "camera_vfov_deg": float(LaunchConfiguration("camera_vfov_deg").perform(context)),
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
        DeclareLaunchArgument("payload", default_value="true",
                              description="true 安装原来的负载，false 只保留工具本体"),
        DeclareLaunchArgument("payload_length", default_value="0.008",
                              description="屏幕板厚，米。默认 0.008 时用原来的模型"),
        DeclareLaunchArgument("payload_width", default_value="0.485",
                              description="屏幕宽度，米。默认 0.485 时用原来的模型"),
        DeclareLaunchArgument("payload_height", default_value="0.676",
                              description="屏幕高度，米。默认 0.676 时用原来的模型"),
        DeclareLaunchArgument("camera_hfov_deg", default_value="70.0",
                              description="相机水平视场角，度"),
        DeclareLaunchArgument("camera_vfov_deg", default_value="55.0",
                              description="相机垂直视场角，度"),
        OpaqueFunction(function=launch_setup),
    ])
