"""只在 RViz 里规划并执行。使用 mock 关节，不启动 Gazebo。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

import os as _os
import sys as _sys

_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
from humble_planning import humble_planning


def generate_launch_description():
    moveit_config = humble_planning(
        MoveItConfigsBuilder("jxb", package_name="jxb_moveit_config").to_moveit_configs())
    controllers = os.path.join(
        get_package_share_directory("jxb_description"), "config", "ros2_controllers.yaml")
    rviz_config = os.path.join(
        get_package_share_directory("jxb_moveit_config"), "launch", "moveit.rviz")
    use_rviz = LaunchConfiguration("use_rviz")

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {
                "use_sim_time": False,
                "publish_robot_description_semantic": True,
                "allow_trajectory_execution": True,
                "moveit_manage_controllers": True,
            },
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_rviz", default_value="true"),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[moveit_config.robot_description, {"use_sim_time": False}],
        ),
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
        move_group,
        Node(
            package="jxb_moveit_config",
            executable="print_joint_trajectory.py",
            output="screen",
            parameters=[{"use_sim_time": False}],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_config],
            condition=IfCondition(use_rviz),
            parameters=[moveit_config.to_dict(), {"use_sim_time": False}],
        ),
    ])
