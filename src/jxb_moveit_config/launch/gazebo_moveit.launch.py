"""Gazebo 执行轨迹，RViz 里做规划。不要再单独开 display.launch.py。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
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
    share = get_package_share_directory("jxb_moveit_config")
    rviz_config = os.path.join(share, "launch", "moveit.rviz")
    use_rviz = LaunchConfiguration("use_rviz")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("jxb_gazebo"), "launch", "gazebo.launch.py")
        ),
        launch_arguments={
            "gui": LaunchConfiguration("gazebo_gui"),
            "paused": LaunchConfiguration("paused"),
            "use_rviz": "false",
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument("gazebo_gui", default_value="true"),
        DeclareLaunchArgument("paused", default_value="false"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        gazebo,
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            output="screen",
            parameters=[
                moveit_config.to_dict(),
                {
                    "use_sim_time": True,
                    "publish_robot_description_semantic": True,
                    "allow_trajectory_execution": True,
                    "moveit_manage_controllers": True,
                },
            ],
        ),
        Node(
            package="jxb_moveit_config",
            executable="print_joint_trajectory.py",
            output="screen",
            parameters=[{"use_sim_time": True}],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_config],
            condition=IfCondition(use_rviz),
            parameters=[moveit_config.to_dict(), {"use_sim_time": True}],
        ),
    ])
