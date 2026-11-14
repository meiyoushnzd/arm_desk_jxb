"""gz-sim 里按关节位置运动。不要和 display.launch.py 同时开。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_setup(context, *_args, **_kwargs):
    description = get_package_share_directory("jxb_description")
    xacro_file = os.path.join(description, "urdf", "jxb.urdf.xacro")
    rviz_config = os.path.join(description, "rviz", "display.rviz")
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    paused = LaunchConfiguration("paused").perform(context).lower() == "true"

    gz_args = ["empty.sdf"]
    if not paused:
        gz_args.insert(0, "-r")
    if not gui:
        gz_args.insert(0, "-s")

    robot_description = ParameterValue(
        Command([
            "xacro ",
            xacro_file,
            " use_gazebo:=true",
            " ros2_control_hardware_plugin:=gz_ros2_control/GazeboSimSystem",
        ]),
        value_type=str,
    )
    controllers = os.path.join(description, "config", "ros2_controllers.yaml")
    resource_path = os.path.dirname(description)
    existing = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    if existing:
        resource_path = resource_path + os.pathsep + existing

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": " ".join(gz_args)}.items(),
    )
    robot_state = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
    )
    clock = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-name", "jxb", "-topic", "robot_description"],
        output="screen",
    )
    joint_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "60",
            "--param-file", controllers,
        ],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )
    arm_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm_controller",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "60",
            "--param-file", controllers,
        ],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    return [
        # VMware 的 Wayland 桌面里，Gazebo 的 OpenGL 窗口会不停闪。改走 XWayland。
        SetEnvironmentVariable("QT_QPA_PLATFORM", "xcb"),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", resource_path),
        gazebo,
        clock,
        robot_state,
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[joint_broadcaster])),
        RegisterEventHandler(OnProcessExit(target_action=joint_broadcaster, on_exit=[arm_controller])),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_config],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
            parameters=[{"use_sim_time": True}],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("paused", default_value="false"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        OpaqueFunction(function=_launch_setup),
    ])
