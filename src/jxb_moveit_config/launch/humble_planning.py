"""Humble 的 move_group 和当前开发机用的 MoveIt 不是同一套参数。

Humble 2.5 把 ompl.request_adapters 声明成一段字符串，插件名是
default_planner_request_adapters。更新的发行版用字符串列表，插件名是
default_planning_request_adapters / default_planning_response_adapters。
配置文件按新发行版写。只在 ROS_DISTRO=humble 时改写成 Humble 能加载的形式。
"""

import os

HUMBLE_REQUEST_ADAPTERS = " ".join([
    "default_planner_request_adapters/AddTimeOptimalParameterization",
    "default_planner_request_adapters/ResolveConstraintFrames",
    "default_planner_request_adapters/FixWorkspaceBounds",
    "default_planner_request_adapters/FixStartStateBounds",
    "default_planner_request_adapters/FixStartStateCollision",
    "default_planner_request_adapters/FixStartStatePathConstraints",
])


def humble_planning(moveit_config):
    if os.environ.get("ROS_DISTRO") != "humble":
        return moveit_config
    pipelines = getattr(moveit_config, "planning_pipelines", None)
    if not isinstance(pipelines, dict):
        return moveit_config
    ompl = pipelines.get("ompl")
    if not isinstance(ompl, dict):
        return moveit_config
    ompl["planning_plugin"] = "ompl_interface/OMPLPlanner"
    ompl.pop("planning_plugins", None)
    ompl.pop("response_adapters", None)
    ompl["request_adapters"] = HUMBLE_REQUEST_ADAPTERS
    print("Humble：ompl.request_adapters 已改成 move_group 2.5 要的字符串")
    return moveit_config
