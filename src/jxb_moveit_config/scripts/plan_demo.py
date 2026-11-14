#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用 MoveIt 在关节空间规划，再交给 arm_controller 执行。

先启动下面其中一个：

  ros2 launch jxb_moveit_config demo.launch.py
  ros2 launch jxb_moveit_config gazebo_moveit.launch.py
"""

import time

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest, RobotState
from moveit_msgs.srv import GetMotionPlan
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
POSES = [
    ("ready", [0.5, -0.6, 0.3, 0.0, 0.0, 0.0]),
    ("side", [-0.8, -0.6, 0.3, 0.0, 0.0, 0.0]),
    ("home", [0.0, -0.7, 0.0, 0.0, 0.0, 0.0]),
]


class PlanDemo(Node):
    def __init__(self):
        super().__init__("jxb_plan_demo")
        self.latest = None
        self.create_subscription(JointState, "/joint_states", self._on_joint, 10)
        self.plan = self.create_client(GetMotionPlan, "/plan_kinematic_path")
        self.action = ActionClient(
            self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")

    def _on_joint(self, msg):
        self.latest = msg

    def wait_for_joints(self, timeout):
        start = time.time()
        while rclpy.ok() and time.time() - start < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            msg = self.latest
            if msg is None:
                continue
            values = dict(zip(msg.name, msg.position))
            if all(name in values for name in JOINTS):
                return [values[name] for name in JOINTS]
        raise RuntimeError("没有等到 /joint_states。请先启动 demo.launch.py 或 gazebo_moveit.launch.py。")

    def call(self, client, request, timeout):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError("规划服务不可用")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if future.result() is None:
            raise RuntimeError("规划服务没有返回")
        return future.result()

    def plan_joints(self, start, goal):
        state = RobotState()
        state.joint_state.name = list(JOINTS)
        state.joint_state.position = [float(value) for value in start]
        constraints = Constraints()
        for name, value in zip(JOINTS, goal):
            joint = JointConstraint()
            joint.joint_name = name
            joint.position = float(value)
            joint.tolerance_above = 0.02
            joint.tolerance_below = 0.02
            joint.weight = 1.0
            constraints.joint_constraints.append(joint)
        request = MotionPlanRequest()
        request.group_name = "arm"
        request.start_state = state
        request.goal_constraints.append(constraints)
        request.num_planning_attempts = 5
        request.allowed_planning_time = 10.0
        request.max_velocity_scaling_factor = 0.3
        request.max_acceleration_scaling_factor = 0.3
        call = GetMotionPlan.Request()
        call.motion_plan_request = request
        response = self.call(self.plan, call, 30.0)
        plan = response.motion_plan_response
        if plan.error_code.val != 1 or not plan.trajectory.joint_trajectory.points:
            raise RuntimeError("规划失败，MoveIt 错误码 %s" % plan.error_code.val)
        return plan.trajectory.joint_trajectory

    def execute(self, trajectory):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        if not self.action.wait_for_server(timeout_sec=30.0):
            raise RuntimeError("没有 /arm_controller/follow_joint_trajectory")
        send_future = self.action.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError("控制器拒绝了轨迹")
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=30.0)
        wrapped = result_future.result()
        if wrapped is None or wrapped.status != GoalStatus.STATUS_SUCCEEDED:
            status = None if wrapped is None else wrapped.status
            raise RuntimeError("执行失败，动作状态 %s" % status)


def main():
    rclpy.init()
    node = PlanDemo()
    try:
        start = node.wait_for_joints(60.0)
        for name, positions in POSES:
            node.get_logger().info("规划 %s" % name)
            trajectory = node.plan_joints(start, positions)
            node.execute(trajectory)
            start = list(positions)
            node.get_logger().info("到达 %s" % name)
        node.get_logger().info("规划示例结束，停在 home。")
    except RuntimeError as exc:
        node.get_logger().error("%s" % exc)
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(1)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
