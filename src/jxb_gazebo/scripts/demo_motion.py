#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""向轨迹控制器发送几段关节目标。

控制器自己按时间插值。关节顺序 joint1 .. joint6，单位弧度。
姿态都在 geometry.xacro 的限位内。请先启动 gazebo.launch.py。
轨迹头时间戳留空，控制器从收到目标的时刻开始插值，仿真时间和墙上时间都能用。
"""

import time

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration


JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]

POSES = [
    ("零位", [0.0, -0.7, 0.0, 0.0, 0.0, 0.0]),
    ("前伸", [0.5, -0.6, 0.3, 0.0, 0.0, 0.0]),
    ("侧向", [-0.8, -0.6, 0.3, 0.0, 0.0, 0.0]),
    ("零位", [0.0, -0.7, 0.0, 0.0, 0.0, 0.0]),
]

DURATION = 5.0


class DemoMotion(Node):
    def __init__(self):
        super().__init__("jxb_demo_motion")
        self._latest = None
        self.create_subscription(JointState, "/joint_states", self._on_joint, 10)
        self._client = ActionClient(
            self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")

    def _on_joint(self, msg):
        self._latest = msg

    def wait_for_joints(self, timeout):
        start = time.time()
        while rclpy.ok() and time.time() - start < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            msg = self._latest
            if msg is not None and "joint1" in msg.name and len(msg.position) >= 6:
                return
        raise RuntimeError("超时：没有等到六个关节的 /joint_states。请先启动 gazebo.launch.py。")

    def move_to(self, name, positions):
        self.get_logger().info("前往 %s : %s" % (name, ["%.3f" % value for value in positions]))
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINTS)
        point = JointTrajectoryPoint()
        point.positions = [float(value) for value in positions]
        point.time_from_start = Duration(sec=int(DURATION), nanosec=0)
        goal.trajectory.points.append(point)
        send_future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=DURATION + 5.0)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError("轨迹被拒绝：%s" % name)
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=DURATION + 5.0)
        wrapped = result_future.result()
        if wrapped is None or wrapped.status != GoalStatus.STATUS_SUCCEEDED:
            status = None if wrapped is None else wrapped.status
            raise RuntimeError("轨迹没有到达 %s，动作状态 %s" % (name, status))


def main():
    rclpy.init()
    node = DemoMotion()
    try:
        node.wait_for_joints(90.0)
        node.get_logger().info("等待轨迹动作服务器...")
        if not node._client.wait_for_server(timeout_sec=30.0):
            raise RuntimeError(
                "超时：没有 /arm_controller/follow_joint_trajectory。请确认已启动 gazebo.launch.py。"
            )
        for name, positions in POSES:
            node.move_to(name, positions)
            # 等关节停稳再发下一段。仿真限位器在速度还没降下来时会拒绝立刻反向，轨迹会被判失败。
            time.sleep(1.0)
        node.get_logger().info("示例动作结束，停在 joint2=-0.7 rad。")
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
