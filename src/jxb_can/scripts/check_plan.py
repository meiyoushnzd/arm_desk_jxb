#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用模型里一个已知可达的关节角做正运动学，再规划回这个位姿。

不带 --send 时只检查逆解，不要求 CAN。
带 --send 时要求总线上已有机械臂反馈（真机或 fake_arm.py）。
"""

import sys

import rclpy
from jxb_can.srv import PlanPose
from moveit_msgs.srv import GetPositionFK
from rclpy.node import Node


READY = [0.5, -0.6, 0.3, 0.0, 0.0, 0.0]
JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]


def main():
    send = "--send" in sys.argv
    rclpy.init()
    node = Node("jxb_check_plan")
    fk = node.create_client(GetPositionFK, "/compute_fk")
    plan = node.create_client(PlanPose, "/jxb_can/plan_pose")
    if not fk.wait_for_service(timeout_sec=60.0) or not plan.wait_for_service(timeout_sec=60.0):
        print("没有等到 /compute_fk 或 /jxb_can/plan_pose")
        node.destroy_node()
        rclpy.shutdown()
        return 1
    request = GetPositionFK.Request()
    request.header.frame_id = "base_link"
    request.fk_link_names = ["tool0"]
    request.robot_state.joint_state.name = list(JOINTS)
    request.robot_state.joint_state.position = list(READY)
    future = fk.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=30.0)
    response = future.result()
    if response is None or response.error_code.val != 1 or not response.pose_stamped:
        code = None if response is None else response.error_code.val
        print("正运动学失败，错误码 %s" % code)
        node.destroy_node()
        rclpy.shutdown()
        return 1
    pose = response.pose_stamped[0].pose
    print("目标位置 m: %.4f %.4f %.4f" % (pose.position.x, pose.position.y, pose.position.z))
    call = PlanPose.Request()
    call.x = pose.position.x
    call.y = pose.position.y
    call.z = pose.position.z
    call.use_quaternion = True
    call.qx = pose.orientation.x
    call.qy = pose.orientation.y
    call.qz = pose.orientation.z
    call.qw = pose.orientation.w
    call.send = send
    planned_future = plan.call_async(call)
    rclpy.spin_until_future_complete(node, planned_future, timeout_sec=60.0)
    planned = planned_future.result()
    if planned is None:
        print("规划服务没有返回")
        node.destroy_node()
        rclpy.shutdown()
        return 1
    print(planned.message)
    if planned.planned:
        print("度: " + " ".join("%.2f" % item for item in planned.joint_deg))
        print("CENTI: " + " ".join(str(int(item)) for item in planned.joint_centi_deg))
    code = 0
    if not planned.success:
        code = 1
    elif send and not planned.sent:
        print("要求下发，但报文没有写到总线。")
        code = 1
    node.destroy_node()
    rclpy.shutdown()
    return code


if __name__ == "__main__":
    raise SystemExit(main())
