#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把一个空间点和姿态交给规划节点。

位置是 tool0 相对 base_link，单位米。
姿态是绕 base_link 固定轴 X、Y、Z 的转角，单位度。

先启动：

  ros2 launch jxb_can can_plan.launch.py

再执行：

  ros2 run jxb_can plan_pose.py -- 0.30 0.00 0.25 0 90 0
  ros2 run jxb_can plan_pose.py -- 0.30 0.00 0.25 0 90 0 --no-send
"""

import math
import sys

import rclpy
from jxb_can.srv import PlanPose
from rclpy.node import Node


def main():
    args = [item for item in sys.argv[1:] if not item.startswith("__") and item != "--"]
    send = True
    if "--no-send" in args:
        send = False
        args.remove("--no-send")
    if len(args) != 6:
        print("用法: plan_pose.py x y z roll pitch yaw [--no-send]", file=sys.stderr)
        print("位置单位米，姿态单位度。", file=sys.stderr)
        return 2
    x, y, z, roll, pitch, yaw = [float(item) for item in args]
    rclpy.init()
    node = Node("jxb_plan_pose")
    client = node.create_client(PlanPose, "/jxb_can/plan_pose")
    if not client.wait_for_service(timeout_sec=30.0):
        print("没有等到 /jxb_can/plan_pose", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        return 1
    request = PlanPose.Request()
    request.x = x
    request.y = y
    request.z = z
    request.roll = math.radians(roll)
    request.pitch = math.radians(pitch)
    request.yaw = math.radians(yaw)
    request.use_quaternion = False
    request.send = send
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=60.0)
    response = future.result()
    if response is None:
        print("规划服务没有返回", file=sys.stderr)
        code = 1
    else:
        print(response.message)
        if response.planned:
            print("度:     " + "  ".join("%7.2f" % item for item in response.joint_deg))
            print("0.01度: " + "  ".join("%7d" % item for item in response.joint_centi_deg))
        code = 0 if response.success else 1
    node.destroy_node()
    rclpy.shutdown()
    return code


if __name__ == "__main__":
    raise SystemExit(main())
