#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""规划成功后，把轨迹上每个点的六个关节角打到终端。

MoveIt 和 can_plan_node 都把结果发到 /display_planned_path。
"""

import math

import rclpy
from moveit_msgs.msg import DisplayTrajectory
from rclpy.node import Node


JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]


def format_positions(names, positions):
    values = dict(zip(names, positions))
    columns = []
    for joint in JOINTS:
        if joint not in values:
            continue
        radian = values[joint]
        degree = math.degrees(radian)
        columns.append("%s=%7.2f 度 (%7.3f rad)" % (joint, degree, radian))
    return "  ".join(columns)


class PrintTrajectory(Node):
    def __init__(self):
        super().__init__("jxb_print_joint_trajectory")
        self.create_subscription(DisplayTrajectory, "/display_planned_path", self.on_plan, 10)
        self.get_logger().info("等待规划结果。按 Plan 之后，这里会打印 joint1 到 joint6 的角度。")

    def on_plan(self, msg):
        if not msg.trajectory:
            self.get_logger().warning("这次规划没有轨迹。")
            return
        for traj in msg.trajectory:
            joint_traj = traj.joint_trajectory
            names = list(joint_traj.joint_names)
            points = joint_traj.points
            self.get_logger().info("规划轨迹共 %d 个点，单位：度（括号内为弧度）" % len(points))
            for index, point in enumerate(points):
                seconds = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
                self.get_logger().info(
                    "  %02d  t=%6.3f s  %s" % (index, seconds, format_positions(names, point.positions))
                )


def main():
    rclpy.init()
    node = PrintTrajectory()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
