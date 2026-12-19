#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""展开 URDF，确认六个转动关节、ros2_control 和 tool0 都在。"""

import math
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory


EXPECTED_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]


def fail(message):
    print("失败: {0}".format(message))
    sys.exit(1)


def origin_of(element):
    origin = element.find("origin")
    xyz = [0.0, 0.0, 0.0]
    rpy = [0.0, 0.0, 0.0]
    if origin is not None:
        if "xyz" in origin.attrib:
            xyz = [float(v) for v in origin.attrib["xyz"].split()]
        if "rpy" in origin.attrib:
            rpy = [float(v) for v in origin.attrib["rpy"].split()]
    return xyz, rpy


def rpy_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def expand(model, use_gazebo):
    command = ["xacro", model]
    if use_gazebo:
        command.append("use_gazebo:=true")
        command.append("ros2_control_hardware_plugin:=gz_ros2_control/GazeboSimSystem")
    proc = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    stdout, stderr = proc.communicate()
    if proc.returncode != 0:
        sys.stderr.write(stderr.decode("utf-8", "replace"))
        fail("xacro 展开失败")
    return ET.fromstring(stdout)


def main():
    description = get_package_share_directory("jxb_description")
    model = os.path.join(description, "urdf", "jxb.urdf.xacro")
    root = expand(model, False)
    gazebo_root = expand(model, True)

    if root.attrib.get("name") != "jxb":
        fail("机器人名字应为 jxb，实际是 {0}".format(root.attrib.get("name")))

    links = {link.attrib["name"] for link in root.findall("link")}
    for name in ["world", "base_link", "tool0", "camera_link"] + ["link{0}".format(i) for i in range(1, 7)]:
        if name not in links:
            fail("缺少连杆 {0}".format(name))

    joints = {joint.attrib["name"]: joint for joint in root.findall("joint")}
    revolute = []
    for name in EXPECTED_JOINTS:
        joint = joints.get(name)
        if joint is None:
            fail("缺少关节 {0}".format(name))
        if joint.attrib.get("type") != "revolute":
            fail("{0} 应为 revolute".format(name))
        axis = joint.find("axis")
        limit = joint.find("limit")
        if axis is None or limit is None:
            fail("{0} 缺少 axis 或 limit".format(name))
        revolute.append(joint)

    if "tool0_fixed" not in joints or "base_fixed" not in joints:
        fail("缺少 base_fixed 或 tool0_fixed")
    if "camera_fixed" not in joints:
        fail("缺少 camera_fixed")

    hardware = root.find("ros2_control")
    if hardware is None:
        fail("缺少 ros2_control")
    plugin = hardware.find("hardware/plugin")
    if plugin is None or plugin.text != "mock_components/GenericSystem":
        fail("默认硬件插件应为 mock_components/GenericSystem")
    controlled = [joint.attrib.get("name") for joint in hardware.findall("joint")]
    if controlled != EXPECTED_JOINTS:
        fail("ros2_control 关节应为 joint1..joint6，实际是 {0}".format(controlled))
    for joint in hardware.findall("joint"):
        commands = [item.attrib.get("name") for item in joint.findall("command_interface")]
        if "position" not in commands:
            fail("{0} 缺少 position 指令接口".format(joint.attrib.get("name")))

    gazebo_hardware = gazebo_root.find("ros2_control/hardware/plugin")
    if gazebo_hardware is None or gazebo_hardware.text != "gz_ros2_control/GazeboSimSystem":
        fail("use_gazebo:=true 时硬件插件应为 gz_ros2_control/GazeboSimSystem")
    gz_plugin = None
    for gazebo in gazebo_root.findall("gazebo"):
        gz_plugin = gazebo.find("plugin")
        if gz_plugin is not None:
            break
    if gz_plugin is None or gz_plugin.attrib.get("filename") != "gz_ros2_control-system":
        fail("缺少 gz_ros2_control 插件")

    # 全零姿态：平移在父连杆系里，原点 rpy 会带动后面的连杆。
    position = [0.0, 0.0, 0.0]
    rotation = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    chain = ["base_fixed", "joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "tool0_fixed"]
    for name in chain:
        xyz, rpy = origin_of(joints[name])
        position = [
            position[i] + sum(rotation[i][k] * xyz[k] for k in range(3))
            for i in range(3)
        ]
        local = rpy_matrix(*rpy)
        rotation = tuple(
            tuple(sum(rotation[i][k] * local[k][j] for k in range(3)) for j in range(3))
            for i in range(3)
        )

    print("模型 jxb 展开成功")
    print("转动关节:")
    for joint in revolute:
        axis = joint.find("axis").attrib.get("xyz", "")
        limit = joint.find("limit")
        print("  {0:7s}  axis=({1})  limit=[{2}, {3}]".format(
            joint.attrib["name"], axis, limit.attrib.get("lower"), limit.attrib.get("upper")))
    print("全零姿态 tool0 位置 (米): x={0:.4f}  y={1:.4f}  z={2:.4f}".format(*position))
    print("末端坐标系: tool0")
    camera_xyz, _camera_rpy = origin_of(joints["camera_fixed"])
    print("相机相对轴 6 (米): x={0:.4f}  y={1:.4f}  z={2:.4f}".format(*camera_xyz))


if __name__ == "__main__":
    main()
