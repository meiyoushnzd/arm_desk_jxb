#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""让机械臂按末端位姿连续跳舞。

每一拍是 tool0 在基座系下的位置和姿态。脚本把这一拍编成感知报文
0x100（0x10 位置、0x13 姿态、0x14 允许执行），发给已经运行的规划节点。
规划节点逆解后打印各轴角度，再经 0x210 驱动机械臂。

先另开终端启动规划：

  ros2 launch jxb_can can_plan.launch.py can_interface:=can0

再执行：

  ros2 run jxb_can dance.py

只跳 2 个循环：

  ros2 run jxb_can dance.py -- --loops 2

只打印位姿、不发送：

  ros2 run jxb_can dance.py -- --dry-run --loops 1

Ctrl-C 不再发下一拍。当前这一拍会走完。
"""
from __future__ import print_function

import argparse
import math
import os
import socket
import struct
import subprocess
import sys
import time

import can_codec

PF_CAN = 29
CAN_RAW = 1
SOL_CAN_RAW = 101
CAN_RAW_FILTER = 1

# 用户角度正方向。模型轴与它不一致的轴用 -1。
SIGN = (1, -1, 1, -1, 1, -1)
LIMITS = (
    (-53.0, 53.0),
    (30.0, 81.0),
    (-98.0, 21.0),
    (-34.0, 49.0),
    (-53.0, 53.0),
    (-91.0, 91.0),
)
BEATS = 12


def parse_args(argv):
    parser = argparse.ArgumentParser(description="按末端位姿让机械臂持续跳舞。")
    parser.add_argument("--interface", default="can0")
    parser.add_argument("--loops", type=int, default=0, help="循环几次。0 表示一直跳")
    parser.add_argument("--timeout", type=float, default=15.0, help="每一拍最多等待秒数")
    parser.add_argument("--pause", type=float, default=0.4, help="到位后停顿秒数")
    parser.add_argument("--dry-run", action="store_true", help="只打印位姿，不发送")
    return parser.parse_args(argv)


def clip_int16(value):
    value = int(round(value))
    if value > 32767:
        return 32767
    if value < -32768:
        return -32768
    return value


def beat_joints(index):
    """一个循环里的第 index 拍，单位度，已落在各轴包络内。"""
    angle = 2.0 * math.pi * (index % BEATS) / BEATS
    # 末端盘不能插进前臂，轴5保持小角度，其余轴做左右摆、起伏和腕部旋转。
    joints = [
        26.0 * math.sin(angle),
        48.0 + 14.0 * math.sin(2.0 * angle),
        -8.0 + 6.0 * math.sin(angle),
        8.0 + 8.0 * math.cos(angle),
        4.0 * math.sin(angle),
        45.0 * math.sin(2.0 * angle),
    ]
    for value, bounds in zip(joints, LIMITS):
        if value < bounds[0] - 1e-6 or value > bounds[1] + 1e-6:
            raise RuntimeError("舞步超出包络：%s" % joints)
    return joints


class Kinematics(object):
    def __init__(self):
        import PyKDL
        import tf_transformations as tft
        from ament_index_python.packages import get_package_share_directory
        from kdl_parser_py.urdf import treeFromUrdfModel
        from urdf_parser_py.urdf import URDF

        xacro_file = os.path.join(
            get_package_share_directory("jxb_description"), "urdf", "jxb.urdf.xacro")
        xml = subprocess.check_output(["xacro", xacro_file])
        if not isinstance(xml, str):
            xml = xml.decode("utf-8")
        robot = URDF.from_xml_string(xml)
        ok, tree = treeFromUrdfModel(robot)
        if not ok:
            raise RuntimeError("无法从 URDF 建立运动学链")
        chain = tree.getChain("base_link", "tool0")
        self.kdl = PyKDL
        self.tft = tft
        self.solver = PyKDL.ChainFkSolverPos_recursive(chain)

    def pose(self, user_deg):
        array = self.kdl.JntArray(6)
        for index, degree in enumerate(user_deg):
            array[index] = math.radians(SIGN[index] * degree)
        frame = self.kdl.Frame()
        if self.solver.JntToCart(array, frame) < 0:
            raise RuntimeError("正解失败")
        matrix = self.tft.identity_matrix()
        for row in range(3):
            for col in range(3):
                matrix[row][col] = frame.M[row, col]
        quat = self.tft.quaternion_from_matrix(matrix)
        yaw, pitch, roll = self.tft.euler_from_quaternion(quat, "szyx")
        return (
            frame.p[0] * 1000.0,
            frame.p[1] * 1000.0,
            frame.p[2] * 1000.0,
            math.degrees(roll),
            math.degrees(pitch),
            math.degrees(yaw),
        )


def format_pose(pose):
    return "位置 mm %7.1f %7.1f %7.1f   姿态 roll pitch yaw %6.1f %6.1f %6.1f" % pose


def send_pose(sock, pose, seq):
    x_mm, y_mm, z_mm, roll, pitch, yaw = pose
    frames = (
        struct.pack("<BhhhB", 0x10, clip_int16(x_mm), clip_int16(y_mm), clip_int16(z_mm), seq),
        struct.pack(
            "<BhhhB",
            0x13,
            clip_int16(roll * 100.0),
            clip_int16(pitch * 100.0),
            clip_int16(yaw * 100.0),
            seq,
        ),
        struct.pack("<BBBB4x", 0x14, 0x07, seq, 100),
    )
    for frame in frames:
        sock.send(can_codec.pack_can_frame(can_codec.ID_PERCEPTION, frame))
        time.sleep(0.002)


def open_can(interface):
    sock = socket.socket(PF_CAN, socket.SOCK_RAW, CAN_RAW)
    can_codec.bind_can_socket(sock, interface)
    sock.settimeout(0.05)
    filt = struct.pack("=II", can_codec.ID_DEVICE, 0x7FF)
    sock.setsockopt(SOL_CAN_RAW, CAN_RAW_FILTER, filt)
    return sock


def read_motion(sock, state, seconds):
    deadline = time.time() + seconds
    while time.time() < deadline:
        try:
            frame = sock.recv(16)
        except socket.timeout:
            continue
        can_id, data = can_codec.unpack_can_frame(frame)
        if can_id != can_codec.ID_DEVICE:
            continue
        raw = can_codec._as_ints(data)
        if not raw or raw[0] != 0x59:
            continue
        state["motion"] = raw[2]
        state["seen"] = time.time()


def wait_beat(sock, timeout):
    """等这一拍被规划并到位。刚发出去时总线上可能还是上一拍的失败状态。"""
    state = {"motion": None, "seen": None}
    started = time.time()
    deadline = started + timeout
    saw_work = False
    while time.time() < deadline:
        read_motion(sock, state, 0.2)
        if state["seen"] is None or state["seen"] < started + 0.15:
            continue
        motion = state["motion"]
        if motion in (1, 2):
            saw_work = True
        elif motion == 3 and saw_work:
            return "ok"
        elif motion == 4 and saw_work:
            return "error"
        elif motion == 4 and not saw_work and time.time() > started + 2.0:
            return "error"
    if state["motion"] is None:
        return "no-planner"
    return "timeout"


def main():
    argv = [item for item in sys.argv[1:] if not item.startswith("__")]
    args = parse_args(argv)
    kinematics = Kinematics()
    poses = []
    for index in range(BEATS):
        joints = beat_joints(index)
        poses.append((joints, kinematics.pose(joints)))
    print("一个循环 %d 拍。位置单位 mm，姿态单位度。" % BEATS)
    for index, (joints, pose) in enumerate(poses):
        print(
            "拍 %02d  轴 %s" % (index + 1, " ".join("%6.1f" % item for item in joints))
        )
        print("       %s" % format_pose(pose))
    if args.dry_run:
        print("dry-run，未发送。")
        return 0

    try:
        sock = open_can(args.interface)
    except (OSError, socket.error) as exc:
        print("打不开 %s：%s" % (args.interface, exc), file=sys.stderr)
        return 1

    print("开始跳舞。请确认 can_plan.launch 已在运行。Ctrl-C 停止。")
    seq = 1
    loops = 0
    try:
        while args.loops <= 0 or loops < args.loops:
            loops += 1
            print("---- 第 %d 遍 ----" % loops)
            for index, (_joints, pose) in enumerate(poses):
                print("发送拍 %02d  序号 %d  %s" % (index + 1, seq, format_pose(pose)))
                send_pose(sock, pose, seq)
                result = wait_beat(sock, args.timeout)
                if result == "ok":
                    print("拍 %02d 到位" % (index + 1))
                elif result == "error":
                    print("拍 %02d 规划失败，跳过" % (index + 1))
                elif result == "no-planner":
                    print("没有看到规划节点的 0x301/0x59。先运行 can_plan.launch。", file=sys.stderr)
                    return 1
                else:
                    print("拍 %02d 等待超时，继续下一拍" % (index + 1))
                seq = (seq + 1) & 0xFF
                if seq == 0:
                    seq = 1
                time.sleep(args.pause)
    except KeyboardInterrupt:
        print("\n停止发送。当前这一拍会走完。")
    finally:
        sock.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
