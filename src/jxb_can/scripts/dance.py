#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""让机械臂按给定关节角连续跳舞。

每一拍带上六个电机角度。规划节点按这些角度规划，不再用逆解改轴角，
因此写死为 0 的轴会停住。六轴角度接近目标后，脚本再发下一拍。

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
import json
import math
import os
import socket
import subprocess
import sys
import time

# 模型正方向已经和箭头一致。
SIGN = (1, 1, 1, 1, 1, 1)
LIMITS = (
    (-94.0, 36.0),
    (-210.0, 0.0),
    (0.0, 190.0),
    (-210.0, 0.0),
    (-107.0, 94.0),
    (-94.0, 98.0),
)
BEATS = 12


def parse_args(argv):
    parser = argparse.ArgumentParser(description="按末端位姿让机械臂持续跳舞。")
    parser.add_argument("--socket", default="/tmp/jxb_vision.sock", help="规划节点的视觉套接字")
    parser.add_argument("--loops", type=int, default=0, help="循环几次。0 表示一直跳")
    parser.add_argument("--timeout", type=float, default=15.0, help="每一拍最多等待秒数")
    parser.add_argument("--pause", type=float, default=0.4, help="到位后停顿秒数")
    parser.add_argument("--dry-run", action="store_true", help="只打印位姿，不发送")
    return parser.parse_args(argv)


def beat_joints(index):
    """一个循环里的第 index 拍，单位度，已落在各轴包络内。"""
    angle = 2.0 * math.pi * (index % BEATS) / BEATS
    # 角度是电机角度，0 为照片中的姿态，正方向为箭头。
    # 轴1在 -30°～30°。轴2、轴4只往负方向小幅摆，轴3只往正方向小幅摆。轴6不动。
    joints = [
        30.0 * math.sin(angle),
        -8.0 - 6.0 * math.sin(angle),
        6.0 + 6.0 * math.sin(angle),
        -8.0 - 4.0 * math.cos(angle),
        10.0 * math.sin(angle),
        0.0,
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
        # PyKDL 的求解器不持有 chain。局部变量被回收后，下一次正解会报长度不匹配。
        self.tree = tree
        self.chain = chain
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


def joints_close(actual, target):
    if not isinstance(actual, list) or len(actual) != 6 or len(target) != 6:
        return False
    return all(abs(float(left) - float(right)) <= 1.0 for left, right in zip(actual, target))


class PlannerClient(object):
    def __init__(self, path):
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.settimeout(1.0)
        try:
            self.sock.connect(path)
        except socket.error as exc:
            raise RuntimeError("连不上 %s：%s。请先启动 can_plan.launch.py" % (path, exc))
        self.pending = b""

    def close(self):
        try:
            self.sock.close()
        except socket.error:
            pass

    def send_pose(self, pose, joints, seq):
        x_mm, y_mm, z_mm, roll, pitch, yaw = pose
        payload = {
            "seq": seq,
            "x_mm": round(x_mm, 1),
            "y_mm": round(y_mm, 1),
            "z_mm": round(z_mm, 1),
            "roll": round(roll, 2),
            "pitch": round(pitch, 2),
            "yaw": round(yaw, 2),
            "joint_deg": [round(item, 2) for item in joints],
            "execute": 1,
        }
        line = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        self.sock.sendall((line + "\n").encode("utf-8"))

    def wait_beat(self, seq, timeout):
        """先等这一拍的规划结果，再等状态帧里的六轴角度接近目标。"""
        deadline = time.time() + timeout
        target = None
        message = ""
        while True:
            item = self._next(deadline)
            if item is None:
                return ("timeout", message)
            if item.get("type") == "result" and item.get("seq") == seq:
                message = item.get("message") or ""
                if item.get("ok") != 1 or item.get("sent") != 1:
                    return ("error", message)
                target = item.get("joint_deg")
                continue
            if (
                target
                and item.get("type") == "state"
                and item.get("fresh") == 1
                and joints_close(item.get("joint_deg"), target)
            ):
                return ("ok", message)

    def _next(self, deadline):
        while b"\n" not in self.pending:
            remaining = deadline - time.time()
            if remaining <= 0:
                return None
            self.sock.settimeout(remaining)
            try:
                chunk = self.sock.recv(4096)
            except socket.timeout:
                return None
            if not chunk:
                raise RuntimeError("套接字已断开")
            self.pending += chunk
        raw, self.pending = self.pending.split(b"\n", 1)
        text = raw.decode("utf-8", "replace").strip()
        if not text:
            return self._next(deadline)
        try:
            item = json.loads(text)
        except ValueError:
            return self._next(deadline)
        if not isinstance(item, dict):
            return self._next(deadline)
        return item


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
        client = PlannerClient(args.socket)
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 1

    print("开始跳舞。套接字 %s 。Ctrl-C 停止。" % args.socket)
    seq = 1
    loops = 0
    try:
        while args.loops <= 0 or loops < args.loops:
            loops += 1
            print("---- 第 %d 遍 ----" % loops)
            for index, (joints, pose) in enumerate(poses):
                print("发送拍 %02d  序号 %d  %s" % (index + 1, seq, format_pose(pose)))
                client.send_pose(pose, joints, seq)
                result, message = client.wait_beat(seq, args.timeout)
                if result == "ok":
                    print("拍 %02d 到位" % (index + 1))
                elif result == "error":
                    print("拍 %02d 规划失败，跳过：%s" % (index + 1, message))
                else:
                    print("拍 %02d 等待超时，继续下一拍" % (index + 1))
                seq += 1
                time.sleep(args.pause)
    except KeyboardInterrupt:
        print("\n停止发送。当前这一拍会走完。")
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 1
    finally:
        client.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
