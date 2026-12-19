#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""没有视觉模块时，自测人脸跟踪。

只检查算法，不动机械臂：

  ros2 run jxb_can track_self_test.py -- --offline

规划节点已经启动后，用假人脸走套接字。默认 dry_run 只动模型：

  ros2 launch jxb_can can_plan.launch.py dry_run:=true use_rviz:=true payload:=false
  ros2 run jxb_can track_self_test.py -- --socket

带载模型把 payload 换成 true。实物上先确认周围没人，再加 --execute。
"""
from __future__ import print_function

import argparse
import json
import math
import socket
import sys
import time


def parse_args(argv):
    parser = argparse.ArgumentParser(description="没有视觉模块时自测人脸跟踪。")
    parser.add_argument("--offline", action="store_true", help="只跑运动学自检，不连套接字")
    parser.add_argument(
        "--socket",
        nargs="?",
        const="/tmp/jxb_vision.sock",
        default=None,
        help="联机自测。可省略路径，默认 /tmp/jxb_vision.sock",
    )
    parser.add_argument("--execute", action="store_true", help="联机时真正驱动。默认也会让 dry_run 模型动")
    parser.add_argument("--period", type=float, default=0.08, help="发送人脸的周期，秒")
    parser.add_argument("--seconds", type=float, default=8.0, help="联机自测时长，秒")
    parser.add_argument("--payload", action="store_true", help="离线自检使用带载相机位置")
    return parser.parse_args(argv)


class Client(object):
    def __init__(self, path, timeout):
        self.timeout = timeout
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.settimeout(timeout)
        try:
            self.sock.connect(path)
        except socket.error as exc:
            raise RuntimeError("连不上 %s：%s。请先启动 can_plan.launch.py" % (path, exc))
        self.pending = b""
        self.latest_state = None

    def close(self):
        try:
            self.sock.close()
        except socket.error:
            pass

    def send(self, payload):
        text = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        self.sock.sendall((text + "\n").encode("utf-8"))

    def pump(self, wait):
        deadline = time.time() + wait
        while time.time() < deadline:
            self.sock.settimeout(max(0.01, deadline - time.time()))
            try:
                chunk = self.sock.recv(4096)
            except socket.timeout:
                break
            if not chunk:
                raise RuntimeError("套接字已断开")
            self.pending += chunk
            while b"\n" in self.pending:
                raw, self.pending = self.pending.split(b"\n", 1)
                text = raw.decode("utf-8", "replace").strip()
                if not text:
                    continue
                item = json.loads(text)
                if item.get("type") == "state":
                    self.latest_state = item
                else:
                    print(text)
        return self.latest_state


def wait_camera(client, timeout):
    deadline = time.time() + timeout
    while time.time() < deadline:
        state = client.pump(0.2)
        if state and state.get("fresh") == 1 and "cam_x_mm" in state:
            return state
    raise RuntimeError("没有收到带相机位置的状态。确认规划节点已启动，并且模型里有 camera_link。")


def face_from_camera_state(state, forward_m, left_m, up_m):
    yaw = math.radians(state.get("cam_yaw", 0.0))
    pitch = math.radians(state.get("cam_pitch", 0.0))
    roll = math.radians(state.get("cam_roll", 0.0))
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    # 与协议相同：先偏航，再俯仰，再滚转。
    rotation = (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )
    offset = [
        rotation[row][0] * forward_m + rotation[row][1] * left_m + rotation[row][2] * up_m
        for row in range(3)
    ]
    return {
        "face_x_mm": state["cam_x_mm"] + offset[0] * 1000.0,
        "face_y_mm": state["cam_y_mm"] + offset[1] * 1000.0,
        "face_z_mm": state["cam_z_mm"] + offset[2] * 1000.0,
    }


def run_socket(args):
    path = args.socket if args.socket else "/tmp/jxb_vision.sock"
    if args.execute:
        print("将驱动机械臂跟踪假人脸。手不要离开急停。", file=sys.stderr)
    client = Client(path, 5.0)
    lost = 0
    samples = 0
    max_look = 0.0
    try:
        state = wait_camera(client, 5.0)
        print("起始相机 mm: %.1f %.1f %.1f" % (state["cam_x_mm"], state["cam_y_mm"], state["cam_z_mm"]))
        start = time.time()
        seq = 1
        origin = dict(state)
        while time.time() - start < args.seconds:
            t = time.time() - start
            face = face_from_camera_state(
                origin, 0.70, 0.12 * math.sin(0.8 * t), 0.04 * math.sin(0.5 * t))
            payload = {
                "type": "track",
                "seq": seq,
                "execute": 1,
                "lost": 0,
            }
            payload.update(face)
            client.send(payload)
            seq += 1
            client.pump(args.period)
            state = client.latest_state
            if not state or state.get("fresh") != 1:
                continue
            samples += 1
            look = float(state.get("look_err_deg", 0.0))
            max_look = max(max_look, look)
            in_fov = int(state.get("face_in_fov", 0))
            if samples > 8 and not in_fov:
                lost += 1
            print(
                "t=%.1f look=%.2f fov=%d track=%d cam=(%.1f,%.1f,%.1f) face=(%.1f,%.1f,%.1f)"
                % (
                    t, look, in_fov, int(state.get("tracking", 0)),
                    state.get("cam_x_mm", 0.0), state.get("cam_y_mm", 0.0), state.get("cam_z_mm", 0.0),
                    face["face_x_mm"], face["face_y_mm"], face["face_z_mm"],
                )
            )
        client.send({"type": "track_stop", "seq": seq})
        client.pump(0.3)
    finally:
        client.close()
    if samples < 5:
        print("收到的状态太少，自测失败", file=sys.stderr)
        return 1
    print("样本 %d，最大指向误差 %.2f°，离开视场 %d 次" % (samples, max_look, lost))
    if lost:
        print("跟踪过程中人脸离开了视场", file=sys.stderr)
        return 1
    print("联机自测通过：假人脸一直在视场里。")
    return 0


def main(argv):
    args = parse_args(argv)
    if args.socket is None or args.offline:
        import os
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import test_face_track
        return test_face_track.main()
    return run_socket(args)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
