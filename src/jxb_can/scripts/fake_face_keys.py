#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用键盘移动假人脸，模拟 RViz 里拖动。

规划节点已经启动后：

  ros2 run jxb_can fake_face_keys.py

没有 RViz 的真机也可以用。脚本按固定周期把人脸坐标发给套接字。
真机上会驱动机械臂，手不要离开急停。

按键：
  W / S 或 ↑ / ↓    前 / 后
  A / D 或 ← / →    左 / 右
  R / F             上 / 下
  + / -             加大 / 减小步长
  空格              打印当前坐标
  Q 或 Esc          停止跟踪并退出
"""
from __future__ import print_function

import argparse
import json
import math
import select
import socket
import sys
import termios
import time
import tty


HELP = """键盘模拟拖动假人脸
  W/S 或 ↑/↓   前/后
  A/D 或 ←/→   左/右
  R/F         上/下
  +/-         步长
  空格        显示坐标
  Q 或 Esc    停止并退出
人脸停住时也会继续发送，避免跟踪超时。
"""


def parse_args(argv):
    parser = argparse.ArgumentParser(description="用键盘移动假人脸，模拟拖动跟踪。")
    parser.add_argument("--socket", default="/tmp/jxb_vision.sock", help="规划节点的视觉套接字")
    parser.add_argument("--period", type=float, default=0.08, help="发送人脸的周期，秒")
    parser.add_argument("--step", type=float, default=20.0, help="每次按键移动的距离，毫米")
    parser.add_argument("--distance", type=float, default=700.0, help="起始人脸在相机前方的距离，毫米")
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
        self.latest_ack = None

    def close(self):
        try:
            self.sock.close()
        except socket.error:
            pass

    def send(self, payload):
        text = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        self.sock.sendall((text + "\n").encode("utf-8"))

    def _take_lines(self):
        while b"\n" in self.pending:
            raw, self.pending = self.pending.split(b"\n", 1)
            text = raw.decode("utf-8", "replace").strip()
            if not text:
                continue
            item = json.loads(text)
            if item.get("type") == "state":
                self.latest_state = item
            elif item.get("type") == "track_ack":
                self.latest_ack = item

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
            self._take_lines()
        return self.latest_state

    def drain(self):
        self.sock.setblocking(False)
        try:
            while True:
                try:
                    chunk = self.sock.recv(4096)
                except socket.error:
                    break
                if not chunk:
                    raise RuntimeError("套接字已断开")
                self.pending += chunk
        finally:
            self.sock.setblocking(True)
            self.sock.settimeout(self.timeout)
        self._take_lines()
        return self.latest_state


def wait_camera(client, timeout):
    deadline = time.time() + timeout
    while time.time() < deadline:
        state = client.pump(0.2)
        if state and state.get("fresh") == 1 and "cam_x_mm" in state:
            return state
    raise RuntimeError("没有收到带相机位置的状态。确认规划节点已启动，并且模型里有 camera_link。")


def face_in_front(state, distance_mm):
    yaw = math.radians(state.get("cam_yaw", 0.0))
    pitch = math.radians(state.get("cam_pitch", 0.0))
    roll = math.radians(state.get("cam_roll", 0.0))
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    # 与协议相同：先偏航，再俯仰，再滚转。相机 +X 是光轴。
    forward = (
        cy * cp,
        sy * cp,
        -sp,
    )
    distance_m = distance_mm / 1000.0
    return [
        state["cam_x_mm"] + forward[0] * distance_m * 1000.0,
        state["cam_y_mm"] + forward[1] * distance_m * 1000.0,
        state["cam_z_mm"] + forward[2] * distance_m * 1000.0,
    ]


def clamp_face(face):
    return [max(-2000.0, min(2000.0, value)) for value in face]


class Keyboard(object):
    def __init__(self):
        if not sys.stdin.isatty():
            raise RuntimeError("请在终端里运行，这样才能读取键盘。")
        self.fd = sys.stdin.fileno()
        self.old = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)

    def restore(self):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)

    def read_key(self, wait):
        ready, _, _ = select.select([sys.stdin], [], [], wait)
        if not ready:
            return None
        ch = sys.stdin.read(1)
        if ch != "\x1b":
            return ch
        ready, _, _ = select.select([sys.stdin], [], [], 0.03)
        if not ready:
            return "esc"
        second = sys.stdin.read(1)
        if second != "[":
            return "esc"
        ready, _, _ = select.select([sys.stdin], [], [], 0.03)
        if not ready:
            return "esc"
        third = sys.stdin.read(1)
        return {
            "A": "up",
            "B": "down",
            "C": "right",
            "D": "left",
        }.get(third, "esc")


def apply_key(key, face, step):
    if key in ("w", "W", "up"):
        face[0] += step
        return True
    if key in ("s", "S", "down"):
        face[0] -= step
        return True
    if key in ("a", "A", "left"):
        face[1] += step
        return True
    if key in ("d", "D", "right"):
        face[1] -= step
        return True
    if key in ("r", "R"):
        face[2] += step
        return True
    if key in ("f", "F"):
        face[2] -= step
        return True
    return False


def status_line(face, step, state, ack):
    look = ""
    fov = ""
    track = ""
    if state:
        if "look_err_deg" in state:
            look = " look=%.1f°" % float(state["look_err_deg"])
        if "face_in_fov" in state:
            fov = " fov=%d" % int(state["face_in_fov"])
        if "tracking" in state:
            track = " track=%d" % int(state["tracking"])
    if ack and ack.get("ok") == 0:
        track += " 拒绝:%s" % ack.get("message", "")
    return "人脸 mm  %.1f %.1f %.1f  步长 %.0f%s%s%s" % (
        face[0], face[1], face[2], step, look, fov, track
    )


def run(args):
    if args.period <= 0 or args.period > 0.1:
        raise RuntimeError("发送周期需要在 0 到 0.1 秒之间")
    if args.step <= 0:
        raise RuntimeError("步长需要大于 0")
    print("将按键盘移动假人脸并开始跟踪。真机上机械臂会动，手不要离开急停。", file=sys.stderr)
    print(HELP, file=sys.stderr)
    client = Client(args.socket, 5.0)
    keyboard = None
    seq = 1
    try:
        state = wait_camera(client, 5.0)
        face = clamp_face(face_in_front(state, args.distance))
        step = float(args.step)
        print(
            "起始相机 mm: %.1f %.1f %.1f  假人脸 mm: %.1f %.1f %.1f"
            % (
                state["cam_x_mm"], state["cam_y_mm"], state["cam_z_mm"],
                face[0], face[1], face[2],
            ),
            file=sys.stderr,
        )
        keyboard = Keyboard()
        running = True
        while running:
            key = keyboard.read_key(args.period)
            if key in ("q", "Q", "esc", "\x03"):
                running = False
                break
            if key in ("+", "="):
                step = min(100.0, step + 5.0)
            elif key in ("-", "_"):
                step = max(5.0, step - 5.0)
            elif key == " ":
                sys.stderr.write("\n" + status_line(face, step, client.latest_state, client.latest_ack) + "\n")
                sys.stderr.flush()
            elif key:
                if apply_key(key, face, step):
                    face = clamp_face(face)
            payload = {
                "type": "track",
                "seq": seq,
                "execute": 1,
                "lost": 0,
                "face_x_mm": round(face[0], 1),
                "face_y_mm": round(face[1], 1),
                "face_z_mm": round(face[2], 1),
            }
            client.send(payload)
            seq += 1
            client.drain()
            sys.stderr.write("\r" + status_line(face, step, client.latest_state, client.latest_ack) + "   ")
            sys.stderr.flush()
        sys.stderr.write("\n")
        client.send({"type": "track_stop", "seq": seq})
        client.pump(0.3)
        print("已停止跟踪。", file=sys.stderr)
    finally:
        if keyboard is not None:
            keyboard.restore()
        client.close()
    return 0


def main(argv):
    try:
        return run(parse_args(argv))
    except Exception as exc:
        print(str(exc), file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
