#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""按参数让末端走一步。先启动 can_plan.launch.py。

沿轴 6 移动，单位毫米。沿 X 走 40 毫米：

  ros2 run jxb_can move_tool.py -- --dx 40

绝对位置，六个数都要给：

  ros2 run jxb_can move_tool.py -- --x 300 --y 0 --z 500 --roll 0 --pitch 15 --yaw 0

回到零位。末端 mm 25.7 0.1 409，姿态(度) 0.04 0.14 -0.01：

  ros2 run jxb_can move_tool.py -- --home

只检查这条报文、不驱动：

  ros2 run jxb_can move_tool.py -- --home --no-send
"""
from __future__ import print_function

import argparse
import json
import socket
import sys
import time


def parse_args(argv):
    parser = argparse.ArgumentParser(description="给机械臂发一步末端目标。")
    parser.add_argument("--socket", default="/tmp/jxb_vision.sock", help="规划节点的视觉套接字")
    parser.add_argument("--dx", type=float, default=None, help="沿轴6的X移动的距离，毫米")
    parser.add_argument("--dy", type=float, default=None, help="沿轴6的Y移动的距离，毫米")
    parser.add_argument("--dz", type=float, default=None, help="沿轴6的Z移动的距离，毫米")
    parser.add_argument("--droll", type=float, default=None, help="滚转增量，度")
    parser.add_argument("--dpitch", type=float, default=None, help="俯仰增量，度")
    parser.add_argument("--dyaw", type=float, default=None, help="偏航增量，度")
    parser.add_argument("--x", type=float, default=None, help="绝对位置 X，毫米")
    parser.add_argument("--y", type=float, default=None, help="绝对位置 Y，毫米")
    parser.add_argument("--z", type=float, default=None, help="绝对位置 Z，毫米")
    parser.add_argument("--roll", type=float, default=None, help="绝对滚转，度")
    parser.add_argument("--pitch", type=float, default=None, help="绝对俯仰，度")
    parser.add_argument("--yaw", type=float, default=None, help="绝对偏航，度")
    parser.add_argument("--home", action="store_true", help="回到零位。规划节点使用固定末端，不用再给坐标")
    parser.add_argument("--seq", type=int, default=None, help="目标序号。省略时用当前时间，避免和上一条重复")
    parser.add_argument("--no-send", action="store_true", help="只发给规划节点检查，不驱动")
    parser.add_argument("--timeout", type=float, default=30.0, help="等待状态和规划结果的秒数")
    return parser.parse_args(argv)


def build_goal(args):
    delta_names = ("dx", "dy", "dz", "droll", "dpitch", "dyaw")
    absolute_names = ("x", "y", "z", "roll", "pitch", "yaw")
    delta = {name: getattr(args, name) for name in delta_names if getattr(args, name) is not None}
    absolute = {name: getattr(args, name) for name in absolute_names if getattr(args, name) is not None}
    if args.home and (delta or absolute):
        raise RuntimeError("回零不要和增量或绝对位置一起给")
    if delta and absolute:
        raise RuntimeError("增量和绝对位置不要同时给")
    if not args.home and not delta and not absolute:
        raise RuntimeError("要给增量（如 --dy 40）、完整绝对位置，或 --home")
    seq = args.seq
    if seq is None:
        seq = int(time.time() * 1000) % 2147483647
    if seq < 0 or seq > 2147483647:
        raise RuntimeError("seq 要在 0 到 2147483647 之间")
    goal = {"seq": seq, "execute": 0 if args.no_send else 1}
    if args.home:
        goal["home"] = 1
        return goal, False
    if delta:
        fields = {
            "dx": "dx_mm",
            "dy": "dy_mm",
            "dz": "dz_mm",
            "droll": "droll",
            "dpitch": "dpitch",
            "dyaw": "dyaw",
        }
        for name, value in delta.items():
            goal[fields[name]] = value
        return goal, True
    missing = [name for name in absolute_names if name not in absolute]
    if missing:
        raise RuntimeError("绝对位置六个参数都要给，还缺：%s" % " ".join("--" + name for name in missing))
    goal.update({
        "x_mm": absolute["x"],
        "y_mm": absolute["y"],
        "z_mm": absolute["z"],
        "roll": absolute["roll"],
        "pitch": absolute["pitch"],
        "yaw": absolute["yaw"],
    })
    return goal, False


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

    def close(self):
        try:
            self.sock.close()
        except socket.error:
            pass

    def send(self, payload):
        text = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        self.sock.sendall((text + "\n").encode("utf-8"))

    def read_until(self, accept):
        deadline = time.time() + self.timeout
        while True:
            item = self._next(deadline)
            if accept(item):
                return item

    def _next(self, deadline):
        while b"\n" not in self.pending:
            remaining = deadline - time.time()
            if remaining <= 0:
                raise RuntimeError("等待回复超时")
            self.sock.settimeout(remaining)
            try:
                chunk = self.sock.recv(4096)
            except socket.timeout:
                raise RuntimeError("等待回复超时")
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
            raise RuntimeError("回复不是 JSON：%s" % text)
        if not isinstance(item, dict):
            raise RuntimeError("回复不是 JSON 对象")
        return item


def succeeded(result, no_send):
    if result.get("ok") != 1:
        return False
    if no_send:
        return result.get("sent") == 0
    if result.get("sent") == 1:
        return True
    message = result.get("message", "")
    return "dry_run" in message and "没有执行" not in message


def main(argv):
    args = parse_args(argv)
    try:
        goal, relative = build_goal(args)
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 2
    if not args.no_send:
        print("将规划并驱动机械臂。手不要离开急停。", file=sys.stderr)
    try:
        client = Client(args.socket, args.timeout)
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 1
    try:
        state = client.read_until(
            lambda item: item.get("type") == "state" and item.get("fresh") == 1 and "x_mm" in item)
        print(
            "当前 mm: %.1f %.1f %.1f  姿态(度): %.2f %.2f %.2f"
            % (state["x_mm"], state["y_mm"], state["z_mm"], state["roll"], state["pitch"], state["yaw"])
        )
        if goal.get("home") == 1:
            print("回零 mm: 25.7 0.1 409.0  姿态(度): 0.04 0.14 -0.01")
        elif relative:
            print(
                "沿轴6移动 mm: %.1f %.1f %.1f  姿态(度): %.2f %.2f %.2f"
                % (
                    goal.get("dx_mm", 0.0), goal.get("dy_mm", 0.0), goal.get("dz_mm", 0.0),
                    goal.get("droll", 0.0), goal.get("dpitch", 0.0), goal.get("dyaw", 0.0),
                )
            )
        client.send(goal)
        result = client.read_until(
            lambda item: item.get("type") == "result" and item.get("seq") == goal["seq"])
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 1
    finally:
        client.close()
    print(json.dumps(result, ensure_ascii=False))
    if succeeded(result, args.no_send):
        return 0
    print(result.get("message", "未运动"), file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
