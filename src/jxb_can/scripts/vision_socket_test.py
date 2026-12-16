#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""连接规划节点的视觉套接字，发一条目标并打印回复。

默认只检查链路，不驱动机械臂：

  ros2 run jxb_can vision_socket_test.py

指定位姿并真正规划、驱动（手不要离开急停）：

  ros2 run jxb_can vision_socket_test.py -- --execute --x 364 --y 209 --z 480 --roll 0 --pitch 0 --yaw 0

位置单位是毫米，姿态单位是度，坐标系是 base_link。
"""
from __future__ import print_function

import argparse
import json
import socket
import sys
import time


def parse_args(argv):
    parser = argparse.ArgumentParser(description="测试机械臂视觉套接字。")
    parser.add_argument("--socket", default="/tmp/jxb_vision.sock", help="规划节点监听的套接字路径")
    parser.add_argument("--x", dest="x_mm", type=float, default=364.0)
    parser.add_argument("--y", dest="y_mm", type=float, default=209.0)
    parser.add_argument("--z", dest="z_mm", type=float, default=413.0)
    parser.add_argument("--roll", type=float, default=0.0)
    parser.add_argument("--pitch", type=float, default=0.0)
    parser.add_argument("--yaw", type=float, default=0.0)
    parser.add_argument("--seq", type=int, default=1)
    parser.add_argument("--execute", action="store_true", help="规划并驱动机械臂。不加这个参数只缓存")
    parser.add_argument("--timeout", type=float, default=20.0, help="等待一条回复的秒数")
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

    def close(self):
        try:
            self.sock.close()
        except socket.error:
            pass

    def send(self, payload):
        if isinstance(payload, str):
            text = payload
        else:
            text = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        self.sock.sendall((text.rstrip("\n") + "\n").encode("utf-8"))

    def read_type(self, kind, seq=None):
        deadline = time.time() + self.timeout
        while True:
            item = self._next(deadline)
            if item.get("type") != kind:
                continue
            if seq is not None and item.get("seq") != seq:
                continue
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
        print(text)
        if not isinstance(item, dict):
            raise RuntimeError("回复不是 JSON 对象")
        return item


def goal_of(args, execute):
    return {
        "seq": args.seq,
        "x_mm": args.x_mm,
        "y_mm": args.y_mm,
        "z_mm": args.z_mm,
        "roll": args.roll,
        "pitch": args.pitch,
        "yaw": args.yaw,
        "execute": 1 if execute else 0,
    }


def main(argv):
    args = parse_args(argv)
    if args.execute:
        print("将规划并驱动机械臂。手不要离开急停。", file=sys.stderr)
    try:
        client = Client(args.socket, args.timeout)
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 1
    try:
        state = client.read_type("state")
        if "fresh" not in state:
            print("状态帧缺少 fresh", file=sys.stderr)
            return 1
        if args.execute:
            client.send(goal_of(args, True))
            result = client.read_type("result", args.seq)
            if result.get("ok") != 1 or result.get("sent") != 1:
                print("未下发：%s" % result.get("message", ""), file=sys.stderr)
                return 1
            return 0
        client.send(goal_of(args, False))
        cached = client.read_type("result", args.seq)
        if cached.get("ok") != 1 or cached.get("sent") != 0:
            print("缓存回复不符合预期", file=sys.stderr)
            return 1
        client.send("{")
        rejected = client.read_type("result")
        if rejected.get("ok") != 0:
            print("非法 JSON 应被拒绝", file=sys.stderr)
            return 1
    except RuntimeError as exc:
        print(exc, file=sys.stderr)
        return 1
    finally:
        client.close()
    print("套接字测试通过，未驱动机械臂。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
