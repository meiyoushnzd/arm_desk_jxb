#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""让机械臂在给定关节范围内连续换点。

六个轴都在 RANGES 里随机取点，发出去，等到反馈接近目标或超时，再换下一个点。
Ctrl-C 时给六个轴发使能 0，让机械臂停在当前角度。

先确认 can0 已经起来：

  sudo ./scripts/can0.sh up

再执行（一直循环，Ctrl-C 停止）：

  source /opt/ros/humble/setup.bash
  source ~/desk_jxb_2/install/setup.bash
  ros2 run jxb_can random_move.py

只走 5 个点：

  ros2 run jxb_can random_move.py -- --count 5

范围写在 RANGES 里，单位是度。
"""
from __future__ import print_function

import argparse
import random
import socket
import struct
import sys
import time

import can_codec

PF_CAN = 29
CAN_RAW = 1
SOL_CAN_RAW = 101
CAN_RAW_FILTER = 1

# (下限, 上限)，单位度。下标 0 到 5 依次是轴1到轴6。
RANGES = (
    (-20.0, 20.0),
    (0.0, 50.0),
    (-5.0, 30.0),
    (-20.0, 40.0),
    (-35.0, 35.0),
    (-40.0, 40.0),
)


def parse_args(argv):
    parser = argparse.ArgumentParser(description="在关节范围内随机换点，连续运动。")
    parser.add_argument("--interface", default="can0", help="SocketCAN 接口，默认 can0")
    parser.add_argument("--count", type=int, default=0, help="走几个点。0 表示一直走，直到 Ctrl-C")
    parser.add_argument("--timeout", type=float, default=12.0, help="每个点最多等待秒数")
    parser.add_argument("--tolerance", type=float, default=1.0, help="到位判定，单位度")
    parser.add_argument("--gap", type=float, default=0.002, help="六帧之间的间隔，单位秒")
    parser.add_argument("--seed", type=int, default=None, help="随机种子，便于重现同一串点")
    return parser.parse_args(argv)


def open_can(interface):
    sock = socket.socket(PF_CAN, socket.SOCK_RAW, CAN_RAW)
    can_codec.bind_can_socket(sock, interface)
    sock.settimeout(0.05)
    filt = struct.pack("=II", can_codec.ID_FEEDBACK, 0x7FF)
    sock.setsockopt(SOL_CAN_RAW, CAN_RAW_FILTER, filt)
    return sock


def send_frame(sock, can_id, data):
    sock.send(can_codec.pack_can_frame(can_id, data))


def poll(sock, state, seconds):
    deadline = time.time() + seconds
    while time.time() < deadline:
        try:
            frame = sock.recv(16)
        except socket.timeout:
            continue
        can_id, data = can_codec.unpack_can_frame(frame)
        if can_id != can_codec.ID_FEEDBACK:
            continue
        parsed = can_codec.parse_feedback(data)
        if parsed is None:
            continue
        now = time.time()
        kind = parsed["kind"]
        if kind == "axis":
            state["centi"][parsed["axis"]] = parsed["centi_deg"]
            state["seen"][parsed["axis"]] = now
        elif kind == "status":
            state["work_ok"] = parsed["work_ok"]
            state["axis_ok"] = parsed["axis_ok"]
            state["status_at"] = now
        elif kind == "fault":
            state["fault_code"] = parsed["code"]
            state["fault_mask"] = parsed["axis_mask"]
            state["fault_at"] = now
        elif kind == "mode":
            state["mode"] = parsed["mode"]


def fresh_state():
    return {
        "centi": [None] * 6,
        "seen": [None] * 6,
        "work_ok": None,
        "axis_ok": None,
        "status_at": None,
        "fault_code": None,
        "fault_mask": 0,
        "fault_at": None,
        "mode": None,
    }


def have_axes(state):
    return all(item is not None for item in state["centi"])


def axes_ok(state):
    axis_ok = state["axis_ok"]
    if axis_ok is None:
        return True
    return all(axis_ok)


def axis_fault(state):
    if state["fault_code"] in (None, 0):
        return False
    if state["fault_at"] is None:
        return False
    if time.time() - state["fault_at"] > 1.0:
        return False
    # 位0到位5是轴1到轴6，位7是系统故障。
    return (state["fault_mask"] & 0xBF) != 0


def sample_target(previous):
    for _ in range(50):
        centi = []
        for low, high in RANGES:
            centi.append(can_codec.round_half_away(random.uniform(low, high) * 100.0))
        if previous is None:
            return centi
        if max(abs(centi[i] - previous[i]) for i in range(6)) >= 300:
            return centi
    return centi


def format_centi(values):
    return "  ".join("%7.2f" % (item / 100.0) for item in values)


def send_target(sock, target, gap):
    for index, value in enumerate(target):
        send_frame(sock, can_codec.ID_POSITION, can_codec.position_frame(index, value, enable=True))
        if gap > 0:
            time.sleep(gap)


def hold(sock, state, gap):
    poll(sock, state, 0.3)
    for index, value in enumerate(state["centi"]):
        if value is None:
            continue
        send_frame(sock, can_codec.ID_POSITION, can_codec.position_frame(index, value, enable=False))
        if gap > 0:
            time.sleep(gap)


def wait_reached(sock, state, target, sent_at, timeout, tolerance):
    tol = can_codec.round_half_away(tolerance * 100.0)
    deadline = time.time() + timeout
    while time.time() < deadline:
        poll(sock, state, 0.2)
        if axis_fault(state) or not axes_ok(state):
            return "fault"
        ready = True
        for index in range(6):
            seen = state["seen"][index]
            value = state["centi"][index]
            if seen is None or seen < sent_at or value is None:
                ready = False
                break
            if abs(value - target[index]) > tol:
                ready = False
                break
        if ready:
            return "ok"
    return "timeout"


def main():
    argv = [item for item in sys.argv[1:] if not item.startswith("__")]
    args = parse_args(argv)
    if args.seed is not None:
        random.seed(args.seed)
    try:
        sock = open_can(args.interface)
    except (OSError, socket.error) as exc:
        print("打不开 %s：%s" % (args.interface, exc), file=sys.stderr)
        print("先执行：sudo ./scripts/can0.sh up", file=sys.stderr)
        return 1

    state = fresh_state()
    print("等待 0x300 六轴反馈……")
    poll(sock, state, 2.0)
    if not have_axes(state):
        print("2 秒内没有收齐六轴反馈，没有发送运动指令。", file=sys.stderr)
        return 1
    print("当前角度(度): " + format_centi(state["centi"]))
    if not axes_ok(state):
        print("六轴状态异常，没有发送运动指令。", file=sys.stderr)
        return 1

    send_frame(sock, can_codec.ID_COMMAND, can_codec.mode_frame(can_codec.MODE_AUTO))
    print("六轴开始换点。Ctrl-C 停止。")
    previous = None
    sent = 0
    try:
        while args.count <= 0 or sent < args.count:
            target = sample_target(previous)
            print("点 %d  目标(度): %s" % (sent + 1, format_centi(target)))
            sent_at = time.time()
            send_target(sock, target, args.gap)
            reached = wait_reached(sock, state, target, sent_at, args.timeout, args.tolerance)
            if reached == "ok":
                note = "到位"
            elif reached == "fault":
                note = "有轴报故障，停止"
            else:
                note = "超时，换下一点"
            print("点 %d  六轴反馈(度):    %s  %s" % (
                sent + 1,
                format_centi(state["centi"]),
                note,
            ))
            if reached == "fault":
                break
            previous = target
            sent += 1
    except KeyboardInterrupt:
        print("\n停止，六个轴改为保持。")
    finally:
        try:
            hold(sock, state, args.gap)
        except (OSError, socket.error) as exc:
            print("发送保持帧失败：%s" % exc, file=sys.stderr)
        sock.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
