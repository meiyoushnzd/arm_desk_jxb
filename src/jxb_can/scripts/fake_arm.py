#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""在虚拟 CAN 上假装机械臂，用来对规划节点做闭环。

  sudo ip link add dev vcan0 type vcan
  sudo ip link set vcan0 up
  ros2 run jxb_can fake_arm.py -- vcan0

每 100ms 发 0x300：状态、故障、六轴位置、模式。
收到 0x110/0x20 就改模式，收到 0x210 使能帧就记下该轴目标角。
"""
from __future__ import print_function

import os
import socket
import struct
import sys
import time

import can_codec

PF_CAN = 29
CAN_RAW = 1
SOL_CAN_RAW = 101
CAN_RAW_FILTER = 1


def main():
    interface = "vcan0"
    out_path = "/tmp/jxb_fake_targets.txt"
    args = [item for item in sys.argv[1:] if not item.startswith("__")]
    if args:
        interface = args[0]
    if len(args) > 1:
        out_path = args[1]
    sock = socket.socket(PF_CAN, socket.SOCK_RAW, CAN_RAW)
    can_codec.bind_can_socket(sock, interface)
    sock.settimeout(0.02)
    filt = struct.pack("=IIII", can_codec.ID_COMMAND, 0x7FF, can_codec.ID_POSITION, 0x7FF)
    sock.setsockopt(SOL_CAN_RAW, CAN_RAW_FILTER, filt)
    mode = can_codec.MODE_REMOTE
    targets = [0] * 6
    next_tx = time.time()
    print("假机械臂监听 %s，目标写到 %s" % (interface, out_path))
    while True:
        try:
            frame = sock.recv(16)
        except socket.timeout:
            frame = None
        if frame:
            can_id, data = can_codec.unpack_can_frame(frame)
            if can_id == can_codec.ID_COMMAND and can_codec._as_ints(data)[0] == can_codec.HEADER_MODE:
                mode = can_codec._as_ints(data)[1] & 0x03
                print("模式 -> %d" % mode)
            elif can_id == can_codec.ID_POSITION:
                axis, enable, centi = can_codec.parse_position_frame(data)
                if enable:
                    targets[axis] = centi
                    print("轴%d = %d (%.2f°)" % (axis + 1, centi, centi / 100.0))
                    with open(out_path, "w") as handle:
                        handle.write(" ".join(str(item) for item in targets) + "\n")
        now = time.time()
        if now >= next_tx:
            frames = [
                can_codec.status_frame(True, (True,) * 6),
                can_codec.fault_frame(0, 0),
            ]
            frames.extend(can_codec.feedback_axis_frame(axis, targets[axis], 0) for axis in range(6))
            frames.append(can_codec.mode_feedback_frame(mode))
            for data in frames:
                sock.send(can_codec.pack_can_frame(can_codec.ID_FEEDBACK, data))
            next_tx = now + 0.1


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        os._exit(0)
