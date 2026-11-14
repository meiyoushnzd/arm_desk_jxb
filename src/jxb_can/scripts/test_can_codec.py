#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""不依赖 ROS，核对角度和 CAN 字节布局。"""
from __future__ import print_function

import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import can_codec


def expect(condition, text):
    if not condition:
        raise AssertionError(text)


def main():
    centi = can_codec.rad_to_centi(math.radians(12.34))
    expect(centi == 1234, "12.34° 应编码为 1234，实际 %s" % centi)
    frame = can_codec.position_frame(0, centi, True)
    expect(can_codec.hex_bytes(frame) == "40 01 D2 04 00 00 00 00", can_codec.hex_bytes(frame))
    axis, enable, value = can_codec.parse_position_frame(frame)
    expect((axis, enable, value) == (0, True, 1234), (axis, enable, value))

    negative = can_codec.position_frame(0, can_codec.rad_to_centi(math.radians(-1.0)), True)
    expect(can_codec.hex_bytes(negative) == "40 01 9C FF 00 00 00 00", can_codec.hex_bytes(negative))

    axis6 = can_codec.position_frame(5, -2500, False)
    expect(can_codec.hex_bytes(axis6).startswith("45 00"), can_codec.hex_bytes(axis6))
    parsed = can_codec.parse_position_frame(axis6)
    expect(parsed == (5, False, -2500), parsed)

    flipped = can_codec.rad_to_centi(math.radians(12.34), sign=-1.0, offset_deg=10.0)
    expect(flipped == round(-12.34 * 100.0 + 1000.0), flipped)
    back = can_codec.centi_to_rad(flipped, sign=-1.0, offset_deg=10.0)
    expect(abs(math.degrees(back) - 12.34) < 0.01, back)

    mode = can_codec.mode_frame(can_codec.MODE_AUTO)
    expect(can_codec.hex_bytes(mode) == "20 00 00 00 00 00 00 00", can_codec.hex_bytes(mode))

    status = can_codec.parse_feedback(can_codec.status_frame(True, (True,) * 6))
    expect(status["work_ok"] and all(status["axis_ok"]), status)
    bad = can_codec.parse_feedback(can_codec.status_frame(False, (False,) * 6))
    expect(not bad["work_ok"] and not any(bad["axis_ok"]), bad)

    fault = can_codec.fault_frame(0x14, 0x04)
    parsed_fault = can_codec.parse_feedback(fault)
    expect(parsed_fault["code"] == 0x14 and parsed_fault["axis_mask"] == 0x04, parsed_fault)
    expect(can_codec.hex_bytes(fault).startswith("51 14 00 00 00 04"), can_codec.hex_bytes(fault))
    expect("轴2过流" in can_codec.fault_text(0x14) and "轴3过流" in can_codec.fault_text(0x14), can_codec.fault_text(0x14))

    feedback = can_codec.feedback_axis_frame(2, -150, 25)
    axis_msg = can_codec.parse_feedback(feedback)
    expect(axis_msg["axis"] == 2 and axis_msg["centi_deg"] == -150 and axis_msg["centi_vel"] == 25, axis_msg)
    expect(can_codec.hex_bytes(feedback).startswith("54"), can_codec.hex_bytes(feedback))

    mode_fb = can_codec.parse_feedback(can_codec.mode_feedback_frame(0))
    expect(mode_fb == {"kind": "mode", "mode": 0}, mode_fb)

    frames = [
        can_codec.plan_state_frame(1, 0, 3, 0),
        can_codec.plan_axes_14_frame(100, 200, 300, True),
        can_codec.plan_axes_23_frame(-10, 20, True),
        can_codec.plan_axes_56_frame(5, -6, True),
    ]
    expect(all(len(item) == 8 for item in frames), [len(item) for item in frames])
    expect(can_codec._as_ints(frames[1])[7] == 1, can_codec.hex_bytes(frames[1]))
    expect(can_codec._as_ints(frames[3])[7] == 1, can_codec.hex_bytes(frames[3]))
    joint4 = can_codec._as_ints(frames[1])
    stored = joint4[3] | (joint4[4] << 8)
    if stored >= 32768:
        stored -= 65536
    expect(stored == 200, stored)

    pos = bytearray([0x10, 0xC8, 0x00, 0x32, 0x00, 0x96, 0x00, 0x05])
    parsed_pos = can_codec.parse_perception(pos)
    expect(
        parsed_pos == {"kind": "target_pos", "x_mm": 200, "y_mm": 50, "z_mm": 150, "seq": 5},
        parsed_pos,
    )
    rpy = bytearray([0x13, 0x00, 0x00, 0xE8, 0x03, 0xC8, 0xDC, 0x05])
    parsed_rpy = can_codec.parse_perception(rpy)
    expect(
        parsed_rpy == {"kind": "target_rpy", "roll": 0, "pitch": 1000, "yaw": -9016, "seq": 5},
        parsed_rpy,
    )
    expect(
        can_codec.hex_bytes(can_codec.end_rpy_frame(0, 1000, -9000, 5)) == "5C 00 00 E8 03 D8 DC 05",
        can_codec.hex_bytes(can_codec.end_rpy_frame(0, 1000, -9000, 5)),
    )
    attr = can_codec.parse_perception(bytearray([0x14, 0x07, 0x05, 80, 0, 0, 0, 0]))
    expect(attr["position_valid"] and attr["orientation_valid"] and attr["execute"], attr)
    expect(attr["seq"] == 5 and attr["confidence"] == 80, attr)
    end = can_codec.end_position_frame(200, 50, 150, 5)
    expect(can_codec.hex_bytes(end) == "5B C8 00 32 00 96 00 05", can_codec.hex_bytes(end))
    packed = can_codec.pack_can_frame(0x210, frame)
    can_id, data = can_codec.unpack_can_frame(packed)
    expect(can_id == 0x210 and data == frame, (can_id, can_codec.hex_bytes(data)))

    try:
        can_codec.rad_to_centi(math.radians(400.0))
    except can_codec.CodecError:
        pass
    else:
        raise AssertionError("超范围角度应拒绝")
    print("can_codec 字节布局通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
