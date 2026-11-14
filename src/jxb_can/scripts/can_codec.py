#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""桌面机械臂 CAN 帧编解码。

位置和速度都是 int16，单位 0.01° 或 0.01°/s，小端。
自主模式位置指令走 CAN ID 0x210，帧头 0x40 到 0x45。
"""
from __future__ import division, print_function

import ctypes
import ctypes.util
import fcntl
import math
import os
import struct

ID_PERCEPTION = 0x100
ID_COMMAND = 0x110
ID_POSITION = 0x210
ID_FEEDBACK = 0x300
ID_DEVICE = 0x301
ID_TELEMETRY = 0x320

MODE_AUTO = 0
MODE_REMOTE = 1
MODE_DEBUG = 2

HEADER_TARGET_POS = 0x10
HEADER_TARGET_RPY = 0x13
HEADER_TARGET_ATTR = 0x14
HEADER_MODE = 0x20
HEADER_STATUS = 0x50
HEADER_FAULT = 0x51
HEADER_MODE_FB = 0x58
HEADER_DEVICE = 0x59
HEADER_END_POS = 0x5B
HEADER_END_RPY = 0x5C
HEADER_PLAN_STATE = 0xA0

JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]

FAULT_BITS = (
    (0x00000001, "轴1过流"),
    (0x00000002, "轴1过温"),
    (0x00000004, "轴2过流"),
    (0x00000008, "轴2过温"),
    (0x00000010, "轴3过流"),
    (0x00000020, "轴3过温"),
    (0x00000040, "轴4过流"),
    (0x00000080, "轴4过温"),
    (0x00000100, "轴5过流"),
    (0x00000200, "轴5过温"),
    (0x00000400, "轴6过流"),
    (0x00000800, "轴6过温"),
    (0x00001000, "编码器故障"),
    (0x00002000, "限位开关故障"),
)


class CodecError(ValueError):
    pass


def round_half_away(value):
    if value >= 0:
        return int(math.floor(value + 0.5))
    return int(math.ceil(value - 0.5))


def _as_ints(data):
    if not data:
        return []
    first = data[0]
    if isinstance(first, int) and not isinstance(first, bool):
        return [int(item) & 0xFF for item in data]
    return [ord(item) for item in data]


def to_bytes(values):
    values = [int(item) & 0xFF for item in values]
    if len(values) != 8:
        raise CodecError("CAN 数据必须是 8 字节，实际 %d" % len(values))
    return struct.pack("8B", *values)


def hex_bytes(data):
    return " ".join("%02X" % item for item in _as_ints(data))


def rad_to_centi(radian, sign=1.0, offset_deg=0.0):
    """URDF 弧度换成总线上的 0.01°。sign 只能是 +1 或 -1。"""
    can_deg = float(sign) * math.degrees(float(radian)) + float(offset_deg)
    centi = round_half_away(can_deg * 100.0)
    if centi < -32768 or centi > 32767:
        raise CodecError("角度超出 int16：%.3f°" % can_deg)
    return centi


def centi_to_rad(centi, sign=1.0, offset_deg=0.0):
    can_deg = int(centi) / 100.0
    urdf_deg = float(sign) * (can_deg - float(offset_deg))
    return math.radians(urdf_deg)


def centi_vel_to_rad(centi, sign=1.0):
    return float(sign) * math.radians(int(centi) / 100.0)


def mode_frame(mode):
    mode = int(mode)
    if mode < 0 or mode > 3:
        raise CodecError("控制模式只能是 0..3")
    return struct.pack("<BB6x", HEADER_MODE, mode)


def position_frame(axis, centi_deg, enable=True):
    axis = int(axis)
    centi_deg = int(centi_deg)
    if axis < 0 or axis > 5:
        raise CodecError("轴号必须是 0..5")
    if centi_deg < -32768 or centi_deg > 32767:
        raise CodecError("轴%d 角度编码超出 int16" % (axis + 1))
    enable_bit = 0x01 if enable else 0x00
    return struct.pack("<BBh4x", 0x40 + axis, enable_bit, centi_deg)


def parse_position_frame(data):
    raw = _as_ints(data)
    if len(raw) < 4:
        raise CodecError("位置帧太短")
    padded = (raw + [0] * 8)[:8]
    header, enable, centi = struct.unpack("<BBh", to_bytes(padded)[:4])
    if header < 0x40 or header > 0x45:
        raise CodecError("不是自主位置帧头 0x%02X" % header)
    return header - 0x40, bool(enable & 0x01), centi


def feedback_axis_frame(axis, centi_deg, centi_vel=0):
    axis = int(axis)
    if axis < 0 or axis > 5:
        raise CodecError("轴号必须是 0..5")
    return struct.pack("<Bhh3x", 0x52 + axis, int(centi_deg), int(centi_vel))


def status_frame(work_ok=True, axis_ok=None):
    if axis_ok is None:
        axis_ok = (True,) * 6
    bits = 0x01 if work_ok else 0x00
    for index, ok in enumerate(axis_ok):
        if ok:
            bits |= 1 << (index + 1)
    return struct.pack("<BB6x", HEADER_STATUS, bits)


def fault_frame(code=0, axis_mask=0):
    return struct.pack("<BIB2x", HEADER_FAULT, int(code) & 0xFFFFFFFF, int(axis_mask) & 0xFF)


def mode_feedback_frame(mode):
    return struct.pack("<BB6x", HEADER_MODE_FB, int(mode) & 0x03)


def plan_state_frame(state, error, seq, event):
    return struct.pack(
        "<BBBBB3x",
        HEADER_PLAN_STATE,
        int(state) & 0xFF,
        int(error) & 0xFF,
        int(seq) & 0xFF,
        int(event) & 0xFF,
    )


def plan_axes_14_frame(joint1, joint4_cmd, joint4_ik, enable=True):
    return struct.pack(
        "<BhhhB",
        0xA1,
        int(joint1),
        int(joint4_cmd),
        int(joint4_ik),
        0x01 if enable else 0x00,
    )


def plan_axes_23_frame(joint2, joint3, enable=True):
    return struct.pack("<BhhB2x", 0xA2, int(joint2), int(joint3), 0x01 if enable else 0x00)


def plan_axes_56_frame(joint5, joint6, enable=True):
    return struct.pack("<Bhh2xB", 0xA3, int(joint5), int(joint6), 0x01 if enable else 0x00)


def fault_text(code):
    code = int(code) & 0xFFFFFFFF
    if code == 0:
        return "无故障"
    names = [name for bit, name in FAULT_BITS if code & bit]
    known = 0
    for bit, _name in FAULT_BITS:
        known |= bit
    unknown = code & ~known
    if unknown:
        names.append("未知故障 0x%08X" % unknown)
    return "、".join(names)


def _clip_int16(value):
    value = int(value)
    if value > 32767:
        return 32767
    if value < -32768:
        return -32768
    return value


def parse_perception(data):
    """解析感知模块 0x100。无法识别时返回 None。"""
    raw = _as_ints(data)
    if len(raw) < 8:
        return None
    blob = to_bytes(raw[:8])
    header = raw[0]
    if header == HEADER_TARGET_POS:
        x_mm, y_mm, z_mm, seq = struct.unpack_from("<hhhB", blob, 1)
        return {"kind": "target_pos", "x_mm": x_mm, "y_mm": y_mm, "z_mm": z_mm, "seq": seq}
    if header == HEADER_TARGET_RPY:
        roll, pitch, yaw, seq = struct.unpack_from("<hhhB", blob, 1)
        return {
            "kind": "target_rpy",
            "roll": roll,
            "pitch": pitch,
            "yaw": yaw,
            "seq": seq,
        }
    if header == HEADER_TARGET_ATTR:
        flags = raw[1]
        return {
            "kind": "target_attr",
            "position_valid": bool(flags & 0x01),
            "orientation_valid": bool(flags & 0x02),
            "execute": bool(flags & 0x04),
            "seq": raw[2],
            "confidence": raw[3],
        }
    return None


def end_position_frame(x_mm, y_mm, z_mm, seq):
    return struct.pack(
        "<BhhhB",
        HEADER_END_POS,
        _clip_int16(x_mm),
        _clip_int16(y_mm),
        _clip_int16(z_mm),
        int(seq) & 0xFF,
    )


def end_rpy_frame(roll_centi, pitch_centi, yaw_centi, seq):
    return struct.pack(
        "<BhhhB",
        HEADER_END_RPY,
        _clip_int16(roll_centi),
        _clip_int16(pitch_centi),
        _clip_int16(yaw_centi),
        int(seq) & 0xFF,
    )


def device_frame(power, motion, link_ok, fault_latched=False):
    link = 0x01 if link_ok else 0x00
    if fault_latched:
        link |= 0x02
    return struct.pack("<BBBB4x", HEADER_DEVICE, int(power) & 0xFF, int(motion) & 0xFF, link)


def parse_feedback(data):
    """解析 0x300 的一帧。无法识别时返回 None。"""
    raw = _as_ints(data)
    if len(raw) < 8:
        return None
    blob = to_bytes(raw[:8])
    header = raw[0]
    if header == HEADER_STATUS:
        bits = raw[1]
        return {
            "kind": "status",
            "work_ok": bool(bits & 0x01),
            "axis_ok": tuple(bool(bits & (1 << (index + 1))) for index in range(6)),
        }
    if header == HEADER_FAULT:
        code, mask = struct.unpack_from("<IB", blob, 1)
        return {"kind": "fault", "code": code, "axis_mask": mask}
    if 0x52 <= header <= 0x57:
        pos, vel = struct.unpack_from("<hh", blob, 1)
        return {"kind": "axis", "axis": header - 0x52, "centi_deg": pos, "centi_vel": vel}
    if header == HEADER_MODE_FB:
        return {"kind": "mode", "mode": raw[1] & 0x03}
    return None


class _SockaddrCan(ctypes.Structure):
    _fields_ = [
        ("family", ctypes.c_ushort),
        ("ifindex", ctypes.c_int),
        ("rx_id", ctypes.c_uint32),
        ("tx_id", ctypes.c_uint32),
    ]


def bind_can_socket(sock, interface):
    """把套接字绑到 can0 这类接口。

    Melodic 的 Python 2 不认识 CAN 地址族，直接 bind(("can0",)) 会报 bad family。
    """
    name = interface if isinstance(interface, bytes) else interface.encode("ascii")
    query = struct.pack("16sI", name, 0)
    result = fcntl.ioctl(sock.fileno(), 0x8933, query)
    ifindex = struct.unpack("16sI", result)[1]
    if ifindex <= 0:
        raise OSError("找不到接口 %s" % interface)
    address = _SockaddrCan(29, ifindex, 0, 0)
    libc = ctypes.CDLL(ctypes.util.find_library("c"), use_errno=True)
    err = libc.bind(sock.fileno(), ctypes.byref(address), ctypes.sizeof(address))
    if err != 0:
        errno = ctypes.get_errno()
        raise OSError(errno, os.strerror(errno))


def pack_can_frame(can_id, data):
    payload = data if isinstance(data, bytes) else to_bytes(_as_ints(data))
    if len(payload) != 8:
        raise CodecError("CAN 数据必须是 8 字节")
    return struct.pack("=IB3x8s", int(can_id) & 0x7FF, 8, payload)


def unpack_can_frame(frame):
    if len(frame) < 16:
        raise CodecError("CAN 帧长度不足")
    can_id, _dlc, data = struct.unpack_from("=IB3x8s", frame)
    return can_id & 0x7FF, data
