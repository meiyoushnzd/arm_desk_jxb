#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""给 tool0 的位置和姿态，规划 joint1..joint6，再按协议从 CAN 发出去。

总线：250 kbit/s，标准帧。CAN 只连接六个电机。
  0x110 / 0x20  切到自主模式
  0x210 / 0x40..0x45  六轴位置，int16，单位 0.01°，小端，字节 1 的 bit0 为使能
  0x300  读各轴反馈
  0x320  规划结果遥测，不驱动电机

视觉在同一台电脑上，不走 CAN。它连接 vision_socket（默认 /tmp/jxb_vision.sock），
一行一个 JSON 目标，并收到一行结果。规划节点同时按 100 ms 推送当前末端和六轴角度。

默认只下发规划终点的六个角度。机械臂自己的位置环负责从当前角走到目标角。
人脸跟踪走另一条周期指令：视觉连续发送人脸位置，本节点按固定周期改六轴，
让相机一直对着人脸。
"""

import json
import math
import os
import socket
import struct
import sys
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
import tf_transformations as tft
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped
from interactive_markers import InteractiveMarkerServer
from jxb_can.srv import PlanPose
from moveit_msgs.msg import (
    Constraints,
    DisplayTrajectory,
    JointConstraint,
    MotionPlanRequest,
    OrientationConstraint,
    PositionConstraint,
    RobotState,
)
from moveit_msgs.srv import GetMotionPlan, GetPositionFK
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Empty, Float64MultiArray, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, InteractiveMarkerFeedback, Marker

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import can_codec
import face_track
from can_codec import JOINTS


PF_CAN = 29
CAN_RAW = 1
SOL_CAN_RAW = 101
CAN_RAW_FILTER = 1

ERR_OK = 0
ERR_IK = 1
ERR_TIMEOUT = 2
ERR_MODE = 3
ERR_PARAM = 5

STATE_IK = 1
STATE_ERROR = 9
EVENT_IK = 0
EVENT_SEND = 1
EVENT_ERROR = 2

MODE_NAME = ("自主", "遥控", "调试", "保留")
VISION_SOCKET = "/tmp/jxb_vision.sock"


def _vision_number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError("%s 必须是数字" % name)
    number = float(value)
    if not is_finite(number):
        raise ValueError("%s 不是有限数字" % name)
    return number


def _vision_int(value, name):
    number = _vision_number(value, name)
    if not number.is_integer():
        raise ValueError("%s 必须是整数" % name)
    return int(number)


DELTA_KEYS = ("dx_mm", "dy_mm", "dz_mm", "droll", "dpitch", "dyaw")
ABS_KEYS = ("x_mm", "y_mm", "z_mm", "roll", "pitch", "yaw")
# 照片零位的末端。位置毫米，姿态度。客户端发 home=1 时用这一组，不再自带坐标。
HOME_POSE = {
    "x_mm": 25.7,
    "y_mm": 0.1,
    "z_mm": 409.0,
    "roll": 0.04,
    "pitch": 0.14,
    "yaw": -0.01,
}


def _wrap_deg(angle):
    return (float(angle) + 180.0) % 360.0 - 180.0


def _tool_axes(roll_deg, pitch_deg, yaw_deg):
    """轴 6 的三个方向在基座里的分量。列向量依次是 +X、+Y、+Z。"""
    quat = tft.quaternion_from_euler(
        math.radians(float(yaw_deg)),
        math.radians(float(pitch_deg)),
        math.radians(float(roll_deg)),
        "szyx",
    )
    matrix = tft.quaternion_matrix(quat)
    return tuple(tuple(matrix[row][col] for row in range(3)) for col in range(3))


def apply_pose_delta(current, delta):
    """dx、dy、dz 是沿轴 6 的 X、Y、Z 要走的距离。先在轴 6 下组成位移，再转到基座。"""
    axes = _tool_axes(current["roll"], current["pitch"], current["yaw"])

    def _distance(name):
        value = delta.get(name)
        return 0.0 if value is None else float(value)

    dx = _distance("dx_mm")
    dy = _distance("dy_mm")
    dz = _distance("dz_mm")
    shift = tuple(
        axes[0][row] * dx + axes[1][row] * dy + axes[2][row] * dz
        for row in range(3)
    )
    pose = {
        "x_mm": float(current["x_mm"]) + shift[0],
        "y_mm": float(current["y_mm"]) + shift[1],
        "z_mm": float(current["z_mm"]) + shift[2],
        "roll": _wrap_deg(float(current["roll"]) + float(delta["droll"])),
        "pitch": _wrap_deg(float(current["pitch"]) + float(delta["dpitch"])),
        "yaw": _wrap_deg(float(current["yaw"]) + float(delta["dyaw"])),
    }
    for name in ("x_mm", "y_mm", "z_mm"):
        if abs(pose[name]) > 2000.0:
            raise ValueError("轴6位移转到基座后 %s 超出 ±2000 毫米" % name)
    return pose


def parse_vision_track(payload):
    if not isinstance(payload, dict):
        raise ValueError("目标必须是一个 JSON 对象")
    kind = payload.get("type")
    seq = _vision_int(payload.get("seq"), "seq")
    if seq < 0 or seq > 2147483647:
        raise ValueError("seq 超出范围")
    if kind == "track_stop":
        return {"kind": "track_stop", "seq": seq, "execute": 0}
    if "execute" not in payload:
        raise ValueError("缺少 execute，1 才开始跟踪")
    execute = _vision_int(payload.get("execute"), "execute")
    if execute not in (0, 1):
        raise ValueError("execute 只能是 0 或 1")
    lost = payload.get("lost", 0)
    if isinstance(lost, bool):
        raise ValueError("lost 只能是 0 或 1")
    lost = _vision_int(lost, "lost")
    if lost not in (0, 1):
        raise ValueError("lost 只能是 0 或 1")
    hold = payload.get("hold_distance_mm")
    if hold is not None:
        hold = _vision_number(hold, "hold_distance_mm")
        if hold < 50.0 or hold > 2000.0:
            raise ValueError("hold_distance_mm 应在 50～2000 毫米")
    return {
        "kind": "track",
        "seq": seq,
        "execute": execute,
        "lost": lost,
        "hold_distance_mm": hold,
        "raw": payload,
    }


def parse_vision_goal(payload):
    """视觉套接字的一行目标。姿态单位是度，位置单位是毫米。

    带 dx_mm 等字段时是增量，由规划节点加到当前末端位姿上。
    不带这些字段时，x_mm 等仍是基座下的绝对位姿。
    home 为 1 时用固定零位，客户端不用再写坐标。
    """
    if not isinstance(payload, dict):
        raise ValueError("目标必须是一个 JSON 对象")
    seq = _vision_int(payload.get("seq"), "seq")
    if seq < 0 or seq > 2147483647:
        raise ValueError("seq 超出范围")
    if "execute" not in payload:
        raise ValueError("缺少 execute，1 才规划并驱动")
    execute = _vision_int(payload.get("execute"), "execute")
    if execute not in (0, 1):
        raise ValueError("execute 只能是 0 或 1")
    has_delta = any(key in payload for key in DELTA_KEYS)
    has_absolute = any(key in payload for key in ABS_KEYS)
    has_home = "home" in payload
    joint_deg = _parse_joint_deg(payload)
    if has_home:
        home = _vision_int(payload.get("home"), "home")
        if home != 1:
            raise ValueError("home 只能是 1")
        if has_delta or has_absolute or joint_deg is not None:
            raise ValueError("回零不要和位置、增量或 joint_deg 写在同一条里")
        goal = {
            "seq": seq,
            "relative": False,
            "home": 1,
            "execute": execute,
            "joint_deg": None,
        }
        goal.update(HOME_POSE)
        return goal
    if has_delta and has_absolute:
        raise ValueError("增量和绝对位置不要写在同一条里")
    if has_delta:
        if joint_deg is not None:
            raise ValueError("增量和 joint_deg 不要写在同一条里")
        delta = {}
        for name in ("dx_mm", "dy_mm", "dz_mm"):
            if name not in payload or payload[name] is None:
                delta[name] = None
                continue
            delta[name] = _vision_number(payload.get(name), name)
            if abs(delta[name]) > 2000.0:
                raise ValueError("%s 单位是毫米，超出 ±2000" % name)
        for name in ("droll", "dpitch", "dyaw"):
            delta[name] = _vision_number(payload.get(name, 0), name)
            if abs(delta[name]) > 360.0:
                raise ValueError("%s 单位是度，超出 ±360" % name)
        return {
            "seq": seq,
            "relative": True,
            "delta": delta,
            "execute": execute,
            "joint_deg": None,
        }
    if not has_absolute:
        raise ValueError("缺少位置。绝对位置用 x_mm，增量用 dx_mm，回零用 home")
    x_mm = _vision_number(payload.get("x_mm"), "x_mm")
    y_mm = _vision_number(payload.get("y_mm"), "y_mm")
    z_mm = _vision_number(payload.get("z_mm"), "z_mm")
    for name, number in (("x_mm", x_mm), ("y_mm", y_mm), ("z_mm", z_mm)):
        if abs(number) > 2000.0:
            raise ValueError("%s 单位是毫米，超出 ±2000" % name)
    roll = _vision_number(payload.get("roll"), "roll")
    pitch = _vision_number(payload.get("pitch"), "pitch")
    yaw = _vision_number(payload.get("yaw"), "yaw")
    for name, number in (("roll", roll), ("pitch", pitch), ("yaw", yaw)):
        if abs(number) > 360.0:
            raise ValueError("%s 单位是度，超出 ±360" % name)
    return {
        "seq": seq,
        "relative": False,
        "x_mm": x_mm,
        "y_mm": y_mm,
        "z_mm": z_mm,
        "roll": roll,
        "pitch": pitch,
        "yaw": yaw,
        "execute": execute,
        "joint_deg": joint_deg,
    }


def _parse_joint_deg(payload):
    if "joint_deg" not in payload or payload["joint_deg"] is None:
        return None
    raw = payload["joint_deg"]
    if not isinstance(raw, list) or len(raw) != 6:
        raise ValueError("joint_deg 必须是 6 个数")
    joint_deg = []
    for index, item in enumerate(raw):
        number = _vision_number(item, "joint_deg[%d]" % index)
        if abs(number) > 360.0:
            raise ValueError("joint_deg[%d] 超出 ±360" % index)
        joint_deg.append(number)
    return joint_deg


def vision_line(payload):
    return json.dumps(payload, ensure_ascii=False, separators=(",", ":"))


class VisionServer(object):
    """本机字节流。一行为一个 JSON，回复也是一行。"""

    def __init__(self, path, on_goal, on_state, log):
        self.path = path
        self.on_goal = on_goal
        self.on_state = on_state
        self.log = log
        self.stop = threading.Event()
        self.write_lock = threading.Lock()
        self.client_lock = threading.Lock()
        self.client = None
        self.client_thread = None
        parent = os.path.dirname(path)
        if parent and not os.path.isdir(parent):
            raise RuntimeError("套接字目录不存在：%s" % parent)
        if os.path.exists(path):
            os.unlink(path)
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.bind(path)
        os.chmod(path, 0o666)
        self.sock.listen(1)
        self.sock.settimeout(0.5)
        self.accept_thread = threading.Thread(target=self._accept_loop)
        self.accept_thread.daemon = True
        self.accept_thread.start()
        self.state_thread = threading.Thread(target=self._state_loop)
        self.state_thread.daemon = True
        self.state_thread.start()

    def close(self):
        self.stop.set()
        self._drop(self._current())
        try:
            self.sock.close()
        except socket.error:
            pass
        if os.path.exists(self.path):
            try:
                os.unlink(self.path)
            except OSError:
                pass

    def _current(self):
        with self.client_lock:
            return self.client

    def _accept_loop(self):
        while not self.stop.is_set():
            try:
                conn, _addr = self.sock.accept()
            except socket.timeout:
                continue
            except socket.error:
                if self.stop.is_set():
                    return
                continue
            self._replace(conn)

    def _replace(self, conn):
        conn.settimeout(1.0)
        with self.client_lock:
            old = self.client
            self.client = conn
        if old is not None:
            self._shutdown(old)
        self.log("视觉套接字已连接")
        thread = threading.Thread(target=self._read_loop, args=(conn,))
        thread.daemon = True
        with self.client_lock:
            self.client_thread = thread
        thread.start()

    def _drop(self, conn):
        if conn is None:
            return
        with self.client_lock:
            if self.client is conn:
                self.client = None
        self._shutdown(conn)

    def _shutdown(self, conn):
        try:
            conn.shutdown(socket.SHUT_RDWR)
        except socket.error:
            pass
        try:
            conn.close()
        except socket.error:
            pass

    def _send(self, conn, text):
        data = (text.rstrip("\n") + "\n").encode("utf-8")
        with self.write_lock:
            conn.sendall(data)

    def _state_loop(self):
        while not self.stop.wait(0.1):
            conn = self._current()
            if conn is None:
                continue
            try:
                self._send(conn, vision_line(self.on_state()))
            except (socket.error, OSError, TypeError, ValueError):
                self._drop(conn)

    def _read_loop(self, conn):
        pending = b""
        while not self.stop.is_set():
            try:
                chunk = conn.recv(4096)
            except socket.timeout:
                continue
            except socket.error:
                break
            if not chunk:
                break
            pending += chunk
            if len(pending) > 65536:
                self._reply(conn, self._error(None, "一行过长"))
                pending = b""
                continue
            while b"\n" in pending:
                raw, pending = pending.split(b"\n", 1)
                if not raw.strip():
                    continue
                self._reply(conn, self.reply_for(raw))
        self._drop(conn)
        self.log("视觉套接字已断开")

    def _reply(self, conn, text):
        try:
            self._send(conn, text)
        except (socket.error, OSError):
            self._drop(conn)

    def reply_for(self, raw):
        try:
            text = raw.decode("utf-8")
        except UnicodeError:
            return self._error(None, "不是 UTF-8")
        try:
            payload = json.loads(text)
        except ValueError:
            return self._error(None, "不是一行 JSON")
        seq = payload.get("seq") if isinstance(payload, dict) else None
        if isinstance(seq, bool) or not isinstance(seq, (int, float)):
            seq = None
        elif isinstance(seq, float) and not seq.is_integer():
            seq = None
        else:
            seq = int(seq)
        try:
            if isinstance(payload, dict) and payload.get("type") in ("track", "track_stop"):
                goal = parse_vision_track(payload)
            else:
                goal = parse_vision_goal(payload)
                goal["kind"] = "pose"
        except ValueError as exc:
            if isinstance(payload, dict) and payload.get("type") in ("track", "track_stop"):
                return vision_line({
                    "type": "track_ack",
                    "seq": seq,
                    "ok": 0,
                    "sent": 0,
                    "tracking": 0,
                    "joint_deg": [],
                    "message": str(exc),
                })
            return self._error(seq, str(exc))
        try:
            result = self.on_goal(goal)
        except Exception as exc:
            return self._error(goal["seq"], "规划异常：%s" % exc)
        if goal.get("kind") in ("track", "track_stop"):
            payload = {"type": "track_ack"}
        else:
            payload = {"type": "result"}
        payload.update(result)
        return vision_line(payload)

    def _error(self, seq, message):
        return vision_line({
            "type": "result",
            "seq": seq,
            "ok": 0,
            "sent": 0,
            "joint_deg": [],
            "message": message,
        })

LATCH = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
)
# arm_controller 的 ~/joint_trajectory 是 BEST_EFFORT、深度 1。
STREAM = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.VOLATILE,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
)


def _deg(value):
    return value * math.pi / 180.0


FALLBACK_LIMITS = {
    "joint1": (_deg(-94.0), _deg(36.0)),
    "joint2": (_deg(-210.0), _deg(1.0)),
    "joint3": (_deg(-1.0), _deg(190.0)),
    "joint4": (_deg(-210.0), _deg(1.0)),
    "joint5": (_deg(-107.0), _deg(94.0)),
    "joint6": (_deg(-94.0), _deg(98.0)),
}


def load_limits(urdf_xml):
    limits = dict(FALLBACK_LIMITS)
    if not urdf_xml:
        return limits
    try:
        root = ET.fromstring(urdf_xml)
    except ET.ParseError:
        return limits
    for joint in root.findall("joint"):
        name = joint.get("name")
        tag = joint.find("limit")
        if name not in limits or tag is None:
            continue
        limits[name] = (float(tag.get("lower")), float(tag.get("upper")))
    return limits


def is_finite(value):
    value = float(value)
    return not math.isnan(value) and not math.isinf(value)


def quat_angle(left, right):
    dot = abs(left[0] * right[0] + left[1] * right[1] + left[2] * right[2] + left[3] * right[3])
    if dot > 1.0:
        dot = 1.0
    return 2.0 * math.acos(dot)


def format_deg(values):
    return ", ".join("%7.2f" % item for item in values)


def duration_from_msg(msg):
    return Duration(nanoseconds=int(msg.sec) * 1000000000 + int(msg.nanosec))


class CanLink(object):
    def __init__(self, interface):
        self.interface = interface
        self.sock = socket.socket(PF_CAN, socket.SOCK_RAW, CAN_RAW)
        can_codec.bind_can_socket(self.sock, interface)
        self.sock.settimeout(0.2)
        feedback = struct.pack(
            "=IIII",
            can_codec.ID_FEEDBACK,
            0x7FF,
            can_codec.ID_PERCEPTION,
            0x7FF,
        )
        self.filter_error = None
        try:
            self.sock.setsockopt(SOL_CAN_RAW, CAN_RAW_FILTER, feedback)
        except socket.error as exc:
            self.filter_error = exc
        self.lock = threading.Lock()

    def send(self, can_id, data):
        frame = can_codec.pack_can_frame(can_id, data)
        with self.lock:
            self.sock.send(frame)

    def recv(self):
        try:
            frame = self.sock.recv(16)
        except socket.timeout:
            return None
        return can_codec.unpack_can_frame(frame)

    def close(self):
        try:
            self.sock.close()
        except socket.error:
            pass


class ArmState(object):
    def __init__(self):
        self.lock = threading.Lock()
        self.centi = [None] * 6
        self.vel = [None] * 6
        self.axis_stamp = [None] * 6
        self.work_ok = None
        self.axis_ok = (True,) * 6
        self.status_stamp = None
        self.fault_code = 0
        self.fault_mask = 0
        self.fault_stamp = None
        self.mode = None
        self.mode_stamp = None

    def update(self, parsed, stamp):
        with self.lock:
            kind = parsed["kind"]
            if kind == "axis":
                index = parsed["axis"]
                self.centi[index] = parsed["centi_deg"]
                self.vel[index] = parsed["centi_vel"]
                self.axis_stamp[index] = stamp
            elif kind == "status":
                self.work_ok = parsed["work_ok"]
                self.axis_ok = parsed["axis_ok"]
                self.status_stamp = stamp
            elif kind == "fault":
                self.fault_code = parsed["code"]
                self.fault_mask = parsed["axis_mask"]
                self.fault_stamp = stamp
            elif kind == "mode":
                self.mode = parsed["mode"]
                self.mode_stamp = stamp

    def snapshot(self):
        with self.lock:
            return {
                "centi": list(self.centi),
                "vel": list(self.vel),
                "axis_stamp": list(self.axis_stamp),
                "work_ok": self.work_ok,
                "axis_ok": self.axis_ok,
                "status_stamp": self.status_stamp,
                "fault_code": self.fault_code,
                "fault_mask": self.fault_mask,
                "fault_stamp": self.fault_stamp,
                "mode": self.mode,
                "mode_stamp": self.mode_stamp,
            }


class PosePlanner(Node):
    def __init__(self):
        super().__init__("jxb_can")
        self.group = ReentrantCallbackGroup()
        self.declare_parameter("dry_run", False)
        self.declare_parameter("can_interface", "can0")
        self.declare_parameter("require_feedback", True)
        self.declare_parameter("require_mode_feedback", True)
        self.declare_parameter("mode_timeout", 1.0)
        self.declare_parameter("feedback_timeout", 0.4)
        self.declare_parameter("publish_telemetry", True)
        self.declare_parameter("stream_waypoints", False)
        self.declare_parameter("velocity_scale", 0.2)
        self.declare_parameter("position_tolerance", 0.005)
        self.declare_parameter("orientation_tolerance", 0.05)
        self.declare_parameter("planning_time", 10.0)
        self.declare_parameter("max_delta_deg", 0.0)
        self.declare_parameter("frame_gap", 0.002)
        self.declare_parameter("joint_sign", [1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
        self.declare_parameter("joint_offset_deg", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter("robot_description", "")
        self.declare_parameter("vision_socket", VISION_SOCKET)
        self.declare_parameter("camera_hfov_deg", 70.0)
        self.declare_parameter("camera_vfov_deg", 55.0)
        self.declare_parameter("track_period", 0.05)
        self.declare_parameter("track_timeout", 0.35)
        self.declare_parameter("track_hold_timeout", 0.80)

        self.dry_run = bool(self.get_parameter("dry_run").value)
        self.interface = str(self.get_parameter("can_interface").value)
        self.require_feedback = bool(self.get_parameter("require_feedback").value)
        self.require_mode_feedback = bool(self.get_parameter("require_mode_feedback").value)
        self.mode_timeout = float(self.get_parameter("mode_timeout").value)
        self.feedback_timeout = float(self.get_parameter("feedback_timeout").value)
        self.publish_telemetry = bool(self.get_parameter("publish_telemetry").value)
        self.stream_waypoints = bool(self.get_parameter("stream_waypoints").value)
        self.velocity_scale = float(self.get_parameter("velocity_scale").value)
        self.position_tolerance = float(self.get_parameter("position_tolerance").value)
        self.orientation_tolerance = float(self.get_parameter("orientation_tolerance").value)
        self.planning_time = float(self.get_parameter("planning_time").value)
        self.max_delta_deg = float(self.get_parameter("max_delta_deg").value)
        self.frame_gap = float(self.get_parameter("frame_gap").value)
        self.signs = self._six_floats("joint_sign")
        self.offsets = self._six_floats("joint_offset_deg")
        for sign in self.signs:
            if abs(abs(sign) - 1.0) > 1e-6:
                raise RuntimeError("joint_sign 每一项只能是 1 或 -1")
        self.limits = load_limits(str(self.get_parameter("robot_description").value))
        self.arm = ArmState()
        self.can = None
        self.stop = threading.Event()
        self.recv_thread = None
        self.plan_lock = threading.Lock()
        self.plan_client = None
        self.fk_client = None
        self.moveit_ready = False
        self.seq = 0
        self.groups = {}
        self.groups_lock = threading.Lock()
        self.accepted_seq = None
        self.cached_seq = None
        self.submit_lock = threading.Lock()
        self.plan_pending = None
        self.plan_running = False
        self.motion_state = 0
        self.link_ok = False
        self.link_stamp = 0.0
        self.command_centi = None
        self.pose_seq = 0
        self.vision_seq = None
        self.vision_state = {"type": "state", "fresh": 0}
        self.vision_state_lock = threading.Lock()
        self.vision = None
        self.fk_solver = None
        self._kdl = None
        self.tracker = None
        self.track_lock = threading.Lock()
        self.tracking = False
        self.track_face = None
        self.track_stamp = 0.0
        self.track_hold_m = None
        self.track_seq = None
        self.track_auto = False
        self.track_info = {}
        self.track_lost = False
        self.track_source = None
        self.marker_dragging = False
        self.face_marker_xyz = None
        self.face_server = None
        self.camera_hfov_deg = float(self.get_parameter("camera_hfov_deg").value)
        self.camera_vfov_deg = float(self.get_parameter("camera_vfov_deg").value)
        self.track_period = float(self.get_parameter("track_period").value)
        self.track_timeout = float(self.get_parameter("track_timeout").value)
        self.track_hold_timeout = float(self.get_parameter("track_hold_timeout").value)
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.shown_joints = [0.0] * 6
        self.shown_lock = threading.Lock()
        self.follow_client = None
        self.model_traj_pub = None
        self.deg_pub = self.create_publisher(Float64MultiArray, "/jxb/planned_joints_deg", LATCH)
        self.traj_pub = self.create_publisher(JointTrajectory, "/jxb/planned_trajectory", LATCH)
        self.display_pub = self.create_publisher(DisplayTrajectory, "/display_planned_path", LATCH)
        self.rviz_goal_pub = self.create_publisher(Empty, "/rviz/moveit/update_goal_state", 10)
        self.rviz_start_pub = self.create_publisher(Empty, "/rviz/moveit/update_start_state", 10)
        self.status_pub = self.create_publisher(String, "/jxb/can_status", 10)
        if not self.dry_run:
            try:
                self.can = CanLink(self.interface)
            except (socket.error, OSError, IOError) as exc:
                self.get_logger().error(
                    "打不开 %s：%s。只规划、不发报文时加上 dry_run:=true" % (self.interface, exc))
                raise
            if self.can.filter_error is not None:
                self.get_logger().warning("CAN 过滤未生效，仍接收全部帧：%s" % self.can.filter_error)
            self.recv_thread = threading.Thread(target=self._recv_loop)
            self.recv_thread.daemon = True
            self.recv_thread.start()
            self.get_logger().info(
                "CAN %s 已打开。波特率需为 250 kbit/s。位置指令 0x210，反馈 0x300。" % self.interface)
        else:
            self.get_logger().info("dry_run：不打开 CAN。模型会动，本应发出的 CAN 指令只打印、不发送。")
            self.follow_client = ActionClient(
                self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
            # 跟踪每 50 ms 更新一次目标。动作接口会为每条短轨迹建一个 goal，
            # 连续运行会把 ros2_control 的堆打坏。话题接口直接替换当前轨迹。
            self.model_traj_pub = self.create_publisher(
                JointTrajectory, "/arm_controller/joint_trajectory", STREAM)
            self.create_subscription(
                JointState, "/joint_states", self._remember_joints, 10, callback_group=self.group)
        self.create_service(PlanPose, "~/plan_pose", self.handle_plan, callback_group=self.group)
        self.create_subscription(
            PoseStamped, "~/target_pose", self.handle_topic, 1, callback_group=self.group)
        self._init_fk()
        vision_path = str(self.get_parameter("vision_socket").value).strip()
        if vision_path:
            self.vision = VisionServer(
                vision_path, self.on_vision_goal, self.vision_state_payload, self.get_logger().info)
            self.get_logger().info("视觉套接字：%s" % vision_path)
        self.create_timer(0.05, self.publish_joints, callback_group=self.group)
        self.create_timer(0.1, self.publish_end_pose, callback_group=self.group)
        self.create_timer(0.5, self.publish_status, callback_group=self.group)
        self.create_timer(max(self.track_period, 0.02), self.track_cycle, callback_group=self.group)
        self.create_timer(0.2, self._ensure_face_marker, callback_group=self.group)
        self.get_logger().info("服务已就绪：/jxb_can/plan_pose")

    def _six_floats(self, name):
        values = list(self.get_parameter(name).value)
        if len(values) != 6:
            raise RuntimeError("%s 需要 6 个数" % name)
        return [float(item) for item in values]

    def close(self):
        self.stop.set()
        if self.vision is not None:
            self.vision.close()
        if self.recv_thread is not None:
            self.recv_thread.join(1.0)
        if self.can is not None:
            self.can.close()

    def _recv_loop(self):
        while not self.stop.is_set() and rclpy.ok():
            try:
                packet = self.can.recv()
            except socket.error as exc:
                self.get_logger().error("读 CAN 失败：%s" % exc)
                time.sleep(0.2)
                continue
            if packet is None:
                continue
            can_id, data = packet
            if can_id == can_codec.ID_PERCEPTION:
                parsed = can_codec.parse_perception(data)
                if parsed is not None:
                    self._on_perception(parsed)
                continue
            if can_id != can_codec.ID_FEEDBACK:
                continue
            parsed = can_codec.parse_feedback(data)
            if parsed is None:
                continue
            self.arm.update(parsed, self.get_clock().now())

    def _remember_joints(self, message):
        index = {name: i for i, name in enumerate(message.name)}
        if any(name not in index for name in JOINTS):
            return
        positions = [float(message.position[index[name]]) for name in JOINTS]
        with self.shown_lock:
            self.shown_joints = positions

    def play_on_model(self, trajectory):
        if self.follow_client is None or not trajectory.points:
            return False
        if not self.follow_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().warning("仿真控制器还没就绪，模型臂不会走到目标。请用 dry_run:=true 重新启动。")
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory
        accepted = threading.Event()
        send = self.follow_client.send_goal_async(goal)
        send.add_done_callback(lambda _future: accepted.set())
        if not accepted.wait(5.0):
            self.get_logger().warning("仿真控制器没有接受轨迹。")
            return False
        handle = send.result()
        if handle is None or not handle.accepted:
            self.get_logger().warning("仿真控制器拒绝了这条轨迹。")
            return False
        last = trajectory.points[-1].time_from_start
        timeout = last.sec + last.nanosec * 1e-9 + 2.0
        finished = threading.Event()
        result = handle.get_result_async()
        result.add_done_callback(lambda _future: finished.set())
        if not finished.wait(max(timeout, 2.0)):
            self.get_logger().warning("模型臂还没走完，轨迹超时。")
            return False
        self._sync_rviz_query()
        return True

    def publish_joints(self):
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(JOINTS)
        snap = self.arm.snapshot()
        if self._feedback_fresh(snap):
            message.position = [
                can_codec.centi_to_rad(snap["centi"][i], self.signs[i], self.offsets[i]) for i in range(6)
            ]
            message.velocity = [
                can_codec.centi_vel_to_rad(snap["vel"][i] or 0, self.signs[i]) for i in range(6)
            ]
        else:
            return
        self.joint_pub.publish(message)

    def publish_status(self):
        snap = self.arm.snapshot()
        if self.dry_run:
            text = "dry_run，未连接 CAN"
        elif not self._feedback_fresh(snap):
            text = "等待 0x300 六轴反馈"
        else:
            degs = [snap["centi"][i] / 100.0 for i in range(6)]
            mode = snap["mode"]
            mode_text = MODE_NAME[mode] if mode is not None and 0 <= mode < 4 else "未知"
            text = "模式=%s 故障=%s 角度(度)=%s" % (
                mode_text,
                can_codec.fault_text(snap["fault_code"]),
                format_deg(degs),
            )
        message = String()
        message.data = text
        self.status_pub.publish(message)

    def _age(self, now, stamp):
        if stamp is None:
            return 1e9
        return (now - stamp).nanoseconds / 1e9

    def _feedback_fresh(self, snap, now=None):
        now = now or self.get_clock().now()
        for stamp in snap["axis_stamp"]:
            if self._age(now, stamp) > self.feedback_timeout:
                return False
        return True

    def call_service(self, client, request, timeout_sec):
        if not client.wait_for_service(timeout_sec=timeout_sec):
            raise RuntimeError("服务不可用")
        future = client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _future: done.set())
        if not done.wait(timeout_sec):
            raise RuntimeError("服务调用超时")
        exception = future.exception()
        if exception is not None:
            raise exception
        return future.result()

    def ensure_moveit(self):
        if self.moveit_ready:
            return
        self.get_logger().info("正在连接 MoveIt，组 arm，末端 tool0")
        plan_client = self.create_client(
            GetMotionPlan, "/plan_kinematic_path", callback_group=self.group)
        fk_client = self.create_client(GetPositionFK, "/compute_fk", callback_group=self.group)
        if not plan_client.wait_for_service(timeout_sec=30.0) or not fk_client.wait_for_service(timeout_sec=30.0):
            raise RuntimeError("30 秒内没有连上 MoveIt。请确认 move_group 已启动。")
        self.plan_client = plan_client
        self.fk_client = fk_client
        self.moveit_ready = True

    def _init_fk(self):
        try:
            import PyKDL
            from kdl_parser_py.urdf import treeFromUrdfModel
            from urdf_parser_py.urdf import URDF
        except ImportError as exc:
            self.get_logger().warning("没有 KDL，末端位姿不反馈：%s" % exc)
            return
        xml = str(self.get_parameter("robot_description").value)
        if not xml:
            self.get_logger().warning("没有 robot_description，末端位姿不反馈。")
            return
        robot = URDF.from_xml_string(xml)
        ok, tree = treeFromUrdfModel(robot)
        if not ok:
            self.get_logger().warning("URDF 运动学链建立失败，末端位姿不反馈。")
            return
        chain = tree.getChain("base_link", "tool0")
        # PyKDL 的求解器不持有 chain，必须留住，否则后续正解会失败。
        self._kdl_tree = tree
        self._kdl_chain = chain
        self._kdl = PyKDL
        self.fk_solver = PyKDL.ChainFkSolverPos_recursive(chain)
        try:
            self.tracker = face_track.FaceTracker(
                xml,
                hfov_deg=self.camera_hfov_deg,
                vfov_deg=self.camera_vfov_deg,
            )
            self.get_logger().info(
                "人脸跟踪已就绪。相机视场 %.0f° x %.0f°。"
                % (self.camera_hfov_deg, self.camera_vfov_deg)
            )
        except Exception as exc:
            self.tracker = None
            self.get_logger().warning("人脸跟踪未就绪：%s" % exc)

    def _on_perception(self, parsed):
        now = time.time()
        seq = int(parsed["seq"])
        ready = None
        with self.groups_lock:
            group = self.groups.get(seq)
            if group is None or now - group["born"] > 0.3:
                group = {"born": now, "pos": None, "rpy": None, "attr": None}
                self.groups[seq] = group
            kind = parsed["kind"]
            if kind == "target_pos":
                group["pos"] = parsed
            elif kind == "target_rpy":
                group["rpy"] = parsed
            elif kind == "target_attr":
                group["attr"] = parsed
            for key in list(self.groups.keys()):
                if key != seq and now - self.groups[key]["born"] > 1.0:
                    del self.groups[key]
            attr = group["attr"]
            complete = group["pos"] is not None and group["rpy"] is not None and attr is not None
            if not complete:
                return
            self.link_ok = True
            self.link_stamp = now
            if not (attr["position_valid"] and attr["orientation_valid"]):
                return
            if not attr["execute"]:
                if self.cached_seq != seq:
                    self.cached_seq = seq
                    self.get_logger().info("感知序号 %d 已缓存，允许执行为 0，不运动。" % seq)
                return
            if self.accepted_seq == seq:
                return
            self.accepted_seq = seq
            ready = (group["pos"], group["rpy"], seq)
        if ready is not None:
            self._submit_plan(ready)

    def _submit_plan(self, ready):
        with self.submit_lock:
            self.plan_pending = ready
            if self.plan_running:
                return
            self.plan_running = True
        thread = threading.Thread(target=self._plan_loop)
        thread.daemon = True
        thread.start()

    def _plan_loop(self):
        while rclpy.ok() and not self.stop.is_set():
            with self.submit_lock:
                ready = self.plan_pending
                self.plan_pending = None
                if ready is None:
                    self.plan_running = False
                    return
            pos, rpy, seq = ready
            pose = Pose()
            pose.position.x = pos["x_mm"] / 1000.0
            pose.position.y = pos["y_mm"] / 1000.0
            pose.position.z = pos["z_mm"] / 1000.0
            quat = tft.quaternion_from_euler(
                math.radians(rpy["yaw"] / 100.0),
                math.radians(rpy["pitch"] / 100.0),
                math.radians(rpy["roll"] / 100.0),
                "szyx",
            )
            pose.orientation.x = quat[0]
            pose.orientation.y = quat[1]
            pose.orientation.z = quat[2]
            pose.orientation.w = quat[3]
            self.motion_state = 1
            self.get_logger().info(
                "感知序号 %d 位置 mm：%d, %d, %d  姿态 roll pitch yaw(度)：%.2f, %.2f, %.2f"
                % (
                    seq,
                    pos["x_mm"],
                    pos["y_mm"],
                    pos["z_mm"],
                    rpy["roll"] / 100.0,
                    rpy["pitch"] / 100.0,
                    rpy["yaw"] / 100.0,
                )
            )
            try:
                response = self.plan_and_maybe_send(pose, True)
            except Exception as exc:
                self.motion_state = 4
                self.get_logger().error("感知序号 %d 规划异常：%s" % (seq, exc))
                continue
            if response.sent:
                self.command_centi = list(response.joint_centi_deg)
                self.motion_state = 2
            else:
                self.motion_state = 4
                self.get_logger().error("感知序号 %d 未下发：%s" % (seq, response.message))

    def _urdf_joints(self, snap):
        if not self._feedback_fresh(snap):
            return None
        return [
            can_codec.centi_to_rad(snap["centi"][i], self.signs[i], self.offsets[i]) for i in range(6)
        ]

    def _fk_protocol(self, joints):
        array = self._kdl.JntArray(6)
        for index, value in enumerate(joints):
            array[index] = value
        frame = self._kdl.Frame()
        if self.fk_solver.JntToCart(array, frame) < 0:
            return None
        matrix = tft.identity_matrix()
        for row in range(3):
            for col in range(3):
                matrix[row][col] = frame.M[row, col]
        quat = tft.quaternion_from_matrix(matrix)
        yaw, pitch, roll = tft.euler_from_quaternion(quat, "szyx")
        return frame.p[0], frame.p[1], frame.p[2], roll, pitch, yaw

    def publish_end_pose(self):
        if time.time() - self.link_stamp > 0.3:
            self.link_ok = False
        snap = self.arm.snapshot()
        fresh = self._feedback_fresh(snap)
        self._update_vision_state(snap, fresh)
        if (
            self.motion_state == 2
            and self.command_centi is not None
            and fresh
            and all(abs(snap["centi"][i] - self.command_centi[i]) <= 100 for i in range(6))
        ):
            self.motion_state = 3
        if self.can is None:
            return
        power = 3 if fresh else 1
        self._write(
            can_codec.ID_DEVICE,
            can_codec.device_frame(power, self.motion_state, self.link_ok),
            "设备状态",
            quiet=True,
        )
        joints = self._urdf_joints(snap) if fresh else None
        if joints is None or self.fk_solver is None:
            return
        pose = self._fk_protocol(joints)
        if pose is None:
            return
        x_m, y_m, z_m, roll, pitch, yaw = pose
        seq = self.pose_seq & 0xFF
        self.pose_seq = (self.pose_seq + 1) & 0xFF
        self._write(
            can_codec.ID_FEEDBACK,
            can_codec.end_position_frame(x_m * 1000.0, y_m * 1000.0, z_m * 1000.0, seq),
            "末端位置",
            quiet=True,
        )
        self._write(
            can_codec.ID_FEEDBACK,
            can_codec.end_rpy_frame(
                can_codec.round_half_away(math.degrees(roll) * 100.0),
                can_codec.round_half_away(math.degrees(pitch) * 100.0),
                can_codec.round_half_away(math.degrees(yaw) * 100.0),
                seq,
            ),
            "末端姿态",
            quiet=True,
        )

    def _update_vision_state(self, snap, fresh):
        if self.dry_run:
            with self.shown_lock:
                joints = list(self.shown_joints)
            joint_deg = [math.degrees(item) for item in joints]
            usable = True
        elif fresh:
            joints = self._urdf_joints(snap)
            joint_deg = [snap["centi"][i] / 100.0 for i in range(6)]
            usable = joints is not None
        else:
            usable = False
        if not usable:
            payload = {"type": "state", "fresh": 0}
        else:
            payload = {
                "type": "state",
                "fresh": 1,
                "joint_deg": [round(item, 2) for item in joint_deg],
            }
            pose = self._fk_protocol(joints) if self.fk_solver is not None else None
            if pose is not None:
                x_m, y_m, z_m, roll, pitch, yaw = pose
                payload.update({
                    "x_mm": round(x_m * 1000.0, 1),
                    "y_mm": round(y_m * 1000.0, 1),
                    "z_mm": round(z_m * 1000.0, 1),
                    "roll": round(math.degrees(roll), 2),
                    "pitch": round(math.degrees(pitch), 2),
                    "yaw": round(math.degrees(yaw), 2),
                })
            camera = self._camera_protocol(joints)
            if camera is not None:
                payload.update(camera)
            with self.track_lock:
                payload["tracking"] = 1 if self.tracking else 0
                payload["face_in_fov"] = 1 if self.track_info.get("in_fov") else 0
                if "look_rad" in self.track_info:
                    payload["look_err_deg"] = round(math.degrees(self.track_info["look_rad"]), 2)
                payload["track_lost"] = 1 if self.track_lost else 0
                face = None if self.track_face is None else list(self.track_face)
                marker = None if self.face_marker_xyz is None else list(self.face_marker_xyz)
            show = face if face is not None else marker
            if show is not None:
                payload["face_x_mm"] = round(show[0] * 1000.0, 1)
                payload["face_y_mm"] = round(show[1] * 1000.0, 1)
                payload["face_z_mm"] = round(show[2] * 1000.0, 1)
        with self.vision_state_lock:
            self.vision_state = payload

    def vision_state_payload(self):
        with self.vision_state_lock:
            return dict(self.vision_state)

    def _vision_result(self, goal, ok, sent, joint_deg, message):
        payload = {
            "seq": goal["seq"],
            "ok": 1 if ok else 0,
            "sent": 1 if sent else 0,
            "joint_deg": [round(item, 2) for item in joint_deg],
            "message": message,
        }
        if "x_mm" in goal:
            payload.update({
                "x_mm": round(goal["x_mm"], 1),
                "y_mm": round(goal["y_mm"], 1),
                "z_mm": round(goal["z_mm"], 1),
                "roll": round(goal["roll"], 2),
                "pitch": round(goal["pitch"], 2),
                "yaw": round(goal["yaw"], 2),
            })
        return payload

    def _resolve_delta(self, goal):
        current = self.vision_state_payload()
        if current.get("fresh") != 1 or "x_mm" not in current:
            return None, "没有当前末端位置，增量没有执行"
        try:
            pose = apply_pose_delta(current, goal["delta"])
        except ValueError as exc:
            return None, str(exc)
        delta = goal["delta"]

        def _distance_text(value):
            return 0.0 if value is None else value

        self.get_logger().info(
            "视觉序号 %d 沿轴6移动 mm：%.1f, %.1f, %.1f  姿态增量(度)：%.2f, %.2f, %.2f"
            % (
                goal["seq"],
                _distance_text(delta["dx_mm"]),
                _distance_text(delta["dy_mm"]),
                _distance_text(delta["dz_mm"]),
                delta["droll"], delta["dpitch"], delta["dyaw"],
            )
        )
        resolved = dict(goal)
        resolved.update(pose)
        resolved["relative"] = False
        return resolved, None

    def _camera_protocol(self, joints):
        if self.tracker is None:
            return None
        position, rotation = self.tracker.camera_pose(joints)
        matrix = tft.identity_matrix()
        for row in range(3):
            for col in range(3):
                matrix[row][col] = float(rotation[row, col])
        quat = tft.quaternion_from_matrix(matrix)
        yaw, pitch, roll = tft.euler_from_quaternion(quat, "szyx")
        return {
            "cam_x_mm": round(float(position[0]) * 1000.0, 1),
            "cam_y_mm": round(float(position[1]) * 1000.0, 1),
            "cam_z_mm": round(float(position[2]) * 1000.0, 1),
            "cam_roll": round(math.degrees(roll), 2),
            "cam_pitch": round(math.degrees(pitch), 2),
            "cam_yaw": round(math.degrees(yaw), 2),
        }

    def _track_joints(self):
        if self.dry_run:
            with self.shown_lock:
                return list(self.shown_joints), None
        snap = self.arm.snapshot()
        if not self._feedback_fresh(snap):
            return None, "没有新鲜的轴反馈"
        joints = [
            can_codec.centi_to_rad(snap["centi"][i], self.signs[i], self.offsets[i]) for i in range(6)
        ]
        return joints, None

    def _track_ack(self, seq, ok, tracking, message, extra=None):
        payload = {
            "seq": seq,
            "ok": 1 if ok else 0,
            "sent": 0,
            "tracking": 1 if tracking else 0,
            "joint_deg": [],
            "message": message,
        }
        if extra:
            payload.update(extra)
        return payload

    def stop_tracking(self, reason):
        with self.track_lock:
            was = self.tracking
            self.tracking = False
            self.track_lost = False
            self.track_auto = False
            self.track_source = None
        if was:
            self.get_logger().info("停止人脸跟踪：%s" % reason)

    def _face_color(self, marker, red, green, blue, alpha=1.0):
        marker.color.r = float(red)
        marker.color.g = float(green)
        marker.color.b = float(blue)
        marker.color.a = float(alpha)
        return marker

    def _face_sphere(self, xyz, diameter, red, green, blue):
        marker = Marker()
        marker.type = Marker.SPHERE
        marker.pose.position.x = float(xyz[0])
        marker.pose.position.y = float(xyz[1])
        marker.pose.position.z = float(xyz[2])
        marker.pose.orientation.w = 1.0
        marker.scale.x = float(diameter)
        marker.scale.y = float(diameter)
        marker.scale.z = float(diameter)
        return self._face_color(marker, red, green, blue)

    def _move_control(self, name, x, y, z):
        control = InteractiveMarkerControl()
        control.name = name
        control.orientation.w = 1.0
        control.orientation.x = float(x)
        control.orientation.y = float(y)
        control.orientation.z = float(z)
        norm = math.sqrt(control.orientation.x ** 2 + control.orientation.y ** 2 + control.orientation.z ** 2 + control.orientation.w ** 2)
        control.orientation.x /= norm
        control.orientation.y /= norm
        control.orientation.z /= norm
        control.orientation.w /= norm
        control.interaction_mode = InteractiveMarkerControl.MOVE_AXIS
        return control

    def _default_face_xyz(self):
        joints, _error = self._track_joints()
        if joints is None or self.tracker is None:
            return [0.70, 0.0, 0.55]
        position, rotation = self.tracker.camera_pose(joints)
        face = position + rotation[:, 0] * 0.70
        return [float(face[0]), float(face[1]), float(face[2])]

    def _ensure_face_marker(self):
        if self.face_server is not None or self.tracker is None:
            return
        joints, _error = self._track_joints()
        if joints is None and self.dry_run:
            return
        xyz = self._default_face_xyz()
        server = InteractiveMarkerServer(self, "fake_face")
        marker = InteractiveMarker()
        marker.header.frame_id = "world"
        marker.name = "fake_face"
        marker.description = "假人脸，拖动后机械臂跟踪"
        marker.scale = 0.28
        marker.pose.position.x = xyz[0]
        marker.pose.position.y = xyz[1]
        marker.pose.position.z = xyz[2]
        marker.pose.orientation.w = 1.0

        visual = InteractiveMarkerControl()
        visual.always_visible = True
        visual.interaction_mode = InteractiveMarkerControl.MOVE_3D
        visual.markers.append(self._face_sphere((0.0, 0.0, 0.0), 0.14, 0.96, 0.80, 0.62))
        visual.markers.append(self._face_sphere((0.045, 0.032, 0.025), 0.028, 0.12, 0.12, 0.14))
        visual.markers.append(self._face_sphere((0.045, -0.032, 0.025), 0.028, 0.12, 0.12, 0.14))
        visual.markers.append(self._face_sphere((0.062, 0.0, -0.005), 0.024, 0.90, 0.62, 0.48))
        marker.controls.append(visual)
        marker.controls.append(self._move_control("move_x", 1.0, 0.0, 0.0))
        marker.controls.append(self._move_control("move_y", 0.0, 0.0, 1.0))
        marker.controls.append(self._move_control("move_z", 0.0, 1.0, 0.0))
        server.insert(marker, feedback_callback=self._on_face_marker)
        server.applyChanges()
        self.face_server = server
        self.face_marker_xyz = xyz
        self.get_logger().info(
            "假人脸已放到 RViz：mm %.1f %.1f %.1f。用 Interact 工具拖动它，机械臂会跟踪。"
            % (xyz[0] * 1000.0, xyz[1] * 1000.0, xyz[2] * 1000.0)
        )

    def _set_face_marker(self, xyz):
        self.face_marker_xyz = [float(xyz[0]), float(xyz[1]), float(xyz[2])]
        if self.face_server is None:
            return
        pose = Pose()
        pose.position.x = self.face_marker_xyz[0]
        pose.position.y = self.face_marker_xyz[1]
        pose.position.z = self.face_marker_xyz[2]
        pose.orientation.w = 1.0
        self.face_server.setPose("fake_face", pose)
        self.face_server.applyChanges()

    def _on_face_marker(self, feedback):
        if feedback.marker_name != "fake_face":
            return
        if feedback.event_type == InteractiveMarkerFeedback.MOUSE_DOWN:
            self.marker_dragging = True
            return
        if feedback.event_type == InteractiveMarkerFeedback.MOUSE_UP:
            self.marker_dragging = False
        if feedback.event_type not in (
            InteractiveMarkerFeedback.POSE_UPDATE,
            InteractiveMarkerFeedback.MOUSE_UP,
        ):
            return
        face = [
            float(feedback.pose.position.x),
            float(feedback.pose.position.y),
            float(feedback.pose.position.z),
        ]
        self.face_marker_xyz = face
        joints, _error = self._track_joints()
        with self.track_lock:
            first = not self.tracking or self.track_source != "marker"
            self.tracking = True
            self.track_face = face
            self.track_stamp = time.time()
            self.track_lost = False
            self.track_source = "marker"
            if first or self.track_hold_m is None:
                if joints is not None and self.tracker is not None:
                    self.track_hold_m = self.tracker.observe(joints, face)["range_m"]
        if first:
            self.get_logger().info(
                "开始跟踪拖动的假人脸，mm：%.1f %.1f %.1f"
                % (face[0] * 1000.0, face[1] * 1000.0, face[2] * 1000.0)
            )

    def on_vision_track(self, goal):
        if self.tracker is None:
            return self._track_ack(goal["seq"], False, False, "相机运动学还没就绪")
        if goal["kind"] == "track_stop" or not goal["execute"]:
            self.stop_tracking("视觉要求停止")
            return self._track_ack(goal["seq"], True, False, "已停止跟踪")
        joints, error = self._track_joints()
        camera_xyz = None
        camera_rotation = None
        if joints is not None:
            camera_xyz, camera_rotation = self.tracker.camera_pose(joints)
        if self.marker_dragging:
            return self._track_ack(goal["seq"], True, True, "正在拖动假人脸，这一帧先不改目标")
        if goal.get("lost"):
            with self.track_lock:
                self.tracking = True
                self.track_seq = goal["seq"]
                self.track_lost = True
            return self._track_ack(goal["seq"], True, True, "本帧未看到人脸，继续按上一位置跟踪")
        try:
            face = face_track.parse_face_xyz(goal["raw"], camera_xyz, camera_rotation)
        except ValueError as exc:
            return self._track_ack(goal["seq"], False, self.tracking, str(exc))
        with self.track_lock:
            first = not self.tracking
            self.tracking = True
            self.track_face = face
            self.track_stamp = time.time()
            self.track_seq = goal["seq"]
            self.track_lost = False
            self.track_source = "vision"
            if goal.get("hold_distance_mm") is not None:
                self.track_hold_m = float(goal["hold_distance_mm"]) / 1000.0
            elif first or self.track_hold_m is None:
                if joints is not None:
                    self.track_hold_m = self.tracker.observe(joints, face)["range_m"]
        if not self.marker_dragging:
            self._set_face_marker(face)
        if first:
            self.get_logger().info(
                "开始人脸跟踪，序号 %d，人脸 mm：%.1f %.1f %.1f"
                % (goal["seq"], face[0] * 1000.0, face[1] * 1000.0, face[2] * 1000.0)
            )
        extra = {}
        if joints is not None:
            info = self.tracker.observe(joints, face)
            extra = {
                "face_in_fov": 1 if info["in_fov"] else 0,
                "look_err_deg": round(math.degrees(info["look_rad"]), 2),
            }
        return self._track_ack(goal["seq"], True, True, "已接收跟踪目标", extra)

    def track_cycle(self):
        if self.tracker is None:
            return
        with self.track_lock:
            active = self.tracking
            face = None if self.track_face is None else list(self.track_face)
            stamp = self.track_stamp
            hold = self.track_hold_m
            lost = self.track_lost
            source = self.track_source
        if not active or face is None:
            return
        age = time.time() - stamp
        if source != "marker":
            if age > self.track_hold_timeout:
                self.stop_tracking("超过 %.2f 秒没有新的人脸位置" % self.track_hold_timeout)
                with self.track_lock:
                    self.track_lost = True
                return
            if age > self.track_timeout:
                lost = True
        joints, error = self._track_joints()
        if joints is None:
            return
        nxt, info = self.tracker.step(joints, face, hold, self.track_period)
        with self.track_lock:
            self.track_info = info
            self.track_lost = lost or (not info["in_fov"])
        if not info.get("moved"):
            return
        try:
            self._send_track_joints(nxt)
        except Exception as exc:
            self.get_logger().error("跟踪下发失败：%s" % exc)

    def _send_track_joints(self, joints):
        centi, error = self.encode_goal(joints)
        if error:
            raise RuntimeError(error)
        if self.dry_run:
            self._log_track_motion(centi)
            self._nudge_model(joints)
            return
        blocked = self.motion_blocked()
        if blocked:
            raise RuntimeError(blocked[1])
        if not self.track_auto:
            if not self.switch_auto():
                raise RuntimeError("跟踪前没有切到自主模式")
            self.track_auto = True
        self._send_axes(centi)
        self.command_centi = list(centi)
        self.motion_state = 2

    def _nudge_model(self, joints):
        if self.model_traj_pub is None:
            return
        with self.shown_lock:
            start = list(self.shown_joints)
        trajectory = JointTrajectory()
        trajectory.header.stamp = self.get_clock().now().to_msg()
        trajectory.joint_names = list(JOINTS)
        first = JointTrajectoryPoint()
        first.positions = start
        first.time_from_start = Duration(seconds=0.0).to_msg()
        second = JointTrajectoryPoint()
        second.positions = [float(v) for v in joints]
        second.time_from_start = Duration(seconds=max(self.track_period, 0.04)).to_msg()
        trajectory.points = [first, second]
        self.model_traj_pub.publish(trajectory)

    def on_vision_goal(self, goal):
        if goal.get("kind") in ("track", "track_stop"):
            return self.on_vision_track(goal)
        if goal.get("execute"):
            self.stop_tracking("收到点到点目标")
        if not goal["execute"]:
            return self._vision_result(goal, True, False, [], "已缓存，未运动")
        if goal["seq"] == self.vision_seq:
            return self._vision_result(goal, True, False, [], "序号未变，不重复运动")
        if goal.get("relative"):
            seq = goal["seq"]
            goal, error = self._resolve_delta(goal)
            if error:
                return self._vision_result({"seq": seq}, False, False, [], error)
        pose = Pose()
        pose.position.x = goal["x_mm"] / 1000.0
        pose.position.y = goal["y_mm"] / 1000.0
        pose.position.z = goal["z_mm"] / 1000.0
        quat = tft.quaternion_from_euler(
            math.radians(goal["yaw"]),
            math.radians(goal["pitch"]),
            math.radians(goal["roll"]),
            "szyx",
        )
        pose.orientation.x = quat[0]
        pose.orientation.y = quat[1]
        pose.orientation.z = quat[2]
        pose.orientation.w = quat[3]
        if goal.get("joint_deg"):
            self.get_logger().info(
                "视觉序号 %d 按关节角规划(度)：%s"
                % (goal["seq"], " ".join("%.2f" % item for item in goal["joint_deg"]))
            )
            response = self.plan_and_maybe_send(pose, True, goal["joint_deg"])
        else:
            kind = "回零" if goal.get("home") else "位置"
            self.get_logger().info(
                "视觉序号 %d %s mm：%.1f, %.1f, %.1f  姿态 roll pitch yaw(度)：%.2f, %.2f, %.2f"
                % (
                    goal["seq"], kind, goal["x_mm"], goal["y_mm"], goal["z_mm"],
                    goal["roll"], goal["pitch"], goal["yaw"],
                )
            )
            response = self.plan_and_maybe_send(pose, True)
        if response.sent:
            self.vision_seq = goal["seq"]
            self.command_centi = list(response.joint_centi_deg)
            self.motion_state = 2
        elif not response.success:
            self.motion_state = 4
        return self._vision_result(
            goal,
            response.success,
            response.sent,
            response.joint_deg,
            response.message,
        )

    def handle_topic(self, msg):
        pose = msg.pose
        frame = msg.header.frame_id or "base_link"
        if frame not in ("", "base_link"):
            self.get_logger().error("target_pose 的坐标系是 %s，只接受 base_link" % frame)
            return
        try:
            response = self.plan_and_maybe_send(pose, True)
        except Exception as exc:
            self.get_logger().error("处理 target_pose 失败：%s" % exc)
            return
        if response.success:
            self.get_logger().info("%s" % response.message)
        else:
            self.get_logger().error("%s" % response.message)

    def handle_plan(self, request, response):
        try:
            pose = self.pose_from_request(request)
        except can_codec.CodecError as exc:
            return self._fill(response, self._fail(str(exc), ERR_PARAM))
        try:
            return self._fill(response, self.plan_and_maybe_send(pose, bool(request.send)))
        except Exception as exc:
            self.get_logger().error("规划异常：%s" % exc)
            return self._fill(response, self._fail("规划异常：%s" % exc, ERR_IK))

    def pose_from_request(self, req):
        pose = Pose()
        pose.position.x = float(req.x)
        pose.position.y = float(req.y)
        pose.position.z = float(req.z)
        for value in (req.x, req.y, req.z):
            if not is_finite(value):
                raise can_codec.CodecError("位置里有非法数字")
        if req.use_quaternion:
            quat = [float(req.qx), float(req.qy), float(req.qz), float(req.qw)]
            if not all(is_finite(item) for item in quat):
                raise can_codec.CodecError("四元数里有非法数字")
            norm = math.sqrt(sum(item * item for item in quat))
            if norm < 1e-8:
                raise can_codec.CodecError("四元数长度为零")
            quat = [item / norm for item in quat]
        else:
            angles = [float(req.roll), float(req.pitch), float(req.yaw)]
            if not all(is_finite(item) for item in angles):
                raise can_codec.CodecError("姿态里有非法数字")
            quat = list(tft.quaternion_from_euler(angles[0], angles[1], angles[2]))
        pose.orientation.x = quat[0]
        pose.orientation.y = quat[1]
        pose.orientation.z = quat[2]
        pose.orientation.w = quat[3]
        return pose

    def plan_and_maybe_send(self, pose, send, user_deg=None):
        with self.plan_lock:
            self.ensure_moveit()
            start, start_error = self.start_joints(send)
            if start_error is not None:
                self._telemetry(STATE_ERROR, start_error, EVENT_ERROR, None)
                return self._fail(self._start_message(start_error), start_error)
            if user_deg is not None:
                radians, limit_error = self.model_joints(user_deg)
                if limit_error:
                    self._telemetry(STATE_ERROR, ERR_PARAM, EVENT_ERROR, None)
                    return self._fail(limit_error, ERR_PARAM)
                joints, trajectory, plan, error = self.plan_to_joints(radians, start)
                fail_text = "这些关节角没有可行轨迹，或被碰撞、限位拒绝。"
            else:
                joints, trajectory, plan, error = self.plan_to_pose(pose, start)
                fail_text = "这个位置和姿态没有可行的六轴解，或轨迹被碰撞、限位拒绝。"
            if error is not None:
                self._telemetry(STATE_ERROR, error, EVENT_ERROR, None)
                return self._fail(fail_text, error)
            centi, limit_error = self.encode_goal(joints)
            if limit_error:
                self._telemetry(STATE_ERROR, ERR_PARAM, EVENT_ERROR, None)
                return self._fail(limit_error, ERR_PARAM, joints, centi, planned=True)
            self._publish_plan(joints, trajectory, plan, start, show_path=not self.dry_run)
            deg = [item / 100.0 for item in centi]
            self.get_logger().info("规划成功，各轴角度(度)：%s" % format_deg(deg))
            self.get_logger().info("路径点 %d 个。默认只把终点六个角度发给机械臂。" % len(trajectory.points))
            if self.dry_run:
                moved = self.play_on_model(trajectory)
                self._log_motion(centi)
                self._telemetry(STATE_IK, ERR_OK, EVENT_IK, centi)
                text = "规划成功，模型已走到目标。dry_run 未向电机发送。角度(度)：%s" % format_deg(deg)
                if not moved:
                    text = "规划成功，但模型臂没有执行这条轨迹。角度(度)：%s" % format_deg(deg)
                return self._ok(text, joints, centi, planned=True, sent=False)
            if not send:
                self._telemetry(STATE_IK, ERR_OK, EVENT_IK, centi)
                return self._ok(
                    "规划成功，共 %d 个路径点，未向总线发送运动指令。角度(度)：%s"
                    % (len(trajectory.points), format_deg(deg)),
                    joints,
                    centi,
                    planned=True,
                    sent=False,
                )
            blocked = self.motion_blocked()
            if blocked:
                self._telemetry(STATE_ERROR, blocked[0], EVENT_ERROR, centi)
                return self._fail(blocked[1], blocked[0], joints, centi, planned=True)
            samples = self.joints_of(trajectory) if self.stream_waypoints else [joints]
            delta_error = self.delta_blocked(samples)
            if delta_error:
                self._telemetry(STATE_ERROR, ERR_PARAM, EVENT_ERROR, centi)
                return self._fail(delta_error, ERR_PARAM, joints, centi, planned=True)
            if not self.switch_auto():
                self._telemetry(STATE_ERROR, ERR_MODE, EVENT_ERROR, centi)
                return self._fail(
                    "已发送自主模式，但 %.1f 秒内没有收到 0x58 确认。" % self.mode_timeout,
                    ERR_MODE,
                    joints,
                    centi,
                    planned=True,
                )
            self.send_goal(trajectory, centi)
            self._telemetry(STATE_IK, ERR_OK, EVENT_SEND, centi)
            return self._ok(
                "已下发 6 轴角度。角度(度)：%s" % format_deg(deg),
                joints,
                centi,
                planned=True,
                sent=True,
            )

    def start_joints(self, send):
        snap = self.arm.snapshot()
        if self._feedback_fresh(snap):
            joints = [
                can_codec.centi_to_rad(snap["centi"][i], self.signs[i], self.offsets[i]) for i in range(6)
            ]
            return self._clamp_to_limits(joints), None
        if self.dry_run:
            with self.shown_lock:
                return list(self.shown_joints), None
        if not send and not self.require_feedback:
            self.get_logger().warning("没有新鲜的轴反馈，规划起点用装配零位。")
            return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], None
        return None, ERR_TIMEOUT

    def _clamp_to_limits(self, joints):
        clamped = []
        moved = False
        for index, name in enumerate(JOINTS):
            lower, upper = self.limits[name]
            value = joints[index]
            if value < lower:
                value = lower
                moved = True
            elif value > upper:
                value = upper
                moved = True
            clamped.append(value)
        if moved:
            self.get_logger().warning("反馈里有轴超出包络，规划起点收到最近的限位上。")
        return clamped

    def _start_message(self, code):
        if code == ERR_TIMEOUT:
            return "没有在 %.0f ms 内收齐六轴反馈，拒绝按零位规划后直接驱动实物。" % (
                self.feedback_timeout * 1000.0
            )
        return "无法确定规划起点。"

    def plan_to_pose(self, pose, start):
        state = RobotState()
        state.joint_state.name = list(JOINTS)
        state.joint_state.position = list(start)
        state.joint_state.header.stamp = self.get_clock().now().to_msg()
        request = MotionPlanRequest()
        request.group_name = "arm"
        request.start_state = state
        request.goal_constraints.append(self.pose_constraints(pose))
        request.num_planning_attempts = 5
        request.allowed_planning_time = self.planning_time
        request.max_velocity_scaling_factor = self.velocity_scale
        request.max_acceleration_scaling_factor = self.velocity_scale
        call = GetMotionPlan.Request()
        call.motion_plan_request = request
        result = self.call_service(self.plan_client, call, self.planning_time + 15.0)
        response = result.motion_plan_response
        if response.error_code.val != 1 or not response.trajectory.joint_trajectory.points:
            self.get_logger().error("MoveIt 错误码 %s" % response.error_code.val)
            return None, None, None, ERR_IK
        trajectory = response.trajectory.joint_trajectory
        names = list(trajectory.joint_names)
        missing = [name for name in JOINTS if name not in names]
        if missing:
            return None, None, None, ERR_IK
        index = {name: pos for pos, name in enumerate(names)}
        goal = [trajectory.points[-1].positions[index[name]] for name in JOINTS]
        mismatch = self.pose_mismatch(goal, pose)
        if mismatch:
            self.get_logger().error("%s" % mismatch)
            return None, None, None, ERR_IK
        return goal, trajectory, response.trajectory, None

    def model_joints(self, user_deg):
        """电机角度（度）转到模型弧度。符号与下发编码一致。"""
        radians = []
        for index, degree in enumerate(user_deg):
            radian = math.radians(self.signs[index] * float(degree))
            lower, upper = self.limits[JOINTS[index]]
            if radian < lower - 1e-3 or radian > upper + 1e-3:
                motor_lower = self.signs[index] * math.degrees(lower)
                motor_upper = self.signs[index] * math.degrees(upper)
                if motor_lower > motor_upper:
                    motor_lower, motor_upper = motor_upper, motor_lower
                return None, "%s = %.2f° 超出限位 [%.2f°, %.2f°]" % (
                    JOINTS[index],
                    float(degree),
                    motor_lower,
                    motor_upper,
                )
            radians.append(radian)
        return radians, None

    def plan_to_joints(self, radians, start):
        state = RobotState()
        state.joint_state.name = list(JOINTS)
        state.joint_state.position = list(start)
        state.joint_state.header.stamp = self.get_clock().now().to_msg()
        request = MotionPlanRequest()
        request.group_name = "arm"
        request.start_state = state
        request.goal_constraints.append(self.joint_constraints(radians))
        request.num_planning_attempts = 5
        request.allowed_planning_time = self.planning_time
        request.max_velocity_scaling_factor = self.velocity_scale
        request.max_acceleration_scaling_factor = self.velocity_scale
        call = GetMotionPlan.Request()
        call.motion_plan_request = request
        result = self.call_service(self.plan_client, call, self.planning_time + 15.0)
        response = result.motion_plan_response
        if response.error_code.val != 1 or not response.trajectory.joint_trajectory.points:
            self.get_logger().error("MoveIt 错误码 %s" % response.error_code.val)
            return None, None, None, ERR_IK
        trajectory = response.trajectory.joint_trajectory
        names = list(trajectory.joint_names)
        missing = [name for name in JOINTS if name not in names]
        if missing:
            return None, None, None, ERR_IK
        index = {name: pos for pos, name in enumerate(names)}
        goal = [trajectory.points[-1].positions[index[name]] for name in JOINTS]
        for joint_index, value in enumerate(goal):
            if abs(value - radians[joint_index]) > math.radians(1.0):
                self.get_logger().error(
                    "%s 规划终点 %.2f°，目标 %.2f°" % (
                        JOINTS[joint_index],
                        math.degrees(value),
                        math.degrees(radians[joint_index]),
                    )
                )
                return None, None, None, ERR_IK
        return goal, trajectory, response.trajectory, None

    def joint_constraints(self, radians):
        constraints = Constraints()
        for name, position in zip(JOINTS, radians):
            item = JointConstraint()
            item.joint_name = name
            item.position = float(position)
            item.tolerance_above = math.radians(0.5)
            item.tolerance_below = math.radians(0.5)
            item.weight = 1.0
            constraints.joint_constraints.append(item)
        return constraints

    def pose_constraints(self, pose):
        region = Pose()
        region.position.x = pose.position.x
        region.position.y = pose.position.y
        region.position.z = pose.position.z
        region.orientation.w = 1.0
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [max(self.position_tolerance, 0.001)]
        position = PositionConstraint()
        position.header.frame_id = "base_link"
        position.link_name = "tool0"
        position.constraint_region.primitives.append(sphere)
        position.constraint_region.primitive_poses.append(region)
        position.weight = 1.0
        orientation = OrientationConstraint()
        orientation.header.frame_id = "base_link"
        orientation.link_name = "tool0"
        orientation.orientation = pose.orientation
        orientation.absolute_x_axis_tolerance = self.orientation_tolerance
        orientation.absolute_y_axis_tolerance = self.orientation_tolerance
        orientation.absolute_z_axis_tolerance = self.orientation_tolerance
        orientation.weight = 1.0
        constraints = Constraints()
        constraints.position_constraints.append(position)
        constraints.orientation_constraints.append(orientation)
        return constraints

    def pose_mismatch(self, joints, target):
        request = GetPositionFK.Request()
        request.header.frame_id = "base_link"
        request.header.stamp = self.get_clock().now().to_msg()
        request.fk_link_names = ["tool0"]
        request.robot_state.joint_state.name = list(JOINTS)
        request.robot_state.joint_state.position = list(joints)
        response = self.call_service(self.fk_client, request, 10.0)
        if response.error_code.val != 1 or not response.pose_stamped:
            return "正运动学核对失败，不下发。"
        actual = response.pose_stamped[0].pose
        dx = actual.position.x - target.position.x
        dy = actual.position.y - target.position.y
        dz = actual.position.z - target.position.z
        distance = math.sqrt(dx * dx + dy * dy + dz * dz)
        actual_q = [actual.orientation.x, actual.orientation.y, actual.orientation.z, actual.orientation.w]
        target_q = [target.orientation.x, target.orientation.y, target.orientation.z, target.orientation.w]
        angle = quat_angle(actual_q, target_q)
        if distance > max(self.position_tolerance * 2.0, 0.01):
            return "规划结果位置偏差 %.1f mm，超过允许值，不下发。" % (distance * 1000.0)
        if angle > max(self.orientation_tolerance * 2.0, 0.1):
            return "规划结果姿态偏差 %.1f 度，超过允许值，不下发。" % math.degrees(angle)
        return None

    def encode_goal(self, joints):
        centi = []
        for index, radian in enumerate(joints):
            lower, upper = self.limits[JOINTS[index]]
            if radian < lower - 1e-3 or radian > upper + 1e-3:
                return None, "%s = %.2f° 超出限位 [%.2f°, %.2f°]" % (
                    JOINTS[index],
                    math.degrees(radian),
                    math.degrees(lower),
                    math.degrees(upper),
                )
            try:
                centi.append(can_codec.rad_to_centi(radian, self.signs[index], self.offsets[index]))
            except can_codec.CodecError as exc:
                return None, str(exc)
        return centi, None

    def motion_blocked(self):
        snap = self.arm.snapshot()
        now = self.get_clock().now()
        if not self._feedback_fresh(snap, now):
            return ERR_TIMEOUT, "下发前轴反馈已过期。"
        if self._age(now, snap["status_stamp"]) > self.feedback_timeout:
            return ERR_TIMEOUT, "没有新鲜的状态帧 0x50。"
        if not snap["work_ok"] or not all(snap["axis_ok"]):
            return ERR_PARAM, "机械臂状态帧报告异常，已拒绝运动。"
        if snap["fault_stamp"] is not None and snap["fault_code"] != 0:
            if self._age(now, snap["fault_stamp"]) <= max(self.feedback_timeout, 0.5):
                return ERR_PARAM, "机械臂故障：%s" % can_codec.fault_text(snap["fault_code"])
        return None

    def joints_of(self, trajectory):
        index = {name: pos for pos, name in enumerate(trajectory.joint_names)}
        rows = []
        for point in trajectory.points:
            rows.append([point.positions[index[name]] for name in JOINTS])
        return rows

    def delta_blocked(self, joint_sets):
        if self.max_delta_deg <= 0 or self.dry_run:
            return None
        snap = self.arm.snapshot()
        if not self._feedback_fresh(snap):
            return "无法比较行程：轴反馈不新鲜。"
        worst = 0.0
        worst_name = JOINTS[0]
        for joints in joint_sets:
            for index, target in enumerate(joints):
                current = can_codec.centi_to_rad(snap["centi"][index], self.signs[index], self.offsets[index])
                delta = abs(math.degrees(target - current))
                if delta > worst:
                    worst = delta
                    worst_name = JOINTS[index]
        if worst > self.max_delta_deg:
            return "%s 本次要转 %.1f°，超过 max_delta_deg=%.1f。确认行程后把该参数调大。" % (
                worst_name,
                worst,
                self.max_delta_deg,
            )
        self.get_logger().info("相对当前反馈，最大关节变化 %.1f°（%s）。" % (worst, worst_name))
        return None

    def switch_auto(self):
        frame = can_codec.mode_frame(can_codec.MODE_AUTO)
        sent_at = self.get_clock().now()
        self._write(can_codec.ID_COMMAND, frame, "控制模式 自主")
        if not self.require_mode_feedback:
            return True
        deadline = time.time() + self.mode_timeout
        while time.time() < deadline and rclpy.ok():
            snap = self.arm.snapshot()
            if (
                snap["mode"] == can_codec.MODE_AUTO
                and snap["mode_stamp"] is not None
                and snap["mode_stamp"].nanoseconds > sent_at.nanoseconds
            ):
                return True
            time.sleep(0.02)
        return False

    def send_goal(self, trajectory, centi):
        if self.stream_waypoints and len(trajectory.points) > 1:
            origin = self.get_clock().now()
            self.get_logger().warning("按路径点逐帧下发。机械臂若把每帧都当成新目标，跟踪会和规划时间不一致。")
            for radians, point in zip(self.joints_of(trajectory), trajectory.points):
                encoded, error = self.encode_goal(radians)
                if error:
                    raise can_codec.CodecError(error)
                self._send_axes(encoded)
                target_time = origin + duration_from_msg(point.time_from_start)
                delay = (target_time - self.get_clock().now()).nanoseconds / 1e9
                if delay > 0:
                    time.sleep(delay)
            return
        self._send_axes(centi)

    def _send_axes(self, centi):
        for axis, value in enumerate(centi):
            frame = can_codec.position_frame(axis, value, enable=True)
            self._write(can_codec.ID_POSITION, frame, "轴%d 位置" % (axis + 1))
            if self.frame_gap > 0 and axis < 5:
                time.sleep(self.frame_gap)

    def _write(self, can_id, data, label, quiet=False):
        if not quiet:
            self.get_logger().info("TX 0x%03X  %s  %s" % (can_id, can_codec.hex_bytes(data), label))
        if self.can is not None:
            self.can.send(can_id, data)

    def _log_motion(self, centi):
        mode = can_codec.mode_frame(can_codec.MODE_AUTO)
        self.get_logger().info("TX 0x110  %s  控制模式 自主" % can_codec.hex_bytes(mode))
        for axis, value in enumerate(centi):
            frame = can_codec.position_frame(axis, value, enable=True)
            self.get_logger().info(
                "TX 0x210  %s  轴%d = %.2f°" % (can_codec.hex_bytes(frame), axis + 1, value / 100.0)
            )

    def _log_track_motion(self, centi):
        if not self.track_auto:
            self.get_logger().info("dry_run：下面是本应发出的 CAN 指令，未真正发送。")
            mode = can_codec.mode_frame(can_codec.MODE_AUTO)
            self.get_logger().info("TX 0x110  %s  控制模式 自主" % can_codec.hex_bytes(mode))
            self.track_auto = True
        for axis, value in enumerate(centi):
            frame = can_codec.position_frame(axis, value, enable=True)
            self.get_logger().info(
                "TX 0x210  %s  轴%d = %.2f°" % (can_codec.hex_bytes(frame), axis + 1, value / 100.0)
            )

    def _telemetry(self, state, error, event, centi):
        if not self.publish_telemetry:
            return
        self.seq = (self.seq + 1) & 0xFF
        state_frame = can_codec.plan_state_frame(state, error, self.seq, event)
        frames = [(can_codec.ID_TELEMETRY, state_frame, "规划状态")]
        if centi is not None:
            frames.append(
                (can_codec.ID_TELEMETRY, can_codec.plan_axes_14_frame(centi[0], centi[3], centi[3], True), "轴1+轴4")
            )
            frames.append((can_codec.ID_TELEMETRY, can_codec.plan_axes_23_frame(centi[1], centi[2], True), "轴2+轴3"))
            frames.append((can_codec.ID_TELEMETRY, can_codec.plan_axes_56_frame(centi[4], centi[5], True), "轴5+轴6"))
        for can_id, data, label in frames:
            if self.can is None:
                self.get_logger().info("TX 0x%03X  %s  %s" % (can_id, can_codec.hex_bytes(data), label))
            else:
                self._write(can_id, data, label)

    def _sync_rviz_query(self):
        blank = Empty()
        self.rviz_goal_pub.publish(blank)
        self.rviz_start_pub.publish(blank)

    def _publish_plan(self, joints, trajectory, plan, start, show_path=True):
        degrees = Float64MultiArray()
        degrees.data = [math.degrees(item) for item in joints]
        self.deg_pub.publish(degrees)
        self.traj_pub.publish(trajectory)
        display = DisplayTrajectory()
        display.model_id = "jxb"
        if show_path:
            display.trajectory_start = RobotState()
            display.trajectory_start.joint_state.name = list(JOINTS)
            display.trajectory_start.joint_state.position = list(start)
            display.trajectory.append(plan)
        self.display_pub.publish(display)

    def _fill(self, target, source):
        target.success = source.success
        target.planned = source.planned
        target.sent = source.sent
        target.message = source.message
        target.joint_rad = list(source.joint_rad)
        target.joint_deg = list(source.joint_deg)
        target.joint_centi_deg = [int(item) for item in source.joint_centi_deg]
        return target

    def _fail(self, message, _code, joints=None, centi=None, planned=False):
        response = PlanPose.Response()
        response.success = False
        response.planned = planned
        response.sent = False
        response.message = message
        response.joint_rad = list(joints) if joints is not None else [0.0] * 6
        response.joint_deg = [math.degrees(item) for item in response.joint_rad]
        response.joint_centi_deg = [int(item) for item in centi] if centi is not None else [0] * 6
        self.get_logger().error("%s" % message)
        return response

    def _ok(self, message, joints, centi, planned, sent):
        response = PlanPose.Response()
        response.success = True
        response.planned = planned
        response.sent = sent
        response.message = message
        response.joint_rad = list(joints)
        response.joint_deg = [item / 100.0 for item in centi]
        response.joint_centi_deg = [int(item) for item in centi]
        return response


def main():
    rclpy.init()
    try:
        node = PosePlanner()
    except (RuntimeError, OSError, socket.error) as exc:
        print("jxb_can 启动失败：%s" % exc, file=sys.stderr)
        rclpy.shutdown()
        return 1
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
