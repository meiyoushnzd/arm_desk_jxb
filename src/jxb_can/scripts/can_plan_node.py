#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""给 tool0 的位置和姿态，规划 joint1..joint6，再按协议从 CAN 发出去。

总线：250 kbit/s，标准帧。
  0x100  感知模块的目标位置 0x10、姿态 0x13、属性 0x14
  0x110 / 0x20  切到自主模式
  0x210 / 0x40..0x45  六轴位置，int16，单位 0.01°，小端，字节 1 的 bit0 为使能
  0x300  读各轴反馈，并回发末端实际位姿 0x5B、0x5C
  0x301  回发设备状态 0x59
  0x320  规划结果遥测，不驱动电机

默认只下发规划终点的六个角度。机械臂自己的位置环负责从当前角走到目标角。
"""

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
from geometry_msgs.msg import Pose, PoseStamped
from jxb_can.srv import PlanPose
from moveit_msgs.msg import (
    Constraints,
    DisplayTrajectory,
    MotionPlanRequest,
    OrientationConstraint,
    PositionConstraint,
    RobotState,
)
from moveit_msgs.srv import GetMotionPlan, GetPositionFK
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Float64MultiArray, String
from trajectory_msgs.msg import JointTrajectory

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import can_codec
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

LATCH = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
)


def _deg(value):
    return value * math.pi / 180.0


FALLBACK_LIMITS = {
    "joint1": (_deg(-53.0), _deg(53.0)),
    "joint2": (_deg(-81.0), _deg(-30.0)),
    "joint3": (_deg(-98.0), _deg(21.0)),
    "joint4": (_deg(-49.0), _deg(34.0)),
    "joint5": (_deg(-53.0), _deg(53.0)),
    "joint6": (_deg(-91.0), _deg(91.0)),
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
        self.declare_parameter("joint_sign", [1.0, -1.0, 1.0, -1.0, 1.0, -1.0])
        self.declare_parameter("joint_offset_deg", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter("robot_description", "")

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
        self.fk_solver = None
        self._kdl = None
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.deg_pub = self.create_publisher(Float64MultiArray, "/jxb/planned_joints_deg", LATCH)
        self.traj_pub = self.create_publisher(JointTrajectory, "/jxb/planned_trajectory", LATCH)
        self.display_pub = self.create_publisher(DisplayTrajectory, "/display_planned_path", LATCH)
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
            self.get_logger().info("dry_run：不打开 CAN。规划起点是 joint2=-0.7 rad，其余轴为 0。")
        self.create_service(PlanPose, "~/plan_pose", self.handle_plan, callback_group=self.group)
        self.create_subscription(
            PoseStamped, "~/target_pose", self.handle_topic, 1, callback_group=self.group)
        self._init_fk()
        self.create_timer(0.05, self.publish_joints, callback_group=self.group)
        self.create_timer(0.1, self.publish_end_pose, callback_group=self.group)
        self.create_timer(0.5, self.publish_status, callback_group=self.group)
        self.get_logger().info("服务已就绪：/jxb_can/plan_pose")

    def _six_floats(self, name):
        values = list(self.get_parameter(name).value)
        if len(values) != 6:
            raise RuntimeError("%s 需要 6 个数" % name)
        return [float(item) for item in values]

    def close(self):
        self.stop.set()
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
        elif self.dry_run:
            message.position = [0.0, -0.7, 0.0, 0.0, 0.0, 0.0]
            message.velocity = [0.0] * 6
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
        self._kdl = PyKDL
        self.fk_solver = PyKDL.ChainFkSolverPos_recursive(chain)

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

    def plan_and_maybe_send(self, pose, send):
        with self.plan_lock:
            self.ensure_moveit()
            start, start_error = self.start_joints(send)
            if start_error is not None:
                self._telemetry(STATE_ERROR, start_error, EVENT_ERROR, None)
                return self._fail(self._start_message(start_error), start_error)
            joints, trajectory, plan, error = self.plan_to_pose(pose, start)
            if error is not None:
                self._telemetry(STATE_ERROR, error, EVENT_ERROR, None)
                return self._fail("这个位置和姿态没有可行的六轴解，或轨迹被碰撞、限位拒绝。", error)
            centi, limit_error = self.encode_goal(joints)
            if limit_error:
                self._telemetry(STATE_ERROR, ERR_PARAM, EVENT_ERROR, None)
                return self._fail(limit_error, ERR_PARAM, joints, centi, planned=True)
            self._publish_plan(joints, trajectory, plan, start)
            deg = [item / 100.0 for item in centi]
            self.get_logger().info("规划成功，各轴角度(度)：%s" % format_deg(deg))
            self.get_logger().info("路径点 %d 个。默认只把终点六个角度发给机械臂。" % len(trajectory.points))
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
            if self.dry_run:
                self._log_motion(centi)
                self._telemetry(STATE_IK, ERR_OK, EVENT_IK, centi)
                return self._ok(
                    "规划成功，dry_run 未发送。角度(度)：%s" % format_deg(deg),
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
        if self.dry_run or (not send and not self.require_feedback):
            self.get_logger().warning("没有新鲜的轴反馈，规划起点用 joint2=-0.7，其余为零。")
            return [0.0, -0.7, 0.0, 0.0, 0.0, 0.0], None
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

    def _publish_plan(self, joints, trajectory, plan, start):
        degrees = Float64MultiArray()
        degrees.data = [math.degrees(item) for item in joints]
        self.deg_pub.publish(degrees)
        self.traj_pub.publish(trajectory)
        display = DisplayTrajectory()
        display.model_id = "jxb"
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
