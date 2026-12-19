#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""人脸跟踪：六轴一起动，让相机光轴对准人脸，并尽量把人脸留在视场里。

相机坐标系 camera_link 与 tool0 同向：+X 光轴，+Y 左，+Z 上。
人脸位置用 base_link，单位米。
"""
from __future__ import print_function

import math
import xml.etree.ElementTree as ET

import numpy as np

JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]


def _finite(value):
    value = float(value)
    return not math.isnan(value) and not math.isinf(value)


def rpy_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ], dtype=float)


def axis_angle_matrix(axis, angle):
    axis = np.asarray(axis, dtype=float)
    norm = np.linalg.norm(axis)
    if norm < 1e-12:
        return np.eye(3)
    x, y, z = axis / norm
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return np.array([
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ], dtype=float)


def matrix_rpy(rotation):
    rotation = np.asarray(rotation, dtype=float)
    pitch = math.atan2(-rotation[2, 0], math.hypot(rotation[0, 0], rotation[1, 0]))
    if abs(abs(pitch) - math.pi / 2.0) < 1e-9:
        roll = 0.0
        yaw = math.atan2(-rotation[0, 1], rotation[1, 1])
        if pitch < 0:
            yaw = -yaw
    else:
        roll = math.atan2(rotation[2, 1], rotation[2, 2])
        yaw = math.atan2(rotation[1, 0], rotation[0, 0])
    return roll, pitch, yaw


def _origin_of(joint):
    xyz = np.zeros(3)
    rpy = (0.0, 0.0, 0.0)
    origin = joint.find("origin")
    if origin is not None:
        if origin.get("xyz"):
            xyz = np.array([float(v) for v in origin.get("xyz").split()], dtype=float)
        if origin.get("rpy"):
            rpy = tuple(float(v) for v in origin.get("rpy").split())
    axis = np.array([1.0, 0.0, 0.0])
    axis_tag = joint.find("axis")
    if axis_tag is not None and axis_tag.get("xyz"):
        axis = np.array([float(v) for v in axis_tag.get("xyz").split()], dtype=float)
    lower, upper = -math.pi, math.pi
    limit = joint.find("limit")
    if limit is not None:
        lower = float(limit.get("lower", lower))
        upper = float(limit.get("upper", upper))
    return xyz, rpy, axis, lower, upper


class FaceTracker(object):
    def __init__(
        self,
        urdf_xml,
        hfov_deg=70.0,
        vfov_deg=55.0,
        keep_ratio=0.55,
        look_gain=4.0,
        range_gain=1.2,
        max_step_deg=2.0,
        max_look_rate_deg=50.0,
        damping=0.04,
    ):
        if not urdf_xml:
            raise RuntimeError("没有 robot_description，无法建立相机运动学")
        self.hfov = math.radians(float(hfov_deg))
        self.vfov = math.radians(float(vfov_deg))
        self.keep_ratio = float(keep_ratio)
        self.look_gain = float(look_gain)
        self.range_gain = float(range_gain)
        self.max_step = math.radians(float(max_step_deg))
        self.max_look_rate = math.radians(float(max_look_rate_deg))
        self.damping = float(damping)
        self.chain = self._load_chain(urdf_xml)
        self.limits = [(item["lower"], item["upper"]) for item in self.chain if item["revolute"]]
        if len(self.limits) != 6:
            raise RuntimeError("相机运动学链上不是 6 个转动关节")
        self._last_joints = [0.0] * 6

    def _load_chain(self, urdf_xml):
        root = ET.fromstring(urdf_xml)
        joints = {joint.get("name"): joint for joint in root.findall("joint")}
        by_child = {}
        for joint in root.findall("joint"):
            child = joint.find("child")
            if child is not None:
                by_child[child.get("link")] = joint
        names = []
        link = "camera_link"
        while link != "base_link":
            joint = by_child.get(link)
            if joint is None:
                raise RuntimeError("URDF 里没有从 base_link 到 camera_link 的链")
            names.append(joint.get("name"))
            parent = joint.find("parent")
            link = parent.get("link")
        names.reverse()
        chain = []
        for name in names:
            joint = joints[name]
            xyz, rpy, axis, lower, upper = _origin_of(joint)
            chain.append({
                "name": name,
                "revolute": joint.get("type") == "revolute",
                "xyz": xyz,
                "rpy": rpy,
                "axis": axis,
                "lower": lower,
                "upper": upper,
            })
        return chain

    def fk(self, joints):
        joints = [float(v) for v in joints]
        if len(joints) != 6:
            raise ValueError("需要 6 个关节角")
        rotation = np.eye(3)
        position = np.zeros(3)
        axes = []
        origins = []
        qi = 0
        for item in self.chain:
            position = position + rotation.dot(item["xyz"])
            rotation = rotation.dot(rpy_matrix(*item["rpy"]))
            if item["revolute"]:
                axes.append(rotation.dot(item["axis"]))
                origins.append(position.copy())
                rotation = rotation.dot(axis_angle_matrix(item["axis"], joints[qi]))
                qi += 1
        return position, rotation, axes, origins

    def camera_pose(self, joints):
        position, rotation, _axes, _origins = self.fk(joints)
        return position, rotation

    def jacobian(self, joints):
        position, rotation, axes, origins = self.fk(joints)
        jac = np.zeros((6, 6))
        for index in range(6):
            axis = axes[index]
            jac[0:3, index] = np.cross(axis, position - origins[index])
            jac[3:6, index] = axis
        return jac, position, rotation

    def observe(self, joints, face_xyz):
        face = np.asarray(face_xyz, dtype=float)
        position, rotation = self.camera_pose(joints)
        delta = face - position
        distance = float(np.linalg.norm(delta))
        face_cam = rotation.T.dot(delta)
        if distance < 1e-6:
            yaw = 0.0
            pitch = 0.0
            look = 0.0
            in_front = False
        else:
            yaw = math.atan2(face_cam[1], face_cam[0])
            pitch = math.atan2(face_cam[2], face_cam[0])
            look = math.acos(max(-1.0, min(1.0, face_cam[0] / distance)))
            in_front = face_cam[0] > 0.0
        half_h = 0.5 * self.hfov
        half_v = 0.5 * self.vfov
        keep_h = half_h * self.keep_ratio
        keep_v = half_v * self.keep_ratio
        in_fov = in_front and abs(yaw) <= half_h and abs(pitch) <= half_v
        in_keep = in_front and abs(yaw) <= keep_h and abs(pitch) <= keep_v
        return {
            "camera_xyz": position,
            "camera_rotation": rotation,
            "face_cam": face_cam,
            "range_m": distance,
            "yaw_rad": yaw,
            "pitch_rad": pitch,
            "look_rad": look,
            "in_front": in_front,
            "in_fov": in_fov,
            "in_keep": in_keep,
            "half_hfov_rad": half_h,
            "half_vfov_rad": half_v,
        }

    def clamp(self, joints):
        out = []
        for value, (lower, upper) in zip(joints, self.limits):
            out.append(min(upper, max(lower, float(value))))
        return out

    def step(self, joints, face_xyz, hold_range_m, dt):
        joints = self.clamp(joints)
        dt = max(float(dt), 1e-3)
        info = self.observe(joints, face_xyz)
        face = np.asarray(face_xyz, dtype=float)
        jac, position, rotation = self.jacobian(joints)
        optical = rotation[:, 0]
        delta = face - position
        distance = float(np.linalg.norm(delta))
        if distance < 1e-4:
            info["joints"] = list(joints)
            info["moved"] = False
            return list(joints), info

        desired = delta / distance
        if not info["in_front"]:
            # 人脸在相机后方时，先朝偏航误差更大的一侧转。
            side = 1.0 if info["yaw_rad"] >= 0.0 else -1.0
            desired = rotation.dot(np.array([-0.2, side, 0.0]))
            desired = desired / np.linalg.norm(desired)

        axis = np.cross(optical, desired)
        axis_norm = float(np.linalg.norm(axis))
        angle = math.atan2(axis_norm, float(np.dot(optical, desired)))
        if axis_norm < 1e-9:
            omega = np.zeros(3)
        else:
            rate = min(self.max_look_rate, self.look_gain * angle)
            omega = axis / axis_norm * rate

        hold = float(hold_range_m) if hold_range_m and hold_range_m > 0.05 else distance
        range_rate = self.range_gain * (distance - hold)
        range_rate = max(-0.08, min(0.08, range_rate))
        # 指向误差大，或已经靠近视场边缘时，先转相机，少做靠近。
        look_deg = math.degrees(info["look_rad"])
        if (not info["in_keep"]) or look_deg > 8.0:
            range_rate = 0.0
        elif look_deg > 3.0:
            range_rate *= 0.35
        linear = desired * range_rate

        twist = np.concatenate([linear, omega])
        candidate, predicted = self._best_step(joints, face, jac, twist, dt, info)
        if info["in_fov"] and not predicted["in_fov"]:
            candidate, predicted = self._best_step(
                joints, face, jac, np.concatenate([np.zeros(3), omega]), dt, info)
        if not self._acceptable(info, predicted):
            candidate, predicted = self._best_step(
                joints, face, jac, np.concatenate([np.zeros(3), omega]), dt, info)
        if not self._acceptable(info, predicted):
            candidate = list(joints)
            predicted = dict(info)

        moved = any(abs(candidate[i] - joints[i]) > math.radians(0.02) for i in range(6))
        predicted = dict(predicted)
        predicted["joints"] = list(candidate)
        predicted["moved"] = moved
        predicted["hold_range_m"] = hold
        return candidate, predicted

    def _locked_joints(self, joints, dq):
        locked = [False] * 6
        margin = math.radians(0.4)
        for index, (value, delta) in enumerate(zip(joints, dq)):
            lower, upper = self.limits[index]
            if value <= lower + margin and delta < 0.0:
                locked[index] = True
            elif value >= upper - margin and delta > 0.0:
                locked[index] = True
        return locked

    def _solve_dq(self, jac, twist, locked):
        reduced = jac.copy()
        for index, lock in enumerate(locked):
            if lock:
                reduced[:, index] = 0.0
        jjt = reduced.dot(reduced.T) + (self.damping ** 2) * np.eye(6)
        dq = reduced.T.dot(np.linalg.solve(jjt, twist))
        for index, lock in enumerate(locked):
            if lock:
                dq[index] = 0.0
        # 远离限位，减少某一轴先顶死。
        mid = np.array([(lower + upper) * 0.5 for lower, upper in self.limits])
        span = np.array([max(upper - lower, 1e-3) for lower, upper in self.limits])
        pull = -0.15 * (np.asarray(self._last_joints) - mid) / span
        gram = reduced.dot(reduced.T) + (self.damping ** 2) * np.eye(6)
        projector = np.eye(6) - reduced.T.dot(np.linalg.solve(gram, reduced))
        dq = dq + projector.dot(pull)
        for index, lock in enumerate(locked):
            if lock:
                dq[index] = 0.0
        return dq

    def _apply_dq(self, joints, dq, dt, scale):
        step = np.asarray(dq, dtype=float) * float(dt) * float(scale)
        peak = float(np.max(np.abs(step))) if len(step) else 0.0
        if peak > self.max_step:
            step = step * (self.max_step / peak)
        return self.clamp([joints[i] + float(step[i]) for i in range(6)])

    def _acceptable(self, current, predicted):
        if predicted["look_rad"] + math.radians(0.15) < current["look_rad"]:
            return True
        if current["in_fov"] and predicted["in_fov"] and predicted["look_rad"] <= current["look_rad"] + math.radians(0.4):
            return True
        if (not current["in_fov"]) and predicted["look_rad"] < current["look_rad"]:
            return True
        return False

    def _best_step(self, joints, face, jac, twist, dt, current):
        self._last_joints = list(joints)
        locked = [False] * 6
        best = list(joints)
        best_info = dict(current)
        scale = 1.0
        for _attempt in range(6):
            dq = self._solve_dq(jac, twist, locked)
            locked = self._locked_joints(joints, dq)
            dq = self._solve_dq(jac, twist, locked)
            candidate = self._apply_dq(joints, dq, dt, scale)
            predicted = self.observe(candidate, face)
            if self._acceptable(current, predicted):
                if (not current["in_fov"]) or predicted["in_fov"] or predicted["look_rad"] < current["look_rad"]:
                    return candidate, predicted
            if predicted["look_rad"] < best_info["look_rad"]:
                best, best_info = candidate, predicted
            scale *= 0.5
        if self._acceptable(current, best_info):
            return best, best_info
        return list(joints), dict(current)


def face_from_camera(camera_xyz, camera_rotation, face_cam):
    camera_xyz = np.asarray(camera_xyz, dtype=float)
    face_cam = np.asarray(face_cam, dtype=float)
    return camera_xyz + np.asarray(camera_rotation, dtype=float).dot(face_cam)


def parse_face_xyz(payload, camera_xyz=None, camera_rotation=None):
    """从跟踪报文取出 base_link 下的人脸坐标，单位米。"""
    if all(key in payload and payload[key] is not None for key in ("face_x_mm", "face_y_mm", "face_z_mm")):
        xyz = [
            float(payload["face_x_mm"]) / 1000.0,
            float(payload["face_y_mm"]) / 1000.0,
            float(payload["face_z_mm"]) / 1000.0,
        ]
        for name, value in zip(("face_x_mm", "face_y_mm", "face_z_mm"), xyz):
            if not _finite(value) or abs(value) > 2.0:
                raise ValueError("%s 超出 ±2000 毫米" % name)
        return xyz
    if all(key in payload and payload[key] is not None for key in ("cam_face_x_mm", "cam_face_y_mm", "cam_face_z_mm")):
        if camera_xyz is None or camera_rotation is None:
            raise ValueError("还没有相机位姿，不能用相机坐标系下的人脸位置")
        face_cam = [
            float(payload["cam_face_x_mm"]) / 1000.0,
            float(payload["cam_face_y_mm"]) / 1000.0,
            float(payload["cam_face_z_mm"]) / 1000.0,
        ]
        for name, value in zip(("cam_face_x_mm", "cam_face_y_mm", "cam_face_z_mm"), face_cam):
            if not _finite(value) or abs(value) > 2.0:
                raise ValueError("%s 超出 ±2000 毫米" % name)
        base = face_from_camera(camera_xyz, camera_rotation, face_cam)
        return [float(base[0]), float(base[1]), float(base[2])]
    raise ValueError("跟踪目标要给出 face_x_mm/face_y_mm/face_z_mm，或 cam_face_x_mm/cam_face_y_mm/cam_face_z_mm")
