#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""不接视觉、不驱动电机，检查人脸跟踪会不会把目标留在视场里。"""
from __future__ import print_function

import math
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import face_track


def load_urdf(payload):
    model = os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        "jxb_description",
        "urdf",
        "jxb.urdf.xacro",
    )
    if not os.path.isfile(model):
        from ament_index_python.packages import get_package_share_directory
        model = os.path.join(get_package_share_directory("jxb_description"), "urdf", "jxb.urdf.xacro")
    xml = subprocess.check_output(
        ["xacro", model, "payload:=%s" % ("true" if payload else "false")]
    )
    return xml.decode("utf-8")


def camera_face(tracker, offset):
    position, rotation = tracker.camera_pose([0.0] * 6)
    return face_track.face_from_camera(position, rotation, offset)


def run_case(tracker, face_fn, seconds=5.0, dt=0.05):
    joints = [0.0] * 6
    face0 = face_fn(0.0)
    info = tracker.observe(joints, face0)
    hold = info["range_m"]
    lost = 0
    recovered = info["in_fov"]
    steps = int(seconds / dt)
    for index in range(steps):
        face = face_fn(index * dt)
        joints, info = tracker.step(joints, face, hold, dt)
        if info["in_fov"]:
            recovered = True
        elif recovered:
            lost += 1
    return info, lost, steps


def main():
    failed = 0
    for payload in (False, True):
        tracker = face_track.FaceTracker(load_urdf(payload))
        start = camera_face(tracker, [0.70, 0.10, 0.04])
        info, lost, steps = run_case(
            tracker,
            lambda t, start=start: [
                start[0],
                start[1] + 0.16 * math.sin(0.9 * t),
                start[2] + 0.04 * math.sin(0.5 * t),
            ],
        )
        name = "带载" if payload else "不带载"
        if (not info["in_fov"]) or lost:
            print("失败 %s 慢速移动：lost=%d/%d look=%.2f" % (
                name, lost, steps, math.degrees(info["look_rad"])))
            failed += 1
        else:
            print("通过 %s 慢速移动，末端指向误差 %.2f°" % (name, math.degrees(info["look_rad"])))

        outside = camera_face(tracker, [0.50, 0.50, 0.04])
        info, lost, steps = run_case(tracker, lambda t, outside=outside: outside, seconds=3.0)
        if not info["in_fov"]:
            print("失败 %s 从视场外收回：look=%.2f" % (name, math.degrees(info["look_rad"])))
            failed += 1
        else:
            print("通过 %s 从视场外收回，指向误差 %.2f°" % (name, math.degrees(info["look_rad"])))
    if failed:
        print("跟踪自检失败 %d 项" % failed)
        return 1
    print("跟踪自检全部通过")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
