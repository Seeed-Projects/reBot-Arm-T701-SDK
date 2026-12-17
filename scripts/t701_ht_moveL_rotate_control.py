#!/usr/bin/env python3
"""MoveL 末端定点旋转和圆锥轨迹 / Fixed-position rotations and cone."""
import numpy as np
from scipy.spatial.transform import Rotation

from Lib.ArmManager import ArmManager, select_mode


def rotations():
    # Rotate around the local axes, then sweep a 10-degree cone without
    # accumulating a full turn on the wrist.
    for axis, angle in (("z", 30), ("y", 15), ("x", -15)):
        yield Rotation.from_euler(axis, angle, degrees=True).as_matrix(), 3.0
        yield np.eye(3), 3.0
    tilt = Rotation.from_euler("y", 10, degrees=True).as_matrix()
    for angle in range(0, 361, 45):
        turn = Rotation.from_euler("z", angle, degrees=True).as_matrix()
        yield turn @ tilt @ turn.T, 1.5
    yield np.eye(3), 1.5


def run(mgr):
    mgr.prepare()
    initial = {side: mgr[side].forward_kinematics() for side in mgr.sides}
    for delta, duration in rotations():
        jobs = {}
        for side, pose in initial.items():
            mirror = np.diag([1, -1, 1]) if side == "right" else np.eye(3)
            rotation = pose["rotation"] @ mirror @ delta @ mirror
            jobs[side] = lambda arm, p=pose["position"], r=rotation: arm.moveL(
                p, r, duration=duration, use_spline=True)
        for side, result in mgr.run(jobs).items():
            if result is not True:
                raise RuntimeError(f"{side}: 旋转未完成 / Rotation failed: {result}")
    mgr.finish()


if __name__ == "__main__":
    with ArmManager(select_mode()) as manager:
        run(manager)
