#!/usr/bin/env python3
"""正运动学测试：1=左臂 2=右臂 3=双臂

读取当前关节角，打印末端位置、RPY 欧拉角和 4×4 齐次变换矩阵。
"""

import sys
import time

import numpy as np

from Lib.ArmManager import ArmManager


def rot_to_euler(rot):
    """旋转矩阵 → rpy 角（度）。"""
    sy = np.sqrt(rot[0, 0] * rot[0, 0] + rot[1, 0] * rot[1, 0])
    if sy >= 1e-6:
        x = np.arctan2(rot[2, 1], rot[2, 2])
        y = np.arctan2(-rot[2, 0], sy)
        z = np.arctan2(rot[1, 0], rot[0, 0])
    else:
        x = np.arctan2(-rot[1, 2], rot[1, 1])
        y = np.arctan2(-rot[2, 0], sy)
        z = 0.0
    return np.degrees([x, y, z])


def show(side, arm):
    """刷新状态并打印末端位姿。"""
    arm.send_get_motor_state_cmd()
    time.sleep(0.05)
    fk = arm.forward_kinematics(arm.get_current_pos())
    if fk is None:
        return
    e = rot_to_euler(fk["rotation"])
    p = fk["position"]
    print(f"{side}臂: pos=({p[0]:.4f}, {p[1]:.4f}, {p[2]:.4f}) m, "
          f"rpy=({e[0]:.2f}, {e[1]:.2f}, {e[2]:.2f}) deg")
    print("齐次变换矩阵 T =")
    print(np.array2string(fk["transform"], precision=4, floatmode="fixed", suppress_small=True))


def main(mgr):
    try:
        while True:
            print("\n" + "=" * 60)
            for side in mgr.sides:
                show(side, mgr[side])
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("\n\n程序被中断")


if __name__ == "__main__":
    mode = {"1": "left", "2": "right", "3": "both"}.get(
        input("选择臂（1=左 2=右 3=双臂）：").strip())
    if mode is None:
        sys.exit("无效输入")

    with ArmManager(mode) as mgr:
        try:
            main(mgr)
        finally:
            print("\n所有电机已停止")
