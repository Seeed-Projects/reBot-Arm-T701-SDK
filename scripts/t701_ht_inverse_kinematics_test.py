#!/usr/bin/env python3
"""逆运动学验证：1=左臂 2=右臂 3=双臂

用当前位姿做 FK → 再用该位姿做 IK → 比较解与当前角度的偏差。
"""

import sys
import time

import numpy as np

from Lib.ArmManager import ArmManager


def verify(side, arm):
    """当前姿态 → FK → IK → 误差。"""
    arm.send_get_motor_state_cmd()
    time.sleep(0.05)
    current = arm.get_current_pos()
    fk = arm.forward_kinematics(current)
    if fk is None:
        print(f"{side}臂: FK 失败")
        return

    ik = arm.inverse_kinematics(fk["position"], fk["rotation"], current)
    if ik is None:
        print(f"{side}臂: IK 求解失败")
        return

    err = np.abs(current - ik)
    print(f"{side}臂: 最大逆解误差 {np.max(err):.4f} rad, "
          f"平均 {np.mean(err):.4f} rad  "
          f"{'✅' if np.max(err) < 0.01 else '⚠'}")


def main(mgr):
    try:
        while True:
            print("\n" + "=" * 60)
            for side in mgr.sides:
                verify(side, mgr[side])
            time.sleep(0.5)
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
