#!/usr/bin/env python3
"""
moveL 位置控制示例（左臂 / 右臂 / 双臂）
"""

import sys

import numpy as np

from Lib import T701HT
from Lib.ArmManager import ArmManager

NO_FEEDBACK = 999.0
def gravity_torque(arm, q=None):
    q = np.asarray(arm.get_current_pos() if q is None else q, dtype=float)
    if q.shape != (arm.motor_count,) or not np.isfinite(q).all() or (q == NO_FEEDBACK).any():
        raise RuntimeError("关节位置反馈无效")
    tau = np.asarray(arm.get_Gravity(q), dtype=float)
    limits = np.asarray(arm.max_torque, dtype=float)
    if (tau.shape != q.shape or limits.shape != q.shape or not np.isfinite(tau).all()
            or not ((limits > 0) & np.isfinite(limits)).all()):
        raise RuntimeError("重力补偿力矩或限幅无效")
    return np.clip(tau, -limits, limits)


# 相对当前末端位置的直线位移（米）和用时（秒）
MOVES = [
    ([0.10, 0.00, 0.00], 2.0, "沿 X 走 10cm"),
    ([0.00, 0.08, 0.00], 1.5, "沿 Y 走 8cm"),
    ([-0.04, -0.04, 0.04], 2.0, "斜向 (X-4, Y-4, Z+4)cm"),
]


class MoveLArm:
    moveL = T701HT.moveL
    _execute_trajectory = T701HT._execute_trajectory

    def __init__(self, arm):
        self.arm = arm

    def __getattr__(self, name):
        return getattr(self.arm, name)

    def get_Gravity(self, q=None):
        return gravity_torque(self.arm)


def line(arm, delta, duration):
    """相对当前位姿直线移动；姿态保持不变。"""
    fk = arm.forward_kinematics()
    return MoveLArm(arm).moveL(
        target_position=np.asarray(fk["position"], dtype=float) + np.asarray(delta, dtype=float),
        target_rotation=np.asarray(fk["rotation"], dtype=float),
        duration=duration, use_spline=True,
    )


def square(arm, side=0.07, duration=3.0):
    """走一个正方形再回起点，演示多段笛卡尔路径。"""
    fk = arm.forward_kinematics()
    start = np.asarray(fk["position"], dtype=float)
    rotation = np.asarray(fk["rotation"], dtype=float)
    corners = [start,
               start - [side, 0.0, 0.0],
               start - [side, side, 0.0],
               start - [0.0, side, 0.0],
               start]
    waypoints = [{"position": p, "rotation": rotation} for p in corners]

    trajectory, fraction = arm.compute_cartesian_path(waypoints)
    if trajectory is None or fraction < 0.99:
        print(f"    路径不完整 ({fraction * 100:.1f}%)，跳过")
        return False
    stamps = arm.compute_time_parameterization(trajectory, duration=duration)
    trajectory, stamps, velocities = arm.smooth_trajectory_spline(trajectory, stamps)
    return MoveLArm(arm)._execute_trajectory(trajectory, stamps, velocities)


def run_demo(mgr, label, job):
    """同一动作用到每条选中的臂，并行执行。"""
    print(f"\n{label}")
    for side, result in mgr.run(job).items():
        if isinstance(result, Exception):
            raise RuntimeError(f"{side}: {label} 失败") from result
        if not result:
            raise RuntimeError(f"{side}: {label} 路径未完成")
        print(f"  {side}: 完成")


def main():
    choice = input("选择臂（1=左 2=右 3=双臂）：").strip()
    mode = {"1": "left", "2": "right", "3": "both"}.get(choice)
    if mode is None:
        sys.exit("无效输入")

    with ArmManager(mode) as mgr:
        mgr.print_summary()
        mgr.prepare()  # 回零位 → 到初始位置

        for delta, duration, label in MOVES:
            run_demo(mgr, f"moveL {label}（{duration}s）",
                     lambda arm, d=delta, t=duration: line(arm, d, t))

        run_demo(mgr, "正方形轨迹（7cm 边长）", lambda arm: square(arm))

        mgr.finish()  # 回零位 → 制动
        for side in mgr.sides:
            print(f"{side} 当前关节: {np.round(mgr[side].get_current_pos(), 3).tolist()}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n用户中断")
