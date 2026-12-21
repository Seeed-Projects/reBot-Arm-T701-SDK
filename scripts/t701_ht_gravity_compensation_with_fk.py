#!/usr/bin/env python3
"""双臂重力补偿 + 正运动学输出。1=左臂 2=右臂 3=双臂

补偿类脚本：不移动到目标位置，直接从当前姿态开始补偿。
"""

import sys
import time

import numpy as np

from Lib.ArmManager import ArmManager

NO_FEEDBACK = 999.0

def fetch_feedback(arm, timeout=1.0, poll=0.05):
    t0 = time.monotonic()
    previous = [s.num for s in arm.get_current_state()]
    seen = set()
    while True:
        arm.send_get_motor_state_cmd()
        time.sleep(poll)
        states = arm.get_current_state()
        seen.update(i for i, (s, old) in enumerate(zip(states, previous)) if s.num != old)
        previous = [s.num for s in states]
        if len(states) == arm.motor_count and len(seen) == arm.motor_count:
            break
        if time.monotonic() - t0 >= timeout:
            break
    stale = set(range(arm.motor_count)) - seen
    return states, arm.get_current_state_gripper() if arm.has_gripper else None, stale

NO_FEEDBACK = 999.0

def gravity_torque(arm, q=None):
    q = np.asarray(arm.get_current_pos() if q is None else q, dtype=float)
    if q.shape != (arm.motor_count,) or not np.isfinite(q).all() or (q == NO_FEEDBACK).any():
        raise RuntimeError("关节位置反馈无效")
    signs = arm.joint_signs
    tau = np.asarray(arm.get_Gravity(signs * q), dtype=float)
    limits = np.asarray(arm.max_torque, dtype=float)
    if (tau.shape != q.shape or limits.shape != q.shape or not np.isfinite(tau).all()
            or not ((limits > 0) & np.isfinite(limits)).all()):
        raise RuntimeError("重力补偿力矩或限幅无效")
    return np.clip(signs * tau, -limits, limits)



def rot_to_euler(R):
    """旋转矩阵 → ZYX 欧拉角（度）。"""
    sy = np.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)
    if sy >= 1e-6:
        return np.degrees([np.arctan2(R[2, 1], R[2, 2]),
                           np.arctan2(-R[2, 0], sy),
                           np.arctan2(R[1, 0], R[0, 0])])
    return np.degrees([np.arctan2(-R[1, 2], R[1, 1]),
                       np.arctan2(-R[2, 0], sy),
                       0.0])


next_report = 0.0


def report(samples):
    global next_report
    now = time.monotonic()
    if now < next_report:
        return
    next_report = now + 0.1
    for side, (arm, q, tau) in samples.items():
        fk = arm.forward_kinematics(q * arm.joint_signs)
        print(f"\n===== {side} =====")
        print(f"关节角度(度): {[f'{np.degrees(a):7.2f}' for a in q]}")
        print(f"重力力矩(Nm): {[f'{t:7.2f}' for t in tau]}")
        if fk:
            p = fk["position"]
            e = rot_to_euler(fk["rotation"])
            print(f"末端位置(m) : x={p[0]:8.4f} y={p[1]:8.4f} z={p[2]:8.4f}")
            print(f"欧拉角(度)  : R={e[0]:7.2f} P={e[1]:7.2f} Y={e[2]:7.2f}")
    print("\n" + "=" * 70)


if __name__ == "__main__":
    mode = {"1": "left", "2": "right", "3": "both"}.get(
        input("选择臂（1=左臂 2=右臂 3=双臂）：").strip())
    if mode is None:
        sys.exit("无效输入")
    with ArmManager(mode) as mgr:
        try:
            checked = mgr.run(fetch_feedback)
            for side in mgr.sides:
                result = checked[side]
                if isinstance(result, Exception) or result[2] or len(result[0]) != mgr[side].motor_count:
                    raise RuntimeError(f"{side} 关节反馈超时")
                if any(state.fw_version.data32 == 0 or state.fault or not np.isfinite(state.position)
                       or state.position == NO_FEEDBACK for state in result[0]):
                    raise RuntimeError(f"{side} 关节反馈无效或电机故障")
            while True:
                samples = {}
                for side, arm in mgr.arms.items():
                    q = arm.get_current_pos()
                    samples[side] = arm, q, gravity_torque(arm, q)
                for arm, _, tau in samples.values():
                    if arm.has_gripper:
                        arm.gripper_control_MIT(0, 0, 0, 0, 0, send=False)
                    arm.pos_vel_tqe_kp_kd(np.zeros(7), np.zeros(7), tau,
                                            np.zeros(7), np.zeros(7))
                report(samples)
                time.sleep(0.002)
        except KeyboardInterrupt:
            print("\n\n程序被中断")
        except Exception as error:
            print(f"\n错误: {error}")
