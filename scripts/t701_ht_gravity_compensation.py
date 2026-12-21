#!/usr/bin/env python3
"""七轴实测角计算重力矩，使用零增益 MIT 下发。"""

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

ZERO = np.zeros(7)


def check_position(q):
    if not np.isfinite(q).all() or (q == NO_FEEDBACK).any():
        raise RuntimeError("关节位置反馈无效")


def check_feedback(arm):
    """各关节都收到新反馈后才允许启动。"""
    states, _, stale = fetch_feedback(arm)
    if stale:
        raise RuntimeError(f"J{min(stale)+1} 反馈超时")
    if len(states) != arm.motor_count:
        raise RuntimeError("关节反馈数量不匹配")
    for i, state in enumerate(states, 1):
        if (state.fw_version.data32 == 0 or state.fault
                or not np.isfinite(state.position) or state.position == NO_FEEDBACK):
            raise RuntimeError(f"J{i} 反馈无效或电机故障")


def gravity_torque(arm, q=None, friction=None):
    """电机角转为 URDF 角，模型力矩转回电机坐标后限幅。"""
    if q is None:
        q = arm.get_current_pos()
    q = np.asarray(q)
    if q.shape != (arm.motor_count,):
        raise RuntimeError("关节反馈数量不匹配")
    check_position(q)
    signs = arm.joint_signs
    model_tau = np.asarray(arm.get_Gravity(signs * q), dtype=float)
    if model_tau.shape != q.shape:
        raise RuntimeError("重力补偿力矩维数无效")
    tau = signs * model_tau
    if friction is not None:
        tau += friction(arm)
    if tau.shape != q.shape or not np.isfinite(tau).all():
        raise RuntimeError("重力补偿力矩无效或超限")
    limits = arm.max_torque
    if limits.shape != q.shape or not ((limits > 0) & np.isfinite(limits)).all():
        raise RuntimeError("关节力矩限幅无效")
    return np.clip(tau, -limits, limits, out=tau)


def send_torque(arm, tau, kd=ZERO):
    if arm.has_gripper and not arm.gripper_control_MIT(0, 0, 0, 0, 0, send=False):
        raise RuntimeError("夹爪指令被拒绝")
    if not arm.pos_vel_tqe_kp_kd(ZERO, ZERO, tau, ZERO, kd):
        raise RuntimeError("MIT 指令被拒绝")


def compensate(arms, friction=None, kd=ZERO):
    samples = {}
    for side, arm in arms.items():
        q = arm.get_current_pos()
        samples[side] = arm, q, gravity_torque(arm, q, friction)
    for arm, _, tau in samples.values():
        send_torque(arm, tau, kd)
    return samples


def print_torques(samples, label="重力补偿力矩"):
    for side, (_, _, tau) in samples.items():
        print(f"{side} {label}: {np.round(tau, 2)}")
    print("-" * 60)


def main(mgr, report=print_torques, *, friction=None, kd=ZERO, dt=0.002):
    checked = mgr.run(check_feedback)
    for side in mgr.sides:
        result = checked[side]
        if isinstance(result, Exception):
            raise RuntimeError(f"{side} {result}") from result

    while True:
        report(compensate(mgr.arms, friction, kd))
        time.sleep(dt)


def run(report=print_torques, *, title=None, **options):
    mode = {"1": "left", "2": "right", "3": "both"}.get(
        input("选择臂（1=左 2=右 3=双臂）：").strip())
    if mode is None:
        sys.exit("无效输入")

    with ArmManager(mode) as mgr:
        try:
            if title:
                print("=" * 60, title, "=" * 60, sep="\n")
            main(mgr, report, **options)
        except KeyboardInterrupt:
            print("\n\n程序被中断")
        except Exception as error:
            print(f"\n错误: {error}")


if __name__ == "__main__":
    run()
