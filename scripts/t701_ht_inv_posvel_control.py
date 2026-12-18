#!/usr/bin/env python3
"""T701-HT 逆解到点演示。回零后逐点校验逆解并用 moveJ 到点，最后回零制动。"""

import signal
import time

import numpy as np

from Lib.ArmManager import ArmManager, INIT_LEFT, mirror_pose

MOVE_TIMEOUT = 15.0
IK_TOLERANCE = 1e-4  # 位置（m）和姿态（rad）分别校验
GRIP_OPEN, GRIP_CLOSE = 1.6, 0.0
GRIP_VEL, GRIP_TQ = 0.8, 0.5

# 抬腕时 J4 目标角不变，给位置控制留出纠偏速度（rad/s）。
WRIST_MIN_SPEED = [0, 0, 0, 0.10, 0, 0, 0]
# 动作名、左臂电机角、是否开合夹爪、速度下限。右臂角度取反。
STEPS = [
    ("初始姿态", INIT_LEFT, True, None),
    ("抬起上翘手腕", [-0.7, 0, 0, -1.87, 0, 0, 0.77], True, WRIST_MIN_SPEED),
    ("前伸", [-0.4, 0, 0, -1.97, 0, 0, 1.57], True, None),
    ("收回至初始姿态", INIT_LEFT, False, None),
]


class IKError(Exception):
    """逆解或回验失败时取消后续动作并回零。"""


def select_arm():
    modes = {"1": "left", "2": "right", "3": "both"}
    while True:
        choice = input("选臂后将回零、运动并开合夹爪（1=左臂 2=右臂 3=双臂）：").strip()
        if choice in modes:
            return modes[choice]
        print("输入无效，请输入 1、2 或 3。")


def read_positions(mgr):
    """同时请求各臂反馈，等每个关节至少更新一次。"""
    previous = {s: [m.num for m in arm.get_current_state()] for s, arm in mgr.arms.items()}
    deadline = time.monotonic() + 1.0
    while True:
        for arm in mgr:
            arm.send_get_motor_state_cmd()
        time.sleep(0.02)
        positions, stale = {}, []
        for side, arm in mgr.arms.items():
            states = arm.get_current_state()
            if len(states) != arm.motor_count or len(previous[side]) != arm.motor_count:
                raise RuntimeError(f"{side} 关节反馈数量不匹配")
            for i, m in enumerate(states):
                if m.num == previous[side][i]:
                    stale.append(f"{side} J{i+1}")
                elif m.fault or not np.isfinite(m.position) or m.position == 999.0:
                    raise RuntimeError(f"{side} J{i+1} 反馈无效，位置 {m.position}，故障码 {m.fault}")
            positions[side] = np.array([m.position for m in states])
        if not stale:
            return positions
        if time.monotonic() >= deadline:
            raise RuntimeError(f"{', '.join(stale)} 反馈超时")


def solve_target(side, arm, left):
    """用参考角生成目标位姿，逆解通过正解回验后转回电机角。"""
    signs = arm.joint_signs
    if signs.shape != (arm.motor_count,) or not np.isin(signs, [-1, 1]).all():
        raise ValueError(f"{side} joint_signs 配置无效")
    seed = signs * (left if side == "left" else mirror_pose(left))
    target = arm.forward_kinematics(seed)
    if target is None:
        raise IKError(f"{side} 目标位姿正解失败")
    pos, rot = np.asarray(target["position"]), target["rotation"]
    print(f"{side} 目标 TCP 位置 (m)  {np.round(pos, 4)}")
    start = time.monotonic()
    q = arm.inverse_kinematics(pos, rot, init_q=seed, max_iter=50, multi_init=False)
    elapsed = time.monotonic() - start
    if q is None or np.shape(q) != seed.shape or not np.isfinite(q).all():
        raise IKError(f"{side} 逆解失败")
    solved = arm.forward_kinematics(q)
    if solved is None:
        raise IKError(f"{side} 逆解回验正解失败")
    pos_err = np.linalg.norm(pos - solved["position"])
    cos_angle = (np.trace(rot.T @ solved["rotation"]) - 1) / 2
    rot_err = np.arccos(np.clip(cos_angle, -1, 1))
    print(f"{side} 逆解 {elapsed*1000:.3f} ms，模型回验误差  位置 {pos_err:.3g} m，姿态 {rot_err:.3g} rad")
    if not (pos_err <= IK_TOLERANCE and rot_err <= IK_TOLERANCE):
        raise IKError(f"{side} 逆解回验超差")
    motor_target = q * signs
    print(f"{side} 目标电机角 (rad)  {np.round(motor_target, 4)}")
    return motor_target


def move_arms(mgr, name, targets, *, tolerance=0.1, initial=False, min_speed=None):
    """全部校验通过后连续下发，两臂均到位才返回。"""
    for side, arm in mgr.arms.items():
        q, limits = targets[side], arm.joint_limits
        if q.shape != (arm.motor_count,) or not np.isfinite(q).all():
            raise ValueError(f"{name} {side} 目标角无效")
        if limits is not None:
            outside = np.flatnonzero((q < limits["lower"]) | (q > limits["upper"]))
            if outside.size:
                i = outside[0]
                raise ValueError(f"{name} {side} J{i+1} 目标角 {q[i]:.4f} rad 超出限位")

    if not initial:
        start = read_positions(mgr)
        if min_speed is not None:
            for side, pos in start.items():
                print(f"{side} J4 起始角 {pos[3]:.4f} rad，指令速度下限 {min_speed[3]:.2f} rad/s")
    for side, arm in mgr.arms.items():
        if initial:
            sent = arm.Joint_Pos_Vel(targets[side], [0.5] * arm.motor_count, iswait=False)
        else:
            sent = arm.moveJ(targets[side], duration=3.0, iswait=False, min_speed=min_speed)
        if not sent:
            raise RuntimeError(f"{name} {side} 运动指令下发失败")

    deadline = time.monotonic() + MOVE_TIMEOUT
    while True:
        pos = read_positions(mgr)
        errors = {s: np.abs(targets[s] - pos[s]) for s in mgr.sides}
        if all(err.max() <= tolerance for err in errors.values()):
            for side, err in errors.items():
                print(f"{side} {name} 已到位，电机反馈最大误差 J{err.argmax()+1} {err.max():.4f} rad")
            return
        if time.monotonic() >= deadline:
            states = {s: arm.get_current_state() for s, arm in mgr.arms.items()}
            details = "；".join(
                f"{s} J{i+1} 目标 {targets[s][i]:.4f} rad，实际 {pos[s][i]:.4f} rad，误差 {err[i]:.4f} rad，"
                f"反馈速度 {states[s][i].velocity:.4f} rad/s，反馈力矩 {states[s][i].torque:.2f} Nm"
                for s, err in errors.items() for i in np.flatnonzero(err > tolerance))
            raise RuntimeError(f"{name} 到位超时（电机反馈容差 {tolerance} rad） {details}")


def run_demo(mgr):
    for name, reference, grip, min_speed in STEPS:
        print(f"\n{name}")
        targets = {s: solve_target(s, arm, reference) for s, arm in mgr.arms.items()}
        move_arms(mgr, name, targets, min_speed=min_speed)
        if not grip:
            continue
        for opening in (GRIP_OPEN, GRIP_CLOSE):
            results = mgr.run("gripper_control", pos=opening, vel=GRIP_VEL, max_tqu=GRIP_TQ)
            for side, result in results.items():
                if isinstance(result, Exception) or result is False:
                    raise RuntimeError(f"{side} 夹爪动作失败，返回值 {result}")
            time.sleep(2.0)
    time.sleep(3.0)


def main():
    with ArmManager(select_arm()) as mgr:
        if mgr.errors:
            raise RuntimeError(f"所选机械臂初始化不完整，取消运动：{mgr.errors}")
        zero = {s: np.zeros(arm.motor_count) for s, arm in mgr.arms.items()}
        read_positions(mgr)
        try:
            move_arms(mgr, "初始回零", zero, tolerance=0.15, initial=True)
            run_demo(mgr)
        except IKError as error:
            print(f"{error}，取消剩余动作，准备回零")
        except KeyboardInterrupt:
            print("\n已中断，开始回零。再次中断可取消回零并请求制动。")
        move_arms(mgr, "结束回零", zero, tolerance=0.15)
        time.sleep(2.0)


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        main()
    except KeyboardInterrupt:
        print("\n程序已中断")
    except Exception as error:
        raise SystemExit(f"错误：{error}") from error
