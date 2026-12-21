#!/usr/bin/env python3
"""T701-HT 单臂或双臂 QP 举臂、头顶画圆、回零。全程使用 MIT 五参数控制。"""

import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from Lib import T701HT
from Lib.ArmManager import CONFIG
from Lib.qp_ik import PinocchioOSQPIK

PERIOD = 1.0 / 100
J4_MARGIN = 0.05
RAISE_TIME, RAISE_HOLD = 10.0, 1.0
RADIUS, LOWERING = 0.06, 0.10
ENTRY_TIME, CIRCLE_TIME, CIRCLE_HOLD = 3.0, 8.0, 0.5
ZERO = np.zeros(7)


def select_arms():
    modes = {"1": ("left",), "2": ("right",), "3": ("left", "right")}
    print("选臂后将自动举臂、画圆并回零。请清空头顶和回零路径，Ctrl+C 可中断制动。")
    while True:
        choice = input("选择机械臂（1=左臂 2=右臂 3=双臂）：").strip()
        if choice in modes:
            return modes[choice]
        print("请输入 1、2 或 3。")


class Arm:
    """轨迹和反馈使用电机坐标，FK 和 QP 使用 URDF 坐标。"""

    def __init__(self, side):
        self.label, self.mirror = ("左臂", 1) if side == "left" else ("右臂", -1)
        self.start = ZERO.copy()
        self.start[3] = -0.10 * self.mirror
        self.robot = T701HT(CONFIG[side])

    def fk(self, q):
        return self.robot.forward_kinematics(q * self.robot.joint_signs)["transform"]

    def wait_feedback(self):
        robot = self.robot
        previous = [m.num for m in robot.get_current_state()]
        pending = set(range(robot.motor_count))
        deadline = time.monotonic() + 1.0
        while pending:
            robot.send_get_motor_state_cmd()
            time.sleep(0.05)
            states = robot.get_current_state()
            if len(states) != robot.motor_count or len(previous) != robot.motor_count:
                raise RuntimeError(f"{self.label} 关节反馈数量不匹配")
            for i, m in enumerate(states):
                if m.num != previous[i]:
                    pending.discard(i)
                if i not in pending and m.fault:
                    raise RuntimeError(f"{self.label} J{i+1} 电机故障码 {m.fault}")
            if pending and time.monotonic() >= deadline:
                joints = ", ".join(f"J{i+1}" for i in sorted(pending))
                raise RuntimeError(f"{self.label} {joints} 反馈超时")

    def position(self):
        q = self.robot.get_current_pos()
        invalid = ~np.isfinite(q) | (q == 999.0)
        if invalid.any():
            i = invalid.argmax()
            raise RuntimeError(f"{self.label} J{i+1} 位置反馈无效 {q[i]}")
        return q

    def configure_qp(self):
        robot = self.robot
        self.command = self.position()
        solver = PinocchioOSQPIK(
            robot, position_weight=100.0, rotation_weight=5.0,
            position_gain=6.0, rotation_gain=4.0, damping=1e-3, smoothness=2e-2,
            max_joint_velocity=1.0, max_joint_acceleration=4.0,
            max_linear_velocity=0.15, max_angular_velocity=0.5,
        )
        if solver.lower is None or solver.upper is None:
            raise RuntimeError(f"{self.label} 缺少关节限位")
        bounds = np.array([solver.lower, solver.upper]) * robot.joint_signs
        solver.lower, solver.upper = np.sort(bounds, axis=0)
        # 电机坐标下左肘保持负角，右肘保持正角。
        if -self.mirror * robot.joint_signs[3] > 0:
            solver.lower[3] = max(solver.lower[3], J4_MARGIN)
        else:
            solver.upper[3] = min(solver.upper[3], -J4_MARGIN)
        if -self.mirror * self.command[3] < J4_MARGIN + solver.joint_limit_margin:
            raise RuntimeError(f"{self.label} J4 过于接近换支点 {self.command[3]:+.3f} rad")
        solver.reset()
        self.solver = solver

    def solve(self, target, dt):
        signs = self.robot.joint_signs
        result = self.solver.step(self.command * signs, target, dt)
        q = result.joint_position * signs
        actual = self.position()
        error = np.max(np.abs(self.command - actual))
        if error > 0.25:
            raise RuntimeError(f"{self.label} 关节跟踪误差过大 {error:.3f} rad")
        if -self.mirror * q[3] < J4_MARGIN - 1e-6:
            raise RuntimeError(f"{self.label} QP 肘部分支约束失效")
        if -self.mirror * actual[3] <= 0:
            raise RuntimeError(f"{self.label} 实体 J4 已到换支点")
        return self, q, ZERO, actual


def validate_model(arms):
    paths = set()
    for arm in arms:
        r = arm.robot
        prefix = "l" if arm.mirror == 1 else "r"
        joints = [f"{prefix}_joint{i}" for i in range(1, 8)]
        tcp = f"{prefix}_link7"
        path = (Path(r.config_dir) / r.config["urdf"]["file_path"]).resolve()
        if not path.is_file() or r.model is None:
            raise RuntimeError(f"{arm.label} URDF 未加载 {path}")
        paths.add(path)
        if r.motor_count != 7 or list(r.joint_names) != joints or r.joint_limits is None:
            raise RuntimeError(f"{arm.label} 关节配置或限位错误")
        if r.joint_signs.shape != (7,) or not np.all(np.abs(r.joint_signs) == 1):
            raise RuntimeError(f"{arm.label} joint_signs 必须为 7 个 ±1")
        for side in ("l", "r"):
            if not r.model.existFrame(f"{side}_link7") or not all(
                r.model.existJointName(f"{side}_joint{i}") for i in range(1, 8)
            ):
                raise RuntimeError(f"{arm.label} URDF 缺少 {side} 侧关节或末端")
        if r.config["urdf"]["end_effector_link"] != tcp or r.end_effector_frame_id != r.model.getFrameId(tcp):
            raise RuntimeError(f"{arm.label} TCP 应为 {tcp}")
    if len(paths) != 1:
        raise RuntimeError("左右臂必须使用同一份双臂 URDF")
    if len(arms) == 2:
        left, right = (a.fk(a.start)[:3, 3] for a in arms)
        error = np.linalg.norm(right - left * [1, -1, 1])
        if error > 0.015:
            raise RuntimeError(f"左右 URDF FK 镜像误差过大 {error:.4f} m")
        print(f"左右零附近 FK 镜像误差 {error * 1000:.1f} mm")
    print(f"URDF 验证通过 {path}")


def send_mit(commands):
    """所有选中臂的指令检查通过后，再依次下发。"""
    pending = []
    for arm, q, v, actual in commands:
        r = arm.robot
        signs = r.joint_signs
        tau = np.asarray(r.get_Gravity(signs * actual), dtype=float)
        limit = np.asarray(r.max_torque, dtype=float)
        if (tau.shape != (7,) or limit.shape != (7,) or np.any(limit <= 0)
                or not np.isfinite((q, v, tau, limit)).all()):
            raise RuntimeError(f"{arm.label} MIT 指令或力矩限幅无效")
        pending.append((arm, q, v, np.clip(signs * tau, -limit, limit)))
    for arm, q, v, tau in pending:
        r = arm.robot
        if not r.pos_vel_tqe_kp_kd(q, v, tau, r.kp, r.kd):
            raise RuntimeError(f"{arm.label} MIT 指令被拒绝")


def ticks():
    """共用 100 Hz 时钟，超时后从当前时刻重新计时。"""
    start = previous = deadline = time.perf_counter()
    while True:
        now = time.perf_counter()
        yield now - start, float(np.clip(now - previous, PERIOD / 2, PERIOD * 2))
        previous = now
        deadline += PERIOD
        remaining = deadline - time.perf_counter()
        if remaining > 0:
            time.sleep(remaining)
        else:
            deadline = time.perf_counter()


def move_joints(arms, targets, duration, tolerance, timeout):
    starts = [a.position() for a in arms]
    for a, start, target in zip(arms, starts, targets):
        limits = a.robot.joint_limits
        for q in (start, target):
            if q.shape != (7,) or np.any(q < limits["lower"]) or np.any(q > limits["upper"]):
                raise RuntimeError(f"{a.label} 起点或目标超出关节限位 {q}")
    last_print = -1.0
    for elapsed, _ in ticks():
        commands = []
        for a, start, target in zip(arms, starts, targets):
            q, v, _ = a.robot.septic_interpolation(start, target, duration, elapsed)
            commands.append((a, q, v, a.position()))
        send_mit(commands)
        if elapsed < duration and elapsed - last_print < 0.2:
            continue
        errors = [np.max(np.abs(a.position() - q)) for a, q in zip(arms, targets)]
        text = " | ".join(f"{a.label} err={e:.3f} rad" for a, e in zip(arms, errors))
        if elapsed - last_print >= 0.2:
            print(f"\r  {min(elapsed / duration, 1):6.1%} | {text}", end="")
            last_print = elapsed
        if elapsed >= duration and max(errors) <= tolerance:
            print("\n已到位")
            return
        if elapsed >= duration + timeout:
            raise RuntimeError(f"MIT 移动超时 {text}")


def progress(t):
    t = float(np.clip(t, 0, 1))
    return 10.0 * t**3 - 15.0 * t**4 + 6.0 * t**5


def raise_target(arm, elapsed):
    reference = ZERO.copy()
    reference[0] = progress(elapsed / RAISE_TIME) * (-np.pi * arm.mirror)
    return arm.fk(reference)


def circle_target(arm, elapsed):
    target = arm.overhead.copy()
    center = arm.overhead[:3, 3] - [0, 0, LOWERING]
    if elapsed < ENTRY_TIME:
        entry = center + [RADIUS, 0, 0]
        target[:3, 3] += progress(elapsed / ENTRY_TIME) * (entry - target[:3, 3])
    else:
        angle = 2 * np.pi * progress((elapsed - ENTRY_TIME) / CIRCLE_TIME)
        target[:3, 3] = center + [RADIUS * np.cos(angle), arm.mirror * RADIUS * np.sin(angle), 0]
    return target


def run_qp(arms, target_at, duration):
    """选中臂共用同一时间轴，每 0.1 秒采样一次跟踪指标。"""
    last_print = -1.0
    for arm in arms:
        arm.max_error = arm.max_step = 0.0
        arm.min_sigma = np.inf
    for elapsed, dt in ticks():
        if elapsed >= duration:
            break
        targets = [target_at(a, elapsed) for a in arms]
        commands = [a.solve(t, dt) for a, t in zip(arms, targets)]
        send_mit(commands)
        observe = elapsed - last_print >= 0.1
        lines = []
        for (a, q, _, actual), target in zip(commands, targets):
            previous, a.command = a.command, q
            if observe:
                error = np.linalg.norm(target[:3, 3] - a.fk(actual)[:3, 3])
                jac = a.robot.get_jacobian(q * a.robot.joint_signs)
                sigma = np.linalg.svd(jac, compute_uv=False)[-1]
                a.max_step = max(a.max_step, np.max(np.abs(q - previous)))
                a.min_sigma = min(a.min_sigma, sigma)
                a.max_error = max(a.max_error, error)
                lines.append(f"{a.label} J1={np.degrees(q[0]):+.2f}° J4={q[3]:+.3f} "
                             f"err={error * 1000:.1f}mm sigma={sigma:.5f}")
        if observe:
            if target_at is raise_target:
                phase, fraction = "举臂", progress(elapsed / RAISE_TIME)
            elif elapsed < ENTRY_TIME:
                phase, fraction = "进入圆周", progress(elapsed / ENTRY_TIME)
            else:
                phase, fraction = "画圆", progress((elapsed - ENTRY_TIME) / CIRCLE_TIME)
            print(f"\r{phase} {fraction:6.1%} | " + " | ".join(lines), end="")
            last_print = elapsed
    print()
    for a in arms:
        print(f"{a.label} min_sigma={a.min_sigma:.6f}, max_err={a.max_error * 1000:.1f} mm, "
              f"max_dq={np.degrees(a.max_step):.3f}°")


def run_demo(arms):
    validate_model(arms)
    with ThreadPoolExecutor(max_workers=len(arms)) as pool:
        list(pool.map(Arm.wait_feedback, arms))
    print("移动到零位附近的伸直姿态")
    move_joints(arms, [a.start for a in arms], 8.0, 0.07, 5.0)
    time.sleep(0.5)
    for arm in arms:
        arm.configure_qp()
    print("1. 举到头顶")
    run_qp(arms, raise_target, RAISE_TIME + RAISE_HOLD)
    time.sleep(0.5)
    print(f"2. 头顶画圆（半径 {RADIUS * 100:.1f} cm）")
    for arm in arms:
        arm.overhead = arm.fk(arm.command)
    run_qp(arms, circle_target, ENTRY_TIME + CIRCLE_TIME + CIRCLE_HOLD)
    time.sleep(0.5)
    print("3. MIT 回零")
    move_joints(arms, [ZERO for _ in arms], 10.0, 0.05, 8.0)
    print("QP 例程执行完成")


if __name__ == "__main__":
    arms = []
    try:
        for side in select_arms():
            arms.append(Arm(side))
        run_demo(arms)
    except KeyboardInterrupt:
        print("\n程序被用户中断")
    except Exception as error:
        print(f"\n错误：{error}")
    finally:
        for arm in arms:
            try:
                arm.robot.set_brake()
                print(f"{arm.label}已发送制动指令")
            except Exception as error:
                print(f"{arm.label}制动失败，{error}")
