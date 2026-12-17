#!/usr/bin/env python3
"""T701-HT 双臂 QP 奇异位形与头顶画圆例程。

左右臂使用各自 YAML 中的关节名和 TCP frame，但必须加载同一份
双臂 URDF。左臂关节路径为 J1: 0 -> -180°、J4<0；右臂使用
镜像路径 J1: 0 -> +180°、J4>0。

流程：
    1. 使用 MIT 同步移动到接近零位的伸直姿态
    2. 双臂在奇异区域内镜像举到头顶
    3. 在头顶 X-Y 平面画镜像圆
    4. QP 演示完成后，使用 MIT 同步回零

所有实体电机指令都通过 MIT 五参数接口下发。
"""

import os
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from Lib.ArmManager import ArmManager, select_mode
from Lib.qp_ik import PinocchioOSQPIK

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
    tau = np.asarray(arm.get_Gravity(q), dtype=float)
    limits = np.asarray(arm.max_torque, dtype=float)
    if (tau.shape != q.shape or limits.shape != q.shape or not np.isfinite(tau).all()
            or not ((limits > 0) & np.isfinite(limits)).all()):
        raise RuntimeError("重力补偿力矩或限幅无效")
    return np.clip(tau, -limits, limits)


CONTROL_FREQUENCY = 100.0
CONTROL_PERIOD = 1.0 / CONTROL_FREQUENCY
SHOULDER_JOINT_INDEX = 0
ELBOW_JOINT_INDEX = 3
ELBOW_SINGULARITY_MARGIN = 0.05
START_ELBOW_BEND = 0.10
SHOULDER_ARC_DURATION = 10.0
ARC_HOLD_DURATION = 1.0
CIRCLE_RADIUS = 0.06
CIRCLE_LOWERING = 0.10
CIRCLE_PREP_DURATION = 3.0
CIRCLE_DURATION = 8.0
CIRCLE_HOLD_DURATION = 0.5

ZERO_VELOCITY = np.zeros(7)

EXPECTED_LEFT_JOINTS = tuple(f"l_joint{i}" for i in range(1, 8))
EXPECTED_RIGHT_JOINTS = tuple(f"r_joint{i}" for i in range(1, 8))
EXPECTED_LEFT_TCP = "l_link7"
EXPECTED_RIGHT_TCP = "r_link7"


def quintic_progress(value):
    """五次 smoothstep，使轨迹两端的速度和加速度为零。"""
    value = float(np.clip(value, 0.0, 1.0))
    return 10.0 * value**3 - 15.0 * value**4 + 6.0 * value**5


def resolved_urdf_path(robot):
    relative_path = robot.config["urdf"]["file_path"]
    return os.path.realpath(os.path.join(robot.config_dir, relative_path))


def validate_arm_urdf(robot, label, expected_joints, expected_tcp):
    """验证某侧 YAML 与 Pinocchio 模型的关节和末端 frame。"""
    if robot.model is None:
        raise RuntimeError(f"{label}: Pinocchio URDF 模型未加载")
    if robot.motor_count != 7:
        raise RuntimeError(f"{label}: 需要 7 个手臂关节")
    signs = robot.joint_signs
    if signs.shape != (7,) or not np.all(np.abs(signs) == 1):
        raise RuntimeError(f"{label}: joint_signs 必须为 7 个 ±1")
    if tuple(robot.joint_names) != expected_joints:
        raise RuntimeError(
            f"{label}: YAML joint_names 错误，"
            f"期望 {expected_joints}，实际 {tuple(robot.joint_names)}"
        )
    configured_tcp = robot.config["urdf"]["end_effector_link"]
    if configured_tcp != expected_tcp:
        raise RuntimeError(
            f"{label}: end_effector_link 应为 {expected_tcp}，"
            f"实际为 {configured_tcp}"
        )
    missing_joints = [
        name for name in expected_joints
        if not robot.model.existJointName(name)
    ]
    if missing_joints:
        raise RuntimeError(f"{label}: URDF 缺少关节 {missing_joints}")
    if not robot.model.existFrame(expected_tcp):
        raise RuntimeError(f"{label}: URDF 缺少 TCP frame {expected_tcp}")
    expected_frame_id = robot.model.getFrameId(expected_tcp)
    if robot.end_effector_frame_id != expected_frame_id:
        raise RuntimeError(f"{label}: Pinocchio TCP frame ID 不一致")


def validate_dual_urdf(left_robot, right_robot):
    """双臂下发命令前完成 URDF 结构与镜像 FK 验证。"""
    validate_arm_urdf(
        left_robot, "左臂", EXPECTED_LEFT_JOINTS, EXPECTED_LEFT_TCP
    )
    validate_arm_urdf(
        right_robot, "右臂", EXPECTED_RIGHT_JOINTS, EXPECTED_RIGHT_TCP
    )
    left_urdf = resolved_urdf_path(left_robot)
    right_urdf = resolved_urdf_path(right_robot)
    if not os.path.isfile(left_urdf):
        raise RuntimeError(f"URDF 文件不存在: {left_urdf}")
    if left_urdf != right_urdf:
        raise RuntimeError(
            "左右 YAML 必须加载同一份双臂 URDF："
            f"\n  左臂: {left_urdf}\n  右臂: {right_urdf}"
        )

    all_joint_names = EXPECTED_LEFT_JOINTS + EXPECTED_RIGHT_JOINTS
    for label, robot in (("左臂实例", left_robot), ("右臂实例", right_robot)):
        missing = [
            name for name in all_joint_names
            if not robot.model.existJointName(name)
        ]
        missing_frames = [
            name for name in (EXPECTED_LEFT_TCP, EXPECTED_RIGHT_TCP)
            if not robot.model.existFrame(name)
        ]
        if missing or missing_frames:
            raise RuntimeError(
                f"{label}加载的不是完整双臂 URDF: "
                f"missing_joints={missing}, missing_frames={missing_frames}"
            )

    left_position = fk_transform(left_robot, start_pose(1.0))[:3, 3]
    right_position = fk_transform(right_robot, start_pose(-1.0))[:3, 3]
    mirrored_left = left_position * np.array([1.0, -1.0, 1.0])
    mirror_error = float(np.linalg.norm(right_position - mirrored_left))
    if mirror_error > 0.015:
        raise RuntimeError(
            f"左右 URDF FK 镜像误差过大: {mirror_error:.4f} m"
        )
    print(f"URDF 验证通过: {left_urdf}")
    print(f"左右零附近 FK 镜像误差: {mirror_error * 1000.0:.1f} mm")


def start_pose(mirror_sign):
    joint = np.zeros(7)
    joint[ELBOW_JOINT_INDEX] = -START_ELBOW_BEND * mirror_sign
    return joint


def build_arm_state(label, robot, mirror_sign):
    """轨迹和反馈保留电机坐标，进入运动学模型时转换。"""
    return {
        "label": label,
        "robot": robot,
        "start_joint": start_pose(mirror_sign),
        "shoulder_end": -np.pi * mirror_sign,
        "elbow_branch_sign": -mirror_sign,
        "circle_y_sign": mirror_sign,
    }


def control_dt(now, previous):
    """本周期实际间隔，限制在半个到两个控制周期之间。"""
    return float(np.clip(now - previous, 0.5 * CONTROL_PERIOD, 2.0 * CONTROL_PERIOD))


def wait_next_tick(deadline):
    """按 CONTROL_PERIOD 对齐到下一个控制周期，返回新的截止时间。"""
    deadline += CONTROL_PERIOD
    remaining = deadline - time.perf_counter()
    if remaining > 0.0:
        time.sleep(remaining)
    else:
        return time.perf_counter()
    return deadline


def fk_transform(robot, joint):
    return robot.forward_kinematics(joint)["transform"]


def wait_for_feedback(state):
    """启动时等本臂所有关节的反馈计数更新。"""
    samples, _, stale = fetch_feedback(state["robot"])
    if stale:
        joints = ", ".join(f"J{i+1}" for i in sorted(stale))
        raise RuntimeError(f"{state['label']} {joints} 反馈超时")
    for i, sample in enumerate(samples, 1):
        if sample.fault:
            raise RuntimeError(f"{state['label']} J{i} 电机故障码: {sample.fault}")


def read_position(state):
    q = state["robot"].get_current_pos()
    invalid = ~np.isfinite(q) | (q == NO_FEEDBACK)
    if invalid.any():
        i = invalid.argmax()
        raise RuntimeError(f"{state['label']} J{i+1} 位置反馈无效: {q[i]}")
    return q


def send_dual_mit(commands):
    """两臂都完成重力计算和数值检查后，各下发一次 MIT。"""
    pending = []
    for state, position, velocity, actual in commands:
        robot = state["robot"]
        torque = gravity_torque(robot, actual)
        if not np.isfinite((position, velocity, torque)).all():
            raise RuntimeError(f"{state['label']} MIT 指令被拒绝")
        pending.append((state, position, velocity, torque))

    for state, position, velocity, torque in pending:
        robot = state["robot"]
        if not robot.pos_vel_tqe_kp_kd(
            position, velocity, torque, robot.kp, robot.kd
        ):
            raise RuntimeError(f"{state['label']} MIT 指令被拒绝")


def execute_dual_mit_joint_motion(
    states,
    targets,
    duration,
    label,
    tolerance=0.05,
    settle_timeout=5.0,
):
    """使用同一时钟的七次插值，以 MIT 模式同步移动双臂。"""
    print(f"\n{label}")
    print(f"   到位容差: {tolerance:.3f} rad")
    targets = [np.asarray(target, dtype=float) for target in targets]
    starts = [read_position(state) for state in states]
    for state, start, target in zip(states, starts, targets):
        robot = state["robot"]
        if target.shape != (robot.motor_count,):
            raise ValueError(f"{state['label']}目标关节维度错误")
        if robot.joint_limits is not None:
            lower = robot.joint_limits["lower"]
            upper = robot.joint_limits["upper"]
            outside = (start < lower) | (start > upper)
            if outside.any():
                i = outside.argmax()
                raise RuntimeError(f"{state['label']} J{i+1} 起点超出原始关节限位: {start[i]:.3f} rad")
            if np.any(target < lower) or np.any(target > upper):
                raise RuntimeError(
                    f"{state['label']}目标超出原始关节限位: {target}"
                )

    start_time = time.perf_counter()
    next_deadline = start_time
    last_print = start_time - 1.0
    while True:
        now = time.perf_counter()
        elapsed = now - start_time
        commands = []
        for state, start, target in zip(states, starts, targets):
            robot = state["robot"]
            position, velocity, _ = robot.septic_interpolation(
                start, target, duration, elapsed
            )
            commands.append((state, position, velocity, read_position(state)))
        send_dual_mit(commands)

        show = now - last_print >= 0.2
        if show or elapsed >= duration:
            final_errors = [
                np.max(np.abs(read_position(state) - target))
                for state, target in zip(states, targets)
            ]
        if show:
            print(
                f"\r  {min(elapsed / duration, 1.0) * 100.0:5.1f}% | "
                + " | ".join(f"{state['label']} err={err:.3f} rad"
                             for state, err in zip(states, final_errors)),
                end="",
            )
            last_print = now

        if elapsed >= duration and all(
            error <= tolerance for error in final_errors
        ):
            print("\n   MIT 同步运动完成")
            for state, target in zip(states, targets):
                state["command_joint"] = target.copy()
            return
        if elapsed >= duration + settle_timeout:
            details = ", ".join(
                f"{state['label']}最大误差={error:.3f} rad"
                for state, error in zip(states, final_errors)
            )
            raise RuntimeError(f"MIT 移动超时: {details}")

        next_deadline = wait_next_tick(next_deadline)


def move_both_to_start(states):
    with ThreadPoolExecutor(max_workers=len(states)) as pool:
        list(pool.map(wait_for_feedback, states))
    execute_dual_mit_joint_motion(
        states,
        [state["start_joint"] for state in states],
        duration=8.0,
        label="使用 MIT 同步移动到零附近伸直姿态",
        tolerance=0.07,
    )
    time.sleep(0.5)


def configure_qp(states):
    """QP 和公开运动学接口均使用电机坐标。"""
    for state in states:
        robot = state["robot"]
        command_joint = read_position(state)
        if robot.joint_limits is None:
            raise RuntimeError(f"{state['label']}: YAML 未提供关节限位")
        solver = PinocchioOSQPIK(
            robot,
            position_weight=100.0,
            rotation_weight=5.0,
            position_gain=6.0,
            rotation_gain=4.0,
            damping=1e-3,
            smoothness=2e-2,
            max_joint_velocity=1.0,
            max_joint_acceleration=4.0,
            max_linear_velocity=0.15,
            max_angular_velocity=0.5,
        )
        if solver.lower is None or solver.upper is None:
            raise RuntimeError(f"{state['label']}: URDF/YAML 未提供关节限位")
        j4 = ELBOW_JOINT_INDEX
        branch = state["elbow_branch_sign"]
        if branch > 0:
            solver.lower[j4] = max(solver.lower[j4], ELBOW_SINGULARITY_MARGIN)
        else:
            solver.upper[j4] = min(solver.upper[j4], -ELBOW_SINGULARITY_MARGIN)
        initial_branch = branch * command_joint[j4]
        if initial_branch < ELBOW_SINGULARITY_MARGIN + solver.joint_limit_margin:
            raise RuntimeError(
                f"{state['label']}: J4 起始位置距换支点太近 "
                f"({command_joint[ELBOW_JOINT_INDEX]:+.3f} rad)"
            )
        solver.reset()
        state["command_joint"] = command_joint
        state["solver"] = solver


def solve_dual_step(states, targets, dt, observe=True):
    """两臂都通过跟踪误差与肘部检查后再下发。"""
    commands = []
    for state, target in zip(states, targets):
        robot = state["robot"]
        previous = state["command_joint"]
        result = state["solver"].step(previous, target, dt)
        position = result.joint_position
        actual = read_position(state)
        tracking_error = np.max(np.abs(previous - actual))
        if tracking_error > 0.25:
            raise RuntimeError(
                f"{state['label']}关节跟踪误差过大: "
                f"{tracking_error:.3f} rad"
            )
        branch = state["elbow_branch_sign"]
        if branch * position[ELBOW_JOINT_INDEX] < ELBOW_SINGULARITY_MARGIN - 1e-6:
            raise RuntimeError(f"{state['label']} QP 肘部分支约束失效")
        if branch * actual[ELBOW_JOINT_INDEX] <= 0.0:
            raise RuntimeError(f"{state['label']}实体 J4 已到换支点")
        commands.append((state, position, ZERO_VELOCITY, actual))

    send_dual_mit(commands)
    observations = []
    for (state, position, _, actual), target in zip(commands, targets):
        previous = state["command_joint"]
        state["command_joint"] = position
        if not observe:
            continue
        robot = state["robot"]
        error = target[:3, 3] - fk_transform(robot, actual)[:3, 3]
        jacobian = robot.get_jacobian(position)
        observations.append({
            "position_error": np.linalg.norm(error),
            "singular_value": np.linalg.svd(jacobian, compute_uv=False)[-1],
            "joint_step": np.max(np.abs(position - previous)),
            "shoulder": position[SHOULDER_JOINT_INDEX],
            "elbow": position[ELBOW_JOINT_INDEX],
        })
    return observations


def qp_loop(states, total_duration, targets_at, on_step):
    """按控制周期跑 QP：targets_at(elapsed) 给目标，on_step 每 0.1 s 打印一次。"""
    start = previous = deadline = time.perf_counter()
    last_print = start - 1.0
    while True:
        now = time.perf_counter()
        elapsed = now - start
        if elapsed >= total_duration:
            return
        dt = control_dt(now, previous)
        previous = now
        observe = now - last_print >= 0.1
        observations = solve_dual_step(states, targets_at(elapsed), dt, observe)
        if observe:
            on_step(elapsed, observations)
            last_print = now
        deadline = wait_next_tick(deadline)


def execute_dual_raise(states):
    print("\n1. 伸直奇异位形下镜像举到头顶")
    metrics = [{"min_sigma": float("inf"), "max_step": 0.0} for _ in states]

    def targets_at(elapsed):
        progress = quintic_progress(elapsed / SHOULDER_ARC_DURATION)
        targets = []
        for state in states:
            reference = np.zeros(7, dtype=float)
            reference[SHOULDER_JOINT_INDEX] = progress * state["shoulder_end"]
            targets.append(fk_transform(state["robot"], reference))
        return targets

    def on_step(elapsed, observations):
        for metric, observation in zip(metrics, observations):
            metric["min_sigma"] = min(metric["min_sigma"], observation["singular_value"])
            metric["max_step"] = max(metric["max_step"], observation["joint_step"])
        progress = quintic_progress(elapsed / SHOULDER_ARC_DURATION)
        summary = " | ".join(
            f"{state['label']} err={obs['position_error'] * 1000:.1f}mm "
            f"sigma={obs['singular_value']:.5f}"
            for state, obs in zip(states, observations)
        )
        print(f"\r  举臂 {progress * 100:5.1f}% | {summary}   ", end="")

    qp_loop(states, SHOULDER_ARC_DURATION + ARC_HOLD_DURATION, targets_at, on_step)
    print("\n\n   举起结果:")
    for state, metric in zip(states, metrics):
        print(
            f"   - {state['label']}: min_sigma={metric['min_sigma']:.6f}, "
            f"max_dq={np.degrees(metric['max_step']):.3f}°"
        )


def execute_dual_circles(states):
    print(f"\n2. 在头顶画镜像圆 (半径 {CIRCLE_RADIUS * 100.0:.1f} cm)")
    paths = []
    for state in states:
        start = fk_transform(state["robot"], state["command_joint"])
        overhead = start[:3, 3].copy()
        center = overhead.copy()
        center[2] -= CIRCLE_LOWERING
        paths.append({
            "start": start,
            "overhead": overhead,
            "center": center,
            "entry": center + np.array([CIRCLE_RADIUS, 0.0, 0.0]),
        })

    max_errors = [0.0] * len(states)
    max_steps = [0.0] * len(states)

    def targets_at(elapsed):
        targets = []
        if elapsed < CIRCLE_PREP_DURATION:
            prep = quintic_progress(elapsed / CIRCLE_PREP_DURATION)
            for path in paths:
                target = path["start"].copy()
                target[:3, 3] = path["overhead"] + prep * (path["entry"] - path["overhead"])
                targets.append(target)
            return targets
        angle = 2.0 * np.pi * quintic_progress(
            (elapsed - CIRCLE_PREP_DURATION) / CIRCLE_DURATION
        )
        x = CIRCLE_RADIUS * np.cos(angle)
        y = CIRCLE_RADIUS * np.sin(angle)
        for state, path in zip(states, paths):
            target = path["start"].copy()
            target[:3, 3] = path["center"] + [x, state["circle_y_sign"] * y, 0.0]
            targets.append(target)
        return targets

    def on_step(elapsed, observations):
        for index, observation in enumerate(observations):
            max_errors[index] = max(max_errors[index], observation["position_error"])
            max_steps[index] = max(max_steps[index], observation["joint_step"])
        if elapsed < CIRCLE_PREP_DURATION:
            phase = "进入圆周"
            progress = 0.0
        else:
            phase = "画圆"
            progress = quintic_progress(
                (elapsed - CIRCLE_PREP_DURATION) / CIRCLE_DURATION
            )
        summary = " | ".join(
            f"{state['label']} err={obs['position_error'] * 1000:.1f}mm "
            f"sigma={obs['singular_value']:.5f}"
            for state, obs in zip(states, observations)
        )
        print(f"\r  {phase} {progress * 100:5.1f}% | {summary}   ", end="")

    qp_loop(
        states,
        CIRCLE_PREP_DURATION + CIRCLE_DURATION + CIRCLE_HOLD_DURATION,
        targets_at,
        on_step,
    )
    print("\n\n   头顶画圆结果:")
    for index, state in enumerate(states):
        print(
            f"   - {state['label']}: max_err={max_errors[index]*1000:.1f} mm, "
            f"max_dq={np.degrees(max_steps[index]):.3f}°"
        )


def return_both_to_zero(states):
    execute_dual_mit_joint_motion(
        states,
        [np.zeros(7, dtype=float) for _ in states],
        duration=10.0,
        label="3. QP 演示完成，使用 MIT 同步回零",
        tolerance=0.05,
        settle_timeout=8.0,
    )
    print("   已使用 MIT 回到零位")


def run(mgr):
    specs = {
        "left": ("左臂", 1.0, EXPECTED_LEFT_JOINTS, EXPECTED_LEFT_TCP),
        "right": ("右臂", -1.0, EXPECTED_RIGHT_JOINTS, EXPECTED_RIGHT_TCP),
    }
    if mgr.mode == "both":
        validate_dual_urdf(mgr["left"], mgr["right"])
    states = []
    for side in mgr.sides:
        label, sign, joints, tcp = specs[side]
        if mgr.mode != "both":
            validate_arm_urdf(mgr[side], label, joints, tcp)
        states.append(build_arm_state(label, mgr[side], sign))

    move_both_to_start(states)
    configure_qp(states)
    execute_dual_raise(states)
    time.sleep(0.5)
    execute_dual_circles(states)
    time.sleep(0.5)
    return_both_to_zero(states)


if __name__ == "__main__":
    print("T701-HT QP 举臂与头顶画圆 / Clear the overhead workspace before starting.")
    with ArmManager(select_mode()) as manager:
        run(manager)
