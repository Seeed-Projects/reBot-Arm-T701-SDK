#!/usr/bin/env python3
"""T701-HT 左臂、右臂或双臂从 VR 初始姿态举臂、画圆的 QP 例程。

左右臂使用各自 YAML 中的关节名和 TCP frame，但必须加载同一份
双臂 URDF。两侧先到达共用的 VR 初始姿态，再从该姿态的 J1
镜像举臂；其他关节参考保持 VR 初始角度，J4 保持原屈肘分支。

流程：
    1. 双臂使用 MIT 同步移动到 VR 初始姿态
    2. 双臂基于该姿态镜像举到头顶
    3. 双手在头顶 X-Y 平面画镜像圆
    4. QP 演示完成后，双臂使用 MIT 同步回零

所有实体电机指令都通过 MIT 五参数接口下发。

T701-HT QP demo for raising one or both arms from the initial VR pose
and tracing an overhead circle. Each arm uses its own YAML joint names and
TCP frame, and both load the same dual-arm URDF. The raise mirrors J1 while
holding the other reference joints at their initial angles and retaining the
J4 elbow branch.

    1. Move to the shared initial VR pose in MIT mode.
    2. Raise the arms overhead in mirrored motion.
    3. Trace mirrored circles in the overhead X-Y plane.
    4. Return to zero in MIT mode.

All physical motor commands use the five-parameter MIT interface.
"""

import os
import time

import numpy as np
import pinocchio as pin
from scipy.spatial.transform import Rotation

from Lib import T701HT
from Lib.t701_ht import register_arm, return_home_on_exit
from Lib.t701_ht import vr_initial_pose
from Lib.qp_ik import PinocchioOSQPIK


SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
LEFT_CONFIG = os.path.normpath(
    os.path.join(SCRIPT_DIR, "..", "T701-HT_robot_param", "T701-HT_left.yaml")
)
RIGHT_CONFIG = os.path.normpath(
    os.path.join(SCRIPT_DIR, "..", "T701-HT_robot_param", "T701-HT_right.yaml")
)

CONTROL_FREQUENCY = 100.0
CONTROL_PERIOD = 1.0 / CONTROL_FREQUENCY
TELEMETRY_PRINT_PERIOD = 0.5
SHOULDER_JOINT_INDEX = 0
ELBOW_JOINT_INDEX = 3
ELBOW_SINGULARITY_MARGIN = 0.05
# VR 弯肘姿态在此举臂角附近已到头顶；继续贴肩部极限会挤掉画圆空间。 / The bent-elbow VR pose reaches overhead near this angle. Moving closer to the shoulder limit leaves less room for the circle.
SHOULDER_RAISE_ANGLE = 2.30
SHOULDER_ARC_DURATION = 10.0
ARC_HOLD_DURATION = 1.0
CIRCLE_RADIUS = 0.06
# 弯肘起点下移 10 cm 会使原圆周越过 J4 的可达边界，改为 2 cm。 / A 10 cm drop moves the original circle beyond J4 reach. Use 2 cm.
CIRCLE_LOWERING = 0.02
CIRCLE_PREP_DURATION = 3.0
CIRCLE_DURATION = 8.0
CIRCLE_HOLD_DURATION = 0.5

MIT_KP = np.array([30.0, 50.0, 60.0, 25.0, 15.0, 10.0, 10.0])
MIT_KD = np.array([3.0, 5.0, 6.0, 2.5, 1.5, 1.0, 1.0])

EXPECTED_LEFT_JOINTS = tuple(
    f"A_l_joint{index}_link" for index in range(1, 8)
)
EXPECTED_RIGHT_JOINTS = tuple(
    f"A_r_joint{index}_link" for index in range(1, 8)
)
EXPECTED_LEFT_TCP = "l_joint7_link"
EXPECTED_RIGHT_TCP = "r_joint7_link"


def select_arm():
    print("\n请选择机械臂 / Select an arm:")
    print("  1. 左臂 / Left arm")
    print("  2. 右臂 / Right arm")
    print("  3. 双臂 / Both arms")
    while True:
        choice = input("请输入 / Enter 1/2/3: ").strip()
        if choice == "1":
            return [("左臂 / Left arm", LEFT_CONFIG, 1.0)]
        if choice == "2":
            return [("右臂 / Right arm", RIGHT_CONFIG, -1.0)]
        if choice == "3":
            return [
                ("左臂 / Left arm", LEFT_CONFIG, 1.0),
                ("右臂 / Right arm", RIGHT_CONFIG, -1.0),
            ]
        print("输入无效，请输入 1、2 或 3。 / Invalid input. Enter 1, 2, or 3.")


def quintic_progress(value):
    """五次 smoothstep，使轨迹两端的速度和加速度为零。

    Quintic smoothstep with zero endpoint velocity and acceleration.
    """
    value = float(np.clip(value, 0.0, 1.0))
    return 10.0 * value**3 - 15.0 * value**4 + 6.0 * value**5


def pose_error(target_transform, actual_transform):
    position_error = float(np.linalg.norm(
        target_transform[:3, 3] - actual_transform[:3, 3]
    ))
    rotation_error = float(Rotation.from_matrix(
        target_transform[:3, :3] @ actual_transform[:3, :3].T
    ).magnitude())
    return position_error, rotation_error


def read_motor_feedback(robot):
    """读取七个手臂电机的实时反馈，不发送额外控制命令。

    Read live feedback from the seven arm motors without sending extra control commands.
    """
    motor_states = robot.get_current_state()
    if len(motor_states) != robot.motor_count:
        raise RuntimeError(
            f"反馈电机数错误 / Unexpected motor feedback count: expected={robot.motor_count}, actual={len(motor_states)}"
        )
    return {
        "position": np.asarray([item.position for item in motor_states], dtype=float),
        "velocity": np.asarray([item.velocity for item in motor_states], dtype=float),
        "torque": np.asarray([item.torque for item in motor_states], dtype=float),
        "mode": [int(item.mode) for item in motor_states],
        "fault": [int(item.fault) for item in motor_states],
    }


def format_joint_values(values):
    return "[" + ", ".join(f"{value:+.3f}" for value in values) + "]"


def selected_scope(states):
    return "双臂 / Both arms" if len(states) == 2 else states[0]["label"]


def print_realtime_telemetry(phase, progress, states, observations):
    """以固定低频率输出命令、反馈、误差、速度、力矩和故障。

    Report commands, feedback, errors, velocity, torque, and faults at a fixed low rate.
    """
    print(f"\n[{phase}] 进度 / progress={progress * 100.0:5.1f}%")
    for state, observation in zip(states, observations):
        command = observation["command_joint"]
        actual = observation["actual_joint"]
        error = command - actual
        print(
            f"  {state['label']} | 关节指令 / q_cmd={format_joint_values(command)}\n"
            f"       关节反馈 / q_act={format_joint_values(actual)}\n"
            f"       关节误差 / q_err={format_joint_values(error)} "
            f"最大 / max={np.max(np.abs(error)):.3f} rad\n"
            f"       速度 / vel={format_joint_values(observation['actual_velocity'])}\n"
            f"       力矩 / tau={format_joint_values(observation['actual_torque'])}\n"
            f"       模式 / mode={observation['mode']} 故障 / fault={observation['fault']} "
            f"TCP 误差 / tcp_err={observation.get('position_error', float('nan')) * 1000.0:.1f} mm"
        )


def resolved_urdf_path(robot):
    relative_path = robot.config["urdf"]["file_path"]
    return os.path.realpath(os.path.join(robot.config_dir, relative_path))


def validate_arm_urdf(robot, label, expected_joints, expected_tcp):
    """验证某侧 YAML 与 Pinocchio 模型的关节和末端 frame。

    Verify that the arm YAML and Pinocchio model agree on joints and the tool frame.
    """
    if robot.model is None:
        raise RuntimeError(f"{label}: Pinocchio URDF 模型未加载 / Pinocchio URDF model not loaded")
    if robot.motor_count != 7:
        raise RuntimeError(f"{label}: 需要 7 个手臂关节 / Seven arm joints are required")
    if tuple(robot.joint_names) != expected_joints:
        raise RuntimeError(
            f"{label}: YAML joint_names 错误 / Incorrect joint_names in YAML."
            f"期望 / Expected: {expected_joints}. 实际 / Actual: {tuple(robot.joint_names)}"
        )
    configured_tcp = robot.config["urdf"]["end_effector_link"]
    if configured_tcp != expected_tcp:
        raise RuntimeError(
            f"{label}: end_effector_link 应为 / Expected end_effector_link: {expected_tcp}."
            f"实际 / Actual: {configured_tcp}"
        )
    missing_joints = [
        name for name in expected_joints
        if not robot.model.existJointName(name)
    ]
    if missing_joints:
        raise RuntimeError(f"{label}: URDF 缺少关节 / URDF joints missing: {missing_joints}")
    if not robot.model.existFrame(expected_tcp, pin.BODY):
        raise RuntimeError(f"{label}: URDF 缺少 BODY 末端坐标系 / URDF BODY tool frame missing: {expected_tcp}")
    expected_frame_id = robot.model.getFrameId(expected_tcp, pin.BODY)
    if robot.end_effector_frame_id != expected_frame_id:
        raise RuntimeError(f"{label}: Pinocchio TCP 坐标系 ID 不一致 / Pinocchio TCP frame ID mismatch")


def validate_dual_urdf(left_robot, right_robot):
    """双臂下发命令前完成 URDF 结构与镜像 FK 验证。

    Verify the URDF structure and mirrored FK before sending dual-arm commands.
    """
    validate_arm_urdf(
        left_robot, "左臂 / Left arm", EXPECTED_LEFT_JOINTS, EXPECTED_LEFT_TCP
    )
    validate_arm_urdf(
        right_robot, "右臂 / Right arm", EXPECTED_RIGHT_JOINTS, EXPECTED_RIGHT_TCP
    )
    left_urdf = resolved_urdf_path(left_robot)
    right_urdf = resolved_urdf_path(right_robot)
    if not os.path.isfile(left_urdf):
        raise RuntimeError(f"URDF 文件不存在 / URDF file not found: {left_urdf}")
    if left_urdf != right_urdf:
        raise RuntimeError(
            "左右 YAML 必须加载同一份双臂 URDF / Both YAML configurations must load the same dual-arm URDF:"
            f"\n  左臂 / Left arm: {left_urdf}\n  右臂 / Right arm: {right_urdf}"
        )

    # 两个 T701HT 实例都应加载完整双臂模型，只是各自
    # 从 YAML 选择不同的七个主动关节和 TCP。
    # Both T701HT instances load the full dual-arm model. Each YAML selects
    # that arm's seven active joints and TCP.
    all_joint_names = EXPECTED_LEFT_JOINTS + EXPECTED_RIGHT_JOINTS
    for label, robot in (("左臂实例 / Left-arm instance", left_robot), ("右臂实例 / Right-arm instance", right_robot)):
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
                f"{label} | 未加载完整双臂 URDF / Full dual-arm URDF not loaded: "
                f"missing_joints={missing}, missing_frames={missing_frames}"
            )

    # 左右 VR 初始姿态应关于机身 X-Z 平面近似镜像。 / The initial VR poses should be approximate mirrors across the body X-Z plane.
    left_start = vr_initial_pose()
    right_start = vr_initial_pose(mirrored=True)
    left_position = np.asarray(
        left_robot.forward_kinematics(left_start)["position"], dtype=float
    )
    right_position = np.asarray(
        right_robot.forward_kinematics(right_start)["position"], dtype=float
    )
    mirrored_left = left_position * np.array([1.0, -1.0, 1.0])
    mirror_error = float(np.linalg.norm(right_position - mirrored_left))
    if mirror_error > 0.015:
        raise RuntimeError(
            f"左右 URDF FK 镜像误差过大 / Excessive URDF FK mirror error: {mirror_error:.4f} m"
        )
    print(f"URDF 验证通过 / URDF validation passed: {left_urdf}")
    print(f"左右 VR 初始姿态 FK 镜像误差 / Initial VR pose FK mirror error: {mirror_error * 1000.0:.1f} mm")


def validate_selected_urdf(selected_robots):
    """单臂检查本侧配置，双臂额外检查共同 URDF 和镜像 FK。

    Validate the selected arm configuration. For both arms, also check the shared URDF and mirrored FK.
    """
    if len(selected_robots) == 2:
        validate_dual_urdf(
            selected_robots[0][1],
            selected_robots[1][1],
        )
        return

    label, robot, _ = selected_robots[0]
    if label == "左臂 / Left arm":
        validate_arm_urdf(
            robot,
            label,
            EXPECTED_LEFT_JOINTS,
            EXPECTED_LEFT_TCP,
        )
    else:
        validate_arm_urdf(
            robot,
            label,
            EXPECTED_RIGHT_JOINTS,
            EXPECTED_RIGHT_TCP,
        )
    urdf_path = resolved_urdf_path(robot)
    if not os.path.isfile(urdf_path):
        raise RuntimeError(f"URDF 文件不存在 / URDF file not found: {urdf_path}")
    print(f"{label} | URDF 验证通过 / URDF validation passed: {urdf_path}")


def build_arm_state(label, robot, mirror_sign):
    """构建一侧手臂的镜像轨迹与 QP 约束。

    Build the mirrored trajectory and QP constraints for one arm.
    """
    start_joint = vr_initial_pose(mirrored=mirror_sign < 0.0)
    shoulder_margin = 0.05
    if mirror_sign > 0.0:
        shoulder_end = max(
            float(robot.joint_limits["lower"][0] + shoulder_margin),
            -SHOULDER_RAISE_ANGLE,
        )
    else:
        shoulder_end = min(
            float(robot.joint_limits["upper"][0] - shoulder_margin),
            SHOULDER_RAISE_ANGLE,
        )
    elbow_branch_sign = float(np.sign(start_joint[ELBOW_JOINT_INDEX]))
    circle_y_sign = mirror_sign
    return {
        "label": label,
        "robot": robot,
        "start_joint": start_joint,
        "mirror_sign": mirror_sign,
        "shoulder_end": shoulder_end,
        "elbow_branch_sign": elbow_branch_sign,
        "circle_y_sign": circle_y_sign,
        "command_joint": None,
        "solver": None,
    }


def execute_dual_mit_joint_motion(
    states,
    targets,
    duration,
    label,
    tolerance=0.05,
    settle_timeout=5.0,
):
    """使用同一时钟的七次插值，以 MIT 模式同步移动双臂。

    Synchronize MIT motion for both arms using seventh-order interpolation on a shared clock.
    """
    print(f"\n{label}")
    print(f"   到位容差 / Arrival tolerance: {tolerance:.3f} rad")
    targets = [np.asarray(target, dtype=float) for target in targets]
    starts = [
        np.asarray(state["robot"].get_current_pos(), dtype=float)
        for state in states
    ]
    for state, target in zip(states, targets):
        robot = state["robot"]
        if target.shape != (robot.motor_count,):
            raise ValueError(f"{state['label']} | 目标关节维度错误 / Invalid joint target dimensions")
        if robot.joint_limits is not None:
            lower = np.asarray(robot.joint_limits["lower"], dtype=float)
            upper = np.asarray(robot.joint_limits["upper"], dtype=float)
            if np.any(target < lower) or np.any(target > upper):
                raise RuntimeError(
                    f"{state['label']} | 目标超出原始关节限位 / Target exceeds original joint limits: {target}"
                )

    start_time = time.perf_counter()
    next_deadline = start_time
    last_print = start_time - 1.0
    final_errors = [float("inf")] * len(states)
    while True:
        now = time.perf_counter()
        elapsed = now - start_time
        trajectory_time = min(elapsed, duration)
        commands = []
        for state, start, target in zip(states, starts, targets):
            robot = state["robot"]
            position, velocity, _ = robot.septic_interpolation(
                start,
                target,
                duration,
                trajectory_time,
            )
            if elapsed >= duration:
                position = target.copy()
                velocity = np.zeros(robot.motor_count, dtype=float)
            commands.append((state, position, velocity))

        # 先完成两臂的计算和限位检查，再近同时下发 MIT。 / Compute and check both arms first, then send their MIT commands nearly simultaneously.
        for state, position, velocity in commands:
            robot = state["robot"]
            actual_joint = np.asarray(robot.get_current_pos(), dtype=float)
            gravity = np.asarray(robot.get_Gravity(actual_joint), dtype=float)
            torque_limit = np.asarray(robot.max_torque, dtype=float)
            gravity = np.clip(gravity, -torque_limit, torque_limit)
            success = robot.pos_vel_tqe_kp_kd(
                pos=position.tolist(),
                vel=velocity.tolist(),
                tqe=gravity.tolist(),
                kp=MIT_KP.tolist(),
                kd=MIT_KD.tolist(),
            )
            if not success:
                raise RuntimeError(f"{state['label']} | MIT 关节指令被拒绝 / MIT joint command rejected")

        telemetry = []
        final_errors = []
        for (state, position, _), target in zip(commands, targets):
            feedback = read_motor_feedback(state["robot"])
            feedback["command_joint"] = np.asarray(position, dtype=float)
            feedback["actual_joint"] = feedback["position"]
            feedback["actual_velocity"] = feedback["velocity"]
            feedback["actual_torque"] = feedback["torque"]
            telemetry.append(feedback)
            final_errors.append(float(np.max(np.abs(feedback["position"] - target))))
        if now - last_print >= TELEMETRY_PRINT_PERIOD:
            print_realtime_telemetry(
                label,
                min(elapsed / duration, 1.0),
                states,
                telemetry,
            )
            last_print = now

        if elapsed >= duration and all(
            error <= tolerance for error in final_errors
        ):
            print(f"\n   {selected_scope(states)} | MIT 运动完成 / MIT motion complete")
            for state, target in zip(states, targets):
                state["command_joint"] = target.copy()
            return
        if settle_timeout is not None and elapsed >= duration + settle_timeout:
            details = ", ".join(
                f"{state['label']} | 最大误差 / maximum error={error:.3f} rad"
                for state, error in zip(states, final_errors)
            )
            raise RuntimeError(f"{selected_scope(states)} | MIT 移动超时 / MIT motion timed out: {details}")

        next_deadline += CONTROL_PERIOD
        remaining = next_deadline - time.perf_counter()
        if remaining > 0.0:
            time.sleep(remaining)
        else:
            next_deadline = time.perf_counter()


def move_both_to_start(states):
    execute_dual_mit_joint_motion(
        states,
        [state["start_joint"] for state in states],
        duration=8.0,
        label=f"{selected_scope(states)} | 使用 MIT 移动到 VR 初始姿态 / Moving to the initial VR pose in MIT mode",
        tolerance=0.05,
    )
    time.sleep(0.5)


def configure_qp(states):
    for state in states:
        robot = state["robot"]
        command_joint = np.asarray(robot.get_current_pos(), dtype=float)
        if robot.joint_limits is None:
            raise RuntimeError(f"{state['label']}: YAML 未提供关节限位 / Joint limits missing from YAML")
        original_lower = np.asarray(
            robot.joint_limits["lower"], dtype=float
        ).copy()
        original_upper = np.asarray(
            robot.joint_limits["upper"], dtype=float
        ).copy()
        solver = PinocchioOSQPIK(
            robot,
            position_weight=100.0,
            rotation_weight=5.0,
            position_gain=6.0,
            rotation_gain=4.0,
            damping=1e-3,
            smoothness=2e-2,
            posture_weight=0.0,
            max_joint_velocity=1.0,
            max_joint_acceleration=4.0,
            max_linear_velocity=0.15,
            max_angular_velocity=0.5,
            singularity_threshold=0.12,
            singularity_damping=8e-2,
        )
        if solver.lower is None or solver.upper is None:
            raise RuntimeError(f"{state['label']}: URDF/YAML 未提供关节限位 / Joint limits missing from URDF or YAML")
        initial_branch = (
            state["elbow_branch_sign"]
            * command_joint[ELBOW_JOINT_INDEX]
        )
        required_branch_margin = (
            ELBOW_SINGULARITY_MARGIN + solver.joint_limit_margin
        )
        if initial_branch < required_branch_margin:
            raise RuntimeError(
                f"{state['label']}: J4 起始位置距换支点太近 / J4 starts too close to the elbow branch boundary: "
                f"({command_joint[ELBOW_JOINT_INDEX]:+.3f} rad)"
            )
        if state["elbow_branch_sign"] < 0.0:
            solver.upper[ELBOW_JOINT_INDEX] = min(
                solver.upper[ELBOW_JOINT_INDEX],
                -ELBOW_SINGULARITY_MARGIN,
            )
        else:
            solver.lower[ELBOW_JOINT_INDEX] = max(
                solver.lower[ELBOW_JOINT_INDEX],
                ELBOW_SINGULARITY_MARGIN,
            )
        if (
            not np.array_equal(robot.joint_limits["lower"], original_lower)
            or not np.array_equal(robot.joint_limits["upper"], original_upper)
        ):
            raise RuntimeError(
                f"{state['label']}: QP 临时限位改写了机器人原始限位 / Temporary QP limits overwrote the original robot limits"
            )
        solver.reset()
        state["command_joint"] = command_joint
        state["solver"] = solver


def solve_dual_step(states, targets, dt):
    """先求解两侧 QP，通过安全检查后再近同时下发。

    Solve QP for both arms and pass safety checks before sending commands nearly simultaneously.
    """
    pending = []
    for state, target in zip(states, targets):
        result = state["solver"].step(state["command_joint"], target, dt)
        robot = state["robot"]
        feedback = read_motor_feedback(robot)
        actual_joint = feedback["position"]
        tracking_error = float(np.max(np.abs(state["command_joint"] - actual_joint)))
        if tracking_error > 0.25:
            raise RuntimeError(
                f"{state['label']} | 关节跟踪误差过大 / Excessive joint tracking error: {tracking_error:.3f} rad"
            )
        branch_value = state["elbow_branch_sign"] * result.joint_position[ELBOW_JOINT_INDEX]
        if branch_value < ELBOW_SINGULARITY_MARGIN - 1e-6:
            raise RuntimeError(f"{state['label']} | QP 肘部分支约束失效 / QP elbow branch constraint violated")
        actual_branch = state["elbow_branch_sign"] * actual_joint[ELBOW_JOINT_INDEX]
        if actual_branch <= 0.0:
            raise RuntimeError(f"{state['label']} | 实体 J4 已到换支点 / Physical J4 reached the elbow branch boundary")
        pending.append((state, result, feedback))

    observations = []
    for state, result, feedback in pending:
        robot = state["robot"]
        actual_joint = feedback["position"]
        gravity = np.asarray(robot.get_Gravity(actual_joint), dtype=float)
        torque_limit = np.asarray(robot.max_torque, dtype=float)
        gravity = np.clip(gravity, -torque_limit, torque_limit)
        success = robot.pos_vel_tqe_kp_kd(
            pos=result.joint_position.tolist(),
            vel=[0.0] * robot.motor_count,
            tqe=gravity.tolist(),
            kp=MIT_KP.tolist(),
            kd=MIT_KD.tolist(),
        )
        if not success:
            raise RuntimeError(f"{state['label']} | MIT 指令被拒绝 / MIT command rejected")
        previous_command = state["command_joint"]
        state["command_joint"] = result.joint_position.copy()
        actual_transform = np.asarray(
            robot.forward_kinematics(actual_joint)["transform"], dtype=float
        )
        target = targets[len(observations)]
        position_error, rotation_error = pose_error(target, actual_transform)
        singular_value = float(np.linalg.svd(
            np.asarray(robot.get_jacobian(result.joint_position), dtype=float),
            compute_uv=False,
        )[-1])
        observations.append({
            "position_error": position_error,
            "rotation_error": rotation_error,
            "singular_value": singular_value,
            "joint_step": float(np.max(np.abs(result.joint_position - previous_command))),
            "joint_velocity": float(np.max(np.abs(result.joint_velocity))),
            "shoulder": float(result.joint_position[SHOULDER_JOINT_INDEX]),
            "elbow": float(result.joint_position[ELBOW_JOINT_INDEX]),
            "command_joint": result.joint_position.copy(),
            "actual_joint": actual_joint.copy(),
            "actual_velocity": feedback["velocity"].copy(),
            "actual_torque": feedback["torque"].copy(),
            "mode": feedback["mode"],
            "fault": feedback["fault"],
        })
    return observations


def execute_dual_raise(states):
    print(f"\n1. {selected_scope(states)} | 从 VR 初始姿态镜像举臂 / Mirrored arm raise from the initial VR pose")
    start_time = time.perf_counter()
    previous_time = start_time
    next_deadline = start_time
    last_print = start_time - 1.0
    metrics = [
        {"min_sigma": float("inf"), "max_step": 0.0}
        for _ in states
    ]
    total_duration = SHOULDER_ARC_DURATION + ARC_HOLD_DURATION
    while True:
        now = time.perf_counter()
        elapsed = now - start_time
        if elapsed >= total_duration:
            break
        dt = float(np.clip(
            now - previous_time,
            0.5 * CONTROL_PERIOD,
            2.0 * CONTROL_PERIOD,
        ))
        previous_time = now
        progress = quintic_progress(elapsed / SHOULDER_ARC_DURATION)
        targets = []
        for state in states:
            reference = state["start_joint"].copy()
            reference[SHOULDER_JOINT_INDEX] = (
                state["start_joint"][SHOULDER_JOINT_INDEX]
                + progress * (
                    state["shoulder_end"]
                    - state["start_joint"][SHOULDER_JOINT_INDEX]
                )
            )
            targets.append(np.asarray(
                state["robot"].forward_kinematics(reference)["transform"],
                dtype=float,
            ))
        observations = solve_dual_step(states, targets, dt)
        for metric, observation in zip(metrics, observations):
            metric["min_sigma"] = min(
                metric["min_sigma"], observation["singular_value"]
            )
            metric["max_step"] = max(
                metric["max_step"], observation["joint_step"]
            )
        if now - last_print >= TELEMETRY_PRINT_PERIOD:
            print_realtime_telemetry("QP 举臂 / QP arm raise", progress, states, observations)
            last_print = now
        next_deadline += CONTROL_PERIOD
        remaining = next_deadline - time.perf_counter()
        if remaining > 0.0:
            time.sleep(remaining)
        else:
            next_deadline = time.perf_counter()
    print(f"\n\n   {selected_scope(states)} | 举臂结果 / Arm raise result:")
    for state, metric in zip(states, metrics):
        print(
            f"   - {state['label']} | 最小奇异值 / min_sigma={metric['min_sigma']:.6f}, "
            f"最大关节步长 / max_dq={np.degrees(metric['max_step']):.3f}°"
        )


def execute_dual_circles(states):
    print(
        f"\n2. {selected_scope(states)} | 在头顶画圆 / Tracing an overhead circle "
        f"(半径 / radius={CIRCLE_RADIUS * 100.0:.1f} cm, 下移 / lowered by {CIRCLE_LOWERING * 100.0:.1f} cm)"
    )
    paths = []
    for state in states:
        start = np.asarray(state["robot"].forward_kinematics(
            state["command_joint"]
        )["transform"], dtype=float)
        overhead = start[:3, 3].copy()
        center = overhead.copy()
        center[2] -= CIRCLE_LOWERING
        entry = center + np.array([CIRCLE_RADIUS, 0.0, 0.0])
        paths.append({
            "start": start,
            "overhead": overhead,
            "center": center,
            "entry": entry,
        })

    start_time = time.perf_counter()
    previous_time = start_time
    next_deadline = start_time
    last_print = start_time - 1.0
    max_errors = [0.0 for _ in states]
    max_steps = [0.0 for _ in states]
    total_duration = (
        CIRCLE_PREP_DURATION + CIRCLE_DURATION + CIRCLE_HOLD_DURATION
    )
    while True:
        now = time.perf_counter()
        elapsed = now - start_time
        if elapsed >= total_duration:
            break
        dt = float(np.clip(
            now - previous_time,
            0.5 * CONTROL_PERIOD,
            2.0 * CONTROL_PERIOD,
        ))
        previous_time = now
        targets = []
        if elapsed < CIRCLE_PREP_DURATION:
            progress = 0.0
            prep = quintic_progress(elapsed / CIRCLE_PREP_DURATION)
            phase = "进入圆周 / Moving to the circle"
            for path in paths:
                target = path["start"].copy()
                target[:3, 3] = (
                    path["overhead"]
                    + prep * (path["entry"] - path["overhead"])
                )
                targets.append(target)
        else:
            progress = quintic_progress(
                (elapsed - CIRCLE_PREP_DURATION) / CIRCLE_DURATION
            )
            angle = 2.0 * np.pi * progress
            phase = "画圆 / Tracing the circle"
            for state, path in zip(states, paths):
                target = path["start"].copy()
                target[:3, 3] = path["center"] + np.array([
                    CIRCLE_RADIUS * np.cos(angle),
                    state["circle_y_sign"]
                    * CIRCLE_RADIUS * np.sin(angle),
                    0.0,
                ])
                targets.append(target)
        observations = solve_dual_step(states, targets, dt)
        for index, observation in enumerate(observations):
            max_errors[index] = max(
                max_errors[index], observation["position_error"]
            )
            max_steps[index] = max(
                max_steps[index], observation["joint_step"]
            )
        if now - last_print >= TELEMETRY_PRINT_PERIOD:
            print_realtime_telemetry(phase, progress, states, observations)
            last_print = now
        next_deadline += CONTROL_PERIOD
        remaining = next_deadline - time.perf_counter()
        if remaining > 0.0:
            time.sleep(remaining)
        else:
            next_deadline = time.perf_counter()
    print(f"\n\n   {selected_scope(states)} | 头顶画圆结果 / Overhead circle result:")
    for index, state in enumerate(states):
        print(
            f"   - {state['label']} | 最大误差 / max_err={max_errors[index]*1000:.1f} mm, "
            f"最大关节步长 / max_dq={np.degrees(max_steps[index]):.3f}°"
        )


def return_both_to_zero(states):
    execute_dual_mit_joint_motion(
        states,
        [np.zeros(7, dtype=float) for _ in states],
        duration=10.0,
        label=f"3. {selected_scope(states)} | QP 演示完成，使用 MIT 回零 / QP demo complete. Returning to zero in MIT mode.",
        tolerance=0.15,
        settle_timeout=None,
    )
    print(f"   {selected_scope(states)} | 已使用 MIT 回到零位 / Reached zero in MIT mode")


def stop_robot(robot, label):
    if robot is None:
        return
    try:
        robot.set_stop()
    except Exception as error:
        print(f"\n停止电机失败 / Failed to stop motors [{label}]: {error}")


def main(selected_robots):
    print("=" * 68)
    print("T701-HT QP 举臂与头顶画圆例程 / T701-HT QP arm raise and overhead circle demo from the initial VR pose")
    print("=" * 68)
    print("电机控制模式 / Motor control mode: MIT（位置 / position + 速度 / velocity + 力矩 / torque + Kp + Kd）")
    validate_selected_urdf(selected_robots)
    states = [
        build_arm_state(label, robot, mirror_sign)
        for label, robot, mirror_sign in selected_robots
    ]
    targets = ", ".join(
        f"{state['label']}={state['shoulder_end']:+.4f} rad "
        f"({np.degrees(state['shoulder_end']):+.1f}°)"
        for state in states
    )
    print(f"J1 抬升目标 / J1 raise targets: {targets}")
    if len(states) == 2 and abs(
        abs(states[0]["shoulder_end"]) - abs(states[1]["shoulder_end"])
    ) > 0.1:
        print("警告：URDF 的左右 J1 限位不对称，右臂抬升幅度明显较小。 / Warning: The URDF J1 limits are asymmetric, so the right arm raises noticeably less.")
    print("请确保所选机械臂与头顶周围无障碍物，Ctrl+C 可随时停止。 / Keep the area around and above the selected arms clear. Press Ctrl+C to stop at any time.")
    move_both_to_start(states)
    configure_qp(states)
    for state in states:
        elbow_constraint = "J4 <= -0.05 rad" if state["elbow_branch_sign"] < 0 else "J4 >= +0.05 rad"
        print(
            f"{state['label']} | 约束 / Constraints: J1 -> "
            f"{np.degrees(state['shoulder_end']):.1f}°, "
            f"{elbow_constraint}"
        )
    execute_dual_raise(states)
    time.sleep(0.5)
    execute_dual_circles(states)
    time.sleep(0.5)
    return_both_to_zero(states)
    print("\n所选机械臂 QP 例程执行完成 / QP demo complete for the selected arms")


@return_home_on_exit(control_mode="mit", kp=MIT_KP, kd=MIT_KD)
def run_selected():
    selected_robots = []
    try:
        for label, config_path, mirror_sign in select_arm():
            selected_robots.append(
                (label, register_arm(T701HT(config_path), label), mirror_sign)
            )
        main(selected_robots)
    except KeyboardInterrupt:
        print("\n程序被用户中断 / Program interrupted by the user")
    except Exception as error:
        print(f"\n错误 / Error: {error}")


if __name__ == "__main__":
    run_selected()
