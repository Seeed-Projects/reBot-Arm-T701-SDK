#!/usr/bin/env python3
"""左臂、右臂或双臂：VR 初始姿态下的五秒连续笛卡尔位置演示。

Five-second continuous Cartesian position demo from the initial VR pose for one or both arms.
"""

import signal
import time
from contextlib import contextmanager

import numpy as np
from scipy.interpolate import PPoly, make_interp_spline

from Lib import T701HT
from Lib.ArmManager import CONFIG


DEMO_DURATION = 5.0
CONTROL_PERIOD = 0.01
HOME_SETTLE_TIMEOUT = 5.0  # 本侧关节和夹爪轨迹结束后允许的到位时间（秒）
# J1 至 J7，初始定位、演示和回零共用同一组 MIT 增益。
DEMO_KP = np.array([35., 30., 15., 15., 10., 8., 5.])
DEMO_KD = np.array([3., 1.04, .48, .48, .48, .48, .16])


# 两个 MoveL 示例共用初始定位和回零逻辑，VR 复用反馈、采样和制动。
def vr_initial_pose(mirrored=False):
    left = np.array([0.3, 0., 0., -1.87, 0., 0., np.pi / 2])
    return -left if mirrored else left


def gravity_torque(robot, q):
    signs = robot.joint_signs
    return signs * robot.get_Gravity(signs * q)


def _feedback(robot, refresh=False, gripper=False):
    motors = robot.Motors[:robot.motor_count + int(gripper and robot.has_gripper)]
    if refresh:
        previous = [m.get_motor_state().num for m in motors]
        robot.send_get_motor_state_cmd()
        time.sleep(.03)
        deadline = time.monotonic() + .5
        while any(m.get_motor_state().num == n for m, n in zip(motors, previous)):
            if time.monotonic() >= deadline:
                raise RuntimeError("电机反馈超时")
            robot.send_get_motor_state_cmd()
            time.sleep(.01)
        robot._movel_samples = {}
    now = time.monotonic()
    states = [m.get_motor_state() for m in motors]
    for i, state in enumerate(states):
        if state.fault or state.position == 999 or not np.isfinite([state.position, state.velocity]).all():
            raise RuntimeError(f"电机 {i+1} 反馈异常，故障码 {state.fault}")
        old, updated = robot._movel_samples.get(i, (None, now))
        if state.num != old:
            robot._movel_samples[i] = (state.num, now)
        elif now - updated > .5:
            raise RuntimeError(f"电机 {i+1} 反馈过期")
    return np.array([(s.position, s.velocity) for s in states]).T


def _send(robot, q, v, actual, kp, kd):
    gravity = gravity_torque(robot, actual)
    if not np.isfinite([q, v, gravity]).all():
        raise RuntimeError("MIT 指令无效")
    # 曲线已校验，消除关节边界附近的浮点误差。
    q = np.clip(q, robot.joint_limits["lower"], robot.joint_limits["upper"])
    tau = np.clip(gravity, -robot.max_torque, robot.max_torque)
    if not robot.pos_vel_tqe_kp_kd(q, v, tau, kp, kd):
        raise RuntimeError("MIT 指令被拒绝")


def _ticks():
    start = deadline = time.monotonic()
    while True:
        yield time.monotonic() - start
        deadline += .01
        remaining = deadline - time.monotonic()
        if remaining > 0:
            time.sleep(remaining)
        else:
            deadline = time.monotonic()


def _curve(q, v, target, limits, vmax, amax, duration=2.):
    """七段 S 曲线。接续反馈速度，终点速度和两端加速度为零。"""
    lower, upper = np.atleast_1d(limits["lower"]), np.atleast_1d(limits["upper"])
    if (np.any(q < lower - .05) or np.any(q > upper + .05)
            or np.any(target < lower) or np.any(target > upper)):
        raise ValueError("反馈位置或目标超出关节限位")
    if np.any(abs(v) > vmax):
        raise ValueError("起始速度超限")
    q = np.clip(q, lower, upper)
    # 加速和减速各占 41%，各用 1% 的时间平滑升降加速度。
    for _ in range(100):
        h, ramp = .41 * duration, .01 * duration
        cruise = (target - q - v * h / 2) / (duration - h)
        up, down = (cruise - v) / (h - ramp), -cruise / (h - ramp)
        ratio = max(np.max(abs(cruise) / vmax),
                    np.sqrt(np.max(np.maximum(abs(up), abs(down)) / amax)))
        if ratio <= 1.:
            break
        duration = np.ceil(duration * ratio * 100) / 100
    else:
        raise RuntimeError("无法在速度和加速度限位内规划 S 曲线")

    t = np.array([0., ramp, h-ramp, h, duration-h, duration-h+ramp, duration-ramp, duration])
    zero = np.zeros_like(q)
    acc = np.array([zero, up, up, zero, zero, down, down, zero])
    jerk = np.diff(acc, axis=0) / np.diff(t)[:, None]
    velocity = PPoly(np.stack([jerk, acc[:-1]]), t).antiderivative()
    velocity.c[-1] += v
    position = velocity.antiderivative()
    position.c[-1] += q
    # 仅当初速与巡航速度反向时，位置在首段加速过程中存在内部极值。
    for j in np.flatnonzero(v * cruise < 0):
        speed = PPoly(velocity.c[:, :3, j], t[:4])
        peak = position(speed.roots(extrapolate=False))[:, j]
        if np.any(peak < lower[j] - 1e-9) or np.any(peak > upper[j] + 1e-9):
            raise RuntimeError(f"J{j+1} 换向会超出位置限位")
    return position


def _arm_curves(moves, homing=None):
    """两臂共用较长的规划时间。回零时单臂规划失败则单独制动。"""
    plans, duration = {}, 2.
    pending = list(moves)
    while pending:
        label = pending.pop()
        try:
            plans[label] = _curve(*moves[label], duration)
            if plans[label].x[-1] > duration:
                duration = plans[label].x[-1]
                pending = [other for other in moves if other != label]
        except (ValueError, RuntimeError) as error:
            if homing is None:
                raise
            print(f"{label} 无法回零，{error}")
            _brake(label, homing.pop(label)[0])
            del moves[label]
            plans.pop(label, None)
    return plans, duration


def _sample(curve, elapsed, target):
    if elapsed >= curve.x[-1]:
        return target, np.zeros_like(target)
    return curve(elapsed), curve(elapsed, 1)


def move_to_start(robots, targets, kp, kd):
    moves = {}
    for label, robot, _ in robots:
        q, v = _feedback(robot, refresh=True)
        moves[label] = (q, v, targets[label], robot.joint_limits,
                        robot.velocity_limits, robot.acceleration_limits)
    plans, duration = _arm_curves(moves)
    print(f"移动到 VR 初始姿态，规划用时 {duration:.2f} s")
    errors = {}
    for elapsed in _ticks():
        if elapsed >= max(25., duration + 5.):
            raise RuntimeError(f"初始定位超时，关节误差 {errors}")
        for label, robot, _ in robots:
            q, v = _sample(plans[label], elapsed, targets[label])
            _send(robot, q, v, _feedback(robot)[0], kp, kd)
            errors[label] = abs(_feedback(robot)[0] - targets[label])
        if elapsed >= duration and all(e.max() <= .08 for e in errors.values()):
            for label, err in errors.items():
                print(f"{label} 最大到位误差 {err.max():.3f} rad")
            return


def _brake(label, robot):
    for i in range(3):
        try:
            if robot.set_brake() is False:
                raise RuntimeError("制动指令被拒绝")
        except Exception as error:
            print(f"{label} 制动失败，{error}")
        if i < 2:
            time.sleep(.01)


def _home(robots, kp, kd):
    active, moves = {}, {}
    zero = np.zeros(7)
    for label, robot, _ in robots:
        try:
            q, v = _feedback(robot, refresh=True, gripper=True)
            if max(abs(q)) > .15 or max(abs(v)) > .25:
                grip = None
                if robot.has_gripper:
                    grip = _curve(q[7:], v[7:], zero[:1], robot.gripper_limits, .35, 1.)
                moves[label] = (q[:7], v[:7], zero, robot.joint_limits,
                                robot.velocity_limits, robot.acceleration_limits)
                active[label] = (robot, grip)
            else:
                print(f"{label} 已在零位")
        except Exception as error:
            print(f"{label} 无法回零，{error}")
            _brake(label, robot)

    plans, duration = _arm_curves(moves, active)
    if not active:
        return
    print(f"机械臂回零规划用时 {duration:.2f} s")
    for elapsed in _ticks():
        for label, (robot, grip) in list(active.items()):
            try:
                actual, velocity = _feedback(robot, gripper=True)
                end = max(duration, grip.x[-1]) if grip is not None else duration
                settled = max(abs(actual)) <= .15 and max(abs(velocity)) <= .25
                if elapsed >= end + HOME_SETTLE_TIMEOUT and not settled:
                    pending = [
                        f"{'夹爪' if i == 7 else f'J{i+1}'} (q={p:.3f}, v={v:.3f})"
                        for i, (p, v) in enumerate(zip(actual, velocity))
                        if abs(p) > .15 or abs(v) > .25
                    ]
                    raise TimeoutError(f"回零超时 {elapsed:.2f} s，未到位：{', '.join(pending)}")
                q, v = _sample(plans[label], elapsed, zero)
                if grip is not None:
                    gq, gv = _sample(grip, elapsed, zero[:1])
                    if not robot.gripper_control_MIT(gq[0], gv[0], 0., 5., .5, send=False):
                        raise RuntimeError("夹爪回零命令被拒绝")
                _send(robot, q, v, actual[:7], kp, kd)
                if elapsed >= end and settled:
                    print(f"{label} 已回零")
                    del active[label]
            except Exception as error:
                print(f"{label} 回零中止，{error}")
                del active[label]
                _brake(label, robot)
        if not active:
            return


@contextmanager
def selected_arms(kp, kd):
    modes = {"1": ("left",), "2": ("right",), "3": ("left", "right")}
    robots = []
    previous = signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        choice = input("选择机械臂（1=左臂 2=右臂 3=双臂）：").strip()
        while choice not in modes:
            choice = input("请输入 1、2 或 3：").strip()
        for side in modes[choice]:
            label, sign = ("左臂", 1.) if side == "left" else ("右臂", -1.)
            robot = T701HT(CONFIG[side])
            robots.append((label, robot, sign))
            if not np.isin(robot.joint_signs, [-1, 1]).all() or robot.joint_signs.shape != (7,):
                raise ValueError(f"{label} joint_signs 配置无效")
            limits = np.asarray([robot.velocity_limits, robot.acceleration_limits, robot.max_torque])
            if limits.shape != (3, 7) or not np.isfinite(limits).all() or np.any(limits <= 0):
                raise ValueError(f"{label} 速度、加速度或力矩限值无效")
        try:
            yield robots
        except KeyboardInterrupt:
            print("\n已中断，准备回零。再次中断可取消回零并制动。")
        finally:
            try:
                print("平滑回零，含已连接的夹爪")
                _home(robots, kp, kd)
            except KeyboardInterrupt:
                print("\n回零中断，正在制动")
    finally:
        for label, robot, _ in robots:
            _brake(label, robot)
        signal.signal(signal.SIGTERM, previous)


def smooth_spline(times, values):
    """五次样条贯穿中间点；仅整个动作的首尾速度、加速度为零。

    Pass through intermediate points with a quintic spline. Velocity and acceleration are zero at the motion endpoints.
    """
    values = np.asarray(values, dtype=float)
    zeros = np.zeros(values.shape[1:])
    return make_interp_spline(
        times, values, k=5,
        bc_type=([(1, zeros), (2, zeros)], [(1, zeros), (2, zeros)]),
    )


def trajectory_extrema(spline, order=0):
    """检查每个分段多项式的全部极值，包含采样点之间的样条极值。

    Check all extrema of each polynomial segment, including those between sample points.
    """
    lower, upper = [], []
    for joint in range(spline.c.shape[1]):
        piecewise = PPoly.from_spline((spline.t, spline.c[:, joint], spline.k))
        if order:
            piecewise = piecewise.derivative(order)
        roots = piecewise.derivative().roots(extrapolate=False)
        roots = roots[np.isfinite(roots) & (roots > 0.) & (roots < DEMO_DURATION)]
        samples = np.r_[0., spline.t, roots, DEMO_DURATION]
        samples = samples[(samples >= 0.) & (samples <= DEMO_DURATION)]
        values = piecewise(samples)
        lower.append(np.min(values))
        upper.append(np.max(values))
    return np.asarray(lower), np.asarray(upper)


def plan_demo(robots, pose_at, reference_targets):
    """运动前完成逆解和极值检查；幅度适配五秒时长，不延长演示时间。

    Solve IK and check extrema before motion. Scale amplitude to fit the five-second demo.
    """
    sample_times = np.linspace(0., DEMO_DURATION, 101)
    scale = 1.
    for _ in range(8):
        plans = {}
        largest_ratio = 1.
        for label, robot, mirror_sign in robots:
            reference = np.asarray(reference_targets[label], dtype=float)
            q = reference.copy()
            positions = [q.copy()]
            for sample in sample_times[1:]:
                position, rotation = pose_at(label, mirror_sign, sample, scale)
                solution = robot.inverse_kinematics(
                    target_position=position, target_rotation=rotation,
                    init_q=q * robot.joint_signs, multi_init=False, max_iter=1000,
                    eps=1e-8, damping=1e-3,
                )
                if solution is None:
                    raise RuntimeError(f"{label} | 五秒路径逆解失败 / Five-second path IK failed at {sample:.2f} s")
                q = np.asarray(solution, dtype=float)
                if q.shape != reference.shape or not np.all(np.isfinite(q)):
                    raise RuntimeError(f"{label} | 五秒路径逆解无效 / Invalid IK solution for the five-second path")
                q = q * robot.joint_signs
                if robot._has_joint_jump(positions[-1], q):
                    raise RuntimeError(f"{label} | 五秒路径存在关节跳变 / Joint jump in the five-second path")
                positions.append(q.copy())
            spline = smooth_spline(sample_times, positions)
            lower, upper = trajectory_extrema(spline)
            if (np.any(lower < robot.joint_limits["lower"] - 1e-9)
                    or np.any(upper > robot.joint_limits["upper"] + 1e-9)):
                raise RuntimeError(f"{label} | 五秒路径超出关节限位 / Five-second path exceeds joint limits")
            velocity_low, velocity_high = trajectory_extrema(spline, 1)
            accel_low, accel_high = trajectory_extrema(spline, 2)
            velocity_peak = np.maximum(abs(velocity_low), abs(velocity_high))
            accel_peak = np.maximum(abs(accel_low), abs(accel_high))
            largest_ratio = max(
                largest_ratio,
                float(np.max(velocity_peak / robot.velocity_limits)),
                float(np.max(accel_peak / robot.acceleration_limits)),
            )
            plans[label] = spline
        if largest_ratio <= 1.000001:
            print(f"连续演示时长 / Continuous demo duration: {DEMO_DURATION:.0f} s（VR 初始姿态和回零另计 / Excludes VR setup and homing）")
            if scale < .999:
                print(f"为保持五秒时长，动作幅度已缩放 / Motion scaled to fit five seconds: {scale * 100:.0f}%")
            return plans
        scale *= min(.9, .95 / largest_ratio)
        if scale < .05:
            break
    raise RuntimeError("无法在五秒内生成连续路径 / Could not generate a continuous five-second path")


def execute_demo(robots, plans):
    """左右臂共用一个时钟，实时采样样条；不堆积过期轨迹点。

    Sample the spline in real time on a shared arm clock and discard expired points.
    """
    print("开始五秒连续演示（全程 MIT 控制） / Starting the five-second demo in MIT mode...", flush=True)
    start = time.perf_counter()
    tick = 0
    while True:
        elapsed = min(time.perf_counter() - start, DEMO_DURATION)
        for label, robot, _ in robots:
            q = plans[label](elapsed)
            velocity = plans[label](elapsed, 1)
            gravity = gravity_torque(robot, q)
            if gravity.shape != q.shape or not np.all(np.isfinite(gravity)):
                raise RuntimeError(f"{label} | 重力前馈无效 / Invalid gravity feedforward")
            if robot.pos_vel_tqe_kp_kd(
                q, velocity,
                np.clip(gravity, -np.asarray(robot.max_torque), robot.max_torque),
                DEMO_KP, DEMO_KD,
            ) is False:
                raise RuntimeError(f"{label} | 五秒路径指令发送失败 / Failed to send a command for the five-second path")
        if elapsed >= DEMO_DURATION:
            break
        tick = max(tick + 1, int((time.perf_counter() - start) / CONTROL_PERIOD) + 1)
        deadline = start + min(tick * CONTROL_PERIOD, DEMO_DURATION)
        remaining = deadline - time.perf_counter()
        if remaining > 0.:
            time.sleep(remaining)
    print(f"五秒连续演示完成，实际用时 / Five-second demo complete. Elapsed: {time.perf_counter() - start:.3f} s", flush=True)

# 保留 -X、镜像 Y、对角线和正方形路径，连成一条曲线，不再逐段停顿回位。 / Join the -X, mirrored Y, diagonal, and square paths into one continuous curve.
POSITION_OFFSETS = np.array([
    [0., 0., 0.],
    [-.05, 0., 0.],
    [-.05, .04, 0.],
    [-.03, -.03, .03],
    [-.035, 0., 0.],
    [-.035, -.035, 0.],
    [0., -.035, 0.],
    [0., 0., 0.],
])


def build_position_path(robots, targets):
    offsets = smooth_spline(np.linspace(0., DEMO_DURATION, len(POSITION_OFFSETS)), POSITION_OFFSETS)
    bases = {}
    for label, robot, _ in robots:
        current = robot.forward_kinematics(targets[label] * robot.joint_signs)
        if current is None:
            raise RuntimeError(f"{label} | 无法计算 VR 初始位姿 / Could not compute the initial VR pose")
        bases[label] = (np.asarray(current["position"]), np.asarray(current["rotation"]))

    def pose_at(label, mirror_sign, elapsed, scale):
        position, rotation = bases[label]
        offset = offsets(elapsed) * scale
        offset[1] *= mirror_sign
        return position + offset, rotation

    return pose_at


def main():
    with selected_arms(DEMO_KP, DEMO_KD) as robots:
        targets = {label: vr_initial_pose(sign < 0.) for label, _, sign in robots}
        plans = plan_demo(robots, build_position_path(robots, targets), targets)
        move_to_start(robots, targets, DEMO_KP, DEMO_KD)
        execute_demo(robots, plans)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n用户中断")
    except Exception as error:
        raise SystemExit(f"错误：{error}") from error
