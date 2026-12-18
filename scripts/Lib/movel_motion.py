"""原 T701 MoveL 的 MIT 初始定位、平滑回零及中断制动。"""

import signal
import time
from contextlib import contextmanager

import numpy as np
from scipy.interpolate import PPoly

from .ArmManager import CONFIG
from .t701_ht import T701HT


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
            robot.set_brake()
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
                q, v = _sample(plans[label], elapsed, zero)
                if grip is not None:
                    gq, gv = _sample(grip, elapsed, zero[:1])
                    if not robot.gripper_control_MIT(gq[0], gv[0], 0., 5., .5, send=False):
                        raise RuntimeError("夹爪回零命令被拒绝")
                _send(robot, q, v, actual[:7], kp, kd)
                if (elapsed >= duration and (grip is None or elapsed >= grip.x[-1])
                        and max(abs(actual)) <= .15 and max(abs(velocity)) <= .25):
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
