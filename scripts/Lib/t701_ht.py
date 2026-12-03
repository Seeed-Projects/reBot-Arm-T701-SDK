import time
from contextvars import ContextVar
from functools import wraps
from types import SimpleNamespace
import signal
import sys
import os
import yaml
import numpy as np
import pinocchio as pin
from scipy.spatial.transform import Rotation as R
from scipy.interpolate import BPoly, CubicSpline, PPoly

try:
    import t701_ht_can_serial_adapter as htr
except ImportError as e:
    print(f"导入 hightorque_robot 失败 / Failed to import hightorque_robot: {e}")
    print("请安装 hightorque_robot wheel 包。 / Install the hightorque_robot wheel.")
    print("安装命令 / Install command: pip install hightorque_robot-*.whl")
    sys.exit(1)

# 功能姿态与结束回零由现有核心库提供。 / The core SDK provides operational poses and return-to-zero cleanup.
J7_LEGACY_OFFSET = np.pi / 2.0


def left_legacy_pose(values):
    """旧左臂位置预设转新坐标；速度、反馈、新录制轨迹不得调用此函数。

    Convert legacy left-arm position presets to the new coordinates. Use only for position presets.
    """
    pose = np.array(values, dtype=float, copy=True)
    if pose.shape[-1:] != (7,) or not np.all(np.isfinite(pose)):
        raise ValueError("旧姿态必须包含七个有限关节位置。 / The legacy pose must contain seven finite joint positions.")
    pose[..., 6] += J7_LEGACY_OFFSET
    return pose


VR_LEFT_JOINTS = left_legacy_pose([0.3, 0.0, 0.0, -1.87, 0.0, 0.0, 0.0])


def vr_initial_pose(mirrored=False):
    """左右镜像的抬臂初始姿态，夹爪方向与旧版 VR 保持一致。

    Mirrored initial arm-raise poses with the original VR gripper orientation.
    """
    return -VR_LEFT_JOINTS.copy() if mirrored else VR_LEFT_JOINTS.copy()


def legacy_tool_rotation(rotation):
    """将旧夹爪局部轴的相对旋转转到新末端 frame，不改变世界轴动作。

    Convert relative rotations from legacy gripper axes to the new tool frame while preserving world-axis motion.
    """
    rotation = np.asarray(rotation, dtype=float)
    if rotation.shape != (3, 3) or not np.all(np.isfinite(rotation)):
        raise ValueError("旧工具旋转必须是有限的 3×3 矩阵。 / The legacy tool rotation must be a finite 3×3 matrix.")
    old_to_new = np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]])
    return old_to_new.T @ rotation @ old_to_new


_active_arms = ContextVar("openarm_active_motion_arms", default=None)
_active_signals = ContextVar("openarm_shutdown_signals", default=None)
DEFAULT_KP = [30., 50., 60., 25., 15., 10., 10.]
DEFAULT_KD = [3., 5., 6., 2.5, 1.5, 1., 1.]
HOME_POSITION_TOLERANCE = .15
HOME_VELOCITY_TOLERANCE = .25


class ShutdownSignals:
    """首次中断进入回零；再次中断直接结束回零，仍发送停止命令。

    The first interruption starts the return to zero. A second aborts the return and still sends a stop command.
    """

    def __init__(self):
        self.previous = {}
        self.requested = False
        self.immediate = False
        self.homing = False
        self.stopping = False

    def handle(self, signum, _frame):
        if self.stopping:
            self.immediate = True
            return
        if self.requested or self.homing:
            self.immediate = True
            print("\n再次中断，立即停止。 / Interrupted again. Stopping immediately.", flush=True)
        else:
            self.requested = True
            print("\n收到退出请求，先回真实零位。 / Exit requested. Returning to true zero first.", flush=True)
        raise KeyboardInterrupt

    def install(self):
        for sig in (signal.SIGINT, signal.SIGTERM):
            self.previous[sig] = signal.signal(sig, self.handle)
        return self

    def restore(self):
        for sig, previous in self.previous.items():
            signal.signal(sig, previous)
        self.previous.clear()


def register_arm(robot, label):
    """在创建成功后立即登记，后续初始化失败也会进入统一收尾。

    Register the arm immediately after construction so later initialization failures still trigger cleanup.
    """
    arms = _active_arms.get()
    if arms is not None and not any(item["robot"] is robot for item in arms):
        arms.append({"label": label, "robot": robot})
    return robot


def forget_registered_arms():
    """用于在处理离线绘图前已经完成回零和停止的脚本。

    Use when a script has already returned to zero and stopped before offline plotting.
    """
    arms = _active_arms.get()
    if arms is not None:
        arms.clear()


def _states(arms):
    result, seen = [], set()
    for item in arms:
        state = dict(item) if isinstance(item, dict) else {"label": item[0], "robot": item[1]}
        if id(state["robot"]) not in seen:
            result.append(state)
            seen.add(id(state["robot"]))
    return result


def _vector(value, count, label):
    value = np.asarray(value, dtype=float)
    if value.shape != (count,) or not np.all(np.isfinite(value)):
        raise ValueError(f"{label} | 维度或数值无效 / Invalid dimensions or values")
    return value


def _feedback(robot):
    count = robot.motor_count
    position = _vector(robot.get_current_pos(), count, "关节位置反馈")
    velocity = _vector(robot.get_current_vel(), count, "关节速度反馈")
    # SDK 的 position 可能是缓存值；有电机原始反馈时一并检查时间和故障。 / SDK positions can be cached. When raw motor feedback is available, check its age and fault code.
    for motor in getattr(robot, "Motors", []):
        state = motor.get_current_motor_state()
        if hasattr(state, "fault") and int(state.fault) != 0:
            raise RuntimeError(f"电机 / Motor ID{motor.get_motor_id()} | 故障 / Fault")
        if hasattr(state, "time"):
            age = time.time() - float(state.time)
            if not np.isfinite(age) or not -.05 <= age <= .5:
                raise RuntimeError(f"电机 / Motor ID{motor.get_motor_id()} | 反馈过期 / Stale feedback")
    return position, velocity



def _curve_bounds(curve, derivative=0):
    """五次回零曲线的解析极值，覆盖帧与帧之间的峰值。

    Analytic extrema of the quintic return-to-zero curve, including peaks between frames.
    """
    coefficients = curve.derivative(derivative).c[:, 0, :]
    span = curve.x[-1] - curve.x[0]
    bounds = []
    for values in coefficients.T:
        roots = np.roots(np.polyder(values))
        points = [0., span] + [float(r.real) for r in roots
                              if abs(r.imag) < 1e-9 and 0. < r.real < span]
        extrema = np.polyval(values, points)
        bounds.append((np.min(extrema), np.max(extrema)))
    return np.asarray(bounds).T


def _home_curve(state, min_duration, speed):
    """从实测位置和速度接续，终点位置、速度及加速度均为零。

    Start with measured position and velocity. The endpoint has zero position, velocity, and acceleration.
    """
    robot = state["robot"]
    q, v = state["start"], state["start_velocity"]
    count = robot.motor_count
    configured_v = _vector(getattr(robot, "velocity_limits", np.full(count, speed)), count, "速度限制")
    configured_a = _vector(getattr(robot, "acceleration_limits", np.full(count, 2.)), count, "加速度限制")
    if np.any(configured_v <= 0.) or np.any(configured_a <= 0.):
        raise ValueError("回零速度、加速度限制必须大于零。 / Return-to-zero speed and acceleration limits must be positive.")
    # 已有速度须先平滑消减，不能在第一帧直接跳成回零低速。 / Ramp down the initial velocity smoothly before moving back to zero.
    allowed_v = np.maximum(np.minimum(configured_v, speed), abs(v))
    base = max(float(min_duration), 1.875 * float(np.max(abs(q))) / speed)
    candidates = sorted({max(float(min_duration), base * factor)
                         for factor in [*(.8**i for i in range(10)), *(1.25**i for i in range(14))]})
    zeros = np.zeros(count)
    for duration in candidates:
        curve = PPoly.from_bernstein_basis(BPoly.from_derivatives(
            [0., duration], [[q, v, zeros], [zeros, zeros, zeros]],
        ))
        lower, upper = _curve_bounds(curve)
        vl, vh = _curve_bounds(curve, 1)
        al, ah = _curve_bounds(curve, 2)
        if (np.all(lower >= state["lower"] - 1e-9)
                and np.all(upper <= state["upper"] + 1e-9)
                and np.all(np.maximum(abs(vl), abs(vh)) <= allowed_v + 1e-9)
                and np.all(np.maximum(abs(al), abs(ah)) <= configured_a + 1e-9)):
            return curve, duration
    raise RuntimeError("当前位置和速度无法生成限位内的平滑回零路径。 / Current position and velocity cannot produce a smooth return-to-zero path within the limits.")



def brake_motors(robot, motors=None, *, repeats=3, period=.01):
    """显式发送电机阻尼刹车；不以 stop 代替，不启动位置或 MIT 保持。

    Explicitly send motor damping brake without calling stop or starting position or MIT hold.
    """
    selected = list(robot.get_motors() if motors is None else motors)
    if not selected:
        raise RuntimeError("没有可刹车的电机。 / No motors available for braking.")
    errors = []
    for attempt in range(repeats):
        queued = False
        for motor in selected:
            try:
                motor.brake()
                queued = True
            except Exception as error:
                errors.append(str(error))
        if queued:
            try:
                robot.motor_send_cmd()
            except Exception as error:
                errors.append(str(error))
        if attempt + 1 < repeats:
            time.sleep(period)
    if errors:
        raise RuntimeError("发送电机阻尼刹车失败 / Failed to send motor damping brake: " + "; ".join(errors))



def raw_motor_home_and_finish(robot, config, *, signals=None):
    """底层示例仅控制明确选择的电机，平滑回其零位后发送阻尼刹车。

    Smoothly return only the selected low-level demo motors to zero, then apply damping brake.
    """
    motors = list(robot.get_motors())
    root = config["robot"]
    definitions = [entry for board in root["CANboard"].values()
                   for port in board["CANport"].values() for entry in port["motor"].values()]
    if len(definitions) != len(motors):
        brake_motors(robot, motors)
        raise RuntimeError("底层回零电机与配置数量不一致。 / Low-level return-to-zero motor count does not match the configuration.")
    high = root.get("home_parameters")
    if high is None:
        brake_motors(robot, motors)
        raise RuntimeError("底层示例缺少关节回零配置。 / Joint return-to-zero configuration is missing for the low-level example.")
    class SelectedMotors:
        def __init__(self):
            self.Motors = motors
            self.motor_count = len(motors)
            ids = [motor.get_motor_id() for motor in motors]
            self.max_torque = np.asarray([high["max_torque"][i-1] if i <= 7 else .5 for i in ids])
            self.velocity_limits = np.asarray([high["velocity_limits"][i-1] if i <= 7 else .5 for i in ids])
            self.acceleration_limits = np.asarray([high["acceleration_limits"][i-1] if i <= 7 else 1. for i in ids])
            self.joint_limits = {
                bound: np.asarray([high["joint_limits"][bound][i-1] if i <= 7 else high["gripper_limits"][bound] for i in ids])
                for bound in ("lower", "upper")
            }
        def get_current_pos(self):
            return np.asarray([m.get_current_motor_state().position for m in motors])
        def get_current_vel(self):
            return np.asarray([m.get_current_motor_state().velocity for m in motors])
        def send_get_motor_state_cmd(self):
            for motor in motors:
                motor.send_state_cmd()
        def motor_send_cmd(self):
            robot.motor_send_cmd()
        def get_motors(self):
            return motors
        def Joint_Pos_Vel(self, q, v, torque, **kwargs):
            if not np.all(np.isfinite(np.r_[q, v, torque])):
                raise RuntimeError("底层回零命令无效。 / Invalid low-level return-to-zero command.")
            if np.any(q < self.joint_limits["lower"]) or np.any(q > self.joint_limits["upper"]):
                raise RuntimeError("底层回零目标超出限位。 / Low-level return-to-zero target exceeds limits.")
            for motor, position, speed, limit in zip(motors, q, v, torque):
                motor.pos_vel_MAXtqe(float(position), float(speed), float(limit))
            robot.motor_send_cmd()
            return True
    selected = SelectedMotors()
    return home_and_stop([("所选电机", selected)], signals=signals,
                         kp=np.zeros(selected.motor_count), kd=np.zeros(selected.motor_count))


def home_and_stop(arms, *, control_mode="posvel", kp=None, kd=None,
                  controller=None, min_duration=3., speed=.35, tolerance=HOME_POSITION_TOLERANCE,
                  settle_timeout=None, signals=None):
    """逐臂验证反馈，协调平滑回零，最后逐臂发送电机阻尼刹车。

    MIT、位置速度、速度、软件力矩控制均保持调用方模式。单臂反馈失效
    不阻止另一臂收尾；默认不设到位等待超时，持续闭环到放宽后的容差。
    缺失反馈、第二次中断时只尝试刹车，不能保证自动回零。
    """
    if control_mode not in ("posvel", "mit", "velocity", "torque"):
        raise ValueError(f"未知回零模式 / Unknown return-to-zero mode: {control_mode}")
    states = _states(arms)
    if not states:
        return True
    signals = signals or _active_signals.get()
    if signals is not None:
        signals.homing = True
    active, errors = [], []
    interrupted = False
    try:
        if signals is not None and signals.immediate:
            return False
        for state in states:
            robot, label = state["robot"], state["label"]
            try:
                robot.send_get_motor_state_cmd()
                robot.motor_send_cmd()
                time.sleep(.03)
                position, velocity = _feedback(robot)
                count = robot.motor_count
                lower = _vector(robot.joint_limits["lower"], count, "限位下界")
                upper = _vector(robot.joint_limits["upper"], count, "限位上界")
                if np.any(lower > 0.) or np.any(upper < 0.):
                    raise ValueError("当前关节配置不包含真实零位。 / The current joint configuration excludes true zero.")
                if np.any(position < lower - .05) or np.any(position > upper + .05):
                    raise ValueError("当前位置超出限位，无法生成回零路径。 / Current position exceeds limits. Cannot generate a return-to-zero path.")
                # 在模型边界附近的反馈舍入误差不应导致起点命令被 SDK 拒绝。 / Tolerate feedback rounding near model bounds so the SDK can accept the initial command.
                state["start"] = np.clip(position, lower, upper)
                state["start_velocity"] = velocity.copy()
                state["lower"], state["upper"] = lower, upper
                state["kp"] = _vector(state.get("kp", kp if kp is not None else DEFAULT_KP), count, "回零 KP")
                state["kd"] = _vector(state.get("kd", kd if kd is not None else DEFAULT_KD), count, "回零 KD")
                state["torque_limit"] = _vector(robot.max_torque, count, "最大力矩")
                state["last_error"] = float(np.max(abs(position)))
                state["gripper"] = None
                gripper_at_zero = True
                if hasattr(robot, "get_current_pos_gripper") and getattr(robot, "gripper_limits", None) is not None:
                    grip_q = float(robot.get_current_pos_gripper())
                    grip_v = float(robot.get_current_vel_gripper())
                    lo, hi = float(robot.gripper_limits["lower"]), float(robot.gripper_limits["upper"])
                    if not np.all(np.isfinite([grip_q, grip_v, lo, hi])) or not lo <= 0. <= hi or not lo-.05 <= grip_q <= hi+.05:
                        raise ValueError("夹爪反馈或回零范围无效。 / Invalid gripper feedback or return-to-zero range.")
                    grip = {"start": np.array([np.clip(grip_q, lo, hi)]), "start_velocity": np.array([grip_v]),
                            "lower": np.array([lo]), "upper": np.array([hi]),
                            "robot": SimpleNamespace(motor_count=1, velocity_limits=np.array([.5]), acceleration_limits=np.array([1.]))}
                    grip["curve"], grip["duration"] = _home_curve(grip, min_duration, .35)
                    state["gripper"] = grip
                    gripper_at_zero = abs(grip_q) <= tolerance and abs(grip_v) <= HOME_VELOCITY_TOLERANCE
                if np.max(abs(position)) <= tolerance and np.max(abs(velocity)) <= HOME_VELOCITY_TOLERANCE and gripper_at_zero:
                    print(f"{label} | 已在真实零位 / Already at true zero. 最大误差 / Maximum error: {state['last_error']:.3f} rad", flush=True)
                else:
                    state["curve"], state["duration"] = _home_curve(state, min_duration, speed)
                    state["velocity_limit"] = np.maximum(speed, abs(velocity))
                    active.append(state)
            except Exception as error:
                errors.append(f"{label}: {error}")
                print(f"\n{label} | 无法回零 / Cannot return to zero: {error}", flush=True)
                try:
                    brake_motors(robot)
                    state["stopped"] = True
                except Exception as stop_error:
                    errors.append(f"{label}停止失败: {stop_error}")
        if not active:
            return not errors
        start = time.monotonic()
        next_deadline = time.perf_counter()
        print("\n退出收尾，平滑回到真实零位（全部关节为 0） / Exiting. Returning smoothly to true zero (all joints at 0)...", flush=True)
        while active:
            elapsed = time.monotonic() - start
            for state in list(active):
                robot, label = state["robot"], state["label"]
                try:
                    actual, actual_velocity = _feedback(robot)
                    duration = state["duration"]
                    curve_time = min(elapsed, duration)
                    target = state["curve"](curve_time)
                    velocity = state["curve"](curve_time, 1)
                    if elapsed >= duration:
                        target = np.zeros(robot.motor_count)
                        velocity = np.zeros(robot.motor_count)
                    grip = state["gripper"]
                    gripper_settled = True
                    if grip is not None:
                        t_grip = min(elapsed, grip["duration"])
                        gq, gv = float(grip["curve"](t_grip)[0]), float(grip["curve"](t_grip, 1)[0])
                        if elapsed >= grip["duration"]:
                            gq, gv = 0., 0.
                        if control_mode in ("mit", "torque"):
                            grip_ok = robot.gripper_control_MIT(gq, gv, 0., 5., .5, send=False)
                        else:
                            robot.Motors[robot.gripper_id - 1].pos_vel_MAXtqe(gq, max(abs(gv), .03), .5)
                            grip_ok = True
                        if grip_ok is False:
                            raise RuntimeError("夹爪回零命令被拒绝。 / Gripper return-to-zero command rejected.")
                    if control_mode == "posvel":
                        # 此接口的速度为幅值；目标方向由位置决定。 / This interface takes a speed magnitude and derives direction from the target position.
                        success = robot.Joint_Pos_Vel(target, np.maximum(abs(velocity), .03), robot.max_torque, iswait=False)
                    elif control_mode == "velocity":
                        command = velocity + 2. * (target - actual)
                        command = np.clip(command, -state["velocity_limit"], state["velocity_limit"])
                        success = robot.Joint_Vel(command)
                    else:
                        gravity = _vector(robot.get_Gravity(actual), robot.motor_count, "重力前馈")
                        if control_mode == "torque":
                            torque = state["kp"] * (target - actual) + state["kd"] * (velocity - actual_velocity) + gravity
                            zeros = np.zeros(robot.motor_count)
                            success = robot.pos_vel_tqe_kp_kd(zeros, zeros, np.clip(torque, -state["torque_limit"], state["torque_limit"]), zeros, zeros)
                        elif controller is not None:
                            success = controller(state, target, velocity, actual, actual_velocity)
                        else:
                            success = robot.pos_vel_tqe_kp_kd(target, velocity, np.clip(gravity, -state["torque_limit"], state["torque_limit"]), state["kp"], state["kd"])
                    if success is False:
                        raise RuntimeError("回零命令被拒绝。 / Return-to-zero command rejected.")
                    if grip is not None:
                        grip_actual = float(robot.get_current_pos_gripper())
                        grip_velocity = float(robot.get_current_vel_gripper())
                        if not np.all(np.isfinite([grip_actual, grip_velocity])):
                            raise RuntimeError("夹爪回零反馈无效。 / Invalid gripper feedback during return to zero.")
                        gripper_settled = elapsed >= grip["duration"] and abs(grip_actual) <= tolerance and abs(grip_velocity) <= HOME_VELOCITY_TOLERANCE
                    state["last_error"] = float(np.max(abs(actual)))
                    # 到达插值末端后继续闭环确认零位，绝不按时间直接宣告到位。 / After interpolation ends, use closed-loop feedback to confirm arrival at zero.
                    if elapsed >= duration and state["last_error"] <= tolerance and np.max(abs(actual_velocity)) <= HOME_VELOCITY_TOLERANCE and gripper_settled:
                        if control_mode == "velocity":
                            robot.Joint_Vel(np.zeros(robot.motor_count))
                        print(f"{label} | 已回零 / Returned to zero. 最大误差 / Maximum error: {state['last_error']:.3f} rad", flush=True)
                        active = [item for item in active if item is not state]
                    elif settle_timeout is not None and elapsed > duration + settle_timeout:
                        raise RuntimeError(f"回零未到位 / Zero position not reached. 最大误差 / Maximum error: {state['last_error']:.3f} rad")
                except Exception as error:
                    errors.append(f"{label}: {error}")
                    print(f"\n{label} | 回零中止 / Return to zero aborted: {error}", flush=True)
                    active = [item for item in active if item is not state]
                    try:
                        brake_motors(robot)
                        state["stopped"] = True
                    except Exception as stop_error:
                        errors.append(f"{label}停止失败: {stop_error}")
            if active:
                next_deadline += .01
                delay = next_deadline - time.perf_counter()
                if delay > 0.:
                    time.sleep(delay)
                else:
                    next_deadline = time.perf_counter()
    except KeyboardInterrupt:
        interrupted = True
        print("\n回零中断，正在发送电机阻尼刹车。 / Return to zero interrupted. Sending motor damping brake.", flush=True)
    finally:
        if signals is not None:
            signals.stopping = True
        for state in states:
            if state.get("stopped"):
                continue
            try:
                brake_motors(state["robot"])
            except Exception as error:
                errors.append(f"{state['label']}停止失败: {error}")
                print(f"\n{state['label']} | 停止失败 / Stop failed: {error}", flush=True)
        if signals is not None:
            signals.homing = False
            signals.stopping = False
        if not errors:
            print("已发送电机阻尼刹车。 / Motor damping-brake command sent.", flush=True)
    return not errors and not interrupted


def return_home_on_exit(*, control_mode="posvel", kp=None, kd=None):
    """覆盖整个 main，包括启动定位中断、异常和正常结束的回零收尾。

    Wrap all of main so cleanup runs after startup interruption, exceptions, and normal completion.
    """
    def decorate(function):
        @wraps(function)
        def run(*args, **kwargs):
            arms = []
            arm_token = _active_arms.set(arms)
            signals = ShutdownSignals().install()
            signal_token = _active_signals.set(signals)
            try:
                return function(*args, **kwargs)
            except KeyboardInterrupt:
                print("\n程序被中断，进入回零收尾。 / Program interrupted. Starting the return-to-zero sequence.", flush=True)
            finally:
                try:
                    home_and_stop(arms, control_mode=control_mode, kp=kp, kd=kd, signals=signals)
                finally:
                    signals.restore()
                    _active_signals.reset(signal_token)
                    _active_arms.reset(arm_token)
        return run
    return decorate


#######################
# T701HT 机械臂控制类 / T701HT arm controller
#######################
class T701HT(htr.Robot):  # 继承自htr.Robot / Inherits from htr.Robot
    #######################
    # 初始化相关 / Initialization
    #######################
    def __init__(self, config_path=None):
        """
        初始化 T701HT 机械臂

        参数:
            config_path: 配置文件路径，如果为 None 则使用默认路径
        """
        # 确定配置文件路径 / Resolve the configuration path.
        if config_path is None:
            script_dir = os.path.dirname(os.path.abspath(__file__))
            config_path = os.path.normpath(
                os.path.join(script_dir, "..", "..", "T701-HT_robot_param", "T701-HT_left.yaml")
            )

        # 初始化成员变量 / Initialize instance attributes.
        self._init_member_variables()

        # 加载配置文件 / Load the configuration.
        self._load_config_file(config_path)

        # 保存配置文件目录 / Save the configuration directory.
        self.config_dir = os.path.dirname(os.path.abspath(config_path))

        # 加载基础配置参数（不依赖电机数量） / Load base parameters that are independent of motor count.
        self._load_joint_limits()
        self._load_gripper_limits()

        # 原生 SDK 先读取高层 robot.name，再通过 param_file 加载电机参数。 / The native SDK reads robot.name first, then loads motor settings through param_file.
        robot_name = self.config.get('robot', {}).get('name')
        if not isinstance(robot_name, str) or not robot_name.strip():
            raise ValueError("高层配置缺少有效的 robot.name。 / The high-level configuration lacks a valid robot.name.")
        motor_config = self.config.get('robot', {}).get('param_file')
        if not isinstance(motor_config, str) or not motor_config.strip():
            raise ValueError("高层配置缺少有效的 robot.param_file。 / The high-level configuration lacks a valid robot.param_file.")
        motor_config_path = os.path.abspath(os.path.join(self.config_dir, motor_config))
        if not os.path.isfile(motor_config_path):
            raise FileNotFoundError(f"电机配置文件不存在 / Motor configuration file not found: {motor_config_path}")

        # 初始化父类和电机 / Initialize the base class and motors.
        super().__init__(os.path.abspath(config_path))
        self.Motors = self.get_motors()
        self._init_motors()

        # 加载电机相关参数（依赖电机数量） / Load settings that depend on motor count.
        self._load_motor_parameters()
        self._load_moveit_parameters()

        # 加载 URDF 模型 / Load the URDF model.
        self._load_urdf_model()

    def _init_member_variables(self):
        """初始化成员变量

        Initialize instance attributes.
        """
        self.config = None
        self.model = None
        self.data = None
        self.joint_names = None
        self.joint_ids = []
        self.joint_limits = None
        self.gripper_limits = None
        self.end_effector_frame_id = None
        self.joint_signs = None
        self._active_q_indices = []
        self._active_v_indices = []

    def _load_config_file(self, config_path):
        """
        加载 YAML 配置文件

        参数:
            config_path: 配置文件路径
        """
        try:
            with open(config_path, 'r', encoding='utf-8') as f:
                self.config = yaml.safe_load(f)
                print(f"配置文件加载成功 / Configuration loaded: {config_path}")
        except Exception as e:
            print(f"配置文件加载失败 / Failed to load configuration: {e}")
            sys.exit(1)

    def _load_joint_limits(self):
        """从配置文件加载关节限位

        Load joint limits from the configuration file.
        """
        try:
            if 'robot' in self.config and 'joint_limits' in self.config['robot']:
                self.joint_limits = {
                    'lower': np.array(self.config['robot']['joint_limits']['lower']),
                    'upper': np.array(self.config['robot']['joint_limits']['upper'])
                }
                print(f"关节限位加载成功 / Joint limits loaded: lower={self.joint_limits['lower']}, upper={self.joint_limits['upper']}")
            else:
                print("警告：配置中缺少 joint_limits。 / Warning: joint_limits is missing from the configuration.")
        except Exception as e:
            print(f"关节限位加载失败 / Failed to load joint limits: {e}")

    def _load_gripper_limits(self):
        """从配置文件加载夹爪限位

        Load gripper limits from the configuration file.
        """
        try:
            if 'robot' in self.config and 'gripper_limits' in self.config['robot']:
                self.gripper_limits = {
                    'lower': self.config['robot']['gripper_limits']['lower'],
                    'upper': self.config['robot']['gripper_limits']['upper']
                }
                print(f"夹爪限位加载成功 / Gripper limits loaded: lower={self.gripper_limits['lower']}, upper={self.gripper_limits['upper']}")
            else:
                print("警告：配置中缺少 gripper_limits。 / Warning: gripper_limits is missing from the configuration.")
        except Exception as e:
            print(f"夹爪限位加载失败 / Failed to load gripper limits: {e}")

    def _init_motors(self):
        """初始化电机并打印电机信息

        Initialize the motors and print their details.
        """
        self.gripper_id = len(self.Motors)
        self.motor_count = len(self.Motors) - 1

        print("初始化机械臂 / Initializing the arm...")
        print(f"发现电机数 / Motors detected: {self.motor_count}")

        if self.motor_count == 0:
            print("未发现电机，请检查配置和连接。 / No motors found. Check configuration and connections.")
            return

        # 打印电机信息 / Print motor information.
        for i, motor in enumerate(self.Motors):
            print(f"电机 / Motor {i}: ID={motor.get_motor_id()}, "
                  f"Type={motor.get_motor_enum_type()}, "
                  f"Name={motor.get_motor_name()}")

    def _load_motor_parameters(self):
        """从配置文件加载电机相关参数（最大力矩、速度限幅、加速度限制）

        Load maximum motor torques, velocity limits, and acceleration limits from the configuration file.
        """
        # 加载最大力矩 / Load peak torque limits.
        if 'robot' not in self.config or 'max_torque' not in self.config['robot']:
            print("配置中缺少 robot.max_torque。 / Missing robot.max_torque in configuration.")
            sys.exit(1)

        self.max_torque = np.array(self.config['robot']['max_torque'])
        if len(self.max_torque) != self.motor_count:
            print(f"max_torque 长度与电机数量不匹配 / max_torque length does not match motor count: {len(self.max_torque)} != {self.motor_count}")
            sys.exit(1)
        print(f"最大力矩加载成功 / Maximum torque loaded: {self.max_torque.tolist()}")

        # 加载速度限幅 / Load velocity limits.
        if 'robot' not in self.config or 'velocity_limits' not in self.config['robot']:
            print("配置中缺少 robot.velocity_limits。 / Missing robot.velocity_limits in configuration.")
            sys.exit(1)

        self.velocity_limits = np.array(self.config['robot']['velocity_limits'])
        if len(self.velocity_limits) != self.motor_count:
            print(f"velocity_limits 长度与电机数量不匹配 / velocity_limits length does not match motor count: {len(self.velocity_limits)} != {self.motor_count}")
            sys.exit(1)
        print(f"速度限幅加载成功 / Velocity limits loaded: {self.velocity_limits.tolist()}")

        # 加载加速度限制 / Load acceleration limits.
        if 'robot' not in self.config or 'acceleration_limits' not in self.config['robot']:
            print("配置中缺少 robot.acceleration_limits。 / Missing robot.acceleration_limits in configuration.")
            sys.exit(1)

        self.acceleration_limits = np.array(self.config['robot']['acceleration_limits'])
        if len(self.acceleration_limits) != self.motor_count:
            print(f"acceleration_limits 长度与电机数量不匹配 / acceleration_limits length does not match motor count: {len(self.acceleration_limits)} != {self.motor_count}")
            sys.exit(1)
        print(f"加速度限制加载成功 / Acceleration limits loaded: {self.acceleration_limits.tolist()}")

    def _load_moveit_parameters(self):
        """从配置文件加载 MoveIt 笛卡尔控制器参数

        Load MoveIt Cartesian controller parameters from the configuration file.
        """
        if 'moveit_cartesian' not in self.config:
            print("配置中缺少 moveit_cartesian。 / Missing moveit_cartesian in configuration.")
            sys.exit(1)

        moveit_config = self.config['moveit_cartesian']

        # 加载 eef_step / Load eef_step.
        if 'eef_step' not in moveit_config:
            print("配置中缺少 moveit_cartesian.eef_step。 / Missing moveit_cartesian.eef_step in configuration.")
            sys.exit(1)
        self.eef_step = moveit_config['eef_step']

        # 加载 jump_threshold / Load jump_threshold.
        if 'jump_threshold' not in moveit_config:
            print("配置中缺少 moveit_cartesian.jump_threshold。 / Missing moveit_cartesian.jump_threshold in configuration.")
            sys.exit(1)
        self.jump_threshold = moveit_config['jump_threshold']

        # 加载 resample_dt / Load resample_dt.
        if 'resample_dt' not in moveit_config:
            print("配置中缺少 moveit_cartesian.resample_dt。 / Missing moveit_cartesian.resample_dt in configuration.")
            sys.exit(1)
        self.resample_dt = moveit_config['resample_dt']

        print(f"MoveIt 笛卡尔参数加载成功 / MoveIt Cartesian parameters loaded: eef_step={self.eef_step}m, "
              f"jump_threshold={self.jump_threshold}rad, resample_dt={self.resample_dt}s")

    def _load_urdf_model(self):
        """加载并严格校验 配置的双臂 URDF。

        Load and validate the configured dual-arm URDF.
        """
        try:
            urdf_relative_path = self.config['urdf']['file_path']
            config_dir = getattr(self, "config_dir", os.path.dirname(os.path.abspath(__file__)))
            urdf_path = os.path.normpath(os.path.join(config_dir, urdf_relative_path))
            if not os.path.isfile(urdf_path):
                raise FileNotFoundError(f"URDF 文件不存在 / URDF file not found: {urdf_path}")

            self.model = pin.buildModelFromUrdf(urdf_path)
            self.data = self.model.createData()
            self.joint_names = list(self.config['kinematics']['joint_names'])
            self.joint_signs = np.asarray(
                self.config['kinematics']['joint_signs'], dtype=float
            )
            if len(self.joint_names) != self.motor_count:
                raise ValueError(
                    f"YAML 与实体关节数不一致 / YAML and hardware joint counts differ: {len(self.joint_names)} != "
                    f"{self.motor_count}"
                )
            if self.joint_signs.shape != (self.motor_count,) or not np.all(
                np.isin(self.joint_signs, (-1.0, 1.0))
            ):
                raise ValueError("kinematics.joint_signs 必须包含七个 ±1。 / kinematics.joint_signs must contain seven ±1 values.")

            missing_joints = [
                name for name in self.joint_names
                if not self.model.existJointName(name)
            ]
            if missing_joints:
                raise ValueError(f"URDF 缺少配置中的关节 / Configured joints missing from URDF: {missing_joints}")
            self.joint_ids = [self.model.getJointId(name) for name in self.joint_names]
            self._active_q_indices = [
                self.model.joints[joint_id].idx_q for joint_id in self.joint_ids
            ]
            self._active_v_indices = [
                self.model.joints[joint_id].idx_v for joint_id in self.joint_ids
            ]

            raw_lower = np.asarray(self.joint_limits['lower'], dtype=float)
            raw_upper = np.asarray(self.joint_limits['upper'], dtype=float)
            model_a = self.joint_signs * raw_lower
            model_b = self.joint_signs * raw_upper
            configured_model_lower = np.minimum(model_a, model_b)
            configured_model_upper = np.maximum(model_a, model_b)
            urdf_lower = self.model.lowerPositionLimit[self._active_q_indices]
            urdf_upper = self.model.upperPositionLimit[self._active_q_indices]
            tolerance = 1e-4
            if np.any(configured_model_lower < urdf_lower - tolerance) or np.any(
                configured_model_upper > urdf_upper + tolerance
            ):
                raise ValueError(
                    "电机坐标限位经 joint_signs 转换后超出 URDF 限位 / Motor limits exceed URDF limits after applying joint_signs: "
                    f"configured=({configured_model_lower}, {configured_model_upper}), "
                    f"urdf=({urdf_lower}, {urdf_upper})"
                )

            end_effector_link = self.config['urdf']['end_effector_link']
            if not self.model.existFrame(end_effector_link, pin.BODY):
                raise ValueError(f"URDF 缺少 BODY 末端坐标系 / URDF BODY tool frame missing: {end_effector_link}")
            self.end_effector_frame_id = self.model.getFrameId(
                end_effector_link, pin.BODY
            )

            print(f"URDF 加载成功 / URDF loaded: {urdf_path}")
            print(f"模型关节数（不含基座） / Model joint count (excluding the base): {self.model.njoints - 1}")
            print(f"配置关节数 / Configured joint count: {len(self.joint_ids)}")
            print(f"模型坐标符号 / Model coordinate signs: {self.joint_signs.tolist()}")
            print(
                f"末端执行器frame: {end_effector_link} "
                f"(BODY ID: {self.end_effector_frame_id})"
            )
        except Exception as error:
            self.model = None
            self.data = None
            self.end_effector_frame_id = None
            raise RuntimeError(f"URDF 加载或配置校验失败 / URDF load or configuration validation failed: {error}") from error

    #######################
    # 状态获取方法 / State queries
    #######################
    def get_current_state(self):
        """获取当前关节状态

        Read the current joint state.
        """
        state = []
        for i in range(self.motor_count):
            motor_state = self.Motors[i].get_current_motor_state()
            state.append(motor_state)
        return state

    def get_current_pos(self):
        """获取当前关节角度，返回np.ndarray

        Return current joint angles as a NumPy array.
        """
        joint_angles = np.zeros(self.motor_count)
        for i in range(self.motor_count):
            state = self.Motors[i].get_current_motor_state()
            joint_angles[i] = state.position
        return joint_angles

    def get_current_vel(self):
        """获取当前关节速度，返回np.ndarray

        Return current joint velocities as a NumPy array.
        """
        joint_velocities = np.zeros(self.motor_count)
        for i in range(self.motor_count):
            state = self.Motors[i].get_current_motor_state()
            joint_velocities[i] = state.velocity
        return joint_velocities

    def get_current_torque(self):
        """获取当前关节力矩，返回np.ndarray

        Return current joint torques as a NumPy array.
        """
        joint_torques = np.zeros(self.motor_count)
        for i in range(self.motor_count):
            state = self.Motors[i].get_current_motor_state()
            joint_torques[i] = state.torque
        return joint_torques

    def get_current_state_gripper(self):
        """获取当前夹爪状态

        Read current gripper state.
        """
        return self.Motors[self.gripper_id-1].get_current_motor_state()
    
    def get_current_pos_gripper(self):
        """获取当前夹爪位置

        Read current gripper position.
        """
        state = self.Motors[self.gripper_id-1].get_current_motor_state()
        return state.position

    def get_current_vel_gripper(self):
        """获取当前夹爪速度

        Read current gripper velocity.
        """
        state = self.Motors[self.gripper_id-1].get_current_motor_state()
        return state.velocity
    
    def get_current_torque_gripper(self):
        """获取当前夹爪力矩

        Read current gripper torque.
        """
        state = self.Motors[self.gripper_id-1].get_current_motor_state()
        return state.torque

    #######################
    # 基础运动控制 / Basic motion control
    #######################
    def Joint_Pos_Vel(self, pos, vel, max_tqu=None, iswait=False, tolerance=0.1, timeout=15.0):
        """
        单关节位置速度最大力矩控制（每个关节独立设置）

        参数:
            pos: 目标位置列表/数组 [joint1, joint2, ..., jointN]
            vel: 目标速度列表/数组 [joint1, joint2, ..., jointN]
            max_tqu: 最大力矩列表/数组，如果为None则使用配置文件中的默认值
            iswait: 是否等待运动完成
            tolerance: 位置容差（弧度）
            timeout: 等待超时时间（秒）

        返回:
            bool: 控制是否成功执行

        说明:
            每个关节独立设置位置和速度，适用于各关节需要不同运动速度的场景
        """
        # 如果未提供max_tqu，使用配置文件中的默认值 / Use the configured torque limit if max_tqu is omitted.
        if max_tqu is None:
            max_tqu = self.max_torque
        else:
            max_tqu = np.asarray(max_tqu)

        # 检查关节数量（除了夹爪电机） / Check the arm joint count, excluding the gripper motor.
        if not (len(pos) == len(vel) == len(max_tqu) == self.motor_count):
            raise ValueError(f"关节参数长度 / Required joint parameter count: {self.motor_count}")
        # 转换为numpy数组 / Convert to a NumPy array.
        pos = np.asarray(pos)

        # 检查位置是否在限位范围内 / Check position limits.
        if self.joint_limits is not None:
            lower = self.joint_limits['lower']
            upper = self.joint_limits['upper']
            # 检查是否有位置超出限位 / Find positions outside the limits.
            out_of_range = np.logical_or(pos < lower, pos > upper)
            if np.any(out_of_range):
                print("\n" + "="*60)
                print("警告：目标位置超出关节限位。 / Warning: Target position exceeds joint limits.")
                print(f"目标位置 / Target position: {pos}")
                print(f"限位下限 / Lower limit: {lower}")
                print(f"限位上限 / Upper limit: {upper}")
                out_indices = np.where(out_of_range)[0]
                for idx in out_indices:
                    print(f"  关节 / Joint {idx+1}: {pos[idx]:.3f} 超出范围 / outside [{lower[idx]:.3f}, {upper[idx]:.3f}]")
                print("已拒绝指令以保护机械臂。 / Command rejected to protect the arm.")
                print("="*60 + "\n")
                return False

        # 控制关节（除了夹爪电机） / Control the arm joints, excluding the gripper motor.
        for i in range(self.motor_count):
            motor = self.Motors[i]
            motor.pos_vel_MAXtqe(pos[i], vel[i], max_tqu[i])
        self.motor_send_cmd()
        if iswait:
            return self.wait_for_position(pos, tolerance, timeout)
        return True
    
    def Joint_Vel(self, vel):
        """
        关节速度控制

        参数:
            vel: 目标速度列表/数组 [joint1, joint2, ..., jointN] (rad/s)

        返回:
            bool: 控制是否成功执行

        说明:
            直接控制关节速度，不进行位置限位检查
            适用于需要精确速度控制的场景
            速度将被限制在配置文件设定的范围内
        """
        # 参数检查 / Validate parameters.
        if len(vel) != self.motor_count:
            raise ValueError(f"目标速度长度 / Required target velocity count: {self.motor_count}")

        # 转换为numpy数组 / Convert to a NumPy array.
        vel = np.asarray(vel)

        # 速度限幅检查 / Check velocity limits.
        if self.velocity_limits is not None:
            # 检查是否有速度超出限幅 / Find velocities outside the limits.
            abs_vel = np.abs(vel)
            out_of_limit = abs_vel > self.velocity_limits
            if np.any(out_of_limit):
                print("\n" + "="*60)
                print("警告：目标速度超出限幅。 / Warning: Target velocity exceeds limits.")
                print(f"目标速度 / Target velocity: {vel}")
                print(f"速度限幅 / Velocity limits: ±{self.velocity_limits}")
                out_indices = np.where(out_of_limit)[0]
                for idx in out_indices:
                    print(f"  关节 / Joint {idx+1}: {vel[idx]:.3f} rad/s 超出限幅 / exceeds ±{self.velocity_limits[idx]:.3f} rad/s")
                print("速度将限制在安全范围内。 / Velocity will be clamped to safe limits.")
                print("="*60 + "\n")
                # 限幅处理 / Clamp to the limits.
                vel = np.clip(vel, -self.velocity_limits, self.velocity_limits)

        # 关节限位保护：到达限位时，朝限位方向的速度置0，反方向可正常运动 / At a joint limit, block velocity toward the limit and allow motion away from it.
        if self.joint_limits is not None:
            current_pos = self.get_current_pos()
            lower = np.asarray(self.joint_limits['lower'])
            upper = np.asarray(self.joint_limits['upper'])
            limit_margin = 0.02  # rad，提前触发保护的裕量 / Margin in radians for early limit protection.

            at_upper = current_pos >= (upper - limit_margin)
            at_lower = current_pos <= (lower + limit_margin)

            vel = np.where(at_upper & (vel > 0), 0.0, vel)
            vel = np.where(at_lower & (vel < 0), 0.0, vel)

        # 控制关节（除了夹爪电机） / Control the arm joints, excluding the gripper motor.
        for i in range(self.motor_count):
            motor = self.Motors[i]
            motor.velocity(vel[i])
        self.motor_send_cmd()
        return True

    def moveJ(self, pos, duration, max_tqu=None, iswait=False, tolerance=0.1, timeout=15.0):
        """
        关节空间运动控制（所有关节在指定时间内同步到达目标位置）

        参数:
            pos: 目标位置列表/数组 [joint1, joint2, ..., jointN] (rad)
            duration: 运动时间（秒），所有关节将在该时间内同时到达目标位置
            max_tqu: 最大力矩列表/数组，如果为 None 则使用配置文件中的默认值
            iswait: 是否等待运动完成
            tolerance: 位置容差（弧度）
            timeout: 等待超时时间（秒）

        返回:
            bool: 控制是否成功执行

        说明:
            该函数通过 abs(目标位置 - 当前位置) / duration 计算每个关节的速度幅值，
            确保所有关节在指定的时间内同时到达目标位置，适用于需要协调运动的场景。
            类似于工业机器人中的 moveJ 指令。
        """
        # 如果未提供max_tqu，使用配置文件中的默认值 / Use the configured torque limit if max_tqu is omitted.
        if max_tqu is None:
            max_tqu = self.max_torque
        else:
            max_tqu = np.asarray(max_tqu)

        # 参数检查 / Validate parameters.
        if len(pos) != self.motor_count:
            raise ValueError(f"目标位置长度 / Required target position count: {self.motor_count}")
        if len(max_tqu) != self.motor_count:
            raise ValueError(f"最大力矩长度 / Required maximum torque count: {self.motor_count}")
        if duration <= 0:
            raise ValueError(f"运动时间必须为正数 / Motion duration must be positive: {duration}")

        # 转换为numpy数组 / Convert to a NumPy array.
        pos = np.asarray(pos)

        # 检查位置是否在限位范围内 / Check position limits.
        if self.joint_limits is not None:
            lower = self.joint_limits['lower']
            upper = self.joint_limits['upper']
            out_of_range = np.logical_or(pos < lower, pos > upper)
            if np.any(out_of_range):
                print("\n" + "="*60)
                print("警告：目标位置超出关节限位。 / Warning: Target position exceeds joint limits.")
                print(f"目标位置 / Target position: {pos}")
                print(f"限位下限 / Lower limit: {lower}")
                print(f"限位上限 / Upper limit: {upper}")
                out_indices = np.where(out_of_range)[0]
                for idx in out_indices:
                    print(f"  关节 / Joint {idx+1}: {pos[idx]:.3f} 超出范围 / outside [{lower[idx]:.3f}, {upper[idx]:.3f}]")
                print("已拒绝指令以保护机械臂。 / Command rejected to protect the arm.")
                print("="*60 + "\n")
                return False

        # 获取当前位置 / Read the current position.
        current_pos = self.get_current_pos()

        # pos_vel_MAXtqe 的速度参数是正的速度幅值，运动方向由目标位置决定。 / pos_vel_MAXtqe takes a positive speed magnitude and derives direction from the target.
        # 使用有符号速度会让负方向目标反向运动。 / A signed speed would reverse motion toward a negative-direction target.
        vel = np.abs(pos - current_pos) / duration
        if self.velocity_limits is not None:
            vel = np.minimum(vel, self.velocity_limits)

        # 调用单关节位置速度控制 / Use position/velocity control for each joint.
        return self.Joint_Pos_Vel(pos, vel, max_tqu, iswait, tolerance, timeout)

    def pos_vel_tqe_kp_kd(self, pos, vel, tqe, kp, kd):
        """关节五参数MIT控制模式"""
        # 检查关节数量（除了夹爪电机） / Check the arm joint count, excluding the gripper motor.
        params = [pos, vel, tqe, kp, kd]
        if not all(len(p) == self.motor_count for p in params):
            raise ValueError(f"关节参数长度 / Required joint parameter count: {self.motor_count}")

        # 转换为numpy数组 / Convert to a NumPy array.
        pos = np.asarray(pos)

        # 检查位置是否在限位范围内 / Check position limits.
        if self.joint_limits is not None:
            lower = self.joint_limits['lower']
            upper = self.joint_limits['upper']
            # 检查是否有位置超出限位 / Find positions outside the limits.
            out_of_range = np.logical_or(pos < lower, pos > upper)
            if np.any(out_of_range):
                print("\n" + "="*60)
                print("警告：目标位置超出关节限位。 / Warning: Target position exceeds joint limits.")
                print(f"目标位置 / Target position: {pos}")
                print(f"限位下限 / Lower limit: {lower}")
                print(f"限位上限 / Upper limit: {upper}")
                out_indices = np.where(out_of_range)[0]
                for idx in out_indices:
                    print(f"  关节 / Joint {idx+1}: {pos[idx]:.3f} 超出范围 / outside [{lower[idx]:.3f}, {upper[idx]:.3f}]")
                print("已拒绝指令以保护机械臂。 / Command rejected to protect the arm.")
                print("="*60 + "\n")
                return False

        # 控制关节（除了夹爪电机） / Control the arm joints, excluding the gripper motor.
        for i in range(self.motor_count):
            motor = self.Motors[i]
            motor.pos_vel_tqe_kp_kd(pos[i], vel[i], tqe[i], kp[i], kd[i])
        self.motor_send_cmd()
        return True

    #######################
    # 夹爪控制 / Gripper control
    #######################
    def gripper_control(self, pos, vel, max_tqu=0.5):
        """夹爪控制（位置速度最大力矩模式）"""
        # 检查夹爪位置是否在限位范围内 / Check the gripper position against its limits.
        if self.gripper_limits is not None:
            lower = self.gripper_limits['lower']
            upper = self.gripper_limits['upper']
            # 检查位置是否超出限位 / Check for a position outside the limits.
            if pos < lower or pos > upper:
                print("\n" + "="*60)
                print("警告：夹爪目标位置超出限位。 / Warning: Gripper target exceeds position limits.")
                print(f"目标位置 / Target position: {pos}")
                print(f"限位下限 / Lower limit: {lower}")
                print(f"限位上限 / Upper limit: {upper}")
                print(f"夹爪位置 / Gripper position: {pos:.3f} 超出范围 / outside [{lower:.3f}, {upper:.3f}]")
                print("已拒绝指令以保护夹爪。 / Command rejected to protect the gripper.")
                print("="*60 + "\n")
                return False

        self.Motors[self.gripper_id-1].pos_vel_MAXtqe(pos, vel, max_tqu)
        self.motor_send_cmd()
        return True

    def gripper_control_MIT(self, pos, vel, tqe, kp, kd, send=True):
        """夹爪控制（5参数MIT模式）。

        ``send=False`` 时只缓存夹爪命令，供同周期机械臂命令统一发送。
        """
        # 检查夹爪位置是否在限位范围内 / Check the gripper position against its limits.
        if self.gripper_limits is not None:
            lower = self.gripper_limits['lower']
            upper = self.gripper_limits['upper']
            # 检查位置是否超出限位 / Check for a position outside the limits.
            if pos < lower or pos > upper:
                print("\n" + "="*60)
                print("警告：夹爪目标位置超出限位。 / Warning: Gripper target exceeds position limits.")
                print(f"目标位置 / Target position: {pos}")
                print(f"限位下限 / Lower limit: {lower}")
                print(f"限位上限 / Upper limit: {upper}")
                print(f"夹爪位置 / Gripper position: {pos:.3f} 超出范围 / outside [{lower:.3f}, {upper:.3f}]")
                print("已拒绝指令以保护夹爪。 / Command rejected to protect the gripper.")
                print("="*60 + "\n")
                return False

        self.Motors[self.gripper_id-1].pos_vel_tqe_kp_kd(pos, vel, tqe, kp, kd)
        if send:
            self.motor_send_cmd()
        return True
    
    def gripper_open(self, pos=1.6, vel=0.5, max_tqu=0.5):
        """打开夹爪"""
        self.gripper_control(pos, vel, max_tqu)

    def gripper_close(self, pos=0.0, vel=0.5, max_tqu=0.5):
        """关闭夹爪"""
        self.gripper_control(pos, vel, max_tqu)

    #######################
    # 位置检查辅助方法 / Position validation helpers
    #######################
    def check_position_reached(self, target_positions, tolerance=0.1):
        """检查前关节位置是否到达"""
        all_reached = True
        position_errors = []
        
        self.send_get_motor_state_cmd()
        self.motor_send_cmd()
        # 检查所有机械臂关节（不包含夹爪） / Check all arm joints, excluding the gripper.
        for i in range(self.motor_count):
            state = self.Motors[i].get_current_motor_state()
            error = abs(state.position - target_positions[i])
            position_errors.append(error)
            if error > tolerance:
                all_reached = False
        
        return all_reached, position_errors
    
    def wait_for_position(self, target_positions, tolerance=0.01, timeout=15.0):
        """等待位置到达；timeout=None 时持续等待，仍可中断。"""
        start_time = time.monotonic()
        while timeout is None or (time.monotonic() - start_time) < timeout:
            reached, _ = self.check_position_reached(target_positions, tolerance)
            if reached:
                return True
            time.sleep(0.02)
        return False

    #######################
    # 运动学方法 / Kinematics
    #######################
    def forward_kinematics(self, joint_angles=None):
        """使用pinocchio计算正运动学，返回末端位置和变换矩阵"""
        if self.model is None:
            print("模型未加载。 / Model not loaded.")
            return None

        # 如果未提供关节角度，获取当前角度 / Read the current angles if none are provided.
        if joint_angles is None:
            joint_angles = self.get_current_pos()
        
        # 创建关节配置向量 / Build the joint configuration vector.
        q = np.zeros(self.model.nq)
        for i, joint_name in enumerate(self.joint_names):
            if i < len(joint_angles):
                joint_id = self.model.getJointId(joint_name)
                idx = self.model.joints[joint_id].idx_q
                q[idx] = self.joint_signs[i] * joint_angles[i]
        
        # 计算正运动学 / Compute forward kinematics.
        pin.forwardKinematics(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)

        # 获取末端执行器 frame 的变换矩阵 / Read the transform of the end-effector frame.
        eef_transform = self.data.oMf[self.end_effector_frame_id]
        position = eef_transform.translation.copy()
        rotation = eef_transform.rotation.copy()
        
        # 构建4x4变换矩阵 / Build the 4×4 transform.
        T = np.eye(4)
        T[:3, :3] = rotation
        T[:3, 3] = position
        
        return {
            'position': position.tolist(),
            'rotation': rotation,
            'transform': T,
            'joint_angles': joint_angles
        }

    def get_jacobian(self, joint_angles=None):
        """
        获取末端执行器的雅可比矩阵（世界对齐坐标系）

        参数:
            joint_angles: 关节角度，为None时使用当前角度

        返回:
            J: 6×6 雅可比矩阵，列对应 joint_names 顺序
        """
        if self.model is None:
            print("模型未加载。 / Model not loaded.")
            return None

        if joint_angles is None:
            joint_angles = self.get_current_pos()

        q = np.zeros(self.model.nq)
        for i, joint_name in enumerate(self.joint_names):
            joint_id = self.model.getJointId(joint_name)
            idx = self.model.joints[joint_id].idx_q
            q[idx] = self.joint_signs[i] * joint_angles[i]

        pin.forwardKinematics(self.model, self.data, q)
        pin.updateFramePlacements(self.model, self.data)

        J_full = pin.computeFrameJacobian(
            self.model, self.data, q,
            self.end_effector_frame_id, pin.LOCAL_WORLD_ALIGNED
        )

        J = np.zeros((6, len(self.joint_names)))
        for i, joint_name in enumerate(self.joint_names):
            jid = self.model.getJointId(joint_name)
            idx = self.model.joints[jid].idx_v
            J[:, i] = self.joint_signs[i] * J_full[:, idx]

        return J

    def get_manipulability(self, joint_angles=None):
        """
        计算当前位形的可操作度 μ = sqrt(det(JJ^T))

        参数:
            joint_angles: 关节角度，为None时使用当前角度

        返回:
            float: 可操作度，值越小越接近奇异位形
        """
        J = self.get_jacobian(joint_angles)
        if J is None:
            return 0.0
        JJT = J @ J.T
        det = np.linalg.det(JJT)
        return np.sqrt(max(det, 0.0))

    @staticmethod
    def compute_damped_pseudoinverse(J, damping=0.01):
        """
        计算雅可比阻尼伪逆 J_damp = J^T (JJ^T + λ^2I)^(-1)

        参数:
            J: 雅可比矩阵
            damping: 阻尼系数 λ

        返回:
            J_damp: 阻尼伪逆矩阵
        """
        m = J.shape[0]
        JJT = J @ J.T
        try:
            J_damp = J.T @ np.linalg.inv(JJT + (damping ** 2) * np.eye(m))
        except np.linalg.LinAlgError:
            J_damp = J.T @ np.linalg.inv(JJT + (damping * 10) ** 2 * np.eye(m))
        return J_damp

    def inverse_kinematics(self, target_position, target_rotation=None, init_q=None,
                               max_iter=1000, eps=1e-3, damping=1e-2, adaptive_damping=True,
                               multi_init=True, num_attempts=8):
        """
        使用阻尼最小二乘法（Damped Least Squares）计算逆运动学

        参数:
            target_position: 目标位置 [x, y, z] (m)
            target_rotation: 目标旋转矩阵 3x3，如果为None则只考虑位置
            init_q: 初始关节角度，如果为None则使用当前角度（multi_init=False时有效）
            max_iter: 最大迭代次数
            eps: 收敛阈值（位置误差范数）
            damping: 阻尼系数 λ，用于避免雅可比矩阵奇异性
            adaptive_damping: 是否使用自适应阻尼系数
            multi_init: 是否使用多初始值尝试（提高求解成功率）
            num_attempts: 多初始值尝试次数（仅在multi_init=True时有效）

        返回:
            np.ndarray: 关节角度数组 [joint1, joint2, ..., jointN] (rad)
            None: 如果求解失败

        说明:
            阻尼最小二乘法使用公式: Δq = J^T(JJ^T + λ^2I)^(-1) * e
            相比标准伪逆方法，DLS在接近奇异位形时更加稳定和鲁棒
            自适应阻尼会根据误差大小动态调整阻尼系数

            当multi_init=True时，会尝试多个不同的初始关节配置：
            - 当前位置
            - 零位
            - 关节限位中点
            - 随机配置（在关节限位范围内）
            返回第一个成功求解的结果，或最佳结果
        """
        if self.model is None:
            print("模型未加载。 / Model not loaded.")
            return None

        # 如果启用多初始值尝试 / Check whether the multi-seed solve is enabled.
        if multi_init:
            return self._inverse_kinematics_dls_multi_init_impl(
                target_position, target_rotation, num_attempts,
                max_iter, eps, damping, adaptive_damping
            )

        # 单初始值求解 / Solve from one seed.
        return self._inverse_kinematics_dls_single_impl(
            target_position, target_rotation, init_q,
            max_iter, eps, damping, adaptive_damping
        )

    def _inverse_kinematics_dls_single_impl(self, target_position, target_rotation, init_q,
                                            max_iter, eps, damping, adaptive_damping):
        """
        阻尼最小二乘法逆运动学求解的单初始值实现（内部函数）
        """
        # 目标位姿 / Target pose
        if target_rotation is None:
            target_rotation = np.eye(3)

        target_rotation_matrix = np.array(target_rotation)
        oMdes = pin.SE3(target_rotation_matrix, np.array(target_position))

        # 初始关节角度 / Initial joint angles
        if init_q is None:
            init_q = self.get_current_pos()

        q = np.zeros(self.model.nq)
        for i, joint_name in enumerate(self.joint_names):
            if i < len(init_q):
                joint_id = self.model.getJointId(joint_name)
                idx = self.model.joints[joint_id].idx_q
                q[idx] = self.joint_signs[i] * init_q[i]

        # 获取末端执行器 frame ID / Read the end-effector frame ID.
        frame_id = self.end_effector_frame_id

        # 获取关节限位 / Read the joint limits.
        lower_limits = None
        upper_limits = None
        if self.joint_limits is not None:
            lower_limits = self.joint_limits['lower']
            upper_limits = self.joint_limits['upper']

        # 迭代求解 / Solve iteratively.
        dt = 1e-1
        lambda_base = damping  # 基础阻尼系数 / Base damping coefficient

        for i in range(max_iter):
            # 计算正运动学和误差 / Compute FK and the pose error.
            pin.forwardKinematics(self.model, self.data, q)
            pin.updateFramePlacements(self.model, self.data)
            iMd = self.data.oMf[frame_id].actInv(oMdes)
            err = pin.log(iMd).vector

            # 计算误差范数 / Compute the error norm.
            err_norm = np.linalg.norm(err)

            # 检查收敛 / Check convergence.
            if err_norm < eps:
                # 提取关节角度并返回 numpy array / Extract joint angles and return them as a NumPy array.
                result = []
                for joint_name in self.joint_names:
                    jid = self.model.getJointId(joint_name)
                    idx = self.model.joints[jid].idx_q
                    result.append(self.joint_signs[len(result)] * q[idx])
                return np.array(result)

            # 计算雅可比矩阵 / Compute the Jacobian.
            J = pin.computeFrameJacobian(self.model, self.data, q, frame_id, pin.LOCAL)
            J = -np.dot(pin.Jlog6(iMd.inverse()), J)

            # 自适应阻尼系数（根据误差大小调整） / Adapt damping to the error magnitude.
            if adaptive_damping:
                # 误差越大，阻尼系数越小，允许更大的步长 / Reduce damping at larger errors to allow larger steps.
                # 误差越小，阻尼系数越大，提高稳定性 / Increase damping at smaller errors for stability.
                lambda_adaptive = lambda_base * (1.0 + 1.0 / (err_norm + 0.1))
            else:
                lambda_adaptive = lambda_base

            # 阻尼最小二乘法求解 / Solve using damped least squares.
            # Δq = J^T(JJ^T + λ^2I)^(-1) * e
            JJT = J.dot(J.T)
            damping_matrix = lambda_adaptive**2 * np.eye(6)

            # 求解线性系统 (JJ^T + λ^2I) * α = e / Solve the linear system (JJ^T + λ^2I) * α = e.
            try:
                alpha = np.linalg.solve(JJT + damping_matrix, err)
            except np.linalg.LinAlgError:
                print(f"阻尼最小二乘求解失败，矩阵可能病态。 / Damped least-squares solve failed. Matrix may be ill-conditioned. 迭代 / Iteration: {i+1}")
                return None

            # 计算关节速度 v = J^T * α / Compute joint velocity v = J^T * α.
            v = -J.T.dot(alpha)

            # 限制速度大小，防止数值爆炸 / Bound the velocity to avoid numerical blow-up.
            v_norm = np.linalg.norm(v)
            max_velocity = 10.0
            if v_norm > max_velocity:
                v = v * (max_velocity / v_norm)

            # 更新关节角度 / Update the joint angles.
            q_new = pin.integrate(self.model, q, v * dt)

            # 检查新的关节角度是否在限位范围内 / Check the updated joint angles against limits.
            if lower_limits is not None and upper_limits is not None:
                q_check = []
                for joint_name in self.joint_names:
                    jid = self.model.getJointId(joint_name)
                    idx = self.model.joints[jid].idx_q
                    q_check.append(self.joint_signs[len(q_check)] * q_new[idx])
                q_check = np.array(q_check)

                # 检查是否超出限位 / Check for limit violations.
                out_of_range = np.logical_or(q_check < lower_limits, q_check > upper_limits)
                if np.any(out_of_range):
                    print("DLS 逆解迭代超出关节限位，目标位姿可能不可达。 / DLS IK iteration exceeded joint limits. The target pose may be unreachable.")
                    print(f"当前迭代 / Iteration: {i+1}/{max_iter}, 误差范数 / error norm: {err_norm:.6f}")
                    return None

            q = q_new

        print(f"DLS 逆解未收敛，请检查工作空间。 / DLS IK did not converge. Check the workspace. 最终误差 / Final error: {err_norm:.6f}")
        return None

    def _inverse_kinematics_dls_multi_init_impl(self, target_position, target_rotation,
                                                num_attempts, max_iter, eps, damping, adaptive_damping):
        """
        阻尼最小二乘法逆运动学求解的多初始值实现（内部函数）
        """
        # 准备多个初始值 / Prepare multiple seeds.
        init_configs = []

        # 1. 当前位置 / 1. Current position
        init_configs.append(self.get_current_pos())

        # 2. 零位 / 2. Zero position
        init_configs.append(np.zeros(self.motor_count))

        # 3. 中间位置（关节限位的中点） / 3. Midpoint between joint limits
        if self.joint_limits is not None:
            mid_config = (self.joint_limits['lower'] + self.joint_limits['upper']) / 2
            init_configs.append(mid_config)

        # 4. 随机配置（在关节限位范围内） / 4. Random configuration within joint limits
        if self.joint_limits is not None:
            lower = self.joint_limits['lower']
            upper = self.joint_limits['upper']

            for _ in range(num_attempts - 3):
                random_config = np.random.uniform(lower, upper)
                init_configs.append(random_config)
        else:
            # 如果没有限位信息，使用随机小角度 / Use small random angles if limits are unavailable.
            for _ in range(num_attempts - 3):
                random_config = np.random.uniform(-np.pi/4, np.pi/4, self.motor_count)
                init_configs.append(random_config)

        # 尝试每个初始值 / Try each seed.
        best_result = None
        best_error = float('inf')

        for i, init_q in enumerate(init_configs[:num_attempts]):
            result_q = self._inverse_kinematics_dls_single_impl(
                target_position=target_position,
                target_rotation=target_rotation,
                init_q=init_q,
                max_iter=max_iter,
                eps=eps,
                damping=damping,
                adaptive_damping=adaptive_damping
            )

            if result_q is not None:
                # 验证解的质量（计算实际末端位置与目标位置的误差） / Verify the solution using the end-effector position error.
                fk_result = self.forward_kinematics(result_q)
                if fk_result is not None:
                    actual_pos = np.array(fk_result['position'])
                    target_pos = np.array(target_position)
                    error = np.linalg.norm(actual_pos - target_pos)

                    if error < best_error:
                        best_error = error
                        best_result = result_q

                    # 如果误差足够小，直接返回 / Return once the error is small enough.
                    if error < eps:
                        print(f"多初始值求解成功 / Multi-seed IK succeeded. 尝试 / Attempt: {i+1}/{num_attempts}, 误差 / error: {error:.6f} m")
                        return result_q

        if best_result is not None:
            print(f"多初始值求解完成 / Multi-seed IK complete. 最佳误差 / Best error: {best_error:.6f} m")
            return best_result

        print(f"多初始值求解失败 / Multi-seed IK failed. 尝试次数 / Attempts: {num_attempts}")
        return None

    #######################
    # MoveIt 风格笛卡尔控制 / MoveIt-style Cartesian control
    #######################
    def compute_cartesian_path(self, waypoints, avoid_collisions=False):
        """
        计算笛卡尔路径

        参数:
            waypoints: 路径点列表 [{'position': [x,y,z], 'rotation': R}]
            avoid_collisions: 是否进行碰撞检测

        返回:
            joint_trajectory: 关节轨迹
            fraction: 完成比例 [0, 1]
        """
        if len(waypoints) < 2:
            print("至少需要两个路径点。 / At least two waypoints are required.")
            return None, 0.0

        joint_trajectory = []
        current_q = self.get_current_pos()

        # 对每对相邻路径点进行插值 / Interpolate each pair of adjacent waypoints.
        for i in range(len(waypoints) - 1):
            start_pose = waypoints[i]
            end_pose = waypoints[i + 1]

            # 计算这段路径的插值点 / Compute interpolated points for this segment.
            segment_traj, success = self._interpolate_segment(
                start_pose, end_pose, current_q
            )

            if not success:
                # 部分成功，返回已完成的部分 / Return the completed portion of a partial path.
                fraction = (i + len(segment_traj) / self._compute_segment_steps(start_pose, end_pose)) / (len(waypoints) - 1)
                return joint_trajectory, fraction

            # 添加到总轨迹 / Append to the full trajectory.
            joint_trajectory.extend(segment_traj)
            if len(segment_traj) > 0:
                current_q = segment_traj[-1]

        return joint_trajectory, 1.0

    def _interpolate_segment(self, start_pose, end_pose, init_q):
        """
        对单段路径进行插值（内部方法）

        参数:
            start_pose: 起始位姿字典 {'position': [x,y,z], 'rotation': R}
            end_pose: 终止位姿字典 {'position': [x,y,z], 'rotation': R}
            init_q: 初始关节角度，用于逆运动学求解

        返回:
            segment_trajectory: 关节轨迹列表
            success: 是否成功完成插值（bool）

        说明:
            该方法根据 eef_step 参数计算插值步数，对位置进行线性插值，
            对姿态进行 SLERP 球面插值，然后对每个插值点求解逆运动学。
            包含关节跳变检测（jump_threshold），确保轨迹平滑连续。
        """
        # 1. 计算需要的步数 / 1. Compute the step count.
        num_steps = self._compute_segment_steps(start_pose, end_pose)

        segment_trajectory = []
        current_q = init_q

        # 2. 对每个插值点进行处理 / 2. Process each interpolated point.
        for step in range(1, num_steps + 1):
            t = step / num_steps

            # 3. 位置线性插值 / 3. Interpolate position linearly.
            pos = (1 - t) * np.array(start_pose['position']) + t * np.array(end_pose['position'])

            # 4. 姿态 SLERP 插值 / 4. Interpolate orientation with SLERP.
            rot_start = R.from_matrix(start_pose['rotation'])
            rot_end = R.from_matrix(end_pose['rotation'])

            # 使用 scipy 的 slerp 方法 / Use SciPy's SLERP implementation.
            key_times = [0, 1]
            key_rots = R.from_quat([rot_start.as_quat(), rot_end.as_quat()])
            slerp = R.from_quat(key_rots.as_quat())

            # 简化的 SLERP：四元数线性插值 + 归一化 / Simplified SLERP: linearly interpolate quaternions and normalize.
            q_start = rot_start.as_quat()
            q_end = rot_end.as_quat()

            # 确保选择最短路径（点积为负则取反） / Negate the quaternion if the dot product is negative to take the shortest path.
            if np.dot(q_start, q_end) < 0:
                q_end = -q_end

            # 线性插值 / Linear interpolation
            q_interp = (1 - t) * q_start + t * q_end

            # 归一化 / Normalize.
            q_interp = q_interp / np.linalg.norm(q_interp)

            # 转回旋转矩阵 / Convert back to a rotation matrix.
            rot_interp = R.from_quat(q_interp)

            # 5. 逆运动学求解 / 5. Solve inverse kinematics.
            q_solution = self.inverse_kinematics(
                target_position=pos,
                target_rotation=rot_interp.as_matrix(),
                init_q=current_q,
                multi_init=False
            )

            if q_solution is None:
                # IK 失败 / IK failed.
                print(f"  IK 求解失败步骤 / IK failed at step {step}/{num_steps}")
                return segment_trajectory, False

            # 6. 关节跳变检测（MoveIt 的关键特性） / 6. Check for joint jumps, a key MoveIt feature.
            if len(segment_trajectory) > 0:
                if self._has_joint_jump(current_q, q_solution):
                    print(f"  检测到关节跳变 / Joint jump detected at step {step}/{num_steps}")
                    return segment_trajectory, False

            segment_trajectory.append(q_solution)
            current_q = q_solution

        return segment_trajectory, True

    def _compute_segment_steps(self, start_pose, end_pose):
        """
        计算段落需要的步数（基于 eef_step 和姿态变化）

        考虑位置距离和姿态变化，取较大值
        """
        # 计算笛卡尔位置距离 / Compute the Cartesian position distance.
        position_distance = np.linalg.norm(
            np.array(end_pose['position']) - np.array(start_pose['position'])
        )

        # 计算姿态变化（使用旋转角度） / Compute the orientation change as a rotation angle.
        from scipy.spatial.transform import Rotation as R
        rot_start = R.from_matrix(start_pose['rotation'])
        rot_end = R.from_matrix(end_pose['rotation'])

        # 计算相对旋转 / Compute relative rotation.
        rot_diff = rot_end * rot_start.inv()
        angle_diff = rot_diff.magnitude()  # 旋转角度（弧度） / Rotation angle in radians

        # 根据位置距离计算步数 / Compute the step count from position distance.
        steps_from_position = int(np.ceil(position_distance / self.eef_step))

        # 根据姿态变化计算步数（假设每步最大旋转 0.1 rad ≈ 5.7°） / Compute the step count from orientation change using at most 0.1 rad (about 5.7°) per step.
        max_rotation_per_step = 0.1  # rad
        steps_from_rotation = int(np.ceil(angle_diff / max_rotation_per_step))

        # 取较大值，至少为1 / Take the larger count, with a minimum of one.
        num_steps = max(1, steps_from_position, steps_from_rotation)

        return num_steps

    def _has_joint_jump(self, q1, q2):
        """
        检测关节跳变（MoveIt 的 jump_threshold）

        如果任何关节的变化超过阈值，认为发生了跳变
        """
        q1 = np.array(q1)
        q2 = np.array(q2)

        joint_deltas = np.abs(q2 - q1)

        # 检查是否有关节变化超过阈值 / Check for joint changes above the threshold.
        if np.any(joint_deltas > self.jump_threshold):
            max_jump_idx = np.argmax(joint_deltas)
            print(f"    关节 / Joint {max_jump_idx + 1} 跳变 / jump: {np.rad2deg(joint_deltas[max_jump_idx]):.2f}°")
            return True

        return False

    def compute_time_parameterization(self, joint_trajectory, duration=None):
        """
        轨迹时间参数化（MoveIt 的 IterativeParabolicTimeParameterization）

        自动计算每个路径点的时间戳，确保满足速度/加速度限制
        """
        if len(joint_trajectory) < 2:
            return [0.0]

        timestamps = [0.0]

        if duration is not None:
            # 用户指定总时间，均匀分配 / Distribute the specified duration uniformly.
            dt = duration / (len(joint_trajectory) - 1)
            for i in range(1, len(joint_trajectory)):
                timestamps.append(timestamps[-1] + dt)
        else:
            # 自动计算时间（基于速度/加速度限制） / Compute timing from velocity and acceleration limits.
            for i in range(1, len(joint_trajectory)):
                q_prev = np.array(joint_trajectory[i - 1])
                q_curr = np.array(joint_trajectory[i])

                # 计算关节位移 / Compute joint displacement.
                delta_q = q_curr - q_prev

                # 计算所需时间（考虑速度限制） / Compute the time required by velocity limits.
                dt_vel = np.max(np.abs(delta_q) / self.velocity_limits)

                # 考虑加速度限制（简化版） / Account for acceleration limits using a simplified estimate.
                dt_acc = np.sqrt(2 * np.max(np.abs(delta_q)) / np.max(self.acceleration_limits))

                # 取较大值 / Take the larger value.
                dt = max(dt_vel, dt_acc, 0.01)  # 最小 10ms / Minimum duration of 10 ms

                timestamps.append(timestamps[-1] + dt)

        return timestamps

    def smooth_trajectory_spline(self, joint_trajectory, timestamps):
        """
        使用三次样条插值平滑轨迹（提高丝滑度）

        这会生成连续的速度和加速度
        """
        if len(joint_trajectory) < 2:
            return joint_trajectory, [0.0], [np.zeros(self.motor_count)]

        # 转换为 numpy 数组 / Convert to a NumPy array.
        q_array = np.array(joint_trajectory)
        t_array = np.array(timestamps)

        # 为每个关节创建三次样条 / Build a cubic spline for each joint.
        splines = []
        for joint_idx in range(q_array.shape[1]):
            spline = CubicSpline(t_array, q_array[:, joint_idx], bc_type='clamped')
            splines.append(spline)

        # 重新采样（更密集的点 - 关键！） / Resample to obtain more closely spaced points.
        dt_resample = self.resample_dt  # 使用可配置的重采样频率 / Use the configured resampling rate.
        t_new = np.arange(t_array[0], t_array[-1], dt_resample)

        # 确保包含最后一个点 / Include the final point.
        if t_new[-1] < t_array[-1]:
            t_new = np.append(t_new, t_array[-1])

        q_smooth = []
        v_smooth = []

        for t in t_new:
            q_t = [spline(t) for spline in splines]
            v_t = [spline(t, 1) for spline in splines]  # 一阶导数 = 速度 / The first derivative is velocity.

            q_smooth.append(q_t)
            v_smooth.append(v_t)

        return q_smooth, t_new.tolist(), v_smooth

    def moveL(self, target_position, target_rotation=None, duration=None,
              use_spline=True, max_tqu=None):
        """
        笛卡尔空间直线运动（参考 MoveIt 的实现思路）

        参数:
            target_position: 目标位置 [x, y, z] (m)
            target_rotation: 目标姿态（3x3 旋转矩阵），如果为 None 则保持当前姿态
            duration: 运动时间（秒），如果为 None 则根据速度/加速度限制自动计算
            use_spline: 是否使用三次样条插值平滑轨迹（默认 True）
            max_tqu: 最大力矩限制数组，如果为 None 则使用配置文件中的默认值

        返回:
            bool: 运动是否成功执行

        说明:
            该方法实现了类似 MoveIt 的笛卡尔路径规划和执行流程：
            1. 使用 compute_cartesian_path 计算笛卡尔路径（基于 eef_step 插值）
            2. 使用 compute_time_parameterization 进行时间参数化
            3. 可选使用 smooth_trajectory_spline 进行样条平滑
            4. 使用 Joint_Pos_Vel 模式执行轨迹

            特点:
            - 末端执行器沿直线运动
            - 姿态使用 SLERP 球面插值
            - 包含关节跳变检测（jump_threshold）
            - 满足速度和加速度限制
            - 轨迹平滑连续

        示例:
            # 移动到目标位置，保持当前姿态
            robot.moveL([0.3, 0.0, 0.4])

            # 移动到目标位置和姿态，指定运动时间
            robot.moveL([0.3, 0.0, 0.4], target_rotation=R, duration=3.0)
        """
        print("="*60)
        print("开始 MoveIt 风格 moveL / Starting MoveIt-style moveL")
        print("="*60)

        # 1. 获取当前位姿 / 1. Read the current pose.
        current_fk = self.forward_kinematics()
        if current_fk is None:
            print("无法获取当前位姿。 / Could not read the current pose.")
            return False

        start_pose = {
            'position': current_fk['position'],
            'rotation': current_fk['rotation']
        }

        if target_rotation is None:
            target_rotation = start_pose['rotation']

        end_pose = {
            'position': target_position,
            'rotation': target_rotation
        }

        # 2. 计算笛卡尔路径（MoveIt 的 computeCartesianPath） / 2. Compute the Cartesian path (MoveIt computeCartesianPath).
        print(f"\n步骤 1：计算笛卡尔路径 / Step 1: Compute the Cartesian path (eef_step={self.eef_step*1000:.1f} mm)")
        waypoints = [start_pose, end_pose]
        joint_trajectory, fraction = self.compute_cartesian_path(waypoints)

        if joint_trajectory is None or len(joint_trajectory) == 0:
            print("路径规划失败。 / Path planning failed.")
            return False

        print(f"  ✓ 路径规划完成 / Path planned. 关节配置数 / Joint configurations: {len(joint_trajectory)}")
        print(f"  ✓ 完成比例 / Completed fraction: {fraction*100:.1f}%")

        if fraction < 0.99:
            print(f"  ⚠ 警告：路径未完整规划 / Warning: Partial path. 完成比例 / Completed fraction: {fraction*100:.1f}%")

        # 3. 时间参数化（MoveIt 的 IterativeParabolicTimeParameterization） / 3. Parameterize timing (MoveIt IterativeParabolicTimeParameterization).
        print(f"\n步骤 2：轨迹时间参数化 / Step 2: Parameterize trajectory timing")
        timestamps = self.compute_time_parameterization(joint_trajectory, duration)
        total_time = timestamps[-1]
        print(f"  ✓ 总时间 / Total duration: {total_time:.2f} s")
        if total_time > 0:
            print(f"  ✓ 平均频率 / Average rate: {len(joint_trajectory)/total_time:.1f} Hz")
        else:
            print(f"  ⚠ 警告：轨迹时间为零，可能仅改变了末端朝向。 / Warning: Zero trajectory duration. Only the tool orientation may have changed.")

        # 4. 样条平滑（可选，进一步提升丝滑度） / 4. Optionally smooth motion using splines.
        if use_spline:
            print(f"\n步骤 3：三次样条平滑 / Step 3: Smooth with cubic splines")
            joint_trajectory, timestamps, velocities = self.smooth_trajectory_spline(
                joint_trajectory, timestamps
            )
            print(f"  ✓ 重采样后点数 / Resampled points: {len(joint_trajectory)}")
        else:
            # 计算速度（差分法） / Compute velocity by finite differences.
            velocities = []
            for i in range(len(joint_trajectory) - 1):
                dt = timestamps[i+1] - timestamps[i]
                vel = (np.array(joint_trajectory[i+1]) - np.array(joint_trajectory[i])) / dt
                velocities.append(vel)
            velocities.append(velocities[-1] if velocities else np.zeros(self.motor_count))

        # 5. 执行轨迹 / 5. Execute the trajectory.
        print(f"\n步骤 4：执行轨迹 / Step 4: Execute the trajectory")
        success = self._execute_trajectory(
            joint_trajectory, timestamps, velocities, max_tqu
        )

        if success:
            print("\n✓ moveL 执行成功 / moveL complete")
        else:
            print("\n✗ moveL 执行失败 / moveL failed")

        return success

    def _execute_trajectory(self, joint_trajectory, timestamps, velocities, max_tqu=None):
        """
        执行轨迹（使用 MIT 模式 + 重力补偿）
        """
        # 获取最大力矩限制 / Read maximum torque limits.
        if max_tqu is None:
            max_tqu = self.max_torque

        kp = [20.0, 30.0, 15.0, 15.0, 10.0, 8.0, 5.0]
        kd = [1.0, 1.3, 0.6, 0.6, 0.6, 0.6, 0.2]

        start_time = time.perf_counter()

        for i in range(len(joint_trajectory)):
            loop_start = time.perf_counter()

            # 计算当前应该执行的时间点 / Compute when the current point should execute.
            target_time = timestamps[i]

            # 等待到正确的时间点 / Wait until the scheduled time.
            while (time.perf_counter() - start_time) < target_time:
                time.sleep(0.0001)

            # # 使用 Joint_Pos_Vel 模式发送控制指令 / Send the command using Joint_Pos_Vel mode.
            # success = self.Joint_Pos_Vel(
            #     pos=joint_trajectory[i],
            #     vel=velocities[i],
            #     max_tqu=max_tqu,
            #     iswait=False
            # )

            # 使用 MIT 模式发送控制指令 / Send the command in MIT mode.
            tqe = np.asarray(self.get_Gravity(joint_trajectory[i]))
            tqe = np.clip(tqe, -np.asarray(max_tqu), np.asarray(max_tqu))
            success = self.pos_vel_tqe_kp_kd(
                pos=joint_trajectory[i],
                vel=velocities[i],
                tqe=tqe,
                kp=kp,
                kd=kd
            )

            if not success:
                print(f"  ✗ 控制失败点 / Control failed at point {i+1}/{len(joint_trajectory)}")
                return False

            # 监控时序 / Monitor timing.
            actual_time = time.perf_counter() - start_time
            time_error = actual_time - target_time
            if time_error > 0.005:  # 超过 5ms / Delay exceeds 5 ms.
                print(f"  ⚠ 时序延迟 / Timing delay: {time_error*1000:.1f} ms")

        total_time = time.perf_counter() - start_time
        print(f"  ✓ 实际执行时间 / Actual execution time: {total_time:.3f} s")

        return True
    
    #######################
    # 动力学方法 / Dynamics
    #######################
    def _expand_model_q(self, q):
        """把七维电机坐标扩展为十四维 双臂模型坐标。"""
        values = np.asarray(q, dtype=float).reshape(-1)
        if values.size == len(self._active_q_indices):
            full = np.zeros(self.model.nq, dtype=float)
            full[self._active_q_indices] = self.joint_signs * values
            return full, True
        if values.size == self.model.nq:
            return values.copy(), False
        raise ValueError(
            f"关节角长度错误 / Invalid joint-position length: 期望 / expected {len(self._active_q_indices)} "
            f"或 / or {self.model.nq}, 实际 / got {values.size}"
        )

    def _expand_model_v(self, values, label):
        """把七维电机速度/加速度扩展为十四维模型向量。"""
        values = np.asarray(values, dtype=float).reshape(-1)
        if values.size == len(self._active_v_indices):
            full = np.zeros(self.model.nv, dtype=float)
            full[self._active_v_indices] = self.joint_signs * values
            return full, True
        if values.size == self.model.nv:
            return values.copy(), False
        raise ValueError(
            f"{label} | 长度错误 / Invalid length: 期望 / expected {len(self._active_v_indices)} "
            f"或 / or {self.model.nv}, 实际 / got {values.size}"
        )

    def _extract_motor_vector(self, values):
        values = np.asarray(values, dtype=float)
        return self.joint_signs * values[self._active_v_indices]

    def _extract_motor_matrix(self, matrix):
        submatrix = np.asarray(matrix, dtype=float)[
            np.ix_(self._active_v_indices, self._active_v_indices)
        ]
        return self.joint_signs[:, None] * submatrix * self.joint_signs[None, :]

    def get_Gravity(self, q=None):
        """获取电机坐标下的重力补偿力矩 G(q)。"""
        if q is None:
            q = self.get_current_pos()
        if self.model is None:
            raise RuntimeError("URDF 模型未加载，无法计算重力补偿。 / Cannot compute gravity compensation without the URDF model.")
        q_full, active_input = self._expand_model_q(q)
        original_gravity = self.model.gravity.copy()
        self.model.gravity.linear = np.array([0.0, 0.0, -9.81])
        gravity = pin.computeGeneralizedGravity(self.model, self.data, q_full)
        self.model.gravity.linear = original_gravity.linear
        return self._extract_motor_vector(gravity) if active_input else gravity

    def get_Coriolis(self, q=None, v=None):
        """获取电机坐标下的科氏力矩阵 C(q,v)。"""
        if q is None:
            q = self.get_current_pos()
        if v is None:
            v = self.get_current_vel()
        q_full, q_active = self._expand_model_q(q)
        v_full, v_active = self._expand_model_v(v, "关节速度")
        if q_active != v_active:
            raise ValueError("q 与 v 必须同为单臂或完整模型向量。 / q and v must both use single-arm vectors or both use full-model vectors.")
        matrix = pin.computeCoriolisMatrix(self.model, self.data, q_full, v_full)
        return self._extract_motor_matrix(matrix) if q_active else matrix

    def get_Coriolis_vector(self, q=None, v=None):
        """获取电机坐标下的科氏力向量 C(q,v)v。"""
        if v is None:
            v = self.get_current_vel()
        matrix = self.get_Coriolis(q, v)
        return matrix.dot(np.asarray(v, dtype=float).reshape(-1))

    def get_Mass_Matrix(self, q=None):
        """获取电机坐标下的质量矩阵。"""
        if q is None:
            q = self.get_current_pos()
        q_full, active_input = self._expand_model_q(q)
        matrix = pin.crba(self.model, self.data, q_full)
        return self._extract_motor_matrix(matrix) if active_input else matrix

    def get_Inertia_Terms(self, q=None, a=None):
        """获取电机坐标下的惯性力矩 M(q)a。"""
        if q is None:
            q = self.get_current_pos()
        if a is None:
            a = np.zeros(self.motor_count)
        q_full, q_active = self._expand_model_q(q)
        a_full, a_active = self._expand_model_v(a, "关节加速度")
        if q_active != a_active:
            raise ValueError("q 与 a 必须同为单臂或完整模型向量。 / q and a must both use single-arm vectors or both use full-model vectors.")
        torque = pin.crba(self.model, self.data, q_full).dot(a_full)
        return self._extract_motor_vector(torque) if q_active else torque

    def get_Dynamics(self, q=None, v=None, a=None):
        """获取电机坐标下的完整动力学力矩。"""
        if q is None:
            q = self.get_current_pos()
        if v is None:
            v = self.get_current_vel()
        if a is None:
            a = np.zeros_like(np.asarray(v, dtype=float))
        q_full, q_active = self._expand_model_q(q)
        v_full, v_active = self._expand_model_v(v, "关节速度")
        a_full, a_active = self._expand_model_v(a, "关节加速度")
        if not (q_active == v_active == a_active):
            raise ValueError("q、v、a 必须同为单臂或完整模型向量。 / q, v, and a must all use single-arm vectors or all use full-model vectors.")
        torque = pin.rnea(self.model, self.data, q_full, v_full, a_full)
        return self._extract_motor_vector(torque) if q_active else torque

    def get_friction_compensation(self, vel=None, Fc=None, Fv=None, vel_threshold=0.01):
        """
        计算摩擦力补偿力矩（库伦摩擦 + 粘性摩擦模型），返回np.ndarray
        参数:
            vel: 关节速度数组 [6,] (rad/s)，如果为None则使用当前速度
            Fc: 库伦摩擦系数数组 [6,] (Nm) - 恒定摩擦力
            Fv: 粘性摩擦系数数组 [6,] (Nm·s/rad) - 速度相关摩擦系数
            vel_threshold: 速度阈值 (rad/s)，低于此值使用特殊处理避免抖动
        返回:
            tau_friction: 摩擦力补偿力矩数组 np.ndarray [6,] (Nm)
        摩擦模型:
            τ_friction = Fc * sign(vel) + Fv * vel
            当 |vel| < vel_threshold 时，只使用粘性摩擦项避免符号跳变
        """
        # 获取速度 / Read velocity.
        if vel is None:
            vel = self.get_current_vel()
        else:
            vel = np.asarray(vel)

        # 确保摩擦系数为numpy数组 / Convert friction coefficients to NumPy arrays.
        Fc = np.asarray(Fc)
        Fv = np.asarray(Fv)

        # 向量化计算摩擦力补偿 / Compute friction compensation using vector operations.
        # 计算完整的摩擦模型（库伦 + 粘性） / Compute the full Coulomb and viscous friction model.
        full_friction = Fc * np.sign(vel) + Fv * vel

        # 低速区只使用粘性摩擦 / Use only viscous friction at low speeds.
        low_speed_friction = Fv * vel

        # 使用条件选择：|vel| < threshold 时用低速模型，否则用完整模型 / Select the low-speed model when |vel| < threshold, otherwise use the full model.
        tau_friction = np.where(np.abs(vel) < vel_threshold, low_speed_friction, full_friction)

        return tau_friction

    #######################
    # 轨迹规划辅助方法 / Trajectory planning helpers
    #######################
    @staticmethod
    def septic_interpolation(start_pos, end_pos, duration, current_time):
        """七次多项式插值轨迹生成（速度、加速度、加加速度连续），返回np.ndarray"""
        # 转换为numpy数组 / Convert to a NumPy array.
        start_pos = np.asarray(start_pos)
        end_pos = np.asarray(end_pos)

        if current_time <= 0:
            return start_pos, np.zeros_like(start_pos), np.zeros_like(start_pos)
        if current_time >= duration:
            return end_pos, np.zeros_like(end_pos), np.zeros_like(end_pos)

        # 归一化时间 / Normalize time.
        t = current_time / duration
        t2 = t * t
        t3 = t2 * t
        t4 = t3 * t
        t5 = t4 * t
        t6 = t5 * t
        t7 = t6 * t

        # 七次多项式系数 (位置) / Seventh-order polynomial coefficients for position
        a0 = 1 - 35*t4 + 84*t5 - 70*t6 + 20*t7
        a1 = 35*t4 - 84*t5 + 70*t6 - 20*t7

        # 一阶导数系数 (速度) / First-derivative coefficients for velocity
        da0 = -140*t3 + 420*t4 - 420*t5 + 140*t6
        da1 = 140*t3 - 420*t4 + 420*t5 - 140*t6

        # 二阶导数系数 (加速度) / Second-derivative coefficients for acceleration
        dda0 = -420*t2 + 1680*t3 - 2100*t4 + 840*t5
        dda1 = 420*t2 - 1680*t3 + 2100*t4 - 840*t5

        # 向量化计算位置、速度、加速度 / Compute position, velocity, and acceleration with vector operations.
        pos = a0 * start_pos + a1 * end_pos
        vel = (da0 * start_pos + da1 * end_pos) / duration
        acc = (dda0 * start_pos + dda1 * end_pos) / (duration * duration)

        return pos, vel, acc
    
    @staticmethod
    def septic_interpolation_with_velocity(start_pos, end_pos, start_vel, end_vel, duration, current_time):
        """
        七次多项式插值轨迹生成（指定起始和终止速度），返回np.ndarray
        可以实现非零速度的平滑过渡
        """
        # 转换为numpy数组 / Convert to a NumPy array.
        start_pos = np.asarray(start_pos)
        end_pos = np.asarray(end_pos)
        start_vel = np.asarray(start_vel)
        end_vel = np.asarray(end_vel)

        if current_time <= 0:
            return start_pos, start_vel, np.zeros_like(start_pos)
        if current_time >= duration:
            return end_pos, end_vel, np.zeros_like(end_pos)

        # 归一化时间 / Normalize time.
        t = current_time / duration
        t2 = t * t
        t3 = t2 * t
        t4 = t3 * t
        t5 = t4 * t
        t6 = t5 * t
        t7 = t6 * t

        # 七次多项式系数（考虑速度边界条件） / Seventh-order polynomial coefficients with velocity boundary conditions
        # p(t) = a0 + a1*t + a2*t^2 + a3*t^3 + a4*t^4 + a5*t^5 + a6*t^6 + a7*t^7
        # 边界条件：p(0)=p0, p(1)=p1, v(0)=v0, v(1)=v1, a(0)=0, a(1)=0, j(0)=0, j(1)=0 / Endpoint constraints

        p0 = start_pos
        p1 = end_pos
        v0 = start_vel * duration  # 转换为归一化速度 / Convert to normalized velocity.
        v1 = end_vel * duration

        # 向量化系数计算（满足8个边界条件） / Compute the coefficients with vector operations for the eight endpoint constraints.
        a0 = p0
        a1 = v0
        a2 = np.zeros_like(p0)  # 起始加速度为0 / Initial acceleration is zero.
        a3 = np.zeros_like(p0)  # 起始加加速度为0 / Initial jerk is zero.

        # 通过矩阵求解得到的系数 / Coefficients from the matrix solution
        a4 = 35*(p1 - p0) - 20*v0 - 15*v1
        a5 = -84*(p1 - p0) + 45*v0 + 39*v1
        a6 = 70*(p1 - p0) - 36*v0 - 34*v1
        a7 = -20*(p1 - p0) + 10*v0 + 10*v1

        # 向量化计算位置 / Compute position using vector operations.
        pos = a0 + a1*t + a2*t2 + a3*t3 + a4*t4 + a5*t5 + a6*t6 + a7*t7

        # 向量化计算速度（一阶导数） / Compute velocity (first derivative) using vector operations.
        vel = (a1 + 2*a2*t + 3*a3*t2 + 4*a4*t3 + 5*a5*t4 + 6*a6*t5 + 7*a7*t6) / duration

        # 向量化计算加速度（二阶导数） / Compute acceleration (second derivative) using vector operations.
        acc = (2*a2 + 6*a3*t + 12*a4*t2 + 20*a5*t3 + 30*a6*t4 + 42*a7*t5) / (duration * duration)

        return pos, vel, acc

    @staticmethod
    def rotation_matrix_from_euler(roll, pitch, yaw):
        """
        从欧拉角（RPY）创建旋转矩阵

        参数:
            roll: 绕 X 轴旋转角度（弧度）
            pitch: 绕 Y 轴旋转角度（弧度）
            yaw: 绕 Z 轴旋转角度（弧度）

        返回:
            3x3 旋转矩阵
        """
        rot = R.from_euler('xyz', [roll, pitch, yaw])
        return rot.as_matrix()


if __name__ == "__main__":
    robot = T701HT()
