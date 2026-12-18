"""从 T701-HT 的左右臂配置中提取一个电机，生成 SDK 6.x 所需的临时配置。"""

import argparse
from contextlib import contextmanager
from pathlib import Path
import math
import signal
import tempfile
import time

import hightorque_robot as htr
from scipy.interpolate import BPoly, PPoly

import yaml


@contextmanager
def selected_motor_config():
    parser = argparse.ArgumentParser(description="T701-HT 单电机 MIT 正弦运动示例")
    parser.add_argument("--arm", choices=("left", "right"), required=True, help="选择电机和回零参数")
    parser.add_argument("--can-port", type=int, choices=range(1, 8), required=True)
    parser.add_argument("--motor-id", type=int, choices=range(1, 9), required=True)
    args = parser.parse_args()

    root = Path(__file__).resolve().parents[2] / "T701-HT_robot_param"
    arm_file = root / f"T701-HT_{args.arm}.yaml"
    arm = yaml.safe_load(arm_file.read_text(encoding="utf-8"))["robot"]
    motor_file = root / arm["param_file"]
    config = yaml.safe_load(motor_file.read_text(encoding="utf-8"))
    robot = config["robot"]
    matches = [
        (port_key, port, motor_key, motor)
        for port_key, port in robot["canport"].items()
        for motor_key, motor in port["motor"].items()
        if motor["id"] == args.motor_id
    ]
    if len(matches) != 1:
        parser.error(f"{args.arm} 配置中未找到唯一匹配的 电机 ID {args.motor_id}")
    port_key, port, motor_key, motor = matches[0]
    port["canport_id"] = args.can_port
    port["motor"] = {motor_key: motor}
    port["motor_num"] = 1
    robot["canport"] = {port_key: port}
    robot["canport_num"] = 1

    with tempfile.TemporaryDirectory(prefix="t701_ht_single_motor_") as directory:
        motors = Path(directory) / "motors.yaml"
        motors.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
        path = Path(directory) / "robot.yaml"
        path.write_text(yaml.safe_dump({"param_file": str(motors)}), encoding="utf-8")
        yield path, args, arm


def _home_curve(position, velocity, lower, upper, vmax, amax):
    """沿用原示例的五次回零曲线，从实测位置、速度接续。"""
    if not lower <= 0 <= upper or not lower - .05 <= position <= upper + .05:
        raise ValueError("回零起点或零位超出配置限位")
    q = min(max(position, lower), upper)
    speed = max(abs(velocity), min(.35, vmax))
    base = max(3., 1.875 * abs(q) / .35)
    factors = [*(.8**i for i in range(10)), *(1.25**i for i in range(14))]
    for duration in sorted({max(3., base * factor) for factor in factors}):
        curve = PPoly.from_bernstein_basis(BPoly.from_derivatives(
            [0., duration], [[q, velocity, 0.], [0., 0., 0.]]))
        for order, (lo, hi) in enumerate([(lower, upper), (-speed, speed), (-amax, amax)]):
            poly = curve.derivative(order)
            roots = poly.derivative().roots(extrapolate=False)
            values = poly([0., duration, *(r for r in roots if math.isfinite(r))])
            if values.min() < lo - 1e-9 or values.max() > hi + 1e-9:
                break
        else:
            return curve
    raise RuntimeError("无法在电机限位内平滑回零")


def _return_home(robot, motor, arm):
    i = motor.get_id() - 1
    if i < 7:
        limits = arm["joint_limits"]
        lo, hi = limits["lower"][i], limits["upper"][i]
        vmax, amax = arm["velocity_limits"][i], arm["acceleration_limits"][i]
        torque = arm["max_torque"][i]
    else:
        lo, hi = arm["gripper_limits"]["lower"], arm["gripper_limits"]["upper"]
        vmax, amax, torque = .5, 1., .5

    state = motor.get_motor_state()
    if state is None:
        raise RuntimeError("无电机反馈")
    count = state.num
    robot.request_motor_state()
    time.sleep(.03)
    start = updated = time.monotonic()
    curve = None
    while True:
        state = motor.get_motor_state()
        now = time.monotonic()
        if state is None or state.fault or state.position == 999 or not (
            math.isfinite(state.position) and math.isfinite(state.velocity)
        ):
            raise RuntimeError("电机故障或反馈无效")
        if state.num != count:
            count, updated = state.num, now
        elif now - updated > .5:
            raise RuntimeError("电机反馈过期")
        elif curve is None:
            robot.request_motor_state()
            time.sleep(.01)
            continue

        settled = abs(state.position) <= .15 and abs(state.velocity) <= .25
        if curve is None:
            if settled:
                return
            curve = _home_curve(state.position, state.velocity, lo, hi, vmax, amax)
            start = time.monotonic()
        t = time.monotonic() - start
        done = t >= curve.x[-1]
        q = 0. if done else float(curve(t))
        speed = 0. if done else abs(float(curve(t, 1)))
        motor.pos_vel_MAXtqe(q, max(speed, .03), torque)
        robot.send()
        if done and settled:
            return
        time.sleep(.01)


@contextmanager
def managed_motor_motion():
    """仅控制所选电机。首次中断回零，再次中断直接制动。"""
    with selected_motor_config() as (path, args, arm):
        previous = signal.signal(signal.SIGTERM, signal.default_int_handler)
        try:
            robot = htr.Robot(path)
            if len(robot.motors) != 1 or robot.motors[0].get_id() != args.motor_id:
                raise RuntimeError("SDK 返回的电机与所选 ID 不一致")
            try:
                yield robot
            except KeyboardInterrupt:
                print("\n运动已中断，进入回零收尾。 / Motion interrupted. Returning to zero.")
            finally:
                try:
                    _return_home(robot, robot.motors[0], arm)
                except (KeyboardInterrupt, RuntimeError, ValueError) as error:
                    print(f"回零中止，正在制动 / Homing aborted. Braking. {error}")
                finally:
                    for attempt in range(3):
                        try:
                            robot.brake()
                            robot.send()
                        except Exception as error:
                            print(f"制动失败 / Brake failed: {error}")
                        if attempt < 2:
                            time.sleep(.01)
        finally:
            signal.signal(signal.SIGTERM, previous)
