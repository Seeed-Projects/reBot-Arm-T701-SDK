#!/usr/bin/env python3
"""
T701-HT 单臂/双臂设置零点、状态读取和回零测试

T701-HT demo for setting zero, reading state, and returning to zero for one or both arms.

用法：
    python t701_ht_set_zero.py
"""

import os
import time

from Lib import T701HT
from Lib.t701_ht import ShutdownSignals, home_and_stop, brake_motors


SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
LEFT_CONFIG = os.path.normpath(os.path.join(SCRIPT_DIR, "..", "T701-HT_robot_param", "T701-HT_left.yaml"))
RIGHT_CONFIG = os.path.normpath(os.path.join(SCRIPT_DIR, "..", "T701-HT_robot_param", "T701-HT_right.yaml"))

RETURN_SPEED = 0.20
MOVE_TOLERANCE = 0.15

ARM_CHOICES = {
    "1": "left",
    "2": "right",
    "3": "both",
    "left": "left",
    "right": "right",
    "both": "both",
    "左": "left",
    "右": "right",
    "双": "both",
}


def select_arm():
    """交互选择要设置零位的机械臂。

    Interactively select the arms to calibrate.
    """
    print("\n请选择要设置零位的机械臂 / Select an arm for zero calibration:")
    print("  1. 左臂 / Left arm")
    print("  2. 右臂 / Right arm")
    print("  3. 双臂 / Both arms")

    while True:
        try:
            choice = input("请输入 / Enter 1/2/3: ").strip().lower()
        except EOFError as exc:
            raise SystemExit("未读取到机械臂选择 / No arm selection received") from exc

        selected = ARM_CHOICES.get(choice)
        if selected is not None:
            return selected
        print("输入无效，请输入 1、2 或 3。 / Invalid input. Enter 1, 2, or 3.")


def print_robot_state(label, robot):
    """打印机器人状态信息

    Print robot state.
    """
    robot.send_get_motor_state_cmd()
    robot.motor_send_cmd()
    positions = robot.get_current_pos()
    velocities = robot.get_current_vel()
    gripper_state = robot.get_current_state_gripper()

    print("\n" + "=" * 50)
    print(f"{label} | 状态信息 / Status")
    print("=" * 50)

    for i in range(robot.motor_count):
        print(f"关节 / Joint {i+1}: 位置 / pos={positions[i]:7.3f} rad, 速度 / vel={velocities[i]:7.3f} rad/s")

    print(f"夹爪 / Gripper: 位置 / pos={gripper_state.position:7.3f} rad, 速度 / vel={gripper_state.velocity:7.3f} rad/s")


def print_selected_states(robots):
    """读取并打印所有已选择机械臂的状态。

    Read and print the state of all selected arms.
    """
    for label, robot in robots:
        print_robot_state(label, robot)


def monitor_states(robots):
    """连续读取状态，Ctrl+C 仅返回操作菜单。

    Read state continuously. Ctrl+C returns to the menu.
    """
    print("\n开始连续读取状态，按 Ctrl+C 返回操作菜单。 / Reading state continuously. Press Ctrl+C to return to the menu.")
    try:
        while True:
            print_selected_states(robots)
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\n已停止连续读取，返回操作菜单。 / State readout stopped. Returning to the menu.")


def return_to_zero(robots):
    """仅在菜单明确请求运动时，平滑回零并执行统一收尾。

    Run the shared smooth return-to-zero procedure when explicitly requested from the menu.
    """
    print(
        f"准备平滑回零 / Starting smooth return to zero: 速度上限 / speed limit={RETURN_SPEED:.2f} rad/s,"
        f"到位容差 / arrival tolerance={MOVE_TOLERANCE:.3f} rad. 无超时，按 Ctrl+C 停止。 / No timeout. Press Ctrl+C to stop."
    )
    signals = ShutdownSignals().install()
    try:
        reached = home_and_stop(
            robots, control_mode="posvel", speed=RETURN_SPEED,
            tolerance=MOVE_TOLERANCE, signals=signals,
        )
    finally:
        signals.restore()
    if reached:
        print("所选机械臂已完成回零收尾。 / Return-to-zero sequence complete for the selected arms.")
    else:
        print("回零未完成，已执行停止处理。 / Return to zero incomplete. Stop procedure executed.")
    return reached


def set_current_as_zero(robots):
    """把已选择机械臂的当前姿态设置为零位。

    Set the selected arms' current pose as zero.
    """
    for label, robot in robots:
        print(f"正在设置零位 / Setting zero [{label}]...")
        robot.set_reset_zero()
        robot.motor_send_cmd()
    time.sleep(1)
    print("所选机械臂零位设置完成。 / Zero position saved for the selected arms.")
    print_selected_states(robots)


def operation_menu(robots):
    """状态读取、设置零位和回零菜单。

    Menu for reading state, setting zero, and returning to zero.
    """
    while True:
        print("\n请选择操作 / Select an operation:")
        print("  1. 读取一次状态 / Read state once")
        print("  2. 连续读取状态 / Read state continuously")
        print("  3. 把当前姿态设置为零位 / Set the current pose as zero")
        print("  4. 回到已保存的零位 / Return to the saved zero position")
        print("  0. 退出 / Exit")
        choice = input("请输入 / Enter 0/1/2/3/4: ").strip()

        if choice == "1":
            print_selected_states(robots)
        elif choice == "2":
            monitor_states(robots)
        elif choice == "3":
            set_current_as_zero(robots)
        elif choice == "4":
            return_to_zero(robots)
        elif choice == "0":
            print("程序结束。 / Program finished.")
            return
        else:
            print("输入无效，请输入 0、1、2、3 或 4。 / Invalid input. Enter 0, 1, 2, 3, or 4.")


def main():
    selected_arm = select_arm()
    selected_configs = []
    if selected_arm in ("left", "both"):
        selected_configs.append(("左臂 / Left arm", LEFT_CONFIG))
    if selected_arm in ("right", "both"):
        selected_configs.append(("右臂 / Right arm", RIGHT_CONFIG))

    print("=" * 50)
    print("T701-HT 设置零位 / T701-HT zero calibration")
    print("=" * 50)
    print(f"目标机械臂 / Selected arms: {' + '.join(label for label, _ in selected_configs)}")

    robots = []

    try:
        for label, config_path in selected_configs:
            print(f"\n初始化 T701HT / Initializing T701HT [{label}]...")
            robots.append((label, T701HT(config_path)))

        print_selected_states(robots)
        operation_menu(robots)

    except KeyboardInterrupt:
        for _, robot in robots:
            brake_motors(robot)
        print("\n\n程序被中断，所选机械臂已刹车。 / Program interrupted. Selected arms braked.")
    except Exception as exc:
        for _, robot in robots:
            brake_motors(robot)
        print(f"\n错误 / Error: {exc}")
        raise


if __name__ == "__main__":
    main()
