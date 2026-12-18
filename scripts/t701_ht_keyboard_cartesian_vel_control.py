#!/usr/bin/env python3
"""
机械臂笛卡尔空间速度控制（左臂 / 右臂 / 双臂）

按住按键持续运动：
  W/S: X 线速度    A/D: Y 线速度    Q/E: Z 线速度
  1/2: 绕 X 角速度  3/4: 绕 Y 角速度  5/6: 绕 Z 角速度   ESC: 退出

双臂模式下右臂按镜像关系运动：Y 反向，绕 X/Z 角速度反向。
"""

import time

import numpy as np
from pynput import keyboard

from Lib import T701HT
from Lib.ArmManager import ArmManager
from Lib.movel_motion import gravity_torque as motor_gravity

NO_FEEDBACK = 999.0


def gravity_torque(arm, q=None):
    q = np.asarray(arm.get_current_pos() if q is None else q, dtype=float)
    if q.shape != (arm.motor_count,) or not np.isfinite(q).all() or (q == NO_FEEDBACK).any():
        raise RuntimeError("关节位置反馈无效")
    tau = np.asarray(motor_gravity(arm, q), dtype=float)
    limits = np.asarray(arm.max_torque, dtype=float)
    if (tau.shape != q.shape or limits.shape != q.shape or not np.isfinite(tau).all()
            or not ((limits > 0) & np.isfinite(limits)).all()):
        raise RuntimeError("重力补偿力矩或限幅无效")
    return np.clip(tau, -limits, limits)


LINEAR_SPEED = 0.05  # m/s
ANGULAR_SPEED = 0.3  # rad/s
CONTROL_RATE = 0.01
ACCEL_FACTOR = 0.15  # 速度平滑系数
DAMPING_BASE = 0.01
MANIP_THRESHOLD = 0.01
KD = [10.0, 15.0, 15.0, 10.0, 5.0, 5.0, 5.0]
MAX_JOINT_VEL = np.array([2.0, 2.0, 2.0, 2.0, 3.0, 3.0, 3.0])
MIRROR6 = np.array([1.0, -1.0, 1.0, -1.0, 1.0, -1.0])  # 双臂时右臂的速度镜像

KEY_MAP = {
    "w": (0, +1), "s": (0, -1),
    "a": (1, +1), "d": (1, -1),
    "q": (2, +1), "e": (2, -1),
    "1": (3, +1), "2": (3, -1),
    "3": (4, +1), "4": (4, -1),
    "5": (5, +1), "6": (5, -1),
}

running = True


class VelocityArm:
    """单条臂的目标速度、平滑速度和平滑系数。"""

    def __init__(self, arm, mirrored):
        self.arm = arm
        self.mirror = MIRROR6 if mirrored else np.ones(6)
        self.target = np.zeros(6)
        self.actual = np.zeros(6)

    def set(self, index, value):
        """按下/松开时更新这一轴的目标速度（已含镜像）。"""
        self.target[index] = value * self.mirror[index]

    def step(self):
        """按雅可比伪逆算关节速度并下发；接近奇异时自动降速加阻尼。"""
        arm = self.arm
        joint = arm.get_current_pos() * arm.joint_signs
        jacobian = arm.get_jacobian(joint) * arm.joint_signs
        manipulability = arm.get_manipulability(joint)

        if manipulability < MANIP_THRESHOLD:
            damping = DAMPING_BASE * (1.0 + (MANIP_THRESHOLD - manipulability) * 100)
            target = self.target * (manipulability / MANIP_THRESHOLD)
        else:
            damping = DAMPING_BASE
            target = self.target

        self.actual += (target - self.actual) * ACCEL_FACTOR
        q_dot = T701HT.compute_damped_pseudoinverse(jacobian, damping) @ self.actual
        arm.Joint_Vel(np.clip(q_dot, -MAX_JOINT_VEL, MAX_JOINT_VEL))
        return manipulability, damping

    def show(self):
        pos = self.arm.forward_kinematics(self.arm.get_current_pos() * self.arm.joint_signs)["position"]
        speed = np.linalg.norm(self.actual[:3])
        return (f"位置[{pos[0]:+.3f},{pos[1]:+.3f},{pos[2]:+.3f}] "
                f"速度 {speed:.3f}m/s")

    def stop(self):
        """退出前清速度并稳住关节。"""
        self.target[:] = 0.0
        self.actual[:] = 0.0
        joint = self.arm.get_current_pos()
        gravity = gravity_torque(self.arm, joint)
        self.arm.pos_vel_tqe_kp_kd(joint, [0.0] * self.arm.motor_count, gravity,
                                   [0.0] * self.arm.motor_count, KD)


def on_press(key, arms):
    global running
    if key == keyboard.Key.esc:
        running = False
        return False
    char = getattr(key, "char", None)
    if not char or char.lower() not in KEY_MAP:
        return None
    index, sign = KEY_MAP[char.lower()]
    speed = LINEAR_SPEED if index < 3 else ANGULAR_SPEED
    for arm in arms.values():
        arm.set(index, speed * sign)
    return None


def on_release(key, arms):
    char = getattr(key, "char", None)
    if not char or char.lower() not in KEY_MAP:
        return None
    index, _ = KEY_MAP[char.lower()]
    for arm in arms.values():  # 松手立刻停这一轴
        arm.set(index, 0.0)
    return None


def main():
    global running
    running = True
    choice = input("选择臂（1=左 2=右 3=双臂）：").strip()
    mode = {"1": "left", "2": "right", "3": "both"}.get(choice)
    if mode is None:
        raise SystemExit("无效输入")

    with ArmManager(mode) as mgr:
        mgr.print_summary()
        if mgr.errors:
            raise RuntimeError("所选机械臂未全部初始化，已取消启动")
        mgr.prepare()
        time.sleep(0.3)

        arms = {side: VelocityArm(mgr[side], mode == "both" and side == "right")
                for side in mgr.sides}
        for side, arm in arms.items():
            print(f"{side} 起点: {arm.show()}")
        print("\n按住 W/S 前后、A/D 左右、Q/E 上下，1~6 旋转，ESC 退出\n")

        listener = keyboard.Listener(
            on_press=lambda k: on_press(k, arms),
            on_release=lambda k: on_release(k, arms),
        )
        listener.start()

        try:
            while running:
                for side, arm in arms.items():
                    _, damping = arm.step()
                    print(f"\r{side}: {arm.show()} 阻尼{damping:.4f}", end="")
                time.sleep(CONTROL_RATE)
        finally:
            listener.stop()
            for side, arm in arms.items():
                arm.stop()
                print(f"\n{side} 已停止")
            mgr.finish()
            for side in mgr.sides:
                print(f"{side} 当前关节: {np.round(mgr[side].get_current_pos(), 3).tolist()}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n用户中断")
