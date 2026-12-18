#!/usr/bin/env python3
"""
机械臂笛卡尔空间 PD 控制 + 零空间锁臂角（左臂 / 右臂 / 双臂）

W/S: X   A/D: Y   Q/E: Z
1/2: 绕 X   3/4: 绕 Y   5/6: 绕 Z   R: 重新锁定当前臂角   ESC: 退出

双臂模式下右臂按镜像关系运动：Y 反向、绕 X/Z 的旋转反向。
"""

import time

import numpy as np
from pynput import keyboard
from scipy.spatial.transform import Rotation as R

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


POS_STEP = 0.005
ROT_STEP = 0.03
DT = 0.01
DAMPING = 0.03
K_TASK = np.array([8.0, 8.0, 8.0, 7.0, 7.0, 7.0])  # 位姿误差 → 末端速度
TWIST_LIMIT = np.array([0.5, 0.5, 0.5, 2.0, 2.0, 2.0])
K_NULL = np.array([1.5, 2.0, 2.0, 1.2, 0.8, 0.6, 0.6])  # 拉回锁定臂角
D_NULL = np.array([0.15, 0.20, 0.20, 0.12, 0.08, 0.05, 0.05])
KP_PD = [25.0, 35.0, 40.0, 20.0, 10.0, 8.0, 8.0]
KD_PD = [2.5, 3.5, 4.0, 2.0, 1.0, 0.8, 0.8]
MAX_JOINT_VEL = np.array([1.2, 1.2, 1.2, 1.2, 1.8, 1.8, 1.8])
MIRROR = np.diag([1.0, -1.0, 1.0])

KEY_MAP = {
    "w": ("pos", 0, +1), "s": ("pos", 0, -1),
    "a": ("pos", 1, +1), "d": ("pos", 1, -1),
    "q": ("pos", 2, +1), "e": ("pos", 2, -1),
    "1": ("rot", 0, +1), "2": ("rot", 0, -1),
    "3": ("rot", 1, +1), "4": ("rot", 1, -1),
    "5": ("rot", 2, +1), "6": ("rot", 2, -1),
}

running = True


def axis_matrix(axis, angle):
    angles = np.zeros(3)
    angles[axis] = angle
    return T701HT.rotation_matrix_from_euler(*angles)


class ArmPD:
    """一条臂的目标位姿、锁定臂角和上周期关节目标。"""

    def __init__(self, arm, mirrored):
        self.arm = arm
        self.mirror = MIRROR if mirrored else np.eye(3)
        joint = np.asarray(arm.get_current_pos(), dtype=float)
        fk = arm.forward_kinematics(joint * arm.joint_signs)
        self.target_pos = np.asarray(fk["position"], dtype=float)
        self.target_rot = np.asarray(fk["rotation"], dtype=float)
        self.lock = joint.copy()
        self.q_des = joint.copy()
        self.relock = False
        self.lower = np.asarray(arm.joint_limits["lower"], dtype=float)
        self.upper = np.asarray(arm.joint_limits["upper"], dtype=float)

    def nudge(self, axis, delta):
        unit = np.zeros(3)
        unit[axis] = delta
        self.target_pos += self.mirror @ unit

    def turn(self, axis, delta):
        step = self.mirror @ axis_matrix(axis, delta) @ self.mirror
        self.target_rot = step @ self.target_rot

    def step(self):
        """一周期：位姿误差 → 任务速度 → 零空间锁臂角 → 关节 PD 下发。"""
        arm = self.arm
        joint = np.asarray(arm.get_current_pos(), dtype=float)
        joint_vel = np.asarray(arm.get_current_vel(), dtype=float)
        if self.relock:
            self.lock = joint.copy()
            self.relock = False

        fk = arm.forward_kinematics(joint * arm.joint_signs)
        pos_error = self.target_pos - np.asarray(fk["position"], dtype=float)
        rot_error = R.from_matrix(self.target_rot @ np.asarray(fk["rotation"]).T).as_rotvec()

        twist = np.clip(K_TASK * np.concatenate([pos_error, rot_error]),
                        -TWIST_LIMIT, TWIST_LIMIT)
        # 雅可比列转换到电机坐标，与零空间锁定角和限位一致。
        jacobian = arm.get_jacobian(joint * arm.joint_signs) * arm.joint_signs
        jacobian_pinv = T701HT.compute_damped_pseudoinverse(jacobian, damping=DAMPING)
        q_dot = jacobian_pinv @ twist

        if not self.relock:  # 零空间只在不重锁时拉回姿态
            projector = np.eye(arm.motor_count) - jacobian_pinv @ jacobian
            q_dot += projector @ (K_NULL * (self.lock - joint) - D_NULL * joint_vel)
        limit = np.minimum(MAX_JOINT_VEL, arm.velocity_limits)
        q_dot = np.clip(q_dot, -limit, limit)

        self.q_des = np.clip(joint + q_dot * DT, self.lower, self.upper)
        gravity = gravity_torque(arm, joint)
        arm.pos_vel_tqe_kp_kd(self.q_des, q_dot, gravity, KP_PD, KD_PD)
        return float(np.linalg.norm(pos_error)), float(np.linalg.norm(rot_error))

    def show(self):
        return (f"目标[{self.target_pos[0]:+.3f},{self.target_pos[1]:+.3f},{self.target_pos[2]:+.3f}] "
                f"|q_q0|={np.linalg.norm(self.lock - self.q_des):.3f}")

    def stop(self):
        joint = np.asarray(self.arm.get_current_pos(), dtype=float)
        gravity = gravity_torque(self.arm, joint)
        self.arm.pos_vel_tqe_kp_kd(joint, [0.0] * self.arm.motor_count, gravity,
                                   [0.0] * self.arm.motor_count, KD_PD)


def on_press(key, arms):
    global running
    if key == keyboard.Key.esc:
        running = False
        return False
    char = getattr(key, "char", None)
    if not char:
        return None
    char = char.lower()
    if char == "r":  # 重新锁定当前臂角
        for arm in arms.values():
            arm.relock = True
        print("\n已重新锁定当前臂角")
        return None
    if char not in KEY_MAP:
        return None
    kind, axis, sign = KEY_MAP[char]
    for arm in arms.values():
        if kind == "pos":
            arm.nudge(axis, POS_STEP * sign)
        else:
            arm.turn(axis, ROT_STEP * sign)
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

        arms = {side: ArmPD(mgr[side], mode == "both" and side == "right")
                for side in mgr.sides}
        print("\nW/S前后 A/D左右 Q/E上下 1~6旋转 R重锁 ESC退出\n")

        listener = keyboard.Listener(on_press=lambda k: on_press(k, arms))
        listener.start()
        try:
            while running:
                line = []
                for side, arm in arms.items():
                    pos_err, rot_err = arm.step()
                    line.append(f"{side}: {arm.show()} ep={pos_err:.4f} er={rot_err:.4f}")
                print("\r" + " | ".join(line), end="")
                time.sleep(DT)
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
