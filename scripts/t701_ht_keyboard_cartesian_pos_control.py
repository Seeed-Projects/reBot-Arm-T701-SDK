#!/usr/bin/env python3
"""
机械臂笛卡尔空间键盘控制（左臂 / 右臂 / 双臂）

W/S: X 前后    A/D: Y 左右    Q/E: Z 上下
1/2: 绕 X 转   3/4: 绕 Y 转   5/6: 绕 Z 转   ESC: 退出

双臂模式下按镜像关系下发：位置 Y 取反、绕 X/Z 的旋转取反。
"""

import time

import numpy as np
from pynput import keyboard
from hightorque_robot import QUERY_MODE_FAULT_POS_VEL_TQE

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


POS_STEP = 0.005  # 每按一次移动 5mm
ROT_STEP = 0.03  # 每按一次转约 1.7°
CONTROL_RATE = 0.01
KP = [30.0, 50.0, 60.0, 25.0, 15.0, 10.0, 10.0]
KD = [3.0, 5.0, 6.0, 2.5, 1.5, 1.0, 1.0]
MIRROR = np.diag([1.0, -1.0, 1.0])  # 右臂相对左臂的镜像

ARM_POSE = {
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


class ArmTarget:
    """单条臂的目标位姿；镜像只影响 Y 位移和绕 X/Z 的旋转。"""

    def __init__(self, arm, mirrored):
        self.arm = arm
        self.mirror = MIRROR if mirrored else np.eye(3)
        self.joint = (np.asarray(arm.get_current_pos(), dtype=float)
                      * arm.joint_signs)
        fk = arm.forward_kinematics(self.joint)
        self.pos = np.asarray(fk["position"], dtype=float)
        self.rot = np.asarray(fk["rotation"], dtype=float)
        self.start_position = self.pos.copy()
        self.changed = False
        self.last_sent_motor = None
        self.last_sent_torque = None

    def nudge(self, axis, delta):
        unit = np.zeros(3)
        unit[axis] = delta
        self.pos += self.mirror @ unit
        self.changed = True

    def turn(self, axis, delta):
        rotation = self.mirror @ axis_matrix(axis, delta) @ self.mirror
        self.rot = self.rot @ rotation
        self.changed = True

    def apply(self):
        """目标变化时求 IK，每个控制周期持续发送最后接受的关节目标。"""
        joint = self.joint
        if self.changed:
            candidate = self.arm.inverse_kinematics(
                self.pos.tolist(), self.rot, self.joint, multi_init=False)
            self.changed = False
            if candidate is None:
                print("\n逆解无解，继续保持上一关节目标")
            else:
                joint = np.asarray(candidate, dtype=float)
        motor = np.asarray(joint, dtype=float) * self.arm.joint_signs
        torque = gravity_torque(self.arm)
        if not self.arm.pos_vel_tqe_kp_kd(
                motor, [0.0] * self.arm.motor_count, torque, KP, KD):
            print("\nMIT 目标被拒绝；上一目标未更新")
            return
        self.joint = np.asarray(joint, dtype=float)
        self.last_sent_motor = motor.copy()
        self.last_sent_torque = torque.copy()

    def show(self):
        motor_actual = np.asarray(self.arm.get_current_pos(), dtype=float)
        urdf_actual = motor_actual * self.arm.joint_signs
        actual = np.asarray(self.arm.forward_kinematics(urdf_actual)["position"])
        predicted = np.asarray(self.arm.forward_kinematics(self.joint)["position"])
        motor_target = self.joint * self.arm.joint_signs

        def xyz_mm(value):
            return "[" + ",".join(f"{v:+8.2f}" for v in value * 1000) + "]"

        def angles(value):
            return "[" + ",".join(f"{v:+.4f}" for v in value) + "]"

        states = self.arm.get_current_state()
        faults = [getattr(s, "fault", "未知") for s in states]
        modes = [getattr(s, "mode", "未知") for s in states]
        torque_actual = np.asarray([s.torque for s in states], dtype=float)
        sent = "尚未发送 MIT" if self.last_sent_motor is None else angles(self.last_sent_motor)
        sent_torque = "尚未发送 MIT" if self.last_sent_torque is None else angles(self.last_sent_torque)
        return (f"base XYZ(mm): 目标={xyz_mm(self.pos)} "
                f"IK预测={xyz_mm(predicted)} 反馈FK={xyz_mm(actual)}\n"
                f"相对起点(mm): 目标Δ={xyz_mm(self.pos - self.start_position)} "
                f"反馈Δ={xyz_mm(actual - self.start_position)}\n"
                f"电机角(rad): 最近MIT={sent} 反馈={angles(motor_actual)}\n"
                f"URDF角(rad): 反馈={angles(urdf_actual)} "
                f"最大关节跟随误差={np.max(np.abs(motor_target - motor_actual)):.4f} rad\n"
                f"各关节故障码={faults} 模式原始值={modes}\n"
                f"力矩(Nm): MIT前馈={sent_torque} 反馈={angles(torque_actual)}")


def on_press(key, targets):
    global running
    if key == keyboard.Key.esc:
        print("\n退出中...")
        running = False
        return False
    char = getattr(key, "char", None)
    if not char or char.lower() not in ARM_POSE:
        return None
    kind, axis, sign = ARM_POSE[char.lower()]
    for target in targets.values():
        if kind == "pos":
            target.nudge(axis, POS_STEP * sign)
        else:
            target.turn(axis, ROT_STEP * sign)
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
        for arm in mgr:
            arm.set_state_query(QUERY_MODE_FAULT_POS_VEL_TQE)
        mgr.prepare()  # 回零位 → 到初始位置

        for side in mgr.sides:
            mgr[side].send_get_motor_state_cmd()
            mgr[side].send()
        time.sleep(0.2)

        # 双臂时右臂镜像；单臂时直接控制
        targets = {side: ArmTarget(mgr[side], mode == "both" and side == "right")
                   for side in mgr.sides}
        for side, target in targets.items():
            print(f"{side} 起点: {target.show()}")

        print("\nW/S前后  A/D左右  Q/E上下  1/2/3/4/5/6旋转  ESC退出\n")
        print("平移方向固定在 T701-HT 基座坐标系；反馈FK由真实电机角计算，仍需与实物核对。")
        listener = keyboard.Listener(on_press=lambda k: on_press(k, targets))
        listener.start()

        try:
            next_query = next_print = 0.0
            while running:
                now = time.monotonic()
                if now >= next_query:
                    for arm in mgr:
                        arm.send_get_motor_state_cmd()
                        arm.send()
                    next_query = now + 0.05
                for target in targets.values():
                    target.apply()
                if now >= next_print:
                    for side, target in targets.items():
                        print(f"\n[{side}] {target.show()}", flush=True)
                    next_print = now + 0.5
                time.sleep(CONTROL_RATE)
        finally:
            listener.stop()
            mgr.finish()  # 回零位 → 制动
            for side in mgr.sides:
                print(f"\n{side} 当前关节: {np.round(mgr[side].get_current_pos(), 3).tolist()}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n用户中断")
