#!/usr/bin/env python3
"""
机械臂笛卡尔空间速度控制程序（基于雅可比矩阵 + URDF 自碰撞检测）

功能：
    1. 启动时机械臂缓慢移动到安全位置
    2. 使用键盘控制末端效应器速度（按住时持续运动）
    3. 使用阻尼伪逆避免雅可比奇异性
    4. 基于 URDF 网格检测自碰撞和双臂互撞
    5. 预测到碰撞或超限时将所选机械臂的速度指令全部清零

键盘控制：
    W/S: 世界坐标系X轴线速度 (+/-)
    A/D: 世界坐标系Y轴线速度 (+/-)
    Q/E: 世界坐标系Z轴线速度 (+/-)
    1/2: 绕世界坐标系X轴角速度 (+/-)
    3/4: 绕世界坐标系Y轴角速度 (+/-)
    5/6: 绕世界坐标系Z轴角速度 (+/-)
    ESC: 退出程序
"""

import os
import time

import numpy as np
import pinocchio as pin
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


# 控制参数
LINEAR_SPEED = 0.05  # 线速度 m/s
ANGULAR_SPEED = 0.3  # 角速度 rad/s
ACCELERATION_FACTOR = 0.02  # 速度平滑
CONTROL_RATE = 0.01
MANIP_THRESHOLD = 0.01  # 可操作度低于此值开始降速加阻尼
DAMPING_BASE = 0.01
MAX_JOINT_VEL = np.array([2.0, 2.0, 2.0, 2.0, 3.0, 3.0, 3.0])
KD = [10.0, 15.0, 15.0, 10.0, 5.0, 5.0, 5.0]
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


class ExactSelectedArmsCollisionGuard:
    """对所选臂的非相邻网格做预测，双臂模式包含左右臂之间的网格对。"""

    def __init__(self, robots):
        self.robots = robots
        robot = next(iter(robots.values()))
        self.model = robot.model
        self.data = self.model.createData()
        path = os.path.realpath(os.path.join(robot.config_dir, robot.config["urdf"]["file_path"]))
        geom = pin.buildGeomFromUrdf(self.model, path, pin.GeometryType.COLLISION,
                                     package_dirs=[os.path.dirname(path)])
        geom.addAllCollisionPairs()
        self.geometry_model = geom
        self.geometry_data = pin.GeometryData(geom)
        self.active_pair_indices = []
        omitted = tuple(side[0] + "_" for side in ("left", "right") if side not in robots)
        for i, pair in enumerate(geom.collisionPairs):
            a, b = geom.geometryObjects[pair.first], geom.geometryObjects[pair.second]
            j, k = a.parentJoint, b.parentJoint
            if (a.name.startswith(omitted) or b.name.startswith(omitted)
                    or j == k or self.model.parents[j] == k or self.model.parents[k] == j):
                self.geometry_data.deactivateCollisionPair(i)
            else:
                self.active_pair_indices.append(i)
        if not self.active_pair_indices:
            raise RuntimeError("没有可用的碰撞检测对")
        print(f"URDF 网格检测，{len(geom.geometryObjects)} 个几何体，"
              f"{len(self.active_pair_indices)} 对非相邻检测对")

    def collisions(self, positions):
        q = np.zeros(self.model.nq)
        for side, robot in self.robots.items():
            q += robot._q_full(positions[side] * robot.joint_signs)
        geom = self.geometry_model
        if not pin.computeCollisions(self.model, self.data, geom, self.geometry_data, q, False):
            return []
        pairs = []
        for i in self.active_pair_indices:
            if self.geometry_data.collisionResults[i].isCollision():
                pair = geom.collisionPairs[i]
                pairs.append((geom.geometryObjects[pair.first].name,
                              geom.geometryObjects[pair.second].name))
        return pairs

    def check_prediction(self, current, velocities, horizon=0.20, steps=8):
        """预测未来 0.20 秒的位置，碰撞或触及关节限位时阻止整组运动。"""
        for step in range(steps + 1):
            dt = horizon * step / steps
            positions = {}
            for side, robot in self.robots.items():
                q = current[side] + velocities[side] * dt
                limits = robot.joint_limits
                invalid = ~np.isfinite(q) | (q < limits["lower"]) | (q > limits["upper"])
                if invalid.any():
                    return f"{side} J{np.flatnonzero(invalid)[0]+1} 超限或反馈无效，{dt:.3f} s"
                positions[side] = q
            pairs = self.collisions(positions)
            if pairs:
                return f"预测碰撞 {pairs[0][0]} 与 {pairs[0][1]}，{dt:.3f} s"
        return None


class VelocityArm:
    """计算一条臂的候选速度，通过整组碰撞检查后再下发。"""

    def __init__(self, arm, mirrored):
        self.arm = arm
        self.mirror = MIRROR6 if mirrored else np.ones(6)
        self.target = np.zeros(6)
        self.actual = np.zeros(6)

    def set(self, index, value):
        self.target[index] = value * self.mirror[index]

    def predict(self, joint):
        arm = self.arm
        q = joint * arm.joint_signs
        jacobian = arm.get_jacobian(q) * arm.joint_signs
        manipulability = arm.get_manipulability(q)
        damping = DAMPING_BASE * (1.0 + max(0., MANIP_THRESHOLD - manipulability) * 100)
        target = self.target * min(1., manipulability / MANIP_THRESHOLD)
        self.actual += (target - self.actual) * ACCELERATION_FACTOR
        q_dot = T701HT.compute_damped_pseudoinverse(jacobian, damping) @ self.actual
        limit = np.minimum(MAX_JOINT_VEL, arm.velocity_limits)
        return np.clip(q_dot, -limit, limit)

    def show(self):
        pos = self.arm.forward_kinematics(self.arm.get_current_pos() * self.arm.joint_signs)["position"]
        return (f"[{pos[0]:+.3f},{pos[1]:+.3f},{pos[2]:+.3f}] "
                f"{np.linalg.norm(self.actual[:3]):.3f}m/s")

    def stop(self):
        """退出前清速度并稳住关节。"""
        self.target[:] = 0.0
        self.actual[:] = 0.0
        joint = np.asarray(self.arm.get_current_pos(), dtype=float)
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
        guard = ExactSelectedArmsCollisionGuard(mgr.arms)
        mgr.prepare()
        time.sleep(0.3)
        arms = {side: VelocityArm(mgr[side], mode == "both" and side == "right")
                for side in mgr.sides}
        current = {side: mgr[side].get_current_pos() for side in mgr.sides}
        collisions = guard.collisions(current)
        if collisions:
            raise RuntimeError(f"初始姿态存在碰撞 {collisions[0]}")
        print("键盘控制期间检查所选机械臂，夹爪按闭合建模，未计入实测制动距离。")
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
                current = {s: mgr[s].get_current_pos() for s in mgr.sides}
                velocities = {s: arm.predict(current[s]) for s, arm in arms.items()}
                blocked = guard.check_prediction(current, velocities)
                for side, arm in arms.items():
                    if blocked:
                        arm.target.fill(0.)
                        arm.actual.fill(0.)
                        velocities[side].fill(0.)
                    mgr[side].Joint_Vel(velocities[side])
                line = " | ".join(f"{side}: {arm.show()}" for side, arm in arms.items())
                print(f"\r{line} | {blocked or '未预测到碰撞'}", end="")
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
    except Exception as exc:
        print(f"\n错误: {exc}")
        import traceback

        traceback.print_exc()
