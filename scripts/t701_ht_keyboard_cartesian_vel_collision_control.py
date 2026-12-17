#!/usr/bin/env python3
"""
机械臂笛卡尔空间速度控制程序（基于雅可比矩阵 + URDF 自碰撞检测）

功能：
    1. 启动时机械臂缓慢移动到安全位置
    2. 使用键盘控制末端效应器速度（按住时持续运动）
    3. 使用阻尼伪逆避免雅可比奇异性
    4. 基于 URDF collision 几何做自碰撞检测
    5. 检测到碰撞时将速度指令刷新为 0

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

NO_FEEDBACK = 999.0

def gravity_torque(arm, q=None):
    q = np.asarray(arm.get_current_pos() if q is None else q, dtype=float)
    if q.shape != (arm.motor_count,) or not np.isfinite(q).all() or (q == NO_FEEDBACK).any():
        raise RuntimeError("关节位置反馈无效")
    tau = np.asarray(arm.get_Gravity(q), dtype=float)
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


class UrdfSelfCollisionChecker:
    """基于 URDF collision 几何 AABB 近似的自碰撞检测器。"""

    def __init__(self, robot, dual=False):
        self.dual = dual
        self.robot = robot
        self.model = robot.model
        self.data = robot.data
        self.urdf_path = self._resolve_urdf_path()
        self.package_dirs = [os.path.dirname(robot.config_dir)]

        self.geom_model = pin.buildGeomFromUrdf(
            self.model,
            self.urdf_path,
            pin.GeometryType.COLLISION,
            package_dirs=self.package_dirs,
        )
        self.geom_model.addAllCollisionPairs()
        self.geom_data = pin.GeometryData(self.geom_model)
        self.local_aabbs = [self._estimate_local_aabb(obj) for obj in self.geom_model.geometryObjects]
        self.active_pair_indices = self._build_active_pair_indices()

        print(
            f"碰撞URDF: {self.urdf_path}\n"
            f"碰撞模型加载成功: {len(self.geom_model.geometryObjects)} 个 collision 几何体, "
            f"{len(self.active_pair_indices)} 对活动检测对"
        )

    def _resolve_urdf_path(self):
        urdf_relative_path = self.robot.config["urdf"]["file_path"]
        return os.path.normpath(os.path.join(self.robot.config_dir, urdf_relative_path))

    def _estimate_local_aabb(self, geom_obj):
        """从 URDF collision 几何估算局部坐标系下 AABB。"""
        geometry = geom_obj.geometry

        if hasattr(geometry, "radius"):
            radius = float(getattr(geometry, "radius"))
            if hasattr(geometry, "halfLength"):
                half_length = float(getattr(geometry, "halfLength"))
                mins = np.array([-radius, -radius, -half_length], dtype=float)
                maxs = np.array([radius, radius, half_length], dtype=float)
                return mins, maxs
            mins = np.array([-radius, -radius, -radius], dtype=float)
            maxs = np.array([radius, radius, radius], dtype=float)
            return mins, maxs

        if hasattr(geometry, "halfSide"):
            half_side = np.asarray(getattr(geometry, "halfSide"), dtype=float)
            return -half_side, half_side

        mesh_path = getattr(geom_obj, "meshPath", "")
        if mesh_path:
            mesh_scale = np.asarray(getattr(geom_obj, "meshScale", np.ones(3)), dtype=float)
            return self._estimate_mesh_aabb(mesh_path, mesh_scale)

        default_half_extent = np.array([0.05, 0.05, 0.05], dtype=float)
        return -default_half_extent, default_half_extent

    def _estimate_mesh_aabb(self, mesh_path, mesh_scale):
        """从 STL 网格估算局部 AABB。"""
        resolved_path = mesh_path
        package_prefix = "package://T701-HT_URDF/"
        if mesh_path.startswith(package_prefix):
            rel_path = mesh_path[len(package_prefix):]
            resolved_path = os.path.normpath(
                os.path.join(os.path.dirname(os.path.dirname(self.urdf_path)), rel_path)
            )

        if not os.path.isfile(resolved_path):
            default_half_extent = np.array([0.05, 0.05, 0.05], dtype=float)
            return -default_half_extent, default_half_extent

        vertices = self._load_stl_vertices(resolved_path)
        if vertices.size == 0:
            default_half_extent = np.array([0.05, 0.05, 0.05], dtype=float)
            return -default_half_extent, default_half_extent

        scaled_vertices = vertices * mesh_scale.reshape(1, 3)
        return scaled_vertices.min(axis=0), scaled_vertices.max(axis=0)

    def _load_stl_vertices(self, path):
        """读取 ASCII/Binary STL 顶点。"""
        with open(path, "rb") as f:
            data = f.read()

        if len(data) >= 84:
            tri_count = int.from_bytes(data[80:84], byteorder="little", signed=False)
            expected_size = 84 + tri_count * 50
            if expected_size == len(data):
                tri_dtype = np.dtype(
                    [
                        ("normal", "<f4", (3,)),
                        ("v1", "<f4", (3,)),
                        ("v2", "<f4", (3,)),
                        ("v3", "<f4", (3,)),
                        ("attr", "<u2"),
                    ]
                )
                raw = np.frombuffer(data, dtype=tri_dtype, count=tri_count, offset=84)
                vertices = np.concatenate([raw["v1"], raw["v2"], raw["v3"]], axis=0)
                return vertices.astype(float)

        vertices = []
        for line in data.decode("utf-8", errors="ignore").splitlines():
            line = line.strip()
            if line.startswith("vertex"):
                parts = line.split()
                if len(parts) == 4:
                    vertices.append([float(parts[1]), float(parts[2]), float(parts[3])])
        return np.asarray(vertices, dtype=float)

    def _build_active_pair_indices(self):
        active_indices = []
        for idx, pair in enumerate(self.geom_model.collisionPairs):
            geom_a = self.geom_model.geometryObjects[pair.first]
            geom_b = self.geom_model.geometryObjects[pair.second]
            if self._should_ignore_pair(geom_a, geom_b):
                continue
            active_indices.append(idx)
        return active_indices

    def _should_ignore_pair(self, geom_a, geom_b):
        # Ignore the unobserved arm in single-arm mode.
        side = self.robot.joint_names[0][:2]
        names = [geom_a.name, geom_b.name]
        if not self.dual and any(not n.startswith((side, "base_link")) for n in names):
            return True
        if names[0][:2] != names[1][:2] and all(n.startswith(("l_", "r_")) for n in names):
            return False
        a, b = geom_a.parentJoint, geom_b.parentJoint
        if a == b or self.model.parents[a] == b or self.model.parents[b] == a:
            return True
        if a and b and (self.model.parents[self.model.parents[a]] == b
                        or self.model.parents[self.model.parents[b]] == a):
            return True
        chain = [self.model.names[j] for j in (a, b)]
        if all("_joint" in n and n[-1].isdigit() for n in chain):
            if abs(int(chain[0][-1]) - int(chain[1][-1])) <= 3:
                return True
        return all(n[2:].startswith(("link6", "link7", "gripper")) for n in names)

    def _compute_world_aabb(self, geom_idx):
        mins_local, maxs_local = self.local_aabbs[geom_idx]
        corners = np.array(
            [
                [mins_local[0], mins_local[1], mins_local[2]],
                [mins_local[0], mins_local[1], maxs_local[2]],
                [mins_local[0], maxs_local[1], mins_local[2]],
                [mins_local[0], maxs_local[1], maxs_local[2]],
                [maxs_local[0], mins_local[1], mins_local[2]],
                [maxs_local[0], mins_local[1], maxs_local[2]],
                [maxs_local[0], maxs_local[1], mins_local[2]],
                [maxs_local[0], maxs_local[1], maxs_local[2]],
            ],
            dtype=float,
        )
        placement = self.geom_data.oMg[geom_idx]
        world_corners = (placement.rotation @ corners.T).T + placement.translation
        return world_corners.min(axis=0), world_corners.max(axis=0)

    def robot_q_to_model_q(self, q_robot):
        q_robot = np.asarray(q_robot, dtype=float)
        if q_robot.shape[0] == self.model.nq:
            return q_robot

        return self.robot._q_full(q_robot)

    @staticmethod
    def _aabb_overlap_metrics(min_a, max_a, min_b, max_b):
        overlap = np.minimum(max_a, max_b) - np.maximum(min_a, min_b)
        if np.any(overlap <= 0.0):
            return False, 0.0
        # 用重叠深度之和作为简化“碰撞严重程度”
        return True, float(np.sum(overlap))

    def check(self, q_robot):
        q_full = self.robot_q_to_model_q(q_robot)
        pin.forwardKinematics(self.model, self.data, q_full)
        pin.updateGeometryPlacements(self.model, self.data, self.geom_model, self.geom_data)

        boxes = [self._compute_world_aabb(i) for i in range(len(self.local_aabbs))]
        collided_pairs = []
        severity = 0.0
        for idx in self.active_pair_indices:
            pair = self.geom_model.collisionPairs[idx]
            min_a, max_a = boxes[pair.first]
            min_b, max_b = boxes[pair.second]
            overlap, pair_severity = self._aabb_overlap_metrics(min_a, max_a, min_b, max_b)
            if overlap:
                name_a = self.geom_model.geometryObjects[pair.first].name
                name_b = self.geom_model.geometryObjects[pair.second].name
                collided_pairs.append((name_a, name_b))
                severity += pair_severity

        return collided_pairs, severity


class ArmVelocityArm:
    """一条臂：目标速度、平滑速度、关节指令和独立碰撞检测器。"""

    def __init__(self, arm, side, mirrored):
        self.arm = arm
        self.side = side
        self.mirror = MIRROR6 if mirrored else np.ones(6)
        self.target = np.zeros(6)
        self.actual = np.zeros(6)
        self.q_dot = np.zeros(arm.motor_count)

    def set(self, index, value):
        """按下/松开时更新这一轴目标速度（已含镜像）。"""
        self.target[index] = value * self.mirror[index]

    def velocity(self, joint):
        arm = self.arm
        jacobian = arm.get_jacobian(joint)
        manipulability = arm.get_manipulability(joint)

        if manipulability < MANIP_THRESHOLD:
            damping = DAMPING_BASE * (1.0 + (MANIP_THRESHOLD - manipulability) * 100)
            target = self.target * (manipulability / MANIP_THRESHOLD)
        else:
            damping = DAMPING_BASE
            target = self.target

        jacobian_pinv = T701HT.compute_damped_pseudoinverse(jacobian, damping)
        self.actual += (target - self.actual) * ACCELERATION_FACTOR
        limit = np.minimum(MAX_JOINT_VEL, arm.velocity_limits)
        return np.clip(jacobian_pinv @ self.actual, -limit, limit)

    def show(self):
        pos = self.arm.forward_kinematics()["position"]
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


def step_checked(arms, checker):
    """Check the joint targets of all selected arms before sending either command."""
    current = np.zeros(checker.model.nq)
    velocity = np.zeros_like(current)
    reason = None
    for controller in arms.values():
        arm = controller.arm
        q = arm.get_current_pos()
        dq = controller.velocity(q)
        if not np.all(np.isfinite(dq)):
            raise RuntimeError("Non-finite joint velocity")
        controller.q_dot = dq
        current += arm._q_full(q)
        velocity += arm._q_full(dq)
        predicted = q + 0.20 * dq
        bounds = arm.joint_limits
        if np.any((predicted < bounds["lower"]) & (dq < 0)) or np.any(
                (predicted > bounds["upper"]) & (dq > 0)):
            reason = f"{controller.side} 关节越限"

    pairs, severity = checker.check(current)
    # Allow retreat from an existing AABB overlap, never a new pair.
    for seconds in (0.05, 0.10, 0.15, 0.20):
        future, score = checker.check(current + seconds * velocity)
        if set(future) - set(pairs) or score > severity + 1e-6:
            reason = f"碰撞预测 {future}"
            break
    for controller in arms.values():
        if reason:
            controller.target.fill(0)
            controller.actual.fill(0)
            controller.q_dot.fill(0)
        controller.arm.Joint_Vel(controller.q_dot)
    return reason or ("已有包围盒重叠" if pairs else "未预测到重叠")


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
    choice = input("选择臂（1=左 2=右 3=双臂）：").strip()
    mode = {"1": "left", "2": "right", "3": "both"}.get(choice)
    if mode is None:
        raise SystemExit("无效输入")

    with ArmManager(mode) as mgr:
        mgr.print_summary()
        checker = UrdfSelfCollisionChecker(mgr[mgr.sides[0]], mode == "both")
        mgr.prepare()
        time.sleep(0.3)

        arms = {}
        for side in mgr.sides:
            arms[side] = ArmVelocityArm(mgr[side], side,
                                        mirrored=(mode == "both" and side == "right"))
        for side, arm in arms.items():
            print(f"{side} 起点: {arm.show()}")
        print("\n按住按键持续运动，ESC 退出\n")

        listener = keyboard.Listener(
            on_press=lambda k: on_press(k, arms),
            on_release=lambda k: on_release(k, arms),
        )
        listener.start()
        try:
            while running:
                line = [step_checked(arms, checker)]
                for side, arm in arms.items():
                    line.append(f"{side}: {arm.show()}")
                print("\r" + " | ".join(line), end="")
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
