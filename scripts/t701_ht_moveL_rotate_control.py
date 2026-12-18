#!/usr/bin/env python3
"""左臂、右臂或双臂：VR 初始姿态下的末端绕轴旋转和圆锥运动各五秒。

Two five-second tool rotation sequences from the initial VR pose for one or both arms.
"""

import numpy as np
from scipy.spatial.transform import Rotation

from Lib import T701HT
from Lib.movel_motion import move_to_start, selected_arms, vr_initial_pose
from t701_ht_moveL_pos_control import (
    DEMO_DURATION, DEMO_KP, DEMO_KD, execute_demo, plan_demo, smooth_spline,
)

# 原版夹爪局部轴与当前末端坐标轴的变换矩阵。
TOOL_AXES = np.array([[0., 0., 1.], [0., 1., 0.], [-1., 0., 0.]])
# link7 到两指最前端中点，沿局部 +X。URDF 安装距离 113.15 mm，加指爪网格 84.6651 mm。
TIP_OFFSET = np.array([0.1978151, 0., 0.])


def axis_curve(sign):
    """按夹爪局部 Z、Y、X 轴依次转动，再回正。"""
    z, y, x = np.deg2rad([36., 18., 18.])
    rotations = [np.eye(3)]
    for xyz in [(0., 0., sign*z), (0., y, 0.), (-sign*x, 0., 0.)]:
        rotations.append(rotations[-1] @ T701HT.rotation_matrix_from_euler(*xyz))
    rotations.append(np.eye(3))
    vectors = Rotation.from_matrix(np.asarray(rotations)).as_rotvec()
    # 定点旋转时腕部随动，给最后的复合回正留足减速时间。
    return smooth_spline([0., 1.35, 2.1, 3.05, DEMO_DURATION], vectors)


def cone_curve(sign):
    """倾斜 10° 后镜像绕行一圈，给倾斜和回正各留 1.1 秒。"""
    # 从反侧进入圆锥，给 J2 留出换向空间。
    phase = np.pi - sign * np.linspace(0., 2. * np.pi, 9)
    # 绕 Z 轴转动倾斜轴，保持倾角不变。
    axes = np.column_stack((-np.sin(phase), np.cos(phase), np.zeros_like(phase)))
    vectors = np.vstack((np.zeros(3), np.deg2rad(10.) * axes, np.zeros(3)))
    times = np.r_[0., np.linspace(1.1, DEMO_DURATION - 1.1, len(phase)), DEMO_DURATION]
    return smooth_spline(times, vectors)


def build_rotation_path(robots, targets, curve):
    bases, curves = {}, {}
    for label, robot, mirror_sign in robots:
        current = robot.forward_kinematics(targets[label] * robot.joint_signs)
        if current is None:
            raise RuntimeError(f"{label} | 无法计算 VR 初始位姿 / Could not compute the initial VR pose")
        rotation = np.asarray(current["rotation"])
        tip = np.asarray(current["position"]) + rotation @ TIP_OFFSET
        bases[label] = tip, rotation
        curves[label] = curve(mirror_sign)

    def pose_at(label, _mirror_sign, elapsed, scale):
        tip, rotation = bases[label]
        relative = Rotation.from_rotvec(curves[label](elapsed) * scale).as_matrix()
        target = rotation @ (TOOL_AXES.T @ relative @ TOOL_AXES)
        return tip - target @ TIP_OFFSET, target

    return pose_at


def main():
    with selected_arms(DEMO_KP, DEMO_KD) as robots:
        targets = {label: vr_initial_pose(sign < 0.) for label, _, sign in robots}
        print("固定两指尖中点，规划绕轴旋转，目标幅度 Z 36°、Y 18°、X 18°")
        axes = plan_demo(robots, build_rotation_path(robots, targets, axis_curve), targets)
        # 七轴逆解回正后可能改变关节角，第二段从第一段的实际规划终点接续。
        start = {label: plan(DEMO_DURATION) for label, plan in axes.items()}
        print("规划圆锥运动，目标倾角 10°")
        cone = plan_demo(robots, build_rotation_path(robots, start, cone_curve), start)
        move_to_start(robots, targets, DEMO_KP, DEMO_KD)
        execute_demo(robots, axes)
        execute_demo(robots, cone)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n用户中断")
    except Exception as error:
        raise SystemExit(f"错误：{error}") from error
