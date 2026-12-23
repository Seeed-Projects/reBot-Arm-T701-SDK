#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
双臂调度器（只负责"选臂 + 并行"，不实现任何控制逻辑）

分工：
    T701HT       → 单臂的全部能力（控制、运动学、动力学...共 40 个方法）
    ArmManager   → 只负责决定"哪条臂参与"和"怎么并行跑"

用法：
    mgr = ArmManager("both")

    # 拿到实例，直接用 T701HT 的原生接口
    mgr["left"].moveJ([0]*7, duration=2.0)
    mgr["right"].get_current_pos()

    # 两条臂并行执行同一个动作（函数收一个 arm 参数）
    mgr.run(lambda arm: arm.moveJ([0]*7, duration=2.0), iswait=True)

    # 两条臂并行执行不同动作
    mgr.run({"left":  lambda a: a.moveJ(pL, 2.0),
             "right": lambda a: a.moveJ(pR, 2.0)})

设计原则：
    不重复 T701HT 的任何方法。要加新动作，直接在 run() 里写 lambda，
    不需要在 ArmManager 上再加一层包装。
"""

import os
import threading

from .t701_ht import T701HT, wait_for_joint_feedback, wait_for_targets

# ---------------------------------------------------------------- 配置路径
_PARAM_DIR = os.path.normpath(
    os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "T701-HT_robot_param")
)
CONFIG = {
    "left": os.path.join(_PARAM_DIR, "T701-HT_left.yaml"),
    "right": os.path.join(_PARAM_DIR, "T701-HT_right.yaml"),
}
VALID_MODES = ("left", "right", "both")

# 左臂初始位置（URDF 关节角）；右臂按 MIRROR 镜像
INIT_LEFT = [0.3, 0.0, 0.0, -1.87, 0.0, 0.0, 1.57]

def mirror_pose(left_values):
    """左臂关节角 → 右臂关节角（电机坐标下取反）。"""
    return [-v for v in left_values]


class ArmManager:
    """左右臂调度：选模式、取实例、并行执行。"""

    def __init__(self, mode="both", verbose=True):
        """
        参数:
            mode:    "left" / "right" / "both"
            verbose: 是否打印初始化过程
        """
        if mode not in VALID_MODES:
            raise ValueError(f"mode 必须是 {VALID_MODES} 之一，收到: {mode!r}")

        self.mode = mode
        self.arms = {}          # {"left": T701HT, ...}
        self.errors = {}        # 初始化失败的臂

        # 只实例化选中的臂；另一条完全不碰，不会打开它的 CAN 口
        for side in ("left", "right") if mode == "both" else (mode,):
            try:
                if verbose:
                    print(f"[ArmManager] 初始化 {side} 臂 ...")
                self.arms[side] = T701HT(CONFIG[side])
            except BaseException as exc:
                # 构造尚未完成，with 不会调用 __exit__。
                self._close_after_error()
                if not isinstance(exc, Exception):
                    raise
                raise RuntimeError(f"{side} 臂初始化失败，取消启动：{exc}") from exc

    # ------------------------------------------------------------ 访问实例
    @property
    def sides(self):
        """已初始化的臂，如 ('left',) / ('left', 'right')"""
        return tuple(self.arms)

    def __getitem__(self, side):
        """mgr['left'] → 直接拿到左臂 T701HT 实例，用它所有原生方法"""
        if side not in self.arms:
            raise KeyError(f"{side} 臂未初始化（当前: {self.sides}）")
        return self.arms[side]

    def __contains__(self, side):
        return side in self.arms

    def __iter__(self):
        return iter(self.arms.values())

    # ------------------------------------------------------------ 并行执行
    def run(self, task, **link_kwargs):
        """
        并行执行任务。每条臂一个线程。

        参数:
            task: 三种形式
                  1) callable          → 所有臂执行同一个函数，签名 fn(arm)
                  2) {"left": fn, ...} → 每条臂执行各自的函数
                  3) "方法名"          → 所有臂调用同名方法（参数用 **link_kwargs）
            **link_kwargs: 传给 task 3) 的额外参数

        返回:
            {side: 返回值 或 Exception}

        示例:
            mgr.run(lambda a: a.set_brake())
            mgr.run("Joint_Pos_Vel", pos=[0]*7, vel=[0.5]*7, iswait=True)
            mgr.run({"left": lambda a: a.moveJ(pL, 2.0),
                     "right": lambda a: a.moveJ(pR, 2.0)})
        """
        # 统一成 {side: callable}
        if isinstance(task, dict):
            jobs = task
        elif isinstance(task, str):                    # 方法名简写
            jobs = {s: (lambda a, _n=task: getattr(a, _n)(**link_kwargs))
                    for s in self.sides}
        else:                                           # 单个 callable
            jobs = {s: task for s in self.sides}

        results = {}

        def worker(side):
            fn = jobs.get(side)
            if fn is None:
                return
            try:
                results[side] = fn(self.arms[side])
            except Exception as exc:                    # 单臂异常不影响另一条
                results[side] = exc

        threads = [threading.Thread(target=worker, args=(s,), daemon=True)
                   for s in self.sides if s in jobs]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        return results

    # ------------------------------------------------------------ 常用动作
    def set_reset_zero(self):
        """所有选中臂统一预检通过后，才并行写入零点。"""
        if not self.arms:
            raise RuntimeError("调度器已关闭，无法执行置零")
        try:
            wait_for_joint_feedback(self.arms, for_zero=True)
        except (RuntimeError, TimeoutError) as error:
            raise RuntimeError(f"预检失败，全部取消置零：{error}") from error
        return self.run("motor_zero_pos_reset")

    def move_to(self, left_target, speed=0.5, tol=0.17, timeout=20.0):
        """所有臂移动到指定左臂姿态（右臂按 MIRROR 镜像），等全部到位。"""
        if not self.arms:
            raise RuntimeError("调度器已关闭，无法执行运动")
        targets = {s: (left_target if s == "left" else mirror_pose(left_target))
                   for s in self.sides}
        # 等两侧反馈齐全再并行下发，随后统一检查到位和故障。
        wait_for_joint_feedback(self.arms)
        results = self.run({s: (lambda a, t=targets[s]: a.Joint_Pos_Vel(
                    t, [speed] * a.motor_count, a.max_torque, iswait=False))
                 for s in self.sides})
        failures = [f"{side} 臂指令发送失败（{results.get(side, '无结果')}）"
                    for side in targets if results.get(side) is not True]
        if failures:
            raise RuntimeError("，".join(failures))
        reached = wait_for_targets(self.arms, targets, tol, timeout)
        pending = [side for side, ok in reached.items() if not ok]
        if pending:
            raise RuntimeError(f"{'、'.join(pending)} 臂到位超时")
        return reached

    def go_home(self, **kw):
        """所有臂回到零位。"""
        return self.move_to([0.0] * 7, **kw)

    def go_init(self, **kw):
        """所有臂移动到初始位置。"""
        return self.move_to(INIT_LEFT, **kw)

    def prepare(self, **kw):
        """标准启动流程：先回零位，再到初始位置。"""
        try:
            print("回到零位 ...")
            self.go_home(**kw)
            print("移动到初始位置 ...")
            self.go_init(**kw)
        except BaseException:
            self._close_after_error()
            raise
        print("准备完成")

    def finish(self, **kw):
        """标准收尾：回零位后制动。"""
        try:
            print("回到零位 ...")
            self.go_home(**kw)
        except BaseException:
            self._close_after_error()
            raise
        self._brake()

    # ------------------------------------------------------------ 生命周期
    def print_summary(self):
        """打印当前状态（读的是 T701HT 的实例属性）"""
        print("=" * 56)
        print(f"模式: {self.mode}   已加载: {self.sides}")
        for side, arm in self.arms.items():
            print(f"  {side:5s}: 电机 {len(arm.Motors)} 台, "
                  f"关节 {arm.motor_count} 个, "
                  f"夹爪 {'在线' if arm.has_gripper else '无'}")
        if self.errors:
            print(f"  失败: {list(self.errors)}")
        print("=" * 56)

    def _brake(self):
        results = self.run("set_brake")
        failures = []
        for side in self.sides:
            # 驱动正常返回 None，并不提供机械臂已静止的确认。
            result = results.get(side, "无结果")
            if result is not None and result is not True:
                failures.append(f"{side} 臂制动失败（{result}）")
        if failures:
            raise RuntimeError("，".join(failures))

    def close(self):
        """尝试制动所有已创建的臂，失败时也释放引用。"""
        try:
            self._brake()
        finally:
            self.arms.clear()
            self.errors.clear()

    def _close_after_error(self):
        """保留原始异常，同时报告清理阶段的制动错误。"""
        try:
            self.close()
        except Exception as error:
            print(f"[ArmManager] 退出时制动失败：{error}", flush=True)

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        if exc_type is None:
            self.close()
        else:
            self._close_after_error()
