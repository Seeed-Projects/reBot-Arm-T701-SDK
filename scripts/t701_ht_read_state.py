#!/usr/bin/env python3
"""双臂/单臂状态读取：1=左臂  2=右臂  3=双臂"""

import sys
import time

from Lib.ArmManager import ArmManager

NO_FEEDBACK = 999.0     # 从未收到电机反馈时 SDK 填的哨兵值


def fetch(arm, timeout=1.0, poll=0.05):
    """请求状态并等待每个关节收到新反馈。"""
    t0 = time.monotonic()
    previous = [s.num for s in arm.get_current_state()]
    seen = set()
    states = []
    while True:
        arm.send_get_motor_state_cmd()
        time.sleep(poll)
        states = arm.get_current_state()
        seen.update(i for i, (s, old) in enumerate(zip(states, previous)) if s.num != old)
        previous = [s.num for s in states]
        if len(states) == arm.motor_count and len(seen) == arm.motor_count:
            break
        if time.monotonic() - t0 >= timeout:
            break
    stale = set(range(arm.motor_count)) - seen
    return states, arm.get_current_state_gripper() if arm.has_gripper else None, stale


def show(side, states, grip, stale):
    print(f"\n{'='*60}\n{side} 臂 状态\n{'='*60}")
    offline = 0
    for i, s in enumerate(states):
        bad = abs(s.position - NO_FEEDBACK) < 1e-3 or i in stale
        offline += bad
        print(f"关节{i+1}: 位置={s.position:8.3f} rad, "
              f"速度={s.velocity:7.3f} rad/s, 力矩={s.torque:7.3f}"
              f"{'   <-- 无反馈' if bad else ''}")
    if grip is not None:
        print(f"夹爪:   位置={grip.position:8.3f} rad, "
              f"速度={grip.velocity:7.3f} rad/s")
    if offline:
        print(f"\n⚠ {offline} 个电机无反馈")


def main():
    choice = input("选择臂（1=左 2=右 3=双臂）：").strip()
    mode = {"1": "left", "2": "right", "3": "both"}.get(choice)
    if mode is None:
        sys.exit("无效输入")

    with ArmManager(mode) as mgr:
        mgr.print_summary()
        try:
            while True:
                data = mgr.run(fetch)                     # 各臂并行刷新
                for side, item in data.items():
                    if isinstance(item, Exception):
                        print(f"\n{side} 臂读取失败: {item}")
                    else:
                        show(side, *item)
                time.sleep(0.002)
        except KeyboardInterrupt:
            print("\n\n程序被中断")


if __name__ == "__main__":
    main()
