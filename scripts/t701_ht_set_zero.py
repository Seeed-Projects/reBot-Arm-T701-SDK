#!/usr/bin/env python3
"""将当前位置写为电机零点，然后实时显示状态验证。

1=左臂  2=右臂  3=双臂。执行前机械臂必须在标准零位。
"""

import sys
import time

from Lib.ArmManager import ArmManager


def show(side, arm):
    arm.send_get_motor_state_cmd()
    states = arm.get_current_state()

    print(f"\n{'='*50}\n{side} 臂 状态\n{'='*50}")
    for i, s in enumerate(states):
        print(f"关节{i+1}: 位置={s.position:7.3f} rad, 速度={s.velocity:7.3f} rad/s")
    if arm.has_gripper:
        g = arm.get_current_state_gripper()
        print(f"夹爪:   位置={g.position:7.3f} rad, 速度={g.velocity:7.3f} rad/s")


def main():
    mode = {"1": "left", "2": "right", "3": "both"}.get(
        input("选择臂（1=左 2=右 3=双臂）：").strip())
    if mode is None:
        sys.exit("无效输入")

    with ArmManager(mode) as mgr:
        # 任一侧未就绪时，不得让另一侧先写入。
        for side in mgr.sides:
            try:
                mgr[side].check_zero_ready()
            except Exception as error:
                raise RuntimeError(f"{side} 臂预检失败，全部取消置零：{error}") from error
        results = mgr.run("set_reset_zero")
        failed = []
        for side in mgr.sides:
            result = results.get(side)
            if result == 0 and result is not False:
                print(f"{side} 臂已置零")
            else:
                failed.append(f"{side} 臂置零失败（{result}）")
        if failed:
            raise RuntimeError("，".join(failed) + "，请核对各臂实际零点")

        time.sleep(1)
        try:
            while True:
                for side in mgr.sides:
                    show(side, mgr[side])
                time.sleep(0.5)
        except KeyboardInterrupt:
            print("\n\n程序被中断")


if __name__ == "__main__":
    main()
