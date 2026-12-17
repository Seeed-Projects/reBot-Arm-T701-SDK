#!/usr/bin/env python3
"""T701-HT V2 零位管理。选臂和读取反馈不会写入零点。"""

import time

from Lib.ArmManager import ArmManager, select_mode
from t701_ht_read_state import fetch, show


def display(mgr):
    for side, result in mgr.run(fetch).items():
        if isinstance(result, Exception):
            raise RuntimeError(f"{side}: 无法读取状态 / Read failed") from result
        show(side, *result)


def menu(mgr):
    while True:
        print("\n1 读取 / Read   2 连续读取 / Monitor   3 设置零点 / Set zero"
              "\n4 返回已保存零位 / Go home   0 退出 / Exit")
        choice = input("> ").strip()
        if choice == "0":
            return
        if choice == "1":
            display(mgr)
        elif choice == "2":
            try:
                while True:
                    display(mgr)
                    time.sleep(0.5)
            except KeyboardInterrupt:
                continue
        elif choice == "3":
            for side, result in mgr.run("set_reset_zero").items():
                print(f"{side}: 已置零 / Zero saved" if result == 0
                      else f"{side}: 置零失败 / Set zero failed: {result}")
        elif choice == "4":
            mgr.go_home()
        else:
            print("无效输入 / Invalid choice")


if __name__ == "__main__":
    with ArmManager(select_mode()) as manager:
        menu(manager)
