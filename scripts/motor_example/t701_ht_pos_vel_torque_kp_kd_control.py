#!/usr/bin/env python3
"""独立单电机测试。±π rad 的正弦运动不适用于装配好的机械臂。"""

import math
import time

from t701_ht_example_config import managed_motor_motion


if __name__ == "__main__":
    with managed_motor_motion() as robot:
        motors = robot.motors

        cnt = 0

        print(f"控制电机数 / Motors under control: {len(motors)}")

        while True:
            # 打印所有电机状态 / Print all motor states.
            if cnt % 100 == 0:
                for motor in motors:
                    state = motor.get_motor_state()
                    print(f"电机状态 / Motor status [ID {motor.get_id()}]:")
                    print(f"  位置 / Position: {state.position:.4f} rad ({math.degrees(state.position):.2f} deg)")
                    print(f"  速度 / Velocity: {state.velocity:.4f} rad/s")
                    print(f"  力矩 / Torque: {state.torque:.4f} Nm")
                    print(f"  模式 / Mode: {state.mode}")
                    print(f"  故障码 / Fault code: 0x{state.fault:02X}")
                print("-" * 40)
            cnt += 1

            for motor in motors:
                # 设置目标位置为正弦波变化 / Set the target position to follow a sine wave.
                t = time.time()
                pos = 1.0 * math.pi * math.sin(2.0 * math.pi * 0.1 * t)  # 0.1 Hz, 幅值 π rad / 0.1 Hz, π rad amplitude
                vel = 0.2 * math.pi * math.pi * math.cos(2.0 * math.pi * 0.1 * t)  # 目标速度为位置导数 / Target velocity is the derivative of position.
                motor.pos_vel_tqe_kp_kd(pos, vel, 0.0, 2, 0.5)
            robot.send()

            time.sleep(0.001)
