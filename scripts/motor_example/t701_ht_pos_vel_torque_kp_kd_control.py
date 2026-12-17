#!/usr/bin/env python3
import time
import math
import os
import sys
# 将python目录添加到路径中以导入模块 / Add the Python directory to the import path.
# 从 motor_example 目录向上两层到达 T701-HT 工程目录 / Go up two levels from motor_example to the T701-HT project directory.
parent_dir = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.append(parent_dir)
sys.path.insert(0, os.path.join(parent_dir, "scripts"))
try:
    import t701_ht_can_serial_adapter as htr
except ModuleNotFoundError as exc:
    raise SystemExit("单电机示例尚未迁移至 T701-HT SDK 0.0.2 / Single-motor demo requires legacy/pre-v2.") from exc
from t701_ht_example_config import managed_motor_motion


if __name__ == "__main__":
    with managed_motor_motion() as robot:
        motors = robot.get_motors()

        cnt = 0

        print(f"控制电机数 / Motors under control: {len(motors)}")

        while True:
            # 打印所有电机状态 / Print all motor states.
            if(cnt% 100 == 0):
                for motor in motors:
                    state = motor.get_current_motor_state()
                    print(f"电机状态 / Motor status [ID {motor.get_motor_id()}]:")
                    print(f"  位置 / Position: {state.position:.4f} rad ({htr.rad_to_deg(state.position):.2f} deg)")
                    print(f"  速度 / Velocity: {state.velocity:.4f} rad/s")
                    print(f"  力矩 / Torque: {state.torque:.4f} Nm")
                    print(f"  模式 / Mode: {state.mode}")
                    print(f"  故障码 / Fault code: 0x{state.fault:02X}")
                print("-" * 40)
            cnt += 1

            for motor in motors:
                # 设置目标位置为正弦波变化 / Set the target position to follow a sine wave.
                t = time.time()
                pos = 1.0 * math.pi * math.sin(2.0 * math.pi * 0.1 * t)  # 0.1 Hz, 幅值1.0 rad / 0.1 Hz, 1.0 rad amplitude
                vel = 0.2 * math.pi * math.pi * math.cos(2.0 * math.pi * 0.1 * t)  # 目标速度为位置导数 / Target velocity is the derivative of position.
                motor.pos_vel_tqe_kp_kd(pos, vel, 0.0, 2, 0.5)
            robot.motor_send_cmd()
        
            time.sleep(0.001)

