# T701-HT SDK

[English](README.md)

以下命令以 Ubuntu 22.04（x86_64）和 Python 3.10 为例。请在包含 `motor_whl/`、`requirements.txt` 和 `scripts/` 的 SDK 根目录运行。

## 1. 安装环境

未安装 Conda 时，先安装 Miniforge。

```bash
wget "https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-$(uname)-$(uname -m).sh"
bash Miniforge3-$(uname)-$(uname -m).sh
```

初始化 Conda 后打开新终端，回到 SDK 根目录。**仅在首次创建环境时执行下行命令。**

```bash
conda create -n t701-ht python=3.10 pip
```

已有 Python 3.10 环境 `t701-ht` 可从这里开始。激活后，按 CPU 架构安装仓库中的 Linux 驱动包（`x86_64` 或 `aarch64`）及依赖。

```bash
conda activate t701-ht
python -I -m pip install "./motor_whl/hightorque_robot-6.1.1-cp310-cp310-linux_$(uname -m).whl"
python -I -m pip install -r requirements.txt
```

无需连接机械臂。检查依赖、驱动版本和默认 URDF，预期输出为 `hightorque-robot 6.1.1, URDF nq=14`。

```bash
python -I -m pip check
python -I - <<'PYTHON'
from importlib.metadata import version
import hightorque_robot, numpy, osqp, pinocchio, scipy, yaml

driver = version("hightorque-robot")
if driver != "6.1.1":
    raise SystemExit(f"Expected hightorque-robot 6.1.1, got {driver}")
model = pinocchio.buildModelFromUrdf("T701-HT_URDF/urdf/T701-HT.urdf")
print(f"hightorque-robot {driver}, URDF nq={model.nq}")
PYTHON
```

现有示例使用 [T701-HT.urdf](T701-HT_URDF/urdf/T701-HT.urdf)。独立的 [T701-HT-gripper.urdf](T701-HT_URDF/urdf/T701-HT-gripper.urdf) 包含可动夹指，可用于可视化和离线建模。

## 2. 检查连接

1. 接上电源。

   ![电源接线图](images/power-connection.jpg)

2. 按下圆形开关开机。
3. 用 USB 数据线连接电脑和主板的 Type-C 接口。

   ![主板 Type-C 接线图](images/type-c-mainboard.jpg)

左臂接 CAN1，右臂接 CAN2。[通信板固件](hightorque_robot-v6.1.1/README.md)须为 **6.0.0 或更高版本**。以下命令只查询系统设备信息，不打开串口。查找厂商 ID `caf1`、产品 ID `ffff` 对应的 `DEVNAME`。

```bash
for port in /dev/ttyACM* /dev/ttyUSB*; do
    [ -c "$port" ] || continue
    udevadm info --query=property --name="$port" | grep -E '^(DEVNAME|ID_VENDOR_ID|ID_MODEL_ID|ID_SERIAL_SHORT|ID_USB_INTERFACE_NUM)='
done
```

若没有匹配项，请检查供电与 USB 数据线。驱动按匹配串口的枚举顺序分配 `canport_id`，左臂用第 1 个，右臂用第 2 个。即使只测右臂，也要能枚举到第 2 个匹配串口。驱动不按 USB 序列号绑定，多板或重新插拔后顺序可能改变。

在 Ubuntu 上，若提示串口权限不足，请检查当前用户是否通过 `dialout` 组获得该设备的读写权限。

## 3. 读取状态

**此步骤会打开串口，退出时请求制动。** 输入 `1`、`2` 或 `3` 选择左臂、右臂或双臂。核对启动日志中的 `[CanPort1] serial ->` 和 `[CanPort2] serial ->` 与上一步的设备路径，确认所选臂的关节和夹爪反馈持续更新。按 `Ctrl+C` 退出。映射不符或出现“无反馈”时，先排查连接，暂停置零和运动测试。

```bash
python scripts/t701_ht_read_state.py
```

## 4. 设置零点

![T701-HT 零点姿态](images/base_joint.png)

先按上图摆好关节和夹爪的标准零位。输入 `1` 选左臂、`2` 选右臂或 `3` 选双臂。**按回车后，脚本立即尝试将当前位置写为零点，无二次确认。** 双臂分别置零，一侧失败时另一侧仍可能成功。查看每侧的置零结果和实时状态，按 `Ctrl+C` 退出。

```bash
python scripts/t701_ht_set_zero.py
```

## 5. 运行示例

确认关节零点，取下负载并清空机械臂的活动范围。首次运行时选单臂。先进入 `scripts` 目录，运行后输入 `1`、`2` 或 `3` 选择左臂、右臂或双臂。

```bash
cd scripts
```

### 重力补偿

**选臂并通过启动反馈检查后，脚本立即下发力矩。** 脚本用 `joint_signs` 将电机角转为 URDF 关节角，再将模型重力矩转回电机坐标并限幅。真机运行前请核对电机与 URDF 的关节正方向和力矩方向。

示例以 MIT 力矩前馈施加 `G(q)`，减轻手动移动机械臂时的负担。关节 `Kp`、`Kd` 和夹爪力矩均为零。启动和退出时托住机械臂。

```bash
python t701_ht_gravity_compensation.py
```

示例按配置限制关节力矩。按 `Ctrl+C` 退出时发送制动指令。更多例程见 [T701-HT 与 Pinocchio](README_Pinocchio_CN.md)。

## 6. VR 遥操作

按 [VR 启动说明](README_VR_CN.md) 配置 USB 或 WiFi 串流，再运行 `scripts/t701_ht_vr_dual_cartesian_qp_control.py`。该入口直接控制双臂；启动前停止 Verify，清空机械臂活动范围。

许可见 [LICENSE](LICENSE)。
