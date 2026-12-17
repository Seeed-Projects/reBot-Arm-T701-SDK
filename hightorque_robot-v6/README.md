# HighTorque motor driver source · 6.0.3

此目录来自 OpenarmHT-A1_SDK_V2，版本见 [include/version.h](include/version.h)。T701-HT SDK 0.0.2 需要 [6.1.1 安装包](../motor_whl/)。请在独立环境中测试此处的 Python 绑定。

This source snapshot comes from OpenarmHT-A1_SDK_V2. Its [version header](include/version.h) declares 6.0.3. Keep builds separate from the T701-HT SDK 0.0.2 environment, which requires the [6.1.1 wheel](../motor_whl/).

### 编译 C++ 库及示例 / Build the C++ library and examples

在本目录中执行以下命令。编译无需连接硬件。
Run these commands from this directory. Building requires no hardware.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 4
```

[Python 绑定与 wheel 打包 / Python bindings and wheel builds](tools/python-build/README.md)

## 1. 相关链接

1. GitHub：https://github.com/HighTorque-Robotics/hightorque_robot
2. Gitee：https://gitee.com/high-torque/hightorque_robot
3. 说明文档：[doc/使用文档.md](doc/使用文档.md)

## 2. 注意事项

1. 必须使用 v6.0.0 以上版本的通信板固件。
