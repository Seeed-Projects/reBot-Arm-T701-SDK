# 项目规则

- SDK 更新统一提交到 `Seeed-Projects/reBot-Arm-T701-SDK`，默认远端 `origin` 指向该仓库。
- main 使用 OpenarmHT-A1_SDK_V2、hightorque_robot 6.1.1 和 V2 模型。旧版存档于 legacy/pre-v2，不引入旧串口适配或 1.x 驱动兼容层。
- 产品名 T701-HT，机械臂类 Lib.t701_ht.T701HT，公开脚本使用 t701_ht_ 前缀。以中英文 README 和测试中的入口为准。单电机 MIT 独立示例另行迁移。
- 保持选臂和显式置零菜单。公开关节向量使用电机坐标，仅在模型边界应用 joint_signs。不要重复转换。
- 保持 README 简短，提供必要步骤和可执行命令。离线检查用 `python -I tests/test_v2_offline.py`，不初始化通信板。
