"""T701-HT 双臂机械臂控制库。

T701HT 提供单臂七个关节的控制、运动学和动力学接口。
TrajectoryRecorder 用于记录轨迹。

在 scripts 目录下读取左臂关节角的示例

    from Lib.ArmManager import ArmManager

    with ArmManager("left") as mgr:
        arm = mgr["left"]
        joint_pos = arm.get_current_pos()
"""

__version__ = "2.0.0"
__author__ = "HighTorque Robotics"

# 导入主要类
from .t701_ht import T701HT
from .recorder import Recorder as TrajectoryRecorder

# 导出公共API
__all__ = [
    'T701HT',
    'TrajectoryRecorder',
]
