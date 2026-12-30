"""笛卡尔空间平滑轨迹规划模块。

包含:
  - 五次多项式时间缩放（起止点速度、加速度均为 0，消除启停冲击）
  - 旋转矩阵 / 四元数 SLERP 球面线性插值（避免欧拉角万向节锁和畸变）
  - 单段与多段笛卡尔轨迹类，供状态机与闭环控制器直接按时间 t 采样
"""

from src.planning.trajectory import (
    CartesianTrajectory,
    MultiSegmentTrajectory,
    TrajectorySample,
    linear_scaling,
    quintic_scaling,
    rot_to_quat,
    quat_to_rot,
    slerp_quat,
)

__all__ = [
    "CartesianTrajectory",
    "MultiSegmentTrajectory",
    "TrajectorySample",
    "linear_scaling",
    "quintic_scaling",
    "rot_to_quat",
    "quat_to_rot",
    "slerp_quat",
]
