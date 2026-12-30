"""控制算法模块：阻尼最小二乘（DLS）迭代逆运动学与 OSQP 任务空间 QP 速度控制器。

本模块完全不依赖 MuJoCo，只依赖独立的 PandaModel（Pinocchio）。
"""

from src.control.ik import IKResult, compute_pose_error, solve_ik_dls
from src.control.qp_controller import QPVelocityController, QPStepResult

__all__ = [
    "IKResult",
    "compute_pose_error",
    "solve_ik_dls",
    "QPVelocityController",
    "QPStepResult",
]
