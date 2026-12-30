"""笛卡尔阻抗力矩控制器（基于 Pinocchio 独立动力学模型）。

控制律（对齐真实 Franka Panda libfranka 1 kHz 力矩模式）:
    τ = Jᵀ ( K_p · e_x  -  K_d · (J q̇) )
      + N(q) ( K_{n,p} · (q_ref - q)  -  K_{n,d} · q̇ )
      + h(q, q̇)

其中:
  - e_x = [p_des - p; log(R_des · Rᵀ)] : 6D 任务空间位姿误差
  - K_p, K_d ∈ R^{6×6}                : 笛卡尔刚度矩阵与阻尼矩阵（随时可在线调软/调硬！）
  - N(q) = I - Jᵀ (J Jᵀ + λ²I)⁻¹ J    : 零空间投影矩阵（不干扰末端柔顺性的同时稳定肘部）
  - h(q, q̇) = C(q, q̇)q̇ + g(q)         : Pinocchio RNEA 算出的非线性补偿力矩（消除自重下垂）

关键应用场景（被动自对中抓取 Passive Self-Centering）:
  闭合夹爪时，将 XY 平移刚度 K_p[0:2] 调软（如 15 N/m）。如果视觉有几毫米偏差，
  先碰到方块的手指受到反作用力，机械臂会顺着这个力柔顺滑移，让另一根手指自然贴合，
  从而把方块“自动夹回正中间”，同时大幅降低侧向碰撞力！
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from src.control.ik import compute_pose_error
from src.model.panda_model import PandaModel


@dataclass
class ImpedanceOutput:
    """单步笛卡尔阻抗控制输出。"""

    tau: np.ndarray          # (7,) 最终裁剪后的关节力矩指令（N·m）
    tau_task: np.ndarray     # (7,) 任务空间弹簧阻尼力矩 J^T F_cmd
    tau_null: np.ndarray     # (7,) 零空间回归力矩
    tau_bias: np.ndarray     # (7,) 重力 + 科氏力前馈补偿 h(q, dq)
    wrench_cmd: np.ndarray   # (6,) 虚拟弹簧阻尼力/力矩 [F_x, F_y, F_z, M_x, M_y, M_z]
    ee_pos: np.ndarray       # (3,) 当前 TCP 位置
    ee_rot: np.ndarray       # (3, 3) 当前 TCP 旋转矩阵
    pos_err_m: float         # 当前位置误差模长（m）


class CartesianImpedanceController:
    """Franka Panda 7-DoF 笛卡尔阻抗力矩控制器（完全不依赖 MuJoCo）。"""

    # Franka Panda 硬件关节力矩上限（N·m）
    TORQUE_LIMITS = np.array([87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0], dtype=float)

    def __init__(
        self,
        robot: PandaModel,
        *,
        kp_pos: tuple[float, float, float] = (300.0, 300.0, 300.0),
        kp_rot: tuple[float, float, float] = (25.0, 25.0, 25.0),
        damping_ratio: float = 1.0,
        kn_pos: float = 8.0,
        kn_vel: float = 4.0,
        null_damping: float = 0.05,
        q_ref: np.ndarray | None = None,
    ) -> None:
        self.robot = robot
        self.damping_ratio = float(damping_ratio)
        self.kn_pos = float(kn_pos)
        self.kn_vel = float(kn_vel)
        self.null_damping = float(null_damping)
        self.q_ref = robot.q_home.copy() if q_ref is None else np.asarray(q_ref, dtype=float).reshape(7)
        self.set_stiffness(kp_pos, kp_rot)

    def set_stiffness(
        self,
        kp_pos: tuple[float, float, float],
        kp_rot: tuple[float, float, float],
    ) -> None:
        """在线调整笛卡尔刚度（N/m, N·m/rad），并自动匹配临界阻尼 K_d = 2ζ√K_p。"""
        k_diag = np.array([*kp_pos, *kp_rot], dtype=float)
        self.K_p = np.diag(k_diag)
        # 简化临界阻尼公式（工程常用经验：对平移/旋转各自按等效质量近似匹配）
        d_pos = 2.0 * self.damping_ratio * np.sqrt(np.maximum(k_diag[:3], 1.0) * 1.5)
        d_rot = 2.0 * self.damping_ratio * np.sqrt(np.maximum(k_diag[3:], 0.5) * 0.25)
        self.K_d = np.diag(np.concatenate([d_pos, d_rot]))

    def compute_torque(
        self,
        q: np.ndarray,
        dq: np.ndarray,
        pos_des: np.ndarray,
        rot_des: np.ndarray,
        *,
        vel_des: np.ndarray | None = None,
        omega_des: np.ndarray | None = None,
        gripper_width: float = 0.08,
        q_ref: np.ndarray | None = None,
    ) -> ImpedanceOutput:
        """计算单步关节力矩指令 τ（完全基于 Pinocchio 独立动力学）。"""
        q = np.asarray(q, dtype=float).reshape(7)
        dq = np.asarray(dq, dtype=float).reshape(7)
        v_des = np.zeros(3) if vel_des is None else np.asarray(vel_des, dtype=float).reshape(3)
        w_des = np.zeros(3) if omega_des is None else np.asarray(omega_des, dtype=float).reshape(3)
        q_target = self.q_ref if q_ref is None else np.asarray(q_ref, dtype=float).reshape(7)

        # 一次 Pinocchio 调用拿到 FK, J, M, h, g
        state = self.robot.compute_all(q, dq, gripper_width=gripper_width)
        J = state.J
        e_p, e_r, e_6d = compute_pose_error(pos_des, rot_des, state.pos, state.rot)

        # 当前末端 6D 速度 vs 期望速度误差
        xdot_cur = J @ dq
        xdot_des = np.concatenate([v_des, w_des])
        xdot_err = xdot_des - xdot_cur

        # 1. 笛卡尔虚拟弹簧阻尼力/力矩 F_cmd -> J^T F_cmd
        wrench_cmd = self.K_p @ e_6d + self.K_d @ xdot_err
        tau_task = J.T @ wrench_cmd

        # 2. 零空间柔顺构型保持（避免冗余关节自由漂移或肘部下垂）
        lam2 = self.null_damping ** 2
        J_pinv = J.T @ np.linalg.solve(J @ J.T + lam2 * np.eye(6), np.eye(6))
        N_T = np.eye(7) - J.T @ J_pinv.T
        tau_null = N_T @ (self.kn_pos * (q_target - q) - self.kn_vel * dq)

        # 3. 重力 + 科氏力前馈补偿（Pinocchio RNEA）
        tau_bias = state.h

        tau_raw = tau_task + tau_null + tau_bias
        tau_cmd = np.clip(tau_raw, -self.TORQUE_LIMITS, self.TORQUE_LIMITS)

        return ImpedanceOutput(
            tau=tau_cmd,
            tau_task=tau_task,
            tau_null=tau_null,
            tau_bias=tau_bias,
            wrench_cmd=wrench_cmd,
            ee_pos=state.pos,
            ee_rot=state.rot,
            pos_err_m=float(np.linalg.norm(e_p)),
        )
