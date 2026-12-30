"""阻尼最小二乘（DLS）迭代逆运动学，支持 7 自由度零空间姿态优化与关节软限位。

核心思想:
  1. 给定目标位姿 (p_des, R_des)，用几何雅可比把“末端位姿误差 e”映射为“关节角微调量 dq”；
  2. 普通伪逆在奇异点附近会让奇异值 σ → 0、关节速度爆炸；
     DLS 通过加阻尼项 λ²I 构造 J^T (J J^T + λ² I)^{-1}，在奇异点处平滑牺牲一点跟踪速度以换取安全性；
  3. 7 自由度机械臂多出 1 个自由度，利用零空间投影 N = I - J^# J，在不影响末端位姿的前提下，
     让机械臂肘部尽量贴近舒适构型 q_ref（通常是 home）。
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from src.model.panda_model import PandaModel
from src.sim.kinematics import rotation_log


@dataclass
class IKResult:
    """迭代逆运动学求解结果。"""

    q: np.ndarray                 # (7,) 求得的关节角（rad）
    converged: bool               # 是否同时满足位置与姿态阈值
    iters: int                    # 实际迭代次数
    pos_err_m: float              # 最终位置误差模长（m）
    rot_err_deg: float            # 最终姿态误差等效轴角模长（deg）
    pos_history: list[float]      # 每步位置误差历史（m）
    rot_history: list[float]      # 每步姿态误差历史（deg）
    max_step_norm: float          # 求解过程中出现的最大单步 |dq| 范数（rad）
    nullspace_dist: float         # 最终构型与参考构型 q_ref 的距离 ||q - q_ref||
    used_damping: float           # 实际使用的基准阻尼系数 λ


def compute_pose_error(
    pos_des: np.ndarray,
    rot_des: np.ndarray,
    pos_cur: np.ndarray,
    rot_cur: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """计算世界坐标系下的 6D 位姿误差 e = [e_p; e_R]。

    为什么姿态误差不能直接写 R_des - R_cur？
      旋转矩阵属于非欧流形 SO(3)，直接相减的结果既不是旋转矩阵，也不是角速度方向。
      正确做法是先算相对旋转 R_err = R_des @ R_cur^T，再通过李代数对数映射
      e_R = log(R_err) = θ·k（等效轴角向量，单位 rad），它直接指向“从当前姿态转到目标姿态”
      的最短旋转轴，大小就是旋转角度 θ。
    """
    e_p = np.asarray(pos_des, dtype=float).reshape(3) - np.asarray(pos_cur, dtype=float).reshape(3)
    r_err = np.asarray(rot_des, dtype=float).reshape(3, 3) @ np.asarray(rot_cur, dtype=float).reshape(3, 3).T
    e_r = rotation_log(r_err)
    return e_p, e_r, np.concatenate([e_p, e_r])


def damped_pinv(J: np.ndarray, damping: float) -> np.ndarray:
    """计算 6x7 雅可比的阻尼最小二乘伪逆: J_dls = J^T (J J^T + λ² I)^{-1}。

    当 damping == 0 时退化为普通 Moore-Penrose 伪逆（仅用于对比实验）。
    """
    if damping <= 0.0:
        return np.linalg.pinv(J)
    lam2 = float(damping) ** 2
    jjt = J @ J.T
    return J.T @ np.linalg.solve(jjt + lam2 * np.eye(J.shape[0]), np.eye(J.shape[0]))


def solve_ik_dls(
    robot: PandaModel,
    pos_des: np.ndarray,
    rot_des: np.ndarray,
    q_init: np.ndarray | None = None,
    *,
    damping: float = 0.05,
    adaptive_damping: bool = True,
    sigma_threshold: float = 0.05,
    pos_tol: float = 1e-4,
    rot_tol_deg: float = 0.1,
    max_iters: int = 200,
    step_scale: float = 0.8,
    max_joint_step: float = 0.15,
    use_nullspace: bool = True,
    nullspace_gain: float = 0.15,
    q_ref: np.ndarray | None = None,
    joint_margin: float = 0.02,
    gripper_width: float = 0.08,
) -> IKResult:
    """用阻尼最小二乘（DLS）求解 Franka Panda 7-DoF 逆运动学。

    参数:
        robot:            独立的 Pinocchio 模型层
        pos_des, rot_des: 目标 TCP 位置 (3,) 与旋转矩阵 (3, 3)
        q_init:           初始关节角 (7,)，默认为 robot.q_home
        damping:          基准阻尼系数 λ（设为 0 且关闭 adaptive 时退化为普通伪逆）
        adaptive_damping: 是否按最小奇异值 σ_min 自适应增大阻尼（远离奇异时省阻尼、精度高）
        sigma_threshold:  触发自适应阻尼的最小奇异值阈值
        pos_tol:          位置收敛阈值（m），默认 0.1 mm
        rot_tol_deg:      姿态收敛阈值（deg），默认 0.1°
        max_iters:        最大迭代次数
        step_scale:       误差步长缩放系数（类似学习率，防止一步跨太大震荡）
        max_joint_step:   单步关节最大变化量（rad），防止接近奇异时跳变
        use_nullspace:    是否启用 7-DoF 零空间构型保持
        nullspace_gain:   零空间回归增益
        q_ref:            零空间参考舒适构型，默认 robot.q_home
        joint_margin:     关节软限位内缩余量（rad）
    """
    q = robot.q_home.copy() if q_init is None else np.asarray(q_init, dtype=float).reshape(7).copy()
    q_ref_vec = robot.q_home.copy() if q_ref is None else np.asarray(q_ref, dtype=float).reshape(7).copy()
    q_lo = robot.q_min + joint_margin
    q_hi = robot.q_max - joint_margin
    q = np.clip(q, q_lo, q_hi)

    pos_history: list[float] = []
    rot_history: list[float] = []
    max_step_norm = 0.0
    converged = False
    iters_done = 0

    for k in range(max_iters):
        pos_cur, rot_cur, J = robot.fk_and_jacobian(q, gripper_width=gripper_width)
        e_p, e_r, e_6d = compute_pose_error(pos_des, rot_des, pos_cur, rot_cur)

        pos_err = float(np.linalg.norm(e_p))
        rot_err_deg = float(np.degrees(np.linalg.norm(e_r)))
        pos_history.append(pos_err)
        rot_history.append(rot_err_deg)

        if pos_err <= pos_tol and rot_err_deg <= rot_tol_deg:
            converged = True
            iters_done = k
            break

        # 自适应阻尼：只有当最小奇异值接近 0（靠近奇异姿态）时才把 λ 拉大
        lam = float(damping)
        if adaptive_damping and damping > 0.0:
            s_vals = np.linalg.svd(J, compute_uv=False)
            sigma_min = float(s_vals[-1])
            if sigma_min < sigma_threshold:
                ratio = sigma_min / sigma_threshold
                lam = float(damping) * np.sqrt(max(1.0 - ratio * ratio, 0.0)) + 1e-3
            else:
                lam = 1e-3

        J_dls = damped_pinv(J, lam)
        dq = step_scale * (J_dls @ e_6d)

        # 7-DoF 零空间优化：N = I - J_dls @ J，在理论上几乎不干扰末端位姿的前提下把关节拉向 q_ref
        if use_nullspace:
            N = np.eye(7) - J_dls @ J
            dq_null = nullspace_gain * (q_ref_vec - q)
            dq = dq + N @ dq_null

        # 单步关节限幅，确保数值稳定、避免突变
        max_abs = float(np.max(np.abs(dq)))
        if max_abs > max_joint_step:
            dq = dq * (max_joint_step / max_abs)

        max_step_norm = max(max_step_norm, float(np.linalg.norm(dq)))
        q = np.clip(q + dq, q_lo, q_hi)
        iters_done = k + 1

    # 若循环跑满，补充最后一次真实误差
    if not converged:
        pos_cur, rot_cur, _ = robot.fk_and_jacobian(q, gripper_width=gripper_width)
        e_p, e_r, _ = compute_pose_error(pos_des, rot_des, pos_cur, rot_cur)
        pos_err = float(np.linalg.norm(e_p))
        rot_err_deg = float(np.degrees(np.linalg.norm(e_r)))
    else:
        pos_err = pos_history[-1]
        rot_err_deg = rot_history[-1]

    return IKResult(
        q=q,
        converged=converged,
        iters=iters_done,
        pos_err_m=pos_err,
        rot_err_deg=rot_err_deg,
        pos_history=pos_history,
        rot_history=rot_history,
        max_step_norm=max_step_norm,
        nullspace_dist=float(np.linalg.norm(q - q_ref_vec)),
        used_damping=float(damping),
    )
