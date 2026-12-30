"""Panda 正运动学与几何雅可比。

本模块只做运动学计算，不推进动力学。所有量都在世界坐标系下表达。
"""

from __future__ import annotations

import mujoco
import numpy as np


def site_pose(model: mujoco.MjModel, data: mujoco.MjData, site_id: int) -> tuple[np.ndarray, np.ndarray]:
    """读取 site 在世界系下的位置和旋转矩阵。

    返回:
        pos: (3,) 位置，单位 m
        rot: (3, 3) 旋转矩阵
    """
    pos = data.site_xpos[site_id].copy()
    rot = data.site_xmat[site_id].reshape(3, 3).copy()
    return pos, rot


def body_pose(model: mujoco.MjModel, data: mujoco.MjData, body_id: int) -> tuple[np.ndarray, np.ndarray]:
    """读取刚体在世界系下的位置和旋转矩阵。"""
    pos = data.xpos[body_id].copy()
    rot = data.xmat[body_id].reshape(3, 3).copy()
    return pos, rot


def geometric_jacobian(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    site_id: int,
    dof_ids: np.ndarray,
) -> np.ndarray:
    """计算指定 site 相对于给定自由度的几何雅可比。

    MuJoCo 的 mj_jacSite 给出:
        jacp: (3, nv) 线速度雅可比
        jacr: (3, nv) 角速度雅可比

    几何雅可比满足:
        [v; ω] = J(q) qdot

    参数:
        dof_ids: 需要抽取的速度自由度索引，臂为 7 个转动关节

    返回:
        J: (6, n) ，上 3 行是线速度，下 3 行是角速度
    """
    jacp = np.zeros((3, model.nv))
    jacr = np.zeros((3, model.nv))
    mujoco.mj_jacSite(model, data, jacp, jacr, site_id)
    jacobian = np.vstack([jacp[:, dof_ids], jacr[:, dof_ids]])
    return jacobian


def rotation_log(rot: np.ndarray) -> np.ndarray:
    """把旋转矩阵转换成等效轴角向量 θk，单位 rad。

    用于有限差分核对姿态雅可比。θ 接近 0 时直接返回 0。
    """
    cos_theta = np.clip((np.trace(rot) - 1.0) * 0.5, -1.0, 1.0)
    theta = float(np.arccos(cos_theta))
    if theta < 1e-8:
        return np.zeros(3)

    # 接近 π 时，反对称部分数值不稳定，改用对称部分提取转轴
    if np.pi - theta < 1e-6:
        axis = np.empty(3)
        axis[0] = np.sqrt(max(rot[0, 0] + 1.0, 0.0) * 0.5)
        axis[1] = np.sqrt(max(rot[1, 1] + 1.0, 0.0) * 0.5)
        axis[2] = np.sqrt(max(rot[2, 2] + 1.0, 0.0) * 0.5)
        if rot[0, 1] < 0.0:
            axis[1] = -axis[1]
        if rot[0, 2] < 0.0:
            axis[2] = -axis[2]
        axis_norm = np.linalg.norm(axis)
        if axis_norm < 1e-8:
            return np.zeros(3)
        return theta * axis / axis_norm

    skew = np.array(
        [
            rot[2, 1] - rot[1, 2],
            rot[0, 2] - rot[2, 0],
            rot[1, 0] - rot[0, 1],
        ]
    )
    return (theta / (2.0 * np.sin(theta))) * skew


def finite_difference_jacobian(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    site_id: int,
    qpos_ids: np.ndarray,
    dof_ids: np.ndarray,
    joint_ranges: np.ndarray,
    eps: float = 1e-6,
) -> np.ndarray:
    """用中心差分估计几何雅可比，专门给模块1做数值核对。

    对第 i 个关节:
        Jv[:, i] ≈ [p(q+eps) - p(q-eps)] / (2 eps)
        Jw[:, i] ≈ log( R(q+eps) R(q-eps)^T ) / (2 eps)

    若扰动后超出关节限位，自动退回单侧差分。
    """
    q_backup = data.qpos.copy()
    qvel_backup = data.qvel.copy()
    n_joint = len(qpos_ids)
    jacobian_fd = np.zeros((6, n_joint))

    def _eval_pose() -> tuple[np.ndarray, np.ndarray]:
        mujoco.mj_forward(model, data)
        return site_pose(model, data, site_id)

    try:
        for i, qpos_id in enumerate(qpos_ids):
            q_i = float(q_backup[qpos_id])
            q_min, q_max = joint_ranges[i]
            use_plus = (q_i + eps) <= q_max
            use_minus = (q_i - eps) >= q_min

            if use_plus and use_minus:
                data.qpos[:] = q_backup
                data.qpos[qpos_id] = q_i + eps
                pos_plus, rot_plus = _eval_pose()

                data.qpos[:] = q_backup
                data.qpos[qpos_id] = q_i - eps
                pos_minus, rot_minus = _eval_pose()

                jacobian_fd[0:3, i] = (pos_plus - pos_minus) / (2.0 * eps)
                jacobian_fd[3:6, i] = rotation_log(rot_plus @ rot_minus.T) / (2.0 * eps)
            elif use_plus:
                data.qpos[:] = q_backup
                pos_0, rot_0 = _eval_pose()
                data.qpos[qpos_id] = q_i + eps
                pos_plus, rot_plus = _eval_pose()
                jacobian_fd[0:3, i] = (pos_plus - pos_0) / eps
                jacobian_fd[3:6, i] = rotation_log(rot_plus @ rot_0.T) / eps
            elif use_minus:
                data.qpos[:] = q_backup
                pos_0, rot_0 = _eval_pose()
                data.qpos[qpos_id] = q_i - eps
                pos_minus, rot_minus = _eval_pose()
                jacobian_fd[0:3, i] = (pos_0 - pos_minus) / eps
                jacobian_fd[3:6, i] = rotation_log(rot_0 @ rot_minus.T) / eps
            else:
                raise RuntimeError(f"关节 {i} 当前角度 {q_i} 无法做有限差分")
    finally:
        # 核对结束后必须恢复仿真状态，避免污染后续动力学
        data.qpos[:] = q_backup
        data.qvel[:] = qvel_backup
        mujoco.mj_forward(model, data)

    return jacobian_fd
