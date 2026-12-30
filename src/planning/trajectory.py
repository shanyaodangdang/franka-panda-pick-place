"""笛卡尔空间平滑轨迹规划：五次多项式位置插值 + 四元数 SLERP 姿态插值。

为什么不能直接用匀速直线？
----------------------------
匀速直线在 t = 0 瞬间速度从 0 跳到 V，在 t = T 瞬间从 V 砸回 0，
理论加速度是无穷大（尖峰冲击）！在真机上会导致电机啸叫、齿轮磨损、
物体晃飞，甚至触发关节力矩/加速度过载保护。

五次多项式时间缩放 s(τ) ∈ [0, 1]（τ = t / T）：
    s(τ)   = 10 τ³ - 15 τ⁴ + 6 τ⁵
    s'(τ)  = 30 τ² - 60 τ³ + 30 τ⁴      -> τ=0,1 时均为 0（速度连续）
    s''(τ) = 60 τ  - 180 τ² + 120 τ³    -> τ=0,1 时均为 0（加速度连续）

姿态插值为什么用四元数 SLERP？
------------------------------
  - 旋转矩阵直接线性插值 (1-s)R0 + sR1 会破坏正交性，不再是合法旋转；
  - 欧拉角（RPY）插值存在万向节锁，且路径绕远路、速度不均匀；
  - 四元数 SLERP（球面线性插值）沿着 SO(3) 上最短的测地线匀速转动，
    再结合五次多项式时间缩放 s(t)，即可获得平滑且物理合法的 6D 姿态轨迹。
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from src.sim.kinematics import rotation_log


@dataclass
class TrajectorySample:
    """某一时刻 t 采样的期望笛卡尔状态。"""

    t: float             # 当前时间 (s)
    pos: np.ndarray      # (3,) 期望位置 p_d(t) (m)
    vel: np.ndarray      # (3,) 期望线速度 v_d(t) (m/s)
    acc: np.ndarray      # (3,) 期望线加速度 a_d(t) (m/s^2)
    rot: np.ndarray      # (3, 3) 期望旋转矩阵 R_d(t) ∈ SO(3)
    omega: np.ndarray    # (3,) 期望角速度 ω_d(t) (rad/s，世界系)
    alpha: np.ndarray    # (3,) 期望角加速度 α_d(t) (rad/s^2，世界系)


def linear_scaling(t: float, duration: float) -> tuple[float, float, float]:
    """匀速直线时间缩放（仅用于对比实验），返回 (s, ds/dt, d2s/dt2)。"""
    T = float(duration)
    if T <= 0.0:
        return 1.0, 0.0, 0.0
    if t <= 0.0:
        return 0.0, 0.0, 0.0
    if t >= T:
        return 1.0, 0.0, 0.0
    tau = float(t) / T
    return tau, 1.0 / T, 0.0


def quintic_scaling(t: float, duration: float) -> tuple[float, float, float]:
    """五次多项式时间缩放，满足起止点一阶、二阶导数均为 0。

    返回:
        s:    无量纲进度 ∈ [0, 1]
        ds:   进度速度 ds/dt (1/s)
        dds:  进度加速度 d²s/dt² (1/s²)
    """
    T = float(duration)
    if T <= 0.0:
        return 1.0, 0.0, 0.0
    if t <= 0.0:
        return 0.0, 0.0, 0.0
    if t >= T:
        return 1.0, 0.0, 0.0

    tau = float(t) / T
    t2 = tau * tau
    t3 = t2 * tau
    t4 = t3 * tau
    t5 = t4 * tau

    s = 10.0 * t3 - 15.0 * t4 + 6.0 * t5
    ds_dtau = 30.0 * t2 - 60.0 * t3 + 30.0 * t4
    dds_dtau2 = 60.0 * tau - 180.0 * t2 + 120.0 * t3

    return float(s), float(ds_dtau / T), float(dds_dtau2 / (T * T))


def rot_to_quat(rot: np.ndarray) -> np.ndarray:
    """将 3×3 旋转矩阵转换为单位四元数 [w, x, y, z]（与 MuJoCo 顺序一致）。"""
    R = np.asarray(rot, dtype=float).reshape(3, 3)
    tr = float(np.trace(R))
    if tr > 0.0:
        s = np.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([w, x, y, z], dtype=float)
    return q / np.linalg.norm(q)


def quat_to_rot(quat: np.ndarray) -> np.ndarray:
    """将单位四元数 [w, x, y, z] 转换为 3×3 正交旋转矩阵。"""
    q = np.asarray(quat, dtype=float).reshape(4)
    q = q / np.linalg.norm(q)
    w, x, y, z = q
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=float,
    )


def slerp_quat(q0: np.ndarray, q1: np.ndarray, s: float) -> np.ndarray:
    """四元数球面线性插值（SLERP），自动处理双重覆盖最短路径。"""
    q0 = np.asarray(q0, dtype=float).reshape(4)
    q1 = np.asarray(q1, dtype=float).reshape(4)
    q0 = q0 / np.linalg.norm(q0)
    q1 = q1 / np.linalg.norm(q1)

    s = float(np.clip(s, 0.0, 1.0))
    dot = float(np.dot(q0, q1))

    # 关键坑：q 与 -q 表示同一个三维姿态！
    # 若点积为负，说明走的是 >180° 的远路，必须把 q1 取反走最短路径。
    if dot < 0.0:
        q1 = -q1
        dot = -dot

    dot = float(np.clip(dot, -1.0, 1.0))
    # 夹角极小时退化为线性插值并归一化，避免 sin(theta) 除零
    if dot > 0.999995:
        q_out = (1.0 - s) * q0 + s * q1
        return q_out / np.linalg.norm(q_out)

    theta = float(np.arccos(dot))
    sin_theta = float(np.sin(theta))
    w0 = np.sin((1.0 - s) * theta) / sin_theta
    w1 = np.sin(s * theta) / sin_theta
    q_out = w0 * q0 + w1 * q1
    return q_out / np.linalg.norm(q_out)


class CartesianTrajectory:
    """单段笛卡尔空间平滑点到点轨迹（位置线性路径 + 姿态 SLERP + 时间缩放）。"""

    def __init__(
        self,
        pos_start: np.ndarray,
        rot_start: np.ndarray,
        pos_goal: np.ndarray,
        rot_goal: np.ndarray,
        duration: float,
        *,
        mode: str = "quintic",
    ) -> None:
        if mode not in ("quintic", "linear"):
            raise ValueError(f"不支持的时间缩放模式: {mode}")
        if duration <= 0.0:
            raise ValueError("轨迹持续时间 duration 必须大于 0")

        self.pos_start = np.asarray(pos_start, dtype=float).reshape(3).copy()
        self.rot_start = np.asarray(rot_start, dtype=float).reshape(3, 3).copy()
        self.pos_goal = np.asarray(pos_goal, dtype=float).reshape(3).copy()
        self.rot_goal = np.asarray(rot_goal, dtype=float).reshape(3, 3).copy()
        self.duration = float(duration)
        self.mode = mode

        self.delta_p = self.pos_goal - self.pos_start
        self.q_start = rot_to_quat(self.rot_start)
        self.q_goal = rot_to_quat(self.rot_goal)

        # 相对旋转轴角向量 (世界系)，用于精确解析角速度 ω(t) = ds/dt * (θk)
        self.rot_vec = rotation_log(self.rot_goal @ self.rot_start.T)

    def _scaling(self, t: float) -> tuple[float, float, float]:
        if self.mode == "quintic":
            return quintic_scaling(t, self.duration)
        return linear_scaling(t, self.duration)

    def sample(self, t: float) -> TrajectorySample:
        """采样时刻 t ∈ [0, duration] 处的期望位姿、速度与加速度。"""
        s, ds, dds = self._scaling(t)
        pos = self.pos_start + s * self.delta_p
        vel = ds * self.delta_p
        acc = dds * self.delta_p

        q_cur = slerp_quat(self.q_start, self.q_goal, s)
        rot = quat_to_rot(q_cur)
        omega = ds * self.rot_vec
        alpha = dds * self.rot_vec

        return TrajectorySample(
            t=float(np.clip(t, 0.0, self.duration)),
            pos=pos,
            vel=vel,
            acc=acc,
            rot=rot,
            omega=omega,
            alpha=alpha,
        )

    def is_finished(self, t: float) -> bool:
        return float(t) >= self.duration


class MultiSegmentTrajectory:
    """多段串联笛卡尔轨迹（供 Pick-and-Place 多阶段任务使用）。"""

    def __init__(self, segments: list[CartesianTrajectory]) -> None:
        if not segments:
            raise ValueError("segments 不能为空")
        self.segments = segments
        self.t_bounds = [0.0]
        for seg in segments:
            self.t_bounds.append(self.t_bounds[-1] + seg.duration)
        self.total_duration = float(self.t_bounds[-1])

    def sample(self, t: float) -> TrajectorySample:
        t_clamped = float(np.clip(t, 0.0, self.total_duration))
        for i, seg in enumerate(self.segments):
            t0, t1 = self.t_bounds[i], self.t_bounds[i + 1]
            if t_clamped <= t1 or i == len(self.segments) - 1:
                local = seg.sample(t_clamped - t0)
                local.t = t_clamped
                return local
        return self.segments[-1].sample(self.segments[-1].duration)
