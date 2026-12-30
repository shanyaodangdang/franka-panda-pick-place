"""笛卡尔导纳控制器（Admittance Control，适配位置模式机械臂 + 外力/力矩传感器）。

与阻抗控制（Impedance）的对偶关系:
  - 阻抗控制（模块 7）：输入位置偏差 -> 输出力矩 τ（需底层力矩模式）
  - 导纳控制（本模块）：输入外力 F_ext -> 输出位置修正 x_c（只需底层位置模式 + 力传感器！）

离散化核心方程:
    M_d · ẍ_c  +  B_d · ẋ_c  +  K_d · x_c  =  F_ext
    ⇒ ẍ_c = M_d⁻¹ ( F_ext - B_d · ẋ_c - K_d · x_c )
    ⇒ ẋ_c ← ẋ_c + ẍ_c · dt ,   x_c ← x_c + ẋ_c · dt
    ⇒ p_cmd = p_des + x_c   （直接喂给现有的 OSQP 位置/速度控制器执行！）
"""

from __future__ import annotations

import numpy as np


class CartesianAdmittanceController:
    """3-DoF 平移 + 可选 Yaw 旋转导纳外环（输出柔顺修正后的期望位姿）。"""

    def __init__(
        self,
        *,
        mass: tuple[float, float, float] = (2.0, 2.0, 2.0),
        stiffness: tuple[float, float, float] = (120.0, 120.0, 120.0),
        damping_ratio: float = 1.0,
        max_offset_m: float = 0.15,
    ) -> None:
        self.M_d = np.asarray(mass, dtype=float).reshape(3)
        self.K_d = np.asarray(stiffness, dtype=float).reshape(3)
        self.B_d = 2.0 * float(damping_ratio) * np.sqrt(self.M_d * self.K_d)
        self.max_offset_m = float(max_offset_m)
        self.reset()

    def reset(self) -> None:
        """清零导纳柔顺偏移状态。"""
        self.x_c = np.zeros(3, dtype=float)
        self.v_c = np.zeros(3, dtype=float)

    def update(
        self,
        f_ext_world: np.ndarray,
        dt: float,
    ) -> tuple[np.ndarray, np.ndarray]:
        """根据实测外力 F_ext（世界系，N），推进一次导纳方程并返回 (x_c, v_c)。"""
        f_ext = np.asarray(f_ext_world, dtype=float).reshape(3)
        acc_c = (f_ext - self.B_d * self.v_c - self.K_d * self.x_c) / self.M_d
        self.v_c = self.v_c + acc_c * float(dt)
        self.x_c = np.clip(self.x_c + self.v_c * float(dt), -self.max_offset_m, self.max_offset_m)
        return self.x_c.copy(), self.v_c.copy()
