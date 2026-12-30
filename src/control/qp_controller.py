"""基于 OSQP 的任务空间二次规划（QP）速度控制器。

为什么上海机器人公司（智元、上海 AI Lab 等）面试很看重 QP 控制器？
-----------------------------------------------------------------
普通伪逆 / DLS 只能做“先算出来、超限了再强行 clip（裁剪）”，裁剪后末端方向往往就歪了。
而 QP（Quadratic Programming，二次规划）把【主任务 + 辅助任务 + 安全红线】写进同一个优化问题，
由求解器在满足所有硬约束的前提下，找出“全局最优”的关节速度 q̇：

    min_{q̇}   1/2 * || J(q) q̇ - v_cmd ||²_{W_task}
            + 1/2 * λ_d * || q̇ ||²
            + 1/2 * w_posture * || q̇ - k_p_posture (q_ref - q) ||²

    s.t.     q̇_lower(q)  <=  q̇  <=  q̇_upper(q)

其中不等式约束同时包含了：
  1. 关节最大速度限制：  -dq_max <= q̇ <= dq_max
  2. 关节位置软限位（Control Barrier 式线性前瞻约束）：
        (q_min + margin - q) / dt_barrier  <=  q̇  <=  (q_max - margin - q) / dt_barrier
     当某个关节快撞到限位时，QP 会自动提前减速，并把运动分配给其它有余量的关节，
     从而尽量保住末端轨迹不偏离！
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import osqp
from scipy import sparse

from src.model.panda_model import PandaModel


@dataclass
class QPStepResult:
    """单步 QP 速度求解结果。"""

    dq_cmd: np.ndarray        # (7,) 最优关节速度指令（rad/s）
    status: str               # OSQP 求解状态字符串
    success: bool             # 是否成功求得可行最优解
    task_residual: float      # 任务空间速度跟踪残差 ||J*dq - v_cmd||
    solve_time_us: float      # 求解耗时（微秒）
    lb: np.ndarray            # (7,) 当步生效的关节速度下界（rad/s）
    ub: np.ndarray            # (7,) 当步生效的关节速度上界（rad/s）


class QPVelocityController:
    """7 自由度机械臂任务空间 QP 速度控制器（基于 OSQP）。"""

    def __init__(
        self,
        robot: PandaModel,
        *,
        dq_max: float | np.ndarray = 1.5,
        joint_margin: float = 0.05,
        pos_limit_gain: float = 5.0,
        pos_weight: float = 100.0,
        rot_weight: float = 40.0,
        damping_weight: float = 1e-2,
        posture_weight: float = 0.05,
        posture_gain: float = 1.0,
        q_ref: np.ndarray | None = None,
    ) -> None:
        self.robot = robot
        self.n = 7

        if np.isscalar(dq_max):
            self.dq_max = np.full(self.n, float(dq_max), dtype=float)
        else:
            self.dq_max = np.asarray(dq_max, dtype=float).reshape(self.n)

        self.joint_margin = float(joint_margin)
        self.pos_limit_gain = float(pos_limit_gain)
        self.W_task = np.diag([pos_weight] * 3 + [rot_weight] * 3)
        self.damping_weight = float(damping_weight)
        self.posture_weight = float(posture_weight)
        self.posture_gain = float(posture_gain)
        self.q_ref = robot.q_home.copy() if q_ref is None else np.asarray(q_ref, dtype=float).reshape(self.n)

        self._A = sparse.eye(self.n, format="csc")

    def compute_velocity_bounds(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """计算当前构型 q 下同时满足速度上限与位置软限位的 [lb, ub]。"""
        q_lo = self.robot.q_min + self.joint_margin
        q_hi = self.robot.q_max - self.joint_margin
        lb_pos = self.pos_limit_gain * (q_lo - q)
        ub_pos = self.pos_limit_gain * (q_hi - q)
        lb = np.maximum(-self.dq_max, lb_pos)
        ub = np.minimum(self.dq_max, ub_pos)
        # 极端情况下若 q 略微越过软边界，确保 lb <= ub 避免求解器不可行
        mid = 0.5 * (lb + ub)
        bad = lb > ub
        lb[bad] = mid[bad]
        ub[bad] = mid[bad]
        return lb, ub

    def solve(
        self,
        q: np.ndarray,
        J: np.ndarray,
        twist_des: np.ndarray,
        *,
        q_ref: np.ndarray | None = None,
    ) -> QPStepResult:
        """求解单步最优关节速度指令 dq_cmd。

        标准 OSQP 形式:
            min  1/2 x^T P x + q_lin^T x
            s.t. l <= A x <= u
        """
        import time

        q = np.asarray(q, dtype=float).reshape(self.n)
        J = np.asarray(J, dtype=float).reshape(6, self.n)
        twist_des = np.asarray(twist_des, dtype=float).reshape(6)
        q_target = self.q_ref if q_ref is None else np.asarray(q_ref, dtype=float).reshape(self.n)

        # 构造二次项矩阵 P（必须对称正定）与一次项向量 g
        dq_posture = self.posture_gain * (q_target - q)
        P_dense = (
            J.T @ self.W_task @ J
            + (self.damping_weight + self.posture_weight) * np.eye(self.n)
        )
        # 显式对称化，消除浮点微误差
        P_dense = 0.5 * (P_dense + P_dense.T)
        g_vec = -(J.T @ self.W_task @ twist_des + self.posture_weight * dq_posture)

        lb, ub = self.compute_velocity_bounds(q)

        # OSQP 要求上三角稀疏矩阵 csc 格式
        P_sparse = sparse.csc_matrix(np.triu(P_dense))

        t0 = time.perf_counter()
        prob = osqp.OSQP()
        prob.setup(
            P=P_sparse,
            q=g_vec,
            A=self._A,
            l=lb,
            u=ub,
            verbose=False,
            polish=False,
            eps_abs=1e-6,
            eps_rel=1e-6,
            max_iter=2000,
        )
        res = prob.solve()
        solve_us = (time.perf_counter() - t0) * 1e6

        status = str(res.info.status)
        success = status in ("solved", "solved inaccurate") and res.x is not None
        if success:
            dq_cmd = np.asarray(res.x, dtype=float).reshape(self.n)
        else:
            dq_cmd = np.zeros(self.n, dtype=float)

        residual = float(np.linalg.norm(J @ dq_cmd - twist_des))
        return QPStepResult(
            dq_cmd=dq_cmd,
            status=status,
            success=success,
            task_residual=residual,
            solve_time_us=float(solve_us),
            lb=lb,
            ub=ub,
        )
