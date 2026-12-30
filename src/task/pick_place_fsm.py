"""Franka Panda 桌面抓取与放置有限状态机（FSM）。

状态流转:
    PRE_GRASP  （飞到物体正上方安全高度，夹爪张开）
      → DESCEND  （垂直平滑下降，让夹爪套住物体）
      → GRASP    （停在原地并闭合夹爪）
      → VERIFY   （非真值抓取检测：仅靠夹爪开度判断是否抓稳！
                  若几乎完全闭合 → 判定抓空 → 回退到 PRE_GRASP 重试）
      → LIFT     （垂直抬起至安全搬运高度）
      → TRANSPORT（平移搬运到放置区正上方）
      → PLACE    （垂直下降到放置高度）
      → RELEASE  （张开夹爪放下物体）
      → RETREAT  （垂直抬起撤回安全高度）
      → DONE     （任务完成）
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

import numpy as np

from src.planning.trajectory import CartesianTrajectory, TrajectorySample


class Phase(str, Enum):
    PRE_GRASP = "PRE_GRASP"
    DESCEND = "DESCEND"
    GRASP = "GRASP"
    VERIFY = "VERIFY"
    LIFT = "LIFT"
    TRANSPORT = "TRANSPORT"
    PLACE = "PLACE"
    RELEASE = "RELEASE"
    RETREAT = "RETREAT"
    DONE = "DONE"
    FAILED = "FAILED"


@dataclass
class PickPlaceConfig:
    """抓取与放置任务的关键几何与时间参数。"""

    # 高度参数（相对桌面/目标中心，单位 m）
    hover_offset_z: float = 0.14      # 预抓取/撤回悬停高度（目标中心上方 14 cm）
    grasp_offset_z: float = 0.00      # 抓取时 TCP 与目标中心对齐
    lift_offset_z: float = 0.16       # 抬起搬运安全高度（目标中心上方 16 cm）
    place_offset_z: float = 0.025     # 放置时目标方块中心离桌面的高度（cube 半高 2 cm + 5 mm 缓冲）

    # 各阶段持续时间（s）
    t_pre_grasp: float = 1.8
    t_descend: float = 1.0
    t_grasp: float = 0.8
    t_verify: float = 0.25
    t_lift: float = 1.0
    t_transport: float = 1.8
    t_place: float = 1.0
    t_release: float = 0.6
    t_retreat: float = 1.0

    # 非真值抓取判定（仅依赖夹爪编码器开度，不读取仿真里物体的真值坐标！）
    # 目标方块边长 4.0 cm，抓稳时开度通常落在 [3.0 cm, 4.8 cm]
    grasp_width_min: float = 0.030
    grasp_width_max: float = 0.048
    max_retries: int = 2


class PickPlaceFSM:
    """抓取与放置任务有限状态机（输出每一步的期望笛卡尔位姿与夹爪动作）。"""

    def __init__(
        self,
        cfg: PickPlaceConfig | None = None,
        *,
        pick_pos: np.ndarray,
        place_pos: np.ndarray,
        grasp_rot: np.ndarray,
        start_pos: np.ndarray,
        start_rot: np.ndarray,
    ) -> None:
        self.cfg = cfg if cfg is not None else PickPlaceConfig()
        self.pick_pos = np.asarray(pick_pos, dtype=float).reshape(3).copy()
        self.place_pos = np.asarray(place_pos, dtype=float).reshape(3).copy()
        self.grasp_rot = np.asarray(grasp_rot, dtype=float).reshape(3, 3).copy()

        self.phase: Phase = Phase.PRE_GRASP
        self.phase_t: float = 0.0
        self.retries_used: int = 0
        self.gripper_open: bool = True
        self.phase_history: list[tuple[float, str]] = [(0.0, self.phase.value)]

        # 关键路径点（均表达在世界坐标系下，单位 m）
        self.p_pre_grasp = self.pick_pos + np.array([0.0, 0.0, self.cfg.hover_offset_z])
        self.p_grasp = self.pick_pos + np.array([0.0, 0.0, self.cfg.grasp_offset_z])
        self.p_lift = self.pick_pos + np.array([0.0, 0.0, self.cfg.lift_offset_z])
        self.p_above_place = np.array([self.place_pos[0], self.place_pos[1], self.p_lift[2]])
        # place_pos.z 是桌面标贴高度 (~0.401)，加上方块半高+缓冲得到放置 TCP 高度
        self.p_place = np.array([self.place_pos[0], self.place_pos[1], self.place_pos[2] + self.cfg.place_offset_z])
        self.p_retreat = np.array([self.place_pos[0], self.place_pos[1], self.p_lift[2]])

        self._cur_traj: CartesianTrajectory = CartesianTrajectory(
            start_pos, start_rot, self.p_pre_grasp, self.grasp_rot, self.cfg.t_pre_grasp, mode="quintic"
        )
        self._hold_pos: np.ndarray = self.p_pre_grasp.copy()

    def _enter_phase(
        self,
        new_phase: Phase,
        global_t: float,
        cur_pos: np.ndarray,
        cur_rot: np.ndarray,
    ) -> None:
        self.phase = new_phase
        self.phase_t = 0.0
        self.phase_history.append((float(global_t), new_phase.value))

        if new_phase == Phase.PRE_GRASP:
            self.gripper_open = True
            self._cur_traj = CartesianTrajectory(
                cur_pos, cur_rot, self.p_pre_grasp, self.grasp_rot, self.cfg.t_pre_grasp, mode="quintic"
            )
        elif new_phase == Phase.DESCEND:
            self.gripper_open = True
            self._cur_traj = CartesianTrajectory(
                cur_pos, cur_rot, self.p_grasp, self.grasp_rot, self.cfg.t_descend, mode="quintic"
            )
        elif new_phase == Phase.GRASP:
            self.gripper_open = False
            self._hold_pos = self.p_grasp.copy()
        elif new_phase == Phase.VERIFY:
            self.gripper_open = False
            self._hold_pos = self.p_grasp.copy()
        elif new_phase == Phase.LIFT:
            self.gripper_open = False
            self._cur_traj = CartesianTrajectory(
                cur_pos, cur_rot, self.p_lift, self.grasp_rot, self.cfg.t_lift, mode="quintic"
            )
        elif new_phase == Phase.TRANSPORT:
            self.gripper_open = False
            self._cur_traj = CartesianTrajectory(
                cur_pos, cur_rot, self.p_above_place, self.grasp_rot, self.cfg.t_transport, mode="quintic"
            )
        elif new_phase == Phase.PLACE:
            self.gripper_open = False
            self._cur_traj = CartesianTrajectory(
                cur_pos, cur_rot, self.p_place, self.grasp_rot, self.cfg.t_place, mode="quintic"
            )
        elif new_phase == Phase.RELEASE:
            self.gripper_open = True
            self._hold_pos = self.p_place.copy()
        elif new_phase == Phase.RETREAT:
            self.gripper_open = True
            self._cur_traj = CartesianTrajectory(
                cur_pos, cur_rot, self.p_retreat, self.grasp_rot, self.cfg.t_retreat, mode="quintic"
            )

    def _hold_sample(self, global_t: float) -> TrajectorySample:
        return TrajectorySample(
            t=float(global_t),
            pos=self._hold_pos.copy(),
            vel=np.zeros(3),
            acc=np.zeros(3),
            rot=self.grasp_rot.copy(),
            omega=np.zeros(3),
            alpha=np.zeros(3),
        )

    def update(
        self,
        global_t: float,
        dt: float,
        ee_pos: np.ndarray,
        ee_rot: np.ndarray,
        gripper_width: float,
    ) -> tuple[TrajectorySample, bool]:
        """推进一次状态机，返回 (期望笛卡尔轨迹采样, 是否张开夹爪)。"""
        self.phase_t += float(dt)

        if self.phase == Phase.PRE_GRASP:
            if self._cur_traj.is_finished(self.phase_t):
                self._enter_phase(Phase.DESCEND, global_t, ee_pos, ee_rot)
                return self._cur_traj.sample(0.0), self.gripper_open
            return self._cur_traj.sample(self.phase_t), self.gripper_open

        if self.phase == Phase.DESCEND:
            if self._cur_traj.is_finished(self.phase_t):
                self._enter_phase(Phase.GRASP, global_t, ee_pos, ee_rot)
                return self._hold_sample(global_t), self.gripper_open
            return self._cur_traj.sample(self.phase_t), self.gripper_open

        if self.phase == Phase.GRASP:
            if self.phase_t >= self.cfg.t_grasp:
                self._enter_phase(Phase.VERIFY, global_t, ee_pos, ee_rot)
            return self._hold_sample(global_t), self.gripper_open

        if self.phase == Phase.VERIFY:
            if self.phase_t >= self.cfg.t_verify:
                # 仅依据夹爪实际开度判定是否抓稳（绝不读取仿真真值！）
                grasped = self.cfg.grasp_width_min <= gripper_width <= self.cfg.grasp_width_max
                if grasped:
                    self._enter_phase(Phase.LIFT, global_t, ee_pos, ee_rot)
                    return self._cur_traj.sample(0.0), self.gripper_open
                if self.retries_used < self.cfg.max_retries:
                    self.retries_used += 1
                    self._enter_phase(Phase.PRE_GRASP, global_t, ee_pos, ee_rot)
                    return self._cur_traj.sample(0.0), self.gripper_open
                self._enter_phase(Phase.FAILED, global_t, ee_pos, ee_rot)
            return self._hold_sample(global_t), self.gripper_open

        if self.phase == Phase.LIFT:
            if self._cur_traj.is_finished(self.phase_t):
                self._enter_phase(Phase.TRANSPORT, global_t, ee_pos, ee_rot)
                return self._cur_traj.sample(0.0), self.gripper_open
            return self._cur_traj.sample(self.phase_t), self.gripper_open

        if self.phase == Phase.TRANSPORT:
            if self._cur_traj.is_finished(self.phase_t):
                self._enter_phase(Phase.PLACE, global_t, ee_pos, ee_rot)
                return self._cur_traj.sample(0.0), self.gripper_open
            return self._cur_traj.sample(self.phase_t), self.gripper_open

        if self.phase == Phase.PLACE:
            if self._cur_traj.is_finished(self.phase_t):
                self._enter_phase(Phase.RELEASE, global_t, ee_pos, ee_rot)
                return self._hold_sample(global_t), self.gripper_open
            return self._cur_traj.sample(self.phase_t), self.gripper_open

        if self.phase == Phase.RELEASE:
            if self.phase_t >= self.cfg.t_release:
                self._enter_phase(Phase.RETREAT, global_t, ee_pos, ee_rot)
                return self._cur_traj.sample(0.0), self.gripper_open
            return self._hold_sample(global_t), self.gripper_open

        if self.phase == Phase.RETREAT:
            if self._cur_traj.is_finished(self.phase_t):
                self._enter_phase(Phase.DONE, global_t, ee_pos, ee_rot)
                return self._hold_sample(global_t), self.gripper_open
            return self._cur_traj.sample(self.phase_t), self.gripper_open

        return self._hold_sample(global_t), self.gripper_open

    @property
    def is_done(self) -> bool:
        return self.phase in (Phase.DONE, Phase.FAILED)
