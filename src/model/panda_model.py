"""基于 Pinocchio 的 Franka Panda 独立运动学与动力学模型。

为什么要在 MuJoCo 之外单独维护一层 Pinocchio 模型？
------------------------------------------------------------
在真实机器人部署（Sim2Real）时，现场没有 MuJoCo 帮你计算雅可比 J(q)、
惯性矩阵 M(q) 或重力/科氏力偏置 h(q, dq)。工程上的标准架构是：
  1. 硬件/仿真层：只负责读取传感器状态 (q, dq, 夹爪开度, 相机) 与下发控制指令；
  2. 算法模型层（本模块）：只读取机器人本体描述文件（URDF/MJCF），用高速刚体
     动力学库 Pinocchio 独立计算控制和规划所需的一切运动学与动力学量。

这样上层的 IK、QP 控制器、笛卡尔阻抗控制器完全不依赖 MuJoCo 内部 API，
迁移到真机时只需替换底层驱动接口即可。
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import pinocchio as pin
import yaml

from src.utils.paths import project_root, resolve_from_root


@dataclass
class RobotKinDynState:
    """某一关节状态 (q, dq) 下 TCP 的运动学与动力学完整快照。"""

    pos: np.ndarray  # (3,) TCP 在世界/基座系下的位置，单位 m
    rot: np.ndarray  # (3, 3) TCP 在世界/基座系下的旋转矩阵 SO(3)
    J: np.ndarray  # (6, 7) 几何雅可比 [Jv; Jw]，单位 [m/rad; 1]
    M: np.ndarray  # (7, 7) 关节空间惯性矩阵 M(q)，含转子等效惯量 armature，单位 kg·m^2
    h: np.ndarray  # (7,) 非线性项 C(q, dq)dq + g(q)，单位 N·m
    g: np.ndarray  # (7,) 纯重力矩 g(q)，单位 N·m


def _load_yaml(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as file:
        return yaml.safe_load(file)


class PandaModel:
    """Franka Panda 7 自由度机械臂的独立刚体运动学/动力学计算器。"""

    def __init__(self, config_path: str | Path | None = None) -> None:
        root = project_root()
        if config_path is None:
            config_path = root / "configs" / "scene.yaml"
        self.config_path = Path(config_path)
        self.cfg = _load_yaml(self.config_path)

        robot_xml = resolve_from_root(self.cfg["robot_model_xml"])
        if not robot_xml.exists():
            raise FileNotFoundError(f"找不到机器人本体描述文件: {robot_xml}")

        # 1. 从纯机器人 MJCF 加载刚体树（真机开发时通常改为 pin.buildModelFromUrdf）
        self.model: pin.Model = pin.buildModelFromMJCF(str(robot_xml))

        # 2. 在 hand 刚体下挂载虚拟操作坐标系 TCP（与仿真中 grasp_site 完全一致）
        hand_fid = self.model.getFrameId("hand")
        if hand_fid >= len(self.model.frames):
            raise RuntimeError("Pinocchio 模型中找不到 hand 坐标系")
        hand_frame = self.model.frames[hand_fid]

        tcp_offset = np.asarray(self.cfg["tcp_offset"], dtype=float).reshape(3)
        tcp_placement = hand_frame.placement * pin.SE3(np.eye(3), tcp_offset)
        self.ee_frame_name: str = str(self.cfg["ee_site"])
        self.ee_frame_id: int = self.model.addFrame(
            pin.Frame(
                self.ee_frame_name,
                hand_frame.parentJoint,
                hand_fid,
                tcp_placement,
                pin.FrameType.OP_FRAME,
            )
        )

        # Model 修改完毕后再创建 Data 缓存区
        self.data: pin.Data = self.model.createData()

        # 3. 缓存 7 个臂关节和 2 个夹爪关节在 Pinocchio 向量中的索引
        self.arm_joint_names: list[str] = list(self.cfg["arm_joint_names"])
        self.finger_joint_names: list[str] = list(self.cfg["finger_joint_names"])

        self.arm_q_ids = np.array(
            [self.model.joints[self.model.getJointId(name)].idx_q for name in self.arm_joint_names],
            dtype=int,
        )
        self.arm_v_ids = np.array(
            [self.model.joints[self.model.getJointId(name)].idx_v for name in self.arm_joint_names],
            dtype=int,
        )
        self.finger_q_ids = np.array(
            [self.model.joints[self.model.getJointId(name)].idx_q for name in self.finger_joint_names],
            dtype=int,
        )
        self.finger_v_ids = np.array(
            [self.model.joints[self.model.getJointId(name)].idx_v for name in self.finger_joint_names],
            dtype=int,
        )

        # 4. 提取臂关节物理限位（rad）与舒适参考构型（home）
        self.q_min: np.ndarray = self.model.lowerPositionLimit[self.arm_q_ids].copy()
        self.q_max: np.ndarray = self.model.upperPositionLimit[self.arm_q_ids].copy()
        self.q_home: np.ndarray = np.array(
            [0.0, 0.0, 0.0, -1.57079, 0.0, 1.57079, -0.7853],
            dtype=float,
        )

        # 缓存默认全关节配置向量（用于将 7 维臂关节拼成 9 维 Pinocchio 输入）
        self._q_buf = np.zeros(self.model.nq, dtype=float)
        self._dq_buf = np.zeros(self.model.nv, dtype=float)
        self._zero_a = np.zeros(self.model.nv, dtype=float)

    def _pack_q(self, q_arm: np.ndarray, gripper_width: float = 0.08) -> np.ndarray:
        """把 7 维臂关节角 + 夹爪总开度拼装成 Pinocchio 的 9 维广义坐标 q。"""
        q_arm = np.asarray(q_arm, dtype=float).reshape(7)
        half_width = 0.5 * float(np.clip(gripper_width, 0.0, float(self.cfg["gripper_max_width"])))
        self._q_buf[:] = 0.0
        self._q_buf[self.arm_q_ids] = q_arm
        self._q_buf[self.finger_q_ids] = half_width
        return self._q_buf

    def _pack_dq(self, dq_arm: np.ndarray) -> np.ndarray:
        """把 7 维臂关节速度拼装成 Pinocchio 的 9 维广义速度 dq。"""
        dq_arm = np.asarray(dq_arm, dtype=float).reshape(7)
        self._dq_buf[:] = 0.0
        self._dq_buf[self.arm_v_ids] = dq_arm
        return self._dq_buf

    def forward_kinematics(
        self,
        q_arm: np.ndarray,
        gripper_width: float = 0.08,
    ) -> tuple[np.ndarray, np.ndarray]:
        """计算 TCP 正运动学，返回世界/基座系下的位置 pos (3,) 与旋转矩阵 rot (3, 3)。"""
        q_full = self._pack_q(q_arm, gripper_width)
        pin.forwardKinematics(self.model, self.data, q_full)
        pin.updateFramePlacement(self.model, self.data, self.ee_frame_id)
        oMf = self.data.oMf[self.ee_frame_id]
        return oMf.translation.copy(), oMf.rotation.copy()

    def geometric_jacobian(
        self,
        q_arm: np.ndarray,
        gripper_width: float = 0.08,
    ) -> np.ndarray:
        """计算 TCP 几何雅可比 J(q)，形状 (6, 7)。

        注意参考系选择:
        Pinocchio 提供三种参考系表达雅可比:
          - LOCAL:               速度表达在末端自身坐标系下
          - WORLD:               空间旋量（原点在世界原点，不是末端点线速度！）
          - LOCAL_WORLD_ALIGNED: 原点在末端 TCP，但坐标轴与世界系平行
        Craig 教材与 MuJoCo mj_jacSite 常用的几何雅可比 [v_tcp; omega] 均对应
        LOCAL_WORLD_ALIGNED。
        """
        q_full = self._pack_q(q_arm, gripper_width)
        J_full = pin.computeFrameJacobian(
            self.model,
            self.data,
            q_full,
            self.ee_frame_id,
            pin.LOCAL_WORLD_ALIGNED,
        )
        return J_full[:, self.arm_v_ids].copy()

    def fk_and_jacobian(
        self,
        q_arm: np.ndarray,
        gripper_width: float = 0.08,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """单次前向遍历同时计算 TCP 位姿和几何雅可比（供 IK / QP 高频循环调用）。"""
        q_full = self._pack_q(q_arm, gripper_width)
        pin.computeJointJacobians(self.model, self.data, q_full)
        pin.updateFramePlacement(self.model, self.data, self.ee_frame_id)
        oMf = self.data.oMf[self.ee_frame_id]
        J_full = pin.getFrameJacobian(
            self.model,
            self.data,
            self.ee_frame_id,
            pin.LOCAL_WORLD_ALIGNED,
        )
        return oMf.translation.copy(), oMf.rotation.copy(), J_full[:, self.arm_v_ids].copy()

    def mass_matrix(
        self,
        q_arm: np.ndarray,
        gripper_width: float = 0.08,
    ) -> np.ndarray:
        """用复合刚体算法（CRBA）计算 7x7 关节惯性矩阵 M(q)，单位 kg·m^2。

        注意：Pinocchio 的 crba() 默认只填充上三角，必须对称补全下三角；
        且 Pinocchio 4.x 已在 crba() 中自动计入模型里的转子等效惯量 armature。
        """
        q_full = self._pack_q(q_arm, gripper_width)
        M_full = pin.crba(self.model, self.data, q_full)
        M_sym = np.triu(M_full) + np.triu(M_full, 1).T
        return M_sym[np.ix_(self.arm_v_ids, self.arm_v_ids)].copy()

    def nonlinear_effects(
        self,
        q_arm: np.ndarray,
        dq_arm: np.ndarray,
        gripper_width: float = 0.08,
    ) -> np.ndarray:
        """用递推牛顿-欧拉算法（RNEA）计算非线性项 h(q, dq) = C(q, dq)dq + g(q)。

        在动力学方程 M(q)ddq + C(q, dq)dq + g(q) = tau 中，令 ddq = 0 即可得到 h。
        力矩控制时将其作为前馈补偿，可消除机械臂自重下垂与高速运动时的耦合漂移。
        """
        q_full = self._pack_q(q_arm, gripper_width)
        dq_full = self._pack_dq(dq_arm)
        h_full = pin.nonLinearEffects(self.model, self.data, q_full, dq_full)
        return h_full[self.arm_v_ids].copy()

    def gravity(
        self,
        q_arm: np.ndarray,
        gripper_width: float = 0.08,
    ) -> np.ndarray:
        """计算纯重力补偿力矩 g(q)，单位 N·m。"""
        q_full = self._pack_q(q_arm, gripper_width)
        g_full = pin.computeGeneralizedGravity(self.model, self.data, q_full)
        return g_full[self.arm_v_ids].copy()

    def compute_all(
        self,
        q_arm: np.ndarray,
        dq_arm: np.ndarray,
        gripper_width: float = 0.08,
    ) -> RobotKinDynState:
        """一次计算控制回路所需的全部运动学与动力学量（供阻抗/力矩控制器调用）。"""
        q_full = self._pack_q(q_arm, gripper_width)
        dq_full = self._pack_dq(dq_arm)

        # 运动学 + 雅可比
        pin.computeJointJacobians(self.model, self.data, q_full)
        pin.updateFramePlacement(self.model, self.data, self.ee_frame_id)
        oMf = self.data.oMf[self.ee_frame_id]
        J_full = pin.getFrameJacobian(
            self.model,
            self.data,
            self.ee_frame_id,
            pin.LOCAL_WORLD_ALIGNED,
        )

        # 动力学：M(q), h(q, dq), g(q)
        M_full = pin.crba(self.model, self.data, q_full)
        M_sym = np.triu(M_full) + np.triu(M_full, 1).T
        h_full = pin.nonLinearEffects(self.model, self.data, q_full, dq_full)
        g_full = pin.computeGeneralizedGravity(self.model, self.data, q_full)

        return RobotKinDynState(
            pos=oMf.translation.copy(),
            rot=oMf.rotation.copy(),
            J=J_full[:, self.arm_v_ids].copy(),
            M=M_sym[np.ix_(self.arm_v_ids, self.arm_v_ids)].copy(),
            h=h_full[self.arm_v_ids].copy(),
            g=g_full[self.arm_v_ids].copy(),
        )

    def summary(self) -> dict[str, Any]:
        """返回独立模型基础信息。"""
        return {
            "nq": int(self.model.nq),
            "nv": int(self.model.nv),
            "ee_frame": self.ee_frame_name,
            "arm_joints": self.arm_joint_names,
            "q_min": self.q_min.tolist(),
            "q_max": self.q_max.tolist(),
            "armature": self.model.armature[self.arm_v_ids].tolist(),
            "damping": self.model.damping[self.arm_v_ids].tolist(),
            "gravity": self.model.gravity.linear.tolist(),
        }
