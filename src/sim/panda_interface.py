"""Franka Panda 仿真底层接口。

职责:
1. 加载抓取场景，并在夹爪 TCP 处注入 grasp_site
2. 读取关节、末端、物体、放置区状态
3. 提供正运动学和几何雅可比
4. 通过位置伺服控制 7 个臂关节，并控制夹爪开合

注意:
- Menagerie 原模型没有 site，这里用 MjSpec 在 hand 上添加 TCP，不改官方 XML
- 臂执行器是位置伺服，ctrl 直接给关节目标角，单位 rad
- 夹爪 actuator8 的 ctrl 范围是 0~255，255 为张开
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import yaml

from src.sim.kinematics import body_pose, finite_difference_jacobian, geometric_jacobian, site_pose
from src.utils.paths import project_root, resolve_from_root


def load_yaml(path: Path) -> dict[str, Any]:
    """读取 YAML 配置。"""
    with path.open("r", encoding="utf-8") as file:
        return yaml.safe_load(file)


class PandaSim:
    """Panda 抓取场景的统一仿真接口。"""

    def __init__(
        self,
        config_path: str | Path | None = None,
        *,
        control_mode: str = "position",
    ) -> None:
        if control_mode not in ("position", "torque"):
            raise ValueError(f"不支持的控制模式: {control_mode}")
        self.control_mode = control_mode

        root = project_root()
        if config_path is None:
            config_path = root / "configs" / "scene.yaml"
        self.config_path = Path(config_path)
        self.cfg = load_yaml(self.config_path)

        xml_path = resolve_from_root(self.cfg["xml_path"])
        if not xml_path.exists():
            raise FileNotFoundError(f"找不到场景文件: {xml_path}")

        # 用 MjSpec 加载场景，再给 hand 增加 TCP site
        spec = mujoco.MjSpec.from_file(str(xml_path))
        hand = spec.body("hand")
        if hand is None:
            raise RuntimeError("场景中找不到 hand 刚体")

        site = hand.add_site()
        site.name = self.cfg["ee_site"]
        site.pos = list(self.cfg["tcp_offset"])
        site.size = [0.008, 0.008, 0.008]
        site.rgba = [1.0, 0.15, 0.15, 1.0]

        # 模块6：在 hand 上挂载腕部 RGB-D 相机（Eye-in-Hand），不改动官方 XML
        # 相机局部坐标系遵循 MuJoCo 约定：-Z 为光轴前向，+X 向右，+Y 向上
        # 这里让相机沿 hand 的 +Z（指尖方向）看去，并稍微偏置在手腕前侧避免手指挡住中心视野
        self.wrist_cam_name = "wrist_cam"
        self.wrist_cam_pos_hand = np.array([0.065, 0.0, 0.04], dtype=float)
        # 列向量分别为相机 x, y, z 轴在 hand 坐标系中的方向（满足 x × y = z）
        self.wrist_cam_rot_hand = np.array(
            [
                [0.0, 1.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 0.0, -1.0],
            ],
            dtype=float,
        )
        self.wrist_cam_fovy_deg = 58.0
        wcam = hand.add_camera()
        wcam.name = self.wrist_cam_name
        wcam.pos = self.wrist_cam_pos_hand.tolist()
        # MuJoCo 4.x MjsCamera 使用四元数 wxyz 指定相机朝向
        cam_quat = np.zeros(4, dtype=float)
        mujoco.mju_mat2Quat(cam_quat, self.wrist_cam_rot_hand.reshape(9))
        wcam.quat = cam_quat.tolist()
        wcam.fovy = self.wrist_cam_fovy_deg

        # 模块7：支持切换到纯力矩控制模式（对齐真机 Franka libfranka 1 kHz 力矩接口）
        if self.control_mode == "torque":
            torque_limits = [87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0]
            for i in range(7):
                act = spec.actuator(f"actuator{i + 1}")
                if act is None:
                    raise RuntimeError(f"场景中找不到执行器 actuator{i + 1}")
                gain = np.zeros(10, dtype=float)
                gain[0] = 1.0
                act.gainprm = gain
                act.biasprm = np.zeros(10, dtype=float)
                act.ctrllimited = True
                act.ctrlrange = [-torque_limits[i], torque_limits[i]]
                act.forcelimited = True
                act.forcerange = [-torque_limits[i], torque_limits[i]]

        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)

        self._cache_ids()
        self.reset()

    def _name2id(self, obj_type: mujoco.mjtObj, name: str) -> int:
        obj_id = mujoco.mj_name2id(self.model, obj_type, name)
        if obj_id < 0:
            raise RuntimeError(f"模型中找不到 {name}")
        return obj_id

    def _cache_ids(self) -> None:
        """缓存关节、执行器、刚体、site 索引，避免每步反复查名字。"""
        self.arm_joint_ids = np.array(
            [self._name2id(mujoco.mjtObj.mjOBJ_JOINT, name) for name in self.cfg["arm_joint_names"]],
            dtype=int,
        )
        self.arm_qpos_ids = self.model.jnt_qposadr[self.arm_joint_ids].astype(int)
        self.arm_dof_ids = self.model.jnt_dofadr[self.arm_joint_ids].astype(int)
        self.arm_joint_ranges = self.model.jnt_range[self.arm_joint_ids].copy()

        self.finger_joint_ids = np.array(
            [self._name2id(mujoco.mjtObj.mjOBJ_JOINT, name) for name in self.cfg["finger_joint_names"]],
            dtype=int,
        )
        self.finger_qpos_ids = self.model.jnt_qposadr[self.finger_joint_ids].astype(int)

        self.arm_actuator_ids = np.arange(7, dtype=int)
        self.gripper_actuator_id = 7

        self.ee_site_id = self._name2id(mujoco.mjtObj.mjOBJ_SITE, self.cfg["ee_site"])
        self.object_body_id = self._name2id(mujoco.mjtObj.mjOBJ_BODY, self.cfg["object_body"])
        self.place_body_id = self._name2id(mujoco.mjtObj.mjOBJ_BODY, self.cfg["place_body"])
        self.object_joint_id = self._name2id(mujoco.mjtObj.mjOBJ_JOINT, self.cfg["object_joint"])
        self.object_qpos_id = int(self.model.jnt_qposadr[self.object_joint_id])
        self.home_key_id = self._name2id(mujoco.mjtObj.mjOBJ_KEY, self.cfg["home_key"])

        # 位置伺服的 ctrl 范围与关节限位一致，发送指令前要裁剪
        self.arm_ctrl_ranges = self.model.actuator_ctrlrange[self.arm_actuator_ids].copy()

    @property
    def dt(self) -> float:
        """仿真步长，单位 s。"""
        return float(self.model.opt.timestep)

    def reset(
        self,
        cube_pos: np.ndarray | None = None,
        cube_quat: np.ndarray | None = None,
    ) -> None:
        """复位到 home 姿态，并设置物体初始位姿。"""
        mujoco.mj_resetDataKeyframe(self.model, self.data, self.home_key_id)

        if cube_pos is None:
            cube_pos = np.asarray(self.cfg["cube_init_pos"], dtype=float)
        if cube_quat is None:
            cube_quat = np.asarray(self.cfg["cube_init_quat"], dtype=float)

        self.set_object_pose(cube_pos, cube_quat)

        # 复位后让位置伺服目标等于当前关节角（力矩模式下清零力矩），夹爪保持张开
        if self.control_mode == "position":
            arm_q = self.get_arm_state()[0]
            self.set_arm_position(arm_q)
        else:
            self.data.ctrl[self.arm_actuator_ids] = 0.0
        self.open_gripper()
        mujoco.mj_forward(self.model, self.data)

    def set_object_pose(self, pos: np.ndarray, quat: np.ndarray) -> None:
        """直接设置方块 freejoint 位姿。quat 使用 MuJoCo 的 wxyz 顺序。"""
        pos = np.asarray(pos, dtype=float).reshape(3)
        quat = np.asarray(quat, dtype=float).reshape(4)
        quat = quat / np.linalg.norm(quat)
        qpos_id = self.object_qpos_id
        self.data.qpos[qpos_id : qpos_id + 3] = pos
        self.data.qpos[qpos_id + 3 : qpos_id + 7] = quat
        # 物体速度清零，避免复位后还带着残余速度
        dof_id = int(self.model.jnt_dofadr[self.object_joint_id])
        self.data.qvel[dof_id : dof_id + 6] = 0.0

    def step(self, n_step: int = 1) -> None:
        """推进 n_step 步真实动力学仿真。"""
        for _ in range(int(n_step)):
            mujoco.mj_step(self.model, self.data)

    def get_arm_state(self) -> tuple[np.ndarray, np.ndarray]:
        """读取 7 个臂关节的位置和速度。

        返回:
            q:  (7,) 单位 rad
            dq: (7,) 单位 rad/s
        """
        q = self.data.qpos[self.arm_qpos_ids].copy()
        dq = self.data.qvel[self.arm_dof_ids].copy()
        return q, dq

    def get_gripper_width(self) -> float:
        """返回两指开度之和，单位 m，范围约 0~0.08。"""
        finger_q = self.data.qpos[self.finger_qpos_ids]
        return float(np.sum(finger_q))

    def get_ee_pose(self) -> tuple[np.ndarray, np.ndarray]:
        """读取 TCP 在世界系下的位置和旋转矩阵。"""
        return site_pose(self.model, self.data, self.ee_site_id)

    def get_object_pose(self) -> tuple[np.ndarray, np.ndarray]:
        """读取目标方块在世界系下的位置和旋转矩阵。"""
        return body_pose(self.model, self.data, self.object_body_id)

    def get_place_pose(self) -> tuple[np.ndarray, np.ndarray]:
        """读取放置区在世界系下的位置和旋转矩阵。"""
        return body_pose(self.model, self.data, self.place_body_id)

    def get_wrist_rgbd(
        self,
        width: int = 320,
        height: int = 240,
    ) -> tuple[np.ndarray, np.ndarray, float]:
        """从腕部 Eye-in-Hand 相机采集一帧 RGB 彩色图与真实深度图（单位 m）。"""
        renderer = mujoco.Renderer(self.model, height=height, width=width)
        try:
            renderer.update_scene(self.data, camera=self.wrist_cam_name)
            rgb = renderer.render().copy()
            renderer.enable_depth_rendering()
            renderer.update_scene(self.data, camera=self.wrist_cam_name)
            depth = renderer.render().copy().astype(np.float64)
            renderer.disable_depth_rendering()
        finally:
            renderer.close()
        return rgb, depth, float(self.wrist_cam_fovy_deg)

    def get_actuator_force(self) -> np.ndarray:
        """读取 8 个执行器当前输出力/力矩。前 7 维是臂关节力矩，单位 N·m。"""
        return self.data.actuator_force.copy()

    def clip_arm_position(self, q_d: np.ndarray) -> np.ndarray:
        """把关节目标裁剪到执行器允许范围，避免发出非法 ctrl。"""
        q_d = np.asarray(q_d, dtype=float).reshape(7)
        lower = self.arm_ctrl_ranges[:, 0]
        upper = self.arm_ctrl_ranges[:, 1]
        return np.clip(q_d, lower, upper)

    def set_arm_position(self, q_d: np.ndarray) -> np.ndarray:
        """设置 7 个臂关节的位置伺服目标。

        参数:
            q_d: (7,) 目标关节角，单位 rad

        返回:
            实际写入 ctrl 的裁剪后关节角
        """
        if self.control_mode != "position":
            raise RuntimeError("当前为 torque 模式，不能调用 set_arm_position")
        q_cmd = self.clip_arm_position(q_d)
        self.data.ctrl[self.arm_actuator_ids] = q_cmd
        return q_cmd

    def set_arm_torque(self, tau_d: np.ndarray) -> np.ndarray:
        """设置 7 个臂关节的目标力矩（单位 N·m，自动裁剪至硬件限制）。"""
        if self.control_mode != "torque":
            raise RuntimeError("当前为 position 模式，不能调用 set_arm_torque")
        tau_d = np.asarray(tau_d, dtype=float).reshape(7)
        lower = self.arm_ctrl_ranges[:, 0]
        upper = self.arm_ctrl_ranges[:, 1]
        tau_cmd = np.clip(tau_d, lower, upper)
        self.data.ctrl[self.arm_actuator_ids] = tau_cmd
        return tau_cmd

    def apply_ee_external_force(self, force_world: np.ndarray) -> None:
        """在 hand 上施加世界系外力（仅用于模块7柔顺抗扰对比实验）。"""
        hand_id = self._name2id(mujoco.mjtObj.mjOBJ_BODY, "hand")
        self.data.xfrc_applied[hand_id, :3] = np.asarray(force_world, dtype=float).reshape(3)
        self.data.xfrc_applied[hand_id, 3:] = 0.0

    def get_cube_contact_force(self) -> np.ndarray:
        """计算目标方块当前受到的所有外部接触合力（世界系，单位 N）。"""
        total_world = np.zeros(3, dtype=float)
        wrench_local = np.zeros(6, dtype=float)
        for i in range(self.data.ncon):
            con = self.data.contact[i]
            b1 = int(self.model.geom_bodyid[con.geom1])
            b2 = int(self.model.geom_bodyid[con.geom2])
            if b1 != self.object_body_id and b2 != self.object_body_id:
                continue
            mujoco.mj_contactForce(self.model, self.data, i, wrench_local)
            # con.frame 3x3: 行向量为接触法向/切向在世界系的方向
            frame = con.frame.reshape(3, 3)
            f_world = frame.T @ wrench_local[:3]
            if b1 == self.object_body_id:
                total_world -= f_world
            else:
                total_world += f_world
        return total_world

    def width_to_gripper_ctrl(self, width: float) -> float:
        """把夹爪开度映射到 actuator8 的 ctrl。

        开度 width 是两指位移之和。Menagerie 中:
            ctrl=255 -> 单指 0.04 m，总开度 0.08 m
            ctrl=0   -> 闭合
        """
        max_width = float(self.cfg["gripper_max_width"])
        open_ctrl = float(self.cfg["gripper_open_ctrl"])
        width = float(np.clip(width, 0.0, max_width))
        return open_ctrl * (width / max_width)

    def set_gripper(self, width: float) -> float:
        """按目标开度控制夹爪，返回实际写入的 ctrl。"""
        ctrl = self.width_to_gripper_ctrl(width)
        self.data.ctrl[self.gripper_actuator_id] = ctrl
        return ctrl

    def open_gripper(self) -> None:
        """张开夹爪。"""
        self.data.ctrl[self.gripper_actuator_id] = float(self.cfg["gripper_open_ctrl"])

    def close_gripper(self) -> None:
        """闭合夹爪。"""
        self.data.ctrl[self.gripper_actuator_id] = float(self.cfg["gripper_close_ctrl"])

    def forward_kinematics(self, q_arm: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """给定 7 个臂关节角，计算 TCP 正运动学。

        计算时保持夹爪和物体当前状态不变，算完后恢复仿真数据。
        """
        q_arm = np.asarray(q_arm, dtype=float).reshape(7)
        q_backup = self.data.qpos.copy()
        qvel_backup = self.data.qvel.copy()
        try:
            self.data.qpos[self.arm_qpos_ids] = q_arm
            mujoco.mj_forward(self.model, self.data)
            pos, rot = self.get_ee_pose()
        finally:
            self.data.qpos[:] = q_backup
            self.data.qvel[:] = qvel_backup
            mujoco.mj_forward(self.model, self.data)
        return pos, rot

    def geometric_jacobian(self) -> np.ndarray:
        """计算当前构型下 TCP 的几何雅可比，形状 (6, 7)。"""
        return geometric_jacobian(self.model, self.data, self.ee_site_id, self.arm_dof_ids)

    def finite_difference_jacobian(self, eps: float = 1e-6) -> np.ndarray:
        """有限差分雅可比，仅用于模块1数值核对。"""
        return finite_difference_jacobian(
            self.model,
            self.data,
            self.ee_site_id,
            self.arm_qpos_ids,
            self.arm_dof_ids,
            self.arm_joint_ranges,
            eps=eps,
        )

    def model_summary(self) -> dict[str, Any]:
        """返回模型规模信息，方便验证脚本打印。"""
        joint_names = [
            mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, i) for i in range(self.model.njnt)
        ]
        actuator_names = [
            mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, i) for i in range(self.model.nu)
        ]
        return {
            "nq": int(self.model.nq),
            "nv": int(self.model.nv),
            "nu": int(self.model.nu),
            "njnt": int(self.model.njnt),
            "nbody": int(self.model.nbody),
            "nsite": int(self.model.nsite),
            "timestep": self.dt,
            "joint_names": joint_names,
            "actuator_names": actuator_names,
            "ee_site": self.cfg["ee_site"],
        }
