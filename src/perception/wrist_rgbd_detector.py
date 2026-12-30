"""腕部 Eye-in-Hand RGB-D 视觉定位器（完全不依赖 MuJoCo）。

完整坐标变换链:
    像素 (u, v) + 深度 d
      ──(针孔相机内参 K⁻¹)──► 相机光学系 3D 点 P_cv (OpenCV: +X右, +Y下, +Z前)
      ──(轴系转换 diag(1,-1,-1))──► 相机刚体系 P_mj (MuJoCo: +X右, +Y上, -Z前)
      ──(手眼外参 T_hand^cam)──► 手腕坐标系 P_hand
      ──(Pinocchio 正运动学 T_base^hand(q))──► 机器人基座系 P_base

注：仿真中我们模拟“已完成 Eye-to-Hand/Eye-in-Hand 手眼标定”并拿已知外参做变换；
可选注入高斯深度噪声与小标定残差，用于真实评估闭环抓取鲁棒性。
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import pinocchio as pin

from src.model.panda_model import PandaModel


@dataclass
class DetectionResult:
    """单帧 RGB-D 目标检测结果。"""

    found: bool
    pos_base: np.ndarray | None          # (3,) 估计的物体中心（世界/基座系，m）
    pixel_uv: tuple[float, float] | None # 检测到的像素质心 (u, v)
    bbox_xyxy: tuple[int, int, int, int] | None  # 包围框 (x1, y1, x2, y2)
    area_px: int                         # 分割出的蓝色像素数量
    depth_m: float | None                # 采样到的表面中值深度（m）
    mask: np.ndarray                     # 二值分割掩码
    is_clipped: bool = False             # 检测框是否贴近图像边缘（视野截断标志）


class WristRGBDDetector:
    """基于颜色分割 + 针孔反投影 + Pinocchio Eye-in-Hand 外参的目标定位器。"""

    def __init__(
        self,
        robot: PandaModel,
        cam_pos_hand: np.ndarray,
        cam_rot_hand: np.ndarray,
        *,
        cube_half_size: float = 0.02,
        depth_noise_std_m: float = 0.0,
        calib_pos_err_m: np.ndarray | None = None,
        min_area_px: int = 25,
        edge_margin_px: int = 8,
    ) -> None:
        self.robot = robot
        self.cam_pos_hand = np.asarray(cam_pos_hand, dtype=float).reshape(3).copy()
        self.cam_rot_hand = np.asarray(cam_rot_hand, dtype=float).reshape(3, 3).copy()
        self.cube_half_size = float(cube_half_size)
        self.depth_noise_std_m = float(depth_noise_std_m)
        self.calib_pos_err_m = (
            np.zeros(3, dtype=float)
            if calib_pos_err_m is None
            else np.asarray(calib_pos_err_m, dtype=float).reshape(3).copy()
        )
        self.min_area_px = int(min_area_px)
        self.edge_margin_px = int(edge_margin_px)
        self.hand_frame_id = self.robot.model.getFrameId("hand")

    def _check_clipped(self, bbox: tuple[int, int, int, int], width: int, height: int) -> bool:
        """判断检测框是否贴近图像边界（若贴边，说明目标可能被视野切掉一部分）。"""
        x1, y1, x2, y2 = bbox
        m = self.edge_margin_px
        return bool(x1 <= m or y1 <= m or x2 >= (width - 1 - m) or y2 >= (height - 1 - m))

    @staticmethod
    def estimate_yaw_from_mask(mask: np.ndarray) -> float:
        """用最小外接矩形扫描（Rotating Calipers 思想）从掩码估计物体偏航角 Yaw（rad）。

        正方形两主轴特征值几乎相等，PCA 角度易抖动；改为在 [-45°, +45°] 内寻找
        投影包围盒面积最小的角度，可稳定将方形物体角度误差压至 ~0.2°。
        """
        ys, xs = np.nonzero(mask)
        if xs.size < 30:
            return 0.0
        pts = np.column_stack([xs.astype(float), ys.astype(float)])
        pts -= np.mean(pts, axis=0)
        angles = np.deg2rad(np.linspace(-45.0, 45.0, 181))
        best_angle = 0.0
        best_area = np.inf
        for ang in angles:
            c, s = np.cos(ang), np.sin(ang)
            xr = pts[:, 0] * c - pts[:, 1] * s
            yr = pts[:, 0] * s + pts[:, 1] * c
            area = (xr.max() - xr.min()) * (yr.max() - yr.min())
            if area < best_area:
                best_area = area
                best_angle = float(ang)
        return best_angle

    @staticmethod
    def intrinsics_from_fovy(width: int, height: int, fovy_deg: float) -> tuple[float, float, float, float]:
        """由垂直视场角 fovy 和分辨率计算针孔相机内参 (fx, fy, cx, cy)。"""
        fovy_rad = np.deg2rad(float(fovy_deg))
        fy = 0.5 * height / np.tan(0.5 * fovy_rad)
        fx = fy  # 正方形像素
        cx = (width - 1) * 0.5
        cy = (height - 1) * 0.5
        return float(fx), float(fy), float(cx), float(cy)

    def _hand_pose_world(self, q_arm: np.ndarray, gripper_width: float) -> tuple[np.ndarray, np.ndarray]:
        """用独立的 Pinocchio 模型计算手腕 hand 在基座系下的位姿 T_base^hand(q)。"""
        q_full = self.robot._pack_q(q_arm, gripper_width)
        pin.forwardKinematics(self.robot.model, self.robot.data, q_full)
        pin.updateFramePlacement(self.robot.model, self.robot.data, self.hand_frame_id)
        oMf = self.robot.data.oMf[self.hand_frame_id]
        return oMf.translation.copy(), oMf.rotation.copy()

    def detect(
        self,
        rgb: np.ndarray,
        depth: np.ndarray,
        fovy_deg: float,
        q_arm: np.ndarray,
        gripper_width: float = 0.08,
        *,
        rng: np.random.Generator | None = None,
    ) -> DetectionResult:
        """从一帧腕部 RGB-D 图像 + 当前关节角 q 中定位蓝色方块中心。"""
        height, width, _ = rgb.shape
        r = rgb[:, :, 0].astype(np.int16)
        g = rgb[:, :, 1].astype(np.int16)
        b = rgb[:, :, 2].astype(np.int16)

        # 1. 蓝色方块颜色初筛 + 深度桌面背景剔除（RGB-D 融合，防止桌外蓝色背景地板误检！）
        color_mask = (b > 110) & ((b - r) > 45) & ((b - g) > 25)
        valid_depth = np.isfinite(depth) & (depth > 0.05) & (depth < 2.0)
        # 视野中占主导的桌面距离约为中值深度；只保留高于桌面平面 (>= 1 cm) 的前景像素
        table_depth_est = float(np.median(depth[valid_depth])) if np.any(valid_depth) else 1.0
        fg_mask = valid_depth & (depth < (table_depth_est - 0.01))
        mask = color_mask & fg_mask

        ys, xs = np.nonzero(mask)
        area = int(xs.size)
        if area < self.min_area_px:
            return DetectionResult(False, None, None, None, area, None, mask)

        # 2. 计算质心像素 (u, v) 与包围框
        u_mean = float(np.mean(xs))
        v_mean = float(np.mean(ys))
        bbox = (int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max()))

        # 3. 稳健采样方块顶面深度（取分割前景区域内有效深度的 25% 分位数）
        d_vals = depth[ys, xs]
        d_surface = float(np.percentile(d_vals, 25))
        if self.depth_noise_std_m > 0.0:
            gen = rng if rng is not None else np.random.default_rng()
            d_surface += float(gen.normal(0.0, self.depth_noise_std_m))

        # 4. 针孔相机反投影 -> OpenCV 光学系 (+X右, +Y下, +Z前)
        fx, fy, cx, cy = self.intrinsics_from_fovy(width, height, fovy_deg)
        p_cv = np.array(
            [
                (u_mean - cx) * d_surface / fx,
                (v_mean - cy) * d_surface / fy,
                d_surface,
            ],
            dtype=float,
        )

        # 5. OpenCV 光学系 -> MuJoCo 相机系 (+X右, +Y上, -Z前)
        p_mj_cam = np.array([p_cv[0], -p_cv[1], -p_cv[2]], dtype=float)

        # 6. 相机系 -> hand 系（Eye-in-Hand 手眼外参 + 可选标定残差）
        p_hand = self.cam_rot_hand @ p_mj_cam + self.cam_pos_hand + self.calib_pos_err_m

        # 7. hand 系 -> 世界/基座系（由 Pinocchio 正运动学 T_base^hand(q) 计算）
        t_base_hand, R_base_hand = self._hand_pose_world(q_arm, gripper_width)
        p_top_base = R_base_hand @ p_hand + t_base_hand

        # 相机看到的是方块顶面，往下移一个方块半高得到几何抓取中心
        pos_base = p_top_base.copy()
        pos_base[2] -= self.cube_half_size

        return DetectionResult(
            found=True,
            pos_base=pos_base,
            pixel_uv=(u_mean, v_mean),
            bbox_xyxy=bbox,
            area_px=area,
            depth_m=d_surface,
            mask=mask,
            is_clipped=self._check_clipped(bbox, width, height),
        )

    def detect_place_zone(
        self,
        rgb: np.ndarray,
        depth: np.ndarray,
        fovy_deg: float,
        q_arm: np.ndarray,
        gripper_width: float = 0.08,
        *,
        rng: np.random.Generator | None = None,
    ) -> DetectionResult:
        """从腕部 RGB-D 图像中识别绿色放置区中心（桌面平面坐标）。"""
        height, width, _ = rgb.shape
        r = rgb[:, :, 0].astype(np.int16)
        g = rgb[:, :, 1].astype(np.int16)
        b = rgb[:, :, 2].astype(np.int16)

        # 绿色标贴分割（与木桌和蓝色方块色相分离明显）
        color_mask = (g > 120) & ((g - r) > 35) & ((g - b) > 10)
        valid_depth = np.isfinite(depth) & (depth > 0.05) & (depth < 2.0)
        mask = color_mask & valid_depth

        ys, xs = np.nonzero(mask)
        area = int(xs.size)
        if area < self.min_area_px:
            return DetectionResult(False, None, None, None, area, None, mask)

        u_mean = float(np.mean(xs))
        v_mean = float(np.mean(ys))
        bbox = (int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max()))

        # 放置区贴在桌面上，取区域中值深度
        d_surface = float(np.median(depth[ys, xs]))
        if self.depth_noise_std_m > 0.0:
            gen = rng if rng is not None else np.random.default_rng()
            d_surface += float(gen.normal(0.0, self.depth_noise_std_m))

        fx, fy, cx, cy = self.intrinsics_from_fovy(width, height, fovy_deg)
        p_cv = np.array(
            [(u_mean - cx) * d_surface / fx, (v_mean - cy) * d_surface / fy, d_surface],
            dtype=float,
        )
        p_mj_cam = np.array([p_cv[0], -p_cv[1], -p_cv[2]], dtype=float)
        p_hand = self.cam_rot_hand @ p_mj_cam + self.cam_pos_hand + self.calib_pos_err_m
        t_base_hand, R_base_hand = self._hand_pose_world(q_arm, gripper_width)
        pos_base = R_base_hand @ p_hand + t_base_hand

        return DetectionResult(
            found=True,
            pos_base=pos_base,
            pixel_uv=(u_mean, v_mean),
            bbox_xyxy=bbox,
            area_px=area,
            depth_m=d_surface,
            mask=mask,
            is_clipped=self._check_clipped(bbox, width, height),
        )
