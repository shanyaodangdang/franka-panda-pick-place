#!/usr/bin/env python3
"""模块6验证脚本：腕部 Eye-in-Hand RGB-D 视觉定位 + 真正的“盲抓”闭环。

验证内容:
  1. 实验 A（视觉定位精度测试）：在机械臂扫描姿态下，将方块随机摆放在桌面 20 个位置，
     注入高斯深度噪声 (σ=2 mm) 与手眼外参小残差 ([1.5, -1.0, 0.5] mm)，
     实测 WristRGBDDetector（Pinocchio + 针孔反投影）的 3D 与 XY 定位误差。
  2. 实验 B（去上帝视角盲抓闭环）：不调用 sim.get_object_pose() 给控制器，
     仅用腕部相机拍一帧 RGB-D → 估计方块 3D 坐标 → 直接喂给 PickPlaceFSM + OSQP
     执行真实物理抓取与放置，导出演示 GIF 与结果指标。

运行:
    python scripts/06_check_wrist_perception_and_pick.py
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.control.ik import compute_pose_error, solve_ik_dls
from src.control.qp_controller import QPVelocityController
from src.model.panda_model import PandaModel
from src.perception.wrist_rgbd_detector import WristRGBDDetector
from src.sim.panda_interface import PandaSim
from src.task.pick_place_fsm import Phase, PickPlaceConfig, PickPlaceFSM
from src.utils.paths import project_root


def save_gif(frames: list[np.ndarray], out_path: Path, fps: int = 12) -> None:
    if not frames:
        return
    pil_frames = [Image.fromarray(f) for f in frames]
    duration_ms = int(round(1000.0 / fps))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    pil_frames[0].save(
        out_path,
        save_all=True,
        append_images=pil_frames[1:],
        duration=duration_ms,
        loop=0,
        optimize=True,
    )


def main() -> None:
    np.set_printoptions(precision=5, suppress=True)
    result_dir = project_root() / "results"
    result_dir.mkdir(parents=True, exist_ok=True)

    sim = PandaSim()
    robot = PandaModel()

    # 扫描姿态：指尖竖直朝下，补偿腕部相机偏置让镜头正对桌面中心 (0.50, 0.00)
    _, R_down = robot.forward_kinematics(robot.q_home)
    p_scan = np.array([0.46, -0.06, 0.72])
    ik_scan = solve_ik_dls(robot, p_scan, R_down, q_init=robot.q_home, use_nullspace=True)
    if not ik_scan.converged:
        raise RuntimeError("无法求解扫描姿态 IK")
    q_scan = ik_scan.q

    # 实例化独立腕部视觉检测器（注入真实感深度噪声 + 外参小残差）
    depth_noise_std = 0.002  # 2 mm 高斯深度噪声
    calib_residual = np.array([0.0015, -0.0010, 0.0005])  # 1.5, -1.0, 0.5 mm 标定残差
    detector = WristRGBDDetector(
        robot,
        sim.wrist_cam_pos_hand,
        sim.wrist_cam_rot_hand,
        cube_half_size=0.02,
        depth_noise_std_m=depth_noise_std,
        calib_pos_err_m=calib_residual,
    )

    print("========== 实验 A：腕部 Eye-in-Hand 视觉定位精度测试（20 组随机位置） ==========")
    rng = np.random.default_rng(2026)
    n_trials = 20
    xy_errs_mm: list[float] = []
    pos_3d_errs_mm: list[float] = []
    z_errs_mm: list[float] = []
    true_xy_list: list[list[float]] = []
    est_xy_list: list[list[float]] = []
    found_count = 0

    for idx in range(n_trials):
        cx = float(rng.uniform(0.45, 0.58))
        cy = float(rng.uniform(-0.10, 0.10))
        cube_true = np.array([cx, cy, 0.42])

        sim.reset(cube_pos=cube_true)
        sim.data.qpos[sim.arm_qpos_ids] = q_scan
        sim.data.qvel[:] = 0.0
        sim.set_arm_position(q_scan)
        sim.open_gripper()
        mujoco.mj_forward(sim.model, sim.data)

        rgb, depth, fovy = sim.get_wrist_rgbd(width=320, height=240)
        q_cur, _ = sim.get_arm_state()
        det = detector.detect(rgb, depth, fovy, q_cur, sim.get_gripper_width(), rng=rng)

        if det.found and det.pos_base is not None:
            found_count += 1
            err_vec = (det.pos_base - cube_true) * 1000.0
            xy_err = float(np.linalg.norm(err_vec[:2]))
            err_3d = float(np.linalg.norm(err_vec))
            xy_errs_mm.append(xy_err)
            pos_3d_errs_mm.append(err_3d)
            z_errs_mm.append(float(abs(err_vec[2])))
            true_xy_list.append([cx, cy])
            est_xy_list.append([float(det.pos_base[0]), float(det.pos_base[1])])

    xy_rmse_mm = float(np.sqrt(np.mean(np.square(xy_errs_mm)))) if xy_errs_mm else 999.0
    pos_3d_rmse_mm = float(np.sqrt(np.mean(np.square(pos_3d_errs_mm)))) if pos_3d_errs_mm else 999.0
    max_xy_err_mm = float(np.max(xy_errs_mm)) if xy_errs_mm else 999.0
    max_3d_err_mm = float(np.max(pos_3d_errs_mm)) if pos_3d_errs_mm else 999.0

    print(f"检出率           : {found_count}/{n_trials} ({100.0*found_count/n_trials:.1f}%)")
    print(f"XY 定位 RMSE     : {xy_rmse_mm:.2f} mm (最大 {max_xy_err_mm:.2f} mm)")
    print(f"3D 定位 RMSE     : {pos_3d_rmse_mm:.2f} mm (最大 {max_3d_err_mm:.2f} mm)")
    print(f"Z  绝对误差均值  : {float(np.mean(z_errs_mm)):.2f} mm")

    print("\n========== 实验 B：未知环境 4 步主动视觉策略 → 零上帝视角盲抓 ==========")
    blind_cube_true = np.array([0.53, -0.07, 0.42])
    sim.reset(cube_pos=blind_cube_true)
    qp = QPVelocityController(
        robot, dq_max=1.5, joint_margin=0.05,
        pos_weight=120.0, rot_weight=45.0, damping_weight=1e-2, posture_weight=0.05,
    )

    dt_sim = sim.dt
    substeps = 5
    dt_ctrl = dt_sim * substeps
    Kp, Ko = 10.0, 8.0

    renderer = mujoco.Renderer(sim.model, height=360, width=480)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.50, 0.08, 0.45]
    cam.distance = 1.25
    cam.azimuth = 138.0
    cam.elevation = -24.0
    gif_frames: list[np.ndarray] = []

    from src.planning.trajectory import CartesianTrajectory
    q_cmd, _ = sim.get_arm_state()

    def move_to_pose(p_target: np.ndarray, R_target: np.ndarray, duration: float = 1.4, settle_s: float = 0.2) -> None:
        nonlocal q_cmd
        ee_s, R_s = robot.forward_kinematics(q_cmd, sim.get_gripper_width())
        traj = CartesianTrajectory(ee_s, R_s, p_target, R_target, duration=duration, mode="quintic")
        n_steps = int(round((duration + settle_s) / dt_ctrl))
        for k_m in range(n_steps):
            q_c, _ = sim.get_arm_state()
            gw_c = sim.get_gripper_width()
            ep, er, J_c = robot.fk_and_jacobian(q_c, gripper_width=gw_c)
            smp = traj.sample(min(k_m * dt_ctrl, duration))
            e_p_c, e_r_c, _ = compute_pose_error(smp.pos, smp.rot, ep, er)
            st = qp.solve(q_c, J_c, np.concatenate([smp.vel + Kp * e_p_c, smp.omega + Ko * e_r_c]))
            q_cmd = np.clip(q_cmd + st.dq_cmd * dt_ctrl, robot.q_min + 0.02, robot.q_max - 0.02)
            sim.set_arm_position(q_cmd)
            sim.open_gripper()
            sim.step(substeps)
            if k_m % 8 == 0:
                renderer.update_scene(sim.data, camera=cam)
                gif_frames.append(renderer.render().copy())

    def capture_median_estimate(detect_fn, n_frames: int = 5):
        """第 3 步：停稳原地连拍 N 帧取中值，压低随机深度噪声。"""
        samples_pos = []
        last_rgb, last_depth, last_det = None, None, None
        q_c, _ = sim.get_arm_state()
        gw_c = sim.get_gripper_width()
        for _ in range(n_frames):
            rgb_i, depth_i, fovy_i = sim.get_wrist_rgbd(width=320, height=240)
            det_i = detect_fn(rgb_i, depth_i, fovy_i, q_c, gw_c, rng=rng)
            if det_i.found and det_i.pos_base is not None:
                samples_pos.append(det_i.pos_base)
                last_rgb, last_depth, last_det = rgb_i, depth_i, det_i
        if not samples_pos:
            return None, None, None, None
        return np.median(np.vstack(samples_pos), axis=0), last_rgb, last_depth, last_det

    # 【第 1 步：带重叠率的工作空间网格粗扫】
    scan_waypoints = [
        np.array([0.46, -0.06, 0.72]),
        np.array([0.46, 0.14, 0.72]),
    ]
    cube_est_coarse = None
    place_est_coarse = None
    det_blind_first = None
    det_place_first = None
    rgb_sample = depth_sample = None

    for i_wp, wp in enumerate(scan_waypoints):
        print(f"  [Step 1 粗扫点 {i_wp + 1}] 飞向 {wp} ...")
        move_to_pose(wp, R_down, duration=1.4, settle_s=0.2)
        q_c, _ = sim.get_arm_state()
        gw_c = sim.get_gripper_width()
        rgb_w, depth_w, fovy_w = sim.get_wrist_rgbd(width=320, height=240)
        d_cube = detector.detect(rgb_w, depth_w, fovy_w, q_c, gw_c, rng=rng)
        d_place = detector.detect_place_zone(rgb_w, depth_w, fovy_w, q_c, gw_c, rng=rng)

        if i_wp == 0:
            rgb_sample, depth_sample = rgb_w, depth_w
            det_blind_first, det_place_first = d_cube, d_place

        if d_cube.found and cube_est_coarse is None:
            cube_est_coarse = d_cube.pos_base.copy()
            print(f"    -> 发现蓝色方块: {cube_est_coarse} | 贴边={d_cube.is_clipped}")
        if d_place.found and place_est_coarse is None:
            place_est_coarse = d_place.pos_base.copy()
            print(f"    -> 发现绿色放置区: {place_est_coarse} | 贴边={d_place.is_clipped}")

        # 两个目标都找到就提前结束粗扫
        if cube_est_coarse is not None and place_est_coarse is not None:
            break

    # 【第 4 步兜底检查】
    if cube_est_coarse is None or place_est_coarse is None:
        raise RuntimeError("TARGET_NOT_FOUND: 网格粗扫后仍未找全物体与放置区，安全中止！")

    place_pos_true, _ = sim.get_place_pose()
    coarse_place_err_mm = float(np.linalg.norm((place_est_coarse - place_pos_true) * 1000.0))

    # 【第 2 步 + 第 3 步：贴边检查 → 主动居中重拍 → 原地 5 帧中值融合】
    est_pick_pos = cube_est_coarse.copy()
    if det_blind_first is not None and not det_blind_first.is_clipped:
        # 当前已在方块完整视野内，原地连拍 5 帧取中值
        med_cube, _, _, det_blind = capture_median_estimate(detector.detect, n_frames=5)
        if med_cube is not None:
            est_pick_pos = med_cube
        print(f"  [Step 3 方块 5 帧中值] 估计={est_pick_pos}")
    else:
        det_blind = det_blind_first

    est_place_pos = place_est_coarse.copy()
    place_recentered_rgb = place_recentered_det = None
    if det_place_first is not None and det_place_first.is_clipped:
        # 补偿相机偏置 (+0.065 y in world when R_down) 让镜头正对粗糙放置区中心！
        p_recenter = np.array([place_est_coarse[0], place_est_coarse[1] - 0.065, 0.72])
        print(f"  [Step 2 主动重拍] 检测到放置区贴边截断！自动飞往 {p_recenter} 居中重拍 ...")
        move_to_pose(p_recenter, R_down, duration=1.2, settle_s=0.2)
        med_place, place_recentered_rgb, _, place_recentered_det = capture_median_estimate(
            detector.detect_place_zone, n_frames=5
        )
        if med_place is not None:
            est_place_pos = med_place
        print(f"  [Step 3 放置区 5 帧中值] 估计={est_place_pos}")

    q0, _ = sim.get_arm_state()
    grip0 = sim.get_gripper_width()
    detect_err_mm = float(np.linalg.norm((est_pick_pos - blind_cube_true) * 1000.0))
    place_det_err_mm = float(np.linalg.norm((est_place_pos - place_pos_true) * 1000.0))
    print(f"最终视觉估计抓取坐标 : {est_pick_pos} (3D 误差 {detect_err_mm:.2f} mm)")
    print(f"最终视觉估计放置坐标 : {est_place_pos} (粗扫误差 {coarse_place_err_mm:.2f} mm -> 重拍后 {place_det_err_mm:.2f} mm)")

    # 保存双目标检测与重拍对比原始数据（供文档画图）
    fig_img_path = result_dir / "module6_wrist_rgbd_sample.png"
    save_dict = {
        "rgb": rgb_sample,
        "depth": depth_sample,
        "bbox": np.array(det_blind_first.bbox_xyxy, dtype=int),
        "uv": np.array(det_blind_first.pixel_uv, dtype=float),
        "place_bbox": np.array(det_place_first.bbox_xyxy, dtype=int),
        "place_uv": np.array(det_place_first.pixel_uv, dtype=float),
    }
    if place_recentered_rgb is not None and place_recentered_det is not None:
        save_dict["place_re_rgb"] = place_recentered_rgb
        save_dict["place_re_bbox"] = np.array(place_recentered_det.bbox_xyxy, dtype=int)
        save_dict["place_re_uv"] = np.array(place_recentered_det.pixel_uv, dtype=float)
    np.savez(result_dir / "module6_wrist_rgbd_raw.npz", **save_dict)
    plt.imsave(fig_img_path, rgb_sample)

    # 完全用视觉估计值 est_pick_pos 和 est_place_pos 规划并执行抓取放置！
    ee_pos0, ee_rot0 = robot.forward_kinematics(q0, grip0)
    fsm = PickPlaceFSM(
        PickPlaceConfig(),
        pick_pos=est_pick_pos,
        place_pos=est_place_pos,
        grasp_rot=R_down,
        start_pos=ee_pos0,
        start_rot=ee_rot0,
    )

    qp_failures = 0
    max_cube_z = float(blind_cube_true[2])

    for k in range(int(round(16.0 / dt_ctrl))):
        t = k * dt_ctrl
        q_cur, _ = sim.get_arm_state()
        gw = sim.get_gripper_width()
        ee_pos, ee_rot, J = robot.fk_and_jacobian(q_cur, gripper_width=gw)
        sample, g_open = fsm.update(t, dt_ctrl, ee_pos, ee_rot, gw)
        e_p, e_r, _ = compute_pose_error(sample.pos, sample.rot, ee_pos, ee_rot)
        step = qp.solve(q_cur, J, np.concatenate([sample.vel + Kp * e_p, sample.omega + Ko * e_r]))
        if not step.success:
            qp_failures += 1

        q_cmd = np.clip(q_cmd + step.dq_cmd * dt_ctrl, robot.q_min + 0.02, robot.q_max - 0.02)
        sim.set_arm_position(q_cmd)
        sim.open_gripper() if g_open else sim.close_gripper()
        sim.step(substeps)

        cpos, _ = sim.get_object_pose()
        max_cube_z = max(max_cube_z, float(cpos[2]))

        if k % 8 == 0:
            renderer.update_scene(sim.data, camera=cam)
            gif_frames.append(renderer.render().copy())
        if fsm.is_done:
            for _ in range(50):
                sim.step(substeps)
            renderer.update_scene(sim.data, camera=cam)
            gif_frames.append(renderer.render().copy())
            break
    renderer.close()

    final_cube_pos, _ = sim.get_object_pose()
    place_xy_err_mm = float(np.linalg.norm(final_cube_pos[:2] - place_pos_true[:2]) * 1000.0)
    lift_cm = (max_cube_z - float(blind_cube_true[2])) * 100.0
    gif_path = result_dir / "pick_place_blind_demo.gif"
    save_gif(gif_frames, gif_path, fps=12)

    print(f"盲抓最终状态     : {fsm.phase.value} | 重试次数: {fsm.retries_used}")
    print(f"方块最大抬起高度 : {lift_cm:.1f} cm")
    print(f"最终放置 XY 误差 : {place_xy_err_mm:.2f} mm")
    print(f"OSQP 求解失败数  : {qp_failures}")
    print(f"盲抓 GIF 已保存  : {gif_path} ({len(gif_frames)} 帧)")

    metrics = {
        "n_trials": n_trials,
        "found_count": found_count,
        "depth_noise_std_mm": depth_noise_std * 1000.0,
        "calib_residual_mm": (calib_residual * 1000.0).tolist(),
        "xy_rmse_mm": xy_rmse_mm,
        "pos_3d_rmse_mm": pos_3d_rmse_mm,
        "max_xy_err_mm": max_xy_err_mm,
        "max_3d_err_mm": max_3d_err_mm,
        "xy_errs_mm": xy_errs_mm,
        "true_xy": true_xy_list,
        "est_xy": est_xy_list,
        "blind_pick": {
            "cube_true_init": blind_cube_true.tolist(),
            "cube_est_init": est_pick_pos.tolist(),
            "vision_err_3d_mm": detect_err_mm,
            "place_true": place_pos_true.tolist(),
            "place_est": est_place_pos.tolist(),
            "place_coarse_err_mm": coarse_place_err_mm,
            "place_vision_err_3d_mm": place_det_err_mm,
            "place_recentered": bool(place_recentered_rgb is not None),
            "final_phase": fsm.phase.value,
            "retries_used": fsm.retries_used,
            "lift_height_cm": lift_cm,
            "place_xy_err_mm": place_xy_err_mm,
            "final_cube_z_m": float(final_cube_pos[2]),
            "qp_failures": qp_failures,
        },
    }
    out_json = result_dir / "module6_perception_check.json"
    with out_json.open("w", encoding="utf-8") as f:
        json.dump(metrics, f, ensure_ascii=False, indent=2)
    print("指标已保存       :", out_json)

    checks = {
        "20 组随机位姿检出率 100%": found_count == n_trials,
        "视觉 3D 定位 RMSE < 10 mm": pos_3d_rmse_mm < 10.0,
        "盲抓状态机顺利抵达 DONE": fsm.phase == Phase.DONE,
        "盲抓真实抬起高度 > 8 cm": lift_cm > 8.0,
        "盲抓最终放置 XY 误差 < 35 mm": place_xy_err_mm < 35.0,
        "OSQP 求解 0 失败": qp_failures == 0,
    }
    print("\n========== 通过判据 ==========")
    all_ok = True
    for name, ok in checks.items():
        print(f"[{'PASS' if ok else 'FAIL'}] {name}")
        all_ok = all_ok and ok

    if not all_ok:
        raise SystemExit("模块6（腕部 Eye-in-Hand 视觉与盲抓）验证未通过")
    print("\n模块6验证通过：已彻底去掉上帝视角，实现腕部 RGB-D 闭环盲抓！")


if __name__ == "__main__":
    main()
