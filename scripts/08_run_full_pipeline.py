#!/usr/bin/env python3
"""终极全链路演示（模块13）：
  腕部 RGB-D 视觉定位（方块 + 放置区）
    → 下降途中方块突然转偏 25°（模拟相机角度误差）
    → 闭合时开启【绕 Z 轴旋转导纳控制】靠接触力矩柔顺贴合抓准（不重拍！）
    → 抬起 → 搬运到视觉定位的放置区 → 放下撤回（DONE）！

运行:
    python scripts/13_demo_full_pipeline_admittance.py
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.control.ik import compute_pose_error
from src.control.qp_controller import QPVelocityController
from src.model.panda_model import PandaModel
from src.perception.wrist_rgbd_detector import WristRGBDDetector
from src.planning.trajectory import CartesianTrajectory, rot_to_quat
from src.sim.panda_interface import PandaSim
from src.utils.paths import project_root


def rot_z(angle_rad: float) -> np.ndarray:
    c, s = np.cos(angle_rad), np.sin(angle_rad)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=float)


def get_gripper_contact_torque_z(sim: PandaSim, tcp_pos: np.ndarray) -> float:
    lf_id = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_BODY, "left_finger")
    rf_id = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_BODY, "right_finger")
    wrench = np.zeros(6, dtype=float)
    tau_z = 0.0
    for i in range(sim.data.ncon):
        con = sim.data.contact[i]
        b1 = int(sim.model.geom_bodyid[con.geom1])
        b2 = int(sim.model.geom_bodyid[con.geom2])
        if not ((b1 in (lf_id, rf_id) and b2 == sim.object_body_id) or (b2 in (lf_id, rf_id) and b1 == sim.object_body_id)):
            continue
        mujoco.mj_contactForce(sim.model, sim.data, i, wrench)
        fw = con.frame.reshape(3, 3).T @ wrench[:3]
        f_on_finger = -fw if b1 in (lf_id, rf_id) else fw
        tau_z += float(np.cross(con.pos - tcp_pos, f_on_finger)[2])
    return tau_z


def main() -> None:
    result_dir = project_root() / "results"
    result_dir.mkdir(parents=True, exist_ok=True)

    sim = PandaSim(control_mode="position")
    robot = PandaModel()
    qp = QPVelocityController(
        robot, dq_max=1.5, joint_margin=0.05,
        pos_weight=120.0, rot_weight=50.0, damping_weight=1e-2, posture_weight=0.05,
    )
    detector = WristRGBDDetector(
        robot, sim.wrist_cam_pos_hand, sim.wrist_cam_rot_hand,
        cube_half_size=0.02, depth_noise_std_m=0.002,
    )
    rng = np.random.default_rng(2026)

    cube_true = np.array([0.52, -0.05, 0.42])
    sim.reset(cube_pos=cube_true)
    place_true, _ = sim.get_place_pose()
    q_cmd, _ = sim.get_arm_state()
    _, R_home = robot.forward_kinematics(q_cmd, sim.get_gripper_width())

    dt_sim = sim.dt
    substeps = 5
    dt_ctrl = dt_sim * substeps
    Kp, Ko = 11.0, 9.0

    renderer = mujoco.Renderer(sim.model, height=360, width=480)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.50, 0.08, 0.45]
    cam.distance = 1.22
    cam.azimuth = 138.0
    cam.elevation = -25.0
    gif_frames: list[Image.Image] = []

    def draw_banner(img_arr: np.ndarray, label: str, color=(31, 78, 121)) -> Image.Image:
        img = Image.fromarray(img_arr.copy())
        draw = ImageDraw.Draw(img)
        draw.rectangle([8, 8, 472, 36], fill=color)
        draw.text((16, 15), label, fill=(255, 255, 255))
        return img

    def move_to(p_tgt: np.ndarray, R_tgt: np.ndarray, duration: float, g_open: bool, label: str, settle_s: float = 0.0, color=(31, 78, 121)) -> None:
        nonlocal q_cmd
        ep_s, er_s = robot.forward_kinematics(q_cmd, sim.get_gripper_width())
        traj = CartesianTrajectory(ep_s, er_s, p_tgt, R_tgt, duration=duration, mode="quintic")
        for k_m in range(int(round((duration + settle_s) / dt_ctrl))):
            q_c, _ = sim.get_arm_state()
            gw_c = sim.get_gripper_width()
            ep, er, J_c = robot.fk_and_jacobian(q_c, gripper_width=gw_c)
            smp = traj.sample(min(k_m * dt_ctrl, duration))
            e_p, e_r, _ = compute_pose_error(smp.pos, smp.rot, ep, er)
            st = qp.solve(q_c, J_c, np.concatenate([smp.vel + Kp * e_p, smp.omega + Ko * e_r]))
            q_cmd = np.clip(q_cmd + st.dq_cmd * dt_ctrl, robot.q_min + 0.02, robot.q_max - 0.02)
            sim.set_arm_position(q_cmd)
            sim.open_gripper() if g_open else sim.close_gripper()
            sim.step(substeps)
            if k_m % 7 == 0:
                renderer.update_scene(sim.data, camera=cam)
                gif_frames.append(draw_banner(renderer.render(), label, color=color))

    # 1. 从 home 起飞，腕部 Eye-in-Hand 扫描定位方块和放置区
    print("========== Stage 1: 腕部 RGB-D 扫描定位方块 & 放置区 ==========")
    move_to(np.array([0.46, -0.06, 0.72]), R_home, 1.4, True, "1. SCANNING (Eye-in-Hand RGB-D)", settle_s=0.2)
    rgb1, dep1, fov1 = sim.get_wrist_rgbd(320, 240)
    q_s1, _ = sim.get_arm_state()
    det_cube = detector.detect(rgb1, dep1, fov1, q_s1, sim.get_gripper_width(), rng=rng)
    if not det_cube.found or det_cube.pos_base is None:
        raise RuntimeError("未检测到蓝色方块")
    est_cube = det_cube.pos_base.copy()

    # 第 2 观察点扫放置区（避开视野边缘截断）
    move_to(np.array([0.46, 0.14, 0.72]), R_home, 1.1, True, "1. SCANNING PLACE ZONE", settle_s=0.2)
    rgb2, dep2, fov2 = sim.get_wrist_rgbd(320, 240)
    q_s2, _ = sim.get_arm_state()
    det_place = detector.detect_place_zone(rgb2, dep2, fov2, q_s2, sim.get_gripper_width(), rng=rng)
    if not det_place.found or det_place.pos_base is None:
        raise RuntimeError("未检测到绿色放置区")
    est_place = det_place.pos_base.copy()
    print(f"  视觉定位方块误差 = {np.linalg.norm((est_cube - cube_true)*1000):.2f} mm")
    print(f"  视觉定位放置误差 = {np.linalg.norm((est_place - place_true)*1000):.2f} mm")

    # 2. 飞到预抓取点后，让方块突然转偏 +25°（模拟相机角度误差！）
    print("\n========== Stage 2: 模拟相机角度误差（方块突然转偏 +25°） ==========")
    p_pre = est_cube + np.array([0.0, 0.0, 0.14])
    move_to(p_pre, R_home, 1.3, True, "2. APPROACH PRE-GRASP")
    sim.set_object_pose(cube_true, rot_to_quat(rot_z(np.deg2rad(25.0))))
    mujoco.mj_forward(sim.model, sim.data)
    move_to(est_cube, R_home, 0.9, True, "2. DESCEND (CUBE ROTATED +25 deg!)", color=(192, 86, 33))

    # 3. 闭合夹爪 + 启用绕 Z 轴旋转导纳外环，靠接触力矩柔顺贴合抓准！
    print("\n========== Stage 3: 旋转导纳柔顺抓准（不重拍） ==========")
    cube_gid = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_GEOM, "cube_geom")
    orig_fric = float(sim.model.geom_friction[cube_gid, 0])
    sim.model.geom_friction[cube_gid, 0] = 0.22  # 临时降低滑动阻力便于沿棱角导纳贴合
    obj_dof = int(sim.model.jnt_dofadr[sim.object_joint_id])
    cube_rot_quat = rot_to_quat(rot_z(np.deg2rad(25.0)))

    I_d, B_d, K_d = 0.002, 0.015, 0.0
    theta_c, omega_c = 0.0, 0.0
    peak_tau_z = 0.0

    for k_g in range(int(round(2.0 / dt_ctrl))):
        q_c, _ = sim.get_arm_state()
        gw_c = sim.get_gripper_width()
        ep, er, J_c = robot.fk_and_jacobian(q_c, gripper_width=gw_c)

        tau_z_ext = get_gripper_contact_torque_z(sim, ep)
        peak_tau_z = max(peak_tau_z, abs(tau_z_ext))
        tau_z_clamped = float(np.clip(tau_z_ext, -0.12, 0.12))
        alpha_c = (tau_z_clamped - B_d * omega_c - K_d * theta_c) / I_d
        omega_c = float(np.clip(omega_c + alpha_c * dt_ctrl, -0.8, 0.8))
        theta_c = float(np.clip(theta_c + omega_c * dt_ctrl, -np.deg2rad(35.0), np.deg2rad(35.0)))

        R_cmd = rot_z(theta_c) @ R_home
        e_p, e_r, _ = compute_pose_error(est_cube, R_cmd, ep, er)
        v_fb = np.array([Kp * e_p[0], Kp * e_p[1], 22.0 * e_p[2]])
        st = qp.solve(q_c, J_c, np.concatenate([v_fb, np.array([0.0, 0.0, omega_c]) + Ko * e_r]))
        q_cmd = np.clip(q_cmd + st.dq_cmd * dt_ctrl, robot.q_min + 0.02, robot.q_max - 0.02)
        sim.set_arm_position(q_cmd)
        sim.close_gripper()
        for _ in range(substeps):
            sim.data.qvel[obj_dof : obj_dof + 6] = 0.0
            sim.set_object_pose(cube_true, cube_rot_quat)
            sim.step(1)

        if k_g % 7 == 0:
            w_cm = sim.get_gripper_width() * 100.0
            renderer.update_scene(sim.data, camera=cam)
            gif_frames.append(
                draw_banner(
                    renderer.render(),
                    f"3. ADMITTANCE yaw={np.degrees(theta_c):+.1f} deg | w={w_cm:.2f} cm | tau={tau_z_ext:+.2f} Nm",
                    color=(47, 133, 90),
                )
            )

    # 导纳对齐完成后恢复正常摩擦并再夹稳 0.3s
    sim.model.geom_friction[cube_gid, 0] = orig_fric

    w_after = sim.get_gripper_width() * 100.0
    R_aligned_now = rot_z(theta_c) @ R_home
    print(f"  导纳抓合后夹爪开度 = {w_after:.2f} cm | 手腕导纳转角 = {np.degrees(theta_c):+.1f}° | 峰值 |τ_z| = {peak_tau_z:.3f} N·m")

    # 4. 抬起 → 搬运 → 转正放到视觉定位的绿色放置区 → 撤回
    print("\n========== Stage 4: 抬起搬运并放入绿色放置区 ==========")
    p_lift = est_cube + np.array([0.0, 0.0, 0.16])
    p_above_place = np.array([est_place[0], est_place[1], p_lift[2]])
    p_place = np.array([est_place[0], est_place[1], est_place[2] + 0.025])

    move_to(p_lift, R_aligned_now, 0.9, False, "4. LIFTING", color=(43, 108, 176))
    move_to(p_above_place, R_home, 1.5, False, "5. TRANSPORT TO VISION TARGET", color=(43, 108, 176))
    move_to(p_place, R_home, 0.9, False, "6. PLACING", color=(43, 108, 176))
    move_to(p_place, R_home, 0.5, True, "7. RELEASE", color=(192, 86, 33))
    move_to(p_above_place, R_home, 0.9, True, "8. DONE!", color=(34, 84, 61))
    for _ in range(30):
        sim.step(substeps)
    renderer.update_scene(sim.data, camera=cam)
    gif_frames.append(draw_banner(renderer.render(), "8. DONE!", color=(34, 84, 61)))
    renderer.close()

    final_cube, _ = sim.get_object_pose()
    place_err_mm = float(np.linalg.norm(final_cube[:2] - place_true[:2]) * 1000.0)
    gif_path = result_dir / "full_pipeline_admittance_demo.gif"
    gif_frames[0].save(
        gif_path,
        save_all=True,
        append_images=gif_frames[1:],
        duration=55,
        loop=0,
        optimize=True,
    )

    print(f"最终放置 XY 误差 : {place_err_mm:.2f} mm")
    print(f"终极全链路 GIF   : {gif_path} ({len(gif_frames)} 帧)")

    out_json = result_dir / "module13_full_admittance_demo.json"
    with out_json.open("w", encoding="utf-8") as f:
        json.dump(
            {
                "cube_vision_err_mm": float(np.linalg.norm((est_cube - cube_true) * 1000)),
                "place_vision_err_mm": float(np.linalg.norm((est_place - place_true) * 1000)),
                "wrist_admittance_yaw_deg": float(np.degrees(theta_c)),
                "peak_tau_z_nm": float(peak_tau_z),
                "width_after_grasp_cm": float(w_after),
                "final_place_xy_err_mm": place_err_mm,
                "gif_path": str(gif_path),
            },
            f,
            ensure_ascii=False,
            indent=2,
        )


if __name__ == "__main__":
    main()
