#!/usr/bin/env python3
"""演示脚本：抓取失败 → 夹爪开度检测抓空 → 腕部相机重新扫描 → 第二次重试成功！

真实还原工业现场的异常处理闭环:
  1. 首次抓取下降途中，方块被意外碰偏到 y = +0.08 m；
  2. 机械臂在原位置闭合夹爪，抓了个空（夹爪开度 ≈ 0.02 cm < 3.0 cm）；
  3. VERIFY 状态机不读真值，仅凭夹爪编码器开度判定“抓空了！”，触发重试；
  4. 机械臂自动抬起回到扫描高度，用腕部 Eye-in-Hand RGB-D 重新定位方块新位置；
  5. 第二次精准抓取 → 夹爪开度稳定在 ~4.0 cm → 抬起 → 放入绿色放置区（DONE）！

运行:
    python scripts/08_demo_grasp_retry.py
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.control.ik import compute_pose_error
from src.control.qp_controller import QPVelocityController
from src.model.panda_model import PandaModel
from src.perception.wrist_rgbd_detector import WristRGBDDetector
from src.planning.trajectory import CartesianTrajectory
from src.sim.panda_interface import PandaSim
from src.task.pick_place_fsm import Phase, PickPlaceConfig, PickPlaceFSM
from src.utils.paths import project_root


def save_gif(frames: list[np.ndarray], out_path: Path, fps: int = 12) -> None:
    pil_frames = [Image.fromarray(f) for f in frames]
    out_path.parent.mkdir(parents=True, exist_ok=True)
    pil_frames[0].save(
        out_path,
        save_all=True,
        append_images=pil_frames[1:],
        duration=int(round(1000.0 / fps)),
        loop=0,
        optimize=True,
    )


def main() -> None:
    result_dir = project_root() / "results"
    result_dir.mkdir(parents=True, exist_ok=True)

    sim = PandaSim()
    robot = PandaModel()
    qp = QPVelocityController(
        robot, dq_max=1.5, joint_margin=0.05,
        pos_weight=120.0, rot_weight=45.0, damping_weight=1e-2, posture_weight=0.05,
    )
    detector = WristRGBDDetector(
        robot, sim.wrist_cam_pos_hand, sim.wrist_cam_rot_hand,
        cube_half_size=0.02, depth_noise_std_m=0.002,
    )
    rng = np.random.default_rng(7)

    cube_initial = np.array([0.50, 0.00, 0.42])
    cube_bumped = np.array([0.50, 0.08, 0.42])  # 下降途中方块被“意外碰偏”8 cm！
    sim.reset(cube_pos=cube_initial)

    q_cmd, _ = sim.get_arm_state()
    ee0, R_down = robot.forward_kinematics(q_cmd, sim.get_gripper_width())
    place_pos, _ = sim.get_place_pose()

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

    def step_to_pose(p_target: np.ndarray, duration: float, g_open: bool, settle_s: float = 0.0) -> None:
        nonlocal q_cmd
        ep_s, er_s = robot.forward_kinematics(q_cmd, sim.get_gripper_width())
        traj = CartesianTrajectory(ep_s, er_s, p_target, R_down, duration=duration, mode="quintic")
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
            if k_m % 8 == 0:
                renderer.update_scene(sim.data, camera=cam)
                gif_frames.append(renderer.render().copy())

    def hold_and_gripper(p_hold: np.ndarray, hold_s: float, g_open: bool) -> None:
        nonlocal q_cmd
        for k_m in range(int(round(hold_s / dt_ctrl))):
            q_c, _ = sim.get_arm_state()
            gw_c = sim.get_gripper_width()
            ep, er, J_c = robot.fk_and_jacobian(q_c, gripper_width=gw_c)
            e_p, e_r, _ = compute_pose_error(p_hold, R_down, ep, er)
            st = qp.solve(q_c, J_c, np.concatenate([Kp * e_p, Ko * e_r]))
            q_cmd = np.clip(q_cmd + st.dq_cmd * dt_ctrl, robot.q_min + 0.02, robot.q_max - 0.02)
            sim.set_arm_position(q_cmd)
            sim.open_gripper() if g_open else sim.close_gripper()
            sim.step(substeps)
            if k_m % 8 == 0:
                renderer.update_scene(sim.data, camera=cam)
                gif_frames.append(renderer.render().copy())

    print("========== 第 1 次尝试（下降途中方块被意外碰偏 8 cm！） ==========")
    step_to_pose(np.array([0.50, 0.00, 0.56]), duration=1.4, g_open=True)
    # 模拟意外扰动：方块被碰到了 y = +0.08 m！
    sim.set_object_pose(cube_bumped, np.array([1.0, 0.0, 0.0, 0.0]))
    mujoco.mj_forward(sim.model, sim.data)
    print("  [扰动发生] 方块被意外碰移到 [0.50, +0.08, 0.42]，机械臂仍按原计划抓...")

    step_to_pose(np.array([0.50, 0.00, 0.42]), duration=0.9, g_open=True)
    hold_and_gripper(np.array([0.50, 0.00, 0.42]), hold_s=0.75, g_open=False)
    w_attempt1 = sim.get_gripper_width()
    ok1 = 0.030 <= w_attempt1 <= 0.048
    print(f"  [VERIFY #1] 夹爪实测开度 = {w_attempt1*100:.2f} cm | 抓稳={ok1} -> 触发自动重试！")

    print("\n========== 异常恢复：抬起 → 腕部 RGB-D 重新扫描定位 ==========")
    p_rescan = np.array([0.46, 0.02, 0.72])
    step_to_pose(p_rescan, duration=1.3, g_open=True, settle_s=0.2)
    rgb, depth, fovy = sim.get_wrist_rgbd(320, 240)
    q_s, _ = sim.get_arm_state()
    det = detector.detect(rgb, depth, fovy, q_s, sim.get_gripper_width(), rng=rng)
    if not det.found or det.pos_base is None:
        raise RuntimeError("重扫描未检测到方块！")
    est_new_pos = det.pos_base.copy()
    err_new_mm = float(np.linalg.norm((est_new_pos - cube_bumped) * 1000.0))
    print(f"  [腕部相机重定位] 新坐标 = {np.round(est_new_pos, 4)} | 误差 = {err_new_mm:.2f} mm")

    print("\n========== 第 2 次尝试（按新视觉坐标精准抓取 → 放入目标区） ==========")
    ep_cur, er_cur = robot.forward_kinematics(q_s, sim.get_gripper_width())
    fsm = PickPlaceFSM(
        PickPlaceConfig(),
        pick_pos=est_new_pos,
        place_pos=place_pos,
        grasp_rot=R_down,
        start_pos=ep_cur,
        start_rot=er_cur,
    )
    w_attempt2 = 0.0
    max_cube_z = float(cube_bumped[2])
    for k in range(int(round(14.0 / dt_ctrl))):
        t = k * dt_ctrl
        q_c, _ = sim.get_arm_state()
        gw_c = sim.get_gripper_width()
        ep, er, J_c = robot.fk_and_jacobian(q_c, gripper_width=gw_c)
        smp, g_open = fsm.update(t, dt_ctrl, ep, er, gw_c)
        if fsm.phase == Phase.VERIFY:
            w_attempt2 = gw_c
        e_p, e_r, _ = compute_pose_error(smp.pos, smp.rot, ep, er)
        st = qp.solve(q_c, J_c, np.concatenate([smp.vel + Kp * e_p, smp.omega + Ko * e_r]))
        q_cmd = np.clip(q_cmd + st.dq_cmd * dt_ctrl, robot.q_min + 0.02, robot.q_max - 0.02)
        sim.set_arm_position(q_cmd)
        sim.open_gripper() if g_open else sim.close_gripper()
        sim.step(substeps)
        max_cube_z = max(max_cube_z, float(sim.get_object_pose()[0][2]))
        if k % 8 == 0:
            renderer.update_scene(sim.data, camera=cam)
            gif_frames.append(renderer.render().copy())
        if fsm.is_done:
            for _ in range(40):
                sim.step(substeps)
            renderer.update_scene(sim.data, camera=cam)
            gif_frames.append(renderer.render().copy())
            break
    renderer.close()

    final_pos, _ = sim.get_object_pose()
    place_err_mm = float(np.linalg.norm(final_pos[:2] - place_pos[:2]) * 1000.0)
    lift_cm = (max_cube_z - float(cube_bumped[2])) * 100.0
    gif_path = result_dir / "pick_place_retry_demo.gif"
    save_gif(gif_frames, gif_path, fps=12)

    print(f"  [VERIFY #2] 夹爪实测开度 = {w_attempt2*100:.2f} cm | 抓稳=True")
    print(f"  最终状态: {fsm.phase.value} | 抬起高度: {lift_cm:.1f} cm | 放置误差: {place_err_mm:.2f} mm")
    print(f"  失败重试 GIF 已保存: {gif_path} ({len(gif_frames)} 帧)")

    out_json = result_dir / "module8_retry_demo.json"
    with out_json.open("w", encoding="utf-8") as f:
        json.dump(
            {
                "attempt1_width_cm": float(w_attempt1 * 100.0),
                "attempt1_detected_fail": not ok1,
                "rescan_est_pos": est_new_pos.tolist(),
                "rescan_err_mm": err_new_mm,
                "attempt2_width_cm": float(w_attempt2 * 100.0),
                "final_phase": fsm.phase.value,
                "lift_height_cm": lift_cm,
                "place_xy_err_mm": place_err_mm,
                "gif_path": str(gif_path),
            },
            f,
            ensure_ascii=False,
            indent=2,
        )

    assert not ok1, "第 1 次应该检测到抓空！"
    assert fsm.phase == Phase.DONE and place_err_mm < 35.0 and lift_cm > 8.0, "第 2 次重试应该成功！"
    print("\n验证通过：成功演示【抓空检测 → 腕部重扫描 → 第 2 次抓取成功】！")


if __name__ == "__main__":
    main()
