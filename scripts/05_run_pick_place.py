#!/usr/bin/env python3
"""模块5验证脚本：端到端 Pick-and-Place 抓取放置闭环演示（含 GIF 导出）。

完整串联前面已验证的全部独立分层:
  - PandaSim（MuJoCo 物理世界 + 传感器输出）
  - PandaModel（Pinocchio 独立正运动学与几何雅可比）
  - CartesianTrajectory（五次多项式 + 四元数 SLERP）
  - QPVelocityController（OSQP 约束任务空间速度控制）
  - PickPlaceFSM（有限状态机 + 基于夹爪开度的非真值抓取判定）

运行:
    python scripts/05_run_pick_place.py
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
from src.sim.panda_interface import PandaSim
from src.task.pick_place_fsm import Phase, PickPlaceConfig, PickPlaceFSM
from src.utils.paths import project_root


def save_gif(frames: list[np.ndarray], out_path: Path, fps: int = 12) -> None:
    """将渲染帧列表保存为循环播放的演示 GIF。"""
    if not frames:
        return
    pil_frames = [Image.fromarray(frame) for frame in frames]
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

    print("========== 模块5：初始化全链路抓取放置闭环 ==========")
    sim = PandaSim()
    robot = PandaModel()
    qp = QPVelocityController(
        robot,
        dq_max=1.5,
        joint_margin=0.05,
        pos_weight=120.0,
        rot_weight=45.0,
        damping_weight=1e-2,
        posture_weight=0.05,
    )

    # 读取初始观测（注：第 6 章将把 pick_pos 替换为顶视 RGB-D 视觉估计）
    q0, _ = sim.get_arm_state()
    ee_pos0, ee_rot0 = robot.forward_kinematics(q0, sim.get_gripper_width())
    pick_pos_init, _ = sim.get_object_pose()
    place_pos, _ = sim.get_place_pose()

    fsm_cfg = PickPlaceConfig()
    fsm = PickPlaceFSM(
        fsm_cfg,
        pick_pos=pick_pos_init,
        place_pos=place_pos,
        grasp_rot=ee_rot0,
        start_pos=ee_pos0,
        start_rot=ee_rot0,
    )

    # 控制周期 dt_ctrl = 0.01 s (100 Hz)，物理步长 dt_sim = 0.002 s (500 Hz)
    dt_sim = sim.dt
    substeps = 5
    dt_ctrl = dt_sim * substeps
    Kp = 10.0
    Ko = 8.0
    max_time = 16.0
    max_ctrl_steps = int(round(max_time / dt_ctrl))

    # 离屏渲染器，用于导出 GitHub / 简历演示 GIF
    renderer = mujoco.Renderer(sim.model, height=360, width=480)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.50, 0.08, 0.45]
    cam.distance = 1.25
    cam.azimuth = 138.0
    cam.elevation = -24.0
    gif_frames: list[np.ndarray] = []
    gif_stride = 8  # 每 80 ms 录一帧（约 12.5 fps）

    q_cmd = q0.copy()
    log_t: list[float] = []
    log_phase: list[str] = []
    log_tcp_z: list[float] = []
    log_cube_z: list[float] = []
    log_gripper_w: list[float] = []
    log_pos_err_mm: list[float] = []
    log_max_dq: list[float] = []
    qp_failures = 0

    for k in range(max_ctrl_steps):
        t = k * dt_ctrl
        q_cur, _ = sim.get_arm_state()
        grip_w = sim.get_gripper_width()

        # 核心解耦：运动学与雅可比全部由独立的 Pinocchio 计算
        ee_pos, ee_rot, J = robot.fk_and_jacobian(q_cur, gripper_width=grip_w)

        sample, gripper_open = fsm.update(t, dt_ctrl, ee_pos, ee_rot, grip_w)
        e_p, e_r, _ = compute_pose_error(sample.pos, sample.rot, ee_pos, ee_rot)

        twist_cmd = np.concatenate([sample.vel + Kp * e_p, sample.omega + Ko * e_r])
        step_res = qp.solve(q_cur, J, twist_cmd)
        if not step_res.success:
            qp_failures += 1

        # 积分得到下一拍的位置伺服目标，并推进 MuJoCo 真实物理仿真
        q_cmd = robot.clip_q(q_cmd + step_res.dq_cmd * dt_ctrl) if hasattr(robot, "clip_q") else np.clip(
            q_cmd + step_res.dq_cmd * dt_ctrl, robot.q_min + 0.02, robot.q_max - 0.02
        )
        sim.set_arm_position(q_cmd)
        if gripper_open:
            sim.open_gripper()
        else:
            sim.close_gripper()
        sim.step(substeps)

        cube_pos_now, _ = sim.get_object_pose()
        log_t.append(t)
        log_phase.append(fsm.phase.value)
        log_tcp_z.append(float(ee_pos[2]))
        log_cube_z.append(float(cube_pos_now[2]))
        log_gripper_w.append(float(grip_w))
        log_pos_err_mm.append(float(np.linalg.norm(e_p) * 1000.0))
        log_max_dq.append(float(np.max(np.abs(step_res.dq_cmd))))

        if k % gif_stride == 0:
            renderer.update_scene(sim.data, camera=cam)
            gif_frames.append(renderer.render().copy())

        if fsm.is_done:
            # 完成后再多推进 0.5 s 让方块在放置区完全静止
            for _ in range(50):
                sim.step(substeps)
            renderer.update_scene(sim.data, camera=cam)
            gif_frames.append(renderer.render().copy())
            break

    renderer.close()

    # 评估最终结果（仅在任务结束后用仿真真值打分）
    final_cube_pos, _ = sim.get_object_pose()
    xy_err_m = float(np.linalg.norm(final_cube_pos[:2] - place_pos[:2]))
    xy_err_mm = xy_err_m * 1000.0
    cube_max_z = float(np.max(log_cube_z))
    lifted_height_m = cube_max_z - float(pick_pos_init[2])
    total_time_s = float(log_t[-1])
    pos_rmse_mm = float(np.sqrt(np.mean(np.square(log_pos_err_mm))))
    peak_dq = float(np.max(log_max_dq))
    success = bool(fsm.phase == Phase.DONE and xy_err_m < 0.035 and final_cube_pos[2] < 0.44 and lifted_height_m > 0.08)

    print("\n========== 阶段切换日志 ==========")
    for ts, ph in fsm.phase_history:
        print(f"  t = {ts:5.2f} s  ->  {ph}")

    print("\n========== 最终实测指标 ==========")
    print(f"任务状态        : {fsm.phase.value} | 重试次数: {fsm.retries_used}")
    print(f"总耗时          : {total_time_s:.2f} s")
    print(f"方块最大抬起高度: {lifted_height_m*100:.1f} cm")
    print(f"最终放置 XY 误差: {xy_err_mm:.2f} mm (目标 < 35 mm)")
    print(f"最终方块 Z 高度 : {final_cube_pos[2]:.4f} m (桌面 0.40 + 半高 0.02 = 0.42)")
    print(f"闭环位置 RMSE   : {pos_rmse_mm:.3f} mm")
    print(f"峰值关节速度    : {peak_dq:.3f} rad/s (限幅 1.5)")
    print(f"OSQP 求解失败数 : {qp_failures}")

    gif_path = result_dir / "pick_place_demo.gif"
    save_gif(gif_frames, gif_path, fps=12)
    print("演示 GIF 已保存 :", gif_path, f"({len(gif_frames)} 帧)")

    # 保存关键帧快照（用于文档/简历展示）
    metrics = {
        "success": success,
        "final_phase": fsm.phase.value,
        "retries_used": fsm.retries_used,
        "total_time_s": total_time_s,
        "pick_pos_init": pick_pos_init.tolist(),
        "place_pos": place_pos.tolist(),
        "final_cube_pos": final_cube_pos.tolist(),
        "place_xy_err_mm": xy_err_mm,
        "max_lift_height_cm": lifted_height_m * 100.0,
        "pos_rmse_mm": pos_rmse_mm,
        "peak_joint_vel_rad_s": peak_dq,
        "qp_failures": qp_failures,
        "phase_history": [[ts, ph] for ts, ph in fsm.phase_history],
        "t": log_t,
        "phase": log_phase,
        "tcp_z": log_tcp_z,
        "cube_z": log_cube_z,
        "gripper_width_cm": [w * 100.0 for w in log_gripper_w],
        "pos_err_mm": log_pos_err_mm,
        "max_dq": log_max_dq,
    }
    out_json = result_dir / "module5_pick_place_check.json"
    with out_json.open("w", encoding="utf-8") as f:
        json.dump(metrics, f, ensure_ascii=False, indent=2)
    print("指标已保存      :", out_json)

    checks = {
        "状态机顺利抵达 DONE": fsm.phase == Phase.DONE,
        "方块真实抬起高度 > 8 cm": lifted_height_m > 0.08,
        "最终放置 XY 误差 < 35 mm": xy_err_mm < 35.0,
        "方块稳落桌面（Z < 0.44 m）": final_cube_pos[2] < 0.44,
        "OSQP 全程 0 求解失败": qp_failures == 0,
        "演示 GIF 已生成": gif_path.exists() and gif_path.stat().st_size > 10_000,
    }
    print("\n========== 通过判据 ==========")
    all_ok = True
    for name, ok in checks.items():
        print(f"[{'PASS' if ok else 'FAIL'}] {name}")
        all_ok = all_ok and ok

    if not all_ok:
        raise SystemExit("模块5（Pick-and-Place 闭环）验证未通过")
    print("\n模块5验证通过：端到端 Pick-and-Place 抓取放置闭环已跑通！")


if __name__ == "__main__":
    main()
