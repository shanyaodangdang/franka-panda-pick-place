#!/usr/bin/env python3
"""模块4验证脚本：五次多项式 + 四元数 SLERP 笛卡尔平滑轨迹规划对比实验。

实验内容:
  1. 数学自检：旋转矩阵 ↔ 四元数往返误差、SLERP 正交性、双重覆盖最短路径 (q vs -q)
  2. 对比实验：同一组“平移 + 60° 旋转”目标，对比【匀速直线】vs【五次多项式 + SLERP】
     通过 Pinocchio + OSQP 任务空间 QP 控制器跟踪，定量比较启停冲击（峰值关节加速度）、
     跟踪 RMSE 和终点误差。

运行:
    python scripts/04_check_trajectory.py
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.control.ik import compute_pose_error
from src.control.qp_controller import QPVelocityController
from src.model.panda_model import PandaModel
from src.planning.trajectory import (
    CartesianTrajectory,
    quat_to_rot,
    rot_to_quat,
    slerp_quat,
)
from src.sim.kinematics import rotation_log
from src.utils.paths import project_root


def rot_z(angle_rad: float) -> np.ndarray:
    c, s = np.cos(angle_rad), np.sin(angle_rad)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=float)


def run_tracking(
    robot: PandaModel,
    qp: QPVelocityController,
    traj: CartesianTrajectory,
    dt: float = 0.01,
    Kp: float = 8.0,
    Ko: float = 8.0,
) -> dict:
    """用 Pinocchio + OSQP 跟踪一条笛卡尔轨迹并记录完整指标。"""
    n_steps = int(round(traj.duration / dt))
    q = robot.q_home.copy()

    log_t: list[float] = []
    log_v_des: list[float] = []
    log_a_des: list[float] = []
    log_w_des: list[float] = []
    log_perr_mm: list[float] = []
    log_oerr_deg: list[float] = []
    log_dq: list[np.ndarray] = []
    failures = 0

    for k in range(n_steps + 1):
        t = k * dt
        sample = traj.sample(t)

        pos, rot, J = robot.fk_and_jacobian(q)
        e_p, e_r, _ = compute_pose_error(sample.pos, sample.rot, pos, rot)

        # 前馈速度 + 比例反馈闭环
        v_cmd = sample.vel + Kp * e_p
        w_cmd = sample.omega + Ko * e_r
        twist_cmd = np.concatenate([v_cmd, w_cmd])

        step = qp.solve(q, J, twist_cmd)
        if not step.success:
            failures += 1

        log_t.append(t)
        log_v_des.append(float(np.linalg.norm(sample.vel)))
        log_a_des.append(float(np.linalg.norm(sample.acc)))
        log_w_des.append(float(np.linalg.norm(sample.omega)))
        log_perr_mm.append(float(np.linalg.norm(e_p) * 1000.0))
        log_oerr_deg.append(float(np.degrees(np.linalg.norm(e_r))))
        log_dq.append(step.dq_cmd.copy())

        if k < n_steps:
            q = q + step.dq_cmd * dt

    dq_arr = np.vstack(log_dq)
    # 数值差分估算实际关节加速度（包含 t=0 从静止启动的第一步冲击）
    dq_from_rest = np.vstack([np.zeros((1, 7)), dq_arr])
    ddq_arr = np.diff(dq_from_rest, axis=0) / dt
    max_abs_dq = np.max(np.abs(dq_arr), axis=1)
    max_abs_ddq = np.max(np.abs(ddq_arr), axis=1)

    return {
        "mode": traj.mode,
        "duration_s": traj.duration,
        "dt_s": dt,
        "failures": failures,
        "pos_rmse_mm": float(np.sqrt(np.mean(np.square(log_perr_mm)))),
        "max_pos_err_mm": float(np.max(log_perr_mm)),
        "final_pos_err_mm": float(log_perr_mm[-1]),
        "rot_rmse_deg": float(np.sqrt(np.mean(np.square(log_oerr_deg)))),
        "max_rot_err_deg": float(np.max(log_oerr_deg)),
        "final_rot_err_deg": float(log_oerr_deg[-1]),
        "start_vel_cmd_m_s": float(log_v_des[0]),
        "end_vel_cmd_m_s": float(log_v_des[-1]),
        "peak_vel_cmd_m_s": float(np.max(log_v_des)),
        "peak_joint_vel_rad_s": float(np.max(max_abs_dq)),
        "peak_joint_acc_rad_s2": float(np.max(max_abs_ddq)),
        "start_joint_acc_rad_s2": float(max_abs_ddq[0]),
        "t": log_t,
        "v_des": log_v_des,
        "a_des": log_a_des,
        "w_des": log_w_des,
        "pos_err_mm": log_perr_mm,
        "rot_err_deg": log_oerr_deg,
        "max_abs_dq": max_abs_dq.tolist(),
        "max_abs_ddq": max_abs_ddq.tolist(),
    }


def main() -> None:
    np.set_printoptions(precision=5, suppress=True)
    robot = PandaModel()
    qp = QPVelocityController(robot, dq_max=1.5, joint_margin=0.05)

    print("========== 1. 四元数与 SLERP 数学自检 ==========")
    p_start, R_start = robot.forward_kinematics(robot.q_home)
    q0 = rot_to_quat(R_start)
    R_roundtrip = quat_to_rot(q0)
    roundtrip_deg = float(np.degrees(np.linalg.norm(rotation_log(R_roundtrip @ R_start.T))))

    # 故意把目标四元数取反，测试 SLERP 是否仍走最短路径
    R_goal = rot_z(np.deg2rad(60.0)) @ R_start
    q1 = rot_to_quat(R_goal)
    q_mid_pos = slerp_quat(q0, q1, 0.5)
    q_mid_neg = slerp_quat(q0, -q1, 0.5)
    R_mid_pos = quat_to_rot(q_mid_pos)
    R_mid_neg = quat_to_rot(q_mid_neg)
    double_cover_err = float(np.degrees(np.linalg.norm(rotation_log(R_mid_pos @ R_mid_neg.T))))
    ortho_err = float(np.max(np.abs(R_mid_pos.T @ R_mid_pos - np.eye(3))))

    print(f"旋转矩阵 ↔ 四元数往返误差   : {roundtrip_deg:.3e} deg")
    print(f"SLERP 双重覆盖 (q vs -q) 差 : {double_cover_err:.3e} deg")
    print(f"插值中点正交性误差 ||RᵀR-I||: {ortho_err:.3e}")

    print("\n========== 2. 匀速直线 vs 五次多项式 + SLERP 对比 ==========")
    p_goal = np.array([0.48, 0.24, 0.46])
    T = 2.0

    traj_lin = CartesianTrajectory(p_start, R_start, p_goal, R_goal, duration=T, mode="linear")
    traj_qui = CartesianTrajectory(p_start, R_start, p_goal, R_goal, duration=T, mode="quintic")

    res_lin = run_tracking(robot, qp, traj_lin)
    res_qui = run_tracking(robot, qp, traj_qui)

    for label, r in (("匀速直线 (Linear)", res_lin), ("五次多项式+SLERP", res_qui)):
        print(
            f"[{label}] pos_RMSE={r['pos_rmse_mm']:.4f} mm | rot_RMSE={r['rot_rmse_deg']:.4f} deg | "
            f"peak|dq|={r['peak_joint_vel_rad_s']:.3f} rad/s | "
            f"start|ddq|={r['start_joint_acc_rad_s2']:.2f} rad/s² | "
            f"peak|ddq|={r['peak_joint_acc_rad_s2']:.2f} rad/s²"
        )

    acc_reduction_pct = (
        (res_lin["peak_joint_acc_rad_s2"] - res_qui["peak_joint_acc_rad_s2"])
        / res_lin["peak_joint_acc_rad_s2"]
        * 100.0
    )
    print(f"峰值关节加速度冲击降低: {acc_reduction_pct:.1f}%")

    out_path = project_root() / "results" / "module4_trajectory_check.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "math_checks": {
            "roundtrip_deg": roundtrip_deg,
            "double_cover_err_deg": double_cover_err,
            "ortho_err": ortho_err,
        },
        "linear": res_lin,
        "quintic": res_qui,
        "peak_acc_reduction_pct": float(acc_reduction_pct),
    }
    with out_path.open("w", encoding="utf-8") as f:
        json.dump(payload, f, ensure_ascii=False, indent=2)
    print("指标已保存:", out_path)

    checks = {
        "四元数往返误差 < 1e-6 deg": roundtrip_deg < 1e-6,
        "SLERP 双重覆盖误差 < 1e-6 deg": double_cover_err < 1e-6,
        "插值旋转矩阵正交误差 < 1e-12": ortho_err < 1e-12,
        "五次轨迹起止期望速度为 0": res_qui["start_vel_cmd_m_s"] == 0.0 and res_qui["end_vel_cmd_m_s"] == 0.0,
        "五次轨迹跟踪 0 失败且 RMSE < 0.5 mm": res_qui["failures"] == 0 and res_qui["pos_rmse_mm"] < 0.5,
        "五次轨迹峰值关节加速度显著低于匀速": res_qui["peak_joint_acc_rad_s2"] < res_lin["peak_joint_acc_rad_s2"] * 0.5,
    }
    print("\n========== 通过判据 ==========")
    all_ok = True
    for name, ok in checks.items():
        print(f"[{'PASS' if ok else 'FAIL'}] {name}")
        all_ok = all_ok and ok

    if not all_ok:
        raise SystemExit("模块4验证未通过")
    print("\n模块4（笛卡尔平滑轨迹规划）验证全部通过。")


if __name__ == "__main__":
    main()
