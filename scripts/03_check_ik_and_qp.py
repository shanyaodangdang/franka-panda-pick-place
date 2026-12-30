#!/usr/bin/env python3
"""模块3验证脚本：DLS 迭代逆运动学 + 零空间优化 + OSQP 任务空间 QP 控制器对比实验。

实验内容:
  1. 实验 A（避奇异对比）：在接近伸直奇异姿态下，对比普通伪逆 (λ=0) 与 DLS 阻尼最小二乘
  2. 实验 B（阻尼系数对比）：对比不同 λ 对收敛步数与最终误差的影响
  3. 实验 C（7-DoF 零空间对比）：同一目标位姿下，有无零空间姿态保持对肘部舒适度 ||q - q_home|| 的影响
  4. 实验 D（QP 约束速度控制）：模拟接近关节限位 + 速度限幅的笛卡尔跟踪，对比 OSQP 与普通伪逆，并测速

运行:
    python scripts/03_check_ik_and_qp.py
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.control.ik import compute_pose_error, solve_ik_dls
from src.control.qp_controller import QPVelocityController
from src.model.panda_model import PandaModel
from src.utils.paths import project_root


def exp_singularity(robot: PandaModel) -> dict:
    """实验 A：接近奇异姿态时，对比普通伪逆 (λ=0) 与自适应 DLS。"""
    print("\n========== 实验 A：奇异点附近——普通伪逆 vs DLS ==========")
    # 构造靠近肘部奇异的初值：σ_min ≈ 0.0166（非常接近奇异点）
    q_sing = np.array([0.0, 0.15, 0.0, -0.35, 0.0, 1.5, -0.7853])
    pos_sing, rot_sing, J_sing = robot.fk_and_jacobian(q_sing)
    sigma_min = float(np.linalg.svd(J_sing, compute_uv=False)[-1])
    print(f"奇异初值最小奇异值 σ_min = {sigma_min:.5f}")

    # 目标：舒适可达的桌面工作位姿
    q_goal = np.array([0.05, 0.0, 0.0, -1.5, 0.0, 1.5, -0.7853])
    pos_des, rot_des = robot.forward_kinematics(q_goal)

    res_pinv = solve_ik_dls(
        robot, pos_des, rot_des, q_init=q_sing,
        damping=0.0, adaptive_damping=False, use_nullspace=False,
        max_joint_step=10.0,  # 放开单步限幅以暴露普通伪逆的真实步长尖峰
        max_iters=150,
    )
    res_dls = solve_ik_dls(
        robot, pos_des, rot_des, q_init=q_sing,
        damping=0.08, adaptive_damping=True, use_nullspace=True,
        max_joint_step=0.15,
        max_iters=150,
    )

    print(
        f"[普通伪逆 λ=0] converged={res_pinv.converged} | iters={res_pinv.iters} | "
        f"pos_err={res_pinv.pos_err_m:.3e} m | rot_err={res_pinv.rot_err_deg:.3e} deg | "
        f"max|dq|_step={res_pinv.max_step_norm:.4f} rad"
    )
    print(
        f"[自适应 DLS]   converged={res_dls.converged} | iters={res_dls.iters} | "
        f"pos_err={res_dls.pos_err_m:.3e} m | rot_err={res_dls.rot_err_deg:.3e} deg | "
        f"max|dq|_step={res_dls.max_step_norm:.4f} rad"
    )
    return {
        "sigma_min_start": sigma_min,
        "pinv": {
            "converged": res_pinv.converged,
            "iters": res_pinv.iters,
            "pos_err_m": res_pinv.pos_err_m,
            "rot_err_deg": res_pinv.rot_err_deg,
            "max_step_norm_rad": res_pinv.max_step_norm,
            "pos_history": res_pinv.pos_history,
        },
        "dls": {
            "converged": res_dls.converged,
            "iters": res_dls.iters,
            "pos_err_m": res_dls.pos_err_m,
            "rot_err_deg": res_dls.rot_err_deg,
            "max_step_norm_rad": res_dls.max_step_norm,
            "pos_history": res_dls.pos_history,
        },
    }


def exp_damping_sweep(robot: PandaModel) -> list[dict]:
    """实验 B：固定阻尼系数 λ 对收敛速度的影响。"""
    print("\n========== 实验 B：不同阻尼系数 λ 收敛对比 ==========")
    pos_des = np.array([0.50, 0.22, 0.44])
    rot_des = robot.forward_kinematics(robot.q_home)[1]
    q_init = robot.q_home.copy()

    lambdas = [0.005, 0.02, 0.05, 0.15, 0.30]
    rows: list[dict] = []
    for lam in lambdas:
        res = solve_ik_dls(
            robot, pos_des, rot_des, q_init=q_init,
            damping=lam, adaptive_damping=False, use_nullspace=False,
            max_iters=250, step_scale=0.8,
        )
        print(
            f"λ={lam:.3f} | converged={res.converged} | iters={res.iters:3d} | "
            f"pos_err={res.pos_err_m:.3e} m | rot_err={res.rot_err_deg:.3e} deg"
        )
        rows.append({
            "lambda": lam,
            "converged": res.converged,
            "iters": res.iters,
            "pos_err_m": res.pos_err_m,
            "rot_err_deg": res.rot_err_deg,
            "pos_history": res.pos_history,
        })
    return rows


def exp_nullspace(robot: PandaModel) -> dict:
    """实验 C：7-DoF 零空间优化对舒适构型保持的作用。"""
    print("\n========== 实验 C：7-DoF 零空间姿态保持对比 ==========")
    pos_des = np.array([0.50, 0.12, 0.44])
    rot_des = robot.forward_kinematics(robot.q_home)[1]
    # 故意给一个“别着胳膊”的初值
    q_awkward = np.array([0.9, -0.4, -0.8, -1.9, 0.6, 2.0, -1.4])

    res_no_ns = solve_ik_dls(
        robot, pos_des, rot_des, q_init=q_awkward,
        damping=0.05, adaptive_damping=True, use_nullspace=False, max_iters=300,
    )
    res_ns = solve_ik_dls(
        robot, pos_des, rot_des, q_init=q_awkward,
        damping=0.05, adaptive_damping=True, use_nullspace=True,
        nullspace_gain=0.25, q_ref=robot.q_home, max_iters=300,
    )

    print(
        f"[无零空间] converged={res_no_ns.converged} | iters={res_no_ns.iters} | "
        f"pos_err={res_no_ns.pos_err_m:.3e} m | ||q - q_home||={res_no_ns.nullspace_dist:.4f} rad"
    )
    print(
        f"[有零空间] converged={res_ns.converged} | iters={res_ns.iters} | "
        f"pos_err={res_ns.pos_err_m:.3e} m | ||q - q_home||={res_ns.nullspace_dist:.4f} rad"
    )
    return {
        "without_nullspace": {
            "converged": res_no_ns.converged,
            "iters": res_no_ns.iters,
            "pos_err_m": res_no_ns.pos_err_m,
            "rot_err_deg": res_no_ns.rot_err_deg,
            "dist_to_home_rad": res_no_ns.nullspace_dist,
            "q": res_no_ns.q.tolist(),
        },
        "with_nullspace": {
            "converged": res_ns.converged,
            "iters": res_ns.iters,
            "pos_err_m": res_ns.pos_err_m,
            "rot_err_deg": res_ns.rot_err_deg,
            "dist_to_home_rad": res_ns.nullspace_dist,
            "q": res_ns.q.tolist(),
        },
    }


def exp_qp_controller(robot: PandaModel) -> dict:
    """实验 D：OSQP 约束 QP 速度控制 vs 无约束伪逆（含速度上限与关节软限位）。"""
    print("\n========== 实验 D：OSQP 任务空间 QP 控制器（含速度与限位约束） ==========")
    qp = QPVelocityController(
        robot,
        dq_max=1.2,
        joint_margin=0.05,
        pos_limit_gain=4.0,
        pos_weight=100.0,
        rot_weight=40.0,
        damping_weight=1e-2,
        posture_weight=0.05,
    )

    # 目标轨迹：从 home 直线移动到桌面放置区上方并保持姿态
    p_start, R_des = robot.forward_kinematics(robot.q_home)
    p_goal = np.array([0.50, 0.25, 0.44])
    T = 2.0
    dt = 0.01  # 100 Hz 规划/速度步长
    n_steps = int(T / dt)
    Kp = 6.0
    Ko = 6.0

    # 运行 QP 控制器
    q_qp = robot.q_home.copy()
    qp_t, qp_perr, qp_oerr, qp_max_dq, qp_solve_us, qp_q_log = [], [], [], [], [], []
    qp_failures = 0

    for k in range(n_steps + 1):
        t = k * dt
        s = t / T
        p_des = (1.0 - s) * p_start + s * p_goal
        v_ff = (p_goal - p_start) / T

        pos, rot, J = robot.fk_and_jacobian(q_qp)
        e_p, e_r, _ = compute_pose_error(p_des, R_des, pos, rot)
        twist_cmd = np.concatenate([v_ff + Kp * e_p, Ko * e_r])

        step_res = qp.solve(q_qp, J, twist_cmd)
        if not step_res.success:
            qp_failures += 1

        qp_t.append(t)
        qp_perr.append(float(np.linalg.norm(e_p)))
        qp_oerr.append(float(np.degrees(np.linalg.norm(e_r))))
        qp_max_dq.append(float(np.max(np.abs(step_res.dq_cmd))))
        qp_solve_us.append(step_res.solve_time_us)
        qp_q_log.append(q_qp.copy())

        if k < n_steps:
            q_qp = q_qp + step_res.dq_cmd * dt

    # 额外压力测试：把 joint4 贴近上软限位，并沿 +J4 方向构造尝试顶撞限位的末端速度指令
    q_near_limit = robot.q_home.copy()
    q_near_limit[3] = robot.q_max[3] - 0.06  # 距离软限位 (q_max - 0.05) 仅 0.01 rad
    _, _, J_lim = robot.fk_and_jacobian(q_near_limit)
    twist_push = J_lim[:, 3] * 2.5  # 沿 joint4 正方向施压 2.5 rad/s，必然顶撞限位
    res_lim_qp = qp.solve(q_near_limit, J_lim, twist_push)
    dq_lim_pinv = np.linalg.pinv(J_lim) @ twist_push

    qp_pos_rmse_mm = float(np.sqrt(np.mean(np.square(qp_perr))) * 1000.0)
    qp_max_perr_mm = float(np.max(qp_perr) * 1000.0)
    qp_max_oerr_deg = float(np.max(qp_oerr))
    qp_peak_dq = float(np.max(qp_max_dq))
    qp_mean_us = float(np.mean(qp_solve_us))
    qp_p99_us = float(np.percentile(qp_solve_us, 99))

    print(
        f"[QP 直线跟踪 201 步] failures={qp_failures} | pos_RMSE={qp_pos_rmse_mm:.4f} mm | "
        f"max_pos_err={qp_max_perr_mm:.4f} mm | max_rot_err={qp_max_oerr_deg:.4f} deg | "
        f"peak|dq|={qp_peak_dq:.4f} rad/s (限幅 1.2)"
    )
    print(
        f"[OSQP 单步求解耗时]  mean={qp_mean_us:.1f} us | P99={qp_p99_us:.1f} us"
    )
    print(
        f"[贴限位压力测试 j4]  普通伪逆 dq[3]={dq_lim_pinv[3]:+.4f} rad/s | "
        f"QP dq[3]={res_lim_qp.dq_cmd[3]:+.4f} rad/s (上界 ub[3]={res_lim_qp.ub[3]:+.4f})"
    )

    return {
        "n_steps": n_steps + 1,
        "failures": qp_failures,
        "pos_rmse_mm": qp_pos_rmse_mm,
        "max_pos_err_mm": qp_max_perr_mm,
        "max_rot_err_deg": qp_max_oerr_deg,
        "peak_abs_dq_rad_s": qp_peak_dq,
        "dq_limit_rad_s": 1.2,
        "solve_mean_us": qp_mean_us,
        "solve_p99_us": qp_p99_us,
        "near_limit_test": {
            "joint4_q": float(q_near_limit[3]),
            "joint4_soft_max": float(robot.q_max[3] - 0.05),
            "pinv_dq4": float(dq_lim_pinv[3]),
            "qp_dq4": float(res_lim_qp.dq_cmd[3]),
            "qp_ub4": float(res_lim_qp.ub[3]),
            "pinv_max_abs_dq": float(np.max(np.abs(dq_lim_pinv))),
            "qp_max_abs_dq": float(np.max(np.abs(res_lim_qp.dq_cmd))),
        },
        "t": qp_t,
        "pos_err_mm_log": [e * 1000.0 for e in qp_perr],
        "max_dq_log": qp_max_dq,
    }


def main() -> None:
    np.set_printoptions(precision=5, suppress=True)
    robot = PandaModel()

    res_a = exp_singularity(robot)
    res_b = exp_damping_sweep(robot)
    res_c = exp_nullspace(robot)
    res_d = exp_qp_controller(robot)

    out_path = project_root() / "results" / "module3_ik_qp_check.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "exp_a_singularity": res_a,
        "exp_b_damping_sweep": res_b,
        "exp_c_nullspace": res_c,
        "exp_d_qp": res_d,
    }
    with out_path.open("w", encoding="utf-8") as f:
        json.dump(payload, f, ensure_ascii=False, indent=2)
    print("\n指标已保存:", out_path)

    checks = {
        "DLS 在奇异初值收敛": res_a["dls"]["converged"],
        "DLS 位置误差 < 0.2 mm": res_a["dls"]["pos_err_m"] < 2e-4,
        "DLS 单步跳变明显小于普通伪逆": res_a["dls"]["max_step_norm_rad"] < res_a["pinv"]["max_step_norm_rad"],
        "零空间优化显著降低 ||q - q_home||": (
            res_c["with_nullspace"]["dist_to_home_rad"] < res_c["without_nullspace"]["dist_to_home_rad"]
        ),
        "QP 跟踪无求解失败": res_d["failures"] == 0,
        "QP 跟踪位置 RMSE < 1.0 mm": res_d["pos_rmse_mm"] < 1.0,
        "QP 严格满足速度限幅 <= 1.201 rad/s": res_d["peak_abs_dq_rad_s"] <= 1.201,
        "QP 贴限位压力测试守住上界": (
            res_d["near_limit_test"]["qp_dq4"] <= res_d["near_limit_test"]["qp_ub4"] + 1e-4
        ),
    }
    print("\n========== 通过判据 ==========")
    all_ok = True
    for name, ok in checks.items():
        print(f"[{'PASS' if ok else 'FAIL'}] {name}")
        all_ok = all_ok and ok

    if not all_ok:
        raise SystemExit("模块3验证未通过")
    print("\n模块3（DLS IK + OSQP QP 控制器）验证全部通过。")


if __name__ == "__main__":
    main()
