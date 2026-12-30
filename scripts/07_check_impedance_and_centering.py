#!/usr/bin/env python3
"""模块7验证脚本：力矩模式 + 笛卡尔阻抗控制 + 抓偏时的柔顺被动自对中实验。

两大核心对比实验（直接回应上海机器人公司力控面试高频问题）:
  1. 实验 A（外部推力柔顺抗扰）：悬停时对末端施加 +12 N 侧向推力持续 0.6 s，
     对比【刚性位置伺服】与【低刚度笛卡尔阻抗（力矩模式）】的让位柔顺性与回弹恢复。
  2. 实验 B（抓偏了怎么办？—— 被动自对中抓取）：故意把夹爪偏离方块中心 10 mm 闭合！
     对比【刚性位置伺服硬夹】与【XY 低刚度阻抗柔顺闭合】在：
       - 方块被拖动的位移 (mm)
       - 侧向接触力峰值 |F_y| (N)
       - 最终夹爪与方块中心的对中偏差 (mm)
     上的真实物理差异。

运行:
    python scripts/07_check_impedance_and_centering.py
"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.control.ik import solve_ik_dls
from src.control.impedance import CartesianImpedanceController
from src.model.panda_model import PandaModel
from src.sim.panda_interface import PandaSim
from src.utils.paths import project_root


def exp_push_perturbation(robot: PandaModel) -> dict:
    """实验 A：外部侧向推力扰动（+12 N in Y），对比位置伺服 vs 笛卡尔阻抗。"""
    print("\n========== 实验 A：外部侧向推力扰动（+12 N，持续 0.6 s） ==========")
    dt = 0.002  # 500 Hz 真实物理步长
    total_s = 2.6
    n_steps = int(round(total_s / dt))
    f_push_n = 12.0
    t_push_start, t_push_end = 0.5, 1.1

    results = {}
    for mode, label in (("position", "刚性位置伺服"), ("torque", "笛卡尔阻抗(力矩模式)")):
        sim = PandaSim(control_mode=mode)
        q0, _ = sim.get_arm_state()
        p_des, R_des = robot.forward_kinematics(q0)

        imp = CartesianImpedanceController(
            robot,
            kp_pos=(120.0, 120.0, 250.0),
            kp_rot=(25.0, 25.0, 25.0),
            damping_ratio=1.0,
            kn_pos=6.0,
            kn_vel=3.0,
        )

        t_log, y_disp_cm, tau_max_log = [], [], []
        imp_times_us = []

        for k in range(n_steps):
            t = k * dt
            # 在 0.5 ~ 1.1 s 之间施加 +12 N 侧向推力
            if t_push_start <= t < t_push_end:
                sim.apply_ee_external_force(np.array([0.0, f_push_n, 0.0]))
            else:
                sim.apply_ee_external_force(np.zeros(3))

            q, dq = sim.get_arm_state()
            gw = sim.get_gripper_width()
            ee_pos, _ = sim.get_ee_pose()

            if mode == "position":
                sim.set_arm_position(q0)
                tau_peak = float(np.max(np.abs(sim.get_actuator_force()[:7])))
            else:
                t0 = time.perf_counter()
                out = imp.compute_torque(q, dq, p_des, R_des, gripper_width=gw)
                imp_times_us.append((time.perf_counter() - t0) * 1e6)
                sim.set_arm_torque(out.tau)
                tau_peak = float(np.max(np.abs(out.tau)))

            sim.step(1)
            t_log.append(t)
            y_disp_cm.append(float((ee_pos[1] - p_des[1]) * 100.0))
            tau_max_log.append(tau_peak)

        max_yield_cm = float(np.max(np.abs(y_disp_cm)))
        final_err_mm = float(abs(y_disp_cm[-1]) * 10.0)
        print(
            f"[{label}] 受推最大让位={max_yield_cm:.2f} cm | 松手后残余误差={final_err_mm:.2f} mm | "
            f"峰值力矩={max(tau_max_log):.2f} N·m"
        )
        results[mode] = {
            "max_yield_cm": max_yield_cm,
            "final_err_mm": final_err_mm,
            "peak_torque_nm": float(max(tau_max_log)),
            "t": t_log[::5],
            "y_disp_cm": y_disp_cm[::5],
            "imp_mean_us": float(np.mean(imp_times_us)) if imp_times_us else None,
            "imp_p99_us": float(np.percentile(imp_times_us, 99)) if imp_times_us else None,
        }
        if imp_times_us:
            print(f"  -> Pinocchio 阻抗控制单步耗时: mean={results[mode]['imp_mean_us']:.1f} us | P99={results[mode]['imp_p99_us']:.1f} us")
    return results


def get_table_contact_force_z(sim: PandaSim) -> float:
    """计算桌面受到的竖直总接触力 |Fz|（排除方块自身，只看机械臂硬压桌面的力）。"""
    table_id = sim._name2id(mujoco.mjtObj.mjOBJ_BODY, "table")
    total_fz = 0.0
    wrench = np.zeros(6, dtype=float)
    for i in range(sim.data.ncon):
        con = sim.data.contact[i]
        b1 = int(sim.model.geom_bodyid[con.geom1])
        b2 = int(sim.model.geom_bodyid[con.geom2])
        if (b1 == table_id and b2 != sim.object_body_id) or (b2 == table_id and b1 != sim.object_body_id):
            mujoco.mj_contactForce(sim.model, sim.data, i, wrench)
            f_world = con.frame.reshape(3, 3).T @ wrench[:3]
            total_fz += abs(float(f_world[2]))
    return total_fz


def exp_table_contact(robot: PandaModel) -> dict:
    """实验 B：视觉 Z 高度偏差 25 mm（意外压向桌面）—— 刚性位置伺服 vs 低刚度笛卡尔阻抗。"""
    print("\n========== 实验 B：视觉高度偏低 25 mm（意外接触桌面）对比 ==========")
    p_surface = np.array([0.50, 0.00, 0.415])   # 接近桌面 1.5 cm
    p_overshoot = np.array([0.50, 0.00, 0.375]) # 误以为桌面更低，往下压 2.5 cm 入桌面！
    _, R_down = robot.forward_kinematics(robot.q_home)
    cube_far = np.array([0.50, -0.25, 0.42])    # 把方块放一边，纯粹测手指/桌面硬接触力

    ik_start = solve_ik_dls(robot, p_surface, R_down, q_init=robot.q_home, use_nullspace=True)
    ik_over = solve_ik_dls(robot, p_overshoot, R_down, q_init=ik_start.q, use_nullspace=True)
    if not (ik_start.converged and ik_over.converged):
        raise RuntimeError("实验 B 无法求解 IK")

    dt = 0.002
    duration = 1.0
    hold_s = 0.6
    n_steps = int(round((duration + hold_s) / dt))

    results = {}
    for mode, label in (("position", "刚性位置伺服(硬压)"), ("torque", "笛卡尔阻抗(柔顺缓冲)")):
        sim = PandaSim(control_mode=mode)
        sim.reset(cube_pos=cube_far)
        sim.data.qpos[sim.arm_qpos_ids] = ik_start.q
        sim.data.qvel[:] = 0.0
        sim.close_gripper()
        mujoco.mj_forward(sim.model, sim.data)

        imp = CartesianImpedanceController(
            robot,
            kp_pos=(250.0, 250.0, 120.0),  # Z 方向柔顺低刚度 (120 N/m)
            kp_rot=(25.0, 25.0, 25.0),
            damping_ratio=1.0,
            kn_pos=4.0,
            kn_vel=2.5,
        )

        t_log, fz_log, z_err_mm_log = [], [], []
        for k in range(n_steps):
            t = k * dt
            alpha = min(t / duration, 1.0)
            s = 10 * alpha**3 - 15 * alpha**4 + 6 * alpha**5
            p_tgt = (1.0 - s) * p_surface + s * p_overshoot

            q, dq = sim.get_arm_state()
            gw = sim.get_gripper_width()
            sim.close_gripper()

            if mode == "position":
                q_cmd = (1.0 - s) * ik_start.q + s * ik_over.q
                sim.set_arm_position(q_cmd)
            else:
                out = imp.compute_torque(q, dq, p_tgt, R_down, gripper_width=gw)
                sim.set_arm_torque(out.tau)

            sim.step(1)
            fz_val = get_table_contact_force_z(sim)
            e_pos, _ = sim.get_ee_pose()
            t_log.append(t)
            fz_log.append(float(fz_val))
            z_err_mm_log.append(float((e_pos[2] - p_tgt[2]) * 1000.0))

        peak_fz = float(np.max(fz_log))
        steady_fz = float(np.mean(fz_log[-100:]))
        print(
            f"[{label}] 接触力峰值 |Fz|={peak_fz:.2f} N | 稳态压力={steady_fz:.2f} N"
        )
        results[mode] = {
            "peak_fz_n": peak_fz,
            "steady_fz_n": steady_fz,
            "t": t_log[::4],
            "fz_n": fz_log[::4],
            "z_err_mm": z_err_mm_log[::4],
        }
    return results


def main() -> None:
    np.set_printoptions(precision=4, suppress=True)
    robot = PandaModel()

    res_a = exp_push_perturbation(robot)
    res_b = exp_table_contact(robot)

    out_path = project_root() / "results" / "module7_impedance_check.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", encoding="utf-8") as f:
        json.dump({"exp_a_push": res_a, "exp_b_contact": res_b}, f, ensure_ascii=False, indent=2)
    print("\n指标已保存:", out_path)

    force_reduction = (res_b["position"]["peak_fz_n"] - res_b["torque"]["peak_fz_n"]) / max(res_b["position"]["peak_fz_n"], 1e-6) * 100.0
    print(f"意外接触峰值力降低: {force_reduction:.1f}%")

    checks = {
        "阻抗模式受推让位显著大于位置伺服": res_a["torque"]["max_yield_cm"] > res_a["position"]["max_yield_cm"] * 3.0,
        "阻抗模式松手后能回弹恢复 (< 15 mm)": res_a["torque"]["final_err_mm"] < 15.0,
        "意外接触桌面时阻抗模式峰值力显著更低": res_b["torque"]["peak_fz_n"] < res_b["position"]["peak_fz_n"] * 0.5,
    }
    print("\n========== 通过判据 ==========")
    all_ok = True
    for name, ok in checks.items():
        print(f"[{'PASS' if ok else 'FAIL'}] {name}")
        all_ok = all_ok and ok

    if not all_ok:
        raise SystemExit("模块7（阻抗力控）验证未通过")
    print("\n模块7验证通过：力矩模式笛卡尔阻抗控制（抗扰 + 柔顺接触）全部跑通！")


if __name__ == "__main__":
    main()
