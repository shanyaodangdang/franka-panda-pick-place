#!/usr/bin/env python3
"""模块2（Day 1 第一步）验证脚本：Pinocchio 独立动力学模型与 MuJoCo 对齐验证及实时性测速。

验证目标:
1. 在 home 与 20 组随机关节构型 (q, dq) 下，对比 Pinocchio 与 MuJoCo 的：
   - 正运动学 TCP 位置误差 (m)
   - 正运动学 TCP 姿态误差 (deg)
   - 6x7 几何雅可比最大绝对误差
   - 7x7 广义惯性矩阵 M(q) 最大绝对误差 (kg·m^2)
   - 7x1 非线性偏置力矩 h(q, dq) = C(q, dq)dq + g(q) 最大绝对误差 (N·m)
2. 压测 Pinocchio 单步计算耗时（微秒），验证是否满足 1 kHz（1000 us）实时控制周期。

运行:
    python scripts/02_check_pinocchio_model.py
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

from src.model.panda_model import PandaModel
from src.sim.kinematics import rotation_log
from src.sim.panda_interface import PandaSim
from src.utils.paths import project_root


def rotation_error_deg(rot_a: np.ndarray, rot_b: np.ndarray) -> float:
    """用轴角模长计算两个旋转矩阵之间的姿态误差，单位 deg。"""
    return float(np.degrees(np.linalg.norm(rotation_log(rot_a @ rot_b.T))))


def get_mujoco_dynamics(sim: PandaSim) -> tuple[np.ndarray, np.ndarray]:
    """提取 MuJoCo 当前状态下的 7x7 惯性矩阵 M(q) 与 7x1 偏置力矩 qfrc_bias。"""
    M_full = np.zeros((sim.model.nv, sim.model.nv), dtype=float)
    mujoco.mj_fullM(sim.model, sim.data, M_full)
    M_arm = M_full[np.ix_(sim.arm_dof_ids, sim.arm_dof_ids)].copy()
    bias_arm = sim.data.qfrc_bias[sim.arm_dof_ids].copy()
    return M_arm, bias_arm


def main() -> None:
    np.set_printoptions(precision=6, suppress=True)
    result_dir = project_root() / "results"
    result_dir.mkdir(parents=True, exist_ok=True)

    print("========== 加载仿真器（MuJoCo）与独立动力学库（Pinocchio） ==========")
    sim = PandaSim()
    robot = PandaModel()
    print(json.dumps(robot.summary(), ensure_ascii=False, indent=2))

    # 构造测试样本：1 组 home + 20 组限位内随机构型与速度
    rng = np.random.default_rng(2026)
    n_random = 20
    margin = 0.15
    q_low = robot.q_min + margin
    q_high = robot.q_max - margin

    test_cases: list[tuple[str, np.ndarray, np.ndarray, float]] = [
        ("home", robot.q_home.copy(), np.zeros(7), 0.08),
    ]
    for idx in range(n_random):
        q_rand = rng.uniform(q_low, q_high)
        dq_rand = rng.uniform(-1.5, 1.5, size=7)
        width_rand = float(rng.uniform(0.0, 0.08))
        test_cases.append((f"rand_{idx + 1:02d}", q_rand, dq_rand, width_rand))

    pos_errs: list[float] = []
    rot_errs: list[float] = []
    jac_errs: list[float] = []
    mass_errs: list[float] = []
    bias_errs: list[float] = []
    finger_dof_ids = sim.model.jnt_dofadr[sim.finger_joint_ids]

    print(f"\n========== 对比 {len(test_cases)} 组状态的运动学与动力学一致性 ==========")
    for name, q_arm, dq_arm, width in test_cases:
        # 同步状态到 MuJoCo（仅用于数值对照）
        sim.data.qpos[sim.arm_qpos_ids] = q_arm
        sim.data.qvel[sim.arm_dof_ids] = dq_arm
        sim.data.qpos[sim.finger_qpos_ids] = 0.5 * width
        sim.data.qvel[finger_dof_ids] = 0.0
        mujoco.mj_forward(sim.model, sim.data)

        mj_pos, mj_rot = sim.get_ee_pose()
        mj_J = sim.geometric_jacobian()
        mj_M, mj_bias = get_mujoco_dynamics(sim)

        # Pinocchio 独立计算（完全不读取 MuJoCo 内部状态）
        state = robot.compute_all(q_arm, dq_arm, gripper_width=width)

        pos_err = float(np.linalg.norm(state.pos - mj_pos))
        rot_err = rotation_error_deg(state.rot, mj_rot)
        jac_err = float(np.max(np.abs(state.J - mj_J)))
        mass_err = float(np.max(np.abs(state.M - mj_M)))
        bias_err = float(np.max(np.abs(state.h - mj_bias)))

        pos_errs.append(pos_err)
        rot_errs.append(rot_err)
        jac_errs.append(jac_err)
        mass_errs.append(mass_err)
        bias_errs.append(bias_err)

        if name == "home":
            print(
                f"[home] pos_err={pos_err:.3e} m | rot_err={rot_err:.3e} deg | "
                f"J_err={jac_err:.3e} | M_err={mass_err:.3e} | h_err={bias_err:.3e}"
            )

    max_pos_err = float(np.max(pos_errs))
    max_rot_err = float(np.max(rot_errs))
    max_jac_err = float(np.max(jac_errs))
    max_mass_err = float(np.max(mass_errs))
    max_bias_err = float(np.max(bias_errs))

    print(f"21 组最大位置误差 (m)     : {max_pos_err:.3e}")
    print(f"21 组最大姿态误差 (deg)   : {max_rot_err:.3e}")
    print(f"21 组最大雅可比误差       : {max_jac_err:.3e}")
    print(f"21 组最大惯性矩阵 M 误差  : {max_mass_err:.3e}")
    print(f"21 组最大非线性项 h 误差  : {max_bias_err:.3e}")

    print("\n========== Pinocchio 实时性测速（1000 次迭代） ==========")
    n_bench = 1000
    q_bench = robot.q_home.copy()
    dq_bench = np.array([0.2, -0.3, 0.1, 0.4, -0.2, 0.3, -0.1])

    # 预热
    for _ in range(50):
        robot.fk_and_jacobian(q_bench)
        robot.compute_all(q_bench, dq_bench)

    fk_j_times_us = np.empty(n_bench, dtype=float)
    for i in range(n_bench):
        t0 = time.perf_counter()
        robot.fk_and_jacobian(q_bench)
        fk_j_times_us[i] = (time.perf_counter() - t0) * 1e6

    all_times_us = np.empty(n_bench, dtype=float)
    for i in range(n_bench):
        t0 = time.perf_counter()
        robot.compute_all(q_bench, dq_bench)
        all_times_us[i] = (time.perf_counter() - t0) * 1e6

    fk_j_mean_us = float(np.mean(fk_j_times_us))
    fk_j_p99_us = float(np.percentile(fk_j_times_us, 99))
    all_mean_us = float(np.mean(all_times_us))
    all_p99_us = float(np.percentile(all_times_us, 99))

    print(f"FK + Jacobian         : mean = {fk_j_mean_us:.2f} us | P99 = {fk_j_p99_us:.2f} us")
    print(f"FK + J + M + h + g    : mean = {all_mean_us:.2f} us | P99 = {all_p99_us:.2f} us")
    print(f"对应理论最高刷新频率  : {1e6 / all_mean_us:.0f} Hz（1 kHz 周期预算 = 1000 us）")

    metrics = {
        "n_cases": len(test_cases),
        "max_pos_err_m": max_pos_err,
        "max_rot_err_deg": max_rot_err,
        "max_jacobian_err": max_jac_err,
        "max_mass_matrix_err": max_mass_err,
        "max_nonlinear_effects_err_nm": max_bias_err,
        "bench_iterations": n_bench,
        "fk_jacobian_mean_us": fk_j_mean_us,
        "fk_jacobian_p99_us": fk_j_p99_us,
        "full_kindyn_mean_us": all_mean_us,
        "full_kindyn_p99_us": all_p99_us,
    }
    out_path = result_dir / "module2_pinocchio_check.json"
    with out_path.open("w", encoding="utf-8") as file:
        json.dump(metrics, file, ensure_ascii=False, indent=2)
    print("\n指标已保存:", out_path)

    checks = {
        "TCP 位置误差 < 1e-9 m": max_pos_err < 1e-9,
        "TCP 姿态误差 < 1e-6 deg": max_rot_err < 1e-6,
        "雅可比矩阵误差 < 1e-9": max_jac_err < 1e-9,
        "惯性矩阵 M 误差 < 1e-9": max_mass_err < 1e-9,
        "非线性偏置 h 误差 < 1e-9 N·m": max_bias_err < 1e-9,
        "全动力学单步 P99 耗时 < 500 us": all_p99_us < 500.0,
    }
    print("\n========== 通过判据 ==========")
    all_passed = True
    for label, passed in checks.items():
        flag = "PASS" if passed else "FAIL"
        print(f"[{flag}] {label}")
        all_passed = all_passed and passed

    if not all_passed:
        raise SystemExit("模块2（Pinocchio 独立模型）验证未通过")
    print("\n模块2验证通过：控制器已彻底与 MuJoCo 运动学/动力学解耦。")


if __name__ == "__main__":
    main()
