#!/usr/bin/env python3
"""模块1验证脚本：检查场景加载、状态读取、FK、雅可比、位置伺服和夹爪。

运行:
    python scripts/01_check_sim_interface.py --headless
    python scripts/01_check_sim_interface.py
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.sim.kinematics import rotation_log
from src.sim.panda_interface import PandaSim
from src.utils.paths import project_root


def rotation_error_deg(rot_a: np.ndarray, rot_b: np.ndarray) -> float:
    """两个旋转矩阵之间的姿态误差，单位 deg。

    用轴角向量的模长，避免 arccos 在误差接近 0 时的数值抖动。
    """
    return float(np.degrees(np.linalg.norm(rotation_log(rot_a @ rot_b.T))))


def save_offscreen_image(sim: PandaSim, out_path: Path) -> bool:
    """尝试离屏渲染一张场景图，失败时不影响主验证流程。"""
    try:
        import mujoco

        renderer = mujoco.Renderer(sim.model, height=480, width=640)
        renderer.update_scene(sim.data)
        image = renderer.render()
        renderer.close()

        import matplotlib.pyplot as plt

        out_path.parent.mkdir(parents=True, exist_ok=True)
        plt.imsave(out_path, image)
        return True
    except Exception as exc:  # noqa: BLE001
        print(f"[警告] 离屏渲染失败: {exc}")
        return False


def run_viewer(sim: PandaSim, duration_s: float = 4.0) -> None:
    """打开可视化窗口，保持当前控制指令一段时间。"""
    import mujoco.viewer

    print(f"打开可视化窗口 {duration_s:.1f} s ...")
    with mujoco.viewer.launch_passive(sim.model, sim.data) as viewer:
        t_end = time.time() + duration_s
        while viewer.is_running() and time.time() < t_end:
            step_start = time.time()
            sim.step()
            viewer.sync()
            leftover = sim.dt - (time.time() - step_start)
            if leftover > 0:
                time.sleep(leftover)


def main() -> None:
    parser = argparse.ArgumentParser(description="模块1：仿真场景与底层接口验证")
    parser.add_argument("--headless", action="store_true", help="无头运行，不打开可视化窗口")
    parser.add_argument("--hold-seconds", type=float, default=1.0, help="home 保持时间")
    args = parser.parse_args()

    np.set_printoptions(precision=6, suppress=True)
    result_dir = project_root() / "results"
    result_dir.mkdir(parents=True, exist_ok=True)

    print("========== 模块1：加载仿真场景 ==========")
    sim = PandaSim()
    summary = sim.model_summary()
    print(json.dumps(summary, ensure_ascii=False, indent=2))

    print("\n========== 复位后状态 ==========")
    q, dq = sim.get_arm_state()
    ee_pos, ee_rot = sim.get_ee_pose()
    obj_pos, obj_rot = sim.get_object_pose()
    place_pos, _ = sim.get_place_pose()
    print("arm q   :", q)
    print("arm dq  :", dq)
    print("gripper width:", sim.get_gripper_width())
    print("TCP pos :", ee_pos)
    print("TCP rot :\n", ee_rot)
    print("cube pos:", obj_pos)
    print("place pos:", place_pos)

    image_path = result_dir / "module1_scene.png"
    rendered = save_offscreen_image(sim, image_path)
    if rendered:
        print("场景图已保存:", image_path)

    print("\n========== 正运动学核对 ==========")
    fk_pos, fk_rot = sim.forward_kinematics(q)
    fk_pos_err = float(np.linalg.norm(fk_pos - ee_pos))
    fk_rot_err = rotation_error_deg(fk_rot, ee_rot)
    print("FK pos err (m):", fk_pos_err)
    print("FK rot err (deg):", fk_rot_err)

    # 再给一组非 home 关节角，确认 FK 会随 q 变化，且恢复状态后当前 TCP 不变
    q_probe = q.copy()
    q_probe[0] += 0.20
    q_probe[3] += 0.10
    probe_pos, _ = sim.forward_kinematics(q_probe)
    ee_pos_after, _ = sim.get_ee_pose()
    restore_err = float(np.linalg.norm(ee_pos_after - ee_pos))
    print("probe TCP pos:", probe_pos)
    print("FK 后状态恢复误差 (m):", restore_err)

    print("\n========== 几何雅可比有限差分核对 ==========")
    jac = sim.geometric_jacobian()
    jac_fd = sim.finite_difference_jacobian(eps=1e-6)
    jac_abs_err = np.abs(jac - jac_fd)
    jac_max_err = float(np.max(jac_abs_err))
    jac_fro_err = float(np.linalg.norm(jac - jac_fd))
    print("J shape:", jac.shape)
    print("J =\n", jac)
    print("max |J - J_fd|:", jac_max_err)
    print("||J - J_fd||_F:", jac_fro_err)

    print("\n========== home 位置伺服保持 ==========")
    n_hold = int(round(args.hold_seconds / sim.dt))
    q0, _ = sim.get_arm_state()
    sim.set_arm_position(q0)
    sim.open_gripper()
    max_dq = 0.0
    max_force = 0.0
    for _ in range(n_hold):
        sim.step()
        _, dq_now = sim.get_arm_state()
        force = sim.get_actuator_force()
        max_dq = max(max_dq, float(np.max(np.abs(dq_now))))
        max_force = max(max_force, float(np.max(np.abs(force[:7]))))
    q_hold, dq_hold = sim.get_arm_state()
    hold_q_err = float(np.max(np.abs(q_hold - q0)))
    print(f"保持 {args.hold_seconds:.2f} s 后")
    print("arm q   :", q_hold)
    print("arm dq  :", dq_hold)
    print("max |q - q_home| (rad):", hold_q_err)
    print("过程最大 |dq| (rad/s):", max_dq)
    print("过程最大 |tau| (N·m):", max_force)
    print("cube pos:", sim.get_object_pose()[0])

    print("\n========== 夹爪开合 ==========")
    sim.close_gripper()
    sim.step(int(round(0.6 / sim.dt)))
    width_closed = sim.get_gripper_width()
    print("闭合后开度 (m):", width_closed)

    sim.open_gripper()
    sim.step(int(round(0.6 / sim.dt)))
    width_open = sim.get_gripper_width()
    print("张开后开度 (m):", width_open)

    metrics = {
        "nq": summary["nq"],
        "nv": summary["nv"],
        "nu": summary["nu"],
        "timestep": summary["timestep"],
        "home_tcp_pos": ee_pos.tolist(),
        "home_cube_pos": obj_pos.tolist(),
        "fk_pos_err_m": fk_pos_err,
        "fk_rot_err_deg": fk_rot_err,
        "fk_restore_err_m": restore_err,
        "jacobian_shape": list(jac.shape),
        "jacobian_max_abs_err": jac_max_err,
        "jacobian_fro_err": jac_fro_err,
        "hold_seconds": args.hold_seconds,
        "hold_max_q_err_rad": hold_q_err,
        "hold_max_dq_rad_s": max_dq,
        "hold_max_tau_nm": max_force,
        "gripper_width_closed_m": width_closed,
        "gripper_width_open_m": width_open,
        "scene_image": str(image_path) if rendered else None,
    }

    metrics_path = result_dir / "module1_check.json"
    with metrics_path.open("w", encoding="utf-8") as file:
        json.dump(metrics, file, ensure_ascii=False, indent=2)
    print("\n指标已保存:", metrics_path)

    # 通过判据：全部来自本次真实运行
    checks = {
        "FK位置误差 < 1e-9 m": fk_pos_err < 1e-9,
        "FK姿态误差 < 1e-4 deg": fk_rot_err < 1e-4,
        "FK后状态恢复误差 < 1e-12 m": restore_err < 1e-12,
        "雅可比最大误差 < 1e-5": jac_max_err < 1e-5,
        "home保持最大关节偏差 < 0.02 rad": hold_q_err < 0.02,
        "夹爪闭合开度 < 0.01 m": width_closed < 0.01,
        "夹爪张开开度 > 0.07 m": width_open > 0.07,
    }
    print("\n========== 通过判据 ==========")
    all_passed = True
    for name, passed in checks.items():
        flag = "PASS" if passed else "FAIL"
        print(f"[{flag}] {name}")
        all_passed = all_passed and passed

    if not args.headless:
        # 可视化前重新张开并回到 home，方便看场景
        sim.reset()
        run_viewer(sim, duration_s=4.0)

    if not all_passed:
        raise SystemExit("模块1验证未通过")
    print("\n模块1验证通过。")


if __name__ == "__main__":
    main()
