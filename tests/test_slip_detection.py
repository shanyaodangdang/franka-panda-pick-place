#!/usr/bin/env python3
"""模块10（触觉/力觉进阶）：基于指尖接触力摩擦锥的滑移检测与自适应夹持力调节。

为什么视觉做不到这件事？
  视觉看不出物体有多滑（摩擦系数 μ 未知）、有多重，也看不到物体被手指挡住后的微小下滑。
  真机上（如指尖力/触觉传感器），可通过库仑摩擦锥比值实时判断“快要滑了（预滑移）”：
      η = |F_t| / max(|F_n|, ε)
  - F_n : 指尖法向夹紧力（N）
  - F_t : 指尖切向负载力（抵抗物体重力与惯性，N）
  一旦 η 接近安全阈值 η_warn（例如 0.55），说明快滑了 → 立刻加大夹持力（降低 ctrl），
  既能防止物体滑落，又避免一开始就用蛮力捏碎易碎品！

运行:
    python scripts/10_demo_slip_detection.py
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from src.control.ik import compute_pose_error, solve_ik_dls
from src.control.qp_controller import QPVelocityController
from src.model.panda_model import PandaModel
from src.planning.trajectory import CartesianTrajectory
from src.sim.panda_interface import PandaSim
from src.utils.paths import project_root


def get_finger_contact_forces(sim: PandaSim) -> tuple[float, float]:
    """读取左右两指与目标方块之间的法向夹紧力 Fn 与切向负载力 Ft（单位 N）。"""
    lf_id = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_BODY, "left_finger")
    rf_id = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_BODY, "right_finger")
    wrench = np.zeros(6, dtype=float)
    fn_total = 0.0
    ft_total = 0.0

    for i in range(sim.data.ncon):
        con = sim.data.contact[i]
        b1 = int(sim.model.geom_bodyid[con.geom1])
        b2 = int(sim.model.geom_bodyid[con.geom2])
        is_finger = (
            (b1 in (lf_id, rf_id) and b2 == sim.object_body_id)
            or (b2 in (lf_id, rf_id) and b1 == sim.object_body_id)
        )
        if not is_finger:
            continue
        mujoco.mj_contactForce(sim.model, sim.data, i, wrench)
        # con.frame 第 0 行为法向，第 1、2 行为切向
        fn_total += abs(float(wrench[0]))
        ft_total += float(np.hypot(wrench[1], wrench[2]))
    return fn_total, ft_total


def run_trial(robot: PandaModel, *, adaptive: bool) -> dict:
    """对比实验：固定温柔夹持力 vs 触觉滑移检测自适应加力。"""
    sim = PandaSim(control_mode="position")
    # 构造一个“较滑、较重”的易滑物体（模拟湿玻璃瓶/光滑金属件）
    cube_pos = np.array([0.50, 0.00, 0.42])
    sim.reset(cube_pos=cube_pos)
    # 调整方块质量为 0.08 kg（重力 0.78 N），摩擦系数 0.85（温柔轻捏会滑，加力后稳稳抓住！）
    sim.model.body_mass[sim.object_body_id] = 0.08
    sim.model.body_inertia[sim.object_body_id] *= (0.08 / 0.05)
    cube_gid = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_GEOM, "cube_geom")
    sim.model.geom_friction[cube_gid, 0] = 0.85
    # 修改质量/惯量后必须重新计算常量，否则隐式求解器会发散！
    mujoco.mj_setConst(sim.model, sim.data)

    _, R_down = robot.forward_kinematics(robot.q_home)
    ik_grasp = solve_ik_dls(robot, cube_pos, R_down, q_init=robot.q_home, use_nullspace=True)
    q_cmd = ik_grasp.q.copy()
    sim.data.qpos[sim.arm_qpos_ids] = q_cmd
    sim.set_arm_position(q_cmd)
    sim.open_gripper()
    mujoco.mj_forward(sim.model, sim.data)

    qp = QPVelocityController(
        robot, dq_max=1.5, joint_margin=0.05,
        pos_weight=120.0, rot_weight=45.0, damping_weight=1e-2, posture_weight=0.05,
    )

    dt_sim = sim.dt
    substeps = 5
    dt_ctrl = dt_sim * substeps
    Kp, Ko = 10.0, 8.0

    # 1. 先用“温柔”的初始夹持指令闭合（ctrl = 116 ≈ 轻捏，不蛮力捏死）
    grip_ctrl = 116.0
    for _ in range(int(round(0.6 / dt_ctrl))):
        sim.set_arm_position(q_cmd)
        sim.data.ctrl[sim.gripper_actuator_id] = grip_ctrl
        sim.step(substeps)

    # 2. 开始抬起 16 cm，并在途中实时监测摩擦锥比值 η = Ft / Fn
    p_lift_goal = cube_pos + np.array([0.0, 0.0, 0.16])
    lift_traj = CartesianTrajectory(cube_pos, R_down, p_lift_goal, R_down, duration=1.5, mode="quintic")
    eta_warn = 0.35       # 预滑移预警阈值（一旦接近滑动立刻加力！）
    slip_events = 0

    t_log, fn_log, ft_log, eta_log, slip_mm_log, ctrl_log = [], [], [], [], [], []
    total_s = 2.1
    n_steps = int(round(total_s / dt_ctrl))

    for k in range(n_steps):
        t = k * dt_ctrl
        q_c, _ = sim.get_arm_state()
        gw_c = sim.get_gripper_width()
        ep, er, J_c = robot.fk_and_jacobian(q_c, gripper_width=gw_c)
        smp = lift_traj.sample(min(t, lift_traj.duration))
        e_p, e_r, _ = compute_pose_error(smp.pos, smp.rot, ep, er)
        st = qp.solve(q_c, J_c, np.concatenate([smp.vel + Kp * e_p, smp.omega + Ko * e_r]))
        q_cmd = np.clip(q_cmd + st.dq_cmd * dt_ctrl, robot.q_min + 0.02, robot.q_max - 0.02)

        fn, ft = get_finger_contact_forces(sim)
        eta = ft / max(fn, 1.0) if fn > 0.5 else 0.0

        # 自适应触觉加力逻辑：一旦 η 超过预警值，立刻加大夹持力（减小 ctrl）
        if adaptive and fn > 0.2 and eta > eta_warn:
            grip_ctrl = max(0.0, grip_ctrl - 40.0)
            slip_events += 1

        sim.set_arm_position(q_cmd)
        sim.data.ctrl[sim.gripper_actuator_id] = grip_ctrl
        sim.step(substeps)

        c_pos, _ = sim.get_object_pose()
        e_pos_now, _ = sim.get_ee_pose()
        # 滑移量：指尖 Z 高度 - 方块 Z 高度（> 0 表示方块相对手掌往下滑了！）
        slip_mm = float((e_pos_now[2] - c_pos[2]) * 1000.0)

        t_log.append(t)
        fn_log.append(float(fn))
        ft_log.append(float(ft))
        eta_log.append(float(eta))
        slip_mm_log.append(slip_mm)
        ctrl_log.append(float(grip_ctrl))

    final_cube_z = float(sim.get_object_pose()[0][2])
    lifted_cm = (final_cube_z - float(cube_pos[2])) * 100.0
    max_slip_mm = float(np.max(slip_mm_log))
    peak_fn = float(np.max(fn_log))

    return {
        "adaptive": adaptive,
        "lifted_cm": lifted_cm,
        "max_slip_mm": max_slip_mm,
        "final_slip_mm": float(slip_mm_log[-1]),
        "peak_fn_n": peak_fn,
        "slip_trigger_count": slip_events,
        "final_grip_ctrl": float(grip_ctrl),
        "t": t_log,
        "fn_n": fn_log,
        "ft_n": ft_log,
        "eta": eta_log,
        "slip_mm": slip_mm_log,
        "grip_ctrl": ctrl_log,
    }


def main() -> None:
    robot = PandaModel()
    print("========== 模块10：触觉滑移检测 + 自适应夹持力对比实验 ==========")
    res_fixed = run_trial(robot, adaptive=False)
    res_adapt = run_trial(robot, adaptive=True)

    print(
        f"[固定温柔夹持] 最终抬起={res_fixed['lifted_cm']:.1f} cm | "
        f"最大下滑={res_fixed['max_slip_mm']:.1f} mm | 峰值夹紧力={res_fixed['peak_fn_n']:.1f} N"
    )
    print(
        f"[触觉自适应加力] 最终抬起={res_adapt['lifted_cm']:.1f} cm | "
        f"最大下滑={res_adapt['max_slip_mm']:.1f} mm | 峰值夹紧力={res_adapt['peak_fn_n']:.1f} N | "
        f"触发加力次数={res_adapt['slip_trigger_count']}"
    )

    out_json = project_root() / "results" / "module10_slip_check.json"
    out_json.parent.mkdir(parents=True, exist_ok=True)
    with out_json.open("w", encoding="utf-8") as f:
        json.dump({"fixed": res_fixed, "adaptive": res_adapt}, f, ensure_ascii=False, indent=2)
    print("指标已保存:", out_json)

    checks = {
        "固定温柔夹持发生明显下滑/掉落": res_fixed["max_slip_mm"] > 15.0 or res_fixed["lifted_cm"] < 12.0,
        "自适应触觉控制成功防滑并抬起 (> 13 cm)": res_adapt["lifted_cm"] > 13.0,
        "自适应控制下滑量显著低于固定夹持": res_adapt["max_slip_mm"] < res_fixed["max_slip_mm"],
    }
    print("\n========== 通过判据 ==========")
    all_ok = True
    for name, ok in checks.items():
        print(f"[{'PASS' if ok else 'FAIL'}] {name}")
        all_ok = all_ok and ok

    if not all_ok:
        raise SystemExit("模块10（触觉滑移检测与自适应夹持）验证未通过")
    print("\n模块10验证通过：触觉摩擦锥滑移检测 + 自适应加力成功防滑！")


if __name__ == "__main__":
    main()
