#!/usr/bin/env python3
"""生成 Word 学习手册所需的高清示意图（保存至 docs/figures/）。

图表清单:
1. fig_arch_compare.png      : 耦合式仿真代码 vs Pinocchio 解耦 Sim2Real 架构对比
2. fig_jacobian_frames.png   : Pinocchio 雅可比三种参考系（LOCAL / WORLD / LOCAL_WORLD_ALIGNED）直观对比
3. fig_module2_timing.png    : 模块 2 Pinocchio 实测耗时 vs 1 kHz 实时周期预算（真实 JSON 数据）
"""

from __future__ import annotations

import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
from matplotlib import font_manager
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
FIG_DIR = ROOT / "docs" / "figures"
FIG_DIR.mkdir(parents=True, exist_ok=True)


def setup_chinese_font() -> None:
    """自动选择系统中可用的中文字体，避免方框乱码。"""
    candidates = [
        "Noto Sans CJK SC",
        "Noto Sans CJK HK",
        "Noto Sans CJK JP",
        "AR PL UMing CN",
        "Droid Sans Fallback",
    ]
    available = {f.name for f in font_manager.fontManager.ttflist}
    for name in candidates:
        if name in available:
            plt.rcParams["font.sans-serif"] = [name, "DejaVu Sans"]
            break
    plt.rcParams["axes.unicode_minus"] = False


def draw_box(ax, x, y, w, h, text, fc="#EEF4FB", ec="#2B5B84", lw=1.6, fontsize=10, textcolor="#1A2433", bold=False):
    box = FancyBboxPatch(
        (x, y),
        w,
        h,
        boxstyle="round,pad=0.02,rounding_size=0.03",
        facecolor=fc,
        edgecolor=ec,
        linewidth=lw,
    )
    ax.add_patch(box)
    ax.text(
        x + w / 2,
        y + h / 2,
        text,
        ha="center",
        va="center",
        fontsize=fontsize,
        color=textcolor,
        fontweight="bold" if bold else "normal",
        linespacing=1.4,
    )


def draw_arrow(ax, x1, y1, x2, y2, color="#4A5568", lw=1.6, label=None, lx=None, ly=None):
    arr = FancyArrowPatch(
        (x1, y1),
        (x2, y2),
        arrowstyle="-|>,head_length=6,head_width=3.5",
        color=color,
        linewidth=lw,
        mutation_scale=1.0,
    )
    ax.add_patch(arr)
    if label:
        ax.text(
            (x1 + x2) / 2 if lx is None else lx,
            (y1 + y2) / 2 if ly is None else ly,
            label,
            ha="center",
            va="center",
            fontsize=8.5,
            color="#2D3748",
            bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.85),
        )


def make_arch_compare() -> Path:
    fig, ax = plt.subplots(figsize=(11.5, 5.2), dpi=200)
    ax.set_xlim(0, 12)
    ax.set_ylim(0, 5.4)
    ax.axis("off")

    # 标题
    ax.text(6.0, 5.05, "为什么要在 MuJoCo 外面再包一层 Pinocchio？", ha="center", va="center", fontsize=14, fontweight="bold", color="#1A2433")

    # 左半：耦合式
    left_bg = FancyBboxPatch((0.25, 0.35), 4.7, 4.3, boxstyle="round,pad=0.05,rounding_size=0.08", fc="#FFF6F6", ec="#C53030", lw=1.4, ls="--")
    ax.add_patch(left_bg)
    ax.text(2.6, 4.35, "X  初学者常见写法（强耦合）", ha="center", va="center", fontsize=11.5, fontweight="bold", color="#9B2C2C")

    draw_box(ax, 0.7, 3.1, 3.8, 0.85, "上层控制器（IK / 阻抗）\n直接调用 mj_jacSite / qfrc_bias", fc="#FFFFFF", ec="#C53030", fontsize=9.8)
    draw_box(ax, 0.7, 1.55, 3.8, 0.9, "MuJoCo 仿真器\n（既是物理世界，又兼职算公式）", fc="#FED7D7", ec="#C53030", fontsize=9.8, bold=True)
    draw_box(ax, 0.7, 0.55, 3.8, 0.65, "换成真机 libfranka？\n真机没有 MuJoCo -> 控制器跑不起来", fc="#EDF2F7", ec="#718096", fontsize=9.0, textcolor="#4A5568")

    draw_arrow(ax, 2.0, 3.1, 2.0, 2.45, color="#C53030", label="依赖 API", lx=1.42)
    draw_arrow(ax, 3.2, 2.45, 3.2, 3.1, color="#C53030", label="拿 J, M, h", lx=3.82)
    draw_arrow(ax, 2.6, 1.55, 2.6, 1.2, color="#718096")

    # 右半：解耦式
    right_bg = FancyBboxPatch((5.35, 0.35), 6.4, 4.3, boxstyle="round,pad=0.05,rounding_size=0.08", fc="#F2FBF6", ec="#2F855A", lw=1.4)
    ax.add_patch(right_bg)
    ax.text(8.55, 4.35, "√  本项目当前架构（Sim2Real 解耦）", ha="center", va="center", fontsize=11.5, fontweight="bold", color="#22543D")

    draw_box(ax, 5.75, 3.15, 5.6, 0.8, "上层规划与控制（IK / QP / 阻抗控制 / 状态机）\n完全不 import mujoco，只认标准状态与指令", fc="#FFFFFF", ec="#2B6CB0", fontsize=9.8, bold=True)
    draw_box(ax, 5.75, 1.8, 2.6, 0.85, "独立模型层\nPinocchio (PandaModel)\n只读 panda.xml 算 FK, J, M, h", fc="#DBEAFE", ec="#2B6CB0", fontsize=9.0, bold=True)
    draw_box(ax, 8.75, 1.8, 2.6, 0.85, "底层驱动抽象层\n读 q, dq，发目标位置或力矩", fc="#D1FAE5", ec="#2F855A", fontsize=9.0, bold=True)
    draw_box(ax, 8.75, 0.6, 1.22, 0.72, "仿真:\nMuJoCo", fc="#C6F6D5", ec="#2F855A", fontsize=9.0, bold=True)
    draw_box(ax, 10.13, 0.6, 1.22, 0.72, "真机:\nlibfranka", fc="#E6FFFA", ec="#2C7A7B", fontsize=9.0, bold=True)

    draw_arrow(ax, 7.05, 2.65, 7.05, 3.15, color="#2B6CB0", label="FK, J, M, h", lx=6.35)
    draw_arrow(ax, 9.65, 2.65, 9.65, 3.15, color="#2F855A", label="q, dq", lx=9.25)
    draw_arrow(ax, 10.45, 3.15, 10.45, 2.65, color="#2F855A", label="指令 τ/q_d", lx=11.02)
    draw_arrow(ax, 8.75, 2.22, 8.35, 2.22, color="#4A5568", label="q, dq", ly=2.43)
    draw_arrow(ax, 9.36, 1.8, 9.36, 1.32, color="#2F855A")
    draw_arrow(ax, 10.74, 1.8, 10.74, 1.32, color="#2C7A7B")

    ax.text(7.05, 0.96, "提示：未来换真机，\n左边的控制器和 Pinocchio\n一行算法代码都不用改！", ha="center", va="center", fontsize=8.8, color="#22543D",
            bbox=dict(boxstyle="round,pad=0.35", fc="#E6FFED", ec="#9AE6B4", lw=1.0))

    fig.tight_layout()
    out = FIG_DIR / "fig_arch_compare.png"
    fig.savefig(out, bbox_inches="tight", dpi=200)
    plt.close(fig)
    return out


def make_jacobian_frames() -> Path:
    fig, axes = plt.subplots(1, 3, figsize=(11.6, 3.85), dpi=200)
    titles = [
        ("LOCAL（末端自身系）", "#B7791F", "#FEFCBF", "原点在指尖 TCP\n坐标轴跟着手腕一起歪\n适合：力控传感器自身方向"),
        ("WORLD（空间旋量系）", "#9B2C2C", "#FED7D7", "原点跑回世界原点 (0,0,0)！\n不是指尖点的实际线速度\n误用会导致位置误差爆炸"),
        ("LOCAL_WORLD_ALIGNED ★", "#22543D", "#C6F6D5", "原点在指尖 TCP\n坐标轴与世界系完全平行\n与 Craig 教材和 MuJoCo 一致"),
    ]

    for idx, (ax, (title, ec, bg, desc)) in enumerate(zip(axes, titles)):
        ax.set_xlim(-0.5, 3.6)
        ax.set_ylim(-0.6, 2.75)
        ax.set_aspect("equal")
        ax.axis("off")

        card = FancyBboxPatch((-0.4, -0.5), 3.9, 3.15, boxstyle="round,pad=0.04,rounding_size=0.08", fc=bg, ec=ec, lw=1.5, alpha=0.42)
        ax.add_patch(card)
        ax.text(1.55, 2.4, title, ha="center", va="center", fontsize=10.5, fontweight="bold", color=ec)

        # 世界原点和简易机械臂
        o = np.array([0.3, 0.75])
        j1 = np.array([0.9, 1.5])
        tcp = np.array([2.25, 1.3])
        # 世界系虚线轴
        ax.annotate("", xy=(0.85, 0.75), xytext=o, arrowprops=dict(arrowstyle="->", color="#718096", lw=1.2, ls="--"))
        ax.annotate("", xy=(0.3, 1.3), xytext=o, arrowprops=dict(arrowstyle="->", color="#718096", lw=1.2, ls="--"))
        ax.text(0.25, 0.55, "世界原点 O", ha="center", fontsize=7.8, color="#4A5568")

        # 机械臂连杆
        ax.plot([o[0], j1[0], tcp[0]], [o[1], j1[1], tcp[1]], color="#4A5568", lw=3.2, solid_capstyle="round", zorder=2)
        ax.scatter([o[0], j1[0]], [o[1], j1[1]], s=36, color="#2D3748", zorder=3)
        ax.scatter([tcp[0]], [tcp[1]], s=60, color="#E53E3E", zorder=4)
        ax.text(tcp[0], tcp[1] - 0.25, "TCP (指尖)", ha="center", fontsize=8.0, color="#C53030", fontweight="bold")

        # 各模式对应的参考系坐标轴
        if idx == 0:  # LOCAL: 原点在 TCP，旋转 30°
            ang = np.deg2rad(-28)
            vx = np.array([np.cos(ang), np.sin(ang)]) * 0.72
            vy = np.array([-np.sin(ang), np.cos(ang)]) * 0.72
            ax.annotate("", xy=tcp + vx, xytext=tcp, arrowprops=dict(arrowstyle="->", color="#D69E2E", lw=2.3))
            ax.annotate("", xy=tcp + vy, xytext=tcp, arrowprops=dict(arrowstyle="->", color="#2B6CB0", lw=2.3))
            ax.text(*(tcp + vx + [0.05, -0.05]), "x_ee", fontsize=8.2, color="#975A16", fontweight="bold")
            ax.text(*(tcp + vy + [0.05, 0.05]), "z_ee", fontsize=8.2, color="#2B6CB0", fontweight="bold")
        elif idx == 1:  # WORLD: 原点在 O，对齐世界
            ax.annotate("", xy=o + [0.75, 0.0], xytext=o, arrowprops=dict(arrowstyle="->", color="#C53030", lw=2.4))
            ax.annotate("", xy=o + [0.0, 0.75], xytext=o, arrowprops=dict(arrowstyle="->", color="#C53030", lw=2.4))
            ax.text(o[0] + 0.85, o[1], "x_w", fontsize=8.2, color="#9B2C2C", fontweight="bold")
            ax.text(o[0] - 0.05, o[1] + 0.85, "z_w", fontsize=8.2, color="#9B2C2C", fontweight="bold")
            ax.text(1.55, 1.85, "算的速度锚点在 O 点！", ha="center", fontsize=8.2, color="#9B2C2C", fontweight="bold")
        else:  # LOCAL_WORLD_ALIGNED: 原点在 TCP，轴平行世界
            ax.annotate("", xy=tcp + [0.75, 0.0], xytext=tcp, arrowprops=dict(arrowstyle="->", color="#2F855A", lw=2.4))
            ax.annotate("", xy=tcp + [0.0, 0.75], xytext=tcp, arrowprops=dict(arrowstyle="->", color="#2F855A", lw=2.4))
            ax.text(tcp[0] + 0.82, tcp[1], "x_w", fontsize=8.2, color="#22543D", fontweight="bold")
            ax.text(tcp[0] + 0.02, tcp[1] + 0.82, "z_w", fontsize=8.2, color="#22543D", fontweight="bold")

        ax.text(1.55, 0.03, desc, ha="center", va="center", fontsize=8.4, color="#1A2433", linespacing=1.45)

    fig.suptitle("Pinocchio 计算雅可比时，为什么必须选 LOCAL_WORLD_ALIGNED？", fontsize=13, fontweight="bold", color="#1A2433", y=1.01)
    fig.tight_layout()
    out = FIG_DIR / "fig_jacobian_frames.png"
    fig.savefig(out, bbox_inches="tight", dpi=200)
    plt.close(fig)
    return out


def make_module2_timing() -> Path:
    metrics_path = ROOT / "results" / "module2_pinocchio_check.json"
    with metrics_path.open("r", encoding="utf-8") as f:
        m = json.load(f)

    labels = ["仅运动学\nFK + J", "全动力学\nFK + J + M + h + g"]
    means = [m["fk_jacobian_mean_us"], m["full_kindyn_mean_us"]]
    p99s = [m["fk_jacobian_p99_us"], m["full_kindyn_p99_us"]]

    x = np.arange(len(labels))
    w = 0.30

    fig, ax = plt.subplots(figsize=(8.6, 4.4), dpi=200)
    b1 = ax.bar(x - w / 2, means, width=w, color="#3182CE", label="平均耗时 (Mean)")
    b2 = ax.bar(x + w / 2, p99s, width=w, color="#2C5282", label="P99 耗时（99% 周期以内）")

    ax.axhline(1000.0, color="#C53030", linestyle="--", linewidth=1.8, label="1 kHz 实时控制周期上限 (1000 us)")
    ax.text(1.42, 1025, "1000 us = 1 ms", color="#C53030", fontsize=9, fontweight="bold", ha="right")

    for bars in (b1, b2):
        for bar in bars:
            val = bar.get_height()
            ax.text(bar.get_x() + bar.get_width() / 2, val + 22, f"{val:.1f} us", ha="center", va="bottom", fontsize=9.2, fontweight="bold", color="#1A2433")

    ax.set_xticks(x)
    ax.set_xticklabels(labels, fontsize=10.5)
    ax.set_ylabel("单次计算耗时（微秒 us）", fontsize=10.5)
    ax.set_ylim(0, 1180)
    ax.set_title("模块 2 实测：Pinocchio 单步计算耗时 vs 1 kHz 实时周期（1000 次采样）", fontsize=12, fontweight="bold", pad=12)
    ax.grid(axis="y", linestyle=":", alpha=0.6)
    ax.legend(loc="upper left", fontsize=9.2)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)

    fig.tight_layout()
    out = FIG_DIR / "fig_module2_timing.png"
    fig.savefig(out, bbox_inches="tight", dpi=200)
    plt.close(fig)
    return out


def make_module3_dls_vs_pinv() -> Path:
    data_path = ROOT / "results" / "module3_ik_qp_check.json"
    with data_path.open("r", encoding="utf-8") as f:
        d = json.load(f)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.4, 4.3), dpi=200)

    # 左图：奇异初值收敛曲线对比（只画前 40 步看清区别）
    pinv_hist = d["exp_a_singularity"]["pinv"]["pos_history"][:40]
    dls_hist = d["exp_a_singularity"]["dls"]["pos_history"]
    ax1.semilogy(range(len(pinv_hist)), [max(x, 1e-6) for x in pinv_hist], "o-", color="#C53030", lw=1.8, ms=3.5, label="普通伪逆 (λ=0) —— 震荡发散不收敛")
    ax1.semilogy(range(len(dls_hist)), [max(x, 1e-6) for x in dls_hist], "s-", color="#2F855A", lw=2.0, ms=4.5, label=f"自适应 DLS —— {d['exp_a_singularity']['dls']['iters']} 步收敛")
    ax1.axhline(1e-4, color="#4A5568", ls="--", lw=1.2, label="位置收敛阈值 (0.1 mm = 1e-4 m)")
    ax1.set_xlabel("迭代步数 (Iteration)", fontsize=10)
    ax1.set_ylabel("位置误差 (m，对数坐标)", fontsize=10)
    ax1.set_title("实验 A：奇异点附近（σ_min=0.017）收敛对比", fontsize=11, fontweight="bold")
    ax1.grid(True, which="both", ls=":", alpha=0.55)
    ax1.legend(fontsize=8.3, loc="best")
    ax1.spines["top"].set_visible(False)
    ax1.spines["right"].set_visible(False)

    # 右图：不同阻尼 λ 收敛步数
    sweep = d["exp_b_damping_sweep"]
    labels = [f"{r['lambda']:.3f}" for r in sweep]
    iters = [r["iters"] for r in sweep]
    bars = ax2.bar(labels, iters, color=["#3182CE", "#3182CE", "#2B6CB0", "#2C5282", "#1A365D"], width=0.58)
    for b, it in zip(bars, iters):
        ax2.text(b.get_x() + b.get_width() / 2, it + 0.6, f"{it} 步", ha="center", va="bottom", fontsize=9.2, fontweight="bold")
    ax2.set_xlabel("固定阻尼系数 λ", fontsize=10)
    ax2.set_ylabel("收敛所需迭代步数", fontsize=10)
    ax2.set_ylim(0, max(iters) + 6)
    ax2.set_title("实验 B：阻尼 λ 越大越稳，但收敛变慢", fontsize=11, fontweight="bold")
    ax2.grid(axis="y", ls=":", alpha=0.55)
    ax2.spines["top"].set_visible(False)
    ax2.spines["right"].set_visible(False)

    fig.tight_layout()
    out = FIG_DIR / "fig_module3_dls_vs_pinv.png"
    fig.savefig(out, bbox_inches="tight", dpi=200)
    plt.close(fig)
    return out


def make_module3_qp_limit() -> Path:
    data_path = ROOT / "results" / "module3_ik_qp_check.json"
    with data_path.open("r", encoding="utf-8") as f:
        d = json.load(f)

    qp = d["exp_d_qp"]
    nl = qp["near_limit_test"]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.4, 4.3), dpi=200)

    # 左图：OSQP 直线跟踪位置误差
    ax1.plot(qp["t"], qp["pos_err_mm_log"], color="#2B6CB0", lw=2.0, label=f"位置误差 (RMSE={qp['pos_rmse_mm']:.3f} mm)")
    ax1.set_xlabel("时间 (s)", fontsize=10)
    ax1.set_ylabel("TCP 位置误差 (mm)", fontsize=10)
    ax1.set_ylim(0, max(qp["pos_err_mm_log"]) * 1.35)
    ax1.set_title("实验 D：OSQP 任务空间直线跟踪误差", fontsize=11, fontweight="bold")
    ax1.grid(True, ls=":", alpha=0.55)
    ax1.legend(fontsize=9, loc="lower right")
    ax1.spines["top"].set_visible(False)
    ax1.spines["right"].set_visible(False)

    # 右图：贴关节限位压力测试
    names = ["普通伪逆\n(无约束)", "OSQP 控制器\n(带软限位约束)"]
    vals = [nl["pinv_dq4"], nl["qp_dq4"]]
    colors = ["#C53030", "#2F855A"]
    bars = ax2.bar(names, vals, color=colors, width=0.52)
    ax2.axhline(nl["qp_ub4"], color="#C05621", ls="--", lw=1.8, label=f"关节4 安全速度上界 ub={nl['qp_ub4']:.2f} rad/s")
    for b, v in zip(bars, vals):
        ax2.text(b.get_x() + b.get_width() / 2, v + 0.08, f"{v:+.2f} rad/s", ha="center", va="bottom", fontsize=9.8, fontweight="bold")
    ax2.set_ylabel("关节 4 输出速度 dq[3] (rad/s)", fontsize=10)
    ax2.set_ylim(0, max(vals) + 0.55)
    ax2.set_title("贴近关节限位时的安全保护对比", fontsize=11, fontweight="bold")
    ax2.grid(axis="y", ls=":", alpha=0.55)
    ax2.legend(fontsize=8.8, loc="upper right")
    ax2.spines["top"].set_visible(False)
    ax2.spines["right"].set_visible(False)

    fig.tight_layout()
    out = FIG_DIR / "fig_module3_qp_limit.png"
    fig.savefig(out, bbox_inches="tight", dpi=200)
    plt.close(fig)
    return out


def make_module4_traj_compare() -> Path:
    data_path = ROOT / "results" / "module4_trajectory_check.json"
    with data_path.open("r", encoding="utf-8") as f:
        d = json.load(f)

    lin = d["linear"]
    qui = d["quintic"]
    t = lin["t"]

    fig, axes = plt.subplots(2, 2, figsize=(11.4, 7.2), dpi=200)

    # (1) 期望线速度
    ax = axes[0, 0]
    ax.plot(t, lin["v_des"], "--", color="#C53030", lw=2.0, label="匀速直线 (启停突变)")
    ax.plot(t, qui["v_des"], color="#2F855A", lw=2.2, label="五次多项式 (起止均为 0)")
    ax.set_title("期望 TCP 线速度 v_des(t)", fontsize=10.8, fontweight="bold")
    ax.set_ylabel("线速度 (m/s)", fontsize=9.8)
    ax.grid(True, ls=":", alpha=0.55)
    ax.legend(fontsize=8.6)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)

    # (2) 实际执行峰值关节速度
    ax = axes[0, 1]
    ax.plot(t, lin["max_abs_dq"], "--", color="#C53030", lw=2.0, label=f"匀速 (峰值 {lin['peak_joint_vel_rad_s']:.2f} rad/s)")
    ax.plot(t, qui["max_abs_dq"], color="#2F855A", lw=2.2, label=f"五次 (峰值 {qui['peak_joint_vel_rad_s']:.2f} rad/s)")
    ax.set_title("实际执行关节最大速度 max|dq|", fontsize=10.8, fontweight="bold")
    ax.set_ylabel("关节速度 (rad/s)", fontsize=9.8)
    ax.grid(True, ls=":", alpha=0.55)
    ax.legend(fontsize=8.6)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)

    # (3) 实际执行峰值关节加速度（冲击对比核心图！）
    ax = axes[1, 0]
    ax.plot(t, lin["max_abs_ddq"], color="#C53030", lw=1.9, label=f"匀速 (峰值 {lin['peak_joint_acc_rad_s2']:.1f} rad/s²)")
    ax.plot(t, qui["max_abs_ddq"], color="#2F855A", lw=2.2, label=f"五次 (峰值 {qui['peak_joint_acc_rad_s2']:.2f} rad/s²)")
    ax.set_title(f"关节加速度冲击对比（峰值降低 {d['peak_acc_reduction_pct']:.1f}%）", fontsize=10.8, fontweight="bold")
    ax.set_xlabel("时间 (s)", fontsize=9.8)
    ax.set_ylabel("关节加速度 (rad/s²)", fontsize=9.8)
    ax.grid(True, ls=":", alpha=0.55)
    ax.legend(fontsize=8.6)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)

    # (4) 位置跟踪误差
    ax = axes[1, 1]
    ax.plot(t, lin["pos_err_mm"], "--", color="#C53030", lw=1.9, label=f"匀速 (RMSE={lin['pos_rmse_mm']:.3f} mm)")
    ax.plot(t, qui["pos_err_mm"], color="#2F855A", lw=2.2, label=f"五次 (RMSE={qui['pos_rmse_mm']:.3f} mm)")
    ax.set_title("闭环位置跟踪误差", fontsize=10.8, fontweight="bold")
    ax.set_xlabel("时间 (s)", fontsize=9.8)
    ax.set_ylabel("位置误差 (mm)", fontsize=9.8)
    ax.grid(True, ls=":", alpha=0.55)
    ax.legend(fontsize=8.6)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)

    fig.suptitle("模块 4 实测：匀速直线 vs 五次多项式 + 四元数 SLERP（Pinocchio + OSQP 闭环）", fontsize=12.5, fontweight="bold", y=1.01)
    fig.tight_layout()
    out = FIG_DIR / "fig_module4_traj_compare.png"
    fig.savefig(out, bbox_inches="tight", dpi=200)
    plt.close(fig)
    return out


def make_rotation_4ways() -> Path:
    """图 2-2：3D 姿态的 4 种表示法（欧拉角/旋转矩阵/等效轴角/四元数）一图看懂。"""
    from matplotlib.patches import Arc, Circle

    fig, axes = plt.subplots(1, 4, figsize=(13.2, 3.65), dpi=200)
    specs = [
        ("① 欧拉角 (RPY)", "#C05621", "#FFF8EB", "3 个角度：Roll / Pitch / Yaw\n人眼最好懂\n坑：Pitch=90° 会万向节锁"),
        ("② 旋转矩阵 R", "#2B6CB0", "#EBF8FF", "3×3 矩阵（9 个数）\n3 列 = 物体 x/y/z 轴方向\n无奇异，但不能直接相加"),
        ("③ 等效轴角 θ·k", "#2F855A", "#F0FFF4", "3 个数 = 方向 k × 角度 θ\n“绕筷子拧一下”\n最适合做姿态误差 e_R"),
        ("④ 四元数 [w,x,y,z]", "#6B46C1", "#FAF5FF", "4 维单位球面上的点\n沿最短圆弧 SLERP 滑行\n坑：q 与 -q 是同姿态"),
    ]

    for idx, (ax, (title, ec, bg, desc)) in enumerate(zip(axes, specs)):
        ax.set_xlim(-1.35, 1.35)
        ax.set_ylim(-1.62, 1.38)
        ax.set_aspect("equal")
        ax.axis("off")

        card = FancyBboxPatch((-1.28, -1.55), 2.56, 2.86, boxstyle="round,pad=0.03,rounding_size=0.1", fc=bg, ec=ec, lw=1.5)
        ax.add_patch(card)
        ax.text(0.0, 1.08, title, ha="center", va="center", fontsize=10.2, fontweight="bold", color=ec)

        cy = 0.08
        if idx == 0:
            # 欧拉角：三轴 + 三个小弧箭头
            ax.annotate("", xy=(0.82, cy - 0.1), xytext=(0, cy), arrowprops=dict(arrowstyle="->", color="#C53030", lw=2.0))
            ax.annotate("", xy=(-0.55, cy - 0.35), xytext=(0, cy), arrowprops=dict(arrowstyle="->", color="#2F855A", lw=2.0))
            ax.annotate("", xy=(0.0, cy + 0.72), xytext=(0, cy), arrowprops=dict(arrowstyle="->", color="#2B6CB0", lw=2.0))
            ax.text(0.86, cy - 0.15, "Roll", fontsize=7.6, color="#C53030", fontweight="bold")
            ax.text(-0.98, cy - 0.38, "Pitch", fontsize=7.6, color="#2F855A", fontweight="bold")
            ax.text(0.0, cy + 0.80, "Yaw", ha="center", fontsize=7.6, color="#2B6CB0", fontweight="bold")
            arc = Arc((0, cy + 0.35), 0.55, 0.24, angle=0, theta1=200, theta2=350, color="#2B6CB0", lw=1.6)
            ax.add_patch(arc)
            arc2 = Arc((0.35, cy - 0.05), 0.28, 0.45, angle=0, theta1=-70, theta2=110, color="#C53030", lw=1.6)
            ax.add_patch(arc2)
        elif idx == 1:
            # 旋转矩阵：三根正交彩色基向量 + 矩阵示意图
            ax.annotate("", xy=(0.72, cy + 0.22), xytext=(-0.2, cy - 0.15), arrowprops=dict(arrowstyle="->", color="#C53030", lw=2.2))
            ax.annotate("", xy=(-0.72, cy + 0.48), xytext=(-0.2, cy - 0.15), arrowprops=dict(arrowstyle="->", color="#2F855A", lw=2.2))
            ax.annotate("", xy=(-0.1, cy + 0.65), xytext=(-0.2, cy - 0.15), arrowprops=dict(arrowstyle="->", color="#2B6CB0", lw=2.2))
            ax.text(0.75, cy + 0.22, "x 轴", fontsize=8.0, color="#C53030", fontweight="bold")
            ax.text(-0.98, cy + 0.48, "y 轴", fontsize=8.0, color="#2F855A", fontweight="bold")
            ax.text(-0.08, cy + 0.72, "z 轴", fontsize=8.0, color="#2B6CB0", fontweight="bold")
            ax.text(0.0, cy - 0.52, "R = [ x  |  y  |  z ]", ha="center", va="center", fontsize=8.8, fontweight="bold",
                    color="#1A365D", bbox=dict(boxstyle="round,pad=0.22", fc="white", ec="#90CDF4", lw=1.0))
        elif idx == 2:
            # 轴角：一根旋转轴 k + 绕轴旋转弧 θ
            ax.plot([-0.42, 0.48], [cy - 0.55, cy + 0.65], color="#2F855A", lw=2.6, ls="-")
            ax.annotate("", xy=(0.56, cy + 0.76), xytext=(0.40, cy + 0.55), arrowprops=dict(arrowstyle="->", color="#2F855A", lw=2.6))
            ax.text(0.64, cy + 0.68, "k 转轴", fontsize=8.0, color="#22543D", fontweight="bold")
            arc = Arc((0.05, cy + 0.08), 0.92, 0.42, angle=-32, theta1=150, theta2=390, color="#C05621", lw=2.2)
            ax.add_patch(arc)
            ax.text(0.55, cy - 0.16, "转角 θ", fontsize=8.2, color="#C05621", fontweight="bold")
        else:
            # 四元数：单位圆/球面上 q0 -> q1 最短圆弧 vs -q1 远路
            circ = Circle((0.0, cy + 0.05), 0.66, fill=True, fc="#FFFFFF", ec="#805AD5", lw=1.6)
            ax.add_patch(circ)
            q0 = np.array([0.66 * np.cos(0.45), cy + 0.05 + 0.66 * np.sin(0.45)])
            q1 = np.array([0.66 * np.cos(1.85), cy + 0.05 + 0.66 * np.sin(1.85)])
            qn1 = -np.array([0.66 * np.cos(1.85), 0.66 * np.sin(1.85)]) + np.array([0.0, cy + 0.05])
            ax.scatter([q0[0], q1[0], qn1[0]], [q0[1], q1[1], qn1[1]], s=38, color=["#2B6CB0", "#2F855A", "#C53030"], zorder=4)
            ax.text(q0[0] + 0.08, q0[1] + 0.04, "q0", fontsize=7.8, color="#2B6CB0", fontweight="bold")
            ax.text(q1[0] - 0.16, q1[1] + 0.10, "q1", fontsize=7.8, color="#2F855A", fontweight="bold")
            ax.text(qn1[0] + 0.06, qn1[1] - 0.16, "-q1", fontsize=7.8, color="#C53030", fontweight="bold")
            short_arc = Arc((0, cy + 0.05), 1.32, 1.32, angle=0, theta1=26, theta2=106, color="#2F855A", lw=2.8)
            long_arc = Arc((0, cy + 0.05), 1.32, 1.32, angle=0, theta1=-74, theta2=26, color="#C53030", lw=1.6, ls="--")
            ax.add_patch(short_arc)
            ax.add_patch(long_arc)
            ax.text(0.0, cy + 0.05, "最短弧", ha="center", va="center", fontsize=7.2, color="#2F855A", fontweight="bold")

        ax.text(0.0, -1.08, desc, ha="center", va="center", fontsize=8.0, color="#1A2433", linespacing=1.42)

    fig.suptitle("一图看懂：描述 3D 姿态（朝向）的 4 种常用语言", fontsize=13, fontweight="bold", color="#1A2433", y=1.02)
    fig.tight_layout()
    out = FIG_DIR / "fig_rotation_4ways.png"
    fig.savefig(out, bbox_inches="tight", dpi=200)
    plt.close(fig)
    return out


def make_nullspace_elbow() -> Path:
    """图 3-0：用平面连杆直观理解 7-DoF 冗余与零空间（指尖不动，肘部自由摆动）。"""
    fig, ax = plt.subplots(figsize=(8.6, 4.3), dpi=200)
    ax.set_xlim(-0.35, 3.65)
    ax.set_ylim(-0.45, 2.55)
    ax.set_aspect("equal")
    ax.axis("off")

    base = np.array([0.35, 0.45])
    tcp = np.array([2.85, 0.75])

    # 舒适构型（实线绿）
    e1_ok = np.array([1.25, 1.35])
    e2_ok = np.array([2.15, 1.45])
    # 别扭/过高构型（虚线红）
    e1_awk = np.array([0.95, 2.05])
    e2_awk = np.array([1.95, 2.00])

    # 桌面
    ax.plot([2.25, 3.45], [0.55, 0.55], color="#8B5A2B", lw=5.0, solid_capstyle="round")
    ax.fill_between([2.25, 3.45], 0.35, 0.55, color="#DEB887", alpha=0.55)
    # 方块
    ax.add_patch(FancyBboxPatch((2.73, 0.57), 0.24, 0.22, boxstyle="square,pad=0", fc="#3182CE", ec="#1A365D", lw=1.2))
    ax.text(2.85, 0.22, "目标方块（桌面）", ha="center", fontsize=8.8, color="#4A5568")

    # 两种构型连杆
    ax.plot([base[0], e1_awk[0], e2_awk[0], tcp[0]], [base[1], e1_awk[1], e2_awk[1], tcp[1]],
            color="#C53030", lw=2.8, ls="--", marker="o", ms=7, label="无零空间：肘部别扭抬高（容易撞限位）")
    ax.plot([base[0], e1_ok[0], e2_ok[0], tcp[0]], [base[1], e1_ok[1], e2_ok[1], tcp[1]],
            color="#2F855A", lw=4.0, marker="o", ms=8, label="有零空间：拉近舒适构型 q_home")

    # 指尖重合点
    ax.scatter([tcp[0]], [tcp[1]], s=110, color="#E53E3E", zorder=6)
    ax.text(tcp[0] + 0.14, tcp[1] + 0.20, "指尖 TCP 位置\n与姿态完全相同！", fontsize=9.0, color="#9B2C2C", fontweight="bold")
    ax.text(base[0], base[1] - 0.24, "基座 Base", ha="center", fontsize=8.8, color="#2D3748", fontweight="bold")

    # 双箭头表示零空间可自由摆动
    ax.annotate("", xy=(1.22, 1.48), xytext=(1.02, 1.93),
                arrowprops=dict(arrowstyle="<->", color="#2B6CB0", lw=2.2))
    ax.text(1.75, 1.72, "肘部在“零空间”里自由摆动\n（不干扰末端抓取）", fontsize=8.8, color="#2B6CB0",
            fontweight="bold", bbox=dict(boxstyle="round,pad=0.25", fc="#EBF8FF", ec="#90CDF4", lw=1.0))

    ax.set_title("直观理解 7-DoF 冗余与零空间：手掌按住方块不动，手肘可以上下抬！", fontsize=11.8, fontweight="bold", pad=8)
    ax.legend(loc="lower left", fontsize=8.8, frameon=True, facecolor="white", edgecolor="#CBD5E0")

    fig.tight_layout()
    out = FIG_DIR / "fig_nullspace_elbow.png"
    fig.savefig(out, bbox_inches="tight", dpi=200)
    plt.close(fig)
    return out


def make_poly_3_4_5() -> Path:
    """图 4-0：1次 / 3次 / 4次 / 5次多项式的位置、速度、加速度对比（直观展示 4 次为何无解）。"""
    tau = np.linspace(0.0, 1.0, 400)

    # 1次: tau
    s1 = tau
    v1 = np.ones_like(tau)
    a1 = np.zeros_like(tau)

    # 3次: 3tau^2 - 2tau^3
    s3 = 3 * tau**2 - 2 * tau**3
    v3 = 6 * tau - 6 * tau**2
    a3 = 6 - 12 * tau

    # 4次（满足前5个条件，放弃终点加速度=0）: 4tau^3 - 3tau^4
    s4 = 4 * tau**3 - 3 * tau**4
    v4 = 12 * tau**2 - 12 * tau**3
    a4 = 24 * tau - 36 * tau**2

    # 5次: 10tau^3 - 15tau^4 + 6tau^5
    s5 = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    v5 = 30 * tau**2 - 60 * tau**3 + 30 * tau**4
    a5 = 60 * tau - 180 * tau**2 + 120 * tau**3

    fig, axes = plt.subplots(1, 3, figsize=(12.6, 4.1), dpi=200)
    curves = [
        ("1 次（匀速直线）", s1, v1, a1, "#718096", ":", 1.8),
        ("3 次（起点/终点加速度突变）", s3, v3, a3, "#D69E2E", "--", 2.0),
        ("4 次（终点 s''(1)=-12 ≠ 0！）", s4, v4, a4, "#C53030", "-.", 2.2),
        ("5 次（起止位置/速度/加速度全平滑）", s5, v5, a5, "#2F855A", "-", 2.6),
    ]

    titles = ["位置进度 s(τ)", "速度进度 s'(τ)", "加速度进度 s''(τ)"]
    ylabels = ["s(τ)", "s'(τ)", "s''(τ)"]

    for label, s, v, a, c, ls, lw in curves:
        axes[0].plot(tau, s, color=c, ls=ls, lw=lw, label=label)
        axes[1].plot(tau, v, color=c, ls=ls, lw=lw)
        axes[2].plot(tau, a, color=c, ls=ls, lw=lw)

    # 重点标注 4 次多项式终点加速度 = -12！
    axes[2].scatter([1.0], [-12.0], color="#C53030", s=55, zorder=5)
    axes[2].annotate("4 次矛盾点:\ns''(1) = -12 ≠ 0", xy=(1.0, -12.0), xytext=(0.50, -11.5),
                     arrowprops=dict(arrowstyle="->", color="#C53030", lw=1.5),
                     fontsize=8.3, color="#9B2C2C", fontweight="bold",
                     bbox=dict(boxstyle="round,pad=0.2", fc="#FFF5F5", ec="#FEB2B2"))
    # 标注 5 次起止点均为 0
    axes[2].scatter([0.0, 1.0], [0.0, 0.0], color="#2F855A", s=55, zorder=6)
    axes[2].axhline(0.0, color="#4A5568", lw=0.8, alpha=0.5)

    for ax, t_str, yl in zip(axes, titles, ylabels):
        ax.set_title(t_str, fontsize=11, fontweight="bold")
        ax.set_xlabel("归一化时间 τ = t / T", fontsize=9.6)
        ax.set_ylabel(yl, fontsize=9.6)
        ax.grid(True, ls=":", alpha=0.55)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)

    axes[0].legend(fontsize=7.6, loc="upper left", frameon=True, facecolor="white", edgecolor="#CBD5E0")
    fig.suptitle("一眼看懂数学证明：为什么不能用 3 次或 4 次，而必须用 5 次多项式？", fontsize=12.6, fontweight="bold", y=1.02)
    fig.tight_layout()
    out = FIG_DIR / "fig_poly_3_4_5.png"
    fig.savefig(out, bbox_inches="tight", dpi=200)
    plt.close(fig)
    return out


def make_fsm_diagram() -> Path:
    """图 5-0：抓取与放置有限状态机（FSM）流程图（含非真值判定与抓空重试回路）。"""
    fig, ax = plt.subplots(figsize=(12.2, 4.2), dpi=200)
    ax.set_xlim(0, 12.2)
    ax.set_ylim(0, 4.3)
    ax.axis("off")

    ax.text(6.1, 3.92, "Pick-and-Place 有限状态机（FSM）：像流水线一样把抓取拆成可控的 10 个状态", ha="center", va="center", fontsize=12.5, fontweight="bold", color="#1A2433")

    row1 = [
        ("PRE_GRASP\n预抓取悬停", "#DBEAFE", "#2B6CB0"),
        ("DESCEND\n垂直下降", "#DBEAFE", "#2B6CB0"),
        ("GRASP\n闭合夹爪", "#FEF3C7", "#B7791F"),
        ("VERIFY\n开度判定?", "#FDE68A", "#C05621"),
        ("LIFT\n垂直抬起", "#D1FAE5", "#2F855A"),
    ]
    row2 = [
        ("TRANSPORT\n搬运至目标上方", "#D1FAE5", "#2F855A"),
        ("PLACE\n下降放置", "#DBEAFE", "#2B6CB0"),
        ("RELEASE\n松开夹爪", "#FEF3C7", "#B7791F"),
        ("RETREAT\n抬起撤回", "#DBEAFE", "#2B6CB0"),
        ("DONE\n任务完成!", "#C6F6D5", "#22543D"),
    ]

    w, h = 1.9, 0.88
    xs = [0.45, 2.75, 5.05, 7.35, 9.65]
    y1, y2 = 2.45, 0.85

    for i, (label, fc, ec) in enumerate(row1):
        draw_box(ax, xs[i], y1, w, h, label, fc=fc, ec=ec, fontsize=9.2, bold=True)
        if i < 4:
            draw_arrow(ax, xs[i] + w + 0.02, y1 + h / 2, xs[i + 1] - 0.02, y1 + h / 2, color="#4A5568", lw=1.7)

    # LIFT -> TRANSPORT 折线
    ax.plot([xs[4] + w / 2, xs[4] + w / 2, xs[0] + w / 2], [y1 - 0.02, 2.08, 2.08], color="#4A5568", lw=1.6)
    draw_arrow(ax, xs[0] + w / 2, 2.08, xs[0] + w / 2, y2 + h + 0.02, color="#4A5568", lw=1.7)

    for i, (label, fc, ec) in enumerate(row2):
        draw_box(ax, xs[i], y2, w, h, label, fc=fc, ec=ec, fontsize=9.2, bold=True)
        if i < 4:
            draw_arrow(ax, xs[i] + w + 0.02, y2 + h / 2, xs[i + 1] - 0.02, y2 + h / 2, color="#4A5568", lw=1.7)

    # VERIFY -> PRE_GRASP 重试虚线弧（正曲率向上拱起，绕开中间状态框）
    ax.annotate("", xy=(xs[0] + w / 2, y1 + h + 0.03), xytext=(xs[3] + w / 2, y1 + h + 0.03),
                arrowprops=dict(arrowstyle="-|>", color="#C05621", lw=1.7, ls="--", connectionstyle="arc3,rad=0.14"))
    ax.text(4.85, 3.74, "若开度不在 [3.0, 4.8] cm（疑似抓空/滑落）→ 自动重试（最多 2 次）", ha="center", va="center",
            fontsize=8.3, color="#9C4221", fontweight="bold",
            bbox=dict(boxstyle="round,pad=0.18", fc="#FFF8EB", ec="#FBD38D", lw=1.0))

    ax.text(6.1, 0.30, "核心原则：VERIFY 阶段绝不偷看仿真器里方块的真值坐标，只靠真实夹爪编码器开度判断是否抓稳！", ha="center", va="center",
            fontsize=9.0, color="#22543D", fontweight="bold",
            bbox=dict(boxstyle="round,pad=0.28", fc="#EDF7F1", ec="#9AE6B4", lw=1.0))

    fig.tight_layout()
    out = FIG_DIR / "fig_fsm_diagram.png"
    fig.savefig(out, bbox_inches="tight", dpi=200)
    plt.close(fig)
    return out


def make_module5_pick_place() -> Path:
    """图 5-1：模块 5 端到端 Pick-and-Place 真实物理仿真遥测曲线。"""
    data_path = ROOT / "results" / "module5_pick_place_check.json"
    with data_path.open("r", encoding="utf-8") as f:
        d = json.load(f)

    t = d["t"]
    fig, axes = plt.subplots(3, 1, figsize=(11.2, 7.6), dpi=200, sharex=True)

    # (1) TCP 与方块 Z 高度
    ax = axes[0]
    ax.plot(t, [z * 100 for z in d["tcp_z"]], color="#2B6CB0", lw=2.2, label="指尖 TCP 高度 Z (cm)")
    ax.plot(t, [z * 100 for z in d["cube_z"]], color="#C05621", lw=2.2, label="目标方块高度 Z (cm)")
    ax.axhline(42.0, color="#718096", ls=":", lw=1.2, label="桌面静置高度 (42.0 cm)")
    ax.set_ylabel("高度 Z (cm)", fontsize=9.8)
    ax.set_title("① 高度变化：方块真实跟随夹爪抬起 17.1 cm 并稳落放置区", fontsize=10.6, fontweight="bold")
    ax.legend(fontsize=8.4, loc="upper left")
    ax.grid(True, ls=":", alpha=0.55)

    # 标注状态切换虚线
    for ts, ph in d["phase_history"]:
        if ph in ("DESCEND", "GRASP", "LIFT", "TRANSPORT", "PLACE", "RELEASE", "RETREAT"):
            for a_i in axes:
                a_i.axvline(ts, color="#A0AEC0", ls="--", lw=0.8, alpha=0.7)
            ax.text(ts + 0.04, 59.5, ph, fontsize=6.7, color="#4A5568", rotation=0, fontweight="bold")

    # (2) 夹爪开度（非真值抓取判定带）
    ax = axes[1]
    ax.axhspan(3.0, 4.8, color="#C6F6D5", alpha=0.65, label="抓稳判定区间 [3.0, 4.8] cm")
    ax.plot(t, d["gripper_width_cm"], color="#2F855A", lw=2.2, label="夹爪实测开度 (cm)")
    ax.set_ylabel("开度 (cm)", fontsize=9.8)
    ax.set_ylim(-0.3, 8.8)
    ax.set_title("② 夹爪开度变化（VERIFY 阶段仅靠此传感器判定是否抓稳）", fontsize=10.6, fontweight="bold")
    ax.legend(fontsize=8.4, loc="upper right")
    ax.grid(True, ls=":", alpha=0.55)

    # (3) 位置跟踪误差与峰值关节速度
    ax = axes[2]
    l1 = ax.plot(t, d["pos_err_mm"], color="#C53030", lw=1.8, label=f"TCP 位置误差 (RMSE={d['pos_rmse_mm']:.2f} mm)")
    ax.set_ylabel("位置误差 (mm)", fontsize=9.8, color="#9B2C2C")
    ax.set_xlabel("仿真时间 (s)", fontsize=10.0)
    ax.grid(True, ls=":", alpha=0.55)

    ax2 = ax.twinx()
    l2 = ax2.plot(t, d["max_dq"], color="#6B46C1", lw=1.6, alpha=0.85, label="峰值关节速度 max|dq| (限幅 1.5 rad/s)")
    ax2.axhline(1.5, color="#6B46C1", ls=":", lw=1.1, alpha=0.7)
    ax2.set_ylabel("关节速度 (rad/s)", fontsize=9.8, color="#553C9A")
    ax2.set_ylim(0, 1.85)
    lines = l1 + l2
    labels = [l.get_label() for l in lines]
    ax.legend(lines, labels, fontsize=8.3, loc="upper right")
    ax.set_title("③ 闭环跟踪误差与 OSQP 速度限幅表现（全程 0 求解失败）", fontsize=10.6, fontweight="bold")

    for a_i in axes:
        a_i.spines["top"].set_visible(False)
    ax2.spines["top"].set_visible(False)

    fig.suptitle(f"模块 5 实测：端到端 Pick-and-Place 闭环（最终放置 XY 误差 = {d['place_xy_err_mm']:.2f} mm，总耗时 {d['total_time_s']:.2f} s）",
                 fontsize=12.0, fontweight="bold", y=1.01)
    fig.tight_layout()
    out = FIG_DIR / "fig_module5_pick_place.png"
    fig.savefig(out, bbox_inches="tight", dpi=200)
    plt.close(fig)
    return out


def make_eye_in_hand_chain() -> Path:
    """图 6-0：腕部 Eye-in-Hand RGB-D 坐标变换链示意图。"""
    fig, ax = plt.subplots(figsize=(12.2, 3.6), dpi=200)
    ax.set_xlim(0, 12.2)
    ax.set_ylim(0, 3.7)
    ax.axis("off")

    ax.text(6.1, 3.32, "腕部 Eye-in-Hand 坐标变换链：把照片里的像素变成机械臂能抓的 3D 坐标", ha="center", va="center",
            fontsize=12.4, fontweight="bold", color="#1A2433")

    steps = [
        ("① RGB-D 图像\n分割出蓝色方块\n像素质心 (u, v) + 深度 d", "#DBEAFE", "#2B6CB0"),
        ("② 针孔反投影\n相机内参 inv(K)\n得相机系 P_cam", "#E0E7FF", "#4338CA"),
        ("③ 手眼外参\nT_hand^cam\n转到手腕系 P_hand", "#FEF3C7", "#B7791F"),
        ("④ Pinocchio 正运动学\nT_base^hand(q)\n转到基座系 P_base", "#D1FAE5", "#2F855A"),
    ]
    w, h = 2.45, 1.32
    xs = [0.45, 3.4, 6.35, 9.3]
    y = 1.35
    for i, (txt, fc, ec) in enumerate(steps):
        draw_box(ax, xs[i], y, w, h, txt, fc=fc, ec=ec, fontsize=9.2, bold=True)
        if i < 3:
            draw_arrow(ax, xs[i] + w + 0.03, y + h / 2, xs[i + 1] - 0.03, y + h / 2, color="#4A5568", lw=1.9)

    ax.text(6.1, 0.58,
            "完整公式：  P_base  =  T_base^hand(q)  ·  T_hand^cam  ·  P_cam\n"
            "注意：仿真中我们模拟“已完成手眼标定”，在 T_hand^cam 上额外叠加了 [1.5, -1.0, 0.5] mm 残差和 2 mm 深度噪声做真实压测。",
            ha="center", va="center", fontsize=8.8, color="#1A365D", linespacing=1.55,
            bbox=dict(boxstyle="round,pad=0.35", fc="#EBF8FF", ec="#90CDF4", lw=1.0))

    fig.tight_layout()
    out = FIG_DIR / "fig_eye_in_hand_chain.png"
    fig.savefig(out, bbox_inches="tight", dpi=200)
    plt.close(fig)
    return out


def make_module6_perception() -> Path:
    """图 6-1：腕部 RGB 检测结果 + 真实深度图 + 20 组随机定位误差散点图。"""
    raw = np.load(ROOT / "results" / "module6_wrist_rgbd_raw.npz")
    with (ROOT / "results" / "module6_perception_check.json").open("r", encoding="utf-8") as f:
        m = json.load(f)

    rgb = raw["rgb"]
    depth = raw["depth"]
    x1, y1, x2, y2 = raw["bbox"]
    u, v = raw["uv"]

    fig, axes = plt.subplots(1, 3, figsize=(12.6, 4.0), dpi=200)

    # (1) RGB 原图 + 双目标检测框与质心（蓝色方块 + 绿色放置区）
    ax = axes[0]
    ax.imshow(rgb)
    rect = plt.Rectangle((x1, y1), x2 - x1, y2 - y1, fill=False, edgecolor="#E53E3E", lw=2.2)
    ax.add_patch(rect)
    ax.scatter([u], [v], s=55, color="#F6E05E", edgecolor="#1A202C", zorder=5, label=f"方块 ({u:.0f}, {v:.0f})")
    if "place_bbox" in raw:
        px1, py1, px2, py2 = raw["place_bbox"]
        pu, pv = raw["place_uv"]
        prect = plt.Rectangle((px1, py1), px2 - px1, py2 - py1, fill=False, edgecolor="#22543D", lw=2.2, ls="--")
        ax.add_patch(prect)
        ax.scatter([pu], [pv], s=55, color="#68D391", edgecolor="#1A202C", zorder=5, label=f"放置区 ({pu:.0f}, {pv:.0f})")
    ax.set_title("① 腕部 RGB 图 + 双目标检测框", fontsize=10.6, fontweight="bold")
    ax.axis("off")
    ax.legend(fontsize=7.8, loc="lower left")

    # (2) 深度图（突出桌面 vs 凸起方块）
    ax = axes[1]
    im = ax.imshow(depth, cmap="viridis_r", vmin=0.30, vmax=0.45)
    cbar = fig.colorbar(im, ax=ax, fraction=0.046, pad=0.03)
    cbar.set_label("深度 (m)", fontsize=8.8)
    ax.set_title("② 腕部真实深度图（桌面背景剔除）", fontsize=10.6, fontweight="bold")
    ax.axis("off")

    # (3) 20 组随机定位真值 vs 估计散点图
    ax = axes[2]
    true_xy = np.array(m["true_xy"]) * 100.0  # cm
    est_xy = np.array(m["est_xy"]) * 100.0
    ax.scatter(true_xy[:, 0], true_xy[:, 1], s=48, color="#2B6CB0", marker="o", label="真值 XY (仅评估)")
    ax.scatter(est_xy[:, 0], est_xy[:, 1], s=48, color="#E53E3E", marker="x", lw=1.8, label="视觉估计 XY")
    for p_t, p_e in zip(true_xy, est_xy):
        ax.plot([p_t[0], p_e[0]], [p_t[1], p_e[1]], color="#718096", lw=0.9, alpha=0.6)
    ax.set_xlabel("X 坐标 (cm)", fontsize=9.8)
    ax.set_ylabel("Y 坐标 (cm)", fontsize=9.8)
    ax.set_title(f"③ 20 组随机定位误差 (XY RMSE={m['xy_rmse_mm']:.2f} mm)", fontsize=10.4, fontweight="bold")
    ax.grid(True, ls=":", alpha=0.55)
    ax.legend(fontsize=8.2, loc="best")
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)

    fig.suptitle(f"模块 6 实测：腕部 Eye-in-Hand 检出率 {m['found_count']}/{m['n_trials']} (100%) | 盲抓最终放置误差 {m['blind_pick']['place_xy_err_mm']:.2f} mm",
                 fontsize=11.8, fontweight="bold", y=1.02)
    fig.tight_layout()
    out = FIG_DIR / "fig_module6_perception.png"
    fig.savefig(out, bbox_inches="tight", dpi=200)
    plt.close(fig)
    return out


def make_active_vision_4steps() -> Path:
    """图 6-2：未知环境 4 步主动视觉策略 — 贴边截断(24.0 mm) vs 主动居中重拍+5帧中值(2.6 mm) 实测对比。"""
    raw = np.load(ROOT / "results" / "module6_wrist_rgbd_raw.npz")
    with (ROOT / "results" / "module6_perception_check.json").open("r", encoding="utf-8") as f:
        m = json.load(f)
    bp = m["blind_pick"]

    fig = plt.figure(figsize=(12.2, 4.35), dpi=200)
    gs = fig.add_gridspec(1, 3, width_ratios=[1.1, 1.1, 1.0])

    # 左图：Step 1 粗扫时（绿色放置区被上边缘切掉一半！）
    ax1 = fig.add_subplot(gs[0, 0])
    ax1.imshow(raw["rgb"])
    if "place_bbox" in raw:
        px1, py1, px2, py2 = raw["place_bbox"]
        pu, pv = raw["place_uv"]
        ax1.add_patch(plt.Rectangle((px1, py1), px2 - px1, py2 - py1, fill=False, edgecolor="#E53E3E", lw=2.4, ls="--"))
        ax1.scatter([pu], [pv], s=55, color="#FC8181", edgecolor="#1A202C", zorder=5)
    ax1.set_title(f"Step 1 粗扫：放置区贴边截断！\n误差 = {bp['place_coarse_err_mm']:.2f} mm", fontsize=10.2, fontweight="bold", color="#9B2C2C")
    ax1.axis("off")

    # 中图：Step 2 + 3 主动居中重拍 + 5 帧中值（绿色放置区完整居中！）
    ax2 = fig.add_subplot(gs[0, 1])
    if "place_re_rgb" in raw:
        ax2.imshow(raw["place_re_rgb"])
        rx1, ry1, rx2, ry2 = raw["place_re_bbox"]
        ru, rv = raw["place_re_uv"]
        ax2.add_patch(plt.Rectangle((rx1, ry1), rx2 - rx1, ry2 - ry1, fill=False, edgecolor="#2F855A", lw=2.5))
        ax2.scatter([ru], [rv], s=60, color="#68D391", edgecolor="#1A202C", zorder=5)
    ax2.set_title(f"Step 2+3 主动居中重拍+5帧中值\n误差 = {bp['place_vision_err_3d_mm']:.2f} mm（缩小 9 倍！）", fontsize=10.2, fontweight="bold", color="#22543D")
    ax2.axis("off")

    # 右图：误差对比柱状图
    ax3 = fig.add_subplot(gs[0, 2])
    labels = ["放置区视觉\n(粗扫切边)", "放置区视觉\n(重拍+5帧)", "最终物理放置\nXY 误差"]
    vals = [bp["place_coarse_err_mm"], bp["place_vision_err_3d_mm"], bp["place_xy_err_mm"]]
    colors = ["#C53030", "#2F855A", "#2B6CB0"]
    bars = ax3.bar(labels, vals, color=colors, width=0.55)
    for b, v in zip(bars, vals):
        ax3.text(b.get_x() + b.get_width() / 2, v + 0.7, f"{v:.2f} mm", ha="center", va="bottom", fontsize=9.0, fontweight="bold")
    ax3.set_ylabel("误差 (mm)", fontsize=9.8)
    ax3.set_ylim(0, max(vals) + 6)
    ax3.set_title("主动视觉前后误差定量对比", fontsize=10.4, fontweight="bold")
    ax3.grid(axis="y", ls=":", alpha=0.55)
    ax3.spines["top"].set_visible(False)
    ax3.spines["right"].set_visible(False)

    fig.suptitle("未知环境 4 步主动视觉实测：自动发现视野截断 → 飞过去居中重拍 → 5 帧中值滤波", fontsize=12.0, fontweight="bold", y=1.02)
    fig.tight_layout()
    out = FIG_DIR / "fig_active_vision_4steps.png"
    fig.savefig(out, bbox_inches="tight", dpi=200)
    plt.close(fig)
    return out


def make_pinhole_camera() -> Path:
    """图 6-0a：零基础一图看懂针孔相机成像与反投影（像素 u,v + 深度 d -> 3D 坐标）。"""
    fig, ax = plt.subplots(figsize=(11.4, 4.1), dpi=200)
    ax.set_xlim(-0.5, 11.5)
    ax.set_ylim(-0.6, 3.8)
    ax.axis("off")

    ax.text(5.5, 3.48, "零基础一图看懂：相机怎么把照片里的点 (u, v) 变回 3D 坐标 (X, Y, Z)？",
            ha="center", va="center", fontsize=12.4, fontweight="bold", color="#1A2433")

    # 左侧：小孔/光心
    o = np.array([1.2, 1.7])
    ax.scatter([o[0]], [o[1]], s=90, color="#C53030", zorder=5)
    ax.text(o[0], o[1] - 0.35, "相机光心 O\n(0, 0, 0)", ha="center", fontsize=8.8, color="#9B2C2C", fontweight="bold")

    # 光轴（Z 轴）
    ax.annotate("", xy=(9.6, 1.7), xytext=o, arrowprops=dict(arrowstyle="-|>", color="#4A5568", lw=1.6, ls="--"))
    ax.text(9.75, 1.7, "Z 轴 (深度 d)", va="center", fontsize=9.0, color="#2D3748", fontweight="bold")

    # 成像平面（焦距 fx, fy）
    img_x = 3.6
    ax.plot([img_x, img_x], [0.7, 2.7], color="#2B6CB0", lw=3.0)
    ax.text(img_x, 0.38, "成像平面（照片）\n中心 (cx, cy)", ha="center", fontsize=8.6, color="#2B6CB0", fontweight="bold")
    # 标注焦距 f
    ax.annotate("", xy=(img_x, 1.25), xytext=(o[0], 1.25), arrowprops=dict(arrowstyle="<->", color="#2B6CB0", lw=1.5))
    ax.text((o[0] + img_x) / 2, 1.05, "焦距 f (fx, fy)", ha="center", fontsize=8.4, color="#2B6CB0", fontweight="bold")

    # 真实方块上的点 P = (X, Y, Z)
    p3d = np.array([8.4, 2.85])
    # 对应像素点 (u, v) = 光线与成像平面交点
    t_hit = (img_x - o[0]) / (p3d[0] - o[0])
    p_uv = o + t_hit * (p3d - o)

    # 射线
    ax.plot([o[0], p3d[0]], [o[1], p3d[1]], color="#2F855A", lw=2.2)
    ax.plot([p3d[0], p3d[0]], [1.7, p3d[1]], color="#C05621", lw=1.8, ls=":")
    ax.plot([img_x, img_x], [1.7, p_uv[1]], color="#C05621", lw=1.8, ls=":")

    ax.scatter([p_uv[0]], [p_uv[1]], s=65, color="#F6E05E", edgecolor="#1A202C", zorder=6)
    ax.text(p_uv[0] - 0.72, p_uv[1] + 0.16, "像素点 (u, v)", ha="center", fontsize=8.6, color="#975A16", fontweight="bold")

    ax.scatter([p3d[0]], [p3d[1]], s=95, color="#3182CE", edgecolor="#1A365D", zorder=6)
    ax.text(p3d[0] + 0.18, p3d[1] + 0.12, "真实方块上的点\nP = (X, Y, Z)", ha="left", fontsize=8.8, color="#1A365D", fontweight="bold")

    # 相似三角形公式卡片
    ax.text(5.5, -0.05,
            "初中相似三角形直接得出反投影公式（已知深度 d = Z）：    "
            "X = (u - cx) × d / fx    |    Y = (v - cy) × d / fy    |    Z = d\n"
            "大白话：单靠彩色照片（没有 d）分不清“近处的小方块”和“远处的大方块”，深度图就是用来补上 d 的！",
            ha="center", va="center", fontsize=8.7, color="#1A365D", linespacing=1.55,
            bbox=dict(boxstyle="round,pad=0.35", fc="#EBF8FF", ec="#90CDF4", lw=1.2))

    fig.tight_layout()
    out = FIG_DIR / "fig_pinhole_camera.png"
    fig.savefig(out, bbox_inches="tight", dpi=200)
    plt.close(fig)
    return out


def make_impedance_spring() -> Path:
    """图 7-0：笛卡尔阻抗控制直观示意图（虚拟弹簧+阻尼器）。"""
    fig, ax = plt.subplots(figsize=(10.6, 3.7), dpi=200)
    ax.set_xlim(0, 10.6)
    ax.set_ylim(0, 3.7)
    ax.axis("off")

    ax.text(5.3, 3.35, "一图看懂笛卡尔阻抗控制：把机械臂指尖变成一根“软硬可调的虚拟弹簧+阻尼器”",
            ha="center", va="center", fontsize=12.0, fontweight="bold", color="#1A2433")

    # 目标点（墙/锚点）
    ax.plot([1.4, 1.4], [1.1, 2.5], color="#2B6CB0", lw=4.5)
    ax.text(1.4, 0.78, "期望位置 p_des\n（目标锚点）", ha="center", fontsize=9.0, color="#2B6CB0", fontweight="bold")

    # 虚拟弹簧锯齿线
    sx = np.linspace(1.4, 5.2, 17)
    sy = 2.05 + 0.22 * np.array([0, 0, 1, -1, 1, -1, 1, -1, 1, -1, 1, -1, 1, -1, 0, 0, 0])
    ax.plot(sx, sy, color="#2F855A", lw=2.6)
    ax.text(3.3, 2.52, "虚拟弹簧 K_p · (p_des - p)\n（软硬随你调！）", ha="center", fontsize=9.0, color="#22543D", fontweight="bold")

    # 虚拟阻尼器示意图
    ax.plot([1.4, 2.8], [1.45, 1.45], color="#C05621", lw=2.4)
    ax.plot([2.8, 3.7], [1.62, 1.62], color="#C05621", lw=2.4)
    ax.plot([2.8, 3.7], [1.28, 1.28], color="#C05621", lw=2.4)
    ax.plot([2.8, 2.8], [1.28, 1.62], color="#C05621", lw=2.4)
    ax.plot([3.3, 3.3], [1.34, 1.56], color="#C05621", lw=3.2)
    ax.plot([3.3, 5.2], [1.45, 1.45], color="#C05621", lw=2.4)
    ax.text(3.3, 0.98, "虚拟阻尼 -K_d · v\n（吸震、防来回晃）", ha="center", fontsize=8.8, color="#9C4221", fontweight="bold")

    # 当前指尖 TCP 方块
    draw_box(ax, 5.2, 1.25, 2.0, 1.05, "当前指尖 TCP\n受外力可让位！", fc="#DBEAFE", ec="#2B6CB0", fontsize=9.5, bold=True)
    # 外部推力箭头
    ax.annotate("", xy=(7.35, 1.77), xytext=(8.9, 1.77), arrowprops=dict(arrowstyle="-|>", color="#C53030", lw=3.0))
    ax.text(8.95, 1.77, "外力 F_ext\n(人手推/撞桌面)", va="center", ha="left", fontsize=9.0, color="#9B2C2C", fontweight="bold")

    ax.text(5.3, 0.34,
            "控制公式：  τ  =  J^T (K_p·e_x - K_d·J·dq)  +  N(q)(K_n,p(q_0-q) - K_n,d·dq)  +  h(q, dq)\n"
            "• 刚度 K_p 调大 = 像钢铁一样准   |   • 刚度 K_p 调小 = 像人手一样柔顺泄力   |   • h(q, dq) = 自动抵消机械臂自重",
            ha="center", va="center", fontsize=8.5, color="#1A365D", linespacing=1.5,
            bbox=dict(boxstyle="round,pad=0.30", fc="#EDF7F1", ec="#9AE6B4", lw=1.1))

    fig.tight_layout()
    out = FIG_DIR / "fig_impedance_spring.png"
    fig.savefig(out, bbox_inches="tight", dpi=200)
    plt.close(fig)
    return out


def make_module7_impedance() -> Path:
    """图 7-1：模块 7 实测对比 — 外部推力抗扰 + 意外接触桌面缓冲（峰值力暴降 93.8%）。"""
    with (ROOT / "results" / "module7_impedance_check.json").open("r", encoding="utf-8") as f:
        d = json.load(f)

    ea = d["exp_a_push"]
    eb = d["exp_b_contact"]
    red_pct = (eb["position"]["peak_fz_n"] - eb["torque"]["peak_fz_n"]) / eb["position"]["peak_fz_n"] * 100.0

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.6, 4.35), dpi=200)

    # 左图：外部 +12 N 推力扰动让位曲线
    ax1.axvspan(0.5, 1.1, color="#FED7D7", alpha=0.55, label="施加 +12 N 侧向推力")
    ax1.plot(ea["position"]["t"], ea["position"]["y_disp_cm"], "--", color="#C53030", lw=2.0,
             label=f"位置伺服 (最大让位 {ea['position']['max_yield_cm']:.2f} cm)")
    ax1.plot(ea["torque"]["t"], ea["torque"]["y_disp_cm"], color="#2F855A", lw=2.4,
             label=f"笛卡尔阻抗 (让位 {ea['torque']['max_yield_cm']:.2f} cm，回弹残差 {ea['torque']['final_err_mm']:.2f} mm)")
    ax1.set_xlabel("时间 (s)", fontsize=10)
    ax1.set_ylabel("末端侧向位移 ΔY (cm)", fontsize=10)
    ax1.set_title("实验 A：+12 N 侧向推力下的柔顺让位与回弹", fontsize=10.8, fontweight="bold")
    ax1.grid(True, ls=":", alpha=0.55)
    ax1.legend(fontsize=8.2, loc="upper right")
    ax1.spines["top"].set_visible(False)
    ax1.spines["right"].set_visible(False)

    # 右图：意外压桌面 25 mm 接触力对比
    ax2.plot(eb["position"]["t"], eb["position"]["fz_n"], "--", color="#C53030", lw=2.0,
             label=f"位置伺服 (峰值 {eb['position']['peak_fz_n']:.1f} N)")
    ax2.plot(eb["torque"]["t"], eb["torque"]["fz_n"], color="#2F855A", lw=2.4,
             label=f"笛卡尔阻抗 (峰值 {eb['torque']['peak_fz_n']:.1f} N)")
    ax2.set_xlabel("时间 (s)", fontsize=10)
    ax2.set_ylabel("桌面竖直接触力 |Fz| (N)", fontsize=10)
    ax2.set_title(f"实验 B：高度偏低 25 mm 意外接触桌面（峰值力降 {red_pct:.1f}%）", fontsize=10.8, fontweight="bold")
    ax2.grid(True, ls=":", alpha=0.55)
    ax2.legend(fontsize=8.6, loc="upper left")
    ax2.spines["top"].set_visible(False)
    ax2.spines["right"].set_visible(False)

    fig.suptitle("模块 7 实测：刚性位置伺服 vs 力矩模式笛卡尔阻抗控制（Pinocchio 独立动力学）", fontsize=12.0, fontweight="bold", y=1.02)
    fig.tight_layout()
    out = FIG_DIR / "fig_module7_impedance.png"
    fig.savefig(out, bbox_inches="tight", dpi=200)
    plt.close(fig)
    return out


def make_module10_slip() -> Path:
    """图 8-1：模块 10 触觉摩擦锥滑移检测 + 自适应夹持力实测对比。"""
    with (ROOT / "results" / "module10_slip_check.json").open("r", encoding="utf-8") as f:
        d = json.load(f)
    fx = d["fixed"]
    ad = d["adaptive"]

    fig, axes = plt.subplots(1, 3, figsize=(12.6, 4.05), dpi=200)

    # (1) 滑移量对比
    ax = axes[0]
    ax.plot(fx["t"], fx["slip_mm"], "--", color="#C53030", lw=2.2, label=f"固定轻捏 (掉落 {fx['max_slip_mm']:.1f} mm)")
    ax.plot(ad["t"], ad["slip_mm"], color="#2F855A", lw=2.4, label=f"触觉自适应 (仅滑 {ad['max_slip_mm']:.1f} mm)")
    ax.set_title("① 物体相对手掌下滑量", fontsize=10.8, fontweight="bold")
    ax.set_xlabel("抬起时间 (s)", fontsize=9.8)
    ax.set_ylabel("下滑量 (mm)", fontsize=9.8)
    ax.grid(True, ls=":", alpha=0.55)
    ax.legend(fontsize=8.3, loc="upper left")

    # (2) 摩擦锥比值 η = Ft / Fn
    ax = axes[1]
    ax.plot(fx["t"], fx["eta"], "--", color="#C53030", lw=1.8, alpha=0.8, label="固定轻捏 η")
    ax.plot(ad["t"], ad["eta"], color="#2B6CB0", lw=2.2, label="触觉自适应 η")
    ax.axhline(0.35, color="#C05621", ls=":", lw=1.8, label="预滑移预警线 η_warn=0.35")
    ax.set_title("② 库仑摩擦锥比值 η = Ft / Fn", fontsize=10.8, fontweight="bold")
    ax.set_xlabel("抬起时间 (s)", fontsize=9.8)
    ax.set_ylabel("切向 / 法向力比值 η", fontsize=9.8)
    ax.set_ylim(0, 1.2)
    ax.grid(True, ls=":", alpha=0.55)
    ax.legend(fontsize=8.1, loc="upper right")

    # (3) 法向夹紧力 Fn
    ax = axes[2]
    ax.plot(fx["t"], fx["fn_n"], "--", color="#C53030", lw=2.0, label=f"固定轻捏 (峰值 {fx['peak_fn_n']:.1f} N)")
    ax.plot(ad["t"], ad["fn_n"], color="#2F855A", lw=2.4, label=f"触觉自适应 (加力至 {ad['peak_fn_n']:.1f} N)")
    ax.set_title("③ 指尖法向夹紧力 Fn 响应", fontsize=10.8, fontweight="bold")
    ax.set_xlabel("抬起时间 (s)", fontsize=9.8)
    ax.set_ylabel("法向夹紧力 Fn (N)", fontsize=9.8)
    ax.grid(True, ls=":", alpha=0.55)
    ax.legend(fontsize=8.3, loc="center right")

    for a in axes:
        a.spines["top"].set_visible(False)
        a.spines["right"].set_visible(False)

    fig.suptitle(f"模块 10 实测：触觉摩擦锥滑移检测 + 自适应加力（固定夹持掉落 vs 自适应抬起 {ad['lifted_cm']:.1f} cm）",
                 fontsize=11.8, fontweight="bold", y=1.02)
    fig.tight_layout()
    out = FIG_DIR / "fig_module10_slip.png"
    fig.savefig(out, bbox_inches="tight", dpi=200)
    plt.close(fig)
    return out


def make_gif_storyboard(gif_name: str, out_name: str, title: str, step_labels: list[str], frame_fracs: list[float]) -> Path:
    """从真实演示 GIF 中抽取 4 个关键帧拼成高清分镜条（Word 静态阅览不丢动态故事，并配 GIF 超链接）。"""
    from PIL import Image

    gif_path = ROOT / "results" / gif_name
    im = Image.open(gif_path)
    frames = []
    try:
        while True:
            frames.append(np.array(im.convert("RGB")))
            im.seek(im.tell() + 1)
    except EOFError:
        pass

    n = len(frames)
    idxs = [min(int(round(frac * (n - 1))), n - 1) for frac in frame_fracs]

    fig, axes = plt.subplots(1, len(idxs), figsize=(13.0, 3.15), dpi=180)
    for ax, idx, lbl in zip(axes, idxs, step_labels):
        ax.imshow(frames[idx])
        ax.set_title(lbl, fontsize=9.6, fontweight="bold", pad=5)
        ax.axis("off")

    fig.suptitle(title, fontsize=11.4, fontweight="bold", y=1.02)
    fig.tight_layout()
    out = FIG_DIR / out_name
    fig.savefig(out, bbox_inches="tight", dpi=180)
    plt.close(fig)
    return out


def main() -> None:
    setup_chinese_font()
    p1 = make_arch_compare()
    p2 = make_jacobian_frames()
    p3 = make_module2_timing()
    p4 = make_module3_dls_vs_pinv()
    p5 = make_module3_qp_limit()
    p6 = make_module4_traj_compare()
    p7 = make_rotation_4ways()
    p8 = make_nullspace_elbow()
    p9 = make_poly_3_4_5()
    p10 = make_fsm_diagram()
    p11 = make_module5_pick_place()
    p12 = make_eye_in_hand_chain()
    p13 = make_module6_perception()
    p14 = make_active_vision_4steps()
    p15 = make_pinhole_camera()
    p16 = make_impedance_spring()
    p17 = make_module7_impedance()
    p18 = make_module10_slip()
    p19 = make_gif_storyboard(
        "pick_place_demo.gif", "fig_gif_pick_place.png",
        "演示 GIF 关键帧：results/pick_place_demo.gif（标准抓取放置全流程）",
        ["① 预抓取悬停", "② 下降闭合夹紧", "③ 抬起搬运", "④ 放下撤回 DONE"],
        [0.12, 0.36, 0.62, 0.96],
    )
    p20 = make_gif_storyboard(
        "pick_place_blind_demo.gif", "fig_gif_blind.png",
        "演示 GIF 关键帧：results/pick_place_blind_demo.gif（4 步主动视觉盲抓）",
        ["① 从 home 起飞粗扫", "② 贴边触发居中重拍", "③ 盲抓抬起", "④ 精准放入放置区"],
        [0.12, 0.36, 0.64, 0.96],
    )
    p21 = make_gif_storyboard(
        "full_pipeline_admittance_demo.gif", "fig_gif_full_admittance.png",
        "演示 GIF 关键帧：results/full_pipeline_admittance_demo.gif（视觉定位 → +25°误差导纳拧正 → 放置）",
        ["① 双点腕部视觉扫描", "② 下降时方块转偏+25°", "③ 旋转导纳拧正 25.7°", "④ 放入目标区 DONE"],
        [0.16, 0.44, 0.63, 0.96],
    )
    p22 = make_gif_storyboard(
        "pick_place_retry_demo.gif", "fig_gif_retry.png",
        "演示 GIF 关键帧：results/pick_place_retry_demo.gif（抓空检测 → 重扫 → 第 2 次成功）",
        ["① 方块被碰偏 8 cm", "② 抓空 (开度 0.00 cm)", "③ 抬起腕部重扫", "④ 第 2 次抓稳放置"],
        [0.18, 0.32, 0.50, 0.96],
    )
    print("Generated figures:")
    for p in (p1, p2, p3, p4, p5, p6, p7, p8, p9, p10, p11, p12, p13, p14, p15, p16, p17, p18, p19, p20, p21, p22):
        print(" -", p)


if __name__ == "__main__":
    main()
