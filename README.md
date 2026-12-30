# Franka Panda 7-DoF 机械臂抓取放置闭环控制系统

基于 **MuJoCo + Pinocchio + OSQP** 的 7 自由度机械臂操作与控制算法项目。架构严格遵循 **Sim2Real 解耦原则**：上层感知、规划、逆解、QP、阻抗与导纳控制**完全不依赖 MuJoCo 内部 API**，仿真器仅充当物理世界与传感器驱动。

> 适用于机器人运动控制 / 机械臂操作算法实习与学习复现，所有实验指标均来自真实仿真运行输出（保存在 `results/*.json`）。

---

## 一、效果演示（GIF）

### 1. 终极全链路：腕部视觉定位 → 角度误差 (+25°) 旋转导纳拧正 → 搬运放置
从 `home` 出发，双观察点腕部 RGB-D 扫描定位方块（误差 `1.66 mm`）与放置区（误差 `0.78 mm`）；下降前方块突然转偏 `+25°` 模拟相机角度误差，闭合时开启绕 Z 轴旋转导纳外环，仅靠接触力矩将手腕拧至 **`+25.7°`**（开度 `4.03 cm`），最后抬起放入绿色目标区。

![终极全链路旋转导纳抓取演示](results/full_pipeline_admittance_demo.gif)

### 2. 腕部 Eye-in-Hand 4 步主动视觉盲抓（零上帝视角）
自动检测放置区视野边缘截断（误差 `23.98 mm`）→ 主动飞往目标正上方居中重拍 + 5 帧中值滤波（误差降至 **`2.61 mm`**）→ 盲抓并精准放入放置区（最终 XY 误差 **`5.75 mm`**）。

![主动视觉盲抓演示](results/pick_place_blind_demo.gif)

### 3. 扰动测试：抓空检测 → 腕部重扫描 → 第 2 次抓取成功
下降途中方块被意外碰偏 `8 cm`，状态机仅凭夹爪编码器开度（`0.00 cm`）判定抓空，自动抬起用腕部相机重定位（误差 **`0.69 mm`**），第 2 次稳稳抓起放置（误差 **`2.84 mm`**）。

![抓空重试演示](results/pick_place_retry_demo.gif)

---

## 二、核心实测指标汇总

| 模块 | 实验与对比 | 核心实测指标 | 结果图表 |
| :--- | :--- | :--- | :--- |
| **Pinocchio 独立建模** | 21 组随机构型对齐 MuJoCo | TCP 位置误差 `3.42e-15 m`，雅可比误差 `8.44e-15`，全动力学 P99 **`108.2 us`**（远低于 1 kHz 周期） | [fig_module2_timing.png](docs/figures/fig_module2_timing.png) |
| **DLS 逆解 & 零空间** | 伸直奇异点（`σ_min=0.0166`）对比 | 普通伪逆 `150 步`未收敛（单步跳变 `7.17 rad`）；自适应 DLS **`12 步`**收敛（误差 `0.077 mm`）；零空间使构型距 `home` 降低 **`39.6%`** | [fig_module3_dls_vs_pinv.png](docs/figures/fig_module3_dls_vs_pinv.png) |
| **OSQP 约束 QP 控制** | 直线跟踪 + 贴关节限位压测 | 201 步 `0` 失败，位置 RMSE **`0.175 mm`**，求解 P99 `872.5 us`；`joint4` 贴软限位时精准压在 `+0.04 rad/s` | [fig_module3_qp_limit.png](docs/figures/fig_module3_qp_limit.png) |
| **五次多项式 + SLERP** | 平移 + 60° 旋转 vs 匀速直线 | 峰值关节加速度冲击从 `33.08` 降至 **`0.88 rad/s²`（-97.3%）**，位置 RMSE **`0.225 mm`** | [fig_module4_traj_compare.png](docs/figures/fig_module4_traj_compare.png) |
| **Eye-in-Hand 主动视觉** | 20 组随机位置 + 2 mm 噪声 + 标定残差 | 检出率 **`20/20 (100%)`**，XY RMSE **`3.12 mm`**；主动居中重拍将放置区误差从 `23.98 mm` 降至 **`2.61 mm`** | [fig_active_vision_4steps.png](docs/figures/fig_active_vision_4steps.png) |
| **力矩模式笛卡尔阻抗** | `+12 N` 推力 & `25 mm` 意外压桌面 | 推力柔顺让位 **`9.73 cm`**（回弹残差 `0.24 mm`）；意外压桌面峰值力 `225.6 N → 14.0 N`（**-93.8%**） | [fig_module7_impedance.png](docs/figures/fig_module7_impedance.png) |
| **触觉滑移自适应夹持** | 易滑重物抬起对比（摩擦锥 `η=Ft/Fn`） | 固定轻捏掉落 `163.5 mm`；触觉自适应仅滑 **`3.7 mm`（-97.7%）**并稳稳抬起 `15.6 cm` | [fig_module10_slip.png](docs/figures/fig_module10_slip.png) |

---

## 三、核心实验对比图一览

<p align="center">
  <img src="docs/figures/fig_arch_compare.png" width="90%" alt="Sim2Real 解耦架构对比"/>
</p>

<p align="center">
  <img src="docs/figures/fig_module7_impedance.png" width="90%" alt="力矩模式笛卡尔阻抗控制对比"/>
</p>

<p align="center">
  <img src="docs/figures/fig_active_vision_4steps.png" width="90%" alt="4步主动视觉对比"/>
</p>

<p align="center">
  <img src="docs/figures/fig_module10_slip.png" width="90%" alt="触觉滑移检测对比"/>
</p>

---

## 四、仓库结构

```text
franka_panda_pick_place/
├── assets/                               # 场景 XML 与 Franka Panda 模型（复用 mujoco_menagerie）
├── configs/scene.yaml                    # 统一配置文件
├── docs/
│   ├── figures/                          # 高清原理图与实验对比图
│   └── Franka_Panda_学习与技术手册.docx   # 图文学习与面试备考手册（含数学证明与 GIF 分镜）
├── results/                              # 真实运行指标 JSON 与演示 GIF
├── src/                                  # 核心功能模块（除 sim/ 外全部不依赖 MuJoCo）
│   ├── sim/panda_interface.py            # 仿真硬件抽象层（position / torque 双模式 + wrist_cam）
│   ├── model/panda_model.py              # Pinocchio 独立运动学与动力学计算层
│   ├── perception/wrist_rgbd_detector.py # 腕部 RGB-D 定位、贴边检测与最小外接矩形测角
│   ├── planning/trajectory.py            # 五次多项式 + 四元数 SLERP 笛卡尔平滑轨迹
│   ├── control/
│   │   ├── ik.py                         # 自适应 DLS 迭代 IK + 7-DoF 零空间
│   │   ├── qp_controller.py              # OSQP 任务空间 QP 约束速度控制
│   │   ├── impedance.py                  # 力矩模式笛卡尔阻抗控制
│   │   └── admittance.py                 # 位置模式外环导纳控制
│   └── task/pick_place_fsm.py            # 抓取放置有限状态机（FSM）
├── scripts/                              # 主线验证脚本与最终演示入口
│   ├── 01_check_sim_interface.py
│   ├── 02_check_pinocchio_model.py
│   ├── 03_check_ik_and_qp.py
│   ├── 04_check_trajectory.py
│   ├── 05_run_pick_place.py
│   ├── 06_check_wrist_perception_and_pick.py
│   ├── 07_check_impedance_and_centering.py
│   ├── 08_run_full_pipeline.py
│   ├── generate_handbook_figures.py
│   └── build_handbook_docx.py
└── tests/                                # 干扰与边界异常测试
    ├── test_grasp_retry.py               # 抓空检测 → 重扫 → 二次抓取成功
    └── test_slip_detection.py            # 摩擦锥预滑移检测 → 自适应夹持力防滑
```

---

## 五、环境安装与复现运行

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

> **模型说明**：本地 `assets/franka_emika_panda` 软链接指向 `mujoco_menagerie/franka_emika_panda`。克隆本仓库后，请从 [google-deepmind/mujoco_menagerie](https://github.com/google-deepmind/mujoco_menagerie) 获取 `franka_emika_panda` 目录并放到 `assets/franka_emika_panda` 下。

### 一键复现各阶段实验

```bash
python scripts/01_check_sim_interface.py --headless   # 仿真接口与基础校验
python scripts/02_check_pinocchio_model.py            # Pinocchio 对齐与实时性压测
python scripts/03_check_ik_and_qp.py                  # DLS 避奇异 / 零空间 / OSQP 约束
python scripts/04_check_trajectory.py                 # 五次多项式 + SLERP vs 匀速对比
python scripts/05_run_pick_place.py                   # 标准 Pick-and-Place 闭环 + GIF
python scripts/06_check_wrist_perception_and_pick.py  # 腕部 4 步主动视觉盲抓 + GIF
python scripts/07_check_impedance_and_centering.py    # 阻抗抗扰 + 接触力缓冲对比
python scripts/08_run_full_pipeline.py                # 终极全链路：视觉 → 导纳拧正 → 放置

# 干扰与异常测试
python tests/test_grasp_retry.py                      # 抓空重扫重试
python tests/test_slip_detection.py                   # 触觉滑移自适应加力
```
