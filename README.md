# 未知环境探索（滚动规划）— C++ / ROS2

大作业《无人自主系统》：2D 定高无人机在 **20 × 10 m 障碍森林**中，仅靠 **4 m 量程 360° 激光**与三态已知地图，自主检测前沿、选择目标、滚动规划局部轨迹并跟踪执行，直到覆盖 95% 可达自由空间或无前沿。

**架构**：真值地图仅在 `Simulator` 类内部（规划器/目标选择/前沿检测均拿不到）→ 射线投射感知 → 三态栅格地图 → 前沿检测与聚类 → 目标选择（`J = L̃ − λ·G̃` + 滞回 + 黑名单）→ A* 全局路径 → **MINCO**（五次多项式 + SDF 避障 + L-BFGS）局部轨迹 → **MPC** 跟踪（只施加第一个控制量）→ 被控模型 `Plant` 积分实际状态 → 回到传感器。两层周期：重规划 `T_replan = 0.5 s`（周期 + 事件触发），MPC `dt_mpc = 0.05 s`。

## 主要结果（E0–E5 全部完成并通过验证）

| 阶段 | 内容 | 验证 |
|---|---|---|
| E0 | 隐藏真值 + 传感器 + 三态地图 | 4/4 PASS（已知自由 ∧ 真值障碍 = 0 等） |
| E1 | 前沿检测、聚类、目标选择 | 4/4 PASS + 4 项附加检查 |
| E2 | 滚动闭环（简单路径跟随） | 3/3 PASS，里程碑存档 `out/milestone_E2/` |
| E3 | 接入作业 2 的 MINCO + MPC，与 E2 对比 | 12/12 成功、0 碰撞；门控 G1–G3 / T1 / T2 全 PASS |
| E4 | 批量实验（32 次运行） | 6/6 检查 PASS，确定性重复运行逐字段 IDENTICAL |
| E5 | 出图与材料审计 | 27/27 PASS，全部矢量图 |

**主实验**（λ=0.5，MINCO+MPC，种子 1–6，阈值 0.95，超时 300 s）：

| 指标 | 均值 ± 标准差（n−1） |
|---|---|
| 覆盖率 | 0.955 ± 0.004 |
| 达到阈值用时 | 61.7 ± 19.9 s |
| 飞行距离 | 44.2 ± 6.7 m |
| 碰撞 | **0**（6/6） |
| 对真值最小间距 | 0.516 ± 0.012 m |

对比与扫描（详见 `out/tables/`）：

- **λ=0（最近前沿基线）**：t_cov 74.8 ± 7.4 s、距离 49.4 ± 4.8 m、切换 25.7 ± 2.7 次（λ=0.5 为 17.3 ± 4.9）；但 λ=0.5 标准差大且 seed4 反向，**仅作描述性比较**（n=6）。
- **v_max 扫描（1 / 2 / 3 m/s）**：平均 t_cov 73.9 / 61.7 / 48.2 s，均 0 碰撞；v_max=3 时实际最大速度 ≤ 2.14 m/s（上界不紧）。
- **无前沿门控运行**（阈值 2.0）：全部 `no_frontier` 终止，覆盖率 0.9975 ± 0.0018。

### 图（矢量 SVG/PDF，位于 `out/figs/`）

![snapshot t=24s](out/figs/e5_snapshot_seed1_t24.0.svg)

*同一次运行（seed1）t=24 s 快照：三态地图、真值障碍轮廓、前沿簇与目标、A* 全局路径、局部 MINCO 轨迹、实际轨迹、感知圆。*

| 快照（e3_seed1） | 曲线 |
|---|---|
| [t=4 s](out/figs/e5_snapshot_seed1_t4.0.svg) · [t=12 s](out/figs/e5_snapshot_seed1_t12.0.svg) · [t=24 s](out/figs/e5_snapshot_seed1_t24.0.svg) · [t=40 s](out/figs/e5_snapshot_seed1_t40.0.svg) | [覆盖率-时间（λ 对比）](out/figs/e5_coverage_lambda.pdf) · [状态/控制/跟踪误差](out/figs/e5_state_seed1.pdf) · [覆盖率-时间（v_max 扫描）](out/figs/e5_coverage_vmax.pdf) |

## 仓库结构

```
docs/
  task_spec.md            任务书（原始要求）
  final_requirements.md   课程要求
  params.md               全部超参数（含取值理由与确认状态）
  provenance.md           来源登记 + 自己完成的工作清单
  work_log.md             各阶段工作记录（含 E3 问题排查全过程）
  report_materials.md     报告素材清单（参数/指标/触发条件/图表/局限）
  e5_audit.md             课程要求逐条覆盖矩阵 + 图清单 + 矢量检查
final_ws/                 colcon (ROS2 Humble / ament_cmake) 工作区
  build.sh                构建脚本
  src/explore_core/       纯 C++ 算法库：KnownMap、Simulator（真值+激光）、frontier、
                          goal_selector、explore_loop（滚动闭环+MINCO+MPC）、
                          复用 hw1/hw2 的 grid_map、astar、map_generator、plant、
                          minco_s3、sdf、minco_cost、optimizer、traj_check、mpc 等
  src/explore_eval/       验证门与实验可执行：e0_check…e3_check、e4_batch、e5_figs
  src/explore_ros/        仅回放显示：e3_replay_rviz（RViz 可视化，不参与规划）
tools/                    e4_run.py（批量驱动）、e4_summary.py（汇总/制表/检查）、
                          e5_curves.py（曲线图）、e5_audit.py（审计）
out/
  runs/<tag>/             每次运行：config.json / log.csv / metrics.json / 图
  summary.csv             全部 32 次运行汇总（55 列）
  tables/                 主实验/λ 对比/v_max 扫描/重复一致性/无前沿补充（csv/md/tex）
  figs/                   E5 全部矢量图
  e0/ e1/ e2/ e3/ e4/ e5/ 各阶段验证门与检查结果
  milestone_E2/           E2 里程碑存档（源码+文档+结果快照）
  logs/                   各次运行日志（含 E3 gdb 崩溃排查日志）
CLAUDE.md                 项目约定与各阶段进度摘要（新会话入口）
```

## 构建与运行

需要 Ubuntu 22.04 + ROS2 Humble + Eigen3 + g++11。构建必须用系统 python（默认 `python3` 指向 conda 时缺 `catkin_pkg`）：

```bash
source /opt/ros/humble/setup.bash
export PATH=/usr/bin:$PATH
cd final_ws && ./build.sh
```

之后可复现各阶段（从仓库根目录执行，先 `source /opt/ros/humble/setup.bash && source final_ws/install/setup.bash`）：

```bash
final_ws/install/explore_eval/lib/explore_eval/e0_check --out out/e0
final_ws/install/explore_eval/lib/explore_eval/e1_check --out out/e1
final_ws/install/explore_eval/lib/explore_eval/e2_check --out out/e2
final_ws/install/explore_eval/lib/explore_eval/e3_check --out out/e3 --runs out/runs --e2 out/e2/e2_summary.csv
python3 tools/e4_run.py -j 12        # 20 次新运行
python3 tools/e4_summary.py          # out/summary.csv + out/tables/*
/usr/bin/python3 tools/e5_curves.py  # E5 曲线图（需系统 matplotlib）
python3 tools/e5_audit.py            # 审计 out/e5/e5_checks.csv
```

RViz 回放（默认读取 `out/runs/e3_seed1`，2× 循环）：

```bash
ros2 launch explore_ros e3_replay_rviz.launch.py
```

## 关键约定

- **真值隔离**：真值栅格是 `Simulator` 私有成员，仅用于射线投射与评价指标；`truth_obstacle_outline()` 只用于绘图/评价。
- **实际状态由被控模型积分**（`Plant`：阻力 + 加速度一阶滞后，预测模型与之刻意不同）；不播放理想轨迹。
- **无噪声、无随机初始化**：同配置重复运行逐字段一致（已验证 2 组）。
- 复用自作者前序作业（hw1 地图/A* 与 hw2 的 MINCO/MPC/Plant 等）与 GCOPTER（MIT）的代码均逐条登记在 `docs/provenance.md`；外部方法（Yamauchi 1997 / MINCO-GCOPTER / SUPER）仅思想引用，未复制代码。

## 延伸阅读

- 想快速看**算法与参数**：`docs/params.md`、`docs/report_materials.md` §1–§3
- 想看**结果表**：`out/tables/main.md`、`out/tables/compare_lambda.md`、`out/tables/sweep_vmax.md`
- 想看**验证与过程**：`docs/work_log.md`（E3 故障诊断/回放全记录）、`docs/e5_audit.md`（要求覆盖矩阵）
