# 报告素材清单（E5 产出；只列材料，不写报告正文）

> 对应 task_spec 第 9 节 E5：「输出报告素材清单（参数表、指标定义、触发条件、
> 自己完成的工作清单、来源清单、局限与可能的改进），不写正文」。
> 所有数值/图/表均由脚本自动生成，来源文件见每项后括号。
> 完整条目与确认状态见 `docs/params.md`、来源明细见 `docs/provenance.md`、
> 工作过程见 `docs/work_log.md`、要求覆盖矩阵见 `docs/e5_audit.md`。

## 1. 参数表（最终确认值）

**地图（沿用作业1）**（`docs/params.md` §地图）
- 20 × 10 m，分辨率 0.2 m（100 × 50 格），随机方块障碍森林（hw1 `generate_valid_map`），
  障碍膨胀 0.4 m（仅膨胀已知占据），起点 (1.5, 1.5)。
- 种子 1–6 密度：0.12 / 0.14 / 0.16 / 0.18 / 0.12 / 0.14（实际密度 0.124 / 0.110 /
  0.117 / 0.131 / 0.115 / 0.110，见 `out/e0/e0_summary.csv`）。

**传感器**（`docs/params.md` §传感器）
- 360° 无噪声激光；`R_sense = 4 m`；360 射线（dθ = 1° = 0.01745 rad ≤ 0.5·res/R = 0.025 rad）；
  Amanatides–Woo DDA 角点保守处理；观测更新仅 UNKNOWN → FREE/OCCUPIED（冲突断言 + 计数）；
  起点初始自由由首帧传感器观测得到。

**三态地图 / 规划地图**（`docs/params.md` §三态地图）
- 编码 0 = UNKNOWN，1 = FREE，2 = OCCUPIED；规划可通行 = FREE 且不在已知占据 0.4 m 膨胀内，
  未知不可通行。

**前沿检测与目标选择（E1）**（`docs/params.md` §前沿检测与目标选择）
- 前沿格：FREE 且界内 8 邻域含 UNKNOWN；可达性：规划地图可通行且与 A* 同连通规则连通到机器人；
  8 连通聚类，`min_frontier_size = 3`；代表点 = 簇内离质心最近格（行优先平局）。
- 信息增益 `G` = 代表点周围 `R_sense` 圆内 UNKNOWN 格数（不考虑遮挡）；每轮候选最大值归一化
  `J = L̃ − λ·G̃`；**λ = 0.5**（基线 λ = 0）；滞回 20%（平移非负代价 `J' = J + λ` 上判定）；
  `T_stuck = 10 s`；临时黑名单 30 s；E3 起每前沿规划失败预算 K = 3（达预算永久不可规划）。

**滚动闭环（E2/E3）**（`docs/params.md` §滚动闭环、§E3）
- `T_replan = 0.5 s`（周期 + 事件触发，见 §3）；`dt_mpc = 0.05 s`；`reach_tol = 0.65 m`；
  `min_replan_gap = 0.1 s`；覆盖率阈值 0.95；超时 300 s（仿真时间）。
- 被控模型 Plant（hw2）：`k_drag = 0.5`，`tau_lag = 0.1 s`，`dt_sub = 0.001 s`（半隐式 Euler）。
- MINCO + MPC：`L_horizon = 3.0 m`，端点 `v = a = 0`；`v_max = 2.0 m/s`，`a_max = 5.0 m/s²`，
  MPC 盒约束 `u_max = 5.0 m/s²`（逐轴）；预测步数 N = 20（1.0 s）；
  代价权 `energy = 1, time = 1, obstacle = 1e3, velocity = 100, acceleration = 10, d_safe = 0.4,
  samples_per_piece = 16`；SDF 边界连续障碍项默认开启；优化 `piece_num = 12, v_ref = 1.0,
  T_min = 0.4, max_iterations = 500`；后检查 0.01 s 采样、规划地图碰撞 0、`v ≤ 1.05·v_max`、
  `a ≤ 1.05·a_max`，任何优化返回码都以后检查为准（通过即接受并计 `nonconverged_accepted`），
  不通过按障碍权 ×10 重试 ≤ 3 次；MPC `q_pos = 10, q_vel = 1, r_acc = 0.1, max_sweeps = 300,
  tol = 1e-9`，双积分预测模型、DARE 终端权、热启动。
- 失败兜底：无可解悬停；连续 5 次重规划无可行解 → `plan_failures`；连续 5 次 stuck 拉黑 →
  `stuck`；仅剩永久不可规划前沿 → `plan_failures`。

**E4 实验矩阵**（`docs/params.md` §E4）
- 主实验：λ = 0.5（种子 1–6，复用 E3 标准运行）；对比：λ = 0（种子 1–6）；
  扫描：`v_max = 1 / 2 / 3 m/s`（种子 1–6，v_max = 2 即主实验）；
  重复一致性：主配置 seed1 与 λ=0 seed1 各重跑 1 次；
  E3 nofrontier 6 次（阈值 2.0）作补充；
  统计：均值 ± 样本标准差（n − 1），失败运行按实际值计入并标 outcome。

## 2. 指标定义（task_spec 第 5 节）

- **覆盖率** = 已知自由栅格数 / 分母；分母 = 真值地图中从起点经 8 连通自由栅格（**不膨胀**）
  可达的自由栅格数（被围死的不计）。另记**辅助覆盖率**：已知 FREE 且属于“真值障碍 0.4 m
  膨胀后从起点可达自由集”的格数 / 该集合大小。
  实现：`explore_core/src/simulator.cpp` `Simulator::coverage_counts` (L239)。
- **探索用时**：仿真时间；分别记录达到覆盖率阈值的首时刻 `t_coverage_threshold` 与结束时刻
  `end_time`。实现：`explore_loop.cpp` 主循环 / `metrics.json`。
- **飞行距离**：实际轨迹累计弧长（Plant 每步位移和）。实现：`explore_loop.cpp` `flight_dist`。
- **碰撞**：实际轨迹采样点落入真值障碍栅格（未膨胀）次数；同时记录对真值的最小间距
  （`min_clearance`，点到障碍格矩形距离）。实现：`simulator.cpp` `truth_occupied_at` (L281)、
  `min_distance_to_truth_obstacle` (L288)；局部规划轨迹的对应聚合量
  `trajectory_truth_stats` (L304，仅评价)。
- **重规划次数及各触发原因次数**（periodic / reached_goal / target_lost / path_conflict /
  plan_failure / traj_end）；**单次重规划耗时**（均值/最大，C++ 墙钟耗时，仅作量级参考）。
  实现：`explore_loop.cpp` `TriggerCounts` / `log.csv` 的 `replan`、`trigger`、`replan_ms` 列。
- **目标切换次数、黑名单条数**：`goal_selector.cpp` `switch_count()` / `blacklist_count()`。
- **覆盖率-时间曲线**：每次运行 `log.csv` 的 `coverage` 列；图见 §6。

## 3. 重规划触发条件（task_spec 第 4.8 节 + 实现位置）

每轮重规划流程（`explore_loop.cpp` `do_replan` L589）：360° 扫描 → `refresh_planning` →
覆盖率更新 → 事件/冲突判定 → 目标选择（前沿检测/聚类/候选/λ 与滞回/黑名单）→ A* →
MINCO 优化 + 后检查（重试）→ MPC 求解（仅施加第一控制量）→ `Plant::step`（`dt_mpc`）。

| 触发 | 条件 | 实现（`explore_core/src/explore_loop.cpp`） |
|---|---|---|
| 周期 | `t − t_last_replan ≥ T_replan = 0.5 s` | 主循环 cause 判定（L896） |
| `reached_goal` | 有路径且剩余弧长 `s_rem ≤ reach_tol = 0.65 m`（`t − t_last_replan ≥ 0.1 s`） | L897–899 |
| `traj_end` | 局部轨迹执行完 `t − t_traj_start ≥ traj_T`（≥ 0.1 s；实际 T_traj≈3–6 s，周期先触发） | L900–903 |
| `target_lost` | 目标跟踪按簇重叠匹配，上一目标无重叠即丢失并重选 | `goal_selector.cpp`；`do_replan` 记录 |
| `path_conflict` | 新地图下旧路径剩余段 / 旧局部轨迹剩余段出现不可通行格 | `do_replan` L604–623 |
| `plan_failure` | A* 失败或 MINCO 重试后仍不通过后检查 → `report_plan_failure`（前沿失败预算 K=3）后尝试其他前沿 | `do_replan` L633–696 |

## 4. 自己完成的工作清单（详版见 `docs/provenance.md`）

- E0：`Simulator`（真值私有隔离、360° DDA 激光、稠密参考、评价聚合接口）、`KnownMap`
  三态栅格与规划地图、`e0_check` 四门。
- E1：`frontier`（前沿定义/可达性掩码/8 连通聚类/代表点/信息增益）、`goal_selector`
  （归一化 J=L̃−λ·G̃、20% 滞回、T_stuck、30 s 黑名单、簇重叠跟踪、失败预算）、`e1_check`。
- E2：`explore_loop` 滚动闭环（周期+事件重规划、简单路径跟随、Plant 积分、终止判定、
  指标/日志）、`e2_check`、里程碑存档 `out/milestone_E2/`。
- E3：接入 hw2 MINCO/MPC（起点非零 v,a、SDF 分离 EDT + 图外负距离、边界连续障碍项、
  后检查与重试、非收敛按后检查接受、失败预算、健壮性保护）、`e3_check` 12 任务并行与
  门控 G1–G3/T1/T2；`explore_ros` 仅回放显示节点。
- E4：`explore_eval/e4_batch`（单运行命令行配置）、`tools/e4_run.py`（批量 20 次）、
  `tools/e4_summary.py`（`out/summary.csv`、`out/tables/*.{csv,md,tex}`、检查
  `out/e4/e4_checks.csv`）。
- E5：`Simulator::truth_obstacle_outline()`（仅评价/绘图）、`explore_loop` 可选快照导出
  （`E5_SNAP_DIR`/`E5_SNAP_TIMES`，未设置时行为不变，已验证）、`explore_eval/e5_figs`
  （矢量 SVG 快照图）、`tools/e5_curves.py`（覆盖率/状态曲线图，SVG+PDF）、
  `tools/e5_audit.py`（矢量与完整性检查 `out/e5/e5_checks.csv`）、`docs/e5_audit.md`。

## 5. 来源清单（详版见 `docs/provenance.md`）

- **本人前序作业**（`reference/hw2` → `/work/wuyuxuan/hw2`，commit `a836cdf`）：
  - hw1/hw2 复制并仅改命名空间/include：`grid_map`、`random_state`、`astar`、`path_utils`、
    `map_generator`（E0）；
  - hw2 复制：`plant`（E2）；`minco_s3`、`sdf`、`minco_cost`、`optimizer`、`traj_check`、`mpc`、
    `gcopter/{trajectory,root_finder,minco,lbfgs}`（E3，其中 MINCO 源自 GCOPTER，MIT；
    E3 扩展逐条登记于 `docs/provenance.md`）。
- **外部方法引用**（未复制代码）：Yamauchi 1997（前沿探索）；MINCO / GCOPTER（Wang 等）；
  SUPER 跟踪接口思路。（文献页码/细节未写，由作者自行核对。）
- **自写代码**：见 §4 与 `docs/provenance.md`「自己完成的工作」。

## 6. 结果文件、表与图清单

**数据与表（E4 自动生成）**
- `out/summary.csv`：全部 32 个运行（5 组：main / nofrontier_supplementary /
  compare_lambda0 / sweep_vmax / repeat），一行一运行、55 列。
- `out/tables/main.{csv,md,tex}`：主实验 λ=0.5 逐种子 + 均值±标准差。
- `out/tables/compare_lambda.{csv,md,tex}`：λ=0.5 vs λ=0 逐种子 + 均值±标准差。
- `out/tables/sweep_vmax.{csv,md,tex}`：v_max = 1/2/3 逐种子 + 均值±标准差。
- `out/tables/repeat_consistency.{csv,md,tex}`：两组重复运行逐字段比对（IDENTICAL）。
- `out/tables/nofrontier_supplementary.{csv,md,tex}`：E3 nofrontier 6 种子补充。
- `out/e4/e4_checks.csv`：E4 检查 6/6 PASS；`out/e3/e3_gates.csv`：E3 门控 3/3 + T1/T2 PASS；
  `out/e2/e2_gates.csv`、`out/e1/e1_summary.csv`、`out/e0/e0_summary.csv`。
- 原始运行：`out/runs/{e2_*,e3_*,e4_*}/`（每个运行 config.json / log.csv / metrics.json /
  coverage.svg / final_map.svg）。

**图（E5 生成，矢量 SVG/PDF；`out/figs/`）**
- `e5_snapshot_seed1_t4.0.svg`、`_t12.0.svg`、`_t24.0.svg`、`_t40.0.svg`：同一次运行
  （e3_seed1，λ=0.5，seed1，t=4/12/24/40 s 重规划时刻）的四张快照：已知地图三态颜色、
  真值障碍轮廓（红）、前沿簇（青；选中簇绿 + 代表点星标）、当前目标、全局 A* 路径（橙虚线）、
  局部 MINCO 轨迹（紫）、已飞实际轨迹（蓝）、机器人位置 + 感知圆（R_sense = 4 m）。
  （task_spec 7 第 1 条）
- `e5_coverage_lambda.{svg,pdf}`：覆盖率-时间曲线，种子 1–6 叠画，λ=0.5 vs λ=0 颜色区分
  ；(a) 逐种子曲线 (b) 均值 ± 样本标准差带。（task_spec 7 第 2 条）
- `e5_state_seed1.{svg,pdf}`：代表性运行 e3_seed1 的 (a) 位置 x/y–t（b）速度–t（含 v_max）
  （c）控制输入 ux/uy–t（含 ±u_max）（d）跟踪误差 |p − p_ref|–t（标注 RMSE/max）。
  （task_spec 7 第 3 条）
- `e5_coverage_vmax.{svg,pdf}`：补充图，v_max = 1/2/3 各 6 种子覆盖率-时间曲线与均值。
- 失败案例图：**最终 E3/E4 数据中无失败运行**（12 + 32 次运行全 success、碰撞 0），
  task_spec 7「如果有失败运行」不适用（`out/e5/e5_checks.csv` 记录）。
- 矢量检查：`out/e5/e5_checks.csv`（`tools/e5_audit.py` 生成；全部 SVG 无 `<image>`/base64，
  PDF 无栅格图 XObject）。

## 7. 局限与可能的改进（按数据说话）

1. **信息增益为占位定义**（代表点 R_sense 圆内 UNKNOWN 格数，不考虑遮挡）；可改为射线可见未知格数。
2. **传感器无噪声、与重规划同步**（每 0.5 s 一次 360° 扫描，周期内不更新地图）；可加噪声/丢失
   或提高感知频率以检验鲁棒性。
3. **规模与统计**：单一 20×10 m 生成场景、6 种子；λ=0.5 vs λ=0 只做描述性比较（均值上
   t_cov 61.7±19.9 vs 74.8±7.4 s、distance 44.2±6.7 vs 49.4±4.8 m、switches 17.3±4.9 vs
   25.7±2.7，5/6 种子更快，但 seed4 反向 86.0 vs 69.0 s、标准差重叠），不足以声称显著。
4. **v_max 上界多数时候不紧**：v_max=3 时实际最大速度 1.58–2.14 m/s（从未接近 3；seed6 与
   v_max=2 逐项相同）——局部终点 v=a=0、L_horizon=3 m、a_max=5 限制了峰值速度；若要更高
   巡航速度需增大 L_horizon 或放宽终点约束。v_max 1/2/3 平均 t_cov 73.9→61.7→48.2 s、
   均 0 碰撞；v_max=1 的 seed3 用时 131 s 明显偏离同组（未分析原因）。
5. **局部轨迹只保证规划地图安全**（未知视为障碍、仅膨胀已知占据；R1 已知）；安全裕度来自
   0.4 m 膨胀 + d_safe = 0.4 m：E3 全部接受轨迹对真值障碍最小间距 0.199 m；E4 实际轨迹
   min_clearance 0.495–0.571 m。非收敛解按后检查接受（E3 记录 `nonconverged_accepted`）。
6. **失败处理未被大样本检验**：E3/E4 最终 44 次运行全部成功、0 碰撞、无 `timeout` /
   `stuck` / `plan_failures` 结局；K=3 预算、黑名单等只经 E3 诊断回放（`out/logs/e3_diag_replay.log`）
   与合成检查间接验证。
7. **启发式参数未经敏感性扫描**：λ 固定 0.5（仅与 0 对比）、滞回 20%、T_stuck 10 s、
   黑名单 30 s、min_frontier_size 3 均为占位确认值。
8. **墙钟耗时依赖机器与并行负载**（MINCO 单次 solve 均值 1.0–2.1 s，MPC 29–34 ms——
   量级参考）；确定性字段在重复运行中逐字段一致（2 组 46 字段 + log.csv 逐格 0 差异）。
9. **任务书第 7 节快照的局部轨迹/全局路径为“最近一次重规划时刻”的规划结果**（快照取在
   t = 4/12/24/40 s，均为 T_replan 整数倍，此时刚完成重规划，t_rel = 0）。
10. R1/R3/R6 保持不改（优化器 SDF 用规划地图、EDT 到障碍格心、T_min 未在优化中强制）、
    R4 Hermite 初值未加——这些是在 E3 诊断后经用户确认保留的已知项（`docs/params.md`）。

## 8. 报告三部分与材料的对应（仅索引，不写正文）

- 算法原理与实现（final_requirements §三.1）：§1 参数表、§2 指标、§3 触发条件、
  §4 自己完成工作、§5 来源清单；代码 `final_ws/src/explore_core/`（地图/传感器/前沿/目标/A*/MINCO/MPC/闭环）、
  `explore_eval/`（各检查与批量工具）。
- 仿真设置与结果（§三.2）：§6 数据表与图；`out/summary.csv`、`out/tables/*`、`out/figs/*`。
- 结果分析（§三.3）：§7 局限与改进；E4 结论支持情况见 `docs/work_log.md`「E4」节。
