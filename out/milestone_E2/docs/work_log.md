# 工作记录（E0–E5）

## 2026-12-28 项目建立与决策

- 新建项目目录 `/work/wuyuxuan/final`（此前无大作业项目目录）。
- 复制任务书 → `docs/task_spec.md`；转写课程要求 → `docs/final_requirements.md`（附原始 PDF）。
- 建立 `reference/hw2` 只读软链接 → `/work/wuyuxuan/hw2`；`final_ws/` colcon 工作区骨架（`explore_core`、`explore_eval`；`explore_ros` 待 E2/E3 加入）。
- **已确认决定**（用户 2026-12-28）：
  - 实现语言/平台：C++ + ROS2 Humble（覆盖 task_spec 中 Python 约定）。
  - `R_sense = 4 m`、360 射线（dθ=1°）、无噪声；起点初始自由用首帧传感器观测；种子 1~6 密度 0.12/0.14/0.16/0.18/0.12/0.14。
  - 一次一步，汇报后停下。
- 参数表：`docs/params.md`；来源登记：`docs/provenance.md`。

## E0：隐藏真值 + 传感器 + 三态地图

- 代码（`final_ws/src/explore_core/`）：
  - `known_map.hpp/.cpp`：三态栅格（0 UNKNOWN / 1 FREE / 2 OCCUPIED）；`mark_free/mark_occupied` 仅允许 UNKNOWN→FREE/OCCUPIED，反例计数 `conflicts()` 并断言；`refresh_planning()` 只对已知 OCCUPIED 做 0.4 m 圆形膨胀，UNKNOWN 直接设不可通行；`plan_grid_map()` 返回 GridMap 供 A* 复用。
  - `simulator.hpp/.cpp`：真值栅格为 `Simulator` 私有成员（`truth_occ_`），不提供任何访问器；`scan(x,y,KnownMap&)` 做 360° 射线投射（Amanatides–Woo DDA，角点相切时检查两邻格、有障碍则停）；`traverse_dense`（步长 res/200）作为对比 oracle；聚合检查方法 `known_free_on_truth_obstacle / known_occupied_on_truth_free / truth_occupied_count`。
  - 地图生成复用 `generate_valid_map`（20×10 m, 0.2 m, 起点 (1.5,1.5), 膨胀 0.4 m）；生成器终点 (18.5,8.5) 仅在 Simulator 构造内部使用，不暴露。
- 说明：起点初始自由来自**首帧传感器观测**（未手标半径）；传感器与 `dt_mpc`/`T_replan` 的同步方式留到 E2 前确认。
- 验证 `e0_check`（`out/logs/e0_check.log`、`out/e0/e0_summary.csv`、`out/e0/seed{1..6}_known.csv`）：
  - 地图：种子 1–6 全部 attempt=0 生成成功（密度 0.12/0.14/0.16/0.18/0.12/0.14；实际密度 0.124/0.110/0.117/0.131/0.115/0.110）。
  - **G1** 已知自由 ∧ 真值障碍 = **0**（66 次扫描 / 66 个位置 / 6 种子，8130 个已知自由格）PASS。
  - **G2** 已知占据 ⊄ 真值占据 = **0**；观测冲突 conflicts = **0**（已知占据 375 格）PASS。
  - **G3** 不穿墙：合成实心墙背后已知格 = 0；1 格窄缝墙背后深阴影已知格 = 0（缝隙方向可见格 34，说明缝能正确穿过）；2×2 障碍块背后已知格 = 0；随机射线 oracle（24 个起点 × 100 条 = 2400 条）DDA 漏障碍 = 0（其中 1 条 DDA 比稠密采样更早命中 0.08 mm 薄片，属正确；稠密采样步长 1 mm 越过该薄片）PASS。
  - **G4** 量程外保持未知：超出 4 m 量程的已知格 = 0；远区格 272093 全部 UNKNOWN（已知格 46116 均满足到传感器格距离 ≤ 4 m）PASS。
  - 附加：规划地图语义 `passable ⇒ state == FREE` 违例 = 0；每张图有 110–239 个已知自由格被已知占据的 0.4 m 膨胀挡住（说明膨胀只作用于占据）。
  - **4/4 PASS**。


## E1：前沿检测、聚类、目标选择

- E1 前确认（2026-12-28，用户）：候选最大值归一化 + `λ=0.5`；`min_frontier_size=3`；滞回 20%（在 `J'=J+λ` 上判定）；`T_stuck=10 s` + 临时黑名单 30 s。已写入 `docs/params.md`。
- 代码（`final_ws/src/explore_core/`）：
  - `frontier.hpp/.cpp`：`frontier_mask`（FREE 且界内 8 邻域含 UNKNOWN）、`reachable_mask`（规划地图可通行 + 与 `astar` 相同的 `diagonal_ok` 连通，保证可达 ⇒ A* 有路）、`detect_frontiers`（可达前沿 8 连通聚类、`min_size` 过滤、代表点=离质心最近且行优先平局；`FrontierStats` 记录 raw / unreachable / before_size_filter / dropped_small / kept）、`information_gain`（`R_sense` 圆内 UNKNOWN 格心计数，不考虑遮挡）。
  - `goal_selector.hpp/.cpp`：`GoalSelector::select(map, robot_rc, now, R_sense)`：计算候选 `L`（A* 路径长 m）与 `G`，候选内最大值归一化 `L̃`、`G̃`，`J=L̃−λ·G̃`，`J'=J+λ`；按簇栅格重叠跟踪当前目标（无重叠=丢失）；`T_stuck` 无进展 → 临时拉黑当前簇（记录时间/原因/位置/簇大小/到期）；20% 滞回；`report_plan_failure(now)` 拉黑当前目标；`switch_count()`/`blacklist_history()`。
  - `explore_eval/src/e1_check.cpp`：验证门 + 固定部分已知地图 SVG 快照（`out/e1/*.svg`，矢量，栅格/前沿/簇/代表点/路径/机器人+感知圆；不可达前沿用洋红叉标出）。
- 快照构建（仅用于 E1 局部地图）：种子 1–6，从起点扫描；后续扫描点取“可达可通行格中离已扫位置最远者”（确定性，行优先平局），种子 1 扫 3 步、其余 2 步，共 13 个部分已知快照（robot 视为扫描点）。
- 验证 `e1_check`（`out/logs/e1_check.log`、`out/e1/e1_summary.csv`、`out/e1/snapshots.csv`）：
  - 快照统计：13 个快照共 1182 raw 前沿格（其中不可达 256），可达前沿连通分量 52 个，`min_size` 滤掉 6 个，保留 46 簇（每个快照 1–6 簇）；每个快照都有目标，12/13 有 ≥2 候选，5/13 中 λ=0.5 与 λ=0 选到不同簇。
  - **G1** 聚类与独立参考实现逐快照一致（统计量、簇数、簇栅格集合完全相同；结构不变量：size≥3、FREE、有 UNKNOWN 邻、可通行、可达、互不相交、行优先有序）违例 0 PASS。
  - **G2** 代表点：在簇内、离质心最近（行优先平局）、可通行、A* 可达（46 簇）违例 0 PASS。
  - **G3** 选择：13 快照中 λ=0 均选到 L 最小簇（且 J 最小）；λ=0.5 均选到 J 最小簇；每候选 G 与暴力计数一致；违例 0 PASS。
  - **G4** 不可达前沿过滤（合成）：S1 环内口袋（raw 6=不可达 6，kept 0）；S2 墙隔区域（raw 28=不可达 28，kept 0）；S3 混合（raw 38，不可达 28，kept 1、size 10 且全在墙近侧）；选择器在 S1/S2 无目标；违例 0 PASS。
  - 附加 T1 `min_frontier_size`：角点 3 格簇在 min_size=3 保留、=4 滤掉（dropped_small=1）PASS；T2 滞回：机器人从近簇 A 移向远簇 B 23 步，判定规则违例 0、滞回保留 1 步、切换 1 次、最终目标 B PASS；T3 stuck/黑名单：t=0 选 A，t=5 保持，t=10.01 拉黑 A（reason=stuck，size=18，expires=40.01，位置在 A 环 bbox 内）并切到 B，t=20.03 拉黑 B 后无候选，t=41.0 A 过期后可重选；切换计数 2 PASS；T4 `report_plan_failure` 拉黑后重选 B PASS。
  - **4/4 PASS**（附加 4/4 PASS）。

## E2：滚动闭环（简单路径跟随）

- E2 前确认（2026-12-28，用户）：`T_replan=0.5 s`、覆盖率阈值 0.95、超时 300 s（仿真时间）、传感器更新频率与 `T_replan` 同步。已写入 `docs/params.md`。
- 复用（只读检查 hw2 后复制并登记）：`plant.hpp/.cpp`（hw2 被控对象，命名空间改为 `explore`，算法未改）。`path_utils` 的 DP 在 E0 已复制（E2 跟随器实际用原始 A* 格心折线，未用 DP 抽稀）。
- 代码：
  - `simulator.hpp/.cpp` 增补聚合评价方法：`coverage_counts`（主分母=真值 8 连通未膨胀可达自由格；辅助分母=真值障碍 0.4 m 膨胀后可达自由格）、`truth_occupied_at`、`min_distance_to_truth_obstacle`。
  - `known_map.hpp/.cpp` 增补 `clearance(x,y,max_dist)`（到规划地图不可通行格/地图边界距离）。
  - `explore_loop.hpp/.cpp`：滚动闭环。每 `dt_mpc=0.05 s`：读取实际状态（Plant）→ 路径投影 → 按周期/到达事件触发重规划（扫描→refresh_planning→`GoalSelector::select`→A*→格心折线；A* 失败 `report_plan_failure` 重试）→ 简单跟随器计算 `u`（速度跟踪 `k_v=8`+阻力前馈+跨轨纠偏 `k_ct=2`+停止速度曲线 `a_dec=1.2, stop_margin=0.5`+规划地图净空限速 `k_clear=2`）→ `|u|≤5` → `Plant::step(u, dt_mpc)`。重规划仿真时间视为瞬时，记录墙钟耗时。终止：覆盖率≥0.95 / 无前沿 / 300 s 超时 / 连续 5 次 stuck 拉黑 / 连续 5 次规划失败；无目标且有被拉黑前沿时悬停等待。输出逐周期 log.csv 与结果结构。
  - `explore_eval/src/e2_check.cpp`：12 次运行（6 标准 + 6 门控“覆盖阈值关闭=2.0”以观察自然无前沿终止），写 `out/runs/<tag>/{config.json,log.csv,metrics.json,coverage.svg,final_map.svg}`、`out/e2/e2_summary.csv`、`out/e2/e2_gates.csv`。
- 验证 `e2_check`（`out/logs/e2_check.log`）：
  - 标准运行 seed 1–6（density 0.12/0.14/0.16/0.18/0.12/0.14）：全部 outcome=`coverage_threshold`，t=103.5/115/121/124/129/158 s，覆盖率 0.9500–0.9537，距离 40.0–60.2 m，重规划 208–317 次（periodic 194–300、target_lost 3–8、path_conflict 4–13、reached_goal 0、plan_failure 0），目标切换 14–21 次，黑名单 0–2 条，真实碰撞 **0**，真值最小间距 0.374–0.422 m，replan 墙钟均值 3.3–5.4 ms / 最大 4.4–7.9 ms，max_speed 1.96–2.15 m/s。
  - 门控“无前沿”运行 seed 1–6（coverage_threshold=2.0 关闭阈值）：全部 outcome=`no_frontier`，t=140–220 s，覆盖率 0.9946–0.9986（辅助覆盖率均 1.0000），距离 56.1–88.0 m，碰撞 0，最小间距 ≥0.374 m。
  - **G1** 至少一张图以无前沿终止：6/12（6 次门控运行全部 no_frontier）PASS。
  - **G2** 真值碰撞合计 = 0（12 次运行），最小间距 0.374 m PASS。
  - **G3** 滚动记录完整（每次运行 replans>0、触发计数之和=replans、覆盖率/用时/距离有效）+ Plant 积分复现（读取 log.csv 的 u 序列用 Plant 重积分，与记录的 px/py/vx/vy 逐行一致，违例 0）PASS。
  - **3/3 PASS**。说明：`reached_goal` 事件在本次 12 次运行中均为 0——4 m 量程下机器人在到达目标前沿代表点之前，周期扫描已把该前沿探明并切换/消失目标（属正常现象，如实记录）。
  - 备注：max_speed 略超 2.0 m/s（最高 2.15）来自被控模型阻力/滞后下的速度跟踪超调；门控运行把阈值改为 2.0 属 E2 门控专用配置，已在该运行 config.json 中标明。
- 里程碑存档：`out/milestone_E2/`（`src/`、`docs/`、`results/`（e2_gates.csv、e2_summary.csv、e2_check.log、各运行 config/metrics/图）+ README.txt）。本项目非 git 仓库，采用复制方式。

## 下次入口（清空对话后的新会话先读）

- 当前进度：**E2 已完成，3/3 PASS，里程碑已存档 `out/milestone_E2/`**；下一步 **E3（接入作业2 的 MINCO + MPC，与 E2 比较）**。
- 先读：`CLAUDE.md` → `docs/task_spec.md` → `docs/work_log.md` → `docs/params.md` → `docs/provenance.md`。
- E3 前待用户确认（task_spec 第 10 节）：`dt_mpc`/预测步数（沿用作业2：0.05 s、N=20）、`L_horizon`（≤ R_sense − 余量）、最大速度/加速度限制（沿用作业2：v_max 2.0 m/s、a_max 5.0 m/s²）、被控对象参数（沿用作业2）、到点/终点速度（默认 0）；以及 C++/ROS2 节点是否在 E3 加入 `explore_ros`。
- 构建/运行命令见 `final_ws/README.md`；E2 日志 `out/logs/e2_check.log`；E2 汇总 `out/e2/e2_summary.csv`；E2 图 `out/runs/e2_seed*/{coverage,final_map}.svg`。
