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

## E3：接入作业2 的 MINCO + MPC（进行中，2026-12-28）

- E3 前确认（用户，全部按建议）：`dt_mpc=0.05 s`、N=20；`L_horizon=3.0 m`（终点=min(3 m, 剩余弧长)，回退到规划地图净空≥0.4 m 的最远点，窗口内无满足点则取净空最大点；剩余路径≤0.65 m 视为到达、不生成新轨迹）；`v_max=2.0`、`a_max=5.0`；MPC `u_max=5.0 m/s²`（其余 hw2 默认 q_pos=10, q_vel=1, r_acc=0.1, max_sweeps=300, tol=1e-9）；Plant 沿用 hw2；局部轨迹终点 v=a=0、起点取实际 (p,v,a)；SDF 建在规划地图（未知+膨胀占据为障碍），权重 hw2 p6 默认（energy=1, time=1, obstacle=1e3, velocity=100, acceleration=10, samples/piece=16），`d_safe=0.4`；OptOptions piece_num=12, v_ref=1.0, T_min=0.4, max_iterations=500；后检查 dt=0.01 s，碰撞=0 且 v≤2.1、a≤5.25（+5% 容差），不通过 → obstacle×10 重解最多 3 次 → 仍失败 `report_plan_failure`；新增事件触发 `traj_end`；12 次运行（6 标准 + 6 无前沿门控）；**E3 先不加 `explore_ros`**（用户选 A）。已写入 `docs/params.md`。
- 代码（已构建通过；来源登记见 `docs/provenance.md`）：
  - 复制 hw2：`include/gcopter/{trajectory,root_finder,minco,lbfgs}.hpp`、`minco_s3/sdf/minco_cost/optimizer/traj_check/mpc` 的 .hpp/.cpp。
  - E3 扩展：`minco_s3`/`minco_cost`/`optimizer` 支持起点非零 v、a（终点 v=a=0，`OptResult` 带 head_pva/tail_pva；有限差分梯度验证相对误差 ~1e-7）；`Sdf::build` 改精确可分离 EDT（与暴力逐格一致，e3_check T1 验证）；`Sdf::query` 图外点按障碍（负距离、向内梯度，与后检查一致）。
  - `simulator` 增 `trajectory_truth_stats`（评价用聚合方法，真值保持私有）。
  - `explore_loop` 增 `ControllerType::MincoMpc`（默认仍 `SimpleFollower`，E2 行为不变）；`MincoMpcParams`；`TriggerCounts::traj_end`；结果结构增 E3 统计字段；log.csv 末尾增 `refx,refy,t_rel,traj_T` 四列；无有效轨迹时 MPC 保持当前位置悬停；`plan_failures` 终结=连续 5 次**重规划**均无可行解（失败后先悬停减速、下周期重试）；`E3_DEBUG` 环境变量打印诊断。
  - `explore_eval/src/e3_check.cpp`：12 任务线程并行；G1（局部轨迹规划地图+真值碰撞=0）、G2（Plant 重积分复现 + u 盒约束）、G3（6 种子 E2/E3 对比表 `e3_compare_E2.csv`）、T1（SDF 等价）；输出 `out/runs/e3_*`、`out/e3/{e3_summary.csv,e3_gates.csv,e3_compare_E2.csv}`。
- 冒烟测试（seed 1）已发现并修复：①终点净空回退过度把 L_horizon 缩到 0.3 m → 无满足点取最大净空点；②轨迹跑出地图（SDF 无罚）→ Sdf 图外按障碍；③剩余路径≤0.65 m 不生成轨迹；④plan_failures 过早终止 → 改为重规划级连续失败（悬停周期不计数，失败后悬停、下周期重试）。
- 已知遗留（④ 修复前）：seed1 冒烟出现 8 次 MINCO L-BFGS 线搜索失败，run 在 t=29 s 以 plan_failures 终止、覆盖率 0.77。

### E3 seed1 冒烟结果（修复④后重建，2026-12-28）

- 标准运行 `e3_seed1`（阈值 0.95）：outcome=`coverage_threshold` success=yes，t=84.5 s，覆盖率 0.9564（辅助 0.9642），距离 47.03 m，**碰撞 0**，最小真值间距 0.4946 m，max_speed 1.711；
  replans 170（periodic 160 / target_lost 6 / plan_failure 4），`plan_fail_events=11`、minco_calls 120、`minco_opt_fail=11`、`check_fail=0`、`retries=0`，minco 墙钟均值 949 ms/最大 2718 ms，MPC 均值 29 ms；traj_plans 109，traj_vmax 1.865、traj_amax 1.538，规划地图/真值碰撞 0，轨迹真值最小间距 0.313 m，跟踪 RMSE 0.018/最大 0.059 m，replay_bad=0，max|u|=5.000；switches 21、blacklist 11、stuck 0。
  与 E2 同 seed：outcome 相同，覆盖率 0.950→0.9564，到达阈值 115→84.5 s，距离 46.7→47.0 m，最小间距 0.374→0.495 m，replans 231→170，switches 14→21，blacklist 2→11，replan 墙钟 3.3 ms→688 ms。
- 门控运行 `e3_seed1_nofrontier`（阈值 2.0）：**outcome=`timeout` success=no，t=300 s**（E2 同配置在 140 s 以 `no_frontier` 结束）；覆盖率 0.9947（4357/4380，辅助 1.0000），distance 96.65 m，碰撞 0，最小间距 0.4946 m；
  replans 600（periodic 574 / target_lost 8 / path_conflict 1 / plan_failure 17），`plan_fail_events=27`、minco_calls 267、`minco_opt_fail=27`、`check_fail=0`、`retries=0`；switches 40、blacklist 27。
  现象：t≈163.5 s 后覆盖率停在 0.9947；仍残留 1–2 个可达前沿簇，`optimize_minco` 失败 → `report_plan_failure` 拉黑 30 s → 无其它目标悬停 → 到期重试几乎相同的局部状态再次失败，循环至超时。失败位置集中在 (14.3,6.5–6.8)（`s_end≈0.3`）和 (14.3–14.5,3.1–3.4)（终点 (14.2,0.61) 近底边）。
- 门控（冒烟，jobs=2）：G1 PASS（349 条轨迹，规划/真值碰撞 0，真值最小间距 0.287 m）、G2 PASS（replay_bad=0，mpc_solves 7691，max|u|=5.0）、G3 PASS（rows=1，missing_E2=0，invalid=0）、T1 PASS（max diff 3.55e-15）。
- 临时文件（收尾时清理）：`final_ws/src/explore_eval/src/grad_probe.cpp` + CMake target（未安装）、`final_ws/src/explore_eval/src/e3_diag.cpp` + CMake target（诊断工具，未安装，见下节）、`out/smoke_e3/`、`out/smoke_runs/`、`out/e3_diag/`（fail_cases）。

### E3 问题排查：外部结论核对 + 诊断包（2026-12-28，进行中）

- 用户提供了另一大模型的排查结论 `/home/wuyuxuan/桌面/E3排查结论.md`（副本不在项目内）。其主要假设：R1 双重膨胀（规划图已膨胀 0.4 m，SDF 又用 `d_safe=0.4`）、R2 地图边界 SDF 不连续、R3 格心偏置、R4 初值与起点非零 v/a 不一致（12 段、`T_min=0.4`）、R5 端点净空在膨胀图上算（等价距实际障碍 0.8 m）导致 fallback 0.3 m 短段、R6 `T_min` 未在优化中强制、R7 `-1008`/`-1009` 机理不同；建议先做不改行为的诊断，再做几何/失败处理修改（相关项需用户确认）。
- 代码核对（均属实）：R1 `explore_loop.cpp` 中 `gm.grid = gm.plan_grid` + `d_safe=0.4`，而 task_spec 4.6 写的是"未知与**占据**都当障碍"；R2 `Sdf::query` 图内双线性、图外 `-dist`，边界处跳变（数值确认：测试图在 y=0 跳 4.1 m、x=0 跳 8.0 m）；R3 EDT 到障碍格中心；R4 初值 `T_i=max(d/v_ref,T_min)`（0.3 m 路径 12 段 → 总 4.8 s），headPVA 写入非零 v/a；R5 `KnownMap::clearance` 基于规划地图；R6 `tau` 无下界；另确认：`consecutive_plan_fail` 只写不读；`!local_ok` 分支不清 `have_path`（仅 32 次尝试耗尽时有残留风险）；`consecutive_failed_replans` 被成功规划重置、悬停不计数。
- **诊断包（全部默认关闭，不改生产行为；来源登记见 provenance.md）**：
  - `sdf.hpp/.cpp`：`set_boundary_obstacle(bool)`（默认 false；开启后图内再与到边界距离取 min，梯度指向图内）；`minco_cost.hpp/.cpp`：`CostWeights.boundary_obstacle=false`、`MincoCostDiag`（E/T/OBS/V/A 分项、pen 计数、max_pen、min_sdf）、`evaluate(..., MincoCostDiag* diag=nullptr)`；`optimizer.hpp/.cpp`：`OptOptions.max_linesearch`（默认 64 = L-BFGS 默认）、`OptResult.evals`（代价求值次数）；`explore_loop.cpp`：`E3_DEBUG` 下在 OPTFAIL 时打印 INIT/FINAL 代价分解与梯度范数，`E3_DUMP_DIR` 时把失败状态（参数、权重、选项、三态地图 100×50、init_path）落盘为 `fail_<n>.txt`。
  - `e3_diag.cpp`（临时工具，`final_ws/build/explore_eval/e3_diag`，未安装）：`consistency`（MincoCost 采样 vs MincoS3::eval、能量 vs 数值 ∫jerk²、分项和 vs 总代价、SDF 边界连续性扫描）；`replay <dir>`（对 `fail_*.txt` 做 base / E-a 未膨胀原始图 / E-b 边界连续项 / E-d max_linesearch=256 / E-e Hermite 初值的离线回放 + 后检查，统计 E-c）。
- **一致性测试结果**（`out/logs/e3_diag_consistency.log`）：
  - 采样一致性 max |dp|=9.9e-16、|dv|=1.2e-15、|da|=3.7e-15（升幂多项式与分段假设正确）；能量 659.54 vs 数值积分 659.54（相对误差 1.3e-11）；分项和与总代价差 1.1e-13。
  - 边界连续性：测试图 y=0 处 boundary=OFF 相邻 0.02 m 步最大跳变 4.12 m（x=0 处 8.02 m）；boundary=ON 时最大步进 0.02 m（连续）。
- **带诊断重跑 seed1**（`out/logs/smoke_e3_diag.log`，输出 `out/smoke_e3`、`out/smoke_runs`）：结果与上节**逐项一致**（行为未变），共 38 次 minco 优化失败（27× `ret=-1009` LBFGSERR_MAXIMUMLINESEARCH + 11× `ret=-1008` MAXIMUMITERATION），失败状态落盘 `out/e3_diag/fail_cases/fail_0..37.txt`。
- **38 条失败状态诊断统计**（INIT=优化器初值 x0，FINAL=失败时最后 x*；分项均为代价绝对值）：
  - 总体：INIT 代价中位数 3654（40–93554），INIT 梯度 \|gq\| 中位 4.6e4；FINAL 代价中位 11.8（E 3.4 + T 7.7），FINAL 的 V/A 惩罚最大仅 0.002；FINAL \|gq\| 中位 48.8、\|gtau\| 3.2；evals 中位 143。
  - `-1009` 类（27 条，iters 29–106）：INIT OBS 占比中位 **0.0000**（14/27 有 penalized 采样点，max_pen 最大 0.209），INIT 由 A（中位 0.65）和 E（0.30）主导 → 初值病态来自起点非零 v/a（R4）；FINAL OBS>0 仅 12/27，OBS 中位 0，max_pen 最大 0.117，极小 penalties、梯度也不大（\|gq\| 中位 29.6、最大 107）→ 线搜索在接近光滑最优解的非光滑点附近失败（非 R1 主导）；27 条中仅 2 条 `border_dist(pe)<0.5`，4 条 `sdf(pe)<0.4` → R2 边界不连续真实存在但不是 -1009 的主因。
  - `-1008` 类（11 条，iters=500，evals 中位 573）：INIT OBS 占比中位 **0.485**（0.0007–0.696），全部 11 条 INIT 有 penalized 采样点（max_pen 最大 0.218），INIT A 占比中位 0.000；FINAL OBS>0 全部 11 条（OBS 中位 2.46，max_pen 最大 0.097），4 条 `s_end≤0.35`，10/11 条 `sdf(pe)<0.4` → **R1/R5 双重膨胀与 fallback 端点落在惩罚区**主导（终点 v=a=0 固定在惩罚区，惩罚不可消除），收敛慢/梯度大（FINAL \|gq\| 中位 201、最大 2653）。
  - 初步判断：R1/R5 解释 -1008 簇；-1009 簇的失败发生在近最优、惩罚近零处，更像 R2/R3 非光滑（SDF 双线性梯度折线、边界跳变）+ 初值病态（R4）下的线搜索触发；需 replay 实验确认。
- **离线回放已完成**（2026-12-29，`out/logs/e3_diag_replay.log`，38 条失败状态 × base / E-a / E-b / E-d / E-e，后检查 E-c 由各实验的 `chk` 列统计）：
  - 命令：`final_ws/build/explore_eval/e3_diag replay out/e3_diag/fail_cases > out/logs/e3_diag_replay.log`。
  - **base 完全复现**：38/38 的 ret 与 cost 与落盘一致（base_reproduce_mismatch=0；ret 分布 `{-1009:27, -1008:11}`）。
  - 汇总（"可接受"= 后检查在规划地图上通过，0.01 s 采样，碰撞=0 且 v≤2.1、a≤5.25）：

    | 实验 | 改动 | 收敛 | 非收敛 | 可接受（后检查通过） | ret 分布 | 备注 |
    |---|---|---|---|---|---|---|
    | base | 现状 | 0 | 38 | **31/38** | -1009:27, -1008:11 | 后检查通过：-1009 簇 20/27，-1008 簇 11/11；E-c=按后检查接受非收敛解 |
    | E-a | 优化器障碍=未膨胀原始图（后检查仍规划图） | 18（12 过/6 后检查失败） | 20（18 过） | 30/38 | -1009:20, 1:18 | -1009 簇 23/27；-1008 簇 11/11 收敛但 4 条后检查碰撞（6–232 采样），均在底边（pe=(16.61,0.205) 与 (14.21,0.61)）→ 仅改几何语义会引入后检查碰撞 |
    | E-b | 规划图 + 连续边界障碍项（boundary_obstacle） | 27（全过） | 11（全过） | **38/38** | -1008:11, 1:27 | 所有 -1009 27/27 可接受；收敛明显变快（iters 112–254，evals 中位 212 vs base 145 但非收敛 500 iter 的 evals~600） |
    | E-d | max_linesearch=256 | 0 | 38 | 31/38 | -1009:27, -1008:11 | 与 base **逐案 ret/cost/iters 完全相同**（仅 evals 增多，中位 145→337）→ 线搜索次数上限不是瓶颈 |
    | E-e | 三次 Hermite 初值（起点 v，终点 v=0） | 8（全过） | 30（全过） | **38/38** | -1009:24, -1008:6, 1:8 | base 后检查失败的 7 条（fail_8/9、12–15、23）全部通过 |

  - 结论：38 条失败都**不是几何不可行**（后检查可接受率高），而是 L-BFGS 线搜索在非光滑代价（地图边界 SDF 跳变 + 双线性 SDF 折线）与病态初值（起点非零 v/a）下中止；对初值和边界连续性极敏感。`max_linesearch` 增大无任何改善（E-d=base）。E-b（边界连续，38/38）与 E-e（Hermite 初值，38/38）各自即可消除全部后检查失败；E-c（任何 ret 都以后检查为准）单独为 31/38；E-a（R1 未膨胀图）单独 30/38 且引入 4 条底边后检查碰撞（未膨胀图 + d_safe=0.4 与离散膨胀图存在半格错位，且边界跳变仍在）。
  - 待用户确认修复方案（见「下次入口」/聊天汇报），确认前**不改生产行为**。
- 完整排查材料（发给另一模型用）：`/home/wuyuxuan/桌面/E3_MincoMpc_nofrontier超时问题_排查材料.md`；外部结论：`/home/wuyuxuan/桌面/E3排查结论.md`。

### E3 可视化：RViz 回放（2026-12-29，用户要求）

- 新增 `final_ws/src/explore_ros/`（ament_cmake；此前 E3 决定"暂不加 explore_ros"，本次按用户要求只加**仅回放显示**的节点，不参与规划/控制，E2/E3 行为不变）：
  - `src/e3_replay_rviz.cpp`（自行实现）：读取保存的运行目录（`config.json` + `log.csv`，如 `out/smoke_runs/e3_seed1`），按 `speed`（默认 2.0×，可 `speed:=1.0`）循环回放；每 0.1 s 墙钟更新，按日志时间插值实际位姿。已知地图由回放重建：对 `log.csv` 中 `replan=1` 的每一行（170 次）按日志位置调用 `Simulator::scan()` + `KnownMap::refresh_planning()`（只用规划器同一传感器接口，不读真值）；回放结束已知自由 4189 / 已知障碍 263，与 `metrics.json` 一致。
  - 发布话题：`/e3/map`（nav_msgs/OccupancyGrid，三态已知地图：-1 未知/0 自由/100 障碍，transient_local）、`/e3/trajectory`（nav_msgs/Path，日志实际轨迹）、`/e3/robot_markers`（MarkerArray：青球=机器人、白箭头=速度航向、橙球=MPC 参考点）、`/e3/events`（MarkerArray：绿=起点、红=终点、橙=plan_failure、紫=target_lost、黄=path_conflict）、`/e3/status`（TEXT marker：tag/seed/density、t、cov/aux、speed、target L、trigger、s_rem、clearance(真值评价列)）。
  - `launch/e3_replay_rviz.launch.py`（参数 `run_dir`、`speed`、`loop`）+ `rviz/e3_seed1.rviz`（俯视：Pitch≈90°、Yaw=-1.5708、Distance 23、焦点 (10,5,0)；Map/Path/MarkerArray/Marker 显示）。
  - 运行：`cd /work/wuyuxuan/final && source /opt/ros/humble/setup.bash && source final_ws/install/setup.bash && ros2 launch explore_ros e3_replay_rviz.launch.py`（默认 2× 循环；`speed:=1.0 loop:=false` 单次）。
  - 已用桌面 `DISPLAY=:2` 实测：RViz2 正常渲染并循环回放；本机 OpenGL 驱动对 Map 显示着色器有一条 `indexed_8bit_image` GLSL 告警（地图渲染正常）。
  - 说明：log.csv 不含全局 A* 路径与局部 MINCO 轨迹点，因此画面只有实际轨迹与当前 MPC 参考点；地图为机器人观测重建，不含真值。

### E3 修复、崩溃排查与完整 12 任务（2026-12-29，用户确认后执行）

- 用户确认（全部按建议）：① R2 边界连续项默认开启 + T2；② 非收敛解按 0.01 s 后检查接受并记 `nonconverged_accepted`；③ 不加 Hermite 初值（R4）；④ R1 不改（优化器 SDF 仍用规划地图、端点净空仍用规划地图）；⑤ R3/R6 不改；⑥ 失败处理；⑦ seed1 标准+nofrontier 验证。
- 代码修改（`explore_core` / `explore_eval` / `explore_ros`；E2 SimpleFollower 不变）：
  - `sdf.hpp/.cpp`：`boundary_obstacle_` 默认 **true**（图内 SDF 与到边界距离取 min，与图外 `-dist` 连续）；`minco_cost.hpp`：`CostWeights.boundary_obstacle` 默认 **true**。
  - `explore_loop.hpp/.cpp`：非收敛解不再直接判失败，统一建轨迹并做 0.01 s 后检查，通过即接受（`ret<0` 计入 `nonconverged_accepted`）；`!local_ok` 清 `have_path/target_rep_cell/target_cluster/target_L/arrived_latch`；删 `consecutive_plan_fail` 死代码；`MincoMpcParams.plan_fail_budget=3`（E3 默认）；`E3_DEBUG` 输出加 `[tag]` 前缀（tag=log.csv 父目录名）。
  - `goal_selector.hpp/.cpp`：`GoalSelectorParams.max_plan_failures_per_frontier`（默认 0=关闭，E1/E2 行为不变；E3 时 `run_exploration` 写入 3）；`report_plan_failure` 按簇重叠累计失败次数，达预算后加入永久 unplannable（黑名单历史记 `reason="unplannable"`、`expires=inf`）；`select()` 先判 unplannable 再判临时黑名单，跳过并计 `unplannable_skipped`；仅剩不可规划前沿时 `explore_loop` 判 `outcome=plan_failures`（非 `no_frontier`）。
  - `optimizer.cpp`：`resample_path` 去重连续重合点（防零长段）。
  - `traj_check.cpp`：退化轨迹（total 非有限/≤0/>1e4 s、p 非有限、v/a 非有限）判后检查失败。
  - `e3_check.cpp`：T1 期望加入边界项；新增 **T2**（合成 20×10 m 图四边界 0.02 m 步扫描；ON max step 0.02 m vs OFF 9.82 m；写 gate 行并计入退出码）；csv/json/stdout 增加 `nonconverged_accepted`；config.json 记录 `boundary_obstacle`、`plan_fail_budget_per_frontier`。
  - `explore_ros`：回放默认 `run_dir` 改为 `out/runs/e3_seed1`（launch/cpp/注释）。
- **第一次完整 12 任务崩溃（如实记录）**：`--jobs 12` 约 3.5 min 后 SIGSEGV（exit 139）。gdb 复现（`out/logs/e3_crash_gdb.log`）：线程在 `Sdf::query` ← `MincoCost::evaluate` ← `lbfgs::line_search_lewisoverton`，line search 试验点出现非有限坐标（NaN/溢出），NaN 进入 SDF 整数索引越界。健壮性修复（不改算法/参数）：`Sdf::query` 对非有限坐标返回 `d=-1e6`、梯度 0；`explore_loop` 在构建轨迹前拒绝非有限/超大（>1e4 s）优化结果（计 `traj_check_failures`，按重试流程）；`traj_check` 退化保护。修复后重建，seed1 与完整 12 任务均正常。
- E2 行为不变验证：修复后重跑 `e2_check`，12 次运行除墙钟 `replan_ms` 外所有确定性字段与 `out/e2/e2_summary.csv` 完全一致（`out/logs/smoke_e2_after_fix.log`）。
- seed1 验证（修复后，`out/logs/smoke_e3_fix.log`，与完整结果逐项一致）：标准 `coverage_threshold` success=yes t=49.5 s cov=0.9557 碰撞 0；nofrontier `no_frontier` success=yes t=82.0 s cov=0.9966 碰撞 0（修复前为 300 s timeout）。
- 清理：删除 `grad_probe.cpp`、`e3_diag.cpp` 及 CMake target、`out/smoke_e3/`、`out/smoke_runs/`、`out/smoke_runs_e2/`、`out/smoke_e2/`、`out/e3_diag/`（回放结论保留 `out/logs/e3_diag_replay.log`）；保留 `out/logs/e3_crash_gdb.log`。
- **完整 E3 12 任务（`out/logs/e3_check.log`，jobs=12，wall=574.2 s）**：全部 12 次 success=yes、碰撞 0；6 标准均 `coverage_threshold`，6 nofrontier 均 `no_frontier`（无 timeout、无 plan_failures）。
  - 标准 seed1–6：t_cov=49.5/80/70/86/48.5/36 s（E2: 115/121/158/124/129/103.5），cov=0.9557/0.9549/0.9608/0.9512/0.9550/0.9510，距离 44.2/47.4/48.3/49.8/44.4/31.4 m，min_clearance 0.495–0.528 m（E2 0.374–0.422），max_speed 1.60–1.92 m/s（E2 1.96–2.15），replans 100/161/141/173/98/73，switches 13/24/13/21/20/13，blacklist 1/6/1/3/0/0，traj_plans 99/100/140/172/97/72，minco_opt_fail 6/7/17/44/2/3，nonconv_acc 2/3/14/44/2/3，check_fail 4/24/3/0/0/0（seed2 为速度超限 24 次，×10 重试后均通过），minco_ms_mean 1.0–2.1 s，mpc_ms_mean 29–34 ms，track_rmse 0.014–0.018 m，traj_min_truth_clr 0.263–0.445 m。
  - nofrontier seed1–6：t_end=82/103/121.5/137.5/103/87.5 s（E2 140–220 s），cov=0.9966/0.9975/0.9998/0.9984/0.9982/0.9944（aux 均 1.0000），距离 65.1–88.8 m，全部 `no_frontier`。
  - 门控：G1 PASS（traj_plans=1889，规划图/真值碰撞采样均 0，最小真值间距 0.199 m）、G2 PASS（replay_bad=0，mpc_solves=20102，max|u|=5.0）、G3 PASS（rows=6，missing_E2=0，invalid=0）、T1 PASS（3.55e-15）、T2 PASS（0.02 vs 9.82 m）。
- 结果文件：`out/e3/{e3_summary.csv,e3_gates.csv,e3_compare_E2.csv}`、`out/runs/e3_seed{1..6}[_nofrontier]/{config.json,log.csv,metrics.json,coverage.svg,final_map.svg}`、`out/logs/e3_check.log`。

## E4：批量实验（2026-12-29，用户确认后执行）

- 用户确认（全部按建议）：① 参数扫描二选一选 **v_max 1/2/3**（不选 R_sense 2.5/4/6）；② 重复一致性重跑 2 次（主配置 seed1 + λ=0 seed1）；③ 均值±样本标准差（n−1）、失败运行按实际记录值计入并标 outcome；④ E3 的 6 次 nofrontier 作为补充行进 `out/summary.csv`（不参与主表）。实验矩阵：主实验 6 次（复用 E3）+ λ=0 6 次 + v_max=1/3 各 6 次 + 重复 2 次，共 20 次新运行；全程 MINCO+MPC，其余参数与 E3 已确认值完全相同（不调参）。
- 新增工具（不改 E3/E2 算法与参数）：
  - `explore_eval/e4_batch.cpp`：单运行，命令行读配置（`--tag --seed --lambda --v-max --r-sense --num-rays --coverage-threshold --timeout --runs`）；JSON/SVG 写出与 Plant 回放检查复制自 `e3_check.cpp`（同格式）；写 `out/runs/<tag>/{config.json,log.csv,metrics.json,coverage.svg,final_map.svg}`。`explore_eval/CMakeLists.txt` 加 target；`./build.sh` 通过。
  - `tools/e4_run.py`：20 次新运行，进程级并行 `-j 12`，日志 `out/logs/e4_batch.log`（20/20 exit 0，wall=636.3 s；单运行墙钟 107–437 s）。
  - `tools/e4_summary.py`：读 32 个运行生成 `out/summary.csv`（32 行×55 列）与 `out/tables/{main,compare_lambda,sweep_vmax,repeat_consistency,nofrontier_supplementary}.{csv,md,tex}`；检查写 `out/e4/e4_checks.csv`；stdout 存 `out/logs/e4_summary_stdout.log`。
- **E4 检查 6/6 PASS**（`out/e4/e4_checks.csv`）：runs 完整（32/32，5 文件齐全）；E3 主运行配置（去 tag/seed/density）与主配置逐字段一致；20 个 E4 运行配置均只在设计字段（λ 或 v_max）上不同；全部 runs `valid=1`（replans>0、触发计数和=replans、end_time>0、coverage∈[0,1]、replay_bad=0）；两组重复 **IDENTICAL**（metrics 46 个确定性字段 0 差异；log.csv 991/991 行、20811 格与 1701/1701 行、35721 格逐格 0 差异，max_abs_diff=0；仅排除墙钟耗时字段 `replan_ms_*`、`minco_ms_*`、`mpc_ms_*` 与 log 的 `replan_ms` 列）。
- **主实验（λ=0.5，复用 E3 6 种子）**：6/6 `coverage_threshold`、success=6/6、碰撞 0；coverage 0.9548±0.0036；t_cov 61.7±19.9 s；distance 44.2±6.7 m；min_clearance 0.516±0.012 m；replans 124.3±39.8；switches 17.3±4.9；blacklist 1.8±2.3；max_speed 1.70±0.13 m/s（逐种子见 `out/tables/main.md`）。
- **对比 λ=0（6 种子）**：6/6 `coverage_threshold`、success=6/6、碰撞 0；coverage 0.9544±0.0046；t_cov 74.8±7.4 s；distance 49.4±4.8 m；min_clearance 0.536±0.017 m；replans 150.7±14.8；switches 25.7±2.7；blacklist 3.2±2.6；max_speed 1.71±0.15 m/s。逐种子：λ=0.5 在 5/6 种子更快（例外 seed4：λ=0.5 86.0 s vs λ=0 69.0 s）；均值上 λ=0.5 壁钟短约 13 s、距离短约 5 m、切换少约 8 次，但 λ=0.5 的 t_cov 标准差大（19.9 vs 7.4）、样本仅 6、区间重叠，仅作描述性比较，不作显著性结论（见下「结论支持情况」）。
- **参数扫描 v_max=1/2/3（各 6 种子）**：18/18 success、碰撞 0、无超时/失败。均值：t_cov 73.9±29.6 / 61.7±19.9 / 48.2±12.7 s；distance 46.8±14.2 / 44.2±6.7 / 41.2±5.5 m；replans 148.8±59.1 / 124.3±39.8 / 97.3±25.4；switches 17.3±3.6 / 17.3±4.9 / 15.0±3.9；min_clearance 0.540±0.018 / 0.516±0.012 / 0.529±0.024 m；实际 max_speed 0.97±0.00 / 1.70±0.13 / 1.72±0.21 m/s。注意：v_max=3 时实际最大速度仅 1.58–2.14 m/s（从未接近 3；seed6 与 v_max=2 逐项相同），说明在本配置下 v_max≥2 多数时候不紧；v_max=1 的 seed3 明显偏慢（131 s、75.2 m，为均值拉高者）。任何 v_max 下均无碰撞/卡住 → “制动距离相对量程”的假设在本次结果里没有被触发（无碰撞案例），只能如实说明。
- **补充（E3 nofrontier 阈值 2.0，6 种子）**：全部 `no_frontier`、碰撞 0；coverage 0.9975±0.0018；end_time 105.8±20.8 s；distance 78.7±9.6 m；min_clearance 0.515±0.011 m（`out/tables/nofrontier_supplementary.md`）。
- **结论支持情况（E4 汇报要点，仅事实）**：有数据支持——(a) 主实验 6/6 达成 0.95 覆盖率、全程 0 碰撞、0 失败；(b) 同一配置重复运行完全确定性（两组 IDENTICAL，含 E3 复用有效性）；(c) v_max 增大时平均用时与重规划次数单调下降（均值意义），各档均 0 碰撞。仅有描述性倾向、不能下统计结论——λ=0.5 vs λ=0 的用时/距离/切换差异（n=6、标准差大且 seed4 反向）。出乎预期/值得写——v_max=3 的实际速度从未超过 2.14 m/s（上界不紧）；v_max=1 的 seed3 用时 131 s 明显偏离其他种子；λ=0.5 的最小净空略小于 λ=0（0.516 vs 0.536 m）。
- 产物：`out/runs/e4_lambda0_seed{1..6}`、`out/runs/e4_vmax{1,3}_seed{1..6}`、`out/runs/e4_repeat_seed1`、`out/runs/e4_repeat_lambda0_seed1`；`out/summary.csv`；`out/tables/*`；`out/e4/e4_checks.csv`；`out/logs/e4_batch.log`、`out/logs/e4_summary_stdout.log`。

## E5：出图与材料审计（2026-12-29，用户确认继续并「尽可能记录过程」）

- 过程记录（按顺序）：
  1. 读 `docs/final_requirements.md`、`explore_eval/e3_check.cpp`/`explore_ros/src/e3_replay_rviz.cpp`、`frontier.hpp`、`explore_loop.cpp` 主循环，确认出图数据通路；确认系统 `/usr/bin/python3` 有 matplotlib 3.5.1（conda python3 无），曲线图用系统 python。
  2. 两处**只增不改**的代码钩子（均未改 E3/E2 算法与参数）：
     - `simulator.hpp/.cpp` 增 `Simulator::truth_obstacle_outline()`：仅评价/绘图的真值障碍边界线段（真值栅格仍私有，规划器不调用）。
     - `explore_loop.cpp` 增只读快照导出（`E5_SNAP_DIR` + `E5_SNAP_TIMES` 环境变量开启；不设时不执行任何操作）：在请求时刻的首个控制步（重规划之后）写 `snap_<k>.txt`：已知地图三态、前沿簇（`detect_frontiers`，与选择器同检测器）、当前目标（`target_cluster`/`target_L`/`target_rep_cell`）、全局 A* 路径、局部 MINCO 轨迹 0.02 s 采样（自 `t_rel` 到 `traj_T`）、机器人位姿。
  3. 新增 `explore_eval/e5_figs.cpp`（target `e5_figs`）：读快照 + `config.json` + `log.csv` + 真值轮廓，手写矢量 SVG 快照图（三态地图矩形、真值轮廓红线、前沿簇+选中簇+星标代表点、A* 橙虚线、局部 MINCO 紫线、已飞轨迹蓝线、起点、机器人+传感圆，坐标轴 x/y [m]、三行图例、标题含 seed/density/t/coverage/参数）。图例首版按字符宽度估算会超出 1100 px 画布，改为 3 行后经脚本检查 0 越界。
  4. 新增 `tools/e5_curves.py`（系统 python + matplotlib）：`e5_coverage_lambda.{svg,pdf}`、`e5_state_seed1.{svg,pdf}`、`e5_coverage_vmax.{svg,pdf}`。新增 `tools/e5_audit.py`：矢量/完整性检查。
  5. 构建 `./build.sh` 通过（修掉一处 unused-variable 警告）。`/tmp` 极短冒烟（阈值 2.0、超时 5 s，快照 1/2.5 s）通过：快照文件、e5_figs 输出正常，`/tmp` 目录已删除。
  6. **确定性验证（两次临时运行）**：`e5_detcheck`（不设环境变量）与 `e5_snaprun`（`E5_SNAP_DIR=out/e5/snaps/e3_seed1 E5_SNAP_TIMES=4,12,24,40`）并行运行 seed1（各 wall≈166.6 s）。与 `e3_seed1` 比对（`out/logs/e5_det.log`）：metrics 46 个确定性字段 0 差异；log.csv 991 行 × 20811 格逐格 0 差异，max_abs_diff=0；config（去 tag）一致 → 两次均 **IDENTICAL**（仅排除墙钟字段 `replan_ms_*`、`minco_ms_*`、`mpc_ms_*` 与 log 的 `replan_ms` 列）。临时运行目录 `out/runs/e5_detcheck`、`out/runs/e5_snaprun` 已删除，日志保留 `out/logs/{e5_snaprun.log,e5_detcheck.log,e5_det.log}`。
  7. 正式快照：`out/e5/snaps/e3_seed1/snap_0..3.txt`（t=4/12/24/40 s，均为 `T_replan` 整数倍故 t_rel=0）。四张快照：coverage 0.1756/0.4767/0.7333/0.7920；前沿簇数 2/5/9/6；选中簇 id 0/2/2/1（均在当刻 `detect_frontiers` 簇 id 列表中）；A* 路径 20/16/23/12 点；局部轨迹 301/179/133/261 点。
  8. 生成图：`out/figs/e5_snapshot_seed1_t{4.0,12.0,24.0,40.0}.svg`（45.9–80.4 KB）；`e5_coverage_lambda.{svg,pdf}`、`e5_state_seed1.{svg,pdf}`（RMSE 0.0182 m，max 0.0589 m）、`e5_coverage_vmax.{svg,pdf}`。快照 SVG 画布 1100×726，几何与文本坐标 0 越界。
  9. 审计：`python3 tools/e5_audit.py` → `out/e5/e5_checks.csv` **27/27 PASS**（10 个必需图存在；SVG 无 `<image>`/base64；曲线 PDF 无栅格图像 XObject；5 组表 ×{csv,md,tex}=15 文件；`out/summary.csv` 32 行；失败案例图项记录为不适用）。
  10. 文档：`docs/e5_audit.md`（复现命令、图清单、矢量检查、`final_requirements.md` 逐条覆盖矩阵、失败图说明）；`docs/report_materials.md`（参数表、指标定义、重规划触发条件、自己完成的工作清单、来源清单、结果/图表清单、局限与改进 10 条、报告三部分→材料索引）；更新 `docs/params.md` §E5、`docs/provenance.md` E5。
- 无失败运行（E3 12 次 + E4 新 20 次全部 success、碰撞 0）→ task_spec 第 7 节失败案例图不适用（已记入 `out/e5/e5_checks.csv`）。
- 产物：`out/figs/e5_*`（10 文件）、`out/e5/snaps/e3_seed1/snap_0..3.txt`、`out/e5/e5_checks.csv`、`out/logs/{e5_snaprun.log,e5_detcheck.log,e5_det.log}`、`docs/{e5_audit.md,report_materials.md}`；代码 `explore_eval/src/e5_figs.cpp`、`tools/{e5_curves.py,e5_audit.py}`。

## 下次入口（清空对话后的新会话先读）

- 当前进度：**E0–E5 全部完成并验证通过**（E2 存档 `out/milestone_E2/`；E3 `out/e3/`；E4 `out/summary.csv`、`out/tables/*`、`out/e4/e4_checks.csv` 6/6 PASS；E5 `out/figs/e5_*`、`out/e5/e5_checks.csv` 27/27 PASS、`docs/e5_audit.md`、`docs/report_materials.md`）。剩余：作者按 `docs/report_materials.md`/`docs/e5_audit.md` 写 ≤3 页报告正文与核对文献细节（按约定不代写）。
- 先读：`CLAUDE.md`「当前进度」→ `docs/work_log.md` 末尾两节（E5 与本节）→ `docs/report_materials.md` → `docs/e5_audit.md` → `docs/params.md` / `docs/provenance.md`。
- 构建/运行：`source /opt/ros/humble/setup.bash && export PATH=/usr/bin:$PATH && cd /work/wuyuxuan/final/final_ws && ./build.sh`；E4 批量 `python3 tools/e4_run.py -j 12`；汇总 `python3 tools/e4_summary.py`；E5 曲线 `/usr/bin/python3 tools/e5_curves.py`；E5 审计 `python3 tools/e5_audit.py`；快照 `E5_SNAP_DIR=out/e5/snaps/e3_seed1 E5_SNAP_TIMES=4,12,24,40 e4_batch --tag e5_snaprun --seed 1 --runs out/runs` 后 `e5_figs --run out/runs/e3_seed1 --snaps out/e5/snaps/e3_seed1 --out out/figs --prefix e5_snapshot_seed1`（快照运行目录可改名/删除，快照文件独立保存）；RViz 回放默认读取 `out/runs/e3_seed1`。
- 约束不变：真值只在 `Simulator` 内部（`truth_obstacle_outline` 仅评价/绘图）；一次一步、汇报后停；不写报告正文；不调参凑结果；图矢量 PDF/SVG；`reference/` 只读；复用须登记 provenance。
