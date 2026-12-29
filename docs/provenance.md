# 来源登记（Provenance）

本文件登记本项目复用的开源代码与自有作业代码，以及"自己完成的工作"清单（task_spec 第 8 节：由 Claude Code 维护）。
每处复制文件在文件头有来源注释。

## 作业1 / 作业2 代码复用（本人前序作业）

- 来源：`reference/hw2` → `/work/wuyuxuan/hw2`（git commit `a836cdf`）
- 说明：作业1 `hw1/hw1.py`；作业2 C++ `hw2_ws/src/hw2_core/`（其中 MINCO 部分复用 GCOPTER，见下）。

### E0 已复制文件（`final_ws/src/explore_core/`）

| 本项目文件 | 来源文件（hw2） | 改动 |
|---|---|---|
| `include/explore_core/grid_map.hpp` / `src/grid_map.cpp` | `hw2_ws/src/hw2_core/include/hw2_core/grid_map.hpp` / `src/grid_map.cpp`（源自 `hw1/hw1.py` 15–54） | 命名空间 `hw2` → `explore`；include 路径 `hw2_core/` → `explore_core/`；加来源头注释；算法未改 |
| `include/explore_core/random_state.hpp` / `src/random_state.cpp` | `hw2_core/.../random_state.*` | 同上（命名空间/include/注释），算法未改（逐位复刻 numpy `RandomState`） |
| `include/explore_core/astar.hpp` / `src/astar.cpp` | `hw2_core/.../astar.*`（源自 `hw1/hw1.py` 61–100） | 同上，算法未改 |
| `include/explore_core/path_utils.hpp` / `src/path_utils.cpp` | `hw2_core/.../path_utils.*`（源自 `hw1/hw1.py` 199–223） | 同上，算法未改 |
| `include/explore_core/map_generator.hpp` / `src/map_generator.cpp` | `hw2_core/.../map_generator.*`（源自 `hw1/hw1.py` 107–192） | 同上，算法未改 |

### E3 已复制文件（`final_ws/src/explore_core/`，2026-12-28）

| 本项目文件 | 来源文件（hw2） | 改动 |
|---|---|---|
| `include/gcopter/{trajectory,root_finder,minco,lbfgs}.hpp` | `hw2_core/include/gcopter/*.hpp`（GCOPTER commit `e0444f6d47b84f972ced91746b05feb36ce1fd4f`，MIT） | 逐字复制，仅加来源头注释 |
| `include/explore_core/minco_s3.hpp` / `src/minco_s3.cpp` | `hw2_core/.../minco_s3.*` | 命名空间/ include 改动；**E3 扩展**：新增 `build(waypoints, times, headPVA, tailPVA)` 支持起点非零 v、a（原 2 参重载等价于零端点） |
| `include/explore_core/sdf.hpp` / `src/sdf.cpp` | `hw2_core/.../sdf.*` | 命名空间/ include 改动；**E3 改动**：①`build()` 由 O(N²) 暴力 EDT 改为精确可分离平方距离变换（Felzenszwalb–Huttenlocher，结果逐格相同，e3_check T1 验证）；②`query()` 对地图外点返回负距离（到地图边界距离取负、梯度指向图内），与原实现的 clamp 行为不同，以与后检查把图外算碰撞一致；③（2026-12-29 R2 修复）图内默认再与到地图边界距离取 min，使边界两侧连续（`boundary_obstacle_` 默认 true，setter 仅诊断对比用）；④非有限坐标按障碍处理（d=-1e6、梯度 0），防 NaN 索引越界 |
| `include/explore_core/minco_cost.hpp` / `src/minco_cost.cpp` | `hw2_core/.../minco_cost.*` | 命名空间/ include 改动；**E3 扩展**：`setup()` 增加可选起点/终点速度、加速度（默认 0），写入 headPVA/tailPVA 的第 2/3 列（hw2 原为 0）；梯度公式未改（有限差分已验证含非零端点时正确）；`CostWeights.boundary_obstacle` 默认 true（2026-12-29 R2） |
| `include/explore_core/optimizer.hpp` / `src/optimizer.cpp` | `hw2_core/.../optimizer.*` | 命名空间/ include 改动；**E3 扩展**：`optimize_minco()` 增加可选起点/终点 v、a 参数（默认 0），`OptResult` 增 `head_pva/tail_pva` 字段；`resample_path()` 去重连续重合点（2026-12-29） |
| `include/explore_core/traj_check.hpp` / `src/traj_check.cpp` | `hw2_core/.../traj_check.*` | 命名空间/ include 改动；E3 健壮性（2026-12-29）：退化轨迹（total 非有限/≤0/>1e4 s、p/v/a 非有限）判后检查失败 |
| `include/explore_core/mpc.hpp` / `src/mpc.cpp` | `hw2_core/.../mpc.*` | 命名空间/ include 改动，算法未改（`u_max` 由调用方参数设为 5.0，头文件默认仍 8.0） |

注意：hw2 `closed_loop.*` 未复制（E3 闭环自行实现于 `explore_loop.cpp`）。

### 计划在后续阶段复用

- `closed_loop` 等（无需再复用）；E4/E5 暂无新复用计划。

## 本项目自己完成的工作（task_spec 第 8 节）

- E0（2026-12-28）：
  - `simulator.hpp/.cpp`：真值隔离的 `Simulator`（真值栅格为私有成员）、360° 2D 激光射线投射（Amanatides–Woo DDA + 角点保守处理）、稠密采样对比接口、指标聚合方法。
  - `known_map.hpp/.cpp`：三态栅格（未知/自由/占据）、观测更新规则与冲突断言、规划地图（仅膨胀已知占据、未知不可通行）。
  - `explore_eval/src/e0_check.cpp`：E0 四个验证门与数字报告。
- E1（2026-12-28）：
  - `frontier.hpp/.cpp`：前沿栅格定义（FREE + 8 邻域含 UNKNOWN，越界不计）、可达性掩码（复用 `astar` 的 `diagonal_ok` 保证与 A* 连通性一致）、可达前沿 8 连通聚类、`min_frontier_size` 过滤、代表点（离质心最近、行优先平局）、信息增益占位（`R_sense` 圆内 UNKNOWN 格心计数）。复用 `explore::diagonal_ok` / `GridMap::is_free`（hw1/hw2 astar），未改其代码。
  - `goal_selector.hpp/.cpp`：候选归一化（`L̃=L/max L`、`G̃=G/max G`、`J=L̃−λ·G̃`，`J'=J+λ`）、目标选择与 20% 滞回、按簇重叠跟踪上一轮目标、`T_stuck` 无进展检测、临时黑名单（30 s，记录时间/原因/位置/簇大小/到期）、`report_plan_failure` 接口、切换/黑名单计数。
  - `explore_eval/src/e1_check.cpp`：E1 四个验证门（独立参考聚类对照、代表点可通行+A*可达、λ=0 选最近/λ=0.5 选最小 J/信息增益对照、合成场景不可达前沿过滤）、附加检查 T1–T4（min_size 过滤、滞回规则、stuck/黑名单生命周期、规划失败拉黑）、固定部分已知地图的 SVG 快照（矢量，栅格用矩形绘制，无 imshow）。
- E2（2026-12-28）：
  - `plant.hpp/.cpp`（复制自 hw2 `hw2_core/include/hw2_core/plant.hpp`、`src/plant.cpp`）：仅命名空间 `hw2`→`explore`、include 路径与来源头注释；被控模型算法未改（`k_drag=0.5, tau_lag=0.1, dt_sub=0.001`，半隐式 Euler 子步）。
  - `simulator.hpp/.cpp` 增补（评价指标用聚合方法，真值仍为私有成员）：`coverage_counts`（已知自由数、真值未膨胀 8 连通可达自由分母、膨胀后可达自由分母与辅助分子）、`truth_occupied_at`（轨迹采样点是否落入真值障碍格）、`min_distance_to_truth_obstacle`（点到真值障碍格矩形最小距离）。
  - `known_map.hpp/.cpp` 增补 `clearance(x,y,max_dist)`：到规划地图不可通行格矩形/地图边界的距离（仅用规划地图，供 E2 跟随器限速）。
  - `explore_loop.hpp/.cpp`：滚动闭环框架（周期+事件触发重规划、重规划时扫描→refresh_planning→选目标→A*、简单路径跟随器产生加速度指令、`Plant::step` 积分实际状态、终止判定、指标与逐周期日志）；自行实现，未复用其他外部代码（仅调用已复用的 `astar`/`Plant`/`GoalSelector` 等）。
  - `explore_eval/src/e2_check.cpp`：E2 验证门（无前沿终止、真值碰撞=0、滚动记录完整与 Plant 积分复现 replay 检查）、运行归档（config.json/log.csv/metrics.json）、覆盖率曲线与最终地图+轨迹 SVG（矢量，栅格为矩形）。
  - 里程碑存档：`out/milestone_E2/`（源码/文档/结果快照 + README）。
- E3（2026-12-28 起；2026-12-29 完成并验证通过）：
  - `simulator.hpp/.cpp` 增补 `trajectory_truth_stats(points)`（真值保持私有；仅评价用：碰撞采样点计数 + 最小间距）。
  - `explore_loop.hpp/.cpp` 增补 MINCO+MPC 控制器（`ControllerType::MincoMpc`，默认仍 `SimpleFollower` 不影响 E2）：局部轨迹截取（L_horizon=3 m、终点净空回退/最大净空回退、剩余≤reach_tol 视为到达）、MINCO 优化（起点=实际 p,v,a，终点 v=a=0）+ 0.01 s 后检查（规划地图碰撞=0 且 v/a 限值 +5% 容差；**2026-12-29 起任何优化返回码都以后检查判定，非收敛通过即接受并计 `nonconverged_accepted`**）+ 障碍权×10 重试（≤3 次）→ 失败 `report_plan_failure`、MPC 按实际时间取参考（只施第一控制量，`u_max=5.0`，无有效轨迹时悬停保持）、`traj_end` 事件、`plan_failures` 终结改为连续 5 次重规划无可行解（失败后先悬停再试）或仅剩永久不可规划前沿、E3 统计字段与 log 末尾 4 列（refx,refy,t_rel,traj_T）、`E3_DEBUG` 环境变量诊断输出（2026-12-29 起带 `[tag]` 前缀）；2026-12-29 另增：`!local_ok` 清 `have_path` 等旧计划、删 `consecutive_plan_fail` 死代码、`MincoMpcParams.plan_fail_budget=3`、构建轨迹前拒绝非有限/超大优化输出（计 `traj_check_failures`，走重试）。
  - `goal_selector.hpp/.cpp`（E1 自有代码的 E3 增补，2026-12-29）：`GoalSelectorParams.max_plan_failures_per_frontier`（默认 0 关闭，E1/E2 不变）；`report_plan_failure` 按簇重叠累计失败次数，达预算后永久 unplannable（`reason="unplannable"`、`expires=inf`）；`select()` 先跳过 unplannable 并计 `unplannable_skipped`。
  - `explore_eval/src/e3_check.cpp`（自行实现）：12 任务线程并行；G1 局部轨迹规划地图/真值碰撞=0、G2 Plant 重积分复现+u 盒约束、G3 6 种子 E2/E3 对比表、T1 SDF 快速 EDT 与暴力一致（含边界连续项期望）、**T2 SDF 边界连续性**（2026-12-29）；输出 `out/runs/e3_*`、`out/e3/{e3_summary.csv,e3_gates.csv,e3_compare_E2.csv}`、每运行 config/metrics/coverage.svg/final_map.svg（csv/json 含 `nonconverged_accepted`）。
  - 临时诊断工具 `grad_probe.cpp`、`e3_diag.cpp`（曾用于梯度有限差分验证与失败状态离线回放；2026-12-29 收尾时已删除，回放结论保留 `out/logs/e3_diag_replay.log`）。
  - `explore_core/CMakeLists.txt`、`explore_eval/CMakeLists.txt`：加入上述源文件与 e3_check。
  - **E3 诊断扩展（2026-12-28；2026-12-29 起边界连续项转为生产默认，其余仅诊断）**：
    - `sdf.hpp/.cpp`：新增 `set_boundary_obstacle(bool)` / `boundary_obstacle_`（原诊断默认 false；2026-12-29 起**默认 true** 为生产行为，setter 仅诊断对比用）。
    - `minco_cost.hpp/.cpp`：`CostWeights.boundary_obstacle`（原默认 false；2026-12-29 起**默认 true**，`setup()` 传给 SDF）；新增 `MincoCostDiag`（E/T/OBS/V/A 代价分项、采样/惩罚点计数、max_pen、min_sdf）；`evaluate()` 增可选 `MincoCostDiag* diag = nullptr`（分项单独累加，不改变原总代价与梯度的计算顺序）。
    - `optimizer.hpp/.cpp`：`OptOptions.max_linesearch`（默认 64 = L-BFGS 库默认，传入 `param.max_linesearch`）；`OptResult.evals`（`eval_cb` 中计数，用于解释 minco 墙钟）。
    - `explore_loop.cpp`：`E3_DEBUG` 下在 `optimize_minco` 失败时打印 OPTFAIL（增 evals）、INIT（x0 的代价分项/pen 统计/sdf(p)/sdf(pe)/梯度范数）与 FINAL（x* 同上）诊断；环境变量 `E3_DUMP_DIR` 时把失败状态（ret/iters/cost/evals、p/v/a、geom、weights、opt、三态已知地图、init_path）写为 `fail_<n>.txt` 供离线回放。
    - `explore_eval/src/e3_diag.cpp`（临时诊断工具，CMake target `e3_diag`；**2026-12-29 已删除**）：曾用于 `consistency`（MincoCost 采样 vs `MincoS3::eval`、能量 vs Simpson 积分、分项和 vs 总代价、SDF 边界连续性）与 `replay <case_dir>`（回放 base / E-a / E-b / E-d / E-e，并用 `check_trajectory` 统计 E-c）；自行实现，仅调用本项目 `optimize_minco`/`MincoCost`/`MincoS3`/`check_trajectory`/`KnownMap`。
  - 离线回放（2026-12-29）：`e3_diag replay out/e3_diag/fail_cases` → `out/logs/e3_diag_replay.log`（38 状态 × base/E-a/E-b/E-d/E-e；base 复现一致；E-b 与 E-e 均 38/38 后检查通过，E-d 与 base 相同）。结果见 `docs/work_log.md`「E3 问题排查」节。
  - `explore_ros/`（2026-12-29，用户要求；仅回放显示，不参与规划/控制）：`src/e3_replay_rviz.cpp`（自行实现：读保存运行目录的 config.json+log.csv，按时间回放并用 `Simulator::scan` 重建已知地图；发布 /e3/map、/e3/trajectory、/e3/robot_markers、/e3/events、/e3/status）、`launch/e3_replay_rviz.launch.py`、`rviz/e3_seed1.rviz`、`package.xml`/`CMakeLists.txt`。默认 `run_dir` 为 `out/runs/e3_seed1`（2026-12-29 更新）。不修改 explore_core/explore_eval 任何代码与参数。
  - E3 修复与收尾（2026-12-29，用户逐项确认）：R2 边界连续默认、非收敛按后检查接受、前沿失败预算 K=3、健壮性保护（Sdf/check_trajectory/explore_loop 非有限/退化保护）均已合入并登记于上表与各行；临时文件清理；完整 12 任务全部通过（结果见 `docs/work_log.md` 末尾与 `out/e3/`、`out/runs/e3_*`）。
- E4（2026-12-29，用户确认后执行）：
  - `explore_eval/src/e4_batch.cpp`（自行实现）：单次闭环运行，命令行读配置（`--tag --seed --lambda --v-max --r-sense --num-rays --coverage-threshold --timeout --runs`），写与 E3 同格式的 `config.json/log.csv/metrics.json/coverage.svg/final_map.svg`；其中 JSON/SVG 写出函数与 Plant 回放检查复制自本项目的 `e3_check.cpp`（未改 E3 代码，格式逐字段兼容）。`explore_eval/CMakeLists.txt` 加 `e4_batch` target。
  - `tools/e4_run.py`（自行实现）：E4 批量驱动（λ=0 6 次、v_max=1/3 各 6 次、重复一致性 2 次，共 20 次，进程级并行 `-j 12`，日志 `out/logs/e4_batch.log`）。
  - `tools/e4_summary.py`（自行实现）：汇总 `out/summary.csv`（32 行×55 列，5 组：main / nofrontier_supplementary / compare_lambda0 / sweep_vmax / repeat）；自动生成 `out/tables/{main,compare_lambda,sweep_vmax,repeat_consistency,nofrontier_supplementary}.{csv,md,tex}`（均值±样本标准差 n−1）；E4 检查 `out/e4/e4_checks.csv`（runs 完整、E3 主运行配置复用一致、E4 配置符合设计、run 完整性、重复一致性）。
  - 结果：`out/runs/e4_*`（20 个运行）、`out/summary.csv`、`out/tables/*`、`out/e4/e4_checks.csv`、`out/logs/e4_batch.log`、`out/logs/e4_summary_stdout.log`。
- E5（2026-12-29，用户确认继续）：
  - `explore_core/include/explore_core/simulator.hpp` / `src/simulator.cpp`：新增 `truth_obstacle_outline()`（仅评价/绘图：返回真值障碍边界线段；真值栅格仍为私有成员，规划器不调用）。
  - `explore_core/src/explore_loop.cpp`：新增只读快照导出（环境变量 `E5_SNAP_DIR` + `E5_SNAP_TIMES` 开启；不设时不执行任何操作）：在请求时刻的首个控制步（重规划之后）写 `snap_<k>.txt`（已知地图三态、前沿簇、当前目标、全局 A* 路径、局部 MINCO 轨迹 0.02 s 采样、机器人位姿）。已验证启用/未启用两种情况下 seed1 与 `e3_seed1` 确定性字段逐字段一致（`out/logs/e5_det.log`）。
  - `explore_eval/src/e5_figs.cpp`（自行实现，新增 target `e5_figs`）：读快照 + `config.json` + `log.csv` + `Simulator::truth_obstacle_outline()`，输出矢量 SVG 快照图（`out/figs/e5_snapshot_seed1_t{4.0,12.0,24.0,40.0}.svg`）；`explore_eval/CMakeLists.txt` 加 target。
  - `tools/e5_curves.py`（自行实现；系统 `/usr/bin/python3` + matplotlib 3.5.1）：`out/figs/e5_coverage_lambda.{svg,pdf}`（λ=0.5 vs λ=0，6 种子叠画 + 均值±样本标准差）、`e5_state_seed1.{svg,pdf}`（位置/速度/控制/跟踪误差）、`e5_coverage_vmax.{svg,pdf}`（补充，v_max 1/2/3）。
  - `tools/e5_audit.py`（自行实现）：矢量与完整性检查 → `out/e5/e5_checks.csv`（27/27 PASS）。
  - 文档：`docs/e5_audit.md`（final_requirements 逐条覆盖矩阵、图清单、复现命令、矢量检查）；`docs/report_materials.md`（报告素材清单）。
  - 产物：`out/figs/e5_*`、`out/e5/snaps/e3_seed1/snap_0..3.txt`、`out/e5/e5_checks.csv`、`out/logs/{e5_snaprun.log,e5_detcheck.log,e5_det.log}`。临时验证运行目录 `out/runs/e5_snaprun`、`out/runs/e5_detcheck` 已删除（比对记录保留）。
- 后续：报告正文由作者撰写（E5 已完成 E0–E5 全部阶段）。

## 外部方法引用（报告引用，未复制代码）

- 前沿探索思想：Yamauchi 1997（文献信息由作者核对，未在本仓库写页码/细节）。
- MINCO / GCOPTER：Wang 等。
- SUPER 跟踪接口思路。
