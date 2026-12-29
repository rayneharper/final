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

### 计划在后续阶段复用（E3 等，届时逐文件登记）

- `minco_s3` + GCOPTER `include/gcopter/{trajectory,root_finder,minco,lbfgs}.hpp`（GCOPTER commit `e0444f6d47b84f972ced91746b05feb36ce1fd4f`，MIT，逐字复用仅加来源注释）
- `sdf`, `minco_cost`, `optimizer`, `traj_check`, `mpc`, `plant`, `closed_loop`（作业2 自写 C++）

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
- 后续：MINCO+MPC（E3）、批量实验（E4）、出图与审计（E5）。

## 外部方法引用（报告引用，未复制代码）

- 前沿探索思想：Yamauchi 1997（文献信息由作者核对，未在本仓库写页码/细节）。
- MINCO / GCOPTER：Wang 等。
- SUPER 跟踪接口思路。
