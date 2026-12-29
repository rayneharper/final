# E5 出图与材料审计

> 对应 task_spec 第 9 节 E5：「按第 7 节出图，检查矢量格式；对照
> `docs/final_requirements.md` 逐条覆盖检查：每条要求对应哪段代码、哪个结果文件、
> 哪张图；输出报告素材清单（见 `docs/report_materials.md`），不写正文。」

## 1. E5 生成/复现命令

```bash
# 1) 快照数据（seed1，λ=0.5，t=4/12/24/40 s）：E5 快照钩子写 out/e5/snaps/e3_seed1/snap_*.txt
cd /work/wuyuxuan/final
E5_SNAP_DIR=out/e5/snaps/e3_seed1 E5_SNAP_TIMES=4,12,24,40 \
  final_ws/install/explore_eval/lib/explore_eval/e4_batch --tag e5_snaprun --seed 1 --runs out/runs
# 2) 快照图（矢量 SVG）
final_ws/install/explore_eval/lib/explore_eval/e5_figs \
  --run out/runs/e3_seed1 --snaps out/e5/snaps/e3_seed1 --out out/figs --prefix e5_snapshot_seed1
# 3) 覆盖率/状态曲线（矢量 SVG+PDF；用系统 python，含 matplotlib 3.5.1）
/usr/bin/python3 tools/e5_curves.py
# 4) 矢量与完整性审计
python3 tools/e5_audit.py
```

- 快照时刻取在重规划之后的首个控制步：t = 4/12/24/40 s 均为 `T_replan = 0.5 s` 的整数倍，
  故四张图都对应「刚完成一次重规划」的瞬间（`t_rel = 0`，局部轨迹自机器人当前位姿起）。
- 快照内容（已知地图三态、前沿簇、目标、全局 A* 路径、局部 MINCO 轨迹、采样位姿）来自
  `explore_loop.cpp` 的只读快照钩子（`E5_SNAP_DIR` / `E5_SNAP_TIMES`，不设环境变量时不执行
  任何操作）；真值障碍轮廓来自 `Simulator::truth_obstacle_outline()`（仅评价/绘图用的边界
  线段，真值栅格仍为私有）；已飞实际轨迹来自该运行的 `log.csv`。
- 临时验证运行（`e5_detcheck` 无环境变量、`e5_snaprun` 开快照）结果与 `e3_seed1` 逐字段
  **IDENTICAL**（metrics 46 字段 0 差异；log.csv 991 行 × 20811 格 0 差异，仅排除墙钟耗时
  字段；config 一致），比对记录见 `out/logs/e5_det.log`；两次临时运行目录已删除。
  这证明 E5 的代码钩子（含启用快照时）不改变探索行为。

## 2. 图清单（`out/figs/`，全部矢量）

| 文件 | 内容 | 数据来源 | task_spec 第 7 节 |
|---|---|---|---|
| `e5_snapshot_seed1_t4.0.svg` | t=4.0 s：coverage 0.1756，前沿簇 2，选中簇 id=0 | 快照 `snap_0.txt` + `e3_seed1/log.csv` + Simulator 真值轮廓 | 快照（第 1 条） |
| `e5_snapshot_seed1_t12.0.svg` | t=12.0 s：coverage 0.4767，前沿簇 5，选中簇 id=2 | `snap_1.txt` 同上 | 快照 |
| `e5_snapshot_seed1_t24.0.svg` | t=24.0 s：coverage 0.7333，前沿簇 9，选中簇 id=2 | `snap_2.txt` 同上 | 快照 |
| `e5_snapshot_seed1_t40.0.svg` | t=40.0 s：coverage 0.7920，前沿簇 6，选中簇 id=1 | `snap_3.txt` 同上 | 快照 |
| `e5_coverage_lambda.svg` / `.pdf` | 覆盖率-时间：种子 1–6，λ=0.5（蓝实线）vs λ=0（橙虚线）；(a) 逐种子 (b) 均值±样本标准差带；0.95 阈值线 | `e3_seed1..6/log.csv`、`e4_lambda0_seed1..6/log.csv` | 覆盖率-时间曲线（第 2 条） |
| `e5_state_seed1.svg` / `.pdf` | 代表性运行 e3_seed1：(a) 位置 x/y–t (b) 速度–t（v_max=2 m/s 线）(c) 控制输入 ux/uy–t（±u_max=5 m/s² 线）(d) 跟踪误差 \|p−p_ref\|–t（RMSE=0.0182 m，max=0.0589 m） | `e3_seed1/log.csv`、`metrics.json`、`config.json` | 位置/速度/控制–时间曲线（第 3 条） |
| `e5_coverage_vmax.svg` / `.pdf` | 补充图：v_max=1/2/3 各 6 种子覆盖率-时间（灰细线逐种子 + 绿色均值，均值 t_cov 73.9/61.7/48.2 s） | `e4_vmax1_seed*`、`e3_seed*`、`e4_vmax3_seed*` 的 `log.csv` | 补充（扫描） |

- 快照图图层（图例可见）：已知地图三态颜色（未知灰/自由白/已知占据深灰）、真值障碍轮廓
  （红实线边界）、前沿格（青，选中目标簇绿色 + 代表点星标）、全局 A* 路径（橙虚线）、
  局部 MINCO 轨迹（紫）、已飞实际轨迹（蓝）、起点（绿方块）、机器人（黑点）与感知圆
  （`R_sense = 4 m` 蓝虚线圆）。坐标轴 x [m]/y [m]、标题含 seed/density/t/coverage/参数。
- 图字号：快照图标题 14 px、坐标/图例 10–11 px；曲线图在 10.5 in 宽度下生成，A4 缩放后
  可读。所有图无位图元素。
- **失败案例图**：最终 E3/E4 数据中没有任何失败运行（E3 12 次 + E4 新 20 次运行全部
  success、碰撞 0），task_spec 第 7 节「一张失败案例图（如果有失败运行）」不适用；
  `out/e5/e5_checks.csv` 已记录此项。

## 3. 矢量与完整性审计（`out/e5/e5_checks.csv`，`tools/e5_audit.py`）

**27/27 PASS**：
- 10 个必需图文件全部存在；4 张快照 SVG 与 3 个曲线 SVG 无 `<image>`/`data:image`/base64
  （纯 rect/line/polyline/polygon/circle/text 图元：快照 621–976 个图元，曲线 127–149 个）；
  3 个曲线 PDF 无栅格图像 XObject（`/Subtype /Image` 计数 0）。
- 5 组表 × {csv,md,tex} 共 15 个文件存在；`out/summary.csv` 存在（32 行数据）。
- 失败案例图项记录为不适用（0 失败运行）。
- 另：快照 SVG 画布 1100×726，几何元素与文本坐标均在画布内（人工脚本检查 0 越界）。
- 快照一致性核对：4 张快照的 `target_cluster` 均存在于同一时刻 `detect_frontiers`
  返回的簇 id 列表中（0∈{0,1}；2∈{0..4}；2∈{0..8}；1∈{0..5}）；`target_rep_cell`
  与对应簇代表点世界坐标一致。

## 4. final_requirements.md 逐条覆盖矩阵

> 原文分三部分：①算法原理与实现；②仿真设置与结果；③结果分析；评分依据 50 分。下表逐条给出
> 对应代码 / 结果文件 / 图 / 素材。

| 要求 | 代码 | 结果文件 | 图 / 表 / 文档 |
|---|---|---|---|
| **选题：未知环境探索**（无完整先验地图，局部感知更新地图，自主选择下一探索区域；评价指标：覆盖率、探索用时、距离） | 前沿+目标选择 `explore_core/src/frontier.cpp`、`goal_selector.cpp`；规划 `astar.cpp`、`minco_s3.cpp`、`minco_cost.cpp`、`optimizer.cpp`、`mpc.cpp` | `out/summary.csv`；`out/e0..e4/*` | `out/tables/main.*`、`out/figs/e5_coverage_lambda.*`、快照图 |
| **滚动规划架构**（每轮按当前状态与最新感知规划局部轨迹/控制序列，只执行前一小段，随后更新、重规划） | `explore_loop.cpp` `run_exploration` (L117) / `do_replan` (L589)：每轮 `sim.scan`→`refresh_planning`→选目标→A*→MINCO+后检查→MPC `mpc.solve` (L948)，仅施第一控制量 `plant.step` (L994) | 每运行 `log.csv`（20 Hz 记录 replan/trigger）、`metrics.json` | `docs/report_materials.md` §3 |
| **算法原理与实现①：任务、算法原理、输入与输出** | 模块结构：`known_map.cpp`（三态地图）、`simulator.cpp`（真值私有、DDA 扫描 L156）、`frontier.cpp`（前沿 L76）、`goal_selector.cpp`（选择 L143）、`astar.cpp`（L35）、`minco_s3.cpp`、`minco_cost.cpp`、`optimizer.cpp`（L95）、`traj_check.cpp`（L9）、`mpc.cpp`（L43）、`plant.cpp`（L16） | `docs/provenance.md`；`docs/params.md` | `docs/report_materials.md` §1–§4 |
| **算法原理与实现②：重规划的周期或触发条件** | `explore_loop.cpp` L896–903（周期/ reached_goal / traj_end）、L604–623（path_conflict）、`do_replan` L633–696（plan_failure、target_lost） | `log.csv` 的 `replan`、`trigger` 列；`metrics.json` `triggers` | `docs/report_materials.md` §3；`out/tables/*` 的 replans 列 |
| **算法原理与实现③：参考已有方法/开源代码须注明来源并说明自己完成的工作** | `docs/provenance.md` 逐文件表；gcopter 头文件来源注释 | `docs/provenance.md` | `docs/report_materials.md` §4–§5 |
| **仿真设置与结果①：仿真场景、关键参数、测试条件** | 地图生成 `map_generator.cpp`（hw1）；种子/密度见 `docs/params.md` §地图；传感器 `simulator.cpp` | `out/e0/e0_summary.csv`（种子密度/实际密度）、各运行 `config.json` | `docs/report_materials.md` §1；`out/figs/e5_snapshot_*`（场景） |
| **仿真设置与结果②：用仿真图展示不同时刻的规划结果与实际执行轨迹** | `explore_eval/e5_figs.cpp`；快照钩子 `explore_loop.cpp` L813（`dump_snapshot`） | `out/e5/snaps/e3_seed1/snap_0..3.txt` | `out/figs/e5_snapshot_seed1_t{4.0,12.0,24.0,40.0}.svg`（含全局路径、局部 MINCO 轨迹、实际轨迹） |
| **仿真设置与结果③：结合指标给出定量结果** | 指标：`simulator.cpp` `coverage_counts` (L239)、`min_distance_to_truth_obstacle` (L288)、`trajectory_truth_stats` (L304)；`explore_loop.cpp` 统计 | `out/summary.csv`（32 行）、`out/e3/*`、`out/e2/*`、`out/runs/*/metrics.json` | `out/tables/main|compare_lambda|sweep_vmax|repeat_consistency|nofrontier_supplementary.*`；`e5_coverage_lambda.*`、`e5_state_seed1.*`、`e5_coverage_vmax.*` |
| **结果分析①：结合图表判断是否达到任务目标** | 覆盖率/阈值/碰撞/success 判定（`explore_loop.cpp` `res.success`） | `out/tables/main.md`、`out/e3/e3_gates.csv` | `docs/work_log.md`「E4」结论支持情况；`e5_coverage_lambda.*` |
| **结果分析②：解释影响性能的主要因素** | 参数扫描 v_max（`MincoMpcParams.v_max`→`minco_cost.cpp` 速度惩罚与后检查）、λ 对比（`goal_selector.cpp`） | `out/tables/sweep_vmax.*`、`compare_lambda.*` | `e5_coverage_vmax.*`、`e5_coverage_lambda.*`；`docs/report_materials.md` §7 |
| **结果分析③：局限及可能的改进** | — | — | `docs/report_materials.md` §7（10 条，按数据） |
| **评分：仿真测试是否充分、结果是否正确、验证有效性** | 验证门：`explore_eval/e0_check..e3_check`；E4 检查 `out/e4/e4_checks.csv` 6/6；E5 检查 `out/e5/e5_checks.csv` 27/27 | `out/e0..e4/*`、`out/e5/e5_checks.csv`、`out/logs/e5_det.log` | 本文件 §3；`docs/work_log.md` E0–E5 各节 |
| **评分：表达与图表标注是否规范** | `e5_figs.cpp`（坐标轴/图例/标题参数/单位）、`e5_curves.py`（坐标轴标签与单位、图例、种子/参数标注） | `out/e5/e5_checks.csv`（矢量检查） | `out/figs/*`、`out/tables/*`（自动生成 CSV/LaTeX/Markdown，未手抄） |
| **≤3 页 PDF 报告**（提交要求，正文由作者写） | — | 材料：`docs/report_materials.md` §8 对应三部分 | 不写正文（按约定） |

## 5. 审计结论

- 图的矢量要求：满足（27/27 项 PASS，见 `out/e5/e5_checks.csv`）。
- E3/E4 汇总表：全部由 `tools/e4_summary.py` 自动生成 CSV + Markdown + LaTeX（booktabs）。
- 所有要求均有对应代码/结果/图/素材；无失败运行 → 失败案例图不适用。
- 报告正文、文献页码细节按要求交由作者完成。
