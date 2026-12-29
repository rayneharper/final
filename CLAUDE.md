# 大作业：未知环境探索（滚动规划）— C++ / ROS2

## 权威文件与优先级

- 课程要求：`docs/final_requirements.md`（转写自 `final_requirements.pdf`）。
- 任务书：`docs/task_spec.md`（= 桌面《大作业任务说明.md》原件，冲突时以它为准）。
- **已确认的覆盖决定（2026-12-28，用户口头确认，覆盖 task_spec 中的对应占位）**：
  1. 实现语言/平台：**C++ + ROS2 Humble**（覆盖 task_spec 第 1 节“实现按 Python 进行”及其 Python 目录约定）。
  2. 项目目录：`/work/wuyuxuan/final`。
  3. 复用形态：`reference/hw2`（只读软链接 → `/work/wuyuxuan/hw2`）为作业1/作业2 源码；hw1 地图/A* 与 HW2 的 MINCO/SDF/优化/MPC/Plant 均为 C++，可直接复制到本项目（登记 provenance）。
  4. `R_sense = 4 m`，360° 无噪声，`num_rays = 360`（dθ = 1° = 0.01745 rad ≤ 0.5·res/R = 0.025 rad）。
  5. 起点附近初始自由：用**首帧传感器观测**得到（不手标 0.5 m 半径）。
  6. 地图种子 1~6，密度 0.12 / 0.14 / 0.16 / 0.18 / 0.12 / 0.14。
  7. 一次只做一个阶段（E0–E5），完成汇报后停下等确认；不替用户写报告正文；图矢量 PDF/SVG。

## 总原则（沿用 task_spec 第 0 节）

1. 一次只做一个阶段（E0–E5），完成后汇报并停下等确认。
2. 规划器、目标选择、前沿检测**不得读取真值地图**。真值只存在于 `Simulator` 类内部（私有成员），只用于传感器射线投射与评价指标（聚合统计方法）。
3. 实际状态必须由控制量驱动被控模型积分得到，不能播放理想轨迹。
4. 复用作业1/作业2 代码：先只读 `reference/hw2` 并汇报接口，再复制到本项目；`reference/` 只读；所有复用登记 `docs/provenance.md`（文件、行号、改了什么）。
5. 不伪造数据；失败/卡住/超时如实记录。
6. 超参数先列表（含理由）确认，再批量运行。
7. 每个模块简要解释原理（用户基础不牢，要能讲清楚）。
8. 不替用户写报告正文；只给数据表、图、要点。
9. 图用矢量 PDF/SVG；障碍用矩形/多边形绘制，不用 imshow。

## 项目结构（C++ / ROS2）

```
final/
  CLAUDE.md
  docs/
    task_spec.md            任务书（原件复制）
    final_requirements.md   课程要求（转写）
    final_requirements.pdf  课程要求原文
    provenance.md           来源登记 + 自己完成的工作清单
    params.md               参数表（已确认 / 占位待确认）
    work_log.md             工作记录
  final_ws/                 colcon 工作区（ROS2 Humble / ament_cmake）
    build.sh                source ROS2 + PATH=/usr/bin:$PATH + colcon build
    README.md               构建与运行说明
    src/explore_core/       纯 C++ 算法库（地图、传感器、三态地图、前沿、规划、MINCO、MPC、Plant、指标）
    src/explore_eval/       验证门与实验可执行（对应 task_spec 的 tests/：e0_check、e1_check…）
    src/explore_ros/        ROS2 节点 / launch / RViz（E2/E3 起加入）
  reference/hw2 -> /work/wuyuxuan/hw2   （只读）
  out/
    logs/                   运行日志
    runs/<tag>/             每次实验：config.json / log.csv / metrics.json / 图
    e0/                     E0 验证产物
    figs/                   图
```

## 构建（重要）

`python3` 默认指向 conda，缺 `catkin_pkg`，构建必须用系统 python：

```bash
source /opt/ros/humble/setup.bash
export PATH=/usr/bin:$PATH
cd /work/wuyuxuan/final/final_ws && ./build.sh
```

## 阶段与验证门（摘要，详见 task_spec.md 第 9 节）

- **E0**：隐藏真值 + 传感器 + 三态地图。验证：①已知自由中真值障碍 = 0；②已知占据都是真值占据；③窄缝/拐角不穿墙；④量程外保持未知。
- **E1**：前沿检测、聚类、目标选择（λ 与归一化待确认）。
- **E2**：滚动闭环（先用简单路径跟随，状态仍由被控模型积分）；完成后存档里程碑。
- **E3**：接入作业2 的 MINCO + MPC；与 E2 比较。
- **E4**：批量实验（超参表先确认）；汇总 `out/summary.csv`。
- **E5**：出图与材料审计；输出报告素材清单。

## 待确认参数

见 `docs/params.md`（E0、E1 前项已确认；E2/E3/E4 前项列出占位值，到相应阶段前再确认）。

## 当前进度（新会话先读本节）

- **E0 已完成，4/4 PASS**（2026-12-28）：`explore_core` 已有 `KnownMap`（三态栅格）与 `Simulator`（真值隔离 + 360° 4 m 激光 DDA）；`explore_eval/e0_check` 通过；结果见 `docs/work_log.md`「E0」节、`out/logs/e0_check.log`、`out/e0/e0_summary.csv`。
- **E1 已完成，4/4 PASS**（2026-12-28）：`frontier.hpp/.cpp`（前沿检测/可达性/8 连通聚类/`min_size` 过滤/代表点/信息增益占位）、`goal_selector.hpp/.cpp`（候选归一化 `J=L̃−λ·G̃`、λ=0.5/λ=0 基线、20% 滞回、`T_stuck=10 s` 临时黑名单 30 s、`report_plan_failure`、簇重叠跟踪目标）；`explore_eval/e1_check` 通过；结果见 `docs/work_log.md`「E1」节、`out/logs/e1_check.log`、`out/e1/e1_summary.csv`、`out/e1/snapshots.csv`、`out/e1/seed*_step*.svg`。
- **E2 已完成，3/3 PASS**（2026-12-28）：复制 hw2 `plant.hpp/.cpp`；`simulator` 增补覆盖率/碰撞/间距聚合评价接口；`known_map::clearance`；`explore_loop.hpp/.cpp`（滚动闭环：T_replan=0.5 s + 事件触发、简单路径跟随器、Plant 积分、终止判定、指标/日志）；`explore_eval/e2_check`（6 标准 + 6 无前沿门控运行）；结果见 `docs/work_log.md`「E2」节、`out/logs/e2_check.log`、`out/e2/e2_summary.csv`、`out/e2/e2_gates.csv`、`out/runs/e2_seed*/`；**里程碑存档 `out/milestone_E2/`**。
- **E3 已完成，3/3 门控 + T1/T2 PASS（2026-12-29）**：已复制 hw2 的 gcopter `minco_s3/sdf/minco_cost/optimizer/traj_check/mpc` 并做 E3 扩展（起点非零 v,a；SDF 可分离 EDT + 图外按障碍）；`explore_loop` 增 `MincoMpc` 控制器；`e3_check` 12 任务并行。诊断阶段（一致性、38 失败状态、离线回放 E-a～E-e）结论已汇报并经用户确认后完成修复：**R2 边界 SDF 连续项默认开启 + 新增 T2**；**非收敛解按 0.01 s 后检查接受并记 `nonconverged_accepted`**；R4 Hermite 初值未加；R1/R3/R6 保持不改；失败处理按前沿失败预算 K=3 永久不可规划（仅剩不可规划前沿 → `plan_failures`）、`!local_ok` 清 `have_path`、删 `consecutive_plan_fail` 死代码、`resample_path` 重复点保护、`E3_DEBUG` 加 `[tag]` 标签；另加健壮性保护（`Sdf::query` 非有限坐标、`check_trajectory` 退化轨迹、`explore_loop` 拒绝非有限优化输出）——起因是第一次 `--jobs 12` 运行在 L-BFGS 线搜索中因 NaN 进入 SDF 索引而 SIGSEGV（gdb 复现，`out/logs/e3_crash_gdb.log`），修复后正常。**完整 E3 12 任务（`out/logs/e3_check.log`，jobs=12，wall=574.2 s）**：12/12 success=yes、碰撞 0；6 标准均 `coverage_threshold`（t=49.5–86 s，cov 0.951–0.961，min_clearance 0.495–0.528 m，max_speed 1.60–1.92），6 nofrontier 均 `no_frontier`（t=82–137.5 s，cov 0.9944–0.9998）；G1（1889 条轨迹、规划/真值碰撞 0、真值最小间距 0.199 m）、G2（replay_bad=0，mpc_solves=20102，max|u|=5.0）、G3（6 行对比，missing_E2=0）、T1（3.55e-15）、T2（0.02 vs 9.82 m）PASS。E2 重跑除墙钟耗時外与存档逐字段一致。结果：`out/e3/{e3_summary.csv,e3_gates.csv,e3_compare_E2.csv}`、`out/runs/e3_seed{1..6}[_nofrontier]/`；临时诊断文件已清理（回放结论保留 `out/logs/e3_diag_replay.log`）。`explore_ros`（仅显示，不参与规划）`e3_replay_rviz` RViz 回放默认读取 `out/runs/e3_seed1`（`ros2 launch explore_ros e3_replay_rviz.launch.py`）。详见 `docs/work_log.md` 末尾两节与「下次入口」。
- **E4 已完成，6/6 检查 PASS（2026-12-29）**：用户确认的参数矩阵（主实验 λ=0.5 复用 E3 6 种子；λ=0 6 种子；v_max=1/3 各 6 种子；重复一致性 2 次；E3 nofrontier 6 次作补充；样本标准差 n−1）。新增 `explore_eval/e4_batch.cpp`（单运行命令行配置，输出与 E3 同格式）与 `tools/e4_run.py`/`tools/e4_summary.py`；20 次新运行 `-j 12` wall=636.3 s，20/20 成功、碰撞 0、无失败。结果：`out/summary.csv`（32 行）、`out/tables/{main,compare_lambda,sweep_vmax,repeat_consistency,nofrontier_supplementary}.{csv,md,tex}`、`out/e4/e4_checks.csv`、`out/logs/{e4_batch.log,e4_summary_stdout.log}`、`out/runs/e4_*`。要点：主实验 coverage 0.9548±0.0036、t_cov 61.7±19.9 s、0 碰撞；λ=0 t_cov 74.8±7.4 s（仅描述性比较）；v_max 1/2/3 平均 t_cov 73.9/61.7/48.2 s、均 0 碰撞，v_max=3 实际速度 ≤2.14 m/s；重复运行与 E3 seed1 逐字段 IDENTICAL。详见 `docs/work_log.md`「E4」节与「下次入口」。
- **E5 已完成，审计 27/27 PASS（2026-12-29）**：两处只增不改钩子（`Simulator::truth_obstacle_outline()` 仅评价/绘图；`explore_loop` 快照导出仅 `E5_SNAP_DIR`/`E5_SNAP_TIMES` 环境变量开启，未设时无操作；启用/未启用两种情况下 seed1 与 `e3_seed1` 逐字段 IDENTICAL，`out/logs/e5_det.log`）。新增 `explore_eval/e5_figs.cpp`、`tools/e5_curves.py`（系统 `/usr/bin/python3`+matplotlib）、`tools/e5_audit.py`。图：`out/figs/e5_snapshot_seed1_t{4.0,12.0,24.0,40.0}.svg`（e3_seed1 四时刻快照：三态地图/真值轮廓/前沿簇与目标/A*/局部 MINCO/实际轨迹/机器人+传感圆）、`e5_coverage_lambda.{svg,pdf}`、`e5_state_seed1.{svg,pdf}`、`e5_coverage_vmax.{svg,pdf}`；快照数据 `out/e5/snaps/e3_seed1/snap_0..3.txt`；审计 `out/e5/e5_checks.csv` 27/27 PASS（全部矢量、无位图；无失败运行→失败案例图不适用）。文档：`docs/e5_audit.md`（含 `final_requirements.md` 逐条覆盖矩阵）、`docs/report_materials.md`（报告素材清单，不写正文）。**E0–E5 全部完成；剩余：作者写 ≤3 页报告正文**。详见 `docs/work_log.md`「E5」节与「下次入口」。
- 构建：`source /opt/ros/humble/setup.bash && export PATH=/usr/bin:$PATH && cd /work/wuyuxuan/final/final_ws && ./build.sh`；运行 E0/E1/E2/E3：`final_ws/install/explore_eval/lib/explore_eval/{e0_check,e1_check,e2_check,e3_check} --out out/{e0,e1,e2,e3}`（e3_check 另加 `--runs out/runs --e2 out/e2/e2_summary.csv`）。
- 约束提醒：真值只在 `Simulator` 内部；一次一步、汇报后停；不写报告正文；图矢量；`reference/` 只读；复用须登记 `docs/provenance.md`。
