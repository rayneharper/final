# 参数表（确认状态）

> 规则（task_spec 第 0 节第 6 条）：超参数先列表（含取值理由）确认，再批量运行。
> 状态：✅ 已确认 / ⏳ 占位，待对应阶段前确认。

## 地图（沿用作业1，不改尺寸与生成方式）

| 参数 | 取值 | 理由 / 状态 |
|---|---|---|
| 地图尺寸 | 20 × 10 m | 沿用作业1 ✅ |
| 分辨率 | 0.2 m（100 × 50 格） | 沿用作业1 ✅ |
| 障碍类型 | 随机方块"障碍森林"（hw1 `generate_valid_map`） | 沿用作业1 ✅；"终点"仅为生成器副产物，规划器不可见 ✅ |
| 膨胀半径 | 0.4 m（2 格） | 沿用作业1；仅膨胀**已知占据**，不膨胀未知 ✅ |
| 起点 | (1.5, 1.5) | 沿用作业1 ✅ |
| 种子 / 密度 | 1:0.12, 2:0.14, 3:0.16, 4:0.18, 5:0.12, 6:0.14 | 种子 1–4 沿用作业1；5–6 循环复用密度 ✅ |
| 生成器其他参数 | min_side 0.6, max_side 1.8, min_gap 1.6, clear_radius 2.0, min_detour 1.0, max_attempts 100, max_tries 8000 | 沿用作业1默认 ✅ |

## 传感器（E0 前确认）

| 参数 | 取值 | 理由 / 状态 |
|---|---|---|
| 视场 | 360° | task_spec 4.2 ✅ |
| 量程 `R_sense` | 4 m | 占位值，用户确认 ✅ |
| 射线数 | 360（dθ = 1° = 0.01745 rad） | 满足 dθ ≤ 0.5·res/R = 0.5×0.2/4 = 0.025 rad ✅ |
| 噪声 | 无 | 先不加噪声（task_spec 4.2）✅ |
| 栅格遍历 | Amanatides–Woo（DDA），角点相切保守处理（两邻格有占据则停） | task_spec 4.2 推荐；E0 门③验证 ✅ |
| 观测更新规则 | 仅 UNKNOWN → FREE/OCCUPIED；OCCUPIED 不得改回 FREE（断言 + 计数） | task_spec 4.2 ✅ |
| 起点初始自由 | **首帧传感器观测**得到（不手标 0.5 m 半径） | 用户确认 ✅ |

## 三态地图 / 规划地图（E0）

| 参数 | 取值 | 状态 |
|---|---|---|
| 状态编码 | 0 = UNKNOWN，1 = FREE，2 = OCCUPIED | ✅ |
| 规划可通行 | `state == FREE` 且不在已知占据的 0.4 m 膨胀内；未知不可通行 | task_spec 4.1 ✅ |

## 前沿检测与目标选择（E1 前确认，2026-12-28）

| 参数 | 取值 | 理由 / 状态 |
|---|---|---|
| 前沿栅格 | 已知 FREE 且 8 邻域（界内）含 UNKNOWN | task_spec 4.3；越界不算未知 ✅ |
| 可达性 | 规划地图可通行且经与 A* 相同的 8 连通+diagonal_ok 规则连通到机器人 | 保证可达 ⇒ A* 有路 ✅ |
| 聚类 | 可达前沿栅格 8 连通；小于 `min_frontier_size` 丢弃 | 等价 `scipy.ndimage.label` 8 连通 ✅ |
| 代表点 | 簇内离质心最近的栅格；平局按行优先 | 簇内全部可通行/可达 ⇒ 代表点可通行 ✅ |
| `min_frontier_size` | 3 格 | 占位值，用户确认 ✅ |
| 信息增益 `G_k` | 代表点周围 `R_sense` 圆内（格心距离 ≤ 4 m）UNKNOWN 栅格数，不考虑遮挡 | task_spec 4.4 占位定义 ✅ |
| 归一化 | 每轮候选内最大值归一化：`L̃=L/max L`，`G̃=G/max G`，`J=L̃−λ·G̃` | 用户确认 ✅；候选仅 1 个时直接选 |
| `λ` | 0.5（无量纲）；对比基线 `λ=0` | 用户确认 ✅；λ=0 严格退化为最近前沿（同一套代码） ✅ |
| 滞回比例 | 20%，在平移非负代价 `J'=J+λ` 上判定：`J'_new < 0.8·J'_cur` 才切换 | 用户确认 ✅；当前目标失效时立即重选 |
| `T_stuck` | 10 s（目标距离 L 自成为当前/上次改善起无下降） | 用户确认 ✅ |
| 黑名单时长 | 临时 30 s（过期自动解除） | 用户确认 ✅；未知区打开后原先不可达前沿可能变可达，故不永久拉黑 |
| 黑名单触发 | stuck（无进展）或 `report_plan_failure`（规划/优化失败），记录时间/原因/位置/簇大小/到期时刻 | task_spec 4.4 ✅ |
| 目标跟踪 | 以簇栅格重叠匹配上一轮目标；无重叠 → 目标丢失并重选 | 地图更新后簇演化 ✅ |
| 切换计数 | 首次选定不算；其后每次目标身份改变（含丢失后/拉黑后重选）计一次 | 供 E4 指标 ✅ |

## 滚动闭环（E2 前确认，2026-12-28）

| 参数 | 取值 | 理由 / 状态 |
|---|---|---|
| `T_replan` 重规划周期 | 0.5 s（仿真时间） | 占位值，用户确认 ✅；2 m/s 时每周期 ≤1 m，远小于 4 m 量程 |
| 覆盖率阈值 | 0.95（终止条件） | 占位值，用户确认 ✅；覆盖率 = 已知 FREE 格数 / 真值中从起点 8 连通（不膨胀）可达的自由格数 |
| 覆盖率辅助量 | 已知 FREE 且属于“真值障碍 0.4 m 膨胀后从起点可达自由集”的格数 / 该集合大小 | task_spec 5 “膨胀后地图可达”辅助覆盖率 ✅ |
| 超时 | 300 s（仿真时间） | 占位值，用户确认 ✅；超时算失败 |
| 传感器更新频率 | 与 `T_replan` 同步（每次重规划先 360° 扫描→refresh_planning→选目标→重规划） | 用户确认 ✅；碰撞/间距检查仍每个 `dt_mpc` 做 |
| 终止结局 | `coverage_threshold` / `no_frontier` / `timeout` / `stuck`（连续 5 次 stuck 拉黑）/ `plan_failures`（连续 5 次规划失败） | 分别记录；`no_frontier` 且覆盖率 < 阈值时视为覆盖率不足 ✅ |
| 重规划触发 | 周期（每 `T_replan`）+ 事件：`reached_goal`（剩余路径 ≤ 0.65 m 立即重规划）、`target_lost`、`path_conflict`（新地图下旧路径剩余段不可通行）、`plan_failure`（A* 失败→拉黑重试） | task_spec 4.8；因传感器与重规划同步，`target_lost`/`path_conflict` 在重规划瞬间扫描后判定 ✅ |
| 重规划耗时处理 | 仿真时间视为瞬时完成，记录真实墙钟耗时（均值/最大，C++ 实现） | task_spec 4.7 占位 ✅ |
| `dt_mpc` | 0.05 s（沿用 hw2） | E2 控制/积分步长 ✅ |
| 被控对象 Plant | 沿用 hw2：`k_drag=0.5, tau_lag=0.1, dt_sub=0.001`（半隐式 Euler 子步） | 复制自 hw2，算法未改 ✅ |
| 简单路径跟随器（E2） | A* 路径格心折线 + 弧长投影跟踪：`v_max=2.0 m/s`、`|u|≤5.0 m/s²`（沿用 hw2 v_max/a_max）、`k_v=8.0 1/s`、`k_ct=2.0 1/s`、`a_dec=1.2 m/s²`、`stop_margin=0.5 m`、`reach_tol=0.65 m`、净空限速 `k_clear=2.0 1/s`（查询半径 1.0 m，规划地图净空） | E2 临时实现细节（E3 换 MINCO+MPC 后不再使用）✅；净空限速用于避免靠近未知/膨胀禁区的碰撞 |
| 失败兜底 | 拉黑/无目标时悬停（v_des=0）；连续 stuck 拉黑 ≥5 或连续规划失败 ≥5 → 失败结局 | task_spec 4.9 ✅ |
| E2 存档 | `out/milestone_E2/`（src/docs/results 快照 + README） | task_spec E2 ✅（本项目非 git 仓库，采用复制存档） |

## E3：MINCO + MPC（E3 前确认，2026-12-28，用户全部按建议）

| 参数 | 取值 | 理由 / 状态 |
|---|---|---|
| `dt_mpc`、预测步数 N | 0.05 s，N=20（预测时域 1.0 s） | 沿用 hw2 ✅ |
| `L_horizon` | 3.0 m（≤ R_sense 4 − 1.0 m 余量） | 沿 A* 全局路径按弧长截取 ✅ |
| 局部终点选取 | 弧长 min(L_horizon, 剩余路径)；回退到规划地图净空≥0.4 m 的最远点（窗口内无满足点则取净空最大点，平局取远）；剩余路径≤0.65 m 视为到达、不生成新轨迹 | 保证局部终点在已知自由且远离未知/膨胀区 ✅ |
| 速度/加速度限制 | `v_max=2.0 m/s`、`a_max=5.0 m/s²`（MINCO 软惩罚 velocity=100, acceleration=10） | 沿用作业2 ✅ |
| MPC 盒约束 `u_max` | **5.0 m/s²**（逐轴） | 用户选 A（与 a_max、E2 一致；hw2 原值 8.0）✅ |
| MPC 其他参数 | `q_pos=10, q_vel=1, r_acc=0.1, max_sweeps=300, tol=1e-9`，双积分预测模型、DARE 终端权、热启动 | 沿用 hw2 ✅；不加阻力前馈（模型刻意不匹配），已知局限 |
| 被控对象参数 | `k_drag=0.5, tau_lag=0.1, dt_sub=0.001` | 沿用作业2（E2 已复制）✅ |
| 起点/终点状态 | 局部轨迹起点取实际 (p, v, a)；终点 **v=a=0**；参考超出 T 后保持终点位置、v=0；`reach_tol=0.65 m` | task_spec 4.6 ✅；hw2 MINCO 扩展支持起点非零 v,a |
| SDF / 代价权值 | SDF 建在规划地图（未知+膨胀占据=障碍）；`energy=1, time=1, obstacle=1e3, velocity=100, acceleration=10, samples_per_piece=16, d_safe=0.4`；**地图边界连续障碍项默认开启**（图内与到边界距离取 min，与图外 `-dist` 连续） | hw2 p6 默认；d_safe=膨胀半径 ✅；R2 修复 2026-12-29 用户确认 ✅（T2 验证：边界步进 0.02 m vs 关闭时 9.82 m） |
| MINCO 优化选项 | `piece_num=12, v_ref=1.0, T_min=0.4, max_iterations=500`（其余 hw2 默认） | 沿用作业2 ✅ |
| 轨迹后检查 | 采样 0.01 s；规划地图碰撞采样=0 且 v≤2.1、a≤5.25（+5% 容差）；**任何优化返回码（含非收敛 ret<0）都以后检查为准，通过即接受并记 `nonconverged_accepted`** | ✅；不通过 → obstacle×10 重解（最多 3 次：1e3→1e4→1e5）→ 仍失败 `report_plan_failure`；非收敛接受 2026-12-29 用户确认 ✅ |
| 事件触发 `traj_end` | 参考时间到达局部轨迹终点立即重规划，单独计数 | task_spec 4.8 ✅（实际 T_traj≈3–6 s > T_replan=0.5 s，周期重规划会先发生，计数为 0） |
| 规划失败兜底 | 无可行轨迹时悬停（MPC 保持当前位置）；`plan_failures` 结局 = 连续 5 次重规划均无可行解，**或仅剩永久不可规划前沿**；**每前沿失败预算 K=3**：同一前沿（簇重叠）A*/MINCO 失败累计 3 次后永久标不可规划并跳过（黑名单历史记 `unplannable`），仅剩不可规划前沿时判 `plan_failures` 而非 `no_frontier`；`!local_ok` 清 `have_path` 等旧计划 | task_spec 4.8/4.9 ✅；2026-12-29 用户确认 ✅（预算默认在 `MincoMpcParams`，E2 关闭、行为不变） |
| E3 运行设计 | 6 种子标准配置（阈值 0.95）＋ 6 种子无前沿门控（阈值 2.0），12 次并行；与 E2 存档逐种子比较 | ✅（2026-12-29 已完成：12/12 success，见 work_log 与 `out/e3/`） |
| 未修改项（2026-12-29 确认保留） | R1：优化器 SDF 仍用规划地图、端点净空仍用规划地图；R3（EDT 到障碍格心）；R6（`T_min` 未在优化中强制）；R4 Hermite 初值不加 | 回放 E-b/E-c 已消除全部后检查失败；R1 未膨胀图单独有底边碰撞；不调参 ✅ |
| 健壮性保护（2026-12-29） | `Sdf::query` 非有限坐标按障碍（d=-1e6、梯度 0）；`check_trajectory` 退化轨迹（total 非有限/≤0/>1e4 s、p/v/a 非有限）判后检查失败；`build_local_traj` 构建前拒绝非有限/超大优化输出（计 `traj_check_failures`，走重试流程） | 修复 `--jobs 12` 首次运行在 L-BFGS 线搜索中 NaN 进入 SDF 索引的 SIGSEGV（gdb 复现）；不改算法/参数 ✅ |
| `explore_ros` ROS2 节点/launch | 仅**回放显示**节点 `e3_replay_rviz`（RViz 可视化，不参与规划/控制）：默认 `run_dir=out/runs/e3_seed1`（2026-12-29 改，原 out/smoke_runs 已清理） | ✅ |
| 诊断专用选项 | `Sdf::set_boundary_obstacle` / `CostWeights.boundary_obstacle`（**默认 true**，R2 已转为生产默认，setter 仅诊断对比用）；`OptOptions.max_linesearch=64`（库默认）；`MincoCostDiag`、`OptResult.evals`；`E3_DEBUG`（输出带 `[tag]` 前缀）/`E3_DUMP_DIR` | 诊断工具 `grad_probe.cpp`、`e3_diag.cpp` 已清理；`out/e3_diag/` 已删，回放结论保留 `out/logs/e3_diag_replay.log` ✅ |

## E4：批量实验（2026-12-29 确认并完成）

| 项目 | 取值 | 理由 / 状态 |
|---|---|---|
| 主实验 | λ=0.5，MINCO+MPC，R_sense=4 m（360 射线）、v_max=2 m/s、a_max=u_max=5、L_horizon=3 m、阈值 0.95、超时 300 s；种子 1–6 | 复用 E3 的 6 次标准运行（`out/runs/e3_seed1..6`），配置逐字段一致由 E4 检查验证 ✅ |
| 对比实验 λ=0 | 同上仅 λ=0；种子 1–6；tag `e4_lambda0_seed*` | task_spec 6.2；λ=0 严格退化为最近前沿（E1 确认）✅ |
| 参数扫描（二选一：选 **v_max**） | v_max=1 / 3 m/s（v_max=2 即主实验），其余不变；种子 1–6 共 12 次；tag `e4_vmax1_seed*`、`e4_vmax3_seed*` | 用户 2026-12-29 确认选 v_max：单参数（仅 `MincoMpcParams.v_max`，软惩罚 + 后检查上界 ×1.05），直接对应“制动距离相对量程”待验证假设；R_sense 扫描会同时改信息增益半径、射线数角分辨率约束（R=6 需 ≥377 射线）与 L_horizon 理由，属多因素 ✅ |
| 重复一致性 | 主配置 seed1（`e4_repeat_seed1`，对比 `e3_seed1`）与 λ=0 seed1（`e4_repeat_lambda0_seed1`，对比 `e4_lambda0_seed1`）各重跑 1 次 | 用户确认 2 次；比对 metrics 全部确定性字段（排除 `replan_ms_*`、`minco_ms_*`、`mpc_ms_*`）与 log.csv 逐格（排除 `replan_ms` 列）✅ |
| nofrontier 补充 | E3 的 6 次 nofrontier 运行（阈值 2.0）作为补充行进 summary，不参与主表 | 用户确认 ✅ |
| 统计与表格 | 均值 ± 样本标准差（n−1）；失败运行按实际记录值计入并标 outcome；`out/summary.csv` + `out/tables/*.{csv,md,tex}` 自动生成 | 用户确认 ✅；脚本 `tools/e4_summary.py` ✅ |
| 运行工具 | `explore_eval/e4_batch`（单运行、命令行读配置、输出与 E3 同格式）；`tools/e4_run.py`（20 次新运行，-j 12，wall=636.3 s） | 新增；不改 E3/E2 算法与参数 ✅ |
| E4 检查 | 6/6 PASS（runs 完整、E3 配置复用一致、E4 配置符合设计、run 完整性、两组重复 IDENTICAL） | `out/e4/e4_checks.csv`、`out/logs/e4_summary_stdout.log` ✅ |

## E5：出图与材料审计（2026-12-29，用户确认继续）

| 项目 | 取值 | 理由 / 状态 |
|---|---|---|
| 快照导出（仅记录/绘图） | 环境变量 `E5_SNAP_DIR=<dir>` + `E5_SNAP_TIMES="4,12,24,40"`（逗号分隔仿真秒）；在 `t ≥ 时刻` 的首个控制步（重规划之后）写 `snap_<k>.txt`：已知地图三态、前沿簇（`detect_frontiers`，同选择器检测器）、当前目标、全局 A* 路径、局部 MINCO 轨迹 0.02 s 采样、机器人位姿 | 只读，不改变仿真；不设环境变量时不执行任何操作；已验证（启用/未启用两种情况下 seed1 与 `e3_seed1` 逐字段 IDENTICAL，`out/logs/e5_det.log`）✅ |
| 真值轮廓（仅评价/绘图） | `Simulator::truth_obstacle_outline()` 返回真值障碍边界线段 `{x1,y1,x2,y2}`（真值栅格仍私有，规划器不调用） | 用于快照图「真值障碍轮廓」；task_spec 第 7 节要求 ✅ |
| 快照时刻 | e3_seed1（λ=0.5，seed1）t = 4 / 12 / 24 / 40 s（均为 `T_replan=0.5 s` 整数倍，快照在刚完成重规划后，`t_rel=0`） | 4 张覆盖 0.176/0.477/0.733/0.792 各阶段 ✅ |
| 图规格 | 快照图 `explore_eval/e5_figs` 手写矢量 SVG（rect/line/polyline/polygon/circle/text，无位图）；曲线图 `tools/e5_curves.py`（系统 `/usr/bin/python3` + matplotlib 3.5.1）输出 SVG+PDF 矢量；带坐标轴标签/单位、图例、seed/参数标注 | task_spec 第 7 节；所有图矢量、A4 缩放可读 ✅ |
| 失败案例图 | 不生成（最终 E3/E4 无失败运行） | task_spec 第 7 节「如果有失败运行」不适用；`out/e5/e5_checks.csv` 记录 ✅ |
| 审计与素材 | `tools/e5_audit.py` → `out/e5/e5_checks.csv`（27/27 PASS）；`docs/e5_audit.md`（要求逐条矩阵 + 图清单 + 复现命令）；`docs/report_materials.md`（报告素材清单） | 不写报告正文 ✅ |
