里程碑 E2（2026-12-28）：滚动闭环最小可交付版本
================================================

状态：E2 验证门 3/3 PASS
  G1 至少一张图以 "no_frontier" 终止：6/12 次运行（覆盖阈值关闭的门控运行）outcome=no_frontier
  G2 真值碰撞 = 0（12 次运行合计；真值最小间距 0.374 m）
  G3 滚动记录完整（重规划/触发计数一致）+ 由被控模型 Plant 积分复现（replay 违例 0）

目录：
  src/                     final_ws/src 源码快照（explore_core, explore_eval）
  docs/                    docs/ 快照（params.md / work_log.md / provenance.md 等）
  results/e2_gates.csv     验证门结果
  results/e2_summary.csv   每次运行的指标汇总
  results/e2_check.log     e2_check 运行日志
  results/runs/<tag>/      config.json / metrics.json / coverage.svg / final_map.svg
                           （逐周期 log.csv 较大，未复制；可用下方命令重建）

复现：
  source /opt/ros/humble/setup.bash
  export PATH=/usr/bin:$PATH
  cd final_ws && ./build.sh
  source install/setup.bash   (需重新指向本项目 final_ws)
  final_ws/install/explore_eval/lib/explore_eval/e2_check --out out/e2

说明：
  - 默认参数（已确认）：T_replan=0.5 s，覆盖率阈值 0.95，超时 300 s（仿真时间），
    传感器与 T_replan 同步；被控模型沿用 hw2 Plant（k_drag=0.5, tau_lag=0.1, dt_sub=0.001），
    dt_mpc=0.05 s。
  - 标准 6 次运行（seed 1..6）均以 coverage_threshold 终止；
    为验证“无前沿”终止路径，另加 6 次覆盖阈值关闭（2.0）的门控运行（tag 后缀 _nofrontier），
    均以 no_frontier 终止（覆盖率 0.995–0.999）。
  - 简单路径跟随器：A* 路径（格心折线）+ 弧长投影跟踪 + 停止速度曲线 + 规划地图净空限速
    （v_max=2.0 m/s, |u|<=5.0 m/s^2）。
