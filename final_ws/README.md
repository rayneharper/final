# final_ws — 未知环境探索（C++ / ROS2）

## 环境

- Ubuntu 22.04, ROS2 Humble (`/opt/ros/humble`), g++ 11.4, CMake 3.22, Eigen 3.4
- 构建必须用系统 python（`python3` 默认指向 conda，缺 `catkin_pkg`）

## 构建

```bash
source /opt/ros/humble/setup.bash
export PATH=/usr/bin:$PATH
cd /work/wuyuxuan/final/final_ws
./build.sh
```

## 包

| 包 | 作用 |
|---|---|
| `explore_core` | 纯 C++ 算法库：地图（复用 hw1/hw2）、`KnownMap` 三态栅格、`Simulator` 真值 + 360° 激光；后续加前沿检测、目标选择、MINCO、MPC、Plant、指标 |
| `explore_eval` | 验证门/实验可执行：`e0_check`，后续 e1_check、e2_check… |
| `explore_ros` | ROS2 节点 / launch / RViz（E2/E3 起加入） |

## E0 运行

```bash
source /opt/ros/humble/setup.bash
source /work/wuyuxuan/final/final_ws/install/setup.bash
cd /work/wuyuxuan/final
final_ws/install/explore_eval/lib/explore_eval/e0_check --out out/e0
```

输出：`out/e0/e0_summary.csv`、`out/e0/seed{1..6}_known.csv`（三态地图快照 0/1/2）。

## E1 运行

```bash
source /opt/ros/humble/setup.bash
source /work/wuyuxuan/final/final_ws/install/setup.bash
cd /work/wuyuxuan/final
final_ws/install/explore_eval/lib/explore_eval/e1_check --out out/e1
```

输出：`out/e1/e1_summary.csv`、`out/e1/snapshots.csv`、`out/e1/seed{1..3}_step*.svg`（固定部分已知地图快照，供人工核对前沿）。

## E2 运行

```bash
source /opt/ros/humble/setup.bash
source /work/wuyuxuan/final/final_ws/install/setup.bash
cd /work/wuyuxuan/final
final_ws/install/explore_eval/lib/explore_eval/e2_check --out out/e2
```

输出：`out/e2/e2_summary.csv`、`out/e2/e2_gates.csv`、`out/runs/e2_seed*/{config.json,log.csv,metrics.json,coverage.svg,final_map.svg}`（12 次运行：6 标准 + 6 关闭覆盖阈值的无前沿门控运行）。可选 `--seeds 1,2` 只跑指定种子。
