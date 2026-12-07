# 实施计划：沿清洁路径多段执行 + LQR 贴线/抖动改进

Spec: `docs/superpowers/specs/2026-12-07-followpath-multisegment-and-lqr-tracking-design.md`

## Task 1 — LQR 核心：误差点 / 弧长窗口 / kappa 低通

文件：
- `src/rosiwit_navigation/include/rosiwit_navigation/nav_core/types.hpp`（ControllerConfig 新字段）
- `src/rosiwit_navigation/src/algorithms/local_planner/lqr_controller.{hpp,cpp}`

做：
- `ControllerConfig` 增加 `lqr_tangent_window`(0.15)、`lqr_curvature_window`(0.40)、
  `lqr_kappa_filter`(0.5)、`lqr_path_smooth_window`(0.0)。
- `pathTangent` 改为弧长 ±lqr_tangent_window；`pathCurvature` 改为弧长 ±lqr_curvature_window；
  kappa 按 lqr_kappa_filter 一阶低通（1=关）。
- 横向/航向误差改用 `idx_`（最近点）与最近点切线；曲率前馈仍取前视点。
- `setPath` 可选路径空间平滑（按弧长 ±window/2 的 x/y 滑动平均，0=关）。
- 保留倒车、|e_theta|>1.2 先转、末端/段末降速、aheadCost。

测试（新增 `src/rosiwit_navigation/test/test_lqr_dense_path.cpp`）：
- 合成 2 cm 点距、带 3 mm 锯齿的 12 m 直道 + 90° 弯；初始 15 cm/5° 偏差；
  v=0.5：6 s 后 |lateral| < 0.03 m、航向误差 < 6°；不发散。
- 直道稳态横向误差 < 0.02 m（有锯齿）/ < 0.01 m（无锯齿）。
- kappa 窗口对 2 cm 与 5 cm 点距的同一几何，估计值差 < 10%。

Verify：`cmake -S src/rosiwit_navigation -B build && cmake --build build && ctest --test-dir build -R lqr`

## Task 2 — 段序列 helper（纯逻辑）

文件：
- 新增 `ros1_ws/src/rosiwit_navigation_ros1/src/follow_path_sequence.h`
- 新增 `ros1_ws/src/rosiwit_navigation_ros1/test/test_follow_path_sequence.cpp`

做：
- `FollowPathSequence`：segments + start_index；`current()`、`hasNext()`、`advance()`、
  `index()`；`needsConnection(pose, tol)` 判断下一段起点是否在容差外；
  `compose(connection, segment)` 拼接（跳过重复点）。
- 单测：3 段顺序、起始段号、最后一段判定、连接拼接、空段/越界。

## Task 3 — 节点：navi_cmd=3 多段执行

文件：`ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp`

做：
- `startActionFollowPath()`：加载文件 → `FollowPathSequence`（起始 = goal.path_segment_index）
  → 取当前段，按原逻辑 `beginFollowPath(path)`。
- 段完成（FOLLOW_PATH SUCCEEDED）时：若 `hasNext()`：
  - 若下一段起点在 `goal_tolerance_xy_` 内 → 直接 `beginFollowPath(next)`；
  - 否则 `startSegmentConnection(next.start)`：用现有 `async_planner_` 规划到
    “下一段起点 + 下一段初始切线”的位姿；结果回来后 `beginFollowPath(connection + next)`。
  - 反馈/结果段号 = 当前段号；percent 用当前段控制器进度。
- 连接规划失败：`startRecovery()` 一次，仍失败 `finishTask(RESULT_PLAN_FAILED, "FAILED_SEGMENT_PLAN")`。
- `stopNavigation()`/取消/位姿跳变：清空段序列。
- 单段文件行为不变。

Verify：设备 catkin 编译；起节点后看启动日志 + 私有参数；用 5L path.json 做只读回放
（静态下发 goal 会动车，必须现场有人）。

## Task 4 — 配置

文件：`ros1_ws/src/rosiwit_navigation_ros1/config/default.yaml`
- `max_velocity_x: 0.50`、`movebase_default_speed: 0.50`
- 新增 `lqr_tangent_window_m: 0.15`、`lqr_curvature_window_m: 0.40`、
  `lqr_kappa_filter: 0.5`、`lqr_path_smooth_window_m: 0.0`
- 节点读取并注入 ControllerConfig。

Verify：启动日志 `config fingerprint` 带 controller=lqr；`rosparam get` 值正确。

## Task 5 — 离线回归

- 用 5L path.json seg0/seg1、以及合成路径，跑仿真对比：
  原版 vs 新版（lat95、航向 3 s p2p、用时、w 饱和率）。
- 记录到 spec/plan 或 `docs/analysis/`（可选）。

Verify：5L seg0 @0.5：用时 ≤ 62 s、航向 p2p 中位 ≤ 8°、lat95 ≤ 10 cm。

## Task 6 — 设备编译/安装

- 备份：`~/slam_deploy/backup_1207_nav/`（节点、librosiwit_navigation.so、config/default.yaml）
- 同步改动的源码文件到 `~/rosiwit_ws`（HTTP PUT）
- `cd ~/rosiwit_ws/ros1_ws && catkin_make --pkg rosiwit_navigation_ros1 -j2`
- 安装 node + lib + config；`kill` nav 节点让 roslaunch respawn（不重启整机）
- 检查：节点起来、`/slam/info` 正常、无 nav ERROR、参数正确。

Verify：`pgrep -af rosiwit_navigation_ros1_node`、启动日志、`rosparam get /robot_move_base/max_velocity_x`。

## Task 7 — 实车冒烟 + bag 分析

- 用户从 app 跑 5L 任务（有人看着）；同时用现有诊断 bag 或手动 `rosbag record` 记录
  `/curr_localization_pose /cmd_vel /odom /slam/info /local_path`。
- 分析：3 段是否都执行、段号/结果、贴线 p95、航向摆动、用时、过载/错误。
- 异常回滚：恢复备份节点/库/配置 + kill 节点 respawn。

Verify：任务跑完 80.3 m（延边 + 内部弓字 + 收尾）；指标达标；无过载。

## Task 8 — 文档/提交

- runbook 增加“nav 多段执行 + LQR 参数”小节；spec 补实测结果。
- 提交（不推送到远端，除非用户要求）。
