# 沿清洁路径多段执行 + LQR 贴线/抖动改进（2026-12-07）

## 背景（14003AO3 2026-12-07 任务实测）

任务路径 `path.json` 3 段：827 点/17.66 m（延边闭环）、1185 点/58.71 m（内部弓字）、
196 点/3.93 m（收尾），共 80.30 m。实际只跑了第 0 段就 `Task Finish, 任务完成`。

- 我们的 `startActionFollowPath()` 只执行 `segments[action_goal.path_segment_index]`，
  结束后直接 `finishTask(RESULT_SUCCESS)`；厂商 `RobotMovebaseNode` 在每段完成时
  `path_segment_index+1`，A* 到下一段起点续跟，最后一段才 `setSucceeded`。
- 速度：app 请求 0.8 m/s，nav 配置 `max_velocity_x=0.30`，日志 `收敛到 0.30`；
  实测 0.235 m/s（17.66 m/75.2 s），bag 均值 0.224 m/s。
- 抖动：SLAM 位姿高频残差 RMS 5.7 mm / yaw 0.07°（不是 SLAM）；`/cmd_vel` 角速度
  3 s 峰峰值中位 0.19 rad/s，仿真复现 0.196；航向摆动 3 s 峰峰值中位 10.4°。
  离线 A/B：横向误差/航向误差都用**最近点**（而不是 0.45 m 前视点）、切线/曲率用
  **弧长窗口** + kappa 低通后，同样速度航向摆动 10.4°→6.7°，贴线 p95 16.7 cm→6.3 cm；
  0.5 m/s 时 14.7°→7.4°、18.9 cm→9.2 cm。

## 目标

1. `navi_cmd=3` 按厂商语义执行路径文件里的所有段（从 goal 的段号开始），最后一段才回
   `result=1`；段号/进度反馈正确；取消/失败/回滚可用。
2. LQR 贴线：误差用最近点、切线/曲率用弧长窗口（与路径点距无关）+ kappa 一阶低通，
   参数可配；不改变倒车/折返、末端对齐、安全层的行为。
3. 速度上限 0.30→0.50 m/s（app 的 high 仍请求 0.8，被收敛到 0.5）。
4. 验证：核心单测（LQR 闭环、段序列）；离线仿真（原路径 + 合成直道）；
   设备上 catkin 编译 + 单段/多段实车冒烟；bag 量化（横向误差、航向摆动、任务用时）。

## 非目标

- 不改 app/coverage planner；不改 SLAM。
- 不追 0.8 m/s：仿真 0.8 时航向摆动 0.65 rad/s、直道误差 12 cm，需要更强的轨迹优化/
  MPC 或更大幅度的重调，另开任务。
- 不动速度规划/加速度限幅/安全层参数（除速度上限）。
- 不改 `ROS2` 侧（ROS2 包只读配置；本次先 ROS1）。

## 决策

- **多段执行的状态机放在 ROS 节点**（`rosiwit_navigation_ros1_node.cpp`），不进核心库：
  它依赖全局规划器、当前 costmap、action server。核心库只放纯逻辑的段序列 helper。
- **段间连接**：从当前位姿到下一段起点用现有全局规划器（`async_planner_`，与 NAVIGATE
  相同 profile）规划，目标朝向 = 下一段起点的切线；把“连接路径 + 下一段”合成一条
  FOLLOW_PATH 路径交给控制器。若下一段起点就在 `xy_goal_tolerance` 内，直接续跟，
  不规划连接（闭环段常见）。
- **反馈语义**：`execution_path_segment_index` = 当前段号；`execution_percent` =
  当前段内控制器进度（连接段显示 0）；只有最后一段完成才 `result=1` 并回
  `execution_percent=1.0`。与厂商“每段 wash_percent 重置”一致。
- **失败处理**：连接规划失败 → 沿用现有 `startRecovery()`（倒车/转向恢复）重试一次；
  仍失败 → `finishTask(RESULT_PLAN_FAILED)`（-4）；段内控制器失败/卡死 → 沿用现有
  recovery/失败逻辑，清空段队列。
- **LQR**：横向误差取 `idx_`（最近点）与最近点切线；航向参考取最近点切线（弧长窗口），
  曲率前馈取前视点（`la = lookaheadIndex(idx_, L)`，弧长窗口）。参数：
  `lqr_tangent_window_m=0.15`、`lqr_curvature_window_m=0.40`、`lqr_kappa_filter=0.5`。
  窗内点数由弧长累加决定，2 cm 和 5 cm 点距行为一致。
- **速度**：`max_velocity_x: 0.50`，`max_velocity_theta: 0.5` 不变（0.5 m/s 仿真只有
  1.7% 的帧打满 0.5 rad/s）；`movebase_default_speed: 0.50`（沿路径 vel=0 时的默认）。
- **路径平滑**：核心给 `lqr_path_smooth_window`（米，默认 0 = 关）；本次不默认开启，
  因为内部弓字段有 180° 折返，平滑会圆角；先在实车 A/B 再定。

## 约束

- 厂商 action 字段（现场安装的 `xzrobot_ros_dependency`）不新增字段；`path_segment_index`
  已存在。
- 成功/失败都 `setSucceeded`，失败只在 `tracking_path_result` 体现（沿用）。
- 现场配置机制：nav 的 `default.yaml` 不是 deb 的一部分；本次改导航源码 + 装到
  `/opt/ros/melodic`，参数直接改安装目录的 `default.yaml`（已有备份）。
- 设备 14003AO3 可用；改完先备份节点/库/配置，再 catkin 编译/安装/kill 节点让 roslaunch
  respawn（不重启整机，SLAM 不掉）。

## 验证指标（离线 + 实车 bag）

- 单段：`result=1` 时 `execution_path_segment_index` = 最后一段；全部 80.3 m 都走。
- 贴线：直道横向 p95 ≤ 6 cm（原 7.3 cm @0.3、10.4 cm @0.5）。
- 抖动：航向 3 s 峰峰值中位 ≤ 7°（原 10.4° @0.3、14.7° @0.5）。
- 速度：同一条 5L 任务用时 ≤ 原 75 s 的 0.8 倍（只算延边段）；完整任务 ≈ 5 min → 3.5 min。
- 无 `TRACKING OVERLOADED`、无 nav ERROR、无安全层误停。

## 离线结果（2026-12-07，5L seg0 闭环仿真 + 合成路径）

5L 实际 seg0（827 点，2.1 cm 点距，17.66 m），理想独轮车 + 仓库 LQR，10 Hz：

| 版本 | 速度 | 用时 | 横向 p95 | 航向 3s 峰峰值中位 |
|---|---:|---:|---:|---:|
| 原版 | 0.30 | 75.7 s | 16.7 cm | 10.4° |
| 新版 | 0.30 | 76.7 s | 6.3 cm | 6.7° |
| 原版 | 0.50 | 58.4 s | 18.9 cm | 14.7° |
| 新版 | 0.50 | 60.1 s | 9.2 cm | 7.4° |

- 合成直道（2 cm 点距 + 3 mm 锯齿，起始 15 cm/5° 偏差，0.5 m/s）：
  新版稳态横向误差 2.4 cm、旧版 14.8 cm；干净直道新版 5 mm。
- 0.8 m/s 不放开：新版航向 3s 峰峰值 0.65 rad/s、直道误差 12 cm；需要更强轨迹优化。
- 单元测试：`test_lqr_dense_path` 3/3（旧版在锯齿路径用 14.8 cm 失败，说明用例能区分修复）；
  `test_follow_path_sequence` 4/4。

## 实施状态（2026-12-07）

- 代码/单测完成；核心全部单测与 HEAD 基线一致（仅有 6 个 HEAD 就存在的本机环境失败）。
- 设备 14003AO3：nav 源码同步 → `catkin_make`（BUILD_RC=0）→ 安装 node/.so/config →
  `rosparam load` + kill 节点让 roslaunch respawn。验证：参数 0.5/0.5/0.15/0.40/0.5、
  二进制含 `FAILED_SEGMENT_PLAN`、SLAM 仍 LOCALIZED（matching 0.976）。
- 待办：现场跑一次 5L 任务，bag 复核三段执行/贴线/用时；再决定 0.8 是否另开任务。

