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

## 追加需求（2026-12-07）：最高 1.2 m/s

现场要求最高 1.2 m/s。排查发现两层限制：
- **驱动** `/opt/xzrobot/configs/driver_calib.yaml` 的 `MaxXVel: 0.5`（驱动会把 cmd_vel 压到 0.5），
  `MaxXAcc: 1.2`、`MaxWAcc: 1.0`。导航配再高也没用，必须同步改驱动配置并重启驱动。
- **导航速度剖面/前馈**：只改 `max_velocity_x` 会在弯道前 1.8 m 就把角速度打满（前馈曲率用
  `v*lookahead_time`），切弯 30 cm+。改为：
  - `beginFollowPath`/`applyPlanningResult` 用 `parameterizeTrajectory` 生成速度剖面
    （弧长窗口曲率 + `v<=w_max/kappa` + 前向/后向加减速），写回 `velocity_x`（幅度=参考速度）；
  - LQR 直接跟随 `|velocity_x|`；前馈曲率只预瞄固定 `lqr_feedforward_preview_m=0.25`
    （不再随速度放大）；
  - 速度上限 1.2、`max_velocity_theta=1.0`、`max_accel_x/theta=1.0`、`movebase_default_speed=1.2`；
  - app 请求的速度现在被尊重（`computeVelocityCommand` 用 `min(action_speed_, max)`），
    所以 navi_cmd=1 的 0.8 不会被抬到 1.2；
  - 安全：`safety_brake_decel=1.0`（动态 stop 区按 v²/(2a)+v*0.2+0.15，1.2 m/s 约 1.1 m 前），
    `clearance_brake_decel=1.0`。

5L seg0 离线（新 LQR + 速度剖面 + jerk 限制，理想独轮车）：

| vmax | 用时 | 平均速度 | 峰值 | 横向 p95 | jerk max | 航向角加速度 |
|---:|---:|---:|---:|---:|---:|---:|
| 0.5 | 40.4 s | 0.43 | 0.50 | 6.2 cm | — | — |
| 0.8 | 29.1 s | 0.59 | 0.80 | 6.7 cm | — | — |
| **1.2（当前：max_w 1.0 / accel 0.8 + 闭环起步修正 + 低速防打转）** | **21.3 s** | **0.82** | **1.20** | **10.3 cm** | 7.3 | 0.8 |
| 1.2（尝试 1.5/1.0 + 0.5m 最近点窗口） | — | — | — | — | — | — |

原版 0.3 m/s 是 75.7 s / 16.7 cm；当前 1.2 在同一条路径上快 3.6 倍。
起步：修正闭环末端减速后 1.2 s 到 1.0 m/s（现场旧版 3.8 s 才到 0.3）。
**教训**：0.5 m 最近点窗口 + max_w 1.5 在内部 U 形掉头会让 idx 卡住、横向反馈把角速度
打满（现场 v=0、w=-1.5 原地转 530°）。已回退 2.5 m 窗口、max_w 1.0，并加
`v<0.1 -> |w|<=0.55` 的低速保护；后续提速/转角优化必须单变量 + 短程实车验证。
弯道/U 形掉头由剖面降到 0.4–0.6（`w_max/kappa` 和横向加速度 0.8 m/s² 决定），直线才到 1.2。
**生硬问题**（现场 0.5 版反馈）：旧版弯道 `|kappa|>1 → 0.15` 的台阶速度 + 加速度从 +a 瞬跳 -a；
新版用速度剖面（前后向加减速积分）+ 速度整形 jerk 限制（`velocity_shaper_jerk_v=4`、
`jerk_w=8`）+ `max_accel_x/theta=0.8`，jerk 峰值 15.2→6.7，转弯/直行衔接连续。

**待现场验证**：驱动 1.2 的制动距离（`safety_brake_decel` 先按 1.0 保守）、1.2 下 SLAM matching、
完整 5L 任务（三段）用时与贴线。第一次必须有人守着急停。

## 2026-12-07 19:00 路径控制器切换为 nav2 RPP（完整算法）

反复 LQR 调参在 1.2 m/s 下暴露：LQR 的误差点在最近点、前馈曲率预瞄和速度剖面都是拼出来的，
内部 U 形掉头/起步/转弯衔接不够好，且 0.5m 最近点窗口 + 1.5 rad/s 会打转。改为
**nav2 Regulated Pure Pursuit (RPP)**（`rpp_controller.cpp`，仓库已有完整实现）：

- 弧长参数化 + 方向（前进/倒车/原地旋转 cusp）+ 单调进度窗口；
- 解析差速反馈（pure pursuit + 曲率限速 `v<=sqrt(a_lat/|κ|)`）；
- 自适应前瞻 `L=v*lookahead_time` 夹 [0.3,0.9]，低速自动缩短；
- timed trajectory 速度前馈（`setTrajectory`，节点在 `beginFollowPath` 里下发剖面）；
- footprint 扫掠检查（局部 costmap）+ 窄口直穿（清洁路径关闭 `door_lane_enabled`）；
- 闭环路径到达保护：`idx_+3 >= size` 才判到（否则闭环起点=终点会第一步就“到达”）。

### 19:31 实车：seg0 好、seg1 不沿路径（关键教训）

拆 bag 得到（按 path.json 三段做单调匹配）：

- **seg0 延边完美**：横向 mean 4 cm / p95 8 cm / max 12 cm，17.66 m 用时 ~36 s；
- **seg1 内部螺旋失败**：横向 mean 0.24 / p95 0.99 / max 1.22 m，46 s 只推进 21.6 m；
  实车 |w|>0.6 时实际线速度中位数 **0.60 m/s、p90 0.98 m/s** —— 0.40 m 半径掉头却用
  0.6–1.0 m/s 冲进去，必然切弯。

根因不是采样算法本身，而是**进度索引在切弯时滞后 2–3 m**：旧 `updateProgress` 取
“最近顶点”，车切内角时最近顶点停在弯顶；而速度/限速按 `traj_[idx]` 取，于是
“还在直道 → 不减速 → 切得更狠 → idx 更滞后”正反馈。之前离线报的 15.8 cm 是
用控制器自身 idx 量误差（idx 滞后会把误差量小），不可信。

### 修复（2026-12-07 20:00）

1. **投影进度**：`updateProgress` 把位姿投影到路径折线（线段投影，非最近顶点），
   得到准确弧长且单调前进，cut 内角也不再滞后；
2. **弯前制动预瞄**：`computeSpeedLimits()` 预计算每点限速
   `min(vmax, sqrt(a_lat/κ), w_max/κ)`，再做反向可达性积分；
   `speedLimitAhead(v*0.2 + v²/2a + 0.2)` 取制动距离内最低速 → 进弯前就减速，
   不依赖 idx 是否已经“走进弯里”；
3. 保留 `L=|v|*1.5` 与“航向偏差调速”（起步/被甩出后降速收敛，单测
   `MisalignedStartCrossesDoorAligned` 需要它）。

离线 5L @1.2（20 Hz + 100 ms 时延；10 Hz + 200 ms 同样 0.02 m）：

| 段 | 用时 | 平均速度 | 横向 mean | p95 | 最大 |
|---|---:|---:|---:|---:|---:|
| seg0 延边（17.66 m） | 25.3 s | 0.69 | 4 cm | 8 cm | 10 cm |
| seg1 内部（58.71 m） | 98.1 s | 0.59 | **2 cm** | **10 cm** | **11 cm** |

角加速度 0.6/0.8/1.0/1.2 都稳定（0.4 才失稳）；RPP 单测 3/3 通过。
完整 5L 任务预计 ~2:15–2:30（含 3 次段间连接）。单点导航仍用 LQR（设备原调参）。

### 20:09 实车仍然“切弯” — 掉头速度被二次降速压到 0.2

seg0 横向 mean 9cm / max 25cm；seg1 前 31 秒仍在 U 形掉头处偏出。逐拍对比
`/cmd_vel` 与 `/odom`：掉头时**指令 v=0.20、w=1.00**，实际也跟得上。问题在这里：
w 只有 1.0，v=0.2 → 转弯半径只有 **0.20 m**，而 path.json 的掉头半径是 **0.40 m**。
车转得比路径**更急**，于是切到弯内侧，出弯再往外甩 → 下一条车道偏 0.5 m，看起来就是“切弯”。

二次降速来自“航向偏差调速”：弯里航向误差大 → 在曲率限速 (0.40) 之上又乘了一个
0.5 的比例 → 0.20。修复：

1. **弯里不再叠航向调速**：`v_preview` 已被曲率压低时 (`<0.95*vmax`) 直接用曲率限速，
   让转弯半径 = 路径半径；
2. **角速度留 15% 余量**：曲率限速用 `0.85*w_max/κ`（半径仍 = 1/κ，但 w 不到打满，
   有修正能力，避免实际切内角）；
3. **时延补偿**：实测 `cmd_vel → odom` 约 0.16s（1.2m/s ≈ 19cm），用当前底盘 (v,w)
   把控制参考位姿前推 0.12s。

离线 5L @1.2：延边 26.1s/0.67/3.8cm；内部 87.0s/0.67/**3cm（p95 9cm, max 11cm）**；
RPP 单测 3/3。设备 `.so 8e094cc7` 已装并重启；待现场复核 U 形掉头是否贴线。

### 20:43 现场要求转弯再快 — 提高角速度/角加速度上限

原转弯速度 = `min(sqrt(a_lat/κ), 0.85*w_max/κ)`：0.40m 半径 (κ=2.52)、w_max=1.0
→ **0.34 m/s**。现场反馈仍偏慢。底盘实测最大角速度 ~1.16 rad/s，所以 0.40m
半径的物理上限就是 **~0.46 m/s**；再快只能切弯。

调整（配置，不改算法）：
- `max_velocity_theta 1.0 → 1.2`
- `max_accel_theta 0.8 → 2.0`（角速度爬坡是瓶颈；实测 dw/dt 能到 ~2，原先 0.8 太保守）
- `max_accel_x 0.8 → 1.0`、`lqr_lat_accel/path_max_lat_accel 0.8 → 1.0`
- 曲率限速余量 0.85 → **0.92**：v = 0.92·1.2/2.52 ≈ **0.44 m/s**（+28%）

离线：内部段 90.5s/0.71/17cm（更快但比 0.34 版的 3cm 略松）；`ath=2.0` 是关键，
`ath=1.0` 时 0.44 会切弯（T=109s、48cm）。单测 3/3。设备 `.so 9e02c8d6`。





- 代码/单测完成；核心全部单测与 HEAD 基线一致（仅有 6 个 HEAD 就存在的本机环境失败）。
- 设备 14003AO3：nav 源码同步 → `catkin_make`（BUILD_RC=0）→ 安装 node/.so/config →
  `rosparam load` + kill 节点让 roslaunch respawn。验证：参数 0.5/0.5/0.15/0.40/0.5、
  二进制含 `FAILED_SEGMENT_PLAN`、SLAM 仍 LOCALIZED（matching 0.976）。
- 1.2 m/s 追加（同日）：驱动 `MaxXVel 0.5→1.2` + 导航 1.2/1.0/1.0 + 速度剖面/固定预瞄；
  离线 seg0 24.4 s / 7.7 cm。待装设备 + 现场有人值守跑一次。

