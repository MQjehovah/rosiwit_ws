# ROS1 导航架构（rosiwit_navigation_ros1）

> 面向维护/扩展：先看数据流，再看每层职责与扩展点。当前默认配置是
> `planner=astar/hybrid`、`controller=rpp`、`path_controller=rpp`。

## 1. 分层

```
ROS 接口层  ros1_ws/src/rosiwit_navigation_ros1
  ├─ 话题/服务/action: /map /scan /cloud /odom /tf /initialpose
  │                    /move_base_simple/goal /RobotNaviCmdAction /movebase_cmd_vel
  ├─ 参数/launch/config
  └─ 节点编排: 任务状态机、恢复、诊断、指令整形/安全

核心算法层  src/rosiwit_navigation（ROS 无关，可单测）
  ├─ nav_core: types / path / costmap / footprint / safety / EKF / metrics
  ├─ global_planner: astar / navfn / hybrid_astar
  ├─ local_planner: rpp / lqr / mppi / dwa / teb / nmpc / pure_pursuit / diff_drive
  ├─ support: path_smoother / path_centering / trajectory_parameterizer / speed_profile
  └─ coverage: CoverageGrid + zone planner（独立包）

覆盖规划层  src/rosiwit_coverage_planner
  ├─ ZonePartitioner（门洞分区）
  ├─ ZoneCoveragePlanner（整区弓字）
  └─ PolygonCoveragePlanner（规则多边形/孔洞）
```

## 2. 数据流

1. **输入**
   - `/map` → 全局代价地图（静态层 + 膨胀）；`/scan`、`/cloud` → 局部障碍层；
   - `/odom` + TF → 位姿/速度；`/tracked_obstacles` → 动态障碍；
   - Action/`move_base_simple` → 任务（单点、两点、多段清洁路径、整图覆盖）。

2. **规划**
   - 单点/自由导航：`astar`/`navfn`/`hybrid_astar` → `core::Path`；
   - 清洁多段：path.json 分段 → `follow_segments_`，段间 A* 连接；
   - 整图覆盖：`CoverageGrid::buildRoute`（节点内）或独立 `ZoneCoveragePlanner`（工具/ROS2）。

3. **控制**
   - 每个任务选一个 `IControllerStrategy`：
     - `rpp`：默认路径跟踪，解析反馈 + 曲率限速 + 路径避障；
     - `lqr`：密集路径贴线，支持倒车；
     - `mppi`：采样 MPC，动态障碍/绕行；
     - `dwa`：低速备用；
     - `teb` / `teb_local`：弹性带/官方 TEB；
     - `nmpc`：iLQR 非线性 MPC；
     - `pure_pursuit` / `diff_drive`：简单兜底。
   - 路径速度剖面：`speed_profile`（jerk 受限、曲率/侧向加速度约束）写回
     `PathPoint::velocity_x`，控制器按需消费。

4. **安全/输出**
   ```
   controller → applyClearanceSpeedLimit → velocity_shaper
              → (可选 CBF) → applySafety(collision monitor) → /cmd_vel
   ```
   - `velocity_shaper`：加速度/jerk 整形；
   - `CbfSafetyFilter`：可选，平滑减速/让行；`applySafety` 仍是最后硬闸（STOP/超时）；
   - `commandWatchdog`：无指令超时回零。

5. **状态/诊断**
   - `PoseEkf`（可选）+ `PoseBuffer`：位姿平滑/时延补偿；
   - `MotionMetrics`：jerk/横向加速度/跟踪误差/停车次数，写诊断与 CSV。

## 3. 控制器能力契约

| 控制器 | footprint | 多方向/cusp | 原地旋转 | 备注 |
|---|---|---|---|---|
| rpp | ✓ | ✓ | ✓ | 默认 |
| lqr | ✓ | ✓ | ✓ | 密集路径 |
| mppi | ✓ | ✗ | ✗ | 采样控制 |
| dwa | ✓ | ✗ | ✗ | 低速 |
| teb/teb_local | ✓ | ✓/✗ | ✓/✗ | 官方 TEB 支持动态障碍 |
| nmpc | ✓ | ✗ | ✗ | iLQR，不支持倒车 |
| pure_pursuit | ✗ | ✓ | ✗ | 兜底 |
| diff_drive | ✗ | ✓ | ✗ | 兜底 |

新增控制器必须实现 `IControllerStrategy` 并在
`navigation_factory.cpp` 注册；能力声明会改变规划器是否生成倒车/cusp。

## 4. 关键扩展点

- **新增控制器**：`src/algorithms/local_planner/<name>_controller.{hpp,cpp}` +
  工厂注册 + 单测；节点用 `controller_name`/`path_controller_name` 选择。
- **新增全局规划器**：实现 `IPlannerStrategy`，在 `navigation_factory.cpp` 注册。
- **新增代价地图层**：`ICostmapLayer`，在 `LayeredCostmap` 配置；注意 unknown 语义。
- **新增安全策略**：`safety_monitor` / `cbf_safety_filter` / `velocity_shaper`
  三处职责不同，不要重复限速。
- **新增速度规划**：`speed_profile` 输出 `v/a/κ/w`；节点 `applySpeedProfile` 是唯一入口。
- **新增指标**：`motion_metrics` 只读采样，不参与控制。

## 5. 已知架构问题（待逐步收敛）

1. **线程/锁**：控制、安全、看门狗仍在单 spinner；扫描/点云重回调会阻塞控制。
   目前 tracker/controller 的关键访问已加锁，但更彻底的做法是独立控制线程/队列。
2. **覆盖三套实现**：`CoverageGrid::buildRoute`（ROS1 节点）、
   `ZoneCoveragePlanner`（mapB 验证/ROS2）、`zone_decomposer/zigzag`（旧）。
   需要 A/B 后收敛为一套。
3. **局部 costmap 5Hz vs 控制 20Hz**：控制器看到的障碍有 ~200ms 滞后；
   安全层用新 scan 兜底。可提到 10Hz 或控制拍内更新。
4. **多段路径**：段间连接失败只重试一次；`buildBackAndForthPath` 只处理首个折返；
   FOLLOW_PATH 分段未复用 `pathFootprintClear`/centering。
5. **重复限速**：`applyClearanceSpeedLimit`、`applySafety` 减速、控制器
   `setVelocityLimit` 三处叠加，易过刹。
6. **参数面大**：`default.yaml` 数百项；建议按模块分组/生成校验。
7. **测试**：核心控制器有单测，但节点级流水线、覆盖 buildRoute、多段衔接缺回归。

## 6. 建议的演进顺序

1. 线程/锁收敛（控制+安全+watchdog 独立队列，统一 tracker/controller 锁）。
2. 覆盖实现收敛（先给 `CoverageGrid::buildRoute` 补回归，再决定去留）。
3. 多段路径补齐（全部折返、FOLLOW_PATH 足迹校验、失败走 recovery）。
4. 限速职责收敛（安全层只 STOP，CBF/控制器负责平滑减速）。
5. 节点级 5L/多段/避障回放测试。
