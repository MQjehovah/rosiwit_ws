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
     - `mppi`：采样 MPC（2026-12-09 重写：参考序列 + 残差热启动、间隙梯度、选边；
       `current_velocity` 必须传上一拍实际下发的指令，见
       `IControllerStrategy::usesCommandedVelocity`）；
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
| mppi | ✓ | ✗ | ✗ | 采样控制；要求 `usesCommandedVelocity()` |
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

## 5. 已知架构问题（已处理/待处理）

**已处理（2026-12-08）**
1. 控制/看门狗已移到独立 `ros::CallbackQueue` + `AsyncSpinner`，scan/cloud 重回调
   不再阻塞控制环；控制/任务/位姿历史加了 `state_mu_`、`pose_hist_mu_`。
2. ROS1 节点里从未调用的 `coverage_planner_`(A*) 与 `buildCoverageCostmap()` 已删除；
   在线增量覆盖统一走 `CoverageGrid::buildRoute`，离线全图走 `ZoneCoveragePlanner`。
3. 局部 costmap 默认 10Hz（原 5Hz），控制器障碍滞后减半。
4. 多段路径：`buildBackAndForthPath` 多折返时不再丢尾段；FOLLOW_PATH 分段补
   ESDF 居中 + 足迹复核告警；段间连接失败先 recovery 一次。
5. 限速单源开关：`safety_slowdown_enabled: false` 时安全层只 STOP，平滑减速交给
   clearance/CBF；默认仍保持旧的双层行为。
6. CBF/TEB 动态障碍已接线；控制器 reset/终点/除零/A* 权重等一致性修复。
7. MPPI 重写为真正的 MPPI（2026-12-09）。旧实现的问题（生产链路离线复现）：
   每拍把标称序列覆盖成纯跟踪前馈（等效带噪声的 pure pursuit，弯道横向误差
   0.18/0.22m）、`lambda=0.5` 对上千年量级的障碍项使权重塌到单样本、
   footprint-aware 模式下控制器只拿到 0/100 raw 图（间隙代价没有梯度）、
   采样起点取 `max(里程计, 自己上一拍输出)`（被安全层压停后仍按 0.8m/s
   推演）、重规划按比例保留进度索引、低速时进度索引冻结导致冲过终点。
   正对路径的障碍左右对称，加权平均回到直行 —— 增加选边（带滞回）。
   回归：`test_mppi_production_chain`（default.yaml 参数 + 节点真实处理顺序：
   clearance 限速 / 整形 / SafetyMonitor）。
8. RPP 横向偏移无解时的兜底：全局 A*（叠加局部实时障碍）沿原路径在障碍
   远端之后找重入点，拼接后继续 RPP（`avoid_replan_enabled`）。
9. MPPI 审核修复 + 多段路径整条进度（2026-12-09 晚）：
   - 进度索引冻结（车在 idx 前方 >0.5m 时候选恒为窗口末端、永远超限额）→
     候选明显更近就直接追，否则按限额爬；原地旋转后 `setPath` 重新播种
     同一条路径保留进度；
   - 倒车弯道：探测弧长用 |v|、角速度前馈 = 有符号曲率 × |v|；`curvatureAt`
     改为有符号（无速度剖面时右转不再往左打）；
   - 靠泊阈值与 `isGoalReached` 统一；碰撞样本的截断尾部不再参与平均；
     全样本同步碰撞时按速度决胜；`normAngle` 对 ±inf 用 `std::remainder`；
     sigma 下限 1e-6；`vmin/vmax/base_v` 移到换向判断之后；
   - 窄门停车陷阱：参考路径可通行时间隙目标 = 参考轨迹自己的间隙（下限
     0.15m），参考被挡（时域内碰撞或路径前方 5m 压障碍）才用全局 0.35m；
   - `execution_index` / `execution_percent` 改为**整条多段路径**的进度
     （`movebase::WholePathProgress`：原始段点串成一条路径，段内只向前搜索，
     连接/绕行时保持），局部路径切片仍用控制器在当前路径上的下标。

**仍需后续**
1. 覆盖包内旧 `zigzag/spiral/zone_decomposer` 仍保留（ROS2/历史测试使用），
   尚未与 `ZoneCoveragePlanner` 做统一 A/B 后删除。
2. 多折返段目前是"保持原路径前进"，不是把每个折返都转成倒车段；需要按段类型区分。
3. 主 spinner 上的 scan/voxel 处理仍可能延迟 `diagnostics`/action 回调（控制已不受影响）。
4. 参数面大、节点级流水线回归仍不足（MPPI 已有一条，其它控制器/恢复链路没有）。
5. 安全层 STOP 把线速度和角速度一起清零：车在障碍前被停住后连转向也被禁止，
   只能等 recovery。新 MPPI 靠"提前让开"避免进入这个状态，但没有从根上解决；
   改安全层语义需要实车验证。
6. 仓库里 3 个与本次无关的既有失败单测：`test_coverage_grid`
   （行段 y 偏差 0.225）、`test_hybrid_astar`（FootprintRejectsGoalTooCloseToWall）、
   `test_safety_monitor`（StoppedCommandUsesForwardZoneNotRotationCircle，
   与 2026-10-28 的旋转区判定改动不一致，测试已过时）。
7. MPPI 贴障碍瞬间有效样本数仍会降到个位数（权重被碰撞/间隙项压尖），
   行为正确但转向有噪声; 后续可以加一次"二次迭代"或加大 lambda 做权衡。
8. `execution_index` 改成了整条路径下标后, 断点续扫要按新语义使用:
   `path_segment_index` 仍是段号, `execution_index` 是整条路径的点下标
   (app 侧若有"段内下标"的用法需要相应调整).

## 6. 建议的演进顺序

1. 线程/锁收敛（控制+安全+watchdog 独立队列，统一 tracker/controller 锁）。
2. 覆盖实现收敛（先给 `CoverageGrid::buildRoute` 补回归，再决定去留）。
3. 多段路径补齐（全部折返、FOLLOW_PATH 足迹校验、失败走 recovery）。
4. 限速职责收敛（安全层只 STOP，CBF/控制器负责平滑减速）。
5. 节点级 5L/多段/避障回放测试。
