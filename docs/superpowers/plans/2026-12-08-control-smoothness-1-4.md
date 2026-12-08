# 导航流畅度/精细化 1–4 期实现（已完成）

**Goal:** 把“流畅/精细控制”的四项基础能力落到代码：①运动指标与日志 ②jerk 受限速度规划 + 曲率前馈 ③位姿 EKF + 时延补偿 ④NMPC 控制器。

**状态：** 四项模块完成、单测通过、核心库 `cmake/make` 通过；ROS1 节点已接线，设备端 `catkin_make` 因设备离线尚未执行。

## 交付

| 能力 | 文件 | 测试 |
|---|---|---|
| 运动指标 | `nav_core/motion_metrics.{hpp,cpp}` | `test_motion_metrics` 6/6 |
| 速度规划 | `nav_core/speed_profile.{hpp,cpp}` | `test_speed_profile` 9/9 |
| 位姿 EKF | `nav_core/pose_ekf.{hpp,cpp}` | `test_pose_ekf` 10/10 |
| NMPC | `local_planner/nmpc_controller.{hpp,cpp}` | `test_nmpc_controller` 8/8 |

合计 **33 个新测试全部通过**；核心库全量构建通过（含 Eigen）。

## 节点接线

- `applySpeedProfile()`：`speed_profile_backend=legacy|jerk`，默认 `jerk`；jerk 后端失败自动回退 legacy。
- `publishCommand()` 每拍采样 `MotionMetrics`；`/nav_diagnostics` 输出 `metrics`（summary），任务结束可写 CSV。
- `updateCurrentPose()`：`pose_ekf_enabled`（默认 false）时 predict+update；失败/中断回退原始 TF。
- `initController` 映射 `nmpc_*` 参数；工厂注册 `nmpc`。
- 新增 yaml：`path_max_jerk/path_max_decel/path_curvature_window`、
  `motion_metrics_*`、`pose_ekf_*`、`nmpc_*`。

## 离线验证

5L 路径（seg0 17.66m / seg1 58.71m，0.8 m/s）：

| 指标 | seg0 新 | seg0 legacy | seg1 新 | seg1 legacy |
|---|---:|---:|---:|---:|
| 用时 | 32.9 s | 24.0 s | 88.4 s | 82.4 s |
| jerk p95 | **3.03** | 14.04 | **1.43** | 3.53 |
| 最大侧向加速度 | **0.80** | 0.93 | **0.80** | 0.93 |
| 停住时间 | 2.8 s | 0.5 s | 0.6 s | 0.1 s |

新剖面更平滑、侧向加速度不超限；代价是弯道/起停更保守（seg0 +9s）。
5L 路径有 7cm 级跳点（换行/旋转标记），已加“跳点不参与 jerk 投影”的保护，并有回归测试。

NMPC 离线（自测）：直线横向 p95=0.000m；0.4m U 形 p95=0.028m、max|w|=0.64；
单次计算 ~0.02ms（horizon 25/3 迭代）。

## 使用

```yaml
# 默认：新速度规划 + 指标
speed_profile_backend: "jerk"
motion_metrics_enabled: true

# 启用 EKF（实车标定噪声后）
pose_ekf_enabled: true

# 启用 NMPC（替代 rpp；不支持倒车/cusp）
path_controller_name: "nmpc"
```

回滚：`speed_profile_backend: "legacy"`；`pose_ekf_enabled: false`；`path_controller_name: "rpp"`。

## 未完成/风险

- 设备 `/14003AO3` 当前离线，`catkin_make` 与实车验证未执行。
- NMPC 不支持倒车/cusp；clean profile 默认不倒车，free 模式慎用。
- EKF 默认关闭；开启前需按实际定位抖动标定 `pose_ekf_var_*`。
- 新速度剖面在 seg0 比 legacy 慢约 9s，属于“更平滑/更保守”的取舍，可按 `path_max_jerk`/`path_max_lat_accel` 调。

## 附：DWA 可用性修复（2026-12-08）

原 DWA 有 4 个问题，已修复：

1. **闭环/往返路径起步误判到达**：`computeVelocityCommand` 里只看“到路径终点距离”，
   5L seg0 起点≈终点，第一拍就返回 0 速、600s 不动。现在与 `isGoalReached` 一致，
   必须同时满足 `idx_+3 >= path.size()`。
2. **稠密路径进度被卡住**：原来固定 `idx_ += 2`，0.02m 点距只有 0.04m/拍（≈0.4m/s）。
   改为按本拍实际移动距离推进（兼容 0.02~0.08m 点距）。
3. **不跟随路径速度剖面**：节点已把曲率/jerk 限速写进 `velocity_x`，DWA 原来只按
   `max_vx` 冲。现在取前方 ~0.4-1m 的最小参考速度；首点/终点 0 做了特殊处理。
4. **点到点横向误差**：`pathCrossTrack` 用最近路径点，走在两点之间会被误判为偏线，
   导致“停在线上的旧点更便宜”。改为点到线段距离。

测试：`test_dwa_controller` 7/7（新增闭环起步、速度剖面跟随；修正原点到测试）。
参数：`dwa_sim_time / dwa_v_samples / dwa_w_samples / dwa_weight_*` 已进 yaml。

5L 离线（带新速度剖面，优化后）：

| vmax | seg0 用时/p95 | seg1 用时/p95 |
|---:|---|---|
| 0.4 | 49.0s / 4.5cm | 146.5s / 7.6cm |
| 0.5 | 52.5s / 8.3cm | 122.3s / 9.2cm |
| 0.6 | 108.8s / 12.8cm | 112.9s / 9.0cm |
| 0.8 | 54.6s / 8.5cm | 119.1s / 9.1cm |

优化点：进度改为跟随实际位移（不再按指令速度跑在车前方）、`findClosest`
前后窗口 ±40 点、点到线段横向误差、进度奖励/停顿惩罚、与路径切线偏差大时
先原地对正。0.8m/s seg0 p95 从 15.7cm 降到 **8.5cm**；0.6m/s 的蠕动从
134s 降到 109s。0.6 的 seg0 仍偏慢，是采样控制在 0.4m 掉头处的局部极小，
推荐 0.4-0.5 或直接用 RPP/NMPC。

结论：**DWA 可用**，推荐 0.4-0.5m/s；0.8m/s 在 0.4m 掉头处会外抛（RPP/NMPC 更贴线）。
默认控制器仍是 `rpp`，DWA 需手动切换。

## 附：2026-12-08 实车反馈后的默认调整

实车/现场反馈：
- MPPI 单点避障“只停不绕”；
- TEB 清洁路径避障效果差、转弯超调、速度不顺滑。

调整：
- `path_controller_name` 回退 `rpp`（5L 已验证），TEB 保留为可选；
- CBF 默认回退 `false`（避免安全滤波先刹停），`safety_slowdown_enabled` 恢复 true；
- MPPI：`sigma_w 0.25->0.45`、`obstacle_weight 0.3->3.0`、`path 8->6`、
  `heading 1.0->0.8`；并在代价里加入**跟踪障碍直接斥力**（0.7m 内），
  不等 10Hz 局部图刷新，解决“只停不绕”。
- 离线绕障仿真（0.35m 障碍在直线中间）：MPPI 能侧向绕开
  （max|y|≈0.59m，8.9s 通过），不再停在障碍前。

TEB 若要再启用：已补“路径速度剖面 -> TEB 局部 max_vel_x”（按前方 1m 最小参考速度
收缩），但默认仍用 RPP；现场启用前需再调 `teb_min_obstacle_dist / homotopy_classes / weight_*`。
