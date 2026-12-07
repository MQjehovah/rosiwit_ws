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
