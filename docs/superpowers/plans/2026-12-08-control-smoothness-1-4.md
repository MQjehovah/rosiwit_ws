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

## 附：2026-12-09 MPPI 排查与重写（取代上面“离线绕障仿真能绕开”的结论）

上面那次“离线验证”与生产链路差了 5 处关键项，现场“只停不绕”在离线复现不出来：
真实 footprint 0.906x0.676 / 采样 0.05（当时 0.90x0.60 / 0.08）、控制器拿到的是
**未膨胀 raw 图**（当时人为加了 0.15m 软圈）、障碍是 0.5m 分块聚类圆（当时单个精确圆）、
没有节点的 clearance 限速和 SafetyMonitor、max_accel_theta 0.8（当时 1.2）。

按生产链路 1:1 复刻后（`test_mppi_production_chain`，default.yaml 参数 +
setVelocityLimit -> MPPI -> clearance 限速 -> 整形 -> SafetyMonitor），旧实现：

- 居中障碍：停在障碍前 0.15m，永不绕行（`SAFE=0` 才能过，且最小间隙 0.02~0.23m）；
- 90 度弯横向误差 0.176m、S 弯 0.217m（它自己内部的纯跟踪前馈单独跑反而更好：
  0.132 / 0.196m —— 采样没有带来任何修正，只加了噪声）。

根因（代码级）：
1. 每拍把标称控制序列覆盖成纯跟踪前馈，采样只在前馈 ±(aw*dt) 内抖动 → 不是 MPPI；
2. `lambda=0.5` 对上千年量级的障碍项，有效样本数塌到 1 → 输出 = 最小代价样本，左右随机跳；
3. footprint-aware 模式下节点只给控制器 0/100 raw 图，`cell>60` 软代价分支是死代码，
   代价面在碰到障碍前没有梯度；
4. 采样起点取 `max(里程计, 自己上一拍输出)`：被安全层压停后仍按 0.8m/s 推演，
   全部样本撞上，输出与现实脱节；
5. 正对路径的障碍左右对称，加权平均回到直行；
6. 重规划按比例保留进度索引；速度低于约 0.5m/s 时进度索引冻结，终点靠泊不触发。

重写后的结构：参考序列（速度剖面上限包络 + 曲率前馈）+ 残差热启动；角速度噪声带
时间相关（全程偏置 + AR(1)），纵向一半样本贴剖面、一半为整段一致的减速族；
间隙梯度来自局部 raw 图的欧氏距离场；路径/航向代价封顶；终端延误项近似线性
（纯平方时窄门前会陷入“这一拍先不走”）；参考轨迹撞上障碍时选边（带滞回）。
节点把上一拍实际下发的指令作为 MPPI 的当前速度（`usesCommandedVelocity()`，
ROS2 节点本来就是这样做的）。

生产链路回归（新实现，default.yaml）：

| 场景 | 结果 | 横向误差 / 最小间隙 |
|---|---|---|
| 8m 直线 | 11.2s 到达 | 1.5cm |
| 90 度弯 R=1m | 10.1s | 5.4cm（旧 17.6cm） |
| S 弯 R=1.5m | 14.1s | 5.3cm（旧 21.7cm） |
| 起步车头偏 30 度 | 11.3s | 8.0cm |
| 居中 0.35m 障碍 | 12.0s 通过（旧：停死） | 间隙 27cm |
| 走廊内贴墙障碍 | 12.5s（旧 17.7s） | 间隙 21cm（旧 7cm） |
| 0.8m 门洞 | 12.3s | 间隙 6cm（门洞本身只剩 6cm） |
| 左右两个障碍 | 12.4s | 间隙 26cm |

实机 ARM（14003AO7，/tmp 临时编译未部署）：单拍 11~14ms（H=30, K=300，10Hz 预算 100ms）。
节点 `catkin_make` BUILD_RC=0。

未解决/需实车确认：安全层 STOP 仍把 w 一起清零（靠“提前让开”避免进入该状态）；
贴障碍瞬间有效样本数仍会降到个位数；ROS2 侧只同步了 yaml 参数，未编译验证。