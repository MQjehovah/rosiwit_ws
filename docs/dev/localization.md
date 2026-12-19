# 定位与重定位汇总

> 汇总自 `2026-11-23-turn-in-place-tracking-loss.md`、`GLOBAL_RELOC_2026-11-26.md`、
> `LOCALIZATION_THREADS_2026-11-27.md`、`2026-12-01-localization-optimization-review.md`、
> `relocalization-speedup.md`、`reflector_pair_plugin.md`；最后更新：2026-12-19。

## 1. 当前定位链路

- 核心：`src/rosiwit_slam` 的 `LocalizationPipeline`（`localization/localization_pipeline.cpp`）
  + `localization_engine` / `pose_fusion` / `overlay_map_maintainer`。
- 输入：LiDAR（3D/2D）、IMU、轮速等；输出 `/lio_odom`、位姿/健康状态、TF、地图/栅格。
- 订阅与约束：LIO 运动先验、scan matching（pp_icp/gicp）、接受门控、有界恢复、全局重定位、
  planar 约束、锚定/地图维护账本。
- ROS1 接口兼容层见 [`ros1.md`](ros1.md) 和
  [`../runbooks/ros1_deploy_runbook.md`](../runbooks/ros1_deploy_runbook.md)。

### 1.1 定位状态机口径（2026-12-19 核对代码）

文档统一采用五态概念模型 `INIT / CREDIBLE / DEGRADED / LOST / RELOCATE`，但代码里分三层，
含义不能混用：

| 层次 | 取值 | 说明 |
|---|---|---|
| 文档概念状态 | `INIT / CREDIBLE / DEGRADED / LOST / RELOCATE` | 用于学习文档与跨模块讨论的统一口径 |
| 核心健康监测 `MonitorLevel`（`localization_stage_types.h`） | `INIT=0 / CREDIBLE=1 / DEGRADED=2 / LOST=3` | 健康等级分类；**没有独立的 RELOCATE 枚举** |
| 核心定位状态 `ILocalization::Status`（`i_localization.h`） | `INIT / LOCALIZED / LOST` | 定位生命周期；原 `RECOVERING` 语义已并入 `INIT`（未确认/重定位中） |
| ROS1 `/slam/info.location_status`（`pose_publisher.cpp`） | `0=SUCCESS(LOCALIZED) / 1=INIT(RECOVERING/重定位中) / 2=FAILED(LOST)` | 对外协议映射；`DEGRADED` 不单独映射，仍属 `LOCALIZED` 侧 |
| ROS1 `[locstate] health` 日志 | `0=INIT / 1=TRACKING / 2=DEGRADED / 3=LOST` | 仅用于日志展示（按 matching_degree 细分），不是 `/slam/info` 字段 |

关键结论：

- `CREDIBLE/DEGRADED` 是健康等级；`ILocalization::Status` 只有 `INIT/LOCALIZED/LOST`，
  `DEGRADED` 仍可能返回 `LOCALIZED` 并输出位姿，由上层按降级策略限速/停车；
- `RELOCATE` 不是核心枚举：它是 `LOST` 后的重定位行为阶段；有界恢复成功或全局重定位
  找到候选后先进入 `INIT`，连续健康帧验证通过才回到 `LOCALIZED`；
- 文档统一状态图：

```mermaid
stateDiagram-v2
  [*] --> INIT
  INIT --> CREDIBLE: 连续 N 帧健康
  INIT --> LOST: 连续 K 帧不健康/超时
  CREDIBLE --> DEGRADED: 一致性/匹配质量下降
  DEGRADED --> CREDIBLE: 连续 M 帧恢复
  CREDIBLE --> LOST: 连续 K 帧严重失效
  DEGRADED --> LOST: 连续 K 帧不健康
  LOST --> RELOCATE: 开始重定位
  RELOCATE --> INIT: 找到候选位姿，进入验证
  RELOCATE --> LOST: 失败/超时
```

代码位置：
- `src/rosiwit_slam/include/slam_core/localization_stage_types.h`：`MonitorLevel` 枚举；
- `src/rosiwit_slam/include/slam_core/i_localization.h`：`ILocalization::Status` 与 `RECOVERING → INIT` 注释；
- `src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp`：状态迁移与 `INIT → LOCALIZED` / `LOCALIZED → LOST` 计数；
- `ros1_ws/src/rosiwit_slam_ros1/src/interface/pose_publisher.cpp`：`location_status` 与日志 `health` 映射。

## 2. 关键问题与结论

### 2.1 原地转弯丢定位（2026-11-23）

- 根因叠加三层：
  1. 偏航角速度直接取 `gyro.z`，俯装倾角下少报 `1-cos(安装倾角)`（本机约 22%）；
  2. 位置积分缺杆臂轨道项，转 180° 会引入约 0.83 m 位置误差；
  3. 运动先验延迟锚定丢掉一段陀螺积分，误差 `ω×(now−t_a)`，是最终触发掉锁定的原因。
- 修复：投影后的偏航角速度、杆臂项、锚定前补积分；实车 169°/343° 原地转全程保持锁定。
- 详细记录见归档。

### 2.2 全局重定位（2026-11-26）

- 基础设施已补齐：切图后用关键帧后台建 ScanContext 描述子库（`<map>.reloc.scdb` 缓存），
  查询云转车体系、描述子高度截断 `sc_z_cap`、ringkey 前 K 兜底、精配提前停、失败日志可观测。
- 当时状态：ScanContext 在这张图上的召回精度仍不足，默认仍保持 `relocalizer: none`；
  是否启用 scan_context 需按现场地图验证 `inlier`/召回精度。
- 详细实验见归档。

### 2.3 线程与帧耗时（2026-11-27）

- 实车回放显示跟踪线程单帧平均约 126 ms（预算 100 ms），核心队列常满导致约 21% 帧被丢且日志不可见。
- 已落地：地图维护器账本写入移到独立地图更新线程，跟踪线程只投递观测/无锁读视图；
  回放对比核心队列丢弃约 200→87 帧，单帧 p50 约 89→76 ms。
- **实时优先级 RT 已撤回**（drop-in 删除，`LimitRTPRIO=0`）：一次带 RT 的诊断回放期间整机
  硬重启，且 USB 主机控制器报错与 RT 同时出现；部署值 40 的安全性尚未验证。
- 后续待办：求解器收敛判据/长尾帧优化（仍有约 5% 帧因长尾被丢）。

### 2.4 系统优化评审（2026-12-01）

现状规模：核心算法约 45,874 行 / 277 文件；`localization_pipeline.cpp` 约 4,888 行，
其中 `onLidar` 单函数约 1,970 行；配置 492 个 key；26 把锁共享可变状态。
主要建议（按成本/收益分档）：

1. 参数分层 + 启动校验（`default` / `site_<sn>` / 值域与联动断言）；
2. 目标查询改体素哈希，去掉 KD-tree 与整图裁剪拷贝；
3. 匹配器评估 VGICP（仓库已有实现）；
4. `malloc_trim` + 固定容量池降低 RSS；
5. 阈值在线自适应，减少现场手调；
6. 工作图改增量结构（ikd_Tree/体素图），避免整图快照/重建；
7. 地图文件压缩；
8. 重定位评估 triangle_desc / ring-key 学习加权。

### 2.5 其他专项

- 重定位加速与反光板对插件（`reflector_pair_plugin`，2026-12-09 修复）记录在归档。
- 详细记录：

## 3. 详细记录（归档）

- [`../archive/details/localization/2026-11-23-turn-in-place-tracking-loss.md`](../archive/details/localization/2026-11-23-turn-in-place-tracking-loss.md)
- [`../archive/details/localization/GLOBAL_RELOC_2026-11-26.md`](../archive/details/localization/GLOBAL_RELOC_2026-11-26.md)
- [`../archive/details/localization/LOCALIZATION_THREADS_2026-11-27.md`](../archive/details/localization/LOCALIZATION_THREADS_2026-11-27.md)
- [`../archive/details/localization/2026-12-01-localization-optimization-review.md`](../archive/details/localization/2026-12-01-localization-optimization-review.md)
- [`../archive/details/localization/relocalization-speedup.md`](../archive/details/localization/relocalization-speedup.md)
- [`../archive/details/localization/reflector_pair_plugin.md`](../archive/details/localization/reflector_pair_plugin.md)
