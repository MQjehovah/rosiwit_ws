# 建图与回环汇总（Fast-LIO2 / ScanContext / 地图导出）

> 汇总自 `slam-loop-closure.md`、`fast-livo2-ros2.md`、`map-quality-investigation.md`、
> `2026-12-14-map-140004361-20260908.md` 等调查记录；最后更新：2026-12-19。
> 完整调查过程与实验数据见文末“详细记录”。

## 1. 当前建图链路

```mermaid
flowchart LR
    A[Livox Mid-360<br/>LiDAR + IMU] --> B[fast_lio2 前端<br/>去畸变 / IEKF / 关键帧]
    B --> C[后端 Ceres<br/>里程计 + 回环位姿图]
    C --> D[ScanContext 回环<br/>2D 近距验证 + 候选一致性]
    D --> C
    C --> E[PcdMapManager<br/>3D 点云 / 2D 栅格 / 关键帧位姿]
    E --> F[ground_posegraph<br/>保存前 z 修正]
    E --> G[机器人地图导出<br/>map.xzmap / map.pgm / yaml]
```

- **前端**：`src/rosiwit_slam/src/algorithms/fast_lio2`，默认配置见
  `ros2_ws/src/rosiwit_slam_ros2/config/livox.yaml`。
- **回环**：`ScanContextLoopClosure`（候选/2D 匹配/证据门控）+
  `CeresBackend`（位姿图、鲁棒核、残差剔除、事务检查）。
- **批量精化**：`BatchLoopRefine`（默认关闭，存图前可开启；需同时通过位姿图收敛、轨迹应变、
  对齐对数安全网）。
- **地图**：`PcdMapManager` 输出 `map.pcd / map.pgm / map.yaml / map.pcd.scdb`；
  机器人定位地图需额外 `map.xzmap`，导出/导入规格见
  [`../runbooks/map_import_export.md`](../runbooks/map_import_export.md)。

## 2. 关键结论与已落地修复

### 2.1 前端与手持建图

- 手持场景不开启 `mapping.frontend.planar.mode=lock_zrp`：手持高度会变化，强制锁
  z/roll/pitch 会压平真实运动；当前 z 只靠 LiDAR/IMU 几何约束，长航时可能出现 z/xy 漂移
  （不同回放运行间漂移量也不同）。
- 保存时由 `map_manager.ground_posegraph_enable` 用地面帧做 z 修正，仅在存图阶段生效，
  不反馈前端。
- FAST-LIVO2 作为 ROS2 前端迁移参考和回放验证工具保留；其构建、NTU VIRAL/Avia/Retail_Street
  数据验证和坑点见详细记录。

### 2.2 回环与位姿图

- **2D 近距匹配验证**（2026-12-16）：回环验证从 3D GICP 改为近距 2D 点云匹配
  （`scan_matcher_2d`），按 tight/loose 轴的可观测性生成带信息矩阵约束，长走廊不约束
  不可观测方向。
- **Cauchy 核尺度**：2D 加权回环的 Cauchy 损失尺度由 25σ 修为 5σ（注释原意即 5σ），避免坏回环
  几乎不被降权。
- **回环候选距离门**：`detectConstraints` 的空间候选距离和 `odom_gate` 改为只看 XY，
  防止前端 z 漂移（曾达 -10 m）把同一地点的历史关键帧全部过滤掉。
- **final pass 安全**：`CeresBackend::optimizeFinal` 保留 Huber/Cauchy 核，并继续执行
  单次修正幅度事务检查。
- **批量精化安全网**：轨迹应变收紧到 `0.25 m / 1°`；新增解后残差中位数/rms 门限
  （默认 `0.75 / 1.25 sigma`），防止 3000+ 条回环整体把轨迹压短/拉歪。
- **发散锁存与参考帧**：`DivergenceLatch` 改为连续 3 帧超速才锁存；关键帧参考帧过期
  连续 5 帧后自动重设，避免单帧尖峰或一次跳变饿死后续关键帧。
- **无证据 yaw 置 0**：不可观测或只有单证据的弱 yaw 修正直接置 0（用里程计），避免
  5° 内 yaw 噪声以 20° sigma 入图。

### 2.3 长航时手持底部叠图（2026-12-18/19）

- 现象：`scan_20261218_011802` 底部横向通道和弯道在起点与终点重复经过，位移约 3~7 m，
  地图出现双层墙。
- 根因：回环距离门包含 z 漂移；默认搜索范围（3 m/3 m）覆盖不了 6.6~7.4 m 漂移；
  多条底部回环被整批事务回滚；弱观测 yaw 噪声污染。
- 验证配置：`spatial_loop_radius_m=10.0`、`match_t_max=8.0`、
  `max_optimization_trans_m=8.0`、`max_correction_trans_m=8.0`；`batch.enabled=false`。
- 结果：v7 接受 30 条回环、无事务拒绝，底部 `kf_18<->kf_914` 等闭合，底部通道/弯道
  单层；最终地图 PCD 151979 点，xzmap 585 关键帧 / 1,078,043 点（中位 1812 点/帧、
  隔帧最大空隙 1.656 m），已导入设备 14004950（`scan_20261218_v7`）。

## 3. 已知限制与待办

- 长航时前端 z/xy 漂移存在运行间差异；`match_t_max=8 m` 使回环匹配计算量上升，
  2x 回放时单线程回环线程可能堆积，存图/退出前需等待队列清空。
- 2D 栅格天花板问题（`min_height/max_height` 相对每帧 RANSAC 地面，FOV 窄时可能把
  天花板当障碍）尚未修复。
- 批量精化默认关闭；如后续默认启用，需要评估设备 CPU 预算和在线回环延迟。
- 地图导出/导入的 z 锚点、关键帧整片点云、`database.db` 写入与切图验证步骤见
  [`../runbooks/map_import_export.md`](../runbooks/map_import_export.md)。

## 4. 详细记录（归档）

- [`../archive/details/mapping/slam-loop-closure.md`](../archive/details/mapping/slam-loop-closure.md)：
  回环问题全过程（历次迭代、2D 匹配、批量精化、2026-12-18 修复详情）
- [`../archive/details/mapping/fast-livo2-ros2.md`](../archive/details/mapping/fast-livo2-ros2.md)：
  FAST-LIVO2 ROS2 移植、数据验证与构建说明
- [`../archive/details/mapping/map-quality-investigation.md`](../archive/details/mapping/map-quality-investigation.md)：
  建图质量与成本地图问题调查
- [`../archive/details/mapping/2026-12-14-map-140004361-20260908.md`](../archive/details/mapping/2026-12-14-map-140004361-20260908.md)：
  指定录包 fastlio2 重跑与对照记录
