# 建图与回环汇总（Fast-LIO2 / ScanContext / 地图导出）

> 汇总自 `slam-loop-closure.md`、`fast-livo2-ros2.md`、`map-quality-investigation.md`、
> `2026-12-14-map-140004361-20260908.md` 等调查记录。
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
- **批量精化**由 `mapping.loop_closure.batch.enabled` 控制。ROS1 机器人配置
  [default.yaml](../../ros1_ws/src/rosiwit_slam_ros1/config/default.yaml) 已开启，点云匹配时间预算为 120 秒。
  保存前还要检查位姿图收敛、轨迹应变和回访点云对齐情况。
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

### 2.4 建图和回环回归检查

| 环节 | 本轮修复 | 验证方式 |
| --- | --- | --- |
| Fast-LIO2 | 每个有效回波按相对时间补偿一次。起点、乱序点和 IMU 尾段都有对应轨迹。全零点时间保持原云 | `MappingImu` 验证直行、带杆臂旋转、IMU 断流和前瞻样本 |
| 关键帧入图 | 位姿与点云共用一个队列项。主队列处理完该帧后才投给回环线程。存图依次等待两条队列已提交的任务处理完毕 | `BackendWorkerMapping` 在存图前投递 15 帧，检查三处数据数量和空结果匹配次数 |
| 在线回环 | 会话内包含恰好达到间隔的历史帧，旧图锚点独立于会话帧间隔。候选先过距离门再排名 | `ScanContextLoopClosureTest` |
| 2D 匹配器 | 修正栅格前缀和，采用去中心的刚体最小二乘。半径计数首次命中即可停止，ICP 仍查找最近点 | `LoopMatcher2D` 对照穷举，并使用远离原点的已知变换验证 |
| 批量回环 | 按空间分桶筛选候选，只拼接有配对的子图。最后一次删边后重新求解，按新轨迹重新拼接复核。应变检查比较位移向量，可识别等长侧跳 | `BatchLoopTest` 将候选逐对与穷举结果对照 |
| Ceres | 2D 约束读取 `mapping.backend.loop_loss_scale`，默认 5。剔除非法权重，求解失败不保留新增边 | `CeresBackendTest` 比较强弱回环、异常边、回滚与固定先验 |
| 地图重建 | 后端修正与本地关键帧按时间一对一匹配，时间差小于 1 ms。缺帧沿前一个匹配帧的修正续接 | `PcdMapManagerTest` 检查重复、乱序与尾部缺帧 |
| 射线栅格 | 计算范围前先排除无效观测和超距点。合并 PCD 缺少独立帧信息，单云接口按一次命中处理，多帧接口遵守 `min_hits` | `RayCastingGridMapTest` 检查占据、擦除、超距和独立帧计票 |

在 ROS1 默认的 `dynamic_clear=false`、`min_hits=1` 和 `occlusion_filter=true` 下，
静态图保留同帧遮挡标记，省掉两张 16 位计数图和一张 32 位未命中标记图。
仅这些数组就可少分配 8 字节/格，1000 万格约节省 76 MiB。该数值不含点云、后处理与其他地图缓存。

回放验收时，建议固定同一份雷达和 IMU 数据及同一初始外参，分别记录在线与存图后结果。
检查长走廊往返时墙体厚度、跨区错误闭环、末段点云完整性、回环前后轨迹的横向变化、保存耗时和峰值内存。
重点复核重复门柱、掉头、短距离重访和扩图初段。匹配器评分发生变化，真实场景的误闭环率需重新评估。

## 3. 已知限制与待办

- 长航时前端 z/xy 漂移存在运行间差异；`match_t_max=8 m` 使回环匹配计算量上升，
  2x 回放时单线程回环线程可能堆积，存图/退出前需等待队列清空。
- 2D 栅格天花板问题（`min_height/max_height` 相对每帧 RANSAC 地面，FOV 窄时可能把
  天花板当障碍）尚未修复。
- 队列满时仍按原策略淘汰最早的任务。存图等待两个队列共用 30 秒上限，逾时跳过批量精化。
  匹配预算不包含整个求解和落盘过程，需在 RK3588 上另外验证总耗时。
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
