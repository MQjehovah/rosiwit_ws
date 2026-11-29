# 2026-11-29 SLAM 地图内存统一（阶段 1：拷贝清零）

## 背景

AO7（14003AO7）上 SLAM 节点常驻 **2.9 GB**（峰值 4.0 GB，31 线程），其中：

- **1.5 GB 在 glibc malloc arena**（38 × 64 MB）：不是数据，是"反复申请/释放整张地图"留下的碎片；
- 约 370 MB 是同一张地图的多份拷贝；
- 载图瞬间同时存在 5~6 份（峰值 4 GB 的来源）。

已确认的关键数字：工作图 `map.overlay.pcd` 2,591,808 点（PointXYZINormal 48 B/点 ≈ 124 MB/份）、
1607 个关键帧、`[target]` 每次构建 114k 点耗时 ~450 ms。

## 已确认的架构方向（后续阶段）

1. **两层设计**（不改 `PointType`，保持 PCL 标准类型可直接与 LIO/fast_gicp/ROS 互通）：
   - 第 1 层：`pcl::PointCloud<PointXYZINormal>`，标准 48 B，全工程共用；
   - 第 2 层：`VoxelMeta { uint16 w; uint8 flags; uint8 hits; uint32 age; }`，与点下标对齐。
2. **文件**：`map.pcd` 是只读底图（w 隐含 = 128）；所有工作改动写 `map.overlay.pcd`，
   **不拆分文件、不缩点、保留法向**。
3. **关键帧点云不常驻**（用户选 A）：只保留位姿，局部目标改为从地图半径裁剪。
4. 不使用 padding 复用（语义复用风险）。

## 阶段 1（本文档范围）：只做拷贝清零，不动算法语义

目标：常驻 2.9 → ~1.7 GB，峰值 4.0 → ~2.0 GB，arena 数量自然回落。

| # | 改动 | 位置 |
|---|---|---|
| 1 | `PcdMapStore::adoptCloud()`：接管已过滤的点云，不再整图拷贝 | `pcd_map_store.{h,cpp}` |
| 2 | 载图：pcd/xzmap 路径改用 `adoptCloud`；xzmap 路径预 reserve + 复用 transform 缓冲 | `io/map_adapter.cpp` |
| 3 | `KeyframeSubmapProvider::setMap` 不再 `filterFinite` 整图拷贝，有限性检查挪进兜底遍历 | `local_map/keyframe_submap_provider.cpp` |
| 4 | `setMapData`：先探工作图，存在则跳过 `exportCloud()` 的 124 MB 白拷 | `localization/localization_pipeline.cpp` |
| 5 | 发布零中转：新增 `getMapCloud(CloudType&)` / `getWorkingMapCloud(CloudType&)` / `getGlobalMap(CloudType&)`，`/global_map`、`/slam/debug/overlay_map` 用复用缓冲，去掉 PointVec 中转 + 二次拷贝 + makeShared | `i_localization.h` `i_slam_algorithm.h` `localization_pipeline.{h,cpp}` `slam_pipeline.{h,cpp}` `slam_algorithm.h` `core_gateway.cpp` `publish_jobs.cpp` `ros1_slam_interface.h` |

不改：目标构建语义、关键帧云、w/flags 存储、落盘。

## 验收

1. AO3 编译通过（`catkin_make --pkg rosiwit_slam_ros1`）。
2. AO3 上定位正常：`[locstate] st=1`、`/lio_odom` 有输出、`matching` 与改动前同量级。
3. 内存采样（空闲 1 分钟）：RSS、arena 块数、`VmHWM`。
4. 发布话题仍在：`/global_map`、`/slam/debug/overlay_map` 有数据、点数与改动前同量级。

## 后续阶段（不在本次）

- 阶段 2：`MapModel`（base + VoxelMeta + delta）、关键帧只留位姿、目标走半径裁剪、删 `KeyframeSubmapProvider` 点云。
- 阶段 3：视图统一失效、流式写 `map.overlay.pcd`。
