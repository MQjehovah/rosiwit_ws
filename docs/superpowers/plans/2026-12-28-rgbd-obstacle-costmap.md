# RGB-D 点云接入导航局部代价地图 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 导航进程自己订阅 5 路 `/camera_0X/depth/points`，过滤并时间确认后投影进局部代价地图的体素层，默认打开。

**Architecture:** ROS 无关的 `core::RgbdObstacleFilter` 做三维过滤/车体排除/体素格时间确认；ROS1 节点每路相机一个 filter，解析点云、查 TF 转 map、限频处理后写入独立的 `core::VoxelLayer`，在 `publishLocalCostmap` 里与激光体素点合并。以后迁移感知节点时整体搬走 filter 和回调逻辑，导航改为订阅稀疏云。

**Tech Stack:** C++17, ROS1 Melodic (catkin, tf2, sensor_msgs), gtest

**Spec:** `docs/superpowers/specs/2026-12-28-rgbd-obstacle-costmap-design.md`

## Global Constraints

- 参数前缀 `rgbd_*`，默认 `rgbd_obstacle_enabled: true`、`rgbd_obstacle_cameras: ["01", "02", "03", "04", "05"]`、`rgbd_obstacle_reverse_only_cameras: ["03"]`。
- 只进局部代价地图，不进全局、不接安全停车/减速、不影响 `require_cloud`。
- 不动其他会话在 `rosiwit_navigation_ros1_node.cpp` / `default.yaml` 的既有改动；
  提交时只提交本功能相关文件和 hunk。
- 不使用感知节点/`/object_detect`。

## Review Focus

- 点云 `point_step=16`、`height=1`、`width` 每帧变化：按 field offset 读，不硬编码 12 字节。
- 地图 z 带偏移（实测 map->base_footprint z≈0.26）：高度带用 `p.z - robot_pose.z`。
- 相机停发时没有新回调：靠 `publishLocalCostmap` 周期 `prune(now)` 让辅助体素过期。
- 同相机乱序/重复 stamp：丢弃 `stamp <= last_stamp`。
- 点落在车体 footprint 扩边内：必须排除，避免把自车当成障碍。

---

### Task 1: 核心过滤模块 + 单测

**Files:**
- Create: `src/rosiwit_navigation/include/rosiwit_navigation/nav_core/rgbd_obstacle_filter.hpp`
- Create: `src/rosiwit_navigation/src/nav_core/rgbd_obstacle_filter.cpp`
- Create: `src/rosiwit_navigation/test/test_rgbd_obstacle_filter.cpp`

**Interfaces:**
- Produces:
  - `core::RgbdObstacleConfig` 字段见 spec
  - `core::RgbdRobotPose { double x=0, y=0, z=0, yaw=0; }`
  - `core::RgbdObstacleFilter::process(const std::vector<Point3D>&, const Point3D&, const RgbdRobotPose&) -> std::vector<Point3D>`
  - `setConfig`, `config`, `reset`

- [ ] Step 1: 写失败测试 `test_rgbd_obstacle_filter.cpp`：
  - `PassThroughFiltersRangeAndHeight`：传感器 `(0,0,0.5)`、车体 `(0,0,0,0)`，
    `(1,0,0.5)` 保留；`(0.1,0,0.5)` 过近、`(3.5,0,0.5)` 过远、`(1,0,0.05)` 过低、
    `(1.5,0,1.5)` 过高、NaN/Inf 丢弃；配置 `confirm_hits=1,confirm_window=1,min_cell_points=1`。
  - `HeightRelativeToRobotZ`：车体 z=0.26、点 map z=0.50（相对 0.24）保留，点 z=0.30（相对 0.04）丢弃。
  - `VoxelCellMinPoints`：同格两点 → 1 个格中心；单点 → 空。
  - `SelfFootprintExcludedWithYawAndMargin`：footprint `{{-0.25,-0.35},{0.55,-0.35},{0.55,0.35},{-0.25,0.35}}`，
    margin 0.05，车体 `(2,3,0.26,pi/2)`：local (0.3,0) 和 (0.58,0) 丢弃，local (0.62,0) 保留。
  - `TemporalConfirmTwoOfThree`：cycle1 空、cycle2 输出、cycle3 无点仍输出、cycle4 无点清空。
  - `TemporalNonConsecutiveHit`：cycle1 命中、cycle2 漏、cycle3 命中 → 输出。
  - `MaxPointsKeepsNearestToRobot`：点 x=2,1,3，max_points=2 → 保留 1 和 2。
  - `ResetClearsPendingHits`。
  - `ConfigIsSanitized`：`voxel_size=0`→0.01、`confirm_hits=9,confirm_window=2`→2、
    `min_height>max_height` 交换。
- [ ] Step 2: 跑核心构建确认测试因缺头文件失败。
- [ ] Step 3: 实现头文件与 cpp（按 spec 规则；self exclusion 用射线法判内 + 到边距离判 margin）。
- [ ] Step 4: 跑核心构建 + 新单测全部通过。

### Task 2: ROS1 节点接线 + 默认配置

**Files:**
- Modify: `ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp`
- Modify: `ros1_ws/src/rosiwit_navigation_ros1/config/default.yaml`
- Modify: `ros1_ws/src/rosiwit_navigation_ros1/CMakeLists.txt`（登记 `test_rgbd_obstacle_filter`）

**Interfaces:**
- Consumes Task 1 的 `RgbdObstacleFilter` / `RgbdObstacleConfig` / `RgbdRobotPose`
- Produces：`rgbdCloudCallback(const sensor_msgs::PointCloud2::ConstPtr&, size_t)`、
  `rgbd_cameras_`、`rgbd_voxel_layer_`、`rgbd_obstacle_enabled_` 等成员与 yaml 参数。

- [ ] Step 1: 节点参数读取与 aux `VoxelLayer` 初始化（voxel 段之后）。
- [ ] Step 2: 订阅块按 `rgbd_obstacle_cameras` 建 filter/订阅；点云校验 + 限频 + TF 转 map
  + 锁 `layers_mu_` 处理并 `update` aux 体素层。
- [ ] Step 3: `publishLocalCostmap` 里 prune aux 层并合并 `occupancyPoints()`；
  `clearRecoveryCostmaps` 清空 aux 层并 reset 各 filter。
- [ ] Step 4: `default.yaml` 加 `rgbd_*` 块（默认 false，注释相机列表示例）；
  ROS1 CMake 加 `catkin_add_gtest(test_rgbd_obstacle_filter ...)`。
- [ ] Step 5: WSL 里构建核心与 ROS1 包、跑新 gtest 和相关已有测试通过。

### Task 3: 收尾核对

- [ ] 核对 `git diff` 只含本功能 hunk；提交新文件和本功能 hunk（信息不含双引号）。
