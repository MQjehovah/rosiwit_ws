# RGB-D 点云接入导航局部代价地图设计

## 目的

让 `rosiwit_navigation_ros1` 自己订阅 5 路 Astra RGB-D 的 `depth/points`，把过滤、
确认后的障碍点并入局部代价地图。现有 `/vanjee_points722` 激光体素层仍是主源；
相机源是辅助源，出厂默认关闭。暂时不启用感知节点（`/object_detect` 等），后续
可把这套处理搬到感知节点，导航改成订阅稀疏障碍点云。

## 已确认的约束与决定

- 输入用 `/camera_0X/depth/points`，不用深度图。本机实测每帧 2500～5500 点、
  `point_step=16`（x/y/z 在 offset 0/4/8，float32）、约 10 Hz、单帧 40～90 KB，
  已有 `camera_0X_depth_optical_frame` 和 TF。
- 参数前缀统一 `rgbd_*`，默认打开（`rgbd_obstacle_enabled: true`，默认五路相机
  `["01", "02", "03", "04", "05"]`；后视 03 默认只在倒车时计入障碍）。
- 处理核心放 ROS 无关的 `src/rosiwit_navigation` 核心库；ROS1 节点只做解析、
  TF 转换、限频和接线，方便以后整体迁移到感知节点。
- 只进局部代价地图（与激光体素层同一条 `local_voxel_layer_` 路径），不进全局
  地图，不接安全停车/减速，不影响 `require_cloud` fail-safe。相机掉线只是该
  源的数据按时间衰减消失。
- 相机高度信息只用于筛点去地面；避障仍是 2D 平面避障。

## 处理核心

文件：`src/rosiwit_navigation/include/rosiwit_navigation/nav_core/rgbd_obstacle_filter.hpp`
与 `src/rosiwit_navigation/src/nav_core/rgbd_obstacle_filter.cpp`。

```cpp
struct RgbdObstacleConfig {
  double min_range = 0.3;      // 距传感器原点 3D 距离下限
  double max_range = 3.0;
  double min_height = 0.10;    // 相对车体基准高度 (map z - robot z)
  double max_height = 1.20;
  double voxel_size = 0.05;    // xy 体素格边长
  int min_cell_points = 2;     // 单帧单格最少点数
  int confirm_hits = 2;        // 确认窗口内最少命中周期数
  int confirm_window = 3;      // 连续处理周期窗口
  double self_margin = 0.05;   // 车体 footprint 外扩 (m)
  core::Footprint footprint;   // base 系多边形；空=不做车体排除
  size_t max_points = 2000;    // 输出点数上限，按离车体最近保留
};

struct RgbdRobotPose { double x = 0, y = 0, z = 0, yaw = 0; };

class RgbdObstacleFilter {
public:
  explicit RgbdObstacleFilter(const RgbdObstacleConfig & config = RgbdObstacleConfig());
  void setConfig(const RgbdObstacleConfig & config);
  const RgbdObstacleConfig & config() const;
  void reset();

  // 输入一帧已转到 map 系的点、传感器原点（map 系）、车体位姿；每调用一次算一个处理周期。
  std::vector<Point3D> process(const std::vector<Point3D> & map_points,
                               const Point3D & sensor_origin,
                               const RgbdRobotPose & robot_pose);
};
```

处理规则（每调用一次 `process` 为一个周期，`cycle_++`）：

1. 丢弃非有限点；3D 距离（相对 `sensor_origin`）在 `[min_range, max_range]` 外丢弃；
   `p.z - robot_pose.z` 在 `[min_height, max_height]` 外丢弃。
2. 车体排除：把点转到 base 系（按 `robot_pose.yaw` 反旋平移），落入 footprint
   内、或到 footprint 边界距离 `<= self_margin` 的点丢弃。footprint 少于 3 点跳过。
3. 按 `floor(x / voxel_size)`、`floor(y / voxel_size)` 累加 xy 格；本帧格内点数
   `>= min_cell_points` 才算该格命中，记录本帧平均 z，并把当前周期号追加进该格
   命中历史。
4. 淘汰历史中 `hit_cycle <= cycle_ - confirm_window` 的命中；历史为空删格；
   历史命中数 `>= confirm_hits` 的格为已确认障碍，输出格中心
   `((ix+0.5)*voxel, (iy+0.5)*voxel, last_mean_z)`。
5. 输出按到车体中心 `(robot_pose.x, robot_pose.y)` 的平方距离升序排序，截断到
   `max_points`。
6. 配置非法值做钳制：`voxel_size>=0.01`、`max_range>=min_range`、
   `min_height<=max_height`、`min_cell_points>=1`、`confirm_window>=1`、
   `confirm_hits` 夹到 `[1, confirm_window]`、`self_margin>=0`。

## ROS1 接线

文件：`ros1_ws/src/rosiwit_navigation_ros1/src/rosiwit_navigation_ros1_node.cpp`、
`ros1_ws/src/rosiwit_navigation_ros1/config/default.yaml`。

参数（private，默认打开）：

```yaml
rgbd_obstacle_enabled: true
rgbd_obstacle_cameras: ["01", "02", "03", "04", "05"]
rgbd_obstacle_reverse_only_cameras: ["03"]   # 只在倒车 (发布指令 vx < -0.02) 时处理
rgbd_obstacle_topic_prefix: "/camera_"
rgbd_obstacle_rate: 5.0              # 每路最高处理频率 Hz
rgbd_obstacle_min_range: 0.3
rgbd_obstacle_max_range: 3.0
rgbd_obstacle_min_height: 0.10
rgbd_obstacle_max_height: 1.20
rgbd_obstacle_voxel: 0.05
rgbd_obstacle_min_cell_points: 2
rgbd_obstacle_confirm_hits: 2
rgbd_obstacle_confirm_window: 3
rgbd_obstacle_self_margin: 0.05
rgbd_obstacle_decay: 1.5
rgbd_obstacle_max_points: 2000
```

- 话题名 = `topic_prefix + camera_id + "/depth/points"`。每路相机一个
  `RgbdObstacleFilter` 和一份 `last_stamp` / 上次处理单调时钟。
- 回调校验消息（非 bigendian、`point_step>=12`、row/数据尺寸一致、x/y/z 为
  float32 且 offset 合法），按 `header.stamp` 限频（低于 `1/rgbd_obstacle_rate`
  跳过）；查 `map <- header.frame_id` 和 `map <- robot_frame` TF，失败跳帧；
  点转到 map 后锁 `layers_mu_` 调该路 `filter.process`，非空就
  `rgbd_voxel_layer_->update(points, stamp)`。同一相机 stamp 不增则丢弃。
- `rgbd_voxel_layer_` 是独立 `core::VoxelLayer`：分辨率 `rgbd_obstacle_voxel`、
  高度范围同 `rgbd_obstacle_min_height/max_height`、衰减 `rgbd_obstacle_decay`、
  `max_voxels=50000`，与激光 `voxel_layer_` 的时间戳互不影响。
- `publishLocalCostmap` 在 `layers_mu_` 下先对 `rgbd_voxel_layer_` 调
  `prune(now)`，再把它的 `occupancyPoints()` 追加到激光体素点后一起
  `local_voxel_layer_->setPoints`；激光 `voxel_enabled=false` 时仍可按
  `rgbd_obstacle_enabled` 单独生效。
- `clearRecoveryCostmaps` 清空 `rgbd_voxel_layer_` 并 `reset()` 每路 filter。

## 测试

- 核心单测 `src/rosiwit_navigation/test/test_rgbd_obstacle_filter.cpp`：
  距离/高度/非有限过滤、车体 footprint（含旋转与 margin）排除、体素格与
  `min_cell_points`、时间确认（2/3、含中间漏帧、漏两帧后清除）、`max_points`
  最近优先、`reset()`、配置钳制。
- 构建：核心独立 CMake 构建 + `ctest`；ROS1 `catkin_make --pkg rosiwit_navigation_ros1`
  并跑相关 gtest（含新增核心单测在 ROS1 CMake 里的登记）。
- 实车/设备验证不在本次开发范围；交付时标明未做设备实跑。
