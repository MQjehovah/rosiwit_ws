# FASTER-LIO 前端接入设计（Phase 1 独立 IFrontend / Phase 2 建图与定位链路）

日期：2026-12-11  
状态：已定稿（编译器基线 A：GCC 7.5；Phase 1 独立 IFrontend / Phase 2 建图与定位链路）  
上游：`gaoxiang12/faster-lio`，commit `8038fbac95283708fe2aa30658b7e116a7ace6d8`（2026-09-04）  
许可证：GPL-2.0

## 1. 意图与为什么

把开源 FASTER-LIO 作为 `rosiwit_slam` 的第四种 LIO 前端（现有 `fast_lio2` / `point_lio` / `fast_livo2`），
利用它的 iVox 并行稀疏增量体素，在同样精度下把建图/定位前端的 CPU 降下来。
**算法代码来自上游，不重写**；本仓库只增加 `IFrontend` 适配层和 ROS 解耦所需的机械改动。

## 2. 目标

- **Phase 1（独立）**：在 `src/rosiwit_slam` 内新增 `FasterLioFrontend`，
  `SlamFactory::createFrontend("faster_lio_frontend")` 能创建；
  独立 CMake 构建、`ctest` 通过；用临时 YAML + 合成 IMU/点云验证
  `init / onImu / onLidar / getOdometry / getClouds / getKeyFrame / getGlobalMap`；
  不接 ROS 节点、不改设备配置、不碰 AO3。
- **Phase 2（进链路）**：`modules.frontend: faster_lio_frontend` 可切换；
  `SlamPipeline` 的建图/定位路径正常产出 odom、keyframe、global map；
  先跑离线 bag，再考虑 AO3 的 Vanjee 722 预处理、外参与现场配置。

## 3. 非目标 / 反目标

非目标：

- 不改上游 LIO 数学、iVox、IEKF、IMU 预积分、观测模型；
- 不把上游 ROS 节点、launch、msg、rviz 配置带进核心；
- Phase 1 不做 AO3 部署、不做电梯、不做 HMI；
- 不替换或破坏现有 `fast_lio2` / `point_lio` / `fast_livo2`。

反目标（即使“能跑”也算失败）：

- 把上游算法“参考后重写”成自研实现，或只保留思想不保留代码；
- 无 `LICENSE` / `NOTICE`、无 commit 记录地分发；
- 为了编译通过而改上游的残差/协方差/迭代逻辑；
- 把 ROS 依赖带进 ROS 无关的核心库（`rosiwit_slam` standalone 必须不依赖 ROS）。

## 4. 上游事实（已核对）

- ROS1 melodic/noetic；C++17；依赖 glog、Eigen、PCL、yaml-cpp；iVox 使用 TBB
  （上游 `thirdparty` 提供的是 x86_64 TBB 2018，aarch64 不能用，需系统 TBB 或源码构建）。
- 关键类：`faster_lio::LaserMapping`（`include/laser_mapping.h`、`src/laser_mapping.cc`）；
  **已有 `InitWithoutROS(const std::string& config_yaml)`**，说明核心可以不依赖 ROS 初始化。
- 核心文件：
  - `include/common_lib.h`：`PointType = pcl::PointXYZINormal`、`MeasureGroup`、`Pose6D` 等；
  - `include/imu_processing.hpp`、`include/pointcloud_preprocess.h/.cc`；
  - `include/ivox3d/**`（并行稀疏增量体素）、`include/IKFoM_toolkit/**`、`include/use-ikfom.hpp`；
  - `include/options.h/.cc`、`include/utils.h/.cc`、`include/so3_math.h`；
  - `config/avia.yaml`（`common / preprocess / mapping / publish / pcd_save` 五段）。
- `LaserMapping` 的输入目前是 ROS 回调：`StandardPCLCallBack(sensor_msgs::PointCloud2)`、
  `IMUCallBack(sensor_msgs::Imu)`；`measures_` / `imu_buffer_` 使用 ROS 消息类型；
  输出 `Publish*` / `SubAndPubToROS` / TF 都是 ROS 部分。
- 上游 `app/run_mapping_offline.cc` 用 `InitWithoutROS` + rosbag 离线跑；
  可作为 Phase 2 离线对照，但不进核心构建。

## 5. 代码边界与目录

新增目录：

```
src/rosiwit_slam/third_party/faster_lio/
  LICENSE                     # 上游 GPL-2.0 原文
  NOTICE                      # 上游 URL + commit + 修改说明
  PATCHES.md                  # 相对上游的机械改动清单（逐文件）
  include/...                 # 上游核心头（见下）
  src/...                     # 上游核心实现（见下）
  config/avia.yaml            # 参考配置，不参与设备默认配置
src/rosiwit_slam/src/algorithms/faster_lio/
  faster_lio_frontend.h
  faster_lio_frontend.cpp
src/rosiwit_slam/test/test_faster_lio_frontend.cpp
```

vendor 的文件：`include/common_lib.h`、`imu_processing.hpp`、`pointcloud_preprocess.h`、
`laser_mapping.h`、`options.h`、`so3_math.h`、`use-ikfom.hpp`、`utils.h`、
`ivox3d/**`、`IKFoM_toolkit/**`；`src/laser_mapping.cc`、`options.cc`、
`pointcloud_preprocess.cc`（**只作 reference，Phase 1 不加入构建**）、`utils.cc`；`config/*.yaml` 作为参考。
**不 vendor**：`app/`、`launch/`、`msg/`、`rviz_cfg/`、`thirdparty/livox_ros_driver/`、
`thirdparty/tbb2018_20170726oss_lin.tgz`（x86）；`thirdparty/tbb-2018-source.tar.gz`
只在 aarch64 需要源码构建 TBB 时作为参考/备用，不作为默认依赖。

### 5.1 ROS 解耦（机械移植，不改数学）

在 `PATCHES.md` 里逐条记录以下改动，保证可审计、可回到上游对照：

1. `laser_mapping.h/.cc`：移除 `ros/ros.h`、`sensor_msgs/*`、`nav_msgs/*`、`livox_ros_driver/*`、
   `tf`、`Publish*`、`SubAndPubToROS`、`LoadParams(ros::NodeHandle)`；保留
   `InitWithoutROS`、`Run`、`SyncPackages`、`ObsModel`、`MapIncremental`、`IMUProcess`、`iVox`。
2. `LaserMapping` 增加核心输入：`inputCloud(const LidarFrame&)` / `inputImu(const IMUSample&)`
   （或 `inputCloud(CloudType::Ptr, start, end)` / `inputImu(IMUData)`），内部仍落到
   `measures_` 的 `lidar_` / `imu_` 缓冲；ROS 回调只做类型转换，不改变同步/更新逻辑。
3. `common_lib.h`：移除 ROS/eigen_conversions/nav_msgs/sensor_msgs；
   `MeasureGroup::imu_` 从 `std::deque<sensor_msgs::Imu::ConstPtr>` 改为核心 IMU 样本队列；
   `Pose6D` 用普通 struct 替代 `faster_lio/Pose6D.h` 生成消息；移除 `ROOT_DIR` 调试路径。
4. `imu_processing.hpp`：`sensor_msgs::Imu` → 核心 `IMUSample`（acc/gyro/time），其余不变。
5. `pointcloud_preprocess.*`：**Phase 1 不加入构建**；`laser_mapping.h/.cc` 去掉 `preprocess_`
   与 Livox 回调，只保留核心 `LidarFrame`/`PointCloudType` 输入；文件作为 reference 保留，
   Phase 2 需要时再做核心点云适配。`third_party/faster_lio/src` 的构建清单只含
   `laser_mapping.cc`、`options.cc`、`utils.cc`。
6. `options.*`：保留 yaml-cpp 解析；`common` 的 ROS 话题字段在核心中忽略；
   `publish`/`pcd_save` 段在核心里不生效。
7. `utils.*`：`ROOT_DIR` / 文件日志改为可选；`glog` 用本地 shim（见 §7）或系统 glog。
8. `LaserMapping` 增加只读 getter：`odometry()`、`bodyCloud()`、`worldCloud()`、
   `globalMap(PointVec&)`、`state()`（或 adapter 通过 public 成员读取），供 `IFrontend` 使用。

**数学文件不动**：`ivox3d/**`、`IKFoM_toolkit/**`、`use-ikfom.hpp`、`so3_math.h` 原样 vendor。

## 6. IFrontend 适配层

`FasterLioFrontend : public IFrontend`：

- `init(config_path)`：**配置单一来源**——`global.extrinsics`、`global.input.acc_scale/gyro_scale`、
  现有 `mapping.frontend` 噪声键为权威；`mapping.faster_lio` 只放上游特有调参
  （`ivox_grid_resolution`/`ivox_nearby_type`/`filter_size_surf/map`/`max_iteration`/
  `point_filter_num`/`esti_plane_threshold` 等），**不再重复 `extrinsic_T/R`**；
  若出现重复，`global.extrinsics` 优先并告警。用这些值填充 `faster_lio::Options`，
  再调 `InitWithoutROS`；启动处理线程或保留同步 `ProcessOnce`（见 §12）。
- `onImu(const IMUSample&)`：转成核心 IMU 样本，按时间插入缓冲（与 `fast_lio2` 相同，
  处理乱序/上限），加锁。
- `onLidar(const LidarFrame&)`：把 cloud/start/end/imu_gap 送入 `LaserMapping` 的
  `measures_`；消费该帧时间窗内的 IMU；唤醒处理。
- `onWheelOdom(const PoseStamped&)`：仅缓存，供 `KeyFrame.wheel_pose` 插值；
  FASTER-LIO 本身不用轮速，`mapping.odom_mode` 可为 `none`。
- `getOdometry(PoseStamped&)`：上游 `state_point_` / `kf_` 的 `r_wi/t_wi/v`；
  时间用本帧 `lidar_end_time`，不许用 `now()`。
- `getClouds(body, world)`：上游 `scan_down_world_` 直接可用；`scan_down_body_` 是**雷达系**，
  必须先用 `r_il/t_il` 转到 **IMU body**（与 `fast_lio2` 的 `transformCloud` 同口径）。
  `KeyFrame.cloud` 同样必须是 IMU body。
- `getKeyFrame(KeyFrame&)`：与 `fast_lio2` 同阈值（平移 1.0 m、旋转 0.17 rad，可配）；
  pose/cloud/id/timestamp；cloud 用上面的 IMU body 变换，单测断言；轮速位姿可选插值；
  否则 `has_wheel_pose=false`。
- `getGlobalMap(PointVec&)`：iVox 地图导出为 `PointVec`；Phase 1 用上游 iVox 的
  `GetAllPoints`/体素遍历，Phase 2 可按 `fast_lio2` 的 `collectGlobalMap` 口径。
- `SlamPipeline` 特判：FASTER-LIO 自带 IMU 缓冲，Phase 2 需要确认是否像 `fast_livo2`
  一样 `m_direct_imu=true`、或沿用 `fast_lio2` 的同步喂法；以不改变 `SlamBase` 现有
  同步语义为准。

## 7. 构建

- 新源文件：`src/algorithms/faster_lio/*.cpp` 由现有 `GLOB_RECURSE src/*.cpp` 自动收；
  `third_party/faster_lio/src` 只把 `laser_mapping.cc`、`options.cc`、`utils.cc`
  显式加入 `add_library(rosiwit_slam ...)`；`pointcloud_preprocess.cc` 不加入 Phase 1。
- include：`third_party/faster_lio/include`、`src/algorithms/faster_lio`。
- 依赖：yaml-cpp（本前端必需）、TBB（系统 `find_package(TBB)`；aarch64 不用上游 x86 包）、
  OpenMP、pthread；PCL/Eigen 已有。
- glog：优先本地 `shim/glog/logging.h`（`LOG/CHECK/DLOG/VLOG` 映射到 `std::cerr` + abort），
  避免给设备新增 apt 依赖；若现场已有 glog，可 `find_package(glog)` 切换。
- `Pose6D.h`：本地 plain struct；`ROOT_DIR`：移除或定义为构建目录。
- `WITH_IVOX_NODE_TYPE_PHC`：默认关（线性 iVox），保留编译开关。
- 关闭 `-march=native`（上游 README 已知 PCL 析构 core dump）。
- C++17；**Phase 1/2 默认以 GCC 7.5 为基线**（AO3 设备 runbook 的编译器）：
  把上游 6 处 `std::execution::par_unseq/unseq` 机械替换为 OpenMP 或串行；
  `points_to_add.emplace_back`/iVox 插入不能并行，必须串行/加锁；TBB 变成可选。
  若 partner 允许设备升 GCC 9+，保留上游 PSTL + TBB 2018。
  Phase 1 的 `ctest` 以选定基线为准（不是目前这台 GCC 11 的 `build/`）。

## 8. 测试

Phase 1（不连设备）：

- `test_faster_lio_frontend.cpp`：
  - `SlamFactory::createFrontend("faster_lio_frontend")` 非空；
  - 临时 YAML（`mapping.faster_lio` 最小配置）`init` 成功；
  - 合成 IMU（200 Hz）+ 合成点云（`PointXYZINormal`，`curvature` 时间），
    `onImu`/`onLidar` 多帧后 `getOdometry` 返回有限位姿；
  - `getKeyFrame` 在达到阈值后返回；`getGlobalMap` 非空；
  - 不依赖 ROS、不依赖设备、不崩溃。
- 现有 `rosiwit_slam` standalone `ctest` 全量跑一遍，确认 `fast_lio2/point_lio/fast_livo2` 无回归。

Phase 2：

- 用离线 bag（先用上游 avia/nclt 或现有 `remap_*` bag）跑 `modules.frontend: faster_lio_frontend`，
  与 `fast_lio2` 对照轨迹/关键帧/地图/CPU；
- 通过后再接 AO3：Vanjee 722 的 `LidarFrame`/IMU、`acc_scale`、外参/安装角、`planar`/`odom_mode`。

## 9. Phase 2 链路

- `SlamFactory::createFrontend` 注册 `faster_lio_frontend`；
- `modules.frontend` 从 `fast_lio2_frontend` 切到 `faster_lio_frontend`；
- `mapping.faster_lio` 段（对齐上游 `config/avia.yaml` 的字段）；
- `SlamPipeline` 的 keyframe/global map/backend 正常；`LocalizationPipeline` 的
  `use_lio_relative` 可复用同一前端；
- ROS1/ROS2 节点不改代码，只改配置；设备端 `config.json` 后置；
- AO3 的 `planar`（lock_zrp/ground_plane）是否复用 `fast_lio2` 的约束层，另行确认。

## 10. 风险

1. **GPL-2.0**：对外分发二进制会触发 GPL 义务；需商业许可或法律确认。现有 `fast_livo2`
   若来自上游移植，也要一并确认。
2. **ROS 解耦工作量**：`LaserMapping`/`MeasureGroup`/`IMUProcess` 的 ROS 类型替换、
   `Run` 线程/同步、`Pose6D`、`ROOT_DIR`、`glog`；是本项目的主要工程量。
3. **TBB/aarch64**：上游 thirdparty 是 x86；aarch64 需系统 TBB（Ubuntu 18.04 的 2017 版）
   或源码构建 2018 版；API 差异需验证。
4. **g++/C++17**：上游在 Ubuntu 18.04 建议 g++ 9；本仓库核心在目标机的编译器版本需实测。
5. **iVox 体素敏感**：上游 README 明确 iVox 对 `ivox_grid_resolution` 敏感；
   AO3 的 722 点云/场景需要调参。
6. **点时间/预处理/外参**：`curvature` 时间、`lidar_type`、`time_scale`、`extrinsic_T/R`、
   722 内置 IMU 的 `acc_scale`/安装角；Phase 2 现场验证。
7. **KeyFrame/global map**：iVox 没有 `GetAllPoints`，且是 `capacity_` 限制的 LRU；
   `getGlobalMap` 只能遍历**当前** iVox 节点/体素，不能维护“曾经加过的全部点”列表；
   导出的是当前地图快照，与上游一致。口径与 `fast_lio2` 的 `collectGlobalMap` 不同，
   需保证后端/回环/地图保存一致。
8. **SlamPipeline IMU 同步**：`m_direct_imu` / IMU 空洞策略必须与 FASTER-LIO 自带缓冲匹配，
   否则会重复积分或丢样本。

## 11. 验收

Phase 1：

- `cmake -S src/rosiwit_slam -B build && cmake --build build && ctest --test-dir build` 通过；
  构建基线 = 选定的 GCC（默认 7.5）；GCC 11 本机构建不作为设备验收；
- `test_faster_lio_frontend` 通过；`SlamFactory` 能创建；
- 核心 standalone 不链接 ROS；现有测试无回归；
- vendor 目录含 GPL-2.0 `LICENSE`、`NOTICE`、`PATCHES.md`。

Phase 2：

- `modules.frontend: faster_lio_frontend` 下离线 bag 跑通；
- odom/keyframe/global map 正常，轨迹/地图与 `fast_lio2` 对照无异常；
- CPU/帧率有可量化收益（目标：不低于 `fast_lio2` 的精度，前端 CPU 下降）；
- AO3 现场验证另行排期。

## 12. 留给 builder 的决定

- `LaserMapping::Run()` 是保留线程还是抽出同步 `ProcessOnce`（受 `SlamPipeline` 调用时序约束）；
- ROS 解耦的具体文件改法与最小 diff；
- iVox 导出 `globalMap` 的 API（遍历当前 iVox 节点/体素，不维护全量历史）；
- `Options` 直接复用上游解析器，还是把仓库键映射成上游 YAML 结构；
- glog shim 还是系统 glog；TBB 系统包还是源码构建；
- 若选 GCC 7.5：6 处 PSTL 的具体替换（哪些可 OpenMP、哪些必须串行）；
- 测试 bag/数据与对照指标；
- Phase 2 的 `planar`/`odom_mode` 是否复用 `fast_lio2` 的约束层。

## 13. 需要 partner 决定

- GPL-2.0 的最终接受方式（内部使用/商业许可/法务确认）；
- ~~**目标机编译器基线**~~：**已定 A（GCC 7.5）**——保持设备原生构建；
  上游 PSTL 机械替换为 OpenMP/串行，TBB 可选，CPU 收益在 Phase 2 重验；
  Phase 1/2 的 ctest 以 GCC 7.5 为基线，B（GCC 9+）暂不使用；
- Phase 2 的 AO3 时间点与验收数据（哪张图、哪段 bag、CPU/精度目标）；
- 是否允许在 `third_party/faster_lio` 保留上游全部 `config/*.yaml` 与 `IKFoM/ivox` 源码。
