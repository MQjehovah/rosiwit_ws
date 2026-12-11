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
  同步语义为准。**Phase 2 结论（§15.6）：不特判，沿用 `fast_lio2` 的 `SlamBase` 同步喂法**。
- **Phase 2 发现的帧问题（§15.5）**：上游无重力对齐，俯装 IMU 下 world=首帧机体系，
  地图倾斜约 42°；切换默认前必须补对齐（适配层常量 `R_align` 或核内开关）。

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
   否则会重复积分或丢样本。**Phase 2 已确认（§15.6）：沿用 SlamBase/fast_lio2 同步，无需特判。**
9. **世界系重力对齐（Phase 2 新发现）**：FASTER-LIO 的 world 系是首帧机体系，不随重力对齐；
   俯装传感器（万集 722，g_tilt 41.6°）下地图/位姿整体倾斜约 42°，与 fast_lio2 的
   `gravity_align` 不等价。上 AO3 前必须补对齐（§15.5）。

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

## 14. Phase 1 验收记录（2026-12-11）

被测 commit：`74e5b727`（Task 1–3 完成后）。结论：**Phase 1 通过**——新增 core/frontend
测试全绿，全量 ctest 的 11 个失败均为改动前基线已存在的工具链/环境问题，与本次改动无关。

### 14.1 环境与工具链

| 项 | 值 |
|---|---|
| 环境 | WSL2 Ubuntu 18.04.6 LTS（kernel 6.18.58.1-microsoft-standard-WSL2），20 核 / 16 GB |
| 编译器 | GCC/G++ 7.5.0（`g++ (Ubuntu 7.5.0-3ubuntu1~18.04) 7.5.0`） |
| 构建工具 | CMake 3.16.9、CTest 3.16.9、GNU Make 4.1 |
| 系统依赖 | PCL 1.8.1、OpenCV 3.2.0、Eigen 3.3.4、Ceres 1.13.0、yaml-cpp 0.5.2、系统 glog |
| gtest | libgtest-dev 1.8.0，手工构建于 `/home/jmq/gtest_build`，经临时 `FindGTest.cmake` shim 暴露 `GTest::gtest`/`GTest::gtest_main` |
| 可选依赖 | fast_gicp 预构建、Sophus 头文件（均在临时目录），本次**未安装任何系统包** |

`build-gcc75` 为已存在的构建目录（不提交），其 CMake 缓存已配置上述 gtest shim /
fast_gicp / Sophus 路径，本次 configure 直接复用。注意本机 `ctest` 3.16.9 不支持
`ctest --test-dir`（CMake 3.20 起才提供），故实际以 `cd <build-dir> && ctest` 执行。

### 14.2 全量 standalone 构建

```bash
# WSL, GCC 7.5
cmake -S src/rosiwit_slam -B src/rosiwit_slam/build-gcc75 -DCMAKE_BUILD_TYPE=Release
cmake --build src/rosiwit_slam/build-gcc75 -j4
```

configure 成功。`cmake --build` 在 `test_pcd_map_manager.cpp`（gtest 1.8 无
`testing::TempDir`）处失败、退出码 2；改用 `cmake --build ... -j4 -- -k` 继续构建其余目标。
说明：`librosiwit_slam.a` 在 Task 3 结束时（18:42）已构建，本次 configure/build 判定其为最新
状态、**未重新编译库**；本次实际新建 34 个测试可执行文件（15 → 49/60），其余 11 个测试因下述
**改动前已存在**的编译错误无法生成。HEAD 与基线（`8e96ccd8`）的构建错误完全一致，共 14 行：

- `test/test_pcd_map_manager.cpp:274`、`test/test_grid_map_generator.cpp:131/132`：gtest 1.8 无 `testing::TempDir`；
- `src/algorithms/fast_lio2/map_builder/ieskf.h:3`（由多个测试目标包含）、`test/test_ieskf_planar.cpp:12`：缺 `sophus/so3.hpp`（Sophus include 是库的 PRIVATE，测试目标拿不到）；
- `test/test_fast_livo2_frontend.cpp:94`：PCL 1.8 的 `PointCloud::Ptr` 是 `boost::shared_ptr`，与 `std::shared_ptr` 不匹配；
- `test/test_localization_debug_state.cpp:183`：缺 `ROSIWIT_ROS1_CONFIG_DIR` 定义；
- `tools/reloc_bench.cpp:115`：PCL 1.8 无 `pcl::PointXYZINormal(x,y,z)` 构造。

### 14.3 全量 ctest 与基线对照

基线做法：从 `8e96ccd8`（vendor 之前）导出源代码（`git archive` 解压到 `/home/jmq/fl-baseline`），
用同一 GCC 7.5 / CMake 3.16.9、同一外部依赖配置构建，并执行同一套测试：

```bash
# 基线 8e96ccd8
cmake -S src/rosiwit_slam -B build -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_MODULE_PATH=/mnt/c/Users/mqjeh/AppData/Local/Temp/opencode/gtest-mod \
  -Dfast_gicp_DIR=/mnt/c/Users/mqjeh/AppData/Local/Temp/opencode/fast_gicp-prefix/lib/cmake/fast_gicp \
  -DSOPHUS_INCLUDE_DIR=/mnt/c/Users/mqjeh/AppData/Local/Temp/opencode/sophus-include
cmake --build build -j4 -- -k
cd build && ctest --output-on-failure
# 基线 ctest 尾部：81% tests passed, 11 tests failed out of 58

# HEAD 74e5b727
cd src/rosiwit_slam/build-gcc75 && ctest --output-on-failure
# HEAD ctest 尾部：82% tests passed, 11 tests failed out of 60
```

| 运行 | 测试数 | 通过 | 失败 | 失败项 |
|---|---|---|---|---|
| 基线 `8e96ccd8` | 58 | 47 | 11 | 全部 Not Run（编译失败） |
| HEAD `74e5b727` | 60 | 49 | 11 | 与基线同名同因（见下） |

11 个失败项（两次运行完全一致）：`test_fast_livo2_frontend`、`test_grid_map_generator`、
`test_ieskf_noise_scaling`、`test_ieskf_planar`、`test_ieskf_wheel_speed`、
`test_lidar_genz_p2p`、`test_lidar_ground`、`test_lidar_reuse_correspondences`、
`test_lidar_wheel_fusion`、`test_localization_debug_state`、`test_pcd_map_manager`。

新增测试（HEAD）：
- `test_faster_lio_core`：**2/2 通过**（0.07 s）；
- `test_faster_lio_frontend`：**5/5 通过**（0.50 s）。

其余 47 个基线测试在 HEAD 全部通过（49 = 47 + 2），无回归。以上为**单次运行**结果，
未做重复运行以排除计时抖动。

### 14.4 核心无 ROS 检查

设计 brief 中的原样命令（会扫到文本/配置/文档文件）有 8 处命中：`pointcloud_preprocess.h`
3 处（:4/:143/:157）+ `pointcloud_preprocess.cc` 2 处（:14/:45），共 5 处（Phase 1 不构建的
Livox/ROS 参考实现，按约定排除）；`config/livox.yaml` 注释 1 处（:6）、`NOTICE` 1 处（:70）、
`PATCHES.md` 1 处（:30）——均不参与编译，合计 8 处。只检查参与编译的源码/头文件并排除
`pointcloud_preprocess.*`：

```bash
grep -R -n -E '#include <ros/|#include <sensor_msgs/|#include <nav_msgs/|livox_ros_driver' \
  --include='*.h' --include='*.hpp' --include='*.cc' --include='*.cpp' \
  --exclude=pointcloud_preprocess.h --exclude=pointcloud_preprocess.cc \
  src/rosiwit_slam/third_party/faster_lio \
  src/rosiwit_slam/src/algorithms/faster_lio \
  src/rosiwit_slam/include/algorithms/faster_lio
# 输出：空（0 命中，grep exit 1）
```

`laser_mapping` / `imu_processing` / `ivox3d` / `options` / `utils` / `faster_lio_frontend`
均无 ROS 依赖，硬约束满足。

### 14.5 结论

Phase 1 验收通过：standalone 配置/构建完成，核心库就绪（Task 3 产物，最新状态），49/60 个
测试可执行文件构建成功；`test_faster_lio_core` 与 `test_faster_lio_frontend` 全绿；
`SlamFactory::createFrontend("faster_lio_frontend")` 由 `test_faster_lio_frontend` 的
`Create` 用例覆盖并通过；核心无 ROS；全量测试相对基线无回归。既有 11 个失败是 GCC 7.5 /
PCL 1.8 / gtest 1.8 / 缺 Sophus 头等环境问题，均已在基线复现，不计为本次回归。

## 15. Phase 2 离线验证记录（2026-12-11，Task 5；Task 6 复验见 §15.9）

**Task 5 结论：链路已跑通，但地图帧未通过验收——FASTER-LIO 的世界系没有重力对齐，在万集 722
俯装 41.6° 的 bag 上整张地图倾斜 42.6°。**
其余指标（轨迹形状、关键帧、全局图、IMU 同步）均正常，详见 15.4–15.6。

**Task 6 结论（2026-12-11）：适配层补重力对齐后地图帧验收通过**——同一 bag 复跑，
地面法向与 +z 夹角 **1.07°**（< 2°），与 fast_lio2 SE(3) 对齐后平移 **mean 0.040 m**（< 5 cm）、
姿态 **p95 1.74°**（< 3°），固定世界旋转从 42.44° 降到 1.10°；帧数/丢帧/关键帧无异常。
`modules.frontend` 出厂默认仍不切换。详见 §15.9。

### 15.1 环境、bag 与工具链

| 项 | 值 |
|---|---|
| 环境 | WSL2 Ubuntu 18.04.6 LTS，16 GB，20 核 |
| 编译器 | GCC/G++ 7.5.0（设备基线） |
| ROS | ROS1 Melodic（`/opt/ros/melodic`），catkin_make |
| 构建 | 工作区 `/home/jmq/faster-lio-phase2/ros1_ws`（worktree 的临时副本），目标 `rosiwit_slam_ros1_node` |
| bag | `/home/jmq/remap_20261202.bag`：126 s，930 MB，1249 帧 `/vanjee_points722`（`lidar` 系，含 `timestamp` 字段，`curvature` 0.015–99.95 ms），24976 帧 `/vanjee_lidar_imu_packets`（≈198 Hz），含 `/tf`、`/tf_static` |
| bag sha256 | `9e3a1007f774ff01b6774fdb20936a2cc04a3591357e06f03f632d30665e4fd5` |
| 线程 | `OMP_NUM_THREADS=4`（A/B 相同） |

注：构建期本机曾出现中断构建留下的 0 字节 `.o` / 生成消息头，清掉 0 字节文件、重生成
`xzrobot_ros_dependency` 消息并显式设置 `PYTHONPATH` 后构建成功；均为临时工作区问题，未改仓库代码。

### 15.2 临时配置

从 `ros1_ws/src/rosiwit_slam_ros1/config/default.yaml` 生成临时 YAML（不提交），只覆盖：

```yaml
global:
  startup_mode: mapping
  modules:
    frontend: "faster_lio_frontend"   # A 组；B 组为 fast_lio2_frontend
    backend: ""                        # 前端 A/B 隔离，不掺后端修正
    loop_closure: ""
mapping:
  odom_mode: none                      # FASTER-LIO 不用轮速
  frontend:
    planar: { mode: none }             # 纯 LIO 对照
  faster_lio:                          # 默认.yaml 中注释块原样启用（avia 默认）
    ivox_grid_resolution: 0.5
    ivox_nearby_type: 18
    filter_size_surf: 0.5
    filter_size_map: 0.5
    max_iteration: 4
    esti_plane_threshold: 0.1
    det_range: 300.0
    cube_side_length: 200
    keyframe_trans_thresh: 1.0
    keyframe_rot_thresh: 0.17
```

`global.extrinsics` 保持默认单位阵、`global.input.acc_scale/gyro_scale=1.0`；`mapping.faster_lio`
不重复外参/尺度/噪声。`default.yaml` 只加注释，`modules.frontend` 出厂默认仍是 `fast_lio2_frontend`。
`mapping.frontend.gravity_align: true` 沿用 `default.yaml`（Task 6 起 faster_lio 适配层也读它，见 §15.9）。

### 15.3 运行命令

```bash
# WSL, 构建
cd /home/jmq/faster-lio-phase2/ros1_ws && source /opt/ros/melodic/setup.bash
catkin_make -DCMAKE_BUILD_TYPE=Release -j2   # 或 cmake --build build --target rosiwit_slam_ros1_node -- -j2

# 每次运行：roscore(11399) + 节点 + 录 /lio_odom,/global_map,/mapping_path,/slam/debug/state + 播包
export ROS_MASTER_URI=http://localhost:11399 OMP_NUM_THREADS=4
rosrun rosiwit_slam_ros1 rosiwit_slam_ros1_node _config_file:=<temp.yaml> __name:=fl_eval_fl
rosbag play /home/jmq/remap_20261202.bag \
  --topics /vanjee_points722 /vanjee_lidar_imu_packets /tf /tf_static /odom -r 1.0
# A 组 faster_lio_frontend，B 组 fast_lio2_frontend，各跑一次；同一套脚本：
# /home/jmq/fl_phase2_eval/run_eval.sh {fl|flio2} 1.0 <bag> <outdir>
```

### 15.4 odom / 关键帧 / 全局图证据

| 指标（同 126 s） | FASTER-LIO | fast_lio2 |
|---|---|---|
| `/lio_odom` 原始行数 / 去重后帧数（≈5.4 行/帧） | 6726 / 1246 | 6709 / 1243 |
| `/mapping_path` 位姿数（≈10 Hz 帧） | 1246 | 1243 |
| `mapping.keyframes`（`/slam/debug/state`） | **56** | **56** |
| `/global_map` 条数 / 最后一条点数 | 3 / 9877 | 3 / 10746 |
| 未出包：`[sync]` 丢帧 / 缓冲溢出 | 0 / 0 | 0 / 0 |
| 输入 1 s 统计 | imu+198、lidar+10，dropped+0 | 同 |
| 轨迹路径长度 | 22.01 m | 21.74 m |
| 首→末位置 | (0.00,-0.31,-1.03) → (6.15,-0.45,-0.82) | (-0.01,0.45,-0.98) → (6.25,0.26,-1.06) |

`getOdometry`/`getKeyFrame`/`getGlobalMap` 均有持续输出；1249 帧中 1246 帧产出位姿
（其余 3 帧为 IMU 初始化/未出结果），无 IMU 覆盖不足丢帧。关键帧 56 与 fast_lio2 完全一致。

### 15.5 与 fast_lio2 的轨迹/地图对照

数据源是 `/lio_odom`（`nav_msgs/Odometry`）。该话题是**高频发布**：同一 header stamp 会重复
输出约 5.4 行，位姿完全相同；按 header stamp 去重后 FASTER-LIO 1246 帧、fast_lio2 1243 帧，
与 `/mapping_path` 的位姿数一一对应。最近时间戳配对（≤20 ms）得 **1243/1246 帧**
（max Δt = 0；FL 起点早于 FL2 的 3 帧不参与），做 SE(3) 刚体对齐（无尺度）后：

| 指标 | 值 |
|---|---|
| 平移残差 mean / median / p95 / max | **0.042 m / 0.039 m / 0.087 m / 0.159 m** |
| 对齐后姿态残差 mean / p95 / max | 1.28° / 2.19° / 5.19° |
| 对齐所需的**固定世界旋转** | **42.44°**（绕 x，即安装俯仰） |
| 全局图主平面法向与 +z 夹角（RANSAC 8 cm） | **42.62°**（FASTER-LIO） vs **0.89°**（fast_lio2） |
| 输出 z 跨度 | 3.80 m vs 0.12 m |

可复现命令与工具已提交在 `tools/offline_eval/`（不提交 bag）；源包
`remap_20261202.bag` 的 sha256 为
`9e3a1007f774ff01b6774fdb20936a2cc04a3591357e06f03f632d30665e4fd5`：

```bash
$ python2 tools/offline_eval/extract_bag.py out_fl/topics.bag out_fl/run
odom_msgs=6726 map_msgs=3 map_points=9877 map_frame=map path_poses=1246
$ python2 tools/offline_eval/extract_bag.py out_flio2/topics.bag out_flio2/run
odom_msgs=6709 map_msgs=3 map_points=10746 map_frame=map path_poses=1243
$ python2 tools/offline_eval/compare_traj.py out_fl/run_tum.txt out_flio2/run_tum.txt
out_fl/run_tum.txt: rows=6726 unique_stamps=1246
out_flio2/run_tum.txt: rows=6709 unique_stamps=1243
paired unique stamps=1243/1246 (99.8%), max_dt=0.000000s
trans residual after SE(3) alignment: mean=0.042m median=0.039m p95=0.087m max=0.159m
constant frame rotation R: 42.44deg
rotation residual after alignment: mean=1.28deg p95=2.19deg max=5.19deg
```

（早期记录的 “6711” 是**未去重的 `/lio_odom` 原始行**中匹配上的行数；按帧去重后应为
1243/1246，残差数值基本不变。）

轨迹形状高度一致（22 m 上 4 cm 级），但 FASTER-LIO 的整个世界系相对 fast_lio2 固定转了
≈42°，地图主平面（地面）同样倾斜 42.6°。这不是轨迹误差，而是**世界系定义差异**。

**根因**：FASTER-LIO 的 `IMUProcess::IMUInit` 只把重力写进 body 系
（`init_state.grav = S2(-mean_acc/|mean_acc|*g)`，`third_party/faster_lio/include/imu_processing.hpp:140`），
初始 `rot` 仍为单位阵，因此 world = 首帧 IMU 机体系。fast_lio2 的
`mapping.frontend.gravity_align: true` 会把 `r_wi` 旋到重力
（`src/algorithms/fast_lio2/map_builder/imu_processor.cpp:110-116`）。本 bag 的 IMU 实测
`g_tilt=41.56°`（`[FLIO2] init diag`），所以 FASTER-LIO 输出地图倾斜 ≈41.6°。
Task 5 时 `parseFasterLioConfig` 不读 `mapping.frontend.gravity_align`，上游也没有对应开关；
**Task 6 已在适配层补上（不读核心数学），见 §15.9**。

**影响**：`getClouds(world)`、`getKeyFrame().pose`、`getGlobalMap` 都在倾斜世界系；ROS 层
`composeRightInv(out.pose, baseFootprintLidar())` 再叠安装外参后，`/lio_odom` 的 base 位姿俯仰
≈42°，2D 栅格/导航/定位（z-up 假设）不可用。这正是 Step 2 要检查的“地图二次旋转”。
（Task 6 修复后 `/lio_odom` 世界系 z 朝上，§15.9。）

### 15.6 `m_direct_imu` / IMU 空洞策略结论

**不增加 `m_direct_imu` 特判**，沿用 `fast_lio2` 的 `SlamBase` 同步喂法：

- `SlamBase::popSyncedPackage` 给每个包 `imus = [帧窗内样本] + 1 个前瞻样本`
  （`src/slam_core/slam_base.cpp:177-187`），与上游 FAST-LIO `sync_packages` 的
  “前沿多带一个 IMU 样本”语义一致；`laser_mapping.cc:278` 要求
  `last_timestamp_imu_ >= lidar_end_time_`，前瞻样本正好满足。
- `SlamPipeline::handleMapping` 在 `m_direct_imu=false` 时把 `pkg.imus` 交给
  `frontend->onImu`（`slam_pipeline.cpp:922-928`），`FasterLioFrontend::onLidar`
  只消费 `<= end_time` 的窗口 + 一个前瞻样本（`faster_lio_frontend.cpp:386-412`），
  每个 IMU 样本只进核心一次；前瞻样本在下一包重复出现，与 fast_lio2 相同，核心
  `IMUProcess` 对 `tail->time < last_lidar_end_time_` 的样本会跳过，重复时间戳 dt=0，不构成双积分。
- `fast_livo2_frontend` 的 `m_direct_imu=true`（`slam_pipeline.cpp:414-418`）是为其
  自预处理/预积分实时喂 IMU；FASTER-LIO 不需要，若强开反而绕过 `SlamBase` 的 5 ms 空洞插值，
  与 fast_lio2 行为分叉。
- 实测：126 s/1249 帧 0 丢帧、0 `[sync]` 告警、56 关键帧，轨迹与 fast_lio2 4 cm 级一致，
  无双积分迹象。

### 15.7 CPU / 吞吐

| 指标 | FASTER-LIO | fast_lio2 |
|---|---|---|
| 节点进程 CPU（播包窗口） | 79.18 s | 73.03 s |
| 每帧进程 CPU（/mapping_path 1246/1243 帧） | 63.5 ms | 58.7 ms |
| tracking 线程 busy（最后 10 帧合计/每帧） | 90.2 / 9.0 ms | 55.9 / 5.6 ms |
| 播包 126 s 是否跟得上 10 Hz | 是（无积压，peak≤4） | 是（peak≤3） |

本机（x86 WSL，`OMP_NUM_THREADS=4`）FASTER-LIO 进程 CPU 反而高约 8%，tracking 线程高约 60%；
未复现“前端 CPU 下降”的目标。x86 上的 OpenMP/iVox 开销不能直接外推到 AO3 ARM，需 Task 6 实测。

### 15.8 结论与后续

1. **链路层面 Phase 2 通过**：`modules.frontend: faster_lio_frontend` 可切换，
   odom/keyframe/global map 持续输出，IMU 同步无双积分，轨迹形状与 fast_lio2 一致。
2. **地图帧（Task 5）不通过 → Task 6 修复后通过**：缺重力对齐时地图倾斜 42.6°；
   适配层 `R_align` 上线后地面法向与 +z 夹角 1.07°、与 fast_lio2 姿态 p95 1.74°（§15.9）。
   出厂默认仍未切换，AO3 站点验证（Task 7）后再定。
3. 已采用的方案（Task 6 完成）：**适配层**在 `FasterLioFrontend` 用首个被覆盖帧的 IMU 均值 acc
   求常量 `R_align`（与 fast_lio2 `gravity_align` 同式），对 `getOdometry` 的 pose/vel、
   `getClouds` 的 world、`getKeyFrame` 的 pose、`getGlobalMap` 统一左乘；不动核心数学。
   未采用的备选：给 `LaserMapping`/`IMUProcess` 增加 `gravity_align` 开关（改数学，需单独评审）。
   验收断言：地面法向与 z 夹角 < 2°，与 fast_lio2 对齐后平移残差 < 5 cm、姿态残差 < 3°——均已满足。
4. **CPU 目标**需在 AO3 ARM 上复测；本机数据仅作链路/一致性证据（Task 6 复跑 CPU 76.4 s/126 s，
   与 Task 5 的 79.2 s 同级，对齐开销可忽略）。

### 15.9 Task 6 复验：适配层重力对齐（2026-12-11）

**实现**（只改适配层，`third_party/faster_lio/**` 与核心数学零改动）：

- `FasterLioConfig` 新增 `gravity_align`（默认 `true`），读 `mapping.frontend.gravity_align`
  （与 fast_lio2/point_lio 共用同一个键）；`mapping.faster_lio.gravity_align` 不读取，出现时告警。
- 首个**被 IMU 覆盖、真正送进核心**的帧（`onLidar` 中 `covered` 且未冻结，入队前，持
  `m_process_mu`）：用该帧 IMU 窗（`time <= end_time`，不含前瞻样本）的均值 acc 计算
  `R_align = Quaterniond::FromTwoVectors((-mean_acc).normalized(), (0,0,-1))` 并冻结。
  为使样本集与核心 `ImuProcess::IMUInit` 首次看到的 `meas.imu_` 完全一致，未被覆盖、但已推进
  核心的样本先累加，到首个覆盖帧一并参与均值（正常起始时该累加为空，即本帧窗）。
  `gravity_align: false` 时同样冻结为单位阵（不再重算）。
- 统一左乘 `R_align`：`getOdometry` 的 `rot/trans/vel`、`getClouds` 的 `world`、
  `getKeyFrame().pose`（核心 `getOdometry` 返回后、阈值比较前做一次）、`getGlobalMap`。
  `body` / `KeyFrame.cloud` 不变（仍是 IMU body）。日志每实例一次：
  `[FasterLio] gravity_align=1 tilt=41.5628deg samples=3 |a|=9.87097` / `gravity_align=0`。
- 单测（`test_faster_lio_frontend`，7/7 通过）：新增 `GravityAlignRotatesWorldToZUp`
  （30° 倾斜 acc + 世界水平地面，断言 `odom.rot*(-acc)` ≈ -z、world 地面法向 < 2°、
  body 仍是倾斜 body up、`KeyFrame.pose` 与对齐后 odom 一致、全局图水平）与
  `GravityAlignDisabledKeepsInitialFrame`（`odom.rot ≈ I`、world/map 仍倾斜 > 20°）；
  既有 5 个用例不变（`acc=(0,0,9.81)` → `R_align=I`）。

**复跑**（与 §15.1/§15.3 同一环境、同一 bag、同一 `run_eval.sh`；只把 3 个改动文件同步到
`/home/jmq/faster-lio-phase2/src/rosiwit_slam` 后重建 `rosiwit_slam_ros1_node`）：

```bash
# WSL2 Ubuntu 18.04 / GCC 7.5 / ROS Melodic
cd /home/jmq/faster-lio-phase2/ros1_ws && source /opt/ros/melodic/setup.bash
cmake --build build --target rosiwit_slam_ros1_node -- -j4
bash /home/jmq/fl_phase2_eval/run_eval.sh fl 1.0 /home/jmq/remap_20261202.bag \
     /home/jmq/fl_phase2_eval/out_fl_grav
python2 tools/offline_eval/extract_bag.py /home/jmq/fl_phase2_eval/out_fl_grav/topics.bag \
     /home/jmq/fl_phase2_eval/out_fl_grav/run
python2 tools/offline_eval/compare_traj.py /home/jmq/fl_phase2_eval/out_fl_grav/run_tum.txt \
     /home/jmq/fl_phase2_eval/out_flio2/run_tum.txt
python2 tools/offline_eval/map_plane.py /home/jmq/fl_phase2_eval/out_fl_grav/topics.bag
python2 tools/offline_eval/map_plane.py /home/jmq/fl_phase2_eval/out_flio2/topics.bag
```

bag sha256 复核仍为 `9e3a1007f774ff01b6774fdb20936a2cc04a3591357e06f03f632d30665e4fd5`。
输出（原样）：

```
[FasterLio] gravity_align=1 tilt=41.5628deg samples=3 |a|=9.87097
odom_msgs=6730 map_msgs=3 map_points=9326 map_frame=map path_poses=1247
t=[1796220281.260, 1796220407.457] path_len=21.89m x=[-0.03, 8.43] y=[-1.22, 4.30] z=[-1.06, -0.91]
first=(-0.006,0.454,-0.981) last=(6.139,0.239,-0.945)
paired unique stamps=1243/1247 (99.7%), max_dt=0.000000s
trans residual after SE(3) alignment: mean=0.040m median=0.036m p95=0.086m max=0.104m
constant frame rotation R: 1.10deg
rotation residual after alignment: mean=1.19deg p95=1.74deg max=2.98deg
path_len A=21.88m B=21.74m
A span=[ 8.46  5.52  0.15] B span=[ 8.62  5.55  0.12]
points=9326 frame=map
dominant plane: inliers=1732 (18.6%) normal=[0.0003 0.0186 0.9998] angle_to_z=1.07deg
points=10746 frame=map     # fast_lio2 基线, 同一工具
dominant plane: inliers=1956 (18.2%) normal=[0.0066 0.0141 0.9999] angle_to_z=0.89deg
# node.log: [sync]=0, skip(no IMU coverage)=0, IMU gap=0, dropped_frames=0, keyframes=56
# timing: cpu_play_s=76.400 wall_play_s=127.460
```

| 验收项 | 目标 | Task 5（无对齐） | Task 6（对齐后） |
|---|---|---|---|
| 地图主平面法向与 +z 夹角 | **< 2°** | 42.62° | **1.07°** ✅ |
| 与 fast_lio2 SE(3) 对齐后平移 mean / p95 | **mean < 5 cm** | 0.042 / 0.087 m | **0.040 / 0.086 m** ✅ |
| 姿态残差（对齐后）mean / p95 | **p95 < 3°** | 1.28 / 2.19° | **1.19 / 1.74°** ✅ |
| 对齐所需固定世界旋转 | — | 42.44° | **1.10°** |
| 位姿帧数 / 丢帧 / 关键帧 | 无异常 | 1246 / 0 / 56 | 1247 / 0 / 56 ✅ |

说明：

- 首帧位姿 1 帧之差（1247 vs 1246、`/lio_odom` 首帧早 0.1 s）是回放/录制启动时序，不是丢帧
  （`dropped_frames=0`、`[sync]` 0 条）。
- `/global_map` 点数 9326 vs 9877（-5.6%）是 iVox 轴对齐体素在旋转后的成员变化，不是地图缺失；
  轨迹路径长度/包围盒不变（21.88 vs 21.74 m，span 8.46/5.52/0.15 vs 8.62/5.55/0.12 m）。
- `samples=3`：本 bag 首个被覆盖的 lidar 帧对应的 IMU 窗只有 3 个样本（起始瞬态）。倾斜角
  41.5628° 与 fast_lio2 `[FLIO2] init diag` 的 `g_tilt=41.56°` 一致；日志保留 `samples=`/`|a|`
  供现场诊断（若 IMU 起始异常，可据此判断）。
