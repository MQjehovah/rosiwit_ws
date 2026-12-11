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
