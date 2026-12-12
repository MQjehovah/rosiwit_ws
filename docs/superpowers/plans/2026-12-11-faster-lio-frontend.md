# FASTER-LIO 前端接入实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 把上游 `gaoxiang12/faster-lio`（commit `8038fbac95283708fe2aa30658b7e116a7ace6d8`）作为 `rosiwit_slam` 的第四个 LIO 前端接入，Phase 1 独立可编译/可单测，Phase 2 可切进建图/定位链路。

**Architecture:** vendor 上游 `LaserMapping` + `iVox` + `IKFoM` + `IMUProcess`；只做 ROS 解耦和 GCC 7.5 的 PSTL 机械替换；新增 `FasterLioFrontend : IFrontend` 适配层、`SlamFactory` 注册、`mapping.faster_lio` 配置和单测。

**Tech Stack:** C++17、PCL、Eigen、yaml-cpp、OpenMP、可选 TBB、GCC 7.5（设备基线）。

**Spec:** `docs/superpowers/specs/2026-12-11-faster-lio-frontend-design.md`

## Global Constraints

- **GCC 7.5 基线**：不使用 `<execution>`/PSTL；上游 `par_unseq/unseq` 机械替换为 OpenMP 或串行；`points_to_add.emplace_back`/iVox 插入必须串行/加锁；TBB 可选。
- **GPL-2.0**：vendor 目录必须含上游 `LICENSE`、`NOTICE`（URL + commit）、`PATCHES.md`；对外分发前需法务/商业许可确认。
- **不重写算法**：`ivox3d/**`、`IKFoM_toolkit/**`、`use-ikfom.hpp`、`so3_math.h` 原样；`laser_mapping`/`imu_processing` 只做 ROS 类型/传输的机械替换。
- **核心不依赖 ROS**：`rosiwit_slam` standalone 不 include `ros/ros.h`/`sensor_msgs`/`nav_msgs`/`livox_ros_driver`。
- **配置单一来源**：`global.extrinsics`、`global.input.acc_scale/gyro_scale`、现有 `mapping.frontend` 噪声键为权威；`mapping.faster_lio` 只放上游特有调参；不重复 `extrinsic_T/R`。
- **坐标系**：`getClouds(body)` / `KeyFrame.cloud` 必须是 **IMU body**；上游 `scan_down_body_` 是雷达系，适配层用 `r_il/t_il` 转一次。
- **Phase 1 不构建 `pointcloud_preprocess.cc`**；`LaserMapping` 去掉 `preprocess_`/Livox 回调。
- **iVox 是 LRU**：`getGlobalMap` 只遍历当前 iVox 节点/体素，不维护历史全量。
- 关闭 `-march=native`；`WITH_IVOX_NODE_TYPE_PHC` 默认关。

## Review Focus

- AO3 约 38–42° 的雷达安装外参：适配层若忽略 `global.extrinsics`，地图/里程计会整体歪；Task 3 的前端测试必须用非零外参断言，Task 4 ctest 复跑。
- `KeyFrame.cloud`/`getClouds(body)` 的雷达系 vs IMU body：上游 `scan_down_body_` 是雷达系，漏转会二次旋转；Task 3 断言坐标系。
- IMU 时间乱序/空洞/重复消费：上游 `IMUProcess` 自带缓冲，SlamBase 也有一层；Task 3 用乱序/空洞样本验证不双积分。
- iVox LRU：容量淘汰后 `getGlobalMap` 与“曾经加过的全部点”不同；Task 3 验证当前快照口径。
- GCC 7.5 下 PSTL 替换的数据竞争：`points_to_add.emplace_back`、iVox 节点插入不能并行；Task 2 code review + 单帧/多帧构建验证。

---

### Task 1: Vendor 上游 + 来源记录

**Files:**
- Create: `src/rosiwit_slam/third_party/faster_lio/`（上游核心文件）
- Create: `src/rosiwit_slam/third_party/faster_lio/LICENSE`
- Create: `src/rosiwit_slam/third_party/faster_lio/NOTICE`
- Create: `src/rosiwit_slam/third_party/faster_lio/PATCHES.md`

**Interfaces:**
- Consumes: 上游 commit `8038fbac95283708fe2aa30658b7e116a7ace6d8`
- Produces: 后续任务使用的 `third_party/faster_lio/include`、`src/{laser_mapping,options,utils}.cc`、`config/*.yaml`

- [ ] **Step 0: 确认构建环境**

```bash
bash -lc 'g++ --version | head -1; cmake --version | head -1; for p in pcl_common eigen3 opencv4 yaml-cpp; do pkg-config --modversion $p; done'
# 期望 GCC 7.5；缺 PCL/Eigen/OpenCV/yaml-cpp 时用设备/现有容器，不改本机系统
```

- [ ] **Step 1: 克隆并固定 commit**

```bash
rm -rf /tmp/faster-lio-vendor
git clone --depth 1 https://github.com/gaoxiang12/faster-lio /tmp/faster-lio-vendor
git -C /tmp/faster-lio-vendor rev-parse HEAD   # 期望 8038fbac95283708fe2aa30658b7e116a7ace6d8
```

- [ ] **Step 2: 复制核心文件**

复制 `include/{common_lib.h,imu_processing.hpp,pointcloud_preprocess.h,laser_mapping.h,options.h,so3_math.h,use-ikfom.hpp,utils.h,ivox3d/**,IKFoM_toolkit/**}`、
`src/{laser_mapping.cc,options.cc,pointcloud_preprocess.cc,utils.cc}`、`config/*.yaml`、`LICENSE` 到 `src/rosiwit_slam/third_party/faster_lio/`。
**不复制** `app/`、`launch/`、`msg/`、`rviz_cfg/`、`thirdparty/livox_ros_driver/`、`thirdparty/tbb2018_20170726oss_lin.tgz`。
`pointcloud_preprocess.*` 只作 reference，Phase 1 不加入构建。

- [ ] **Step 3: 写 NOTICE / PATCHES 骨架**

`NOTICE` 写上游 URL、commit、GPL-2.0、修改范围；`PATCHES.md` 先列 Task 2 的逐文件改动清单（后续补齐）。

- [ ] **Step 4: 验证来源**

```bash
grep -R "8038fbac" -n src/rosiwit_slam/third_party/faster_lio/NOTICE
test -f src/rosiwit_slam/third_party/faster_lio/LICENSE
```

- [ ] **Step 5: Commit**

```bash
git add src/rosiwit_slam/third_party/faster_lio
git commit -m "vendor: faster-lio 8038fba (GPL-2.0, core files only)"
```

---

### Task 2: ROS 解耦 + GCC 7.5 PSTL 替换

**Files:**
- Modify: `src/rosiwit_slam/third_party/faster_lio/include/{laser_mapping.h,common_lib.h,imu_processing.hpp,options.h,utils.h}`
- Modify: `src/rosiwit_slam/third_party/faster_lio/src/{laser_mapping.cc,options.cc,utils.cc}`
- Modify: `src/rosiwit_slam/third_party/faster_lio/include/ivox3d/ivox3d.h`（PSTL 两处）
- Create: `src/rosiwit_slam/third_party/faster_lio/include/glog/logging.h`（shim）
- Create: `src/rosiwit_slam/third_party/faster_lio/include/faster_lio/Pose6D.h`（plain struct）
- Modify: `src/rosiwit_slam/third_party/faster_lio/PATCHES.md`
- Modify: `src/rosiwit_slam/CMakeLists.txt`（vendor 源/包含/核心测试目标）
- Test: `src/rosiwit_slam/test/test_faster_lio_core.cpp`（新增）

**Interfaces:**
- Produces:
  - `bool faster_lio::LaserMapping::InitWithoutROS(const std::string& yaml)`
  - `void inputCloud(const CloudType::Ptr& cloud, double start, double end)`
  - `void inputImu(const IMUSample& imu)`
  - `bool processOnce()`（或等价同步入口）
  - `bool getOdometry(PoseStamped& out) const`
  - `bool getBodyCloud(CloudType::Ptr& out) const`
  - `bool getWorldCloud(CloudType::Ptr& out) const`
  - `bool getGlobalMap(PointVec& out) const`

- [ ] **Step 1: 写失败的 core smoke test**

`test_faster_lio_core.cpp`：

```cpp
TEST(FasterLioCore, InitWithoutRosAndOdometry) {
  // 临时 YAML: mapping 段最小配置 + 非零 extrinsic
  faster_lio::LaserMapping m;
  ASSERT_TRUE(m.InitWithoutROS(yaml_path));
  for (int i = 0; i < 10; ++i) { IMUSample s; s.time = t0 + i * 0.01; m.inputImu(s); }
  CloudType::Ptr cloud = makeSyntheticPlane();   // PointXYZINormal, curvature=时间
  m.inputCloud(cloud, t0, t1);
  ASSERT_TRUE(m.processOnce());
  PoseStamped odom;
  ASSERT_TRUE(m.getOdometry(odom));
  EXPECT_TRUE(odom.trans.allFinite());
}
```

当前上游含 ROS 头，standalone 构建失败 = 红。

- [ ] **Step 2: 运行并确认失败**

```bash
cmake -S src/rosiwit_slam -B src/rosiwit_slam/build-gcc75 -DCMAKE_BUILD_TYPE=Release
cmake --build src/rosiwit_slam/build-gcc75 --target test_faster_lio_core -j4
# 期望：编译失败于 ros/ros.h / sensor_msgs / livox_ros_driver
```

- [ ] **Step 3: 机械解耦（不改数学）**

- `laser_mapping.h/.cc`：去掉 `ros/ros.h`、`sensor_msgs/*`、`nav_msgs/*`、`livox_ros_driver/*`、`tf`、`Publish*`、`SubAndPubToROS`、`LoadParams(ros::NodeHandle)`；保留 `InitWithoutROS`、`Run`、`SyncPackages`、`ObsModel`、`MapIncremental`、`IMUProcess`、`iVox`。增加 `inputCloud`/`inputImu`/`processOnce` 与只读 getter；`pointcloud_preprocess`/`preprocess_` 移除。
- `common_lib.h`：去掉 ROS/eigen_conversions/nav/sensor；`MeasureGroup::imu_` 改核心 IMU 队列；`Pose6D` 用 plain struct；去掉 `ROOT_DIR`。
- `imu_processing.hpp`：`sensor_msgs::Imu` → `IMUSample`。
- `options.*`/`utils.*`：yaml-cpp 保留；ROS 话题字段忽略；`ROOT_DIR`/文件日志可选。
- `glog` shim：`LOG/CHECK/DLOG/VLOG` 映射到 `std::cerr` + abort；`InitGoogleLogging` 空实现。
- GCC 7.5 PSTL：`laser_mapping.cc` 3 处 `par_unseq/unseq` → 串行或 `#pragma omp parallel for`（仅无共享写入的循环）；`ivox3d.h` 2 处同理；`points_to_add.emplace_back`/iVox 插入串行/加锁；`pointcloud_preprocess.cc` 不构建。
- CMake：把 `third_party/faster_lio` 的 include + `laser_mapping.cc`/`options.cc`/`utils.cc`
  加入 `rosiwit_slam` 库；yaml-cpp/OpenMP；glog shim；`-march=native` 关闭；
  测试 glob 自动收 `test_faster_lio_core.cpp`。
- `PATCHES.md` 逐条记录 diff 摘要。

- [ ] **Step 4: 构建并跑 core smoke**

```bash
cmake --build src/rosiwit_slam/build-gcc75 --target test_faster_lio_core -j4
./src/rosiwit_slam/build-gcc75/test_faster_lio_core
# 期望：PASS；无 ROS 符号；无 <execution>
```

- [ ] **Step 5: Commit**

```bash
git add src/rosiwit_slam/third_party/faster_lio src/rosiwit_slam/CMakeLists.txt src/rosiwit_slam/test/test_faster_lio_core.cpp
git commit -m "port: decouple faster-lio core from ROS + GCC 7.5 PSTL"
```

---

### Task 3: `FasterLioFrontend` 适配层 + 工厂/配置

**Files:**
- Create: `src/rosiwit_slam/include/algorithms/faster_lio/faster_lio_frontend.h`
- Create: `src/rosiwit_slam/src/algorithms/faster_lio/faster_lio_frontend.cpp`
- Modify: `src/rosiwit_slam/src/slam_core/slam_factory.cpp`
- Modify: `ros1_ws/src/rosiwit_slam_ros1/config/default.yaml`（Phase 2 配置样例；Phase 1 不切换默认值）
- Test: `src/rosiwit_slam/test/test_faster_lio_frontend.cpp`（新增）

**Interfaces:**
- `FasterLioFrontend : IFrontend`，实现 `init/onImu/onLidar/getOdometry/getClouds/getKeyFrame/getGlobalMap`；`SlamFactory::createFrontend("faster_lio_frontend")` 返回非空。
- `init`：读 `global.extrinsics`、`global.input.acc_scale/gyro_scale`、`mapping.frontend` 噪声键；`mapping.faster_lio` 只读上游特有调参；填 `faster_lio::Options`；`InitWithoutROS`。
- `onLidar`：`LidarFrame` 的 cloud/start/end/imu_gap 进 `inputCloud`；IMU 时间窗进 `inputImu`；同步 `processOnce` 或线程入口。
- `getClouds`/`getKeyFrame`：body = `scan_down_body_` 经 `r_il/t_il` 转 IMU body；world = `scan_down_world_`；keyframe 阈值 1.0 m / 0.17 rad。

- [ ] **Step 1: 写失败的前端测试**

`test_faster_lio_frontend.cpp`：

```cpp
TEST(FasterLioFrontend, Create) {
  EXPECT_NE(SlamFactory::createFrontend("faster_lio_frontend"), nullptr);
}
TEST(FasterLioFrontend, ExtrinsicBodyAndGlobalMap) {
  // 临时 YAML: global.extrinsics 非零 (yaw 90°, t=0.5,0,0)
  FasterLioFrontend f;
  ASSERT_TRUE(f.init(path));
  // 合成 IMU/点云多帧
  PoseStamped odom;
  EXPECT_TRUE(f.getOdometry(odom));
  EXPECT_TRUE(odom.trans.allFinite());
  CloudType::Ptr body, world;
  EXPECT_TRUE(f.getClouds(body, world));       // body = IMU body
  KeyFrame kf;
  EXPECT_TRUE(f.getKeyFrame(kf));              // kf.cloud = IMU body
  PointVec map;
  EXPECT_TRUE(f.getGlobalMap(map));
  EXPECT_FALSE(map.empty());
}
```

当前工厂无此名字 = 红。

- [ ] **Step 2: 运行并确认失败**

```bash
cmake --build src/rosiwit_slam/build-gcc75 --target test_faster_lio_frontend -j4
./src/rosiwit_slam/build-gcc75/test_faster_lio_frontend
# 期望：createFrontend 返回 nullptr / 测试失败
```

- [ ] **Step 3: 实现适配层 + 工厂 + CMake**

- `FasterLioFrontend` 按上面的 Interfaces；加锁/时间戳/`KeyFrame` 口径与 `fast_lio2` 对齐。
- `SlamFactory::createFrontend` 增加 `"faster_lio_frontend"`。
- `default.yaml` 只加注释样例，不切 `modules.frontend`。

- [ ] **Step 4: 运行前端测试**

```bash
cmake --build src/rosiwit_slam/build-gcc75 --target test_faster_lio_frontend -j4
./src/rosiwit_slam/build-gcc75/test_faster_lio_frontend
# 期望：PASS；数量/位姿/坐标系断言通过
```

- [ ] **Step 5: Commit**

```bash
git add src/rosiwit_slam/include/algorithms/faster_lio src/rosiwit_slam/src/algorithms/faster_lio src/rosiwit_slam/src/slam_core/slam_factory.cpp src/rosiwit_slam/test/test_faster_lio_frontend.cpp ros1_ws/src/rosiwit_slam_ros1/config/default.yaml
git commit -m "feat(slam): FASTER-LIO frontend (Phase 1 standalone + unit test)"
```

---

### Task 4: Phase 1 验收（ctest + 无回归）

**Files:**
- Test: `src/rosiwit_slam/build-gcc75`（构建目录，不提交）
- Modify: `docs/superpowers/specs/2026-12-11-faster-lio-frontend-design.md`（验收记录追加）

**Interfaces:**
- Consumes: Task 2/3 的 core + frontend + tests
- Produces: Phase 1 验收证据（命令/输出/commit）

- [ ] **Step 1: 全量 standalone 构建**

```bash
cmake -S src/rosiwit_slam -B src/rosiwit_slam/build-gcc75 -DCMAKE_BUILD_TYPE=Release
cmake --build src/rosiwit_slam/build-gcc75 -j4
```

- [ ] **Step 2: 全量 ctest**

```bash
ctest --test-dir src/rosiwit_slam/build-gcc75 --output-on-failure
# 期望：test_faster_lio_core / test_faster_lio_frontend 通过；
# 其余与改动前基线一致（先跑一遍未改代码的基线，记录既有失败/计时抖动，不当回归）
```

- [ ] **Step 3: 核心无 ROS 检查**

```bash
grep -R "#include <ros/\|#include <sensor_msgs/\|#include <nav_msgs/\|livox_ros_driver" -n src/rosiwit_slam/third_party/faster_lio src/rosiwit_slam/src/algorithms/faster_lio src/rosiwit_slam/include/algorithms/faster_lio
# 期望：无输出
```

- [ ] **Step 4: 记录验收并 commit**

```bash
git add docs/superpowers/specs/2026-12-11-faster-lio-frontend-design.md
git commit -m "test(slam): FASTER-LIO Phase 1 standalone verification"
```

---

### Task 5: Phase 2 进建图/定位链路（配置 + 离线 bag）

**Files:**
- Modify: `ros1_ws/src/rosiwit_slam_ros1/config/default.yaml`
- Modify: `src/rosiwit_slam/src/slam_core/slam_pipeline.cpp`（仅在需要 `m_direct_imu` 特判时）
- Modify: `docs/superpowers/specs/2026-12-11-faster-lio-frontend-design.md`（Phase 2 记录）
- Test: 离线 bag（现有 `remap_*` 或上游 avia/nclt），不提交大文件

**Interfaces:**
- Consumes: `FasterLioFrontend`、`SlamPipeline`/`SlamFactory`、`mapping.faster_lio`
- Produces: `modules.frontend: faster_lio_frontend` 可切换；odom/keyframe/global map 正常；与 `fast_lio2` 对照数据

- [ ] **Step 1: 配置样例**

离线 harness/临时 YAML 用 `modules.frontend: "faster_lio_frontend"` + `mapping.faster_lio`（ivox/filter/iteration 等上游调参）；`default.yaml` 只加注释，**不改出厂默认**，站点 config 后置；`global.extrinsics`/`global.input` 保持单一来源；`mapping.odom_mode` 先 `none`。

- [ ] **Step 2: 离线 bag 跑通**

用 ROS1 节点或核心离线 harness 跑一段 bag；确认 `getOdometry`/`getKeyFrame`/`getGlobalMap` 有输出、地图无二次旋转、无 IMU 双积分。

- [ ] **Step 3: 与 fast_lio2 对照**

同一段 bag 分别跑 `fast_lio2_frontend` 与 `faster_lio_frontend`；对比轨迹对齐残差、关键帧、地图、CPU/帧率；记录到设计文档。

- [ ] **Step 4: 确认 `m_direct_imu`/IMU 空洞策略**

若 FASTER-LIO 自带 IMU 缓冲与 `SlamBase` 的同步重复，按 `fast_livo2` 的 `m_direct_imu` 特判或调整；以不双积分为准。

- [ ] **Step 5: Commit**

```bash
git add ros1_ws/src/rosiwit_slam_ros1/config/default.yaml src/rosiwit_slam/src/slam_core/slam_pipeline.cpp docs/superpowers/specs/2026-12-11-faster-lio-frontend-design.md
git commit -m "feat(slam): FASTER-LIO Phase 2 pipeline switch + offline validation"
```

---

### Task 6: 重力对齐（Phase 2 验收修复）

**Files:**
- Modify: `src/rosiwit_slam/include/algorithms/faster_lio/faster_lio_frontend.h`
- Modify: `src/rosiwit_slam/src/algorithms/faster_lio/faster_lio_frontend.cpp`
- Modify: `src/rosiwit_slam/test/test_faster_lio_frontend.cpp`
- Modify: `ros1_ws/src/rosiwit_slam_ros1/config/default.yaml`（仅注释；不切默认）
- Modify: `docs/superpowers/specs/2026-12-11-faster-lio-frontend-design.md`（§15 复验记录）
- Test: 离线 bag 复跑（不提交 bag/构建产物）

**Interfaces:**
- Consumes: `FasterLioFrontend`、`mapping.frontend.gravity_align`（与 fast_lio2/point_lio 共用键）、`tools/offline_eval/`
- Produces: `gravity_align: true` 时 world = 重力对齐系（z 朝上）；`false` 时保持首帧 IMU 系

- [ ] **Step 1: 适配层重力对齐**
  在首帧（首个有 IMU 覆盖、真正送进核心的帧）用该帧 IMU 窗（`time <= end_time`）的均值
  acc 计算常量 `R_align = Quaterniond::FromTwoVectors((-mean_acc).normalized(), (0,0,-1))`，
  并冻结；`gravity_align: false` 时 `R_align = I`。不修改 `third_party/faster_lio` 数学。
  对 `getOdometry` 的 pose/vel、`getClouds` 的 world、`getKeyFrame().pose`、`getGlobalMap`
  统一左乘 `R_align`；body/`KeyFrame.cloud` 不变。首帧创建与 `m_process_mu` 串行。

- [ ] **Step 2: 单测**
  倾斜 IMU acc（如 30°）下断言 `odom.rot * (-mean_acc.normalized()) ≈ (0,0,-1)`、
  world/global-map 地面法向 ≈ +z、`KeyFrame.pose` 与对齐后 odom 一致；
  `gravity_align: false` 时首帧姿态 ≈ I 且地面仍倾斜。既有前端测试保持通过。

- [ ] **Step 3: 离线 bag 复验**
  用 Task 5 同一 bag/同一临时配置（加 `mapping.frontend.gravity_align: true`）在 WSL 复跑
  `faster_lio_frontend`，按 §15.5 的工具重算：地面法向与 z 夹角 < 2°，与 fast_lio2
  SE(3) 对齐后平移 mean < 5 cm、姿态 p95 < 3°，无新增丢帧。

- [ ] **Step 4: 记录并 commit**
  更新设计文档 §15（复验命令/输出/结论），`default.yaml` 仅注释；commit 代码+测试+文档。

---

### Task 7: AO3 现场接入（后续，单独排期）

**Files:**
- Modify: `ros1_ws/src/rosiwit_slam_ros1/config/default.yaml`（AO3 站点覆盖）
- Test: AO3 实车 bag/现场

**Interfaces:**
- Consumes: Phase 2 的 `faster_lio_frontend`
- Produces: AO3 `Vanjee 722` 预处理/外参/`planar`/`odom_mode` 的站点配置

- [ ] **Step 1: 722 点云/IMU 数据核对**：`curvature` 时间、`acc_scale`、安装角、`extrinsic_T/R`。
- [ ] **Step 2: `planar`/`odom_mode` 决策**：是否复用 `fast_lio2` 的 lock_zrp/ground_plane；不满足先 `none`。
- [ ] **Step 3: AO3 bag 回放 + 现场低速验证**。
- [ ] **Step 4: 记录验收/回滚方式（切回 `fast_lio2_frontend`）。**
