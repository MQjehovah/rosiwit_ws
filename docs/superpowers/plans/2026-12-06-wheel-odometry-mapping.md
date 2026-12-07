# 建图前端轮速融合重做 实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 把建图前端的轮速融合换成标准的"轮速速度量测"，让激光量测噪声按残差定标，并去掉 GenZ 点到点残差在走廊沿轴注入的假信息，消除长走廊里沿轴卡住的问题。

**Architecture:** 纯 Eigen 的 `WheelOdometry` 把里程计位姿序列变成"沿行进方向的速度标量 / 停车零速"观测；`IESKF` 新增标量速度量测更新并在激光更新后按后验方差因子缩放激光信息；`LidarProcessor` 每帧在激光更新之后、入图之前施加轮速量测，非平面点默认不进法方程；旧的位移/转角伪量测、协方差下限、轮速门控全部删除。

**Tech Stack:** C++17 / Eigen / yaml-cpp / gtest（catkin）；验证用 `tools/bench_mapping.cpp`（离线基准，记录前端位姿）与实时回放。

**Spec:** `docs/superpowers/specs/2026-12-06-wheel-odometry-mapping-design.md`

## Global Constraints

- 不加任何门控、协方差下限、硬钳位；不假设雷达 x 轴 = 车头或 IMU 系 = base 系；不用轮速航向。
- 定位链路（`OdomVelWindow`、`pose_fusion`）不动。
- `mapping.odom_mode: none`（手持建图仪）或没有 `/odom` 数据时不出轮速量测；`none` 路径保留激光噪声定标与 GenZ 混合量测。
- 每个任务：先写失败测试 → 最小实现 → 全绿 → 提交。构建/测试命令：`wsl -e bash .../deploy_14004361_1206/tools/wsl_t.sh <targets>`（同步 + catkin_make + 跑测试）。
- 测试在 `ros1_ws/src/rosiwit_slam_ros1/CMakeLists.txt` 的 `CATKIN_ENABLE_TESTING` 段逐个注册（替换 `test_wheel_velocity_fuse`）。

## Review Focus

1. 里程计 child 帧不是 base、TF 查不到 → ROS1 层已丢弃该条里程计；前端收不到样本，行为须等同"无轮速"。
2. 里程计数据流中断后恢复（> 1 s）→ 不得用中断前的位置差分出一个巨大速度（Task 1 的 gap 测试）。
3. 停车瞬间 / 起步瞬间（事件刚发生、窗口不足）→ 既不出错速也不误发零速（Task 1 的起步测试）。
4. `rows ≤ 6` 或残差极小的帧 → D2 不得除零、不得把信息放大（Task 3 的边界测试）。
5. 轮速量测与激光量测方向正交（横向速度）→ `updateSpeedAlong` 只改行进方向上的分量（Task 2）。
6. 轮速量测不得改变激光更新的先验，但必须影响后验（Task 8）。
7. GenZ 路径下非平面点（含邻居不足的点）始终走点到点，残差是沿残差方向的标量，协方差 = λ_po(2σ² + 邻居间距²)（Task 11）；`genz_point_to_point` 开关已删除，残留时忽略。
8. 里程计数据流中断期间不得出假零速（Task 1 的 `StreamGapWhileMovingGivesNoMeasurement`，独立审查发现）。
9. 地面估计不能再拟合到车体；地面量测出厂关，开/关的代价有数据（Task 13，spec D7）。
10. z 范围不是越小越好：bag 里有一条真实坡道（spec 6.1），评审时先看 6.1 再看 z 数字。

---

### Task 1: `WheelOdometry`（里程计位姿 → 速度标量观测）

**Files:**
- Create: `src/rosiwit_slam/src/algorithms/fast_lio2/map_builder/wheel_odometry.h`
- Test: `src/rosiwit_slam/test/test_wheel_odometry.cpp`

**Interfaces:**
- Produces:
  ```cpp
  namespace rosiwit_slam {
  class WheelOdometry {
  public:
      struct Config { double min_span = 0.1, max_span = 0.2, stop_span = 0.25, min_speed = 0.05, gap_reset = 1.0; };
      enum class Kind { None, Stopped, Speed };
      struct Observation { Kind kind = Kind::None; double speed = 0.0; V3D dir_imu = V3D::UnitX(); };
      void configure(const Config& c);
      void reset();
      void push(double t, const V3D& trans_odom, const M3D& rot_odom_imu);
      Observation at(double t) const;
  };
  }
  ```

- [x] **Step 1: 写失败测试** `test_wheel_odometry.cpp`（11 个用例：阶梯里程计、行进方向在 IMU 系、停车、起步延迟、行驶中停下、数据中断、倒车、低速、查询时刻、原地自转等）。
- [x] **Step 2: 跑测试确认失败**（编译失败：头文件不存在）。
- [x] **Step 3: 实现** `wheel_odometry.h`。
- [x] **Step 4: 跑测试确认通过**
- [x] **Step 5: 提交** `6550b656 feat(fast_lio2): WheelOdometry: 里程计位姿差分出沿行进方向的速度标量/停车零速观测`

### Task 2: `IESKF::updateSpeedAlong`（沿给定方向的速度标量量测）

**Files:**
- Modify: `src/rosiwit_slam/src/algorithms/fast_lio2/map_builder/ieskf.h`, `ieskf.cpp`
- Test: `src/rosiwit_slam/test/test_ieskf_wheel_speed.cpp`

**Interfaces:**
- Consumes: Task 1 的 `Observation`（调用方传 `dir_imu`、`speed`）。
- Produces: `void IESKF::updateSpeedAlong(const V3D& dir_imu, double speed, double sigma);`
  `h = (r_wi·dir_imu)ᵀv`，`H = [(r_wiᵀ(a_w×v))ᵀ | 0₉ | a_wᵀ | 0₆]`，Joseph 形式更新 P。

- [x] **Step 1–5**：4 个用例（含有限差分雅可比、P 对称半正定）全绿；提交 `7ef3cb82 feat(fast_lio2): IESKF::updateSpeedAlong: 沿给定方向的速度标量量测 (轮速速度观测进 EKF)`

### Task 3: 激光量测噪声按残差定标

**Files:**
- Modify: `ieskf.h`（`SharedState` 加 `chi2`、`rows`；`setScaleLidarNoiseByResiduals`），`ieskf.cpp`（`update()` 末尾），`lidar_processor.cpp`（`updateLossFunc` 两条路径累计 `chi2`/`rows`）
- Test: `src/rosiwit_slam/test/test_ieskf_noise_scaling.cpp`

- [x] **Step 1–5**：5 个用例（缩放、只放大不缩小、rows 不足不动、关闭时逐位同旧公式、LidarProcessor 报告 chi2/rows）全绿；
  提交 `25ef6078 feat(fast_lio2): 激光量测噪声按后验方差因子定标 (协方差自洽)`

### Task 4: 配置键

**Files:**
- Modify: `map_builder/commons.h`、`commons.cpp`
- Test: `src/rosiwit_slam/test/test_mapping_frontend_config.cpp`

- [x] `Config` 新增 `odom_mode`（`none|fuse|factor`，`gate` 报错按 `none`）、`wheel_*`、`scale_lidar_noise_by_residuals`、`genz_point_to_point`；删除旧的 `odom_*`/`zupt_*` 字段。
- [x] 9 个用例全绿（`test_mapping_frontend_config`：含"没写 odom_mode 静默按 none / 写错取值要报"，审查后补）。

### Task 5: 接入与清理

**Files:**
- Modify: `lidar_processor.h/.cpp`、`fast_lio2_frontend.cpp`、`fast_lio2_frontend.h`
- Delete: `map_builder/wheel_velocity_obs.h`、`test/test_wheel_velocity_fuse.cpp`
- Modify: `ros1_ws/src/rosiwit_slam_ros1/CMakeLists.txt`（测试目标替换）

- [x] `LidarProcessor::pushWheelOdom`（加锁写入 `WheelOdometry`）；`applyWheelOdometry(t)`：`Stopped` → `updateHorizontalVelocityZero`，`Speed` → `updateSpeedAlong`。
- [x] `FastLio2Frontend::onWheelOdom(p)` 只做转发。
- [x] 删除 `setOdomPrior/setOdomFuse/setOdomConsistency`、位移/转角融合、行进方向速度、一致性门控、`update_gate` 里的轮速项。
- [x] `trace_frames` 行追加 `w=<kind>,<speed>`、`P=`（更新后协方差对角元）。

### Task 6: 基准工具修正（2026-12-07 补）

- [x] `bench_mapping` 改记前端位姿 `out.odom_pose`（原来记叠了后端回环 anchor 的 `out.pose`，anchor 异步更新，同配置三次三个结果）。
- [x] 文件头写明可复现性：前端不是逐位确定的（ikd-tree 后台重建线程），平稳段指标差 ≤ 0.02，一个配置至少跑两次。

### Task 7: GenZ 非平面点不做点到点残差（2026-12-07 补，spec D6）

> 第二轮被 Task 11 取代：用户否决"关掉点到点"，`genz_point_to_point` 开关已删除。以下保留作记录。

**Files:**
- Modify: `lidar_processor.cpp`（`updateLossFunc` 的 GenZ 分支）、`commons.h/.cpp`
- Test: `src/rosiwit_slam/test/test_lidar_genz_p2p.cpp`

- [x] **写失败测试**：地图 = 稠密墙 + 正八面体散点簇，扫描沿 y 错开散点簇。默认配置下 `rows == 墙点数`、`H(4,4) == H(5,5) == 0`（沿 y 没有任何信息）；`genz_point_to_point=true` 时 `rows == 墙点数 + 3×散点数`、`H(4,4) > 0`。
- [x] **实现**：`genz_point_to_point=false`（默认）时非平面点与"平面但离得太远"的点都不选中（FAST-LIO 语义）；`=true` 保持 GenZ-ICP 原行为。
- [x] 3 个用例全绿（默认丢弃非平面点 / 离面太远的点也丢 / 打开后每点 3 行）；配置解析用例同步更新。
- [x] 逐帧日志加 `TI=`（激光信息矩阵平移块，换算成有效点数）/ `Ppre=`（更新前协方差）/ `PT=,I=,D=`（沿车头的点到面/点到点点数、信息量、各自想要的位移），只在 `trace_frames` 时算。

### Task 8: 轮速量测改到激光更新之后（2026-12-07 补，spec D1/根因四）

**Files:**
- Modify: `lidar_processor.cpp`（`process()` 里 `applyWheelOdometry` 的位置）、`lidar_processor.h` 注释
- Test: `src/rosiwit_slam/test/test_lidar_wheel_fusion.cpp`

- [x] **写失败测试**（旧顺序下确认失败：激光更新第一个线性化点的速度已是 0.998 而不是 0.2）：
  `WheelSpeedDoesNotChangeLidarPrior`、`WheelSpeedMovesPosteriorVelocityTowardWheel`。
- [x] **实现**：`applyWheelOdometry` 从 `m_kf->update()` 之前挪到之后、`incrCloudMap()` 之前。
- [x] 2 个用例全绿。

### Task 9: 出厂配置与文档

- [x] default.yaml：`mapping.odom_mode: fuse`；`mapping.frontend` 下写出 `wheel_*`、`scale_lidar_noise_by_residuals`、`genz_point_to_point: false` 及说明；
  修正被误替换的键名 `acc_bias_random_walk` / `gyro_bias_random_walk`（原为 `*_random_persistencyalk`，解析不到，一直用代码默认值）。
- [x] ROS2 `vanjee722.yaml` 同步 `genz_point_to_point` 与注释（无 ROS2 编译环境，不做编译验证）。
- [x] 现场配置护栏测试（`test_site_config`，28 个）仍过。
- [x] spec 补根因三/四、D6、第 6 节实测、第 7 节风险。

### Task 10: 端到端验证

- [x] 离线基准（每个配置 3 次）：fuse 239.1–239.2 m、最低 10 s 位移比 0.94、0 卡住段、z 0.08 m、终点 (−0.3,−0.8)；
  none 239.7–240.1 m、0.95、0 卡住段、z 0.10 m、终点 (−0.3,−0.4)~(−0.3,−0.5)。
- [x] 全量测试：`wsl -e bash /home/jmq/wsl_all_tests.sh`，836 个测试 0 失败。
- [x] 实时回放（真实节点，仓库 default.yaml，全包 3 次）：`TRACKING OVERLOADED=0`、无发散关键帧、无整帧回滚；
  轨迹 237.4 / 237.1 / 236.8 m，最低 10 s 位移比 0.98 / 0.96 / 0.94，0 卡住段；首尾两帧原始点云最近邻中位
  0.72 / 0.52 / 0.64 m（出厂默认 6.4 m），精配准后 0.045–0.053 m；去回两趟沿走廊横向偏差中位 0.29 m
  （里程计自身 2.25 m）；终点 (−0.3,−0.4) / (−0.3,0.0) / (−0.4,−1.0)。前两次在审查修复之前的二进制上，
  第三次（v3run1）在最终二进制上；审查修复前后的离线基准与轮速量测计数（停车/速度/无 = 1126/4156/17）相同。
  **高度**：对外发布位姿的 z 范围 0.15 m（v2run2）/ 0.083 m（v3run1）/ **0.30 m（v2run1，超过 0.2 m 的验收线）**。
  v2run1 里 z 从 418 s 起沿回程走廊线性上升 0.26 m（斜率 0.27°），之前平直、另两次同段平直、离线前端 z 范围
  0.08 m；418 s 正是后端接受回环 kf_92↔kf_239 的时刻（该次优化 `max_dr=0.30°`），anchor 以 0.3° 倾角作用在
  重力对齐的前端坐标系上，57 m 长的走廊因此出现 0.26 m 的 z 跨度。这是后端回环 anchor 的行为（本轮非目标），
  不是前端高度漂移；前端本身 0.08 m。遗留，见 spec 第 7 节 R9。
- [x] 独立代码审查（fresh reviewer），处理反馈：
  - **必须修**：里程计数据流中断时被判成停车、每帧发假零速（行驶中 CAN 掉线就会在走廊里复现停滞）。`WheelOdometry::at()` 判停车加"数据流还在"的前提（最近一条样本距今 ≤ `stop_span`），中断期间不出任何量测；新增用例 `StreamGapWhileMovingGivesNoMeasurement`（先确认失败再修）。
  - 应该修：配置里没写 `odom_mode` 时误报"不认识"（改为静默按 `none`，新增 2 个用例看 stderr）；trace 里 `Ppre` 的注释；"`wheel_speed_sigma` 0 = 关闭轮速融合"的说法（0 只关行驶速度量测）。
  - 建议：`H(4,4)==0` 的断言改成相对量；补"平面但离面太远 → 丢点"的用例；删掉没有读者的 `IESKF::setTrace/m_trace`、只写不读的 `m_last_cloud_end`；若干过时注释；plan 里任务编号与 `w=` 格式。
  - 未处理（如实记录）：ROS2 薄层里的 `gate` 残留与死键（无 ROS2 环境）；D2 在"最后一次 loss 调用返回 invalid"的罕见帧上 s2 取 1；出厂默认里既有的速度/单帧步长限幅（非本次引入）。
