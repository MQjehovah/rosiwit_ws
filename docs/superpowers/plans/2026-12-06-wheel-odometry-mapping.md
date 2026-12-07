# 建图前端轮速融合重做 实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 把建图前端的轮速融合换成标准的"轮速速度量测"，让激光量测噪声按残差定标，并去掉 GenZ 点到点残差在走廊沿轴注入的假信息，消除长走廊里沿轴卡住的问题。

**Architecture:** 纯 Eigen 的 `WheelOdometry` 把里程计位姿序列变成"沿行进方向的速度标量 / 停车零速"观测；`IESKF` 新增标量速度量测更新并在激光更新后按后验方差因子缩放激光信息；`LidarProcessor` 每帧在激光更新之后、入图之前施加轮速量测；非平面点的点到点残差按 GenZ-LIO 定权（标量残差 + 含地图离散化方差的协方差，自适应切换不设开关，第二轮取代了"默认丢非平面点"）；地面估计重做（`GroundEstimator` + 沿地面平行移动的速度约束），出厂仍关；旧的位移/转角伪量测、协方差下限、轮速门控、旧地面"锚定平面 + 门控"全部删除。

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

### Task 11: GenZ 混合量测按 GenZ-LIO 定权，删除点到点开关（2026-12-07 第二轮，spec D6）

用户否决"关掉点到点"（"自动切换点到点、点到面配准是 GenZ 的特点"），要求先学论文，并要求直接去掉点到点开关。

- [x] 学习 GenZ-ICP（RA-L 2025, arXiv 2411.06766）与官方代码（Registration.cpp、VoxelHashMap.cpp），以及作者
  后续的 GenZ-LIO（T-FR 2026, arXiv 2603.16273, HybridMetricUpdate.cpp）：KF 里点到点是回退（不丢点）、残差取
  L2 范数标量、R_po = λ_po(R_norm + R_disc)，不再用 α 权重。
- [x] **写失败测试** `test_lidar_genz_p2p`（重写为 8 个用例）：非平面点每点 1 行、只在残差方向有信息；权重
  = geman(ρ²)/[λ_po(2σ² + 间距²)]（八面体、离面点、孤立点各一个数值用例）；重合点不出残差；邻居不足走点到点；
  配置里残留 `genz_point_to_point: false` 被忽略（`StalePointToPointKeyIsIgnored`，先红后绿）。
- [x] **实现**：`updateLossFunc` 非平面分支（分类时邻居不足 → 点到点；累积时标量残差 uᵀJ₃、协方差含邻居间距²）；
  `neighborSpacing()`；`Config::genz_p2p_cov_scale = 0.05`；删除 `genz_point_to_point`（Config、解析、ROS1/ROS2 yaml）。
- [x] 旧 `esti_plane`（A·n=−1 最小二乘 + 0.1 m 容差）把 0.1 m 的正八面体当成平面：测试场景改用 0.3 m。
- [x] trace 扩展（只在 `trace_frames` 下）：`Z=`（竖直方向点到面/点到点拆分）、`A=`（z/v.z/ba.z/俯仰更新前后）、
  `S=`（D2 因子）、`G=`（地面），每 10 帧一次的 `PC`/`PD` 逐点落盘。
- [x] 离线基准（每配置 3 次 ×2 批，无 trace）：fuse 239.6–239.7 m / 最低 0.98 / 0 卡住 / z 0.375–0.378（真实坡道）/
  终点 (−0.3,−0.4)~(−0.3,−0.5)，六次一致；none 五次 239.7–239.8 m / 0.93 / 0 卡住 / z 0.278，一次 236.2 m / 0.80
  （坡道段的非确定性，spec R10）。稀疏代理：开 209.6 m/7 段（两批一致），关（A/B）213.4 m/7 段
  （旧 3 行点到点 195 m/14 段），原始 FAST-LIO 选点发散。
- [x] 真实节点回放（全包，仓库 `default.yaml`）：v5run1 / v5run2（输入停顿各 1 次）237.6 / 237.7 m，最低 10 s 位移比 0.93 / 0.95，
  0 卡住，发布位姿 z 范围 0.367 / 0.369 m（真实坡道），首尾点云最近邻中位 0.52 / 0.55 m（精配准后 0.047 m），终点离起点
  0.42 / 0.47 m；无发散关键帧、无整帧回滚。v6run1/2、v7run1（同一二进制，输入停顿 13 / 11 / 7 次）与同机并行的第一轮最终
  二进制 o7run1（停顿 6 次）见 spec 6.3：停顿新旧二进制同一时刻出现，是回放环境；逐帧耗时中位 10–14 ms、最大 51 ms 不变；
  同一环境下最终二进制 0.95 / z 0.349 m，旧 0.79 / z 0.660 m。

### Task 12: z 的真相与鲁棒核形状（spec 6.1）

- [x] trace 分解：z 的变化来自 IMU 传播（v_z 持续 −1 cm/s），点到点行的竖直信息占比 0.8–2.7%、想要的 z 位移零均值。
- [x] 同一二进制 A/B 平面点权重形状：四次 k=0.5 跟上坡道且平地无假象；sqrt（旧移植）压平坡道（0.09）；
  k=2 / 不用核在平地漂出 +0.28 / +0.82 m 假平台。
- [x] 坡道取证：去回同一位置 z 重合 1–2 cm；分扇区地面拟合的法向在车头调转前后同向倾斜（0.6–0.85°，朝 +y
  下坡）；IMU 俯仰下坡/上坡相差 ~1–1.8°；离地高度全程 0.965–0.976 m。
- [x] 更正："z 范围 0.08 m 很稳"是把坡道压平，yaml 注释、spec、汇报里都已改正。

### Task 13: 地面量测重做（spec D7）

- [x] **写失败测试** `test_ground_estimator`（14 个）：平地/斜装+航向/车体/货物/坡道/稀疏/位姿平移不变/无地面/
  内点太少/窄楔形/距离窗/车体占多数/地面几乎看不见/只有车体；`test_lidar_ground`（3 个）：平地 v_z 被压到 0、
  坡道给出爬坡分量且修正沿法向、出厂关。
- [x] **实现**：`GroundEstimator`（分扇区取最低 + 最低层做初值 + 内点迭代 + 8 项有效性）；`applyGround` →
  `IESKF::updateFloorVelocity`（n·v = 0，含姿态雅可比）；删除旧地面代码（frontend 的 estimateGroundNormal 与
  锚定平面块、LidarProcessor 的 setGroundPlane/v.z 软约束、IESKF 的 updateTilt/updateGround/updateVerticalVelocity、
  4 个旧配置键）。
- [x] 被数据否定的设计（留作记录）："地面高度参考 + 沿坡度积分"的 z 量测：一圈积累 0.28 m，none 模式卡住
  （350–370 s 位移比 0.21）；"最低 20% 做初值"：地面点太少时车体被卷进初值。
- [x] A/B 后出厂仍关：fuse 坡道 0.375 → 0.64 m（σ=0.02~0.10 都是），none 0.278 → 0.41 m，稀疏 +2.1 → +2.18 m（σ=0.02~0.3
  剖面相同）。ROS1 `default.yaml` 与 5 份 ROS2 yaml：`ground_follow_z: false`，新键 `ground_vz_sigma/ground_min_range/
  ground_max_range/ground_min_height`。

### Task 14: 收尾（2026-12-07 第二轮）

- [x] 全量测试（强制全量重编）：888 个，0 失败（另有一次 888 个里 1 个墙钟预算断言 `test_overlay_map_maintainer` 26.2 ms vs 25 ms，
  单独重跑 43/43 通过，重跑全量未复现）。
- [x] 真实节点回放（Task 11）：最终二进制 5 次全包 + 第一轮最终二进制同机并行对照 1 次（spec 6.3）。
- [x] spec（D6/D7/6.1/6.2/6.3/R11–R14）、plan、RESULTS.md 更新。
- [x] 按任务拆分提交：`cbcbb708`（GenZ 混合量测，中间提交已单独编译验证）、`426ced81`（地面量测重做）；不推送、不部署
  （设备 14004361 被别的会话占用）。
