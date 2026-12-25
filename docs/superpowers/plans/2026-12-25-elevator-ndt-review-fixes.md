# 电梯 NDT 审查问题 E01～E10 修复 — 实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 按 `docs/dev/slam-elevator-ndt-review.md` 第一、二节修掉现有 `ndt`/`amcl`/`amcl_primary` 模式的 E01～E10：出梯交接由核心确认、切图与换层数据隔离、帧输出与高频输出同源、2D 修正只注入可信分量且按观测时刻对齐、NDT 收敛与锚点质量重新定义。

**Architecture:** 交接/确认/门控/里程计插值等判定全部做成核心纯头文件（可在不依赖 ROS 的 `test_*` 里单测），`localization_pipeline.cpp` 只做接线；ROS1 接口层（`amcl_step.cpp` / `services.cpp` / `pose_publisher.cpp` / `subscribers.cpp`）只保留 glue，并从核心查询交接相位与计数。不新增 YAML 键，不改默认配置。

**Tech Stack:** C++17（核心需同时被 g++ 7.5 / ROS melodic 编译，不用 C++20）、Eigen、gtest、ROS1 melodic（仅接口层）。

**Spec:** `docs/dev/slam-elevator-ndt-review.md`（范围 = 第一、二节 E01～E10；第三、五节的轿厢相对定位新通路不在本计划内）。

## Global Constraints

- 中文沟通；代码注释沿用现有风格（中文、写清"为什么"）。
- 不新增 YAML 配置键。复用：`localization.elevator.handover_timeout`、`absolute.corridor_weak_confirm_frames/timeout_s/consistency_m`、`absolute.trusted_max_step/trusted_max_yaw_deg`、`elevator.min_explained`、`elevator.min_cluster_weight`。
- 不改 `ros1_ws/src/rosiwit_slam_ros1/config/default.yaml` 的任何默认值；不部署、不改现场。
- 每个任务先写测试并确认失败（红），再改实现（绿），再提交；只 `git add` 本任务文件。
- 核心测试在 WSL `Ubuntu-22.04` 构建运行；ROS1 包在 WSL `Ubuntu-18.04`（melodic）编译。
- 行为变更只针对文档点名的路径；非电梯、非 2D 辅助路径的既有测试必须保持通过。
- 不动 `debug_hmi/`。

构建/运行命令（下文简称）：

- **CORE-BUILD**：`wsl -d Ubuntu-22.04 -- cmake --build /mnt/e/rosiwit_ws/src/rosiwit_slam/build --target <目标...> -j2`
- **CORE-RUN**：`wsl -d Ubuntu-22.04 /mnt/e/rosiwit_ws/src/rosiwit_slam/build/<测试> --gtest_brief=1 > C:\Users\mqjeh\AppData\Local\Temp\opencode\<测试>.log 2>&1; Get-Content C:\Users\mqjeh\AppData\Local\Temp\opencode\<测试>.log | Select-Object -Last 12`
- **CORE-RECONF**（仅新增测试文件后）：`wsl -d Ubuntu-22.04 -- cmake -S /mnt/e/rosiwit_ws/src/rosiwit_slam -B /mnt/e/rosiwit_ws/src/rosiwit_slam/build`
- **ROS1-BUILD**：`wsl -d Ubuntu-18.04 -- bash -lc "cd /mnt/e/rosiwit_ws/ros1_ws && source /opt/ros/melodic/setup.bash && catkin_make -j3 2>&1 | grep -E 'error:|Error|warning: unused|Built target rosiwit_slam_ros1_lib|Built target test_map_switch_rules' | tail -30"`

## Review Focus

1. 应用层在交接中（ExitPending / ExitTimedOut）又发 `lift_type=1`：必须回到 Active、位姿不重置、2D 主输出不中断 —— 测试 `ElevatorPrimaryPipeline.ReopenDuringExitPendingReturnsToActive`（任务 6）。
2. 交接等待期间发生换图（舱内切层）：接管计数必须清零、相位保持、换图前采样的观测被丢弃 —— 测试 `ElevatorHandoverPipeline.MapSwitchResetsHandoverCounters`（任务 5）与 `AbsoluteApply.ObservationOlderThanMapLoadIsDropped`（任务 7）。
3. 2D 源冻结（观测不动）而估计在动：大修正确认必须因运动不一致而失败 —— 测试 `AbsBigCorrection.FrozenSourceFailsMotionGate`（任务 2）。
4. 里程计样本乱序 / 扫描时间戳来自未来：插值不得外推出错误里程计 —— 测试 `TimedOdomHistory.OutOfOrderSamplesAreDropped`、`TimedOdomHistory.FutureStampBeyondToleranceFails`（任务 3）。
5. 2D 主模式下 2D 从未就绪就收到关闭：不得进入交接等待或卡死 —— 测试 `ElevatorPrimaryPipeline.CloseBefore2dReadyGoesOff`（任务 6）。

---

### Task 1: 交接状态机与 ROS 门控的纯逻辑（E01 / E10）

**Files:**
- Modify: `src/rosiwit_slam/include/algorithms/localization/elevator_2d_gate.h`
- Create: `src/rosiwit_slam/include/algorithms/localization/elevator_handover.h`
- Test: `src/rosiwit_slam/test/test_elevator_gate.cpp`

**Interfaces:**
- Produces（`elevator_2d_gate.h`）：
  - `enum class ElevatorHandoverPhase : int { Off = 0, Active = 1, ExitPending = 2, ExitTimedOut = 3 };`
  - `bool Elevator2dGate::feedAllowed(bool core_pending, double now)`（替换原 `feedAllowed(bool healthy3d, double now)`）：Active → true；Handover → `core_pending` 为真继续提供，为假转 Off 返回 false。
  - `struct PlanarCov2 { double xx, xy, yy, yaw; };`
  - `PlanarCov2 inflateToTrackingGrade(const PlanarCov2& c, double strong_sigma, double strong_yaw_sigma);`（E09：平面最大 σ 与航向 σ 都抬到 `1.5×strong_*`，保持 2×2 形状；任一 strong ≤ 0 原样返回）
- Produces（`elevator_handover.h`）：
  - `struct ElevatorHandoverInput { bool threed_good = false; bool have_2d = false; double dxy = 1e9; double dyaw_deg = 1e9; };`
  - `struct ElevatorHandoverConfig { double handover_timeout = 3.0; int confirm_frames = 15; double max_dxy = 0.30; double max_dyaw_deg = 3.0; };`
  - `enum class ElevatorHandoverOutcome : int { kNone = 0, kTakenOver = 1, kTimedOut = 2 };`
  - `bool elevatorThreedConsistent(const ElevatorHandoverInput&, const ElevatorHandoverConfig&);`
  - `ElevatorHandoverOutcome elevatorHandoverStep(int& good, double since_exit, const ElevatorHandoverInput&, const ElevatorHandoverConfig&);`
  - `bool elevator2dExpired(double now, double last_2d_t, double timeout);`（`last_2d_t < 0` 或间隔 > timeout 为过期）
  - `struct ElevatorDiag { int phase; int handover_good; int handover_result; bool primary; std::uint32_t abs_recv, abs_gate, abs_applied, abs_stale_dropped; };`（全部默认 0/false）

- [ ] **Step 1: 改写/新增测试（`test_elevator_gate.cpp`）**

  改既有用例为新语义（"一次 3D 健康"与"固定超时"都不再关闭交接）：
  - `ZeroAndMinusOneBothClose`：`EXPECT_FALSE(g.feedAllowed(false, 20.0)); EXPECT_EQ(g.phase, Elevator2dPhase::Off);`
  - `HandoverWaitsFor3d` → 改名 `HandoverWaitsForCoreConfirmation`：`feedAllowed(true, 50.5/51.5/400.0)` 全为 true；`feedAllowed(false, 401.0)` 为 false 且 phase==Off。
  - 删除 `HandoverTimesOut`；`OnDuringHandoverReactivates`、`NextRideWorksAgain` 里的 `feedAllowed(true, …)` 改为 `feedAllowed(true, 51.0)`（保持交接）后再 `onAreaType(1, …)` / `feedAllowed(false, 51.0)`。

  新增：
  - `ElevatorHandover.SingleGoodFrameDoesNotTakeOver`：good 从 0 起，一帧 `threed_good=true,have_2d=false` → `kNone`，good==1。
  - `ElevatorHandover.FifteenConsistentFramesTakeOver`：14 帧 → `kNone`；第 15 帧 → `kTakenOver`。
  - `ElevatorHandover.Inconsistent2dResetsStreak`：好帧 ×3 后一帧 `dxy=0.5` → good==0、`kNone`。
  - `ElevatorHandover.TimeoutWithout3d`：`since_exit=2.9` → `kNone`；`3.0` → `kTimedOut`。
  - `ElevatorHandover.No2dUses3dOnly`：`threed_good=true,have_2d=false` 连续 15 帧 → `kTakenOver`。
  - `ElevatorHandover.Primary2dExpiry`：`elevator2dExpired(10.0, 7.5, 3.0)==false`、`(10.0, 6.9, 3.0)==true`、`(10.0, -1.0, 3.0)==true`。
  - `ElevatorGate.InflateToTrackingGradeKeepsShapeAndExceedsStrong`：输入 `xx=0.0025,xy=0,yy=0.0025,yaw=0.0016`（σ=0.05/0.04），strong 0.15/0.06 → 输出 `sqrt(xx)==0.225`、`sqrt(yaw)==0.09`、`xy==0`；输入已是 `xx=0.09`（σ=0.3）→ 只抬航向，xx 不变；`strong_sigma=0` → 原样返回。

- [ ] **Step 2: CORE-BUILD `test_elevator_gate`，CORE-RUN 确认新用例失败（编译错：`feedAllowed` 参数语义/新符号不存在）**
- [ ] **Step 3: 实现 `elevator_2d_gate.h` 与 `elevator_handover.h`**（`elevatorHandoverStep`：一致则 `good+1` 否则清零；`good >= confirm_frames` → `kTakenOver`；否则 `since_exit >= handover_timeout` → `kTimedOut`）
- [ ] **Step 4: CORE-BUILD + CORE-RUN `test_elevator_gate`，全绿**
- [ ] **Step 5: 提交** `git add src/rosiwit_slam/include/algorithms/localization/elevator_2d_gate.h src/rosiwit_slam/include/algorithms/localization/elevator_handover.h src/rosiwit_slam/test/test_elevator_gate.cpp && git commit -m "feat(elevator): 交接状态由核心确认的纯逻辑与门控语义"`

---

### Task 2: 不可信 2D 大创新的连续确认器（E05 / E09）

**Files:**
- Modify: `src/rosiwit_slam/include/algorithms/localization/localization_consensus.h`（`WeakAxisLongitudinalFilter` 之后）
- Test: `src/rosiwit_slam/test/test_localization_consensus.cpp`

**Interfaces:**
- Produces：
  - `struct AbsBigCorrectionInput { bool valid = false; bool strong = false; double x = 0, y = 0; double est_x = 0, est_y = 0; double t = -1.0; };`
  - `class AbsBigCorrectionTracker { public: void reset(); bool update(const AbsBigCorrectionInput& in, const WeakAxisLongitudinalConfig& c); int streak() const; };`
  - 语义：`!valid` 或 `!strong` → 清零返回 false；首样本 streak=1；重复/倒序时间戳不计数；间隔 > `confirm_timeout_s` 重新从 1 起算；残差变化 ≤ `consistency_m` 且 `|Δobs − Δest| <= motion_slack_m + motion_ratio*|Δest|` 才 +1，否则回到 1；`streak >= confirm_frames` 返回 true。

- [ ] **Step 1: 写测试**（`WeakAxisLongitudinalConfig` 默认：confirm_frames=2, timeout=2.5, consistency=0.5, motion_slack=0.35, motion_ratio=0.25）
  - `AbsBigCorrection.NeedsConsecutiveConsistentObservations`：t=0 首样本 false；t=0.1 同残差 → true，streak==2。
  - `AbsBigCorrection.NonStrongNeverConfirms`：`strong=false` 连续 5 次 → 均 false，streak==0。
  - `AbsBigCorrection.InconsistentResidualRestarts`：第 2 份残差比第 1 份大 0.8 m → false，streak==1。
  - `AbsBigCorrection.FrozenSourceFailsMotionGate`：观测不动 `(4,3)`，估计从 `(3,3)` 走到 `(3.9,3)`（Δest=0.9，Δobs=0）→ false。
  - `AbsBigCorrection.DuplicateTimestampDoesNotCount`：t=0.1 连发两次 → 第二次 false 且 streak 不变。
  - `AbsBigCorrection.GapRestarts`：t=0 与 t=3.0 → false，streak==1。
- [ ] **Step 2: CORE-BUILD/CORE-RUN `test_localization_consensus` 确认编译失败**
- [ ] **Step 3: 实现 tracker**
- [ ] **Step 4: 全绿（既有用例不回归）**
- [ ] **Step 5: 提交** `feat(localization): 不可信 2D 大修正确认器`

---

### Task 3: 带时间戳的里程计队列（E06 ROS 侧）

**Files:**
- Create: `src/rosiwit_slam/include/algorithms/localization/timed_odom_history.h`
- Test: `src/rosiwit_slam/test/test_timed_odom_history.cpp`（新文件，需 CORE-RECONF）

**Interfaces:**
- Produces：
  - `struct TimedPlanarOdom { double t = 0, x = 0, y = 0, yaw = 0; };`
  - `class TimedOdomHistory { public: void push(double t, double x, double y, double yaw); void clear(); bool empty() const; bool at(double t, double max_gap, double max_future, double& x, double& y, double& yaw) const; };`
  - 规则：非有限值忽略；`t` 不晚于队尾（乱序/重复）忽略；相邻样本平移跳变 > 10 m 或航向差 > π 视为里程计复位 → 清空后重起；`at`：空 → false；`t > back.t + max_future` → false；`t > back.t` → 取队尾；`t < front.t` → false；跨度过大（bracket 间隔 > max_gap）→ false；x/y 线性、yaw 最短弧插值。容量上限 200 条。

- [ ] **Step 1: 写测试**（`max_gap=0.5, max_future=0.05`）
  - `TimedOdomHistory.StationaryInterpolatesExactly`：(0,1,1,0)…(1.0,1,1,0) 查 0.55 → (1,1,0)。
  - `TimedOdomHistory.ConstantVelocityInterpolatesLinearly`：(1.0,0.40,0,0)、(1.1,0.44,0,0) 查 1.05 → x≈0.42。
  - `TimedOdomHistory.ReverseAndTurnUseShortestArc`：(0,0,0,3.0)、(0.1,0,0,-3.0) 查 0.05 → |yaw|≈3.14159−… 即 yaw≈π（或 −π），绝不是 0。
  - `TimedOdomHistory.DelayedScanStampUsesPastSamples`：样本到 1.30，查 1.10 → 用 1.0/1.2 的值而非队尾。
  - `TimedOdomHistory.OutOfOrderSamplesAreDropped`：push 1.0、0.9 → `at(1.0,…)` 只受 1.0 样本影响（0.9 的坐标被忽略）。
  - `TimedOdomHistory.FutureStampBeyondToleranceFails`：`at(1.36,…)` false；`at(1.32,…)` true 且等于队尾。
  - `TimedOdomHistory.GapGreaterThanMaxGapFails`：样本 0 与 1.0，查 0.5 → false。
  - `TimedOdomHistory.OdomJumpClearsHistory`：(0,0,0,0)、(0.1,15,0,0) 后 `at(0.05,…)` false，`at(0.1,…)` true。
- [ ] **Step 2: CORE-RECONF；CORE-BUILD/CORE-RUN 确认失败**
- [ ] **Step 3: 实现**
- [ ] **Step 4: 全绿**
- [ ] **Step 5: 提交** `feat(localization): 带时间戳的平面里程计队列`

---

### Task 4: NDT 收敛判据、重定位期上限与候选峰差（E08 / E09）

**Files:**
- Modify: `src/rosiwit_slam/src/algorithms/localization/amcl/amcl_localizer.h`（`AmclEstimate` 末尾加 `double peak_margin = 1.0; // 候选峰差: 1=无歧义, 0=旋转 90°/180° 的别名同样解释扫描 (NDT 填, AMCL 保持 1)`）
- Modify: `src/rosiwit_slam/include/algorithms/localization/ndt2d/ndt2d_localizer.h`、`src/rosiwit_slam/src/algorithms/localization/ndt2d/ndt2d_localizer.cpp`
- Test: `src/rosiwit_slam/test/test_ndt2d_localizer.cpp`

**Interfaces:**
- Produces：`Ndt2dConfig` 新增（有默认值、不接 YAML）：`int reloc_max_frames = 60;`、`double reloc_stable_max_gap_s = 0.5;`
  `bool update(const std::vector<PlanarPoint>& pts_base, double sensor_x, double sensor_y, double stamp = -1.0);`
  `AmclEstimate::peak_margin`（NDT 在 `update` 成功时填）。
- 行为：稳定判据改为"相对同期里程计预测的修正量" `dxy_corr < reloc_stable_trans && dyaw_corr < reloc_stable_yaw`，且 `final_score >= reloc_stable_min_score`、`final_ratio >= min_scored_ratio`（有效覆盖）；被拒绝的帧清零稳定计数；`stamp` 有效且与上次更新间隔 > `reloc_stable_max_gap_s` → 清零；成功更新累计 ≥ `reloc_max_frames` 仍不稳定也退出重定位态。`peak_margin = clamp((best − best_alt)/best, 0, 1)`，`best = explainedAt(x,y,yaw)`，`best_alt = max explainedAt(x,y,yaw±90°, yaw+180°)`。

- [ ] **Step 1: 写测试**（新增辅助：`makeRoom(12.0, 3.0)` 长房间；车沿 x 前进/倒车，每帧 0.035 m）
  - `Ndt2dLocalizer.RelocalizingExitsWhileDrivingForward`：播种后立即匀速前进，≤5 帧内 `relocalizing()==false`，位姿误差 < 6 cm。
  - `Ndt2dLocalizer.RelocalizingExitsWhileReversing`：同上倒车。
  - `Ndt2dLocalizer.RejectedFrameBreaksRelocStableCount`：静止，2 好帧（count=2）后喂 `makeArcScan`（被拒），再 1 好帧仍 `relocalizing()`，第 3 好帧后退出。
  - `Ndt2dLocalizer.LongGapClearsRelocStableCount`：2 好帧后一帧 `stamp` 间隔 0.8 s → 该帧后仍 relocating。
  - `Ndt2dLocalizer.RelocalizingEndsAtFrameCap`：`cfg.reloc_max_frames = 6`，每帧需 5 cm 修正（扫描比里程计预测超前 5 cm）→ 第 6 次成功更新后退出。
  - `Ndt2dLocalizer.SquareCabinYawIsAmbiguous`：`makeRoom(2.0, 2.0)` 无柱方舱、扫描在舱中心 → `peak_margin < 0.2`。
  - `Ndt2dLocalizer.PillarBreaksYawAmbiguity`：默认房间（带柱）→ `peak_margin >= 0.2`。
- [ ] **Step 2: CORE-BUILD/CORE-RUN 确认失败**
- [ ] **Step 3: 实现**
- [ ] **Step 4: 全绿（`ConvergesFromSeededOffset` 等既有用例不变）**
- [ ] **Step 5: 提交** `fix(ndt2d): 收敛按里程计预测修正量判定, 失败/长间隔清计数, 搜索期上限, 候选峰差`

---

### Task 5: 核心流水线接入交接状态机（E01，含诊断接口）

**Files:**
- Modify: `src/rosiwit_slam/include/slam_core/i_localization.h`、`src/rosiwit_slam/include/slam_core/i_slam_algorithm.h`、`src/rosiwit_slam/include/slam_core/slam_pipeline.h`、`src/rosiwit_slam/src/slam_core/slam_pipeline.cpp`
- Modify: `src/rosiwit_slam/include/algorithms/localization/localization_pipeline.h`、`src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp`
- Test: `src/rosiwit_slam/test/test_absolute_anchor.cpp`（文件末尾追加）

**Interfaces:**
- Consumes：Task 1 的 `ElevatorHandoverPhase` / `elevatorHandoverStep` / `ElevatorDiag`。
- Produces（接口层，默认实现返回 0 / `{}`）：
  - `ILocalization::virtual int elevatorPhase() const;`、`virtual ElevatorDiag elevatorDiag() const;`
  - `ISlamAlgorithm` 同名虚函数；`SlamPipeline` override 转发到 `m_localization`。
- Produces（流水线成员/方法）：
  - `std::atomic<int> m_elevator_phase{0}; std::atomic<bool> m_elevator_exit_requested{false}; std::atomic<int> m_handover_result{0};`
  - `double m_elevator_exit_t = -1.0;`、`bool m_elevator_primary_cfg = false;`、`ElevatorHandoverConfig m_elevator_handover_cfg;`（`handover_timeout` 读 `localization.elevator.handover_timeout`，其余默认）
  - `std::atomic<std::uint32_t> m_abs_recv_n{0}, m_abs_gate_n{0}, m_abs_apply_n{0}, m_abs_stale_n{0};`
  - `void updateElevatorPhaseOnFrame(double frame_time);`（处理"请求退出 → ExitPending"、锁的捕获/释放）
  - `void evaluateHandoverNonPrimary(const MatchResult& res, bool accepted, const PoseStamped& two_d, bool have_2d, double frame_time);`
  - `void exitElevatorPrimary(const char* reason, double frame_time);`
  - `int elevatorPhase() const override; ElevatorDiag elevatorDiag() const override;`
- 行为：`setElevatorActive(true)` → Active、清接管计数；`setElevatorActive(false)` 且当前 Active → 置 `m_elevator_exit_requested`（不立即退出）。非主模式在 ExitPending 每帧调 `evaluateHandoverNonPrimary`：`threed_good = res.converged && accepted && res.fitness >= relocation_fitness`；`kTakenOver`/`kTimedOut` → Off 并释放电梯锁，`m_handover_result` 记 1/2。电梯锁在 Active/ExitPending 期间保持（原来下一帧就释放）。`resetMapTrackingState()` 清 `m_handover_good`、`m_abs_map_t0`（Task 7 用）、tracker，相位保持。debug JSON 与 `[StatusProbe]` 增加 `elevator_phase / handover / abs_recv / abs_gate / abs_applied / abs_stale`。

- [ ] **Step 1: 写测试**（夹具沿用文件内 helper；3D"弱"= 垃圾扫描，3D"好"= 以真实位姿从 `makeScene()` 裁出的车体系扫描，配置 `local_map: radius_submap` + `matcher: gicp`）
  - `ElevatorHandoverPipeline.ExitKeepsUntrusted2dUntil3dTakesOver`：init (3.3,2.8)；`setElevatorActive(true)`；20 帧垃圾扫描 + 不可信强观测 (3.0,3.0)（时间=帧起始）→ LOCALIZED、位姿≈(3,3)；`setElevatorActive(false)` 后 10 帧垃圾扫描 + 观测 (3.1,3.0) → `elevatorPhase()==2`、状态 LOCALIZED、位姿 x≈3.1（2D 仍被完整采纳）。
  - `ElevatorHandoverPipeline.SingleGood3dFrameDoesNotFinishHandover`：上一用例退出后第 1 帧换成一帧真实扫描（观测与之一致）→ phase 仍 2、`handover_good==1`。
  - `ElevatorHandoverPipeline.FifteenGoodFramesTakeOver`：随后连续 15 帧真实扫描 → phase==0、`handover_result==1`、LOCALIZED。
  - `ElevatorHandoverPipeline.HandoverTimesOutWithExplicitState`：退出后 3D 一直弱、2D 持续好，跑 35 帧（3.5 s > 3.0）→ phase==0、`handover_result==2`。
  - `ElevatorHandoverPipeline.MapSwitchResetsHandoverCounters`：退出后喂 2 帧真实扫描（`handover_good==2`）→ `lp.setMap(同一 pcd)` + `setInitPose` → `handover_good==0`、phase 仍 2。
- [ ] **Step 2: CORE-BUILD `test_absolute_anchor`，CORE-RUN 确认新用例失败**
- [ ] **Step 3: 实现**（`onLidar` 开头的电梯块改为调用 `updateElevatorPhaseOnFrame`；绝对观测块里的 `elevator_mode = phase != Off || m_elevator_lock`）
- [ ] **Step 4: 全绿**
- [ ] **Step 5: 提交** `fix(elevator): 出梯交接由核心确认接管, 超时显式降级 (E01)`

---

### Task 6: 2D 主模式的启动与退出等待环（E10）

**Files:**
- Modify: `src/rosiwit_slam/include/algorithms/localization/localization_pipeline.h`、`src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp`
- Test: `src/rosiwit_slam/test/test_absolute_anchor.cpp`

**Interfaces:**
- Consumes：Task 5 的相位/`exitElevatorPrimary`；Task 1 的 `elevator2dExpired`。
- Produces：`double m_elevator_2d_last_t = -1.0;`（最近一次新鲜 2D 的帧时间）；删除 `m_elevator_wait3d`。
- 行为：
  - 启动：`m_elevator_primary_cfg`（`amcl_primary` 且 `absolute.enabled`）时不再在 `setElevatorActive(true)` 切主输出；`onLidar` 里首个新鲜 2D 位姿到达才置 `m_elevator_2d_primary=true`（"2D 就绪再切主输出"），其间核心照常输出 3D。
  - 退出：ExitPending 走原有 15 帧一致判据；超时 → ExitTimedOut：仍输出 2D、状态保持 INIT、日志一次；2D 过期（距上次新鲜 2D > `handover_timeout`）→ `exitElevatorPrimary("2d-expired")`（phase=Off、primary=false、`adoptPoseRelock(m_pose, …)`、状态 INIT），之后走常规 3D 捕获/重定位。Active 期间 2D 过期同样退出。
  - 2D 未就绪时收到关闭：Active → Off，不进入 ExitPending。

- [ ] **Step 1: 写测试**（配置追加 `  elevator:\n    mode: amcl_primary\n`；需 `lp.setMountExtrinsic(M3D::Identity(), M3D::Identity(), V3D::Zero(), V3D::Zero())`）
  - `ElevatorPrimaryPipeline.WaitsFor2dReadyBeforeSwitchingPrimary`：`setElevatorActive(true)` 后 10 帧无 2D → `elevatorDiag().primary==false`、phase==1；下一帧给 2D 观测 (3.0,3.0) → primary==true、状态 LOCALIZED、位姿≈(3,3)。
  - `ElevatorPrimaryPipeline.HandoverTimeoutKeeps2dOutputThen3dTakesOver`：退出后 2D 持续 40 帧（4 s）3D 弱 → 第 30 帧后 phase==3、状态 INIT、位姿仍跟 2D（观测挪到 (3.1,3.0)）；随后 15 帧真实扫描 → phase==0、`handover_result==1`、LOCALIZED。
  - `ElevatorPrimaryPipeline.SecondFloor2dDropoutExitsTo3dRecapture`：退出后 2D 只再给 10 帧然后断流 → 约 40 帧后 phase==0、primary==false、状态 INIT；接着 5 帧真实扫描 → LOCALIZED（独立 3D 重新捕获）。
  - `ElevatorPrimaryPipeline.ReopenDuringExitPendingReturnsToActive`：退出后 2 帧 `setElevatorActive(true)` → phase==1、位姿未跳变（与上一帧差 < 1 cm）。
  - `ElevatorPrimaryPipeline.CloseBefore2dReadyGoesOff`：打开后未给 2D 即关闭 → phase==0。
- [ ] **Step 2: 确认失败（现状：立即切主输出 → 卡 INIT；2D 断流后永远 INIT）**
- [ ] **Step 3: 实现**（重写 `onLidar` 的 `m_elevator_2d_primary` 块；`m_elevator_2d_primary` 的其余用法不变）
- [ ] **Step 4: 全绿**
- [ ] **Step 5: 提交** `fix(elevator): 2D 主模式 2D 就绪才切主输出, 断流后退出走 3D 重新捕获 (E10)`

---

### Task 7: 绝对观测应用重构（E03 消费校验 / E04 / E05 / E06 / E09）

**Files:**
- Modify: `src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp`（`onAbsolute`、绝对观测块 ~5434–5770、健康判定 ~7103）、`localization_pipeline.h`
- Test: `src/rosiwit_slam/test/test_absolute_anchor.cpp`

**Interfaces:**
- Consumes：Task 2 `AbsBigCorrectionTracker`；Task 1 `elevatorDiag` 计数。
- Produces：`bool m_abs_tracking = false;`（本帧有电梯窗口内的 2D 观测实际作用到位姿/估计器，但不强）；`AbsBigCorrectionTracker m_abs_big_tracker;`；`double m_abs_map_t0 = -1.0;`（换图后第一帧的帧时间；`-1` 未设）。
- 行为（绝对观测块）：
  1. `onAbsolute`：`++m_abs_recv_n`；`m_abs_map_t0 >= 0 && pose.time < m_abs_map_t0` → `++m_abs_stale_n` 并丢弃（E03 消费校验）。
  2. 残差相对**观测时刻**的估计（`m_fusion->predict(m_abs_time)`，direct 融合保持用 `out_pose`）；`e2`、`dyaw` 均相对它；交给 ESKF 的合成观测 = `est_at_abs + d2_use`，时间仍为 `m_abs_time`（ESKF 自己向前传播）；直接路径把 `d2_use` 当 map 系常值偏移加到当前位姿（E06）。
  3. 大修正（`|d2_use| > reset_trans`）只注入通过方向门的分量：`np.trans.head<2>() = out_pose.trans.head<2>() + d2_use`，航向仅当 `yaw_sigma <= yaw_sigma_max` 才改（E05）。可信源走原 `adoptPoseRelock(np, "absolute")`；不可信源先过 `m_abs_big_tracker`（`strong = abs_strong`），未确认 → 本帧不作用，确认后 `adoptPoseRelock(np, "absolute-2d-confirmed")` 并保持输出限速（重置 `m_out_lim_bypass=false`）。
  4. 3D 被拒且融合为 ESKF：`m_fusion->onAbsolute(abs_use, cov)` → `out_pose = m_fusion->predict(out_pose.time)` → `m_prior->onAnchor(out_pose)`，不再直接改 `out_pose`（E04）。
  5. 实际作用时 `++m_abs_apply_n`；电梯窗口内（phase!=Off）作用的不可信观测置 `m_abs_tracking=true`；LOCALIZED 态丢失计数改为 `!m_abs_strong && !m_abs_tracking && (...)`；捕获（INIT→LOCALIZED）仍只认 `m_abs_strong`（E09）。
  6. `resetMapTrackingState()` / `setElevatorActive(true)` → `m_abs_big_tracker.reset()`。

- [ ] **Step 1: 写测试**（默认 `local_map: global` = 3D 恒被拒；E06 用例用 `radius_submap` + `gicp` + `pose_fusion: eskf`）
  - `AbsoluteApply.Rejected3dFeedsSameEstimatorAsHighRate`（E04）：`pose_fusion: eskf`；init (3.0,3.0)；20 帧垃圾扫描 + 可信观测 (3.2,3.0)；第 5 帧起每帧 `getPose(e)` 与 `predictAt(frame_end, pred)` 的 x/y 差 < 0.01，且 e.x → 3.2±0.03。
  - `AbsoluteApply.BigUntrustedCorrectionKeepsUntrustedAxes`（E05 反例）：`setElevatorActive(true)`；不可信观测 (4.2,5.0)，σx=0.05、σy=0.8、航向 σ=0.3 → 该帧后 y 仍 3.0±0.01、yaw 0±0.5°。
  - `AbsoluteApply.BigUntrustedCorrectionNeedsConfirmation`：不可信强观测 (4.2,3.0)：第 1 帧位姿不变（|Δ|<0.02）；第 2 帧 3.0 < x < 4.2 且单帧 |Δx| ≤ 0.21（输出限速 2 m/s×0.1 s）；再 15 帧 x≈4.2±0.05。
  - `AbsoluteApply.ResidualUsesEstimateAtObservationTime`（E06）：柱子房间，机器人 1.0 m/s 沿 +x 走 40 帧，可信观测打在**帧起始**时刻的真值上；比较"有观测"与"无观测"两次运行末帧的滞后 `|true_x − pose.x|`：`lag_with_abs <= 0.5 * lag_without_abs`。
  - `AbsoluteApply.TrackingGrade2dExemptsLostButNotAcquisition`（E09）：电梯 Active；先用不可信强观测 5 帧到 LOCALIZED；改 σ=0.25 的跟踪级观测 (3.1,3.0) 再 40 帧 → 仍 LOCALIZED 且 x→3.1；另起一条流水线只喂跟踪级观测 45 帧 → 状态不是 LOCALIZED。
  - `AbsoluteApply.ObservationOlderThanMapLoadIsDropped`（E03）：LOCALIZED 后 `setMap(同图)` + `setInitPose(3.0,3.0)`；喂一帧（t=10.0）前注入时间 9.95、位置 (5.0,3.0) 的强观测 → `elevatorDiag().abs_stale_dropped==1`，位姿仍在 (3.0,3.0)±0.05。
- [ ] **Step 2: 确认失败（逐条核对失败原因与 E 编号对应）**
- [ ] **Step 3: 实现**
- [ ] **Step 4: 全绿；并 CORE-BUILD/CORE-RUN `test_slam_pipeline test_corridor_longitudinal_belief test_base_reanchor_arbiter` 确认无回归**
- [ ] **Step 5: 提交** `fix(localization): 绝对观测按观测时刻对齐, 只注入可信分量, 不可信大修正需确认, 3D 拒绝帧同估计器 (E03-E06, E09)`

---

### Task 8: 3D 目标为空不截断 2D、高频输出执行电梯锁（E07 / E04）

**Files:**
- Modify: `src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp`（~4913 逸出保护、`predictAt`）
- Test: `src/rosiwit_slam/test/test_absolute_anchor.cpp`

**Interfaces:** 无新接口。行为：同步建目标为空时不再 `return`：跳过 3D 匹配（`reject_reason="empty_target"`，`accepted=false`，`out_pose=guess`），继续执行 2D/绝对观测、健康判定与状态机；删除该处的旧位姿回退与融合器复位。`predictAt` 两个分支取到位姿后，若 `m_elevator_lock` 为真则 `planarizePose(out)`。

- [ ] **Step 1: 写测试**（`makeCorridor()` 地图 + `local_map:\n    radius: 3.0` + `radius_submap` + `gicp`，机器人 (5.0, 20.0) 距墙 17 m → 目标为空）
  - `EmptyTargetTest.Empty3dTargetStillConsumes2dAbsolute`：5 帧垃圾扫描 + 可信观测 (5.0,20.0) → LOCALIZED、位姿≈(5,20)；观测挪到 (5.2,20.0) 再 5 帧 → x≈5.2。
  - `EmptyTargetTest.Empty3dTargetWithoutEvidenceDegradesToLost`：无观测 35 帧 → LOST。
  - `EmptyTargetTest.HighRatePoseStaysFiniteUnderElevatorLock`（改用 `makeScene()` + `local_map:\n    radius: 20.0`，真实扫描 5 帧到 LOCALIZED）：`setElevatorActive(true)`、再喂一帧 → `predictAt(frame_end+0.05, out)` 为真、z 与 `getPose` 的 z 相等、yaw 相等（锁只动 z/roll/pitch）。
- [ ] **Step 2: 确认失败（现状：空目标提前返回 → 永远 INIT）**
- [ ] **Step 3: 实现**
- [ ] **Step 4: 全绿**
- [ ] **Step 5: 提交** `fix(localization): 3D 局部目标为空按"本帧无 3D 证据"继续 2D 与健康判定 (E07)`

---

### Task 9: ROS1 接口 — 2D 定位步骤（E01 / E03 / E06 / E09 / E10）

**Files:**
- Modify: `ros1_ws/src/rosiwit_slam_ros1/src/interface/ros1_slam_interface.h`、`amcl_step.cpp`、`subscribers.cpp`
- Modify: `ros1_ws/src/rosiwit_slam_ros1/src/engine/slam_algorithm.h`（`int elevatorPhase() const; ElevatorDiag elevatorDiag() const;` 持 `core_mu_` 转发）

**Interfaces:**
- Consumes：Task 1 `feedAllowed(core_pending)` / `inflateToTrackingGrade` / `ElevatorDiag`；Task 3 `TimedOdomHistory`；Task 5 `engine_.elevatorPhase()/elevatorDiag()`；Task 4 `update(..., stamp)` / `peak_margin`。
- Produces（接口类新成员）：
  - `std::atomic<std::uint64_t> switch_gen_{0};`（每次 `beginMapSwitch` +1，加载代号）
  - `std::uint64_t static_grid_gen_ = 0;`（受 `static_map_mu_` 保护；`setStaticMap` 记 `switch_gen_.load()`，`clearStaticMap` 清零）
  - `GridMsgPtr staticMapSnapshot(std::uint64_t& gen) const;`（一次加锁同时取指针与代号）
  - `TimedOdomHistory amcl_odom_hist_;`（替换 `amcl_odom_x_/y_/yaw_`；`amcl_odom_valid_` 保留表示"收到过里程计"）
  - `std::uint64_t amcl_grid_gen_ = 0, amcl_map_gen_ = 0;`、`std::atomic<std::uint64_t> amcl_feed_sent_{0};`

- [ ] **Step 1: `amcl_step.cpp`**
  1. 门控：`core_pending = engine_.elevatorPhase() != static_cast<int>(ElevatorHandoverPhase::Off); feed_ok = amcl_gate_.feedAllowed(core_pending, wall);`
  2. E10 播种：先判 `seed_timeout = wall − amcl_seed_wall_ >= 5.0`，未超时才要求"开门后发布过位姿 / 沉降 0.5 s / loc_ready"；超时直接用 `currentPoseSnapshot()` 播种。
  3. E03 栅格：`staticMapSnapshot(grid_gen)`；`source_changed = (snap != amcl_grid_msg_) || (grid_gen != amcl_grid_gen_)`；`snap` 为空 → `ndt_/amcl_.setMap(PlanarGrid())`、`amcl_seeded_=false; amcl_roi_valid_=false; amcl_grid_msg_.reset()`，每个加载代号只打一次 `[ndt] 目标层栅格缺失: 该层 2D 定位不可用`。
  4. E03 初值：`roiCenter` 与播种两处使用 `switch_seed_*` 前校验 `switch_seed_gen_ == switch_gen_.load()`；`onInitialPoseMsg` 的回滚保护要求 `amcl_map_gen_ == switch_gen_.load()`。
  5. E03 任务：函数入口记 `job_gen = switch_gen_.load()`，投递前 `switch_gen_ != job_gen || map_switch_busy_` → 丢弃并返回。
  6. E06 里程计：`amcl_odom_hist_.at(amcl_scan_stamp_.toSec(), 0.5, 0.05, x, y, yaw)` 成功才 `setOdometry`，否则本帧不更新；`ndt_.update(pts, sx, sy, amcl_scan_stamp_.toSec())`。
  7. E09 质量分级：`anchor_grade = explained >= amcl_min_explained_ && (use_ndt ? (peak_margin >= amcl_min_cluster_weight_ && !ndt_.relocalizing()) : cluster_weight >= amcl_min_cluster_weight_)`；非锚点级用 `inflateToTrackingGrade` 放大消息协方差后再投递；电梯窗口内不再因 explained/cluster_weight 低而整帧丢弃（窗口外保持原硬门）。
  8. 计数：投递成功 `++amcl_feed_sent_`；1 Hz 日志行追加 `phase=<core phase> sent= recv= gate= applied= stale=`（后四项来自 `engine_.elevatorDiag()`）。
- [ ] **Step 2: `subscribers.cpp`**：`chassisOdomCB` 改为 `amcl_odom_hist_.push(stamp, x, y, yaw)`（有限才 push）。
- [ ] **Step 3: ROS1-BUILD 通过（含因核心接口变更受影响的全部文件）**
- [ ] **Step 4: 人工走查清单（逐条对照文档 E01/E03/E06/E09/E10 在代码旁注中确认）**
- [ ] **Step 5: 提交** `fix(ros1): 2D 定位步骤跟随核心交接相位, 栅格/初值/任务带加载代号, 里程计插值到扫描时刻, 观测质量分级`

---

### Task 10: ROS1 接口 — 切图隔离与装载期间状态连续（E02 / E03）

**Files:**
- Create: `ros1_ws/src/rosiwit_slam_ros1/src/interface/map_switch_rules.h`（仅依赖标准库的 inline 规则）
- Create: `ros1_ws/src/rosiwit_slam_ros1/test/test_map_switch_rules.cpp`
- Modify: `ros1_ws/src/rosiwit_slam_ros1/CMakeLists.txt`（仿 `test_debug_state` 追加 `catkin_add_gtest(test_map_switch_rules test/test_map_switch_rules.cpp)` + 链接 `rosiwit_slam_ros1_lib`）
- Modify: `ros1_ws/src/rosiwit_slam_ros1/src/interface/services.cpp`、`pose_publisher.cpp`、`ros1_slam_interface.h`

**Interfaces:**
- Produces（`rosiwit_slam_ros1::map_switch`）：
  - `bool appInitPoseUsable(double x, double y, double q_norm);`
  - `bool lastPoseFallbackAllowed(bool same_map, double last_pose_age_s, double max_age_s = 120.0);`
  - `bool switchSeedUsable(bool app_pose_usable);`（仅应用层初值可用时写入播种缓存）
- Produces（接口）：`effectiveInitPose(const PoseWithCovarianceStamped&, bool allow_last_pose_fallback = true)`；`void publishMapSwitchPending();`；`ros::Time map_switch_info_pub_;`；`std::uint64_t switch_seed_gen_ = 0;`

- [ ] **Step 1: 写测试** `test_map_switch_rules.cpp`：
  - `MapSwitchRules.AppPoseZeroQuaternionIsUnusable`：`appInitPoseUsable(1,2,0.0)==false`、`(1,2,1.0)==true`、`(NaN,2,1.0)==false`。
  - `MapSwitchRules.LastPoseFallbackOnlyForSameMap`：`lastPoseFallbackAllowed(false, 5.0)==false`、`(true, 5.0)==true`、`(true, 130.0)==false`。
  - `MapSwitchRules.SwitchSeedOnlyFromUsableAppPose`：`switchSeedUsable(false)==false`、`(true)==true`。
- [ ] **Step 2: `services.cpp`**
  1. `beginMapSwitch`：`++switch_gen_`；先 `clearStaticMap()` 再按 PGM 结果 `setStaticMap`；PGM 失败时 `ROS_ERROR` "目标层栅格缺失"。
  2. `effectiveInitPose(…, allow_last_pose_fallback)`：兜底分支加 `map_switch::lastPoseFallbackAllowed(allow_last_pose_fallback, age)`；跨层调用 `runMapLoadInline` 传 `false`，同图快路径传 `true`；跨层初值无效时 `ROS_ERROR` 说明"不使用上一张图位姿兜底，核心从地图默认位姿起算等待重定位"。
  3. 播种缓存：仅 `switchSeedUsable(appInitPoseUsable(...))` 时写 `switch_seed_*` 并记 `switch_seed_gen_ = switch_gen_.load()`；初值无效时清 `switch_seed_valid_`。
- [ ] **Step 3: `pose_publisher.cpp`**：`map_switch_busy_` 早返回处改调 `publishMapSwitchPending()`：`broadcastMapOdom()` + 以 ≥0.2 s 间隔发 `buildSlamInfo(/*slam_state=*/1, /*location_status=*/1, mapName(), 0,0,0, area, 0.0f)`（状态=INIT、位姿=0，明确"楼层坐标无效"），不再静默。
- [ ] **Step 4: ROS1-BUILD 通过；运行 `devel/lib/rosiwit_slam_ros1/test_map_switch_rules --gtest_brief=1` 全绿**
- [ ] **Step 5: 提交** `fix(ros1): 切图期间状态消息不断流, 跨层不复用旧图栅格/位姿/种子 (E02, E03)`

---

### Task 11: 回归、文档状态与收尾

**Files:**
- Modify: `docs/dev/slam-elevator-ndt-review.md`（增加"处理状态（2026-12-25）"表：E01～E10 逐项"已修复/验证范围"；注明未做：E02 的后台预装目标地图与独立相对定位属于第三、五节，本次只保证状态消息连续与楼层坐标无效的显式标记；未做录包/实车验证）

- [ ] **Step 1: 核心全量相关回归**：CORE-BUILD 并 CORE-RUN `test_elevator_gate test_localization_consensus test_timed_odom_history test_ndt2d_localizer test_amcl_localizer test_absolute_anchor test_slam_pipeline test_corridor_relock test_corridor_monitor test_corridor_longitudinal_belief test_ekf_directional_fusion test_base_reanchor_arbiter test_gicp_localization`，全部通过。
- [ ] **Step 2: ROS1-BUILD 最终通过**（`rosiwit_slam_ros1_lib` 与全部 `rosiwit_slam_ros1` gtest 目标）。
- [ ] **Step 3: 更新审查文档状态表**
- [ ] **Step 4: 提交** `docs(elevator): 更新电梯 NDT 审查处理状态`
- [ ] **Step 5: 向用户汇报：改了什么、测了什么、没做什么（录包/实车、第三/五节）**
