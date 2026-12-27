# 定位工作图大变化区：P4 计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans（本会话内实施）。Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 机器人驶入堆货或布局变化区时，底图分数低于 0.60 也能在独立验证通过、误差在预算内的情况下继续局部跟踪并报表降级；矛盾、失锁、超预算时隔离且不写长期工作图；新增一条默认关的写图门，只授权独立验证通过的帧。

**Architecture:** 独立稳定结构验证是 `local_map/` 下只依赖 PCL / Eigen / 配准度量的纯模块；桥接是 `localization/` 下只依赖标准库 / Eigen 的阶段状态机（按来源的分数、运动对照、误差预算、禁写条件、新写门资格）；流水线每帧把事实交给状态机、在帧边界读取决策，`onLidar` 里不出现桥接公式。两个开关默认关：关着时行为与现在完全相同，只逐帧旁算候选决策并节流记录。

**Tech Stack:** C++14、Eigen、PCL、gtest；核心独立构建（WSL Ubuntu-22.04）、ROS1 melodic、ROS2 humble。

**Spec:** `docs/superpowers/specs/2026-12-26-slam-working-map-wv-design.md`（5.2 桥接与新写门、5.3 配置、5.6 状态输出、6.1 第 7～8 条、6.2 模块表、7 批次、12 回退）；
`docs/dev/slam-session-map-bridging-design.md`（第 2～5 节：两种证据、四阶段决策流程、防错锁、最小落地）；
`docs/dev/slam-persistent-working-map-design.md` 6.1（写入权限表）；
任务书 `docs/dev/slam-working-map-wv-implementation.md` 5.2 后三条、第 6 节 D8、第 7.1 节 T14、T15、第 7.3 节。

**工作方式（用户 2026-12-27 要求）:** 同 P2 后半、P3——代码和测试一口气写完，整批写完后构建一次、跑一次相关测试，失败集中修；全量回归与评审放后台。提交按任务分开。

## 这一批交付什么（设计决议 7 的 P4 行）

- 独立稳定结构旁算：对进入变化区前冻结的稳定点集单独评分（有效点数、可见覆盖、法向分布、跨度、次峰差、残差），只有一堵平行墙、重复结构多解或无独立约束时判不通过。
- 桥接状态机：可信跟踪 → 准备 → 局部桥接 → 隔离，四阶段的进入与退出按传感器时间逐帧判定（不再靠 1 Hz 诊断块）；局部健康与全局不确定度两个独立计数；误差预算按里程、航向偏差、未验证里程与时长增长，独立验证通过才刷新。
- 新写门：独立开关（默认关）。原写门保持原义；新分支要求原有禁写条件（失锁、切图、假锁、乘梯、走廊退化、回滚窗口未结束、`shadow`）均未触发、独立验证连续通过、误差预算未超限、回滚窗已结束。
- 两个开关关闭时的行为与现在完全相同；同时逐帧旁算候选决策并节流记录。

## Global Constraints

- 沿用 P2、P3 的全部约束：公式只在纯模块里；流水线只接线；两个大文件里不出现新的公式；新头文件不包含 ROS。
- 开关默认关；关着时 `onLidar` 的行为、日志、状态输出除新增的旁算记录外不变。
- 任何模式都不能绕过禁写条件（任务书 T15）。
- 新增 YAML 键 5 个，都在 `localization.bridge` 下：`enabled`、`new_write_gate`、`budget_tolerance_m`、`max_unverified_m`、`max_unverified_s`。每个键三行注释（含义、范围、默认、调大调小的后果）。
- 不改导航栅格、不改 ROS 消息定义（降级用既有状态表达，设计决议 5.6）。
- 既有用例不放宽断言、不删除。

## 计划阶段定下的东西（任务书留白的；都记进台账）

| 事项 | 取值 | 依据 |
| --- | --- | --- |
| 独立运动对照 | 首版只做短窗一致性：这一帧的匹配位移与运动先验在匹配前的预测位移之差（平移 ≤ max(0.3 m, 20% 预测位移)，偏航 ≤ 5°）。不做从锚点另积的原始轮速 / 陀螺链 | 桥接设计第 2 节要求独立链；核心的帧里没有原始轮速 / IMU 增量（只有 `imu_gap`），默认运动先验会被匹配结果回写。写成已知缺口 |
| 稳定点集 | 进入“准备”时冻结：建一份底图目标（`buildAnchoredTarget`，带旁算通道），取学习锚（`anchor == 1`）；一个学习锚都没有（V 未学）时退回 W ≥ `persistency_anchor` 的点。只冻结传感器 30 m 内的 | 持久工作图设计 6.1“进入该段前冻结的稳定点集”；任务书 5.2“冻结的可信点” |
| 独立验证的判据 | 有效扫描点 ≥ 30；有效点所在稳定点的法向至少落在 2 个方位扇区（8 扇区）；有效稳定点的平面跨度 ≥ 2 m；平均残差 ≤ 0.2 m；当前位姿的覆盖比 ±1 m、±10° 六个偏移位姿里最好的高 ≥ 0.10 | 桥接设计第 2 节“有效点数、空间跨度、法向方向、候选峰差”；任务书 5.2“报告有效点数、可见稳定结构覆盖、法向分布、跨度、次峰差和运动残差”。数值是首版取值，写死为命名常量 |
| 进入准备 | 底图分数低于 `monitor.degraded_fitness`（0.70）持续 ≥ 0.5 s（按传感器时间），或单帧低于 `accept.min_coverage`（0.60） | 桥接设计第 1 节：按传感器时间判断持续时长，不靠 1 Hz tick；子图点数 > 3000 的写死条件不再用 |
| 候选验证 | 连续 3 个不同时间戳的有效帧（匹配被接受、运动一致、联合分数 ≥ 0.60） | 桥接设计第 3 节 |
| 两个计数器 | 局部不健康：匹配不被接受或联合分数 < 0.60，累计 ≥ 3 s → 隔离；全局不确定度：底图探测新鲜（≤ 3 s）且低于 `monitor.lost_fitness`，累计 ≥ 3 s → 隔离。两个计数各自清零，一次高分不清另一个 | 桥接设计“实现边界”第 1 条；任务书 5.2“没有独立支撑时只允许有界局部桥接，超过时间…转降级或重定位” |
| 误差预算 | `err = 0.05 + 未验证里程 × (0.02 + sin(1°))`；`err > budget_tolerance_m`、或未验证里程 > `max_unverified_m`、或未验证时长 > `max_unverified_s` → 隔离。独立验证通过的帧把未验证里程、时长清零（预算刷新） | 桥接设计第 4 节的简化算例；容差与上限按现场配置（设计决议 5.3） |
| 隔离的实现 | 映射到现有的判丢处理（清子图、INIT、走既有重定位），冻结的稳定点集与子图快照留给诊断 | 桥接设计第 3 节“隔离与恢复”：只靠可信地图、独立标记和运动外推重新捕获 |
| 新写门的范围 | 按整帧授权，且要求机器人离冻结点集的中心 ≤ 10 m（位姿由它附近的稳定结构验证） | 任务书“只授权核验通过的区域”：首版以冻结点集的邻域为区域 |
| 重锚后的预算 | 回锚确认（`base_credible_streak` 退出、探测重锚落地）→ 回到可信跟踪，预算清零 | 桥接设计第 3 节“获得稳定唯一的全局支持后重锚” |
| 不改的地方 | 逐帧写图门里不新增乘梯条件（设计决议 5.2：只在升级说明里报告差异）；联合目标仍不带 W 通道；`checkSubmapPriorConsistency` 不动 | 设计决议 5.2；范围控制 |

---

## 任务（按依赖顺序；全部写完后统一测试）

### Task 1: 独立稳定结构验证

- Create: `src/rosiwit_slam/include/algorithms/localization/local_map/stable_structure_verifier.h`、`src/.../local_map/stable_structure_verifier.cpp`
- Test: `src/rosiwit_slam/test/test_stable_structure_verifier.cpp`（新；自带 `main`）

**Interfaces（Produces）:**

```cpp
namespace rosiwit_slam { namespace stable_verify {
struct Params {
    double inlier_dist = 0.3;        // 扫描点到稳定点的最大距离 (流水线传 matcher.inlier_dist)
    double sensor_range = 30.0;      // 稳定点“可见”: 离传感器不超过它
    int    min_effective = 30;       // 有效扫描点下限
    int    min_sectors = 2;          // 法向方位扇区 (8 扇区) 下限
    double min_span_xy = 2.0;        // 有效稳定点的平面包围盒对角线 (m)
    double max_mean_residual = 0.2;  // 有效点的平均最近邻距离 (m)
    double margin_offset_m = 1.0;    // 次峰差: 在这些偏移位姿上也算覆盖
    double margin_offset_deg = 10.0;
    double min_margin = 0.10;        // 当前位姿的覆盖至少比最好的偏移位姿高这么多
    int    max_points = 3000;        // 扫描点抽样上限
};
struct FrozenStable {                // 进入准备时冻结的稳定点集 (世界系, 带法向)
    CloudType::Ptr points;
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    bool empty() const { return !points || points->empty(); }
};
struct Result {
    bool valid = false;              // 输入不足 (没有稳定点 / 扫描为空) 时为 false, 下面都不看
    int effective = 0;               // 落在稳定点 inlier_dist 内的扫描点数
    int visible = 0;                 // 传感器量程内的稳定点数
    double coverage = 0.0;           // effective / 参与评估的扫描点数
    int sectors = 0;                 // 有效点所在稳定点的法向落在几个方位扇区
    double span_xy = 0.0;            // 有效稳定点的平面包围盒对角线 (m)
    double mean_residual = -1.0;     // 有效点的平均最近邻距离 (m)
    double margin = -1.0;            // 当前位姿覆盖 − 六个偏移位姿里最好的覆盖
    bool constrained = false;        // 有效点、扇区、跨度、残差、次峰差全部通过
};
/// 对冻结的稳定点集独立评分。scan_body 是车体系扫描, T 是 world ← body。
Result verifyStableStructure(const FrozenStable& stable, const CloudType& scan_body,
                             const Eigen::Matrix4d& T, const Params& p = Params{});
/// 从一份底图目标里挑稳定点: 优先学习锚 (anchor == 1); 一个都没有时取 w >= min_w 的点; 只取离 center 不超过 range 的。
FrozenStable freezeStablePoints(const CloudType::Ptr& target, const std::vector<float>* w,
                                const std::vector<uint8_t>* anchor, float min_w,
                                const Eigen::Vector3d& center, double range);
}}
```

要点：
- `verifyStableStructure`：对稳定点建 KD 树；扫描点按固定步长抽样（`max_points`）；每个抽样点找最近稳定点，距离 ≤ `inlier_dist` 记有效，累加残差，按该稳定点的法向方位角记扇区（法向为零向量时记入“未知”扇区，不算）；`visible` = 稳定点到传感器位置（T 的平移）≤ `sensor_range` 的个数；`span_xy` = 有效稳定点包围盒对角线。
- 次峰差：把 `T` 分别平移 (±margin_offset_m, 0)、(0, ±margin_offset_m)、绕 z 转 ±margin_offset_deg，各算一次覆盖率（只数有效点，不记其它量），`margin = coverage − max(偏移)`。
- `constrained = valid && effective >= min_effective && sectors >= min_sectors && span_xy >= min_span_xy && mean_residual <= max_mean_residual && margin >= min_margin`。只统计扫描点，不统计“已命中的地图点”。

测试（`StableStructureVerifier.*`，合成几何）：
- `CornerIsConstrained`：两面垂直墙（法向两个扇区）+ 30 m 内若干柱子；正中位姿 → `constrained`，`effective ≥ 30`，`sectors ≥ 2`，`margin ≥ min_margin`。
- `SingleParallelWallIsRejected`：只有一面沿 y 的墙 → `sectors == 1` → `!constrained`（只剩平行墙时不能确认纵向）。
- `ShiftedRackOffsetIsNotConstrained`（T14 第二例的几何）：一排货架整体错位 1 m，位姿按错位后的货架给出 → `margin < 0` → `!constrained`。
- `LowTotalCoverageStillConstrains`（T14 第一例的几何）：底图整体覆盖只有 0.4（扫描里 60% 是新货物），剩余是一个墙角 + 两根柱子 → `constrained`，`coverage < 0.5`。
- `InputsMissingIsInvalid`：稳定点为空 / 扫描为空 / 没有法向 → `valid == false`。
- `FreezePrefersLearningAnchors`：有学习锚时只取学习锚；没有时取 W ≥ 阈值的点；范围外的不要。

### Task 2: 桥接状态机

- Create: `src/rosiwit_slam/include/algorithms/localization/bridge_controller.h`、`src/.../localization/bridge_controller.cpp`
- Test: `src/rosiwit_slam/test/test_bridge_controller.cpp`（新；自带 `main`）

**Interfaces（Produces）:**

```cpp
namespace rosiwit_slam { namespace bridge {
enum class Stage : uint8_t { Trusted = 0, Prepare, LocalBridging, Isolated };
const char* stageName(Stage);
struct Params {
    double weak_fitness = 0.70;       // 进入准备: 低于它持续 weak_s (monitor.degraded_fitness)
    double weak_s = 0.5;              //   按传感器时间
    double sharp_drop_fitness = 0.60; //   或单帧低于它 (accept.min_coverage)
    int candidate_frames = 3;         // 候选验证: 连续几个不同时间戳的有效帧
    double local_min_fitness = 0.60;  // 局部跟踪有效: 联合分数下限 (accept.min_coverage)
    double local_lost_s = 3.0;        // 局部不健康累计 → 隔离
    double lost_fitness = 0.60;       // 全局不确定度: 新鲜的底图分数低于它 (monitor.lost_fitness)
    double global_lost_s = 3.0;       //   累计 → 隔离
    double probe_stale_s = 3.0;       // 底图探测的新鲜度
    double budget_start_err_m = 0.05; // 预算起点
    double budget_odom_rate = 0.02;   // 里程误差率
    double budget_yaw_bias_deg = 1.0; // 航向偏差
    double budget_tolerance_m = 0.30; // 容差 (现场配置)
    double max_unverified_m = 20.0;   // 未验证里程上限 (现场配置)
    double max_unverified_s = 60.0;   // 未验证时长上限 (现场配置)
    bool valid() const;               // 容差与两个上限 > 0
};
struct Forbidden {                    // 原有禁写条件 (任务书 5.2、持久工作图设计 6.1), 任何一条为真都不授权
    bool lost = false, map_switch = false, false_lock = false, elevator = false,
         corridor_degenerate = false, rollback_window = false, shadow = false;
    bool any() const { return lost || map_switch || false_lock || elevator || corridor_degenerate || rollback_window || shadow; }
};
struct Facts {                        // 流水线每帧给出的事实
    double stamp = 0.0;               // 传感器时间 (帧末)
    bool localized = false;
    bool accepted = false;            // 匹配被接受
    double fitness_joint = -1.0;      // 当前目标的分数 (桥接时是联合目标)
    double fitness_base = -1.0;       // 后台纯底图探测 (−1 = 没有)
    double fitness_base_age_s = 1e9;  //   距现在多久
    bool motion_consistent = true;    // 短窗运动一致
    bool stable_verified = false;     // 独立稳定结构验证通过 (本帧算过)
    bool stable_checked = false;
    double step_m = 0.0;              // 这一帧的位移
    Forbidden forbidden;
};
struct Decision {
    Stage stage = Stage::Trusted;
    bool prepare_joint = false;       // 逐帧准备联合目标 (准备起)
    bool allow_local_tracking = false;// 底图低于 0.60 也继续局部跟踪
    bool degraded = false;            // 对报表降级
    bool isolate = false;             // 本帧进入隔离
    bool candidate_write = false;     // 新写门的候选授权
    bool over_budget = false;
    double err_est_m = 0.0, unverified_m = 0.0, unverified_s = 0.0;
    int weak_frames = 0, valid_frames = 0;
    double local_bad_s = 0.0, global_bad_s = 0.0;
    const char* reason = "";
};
class BridgeController {              // 只在跟踪线程上使用
public:
    void configure(const Params& p);
    const Params& params() const;
    void reset();                     // 换图 / 失锁 / 位姿注入
    const Decision& onFrame(const Facts& f);   // 每帧一次, 按传感器时间
    void onReanchored();              // 独立全局支持确认 (回锚): 回到可信跟踪, 预算清零
    const Decision& last() const { return d_; }
    Stage stage() const { return d_.stage; }
};
}}
```

状态转移（`onFrame`）：
- `Trusted`：`localized && (fitness_joint < weak_fitness)` 的累计时长 ≥ `weak_s`，或单帧 `< sharp_drop_fitness` → `Prepare`（`prepare_joint = true`）。`!localized` 或 `forbidden.lost / map_switch` → 原地，`candidate_write` 永远为假。
- `Prepare`：联合分数回升 ≥ `weak_fitness` 累计 ≥ `weak_s` → 回 `Trusted`；连续 `candidate_frames` 个不同时间戳的有效帧（`accepted && motion_consistent && fitness_joint >= local_min_fitness`）→ `LocalBridging`；不被接受的帧累计 ≥ `local_lost_s` → `Isolated`。进入 `LocalBridging` 时 `unverified_* = 0`。
- `LocalBridging`：`allow_local_tracking = degraded = true`；局部不健康（`!accepted || fitness_joint < local_min_fitness`）累计 `local_bad_s`，否则清零；全局不确定度（`fitness_base >= 0 && age <= probe_stale_s && fitness_base < lost_fitness`）累计 `global_bad_s`，否则清零；任一 ≥ 各自上限 → `Isolated`（`reason` 写明哪一个）。预算：`unverified_m += step_m`，`unverified_s += dt`；`stable_checked && stable_verified` → `unverified_* = 0`（刷新）；`err_est_m = start + unverified_m × (rate + sin(bias))`；超容差或超上限 → `Isolated`（`over_budget = true`）。
- `candidate_write = stage == LocalBridging && stable_checked && stable_verified && !over_budget && !forbidden.any() && localized`。
- `Isolated`：保持到 `onReanchored()`；`lost / map_switch` 期间 `candidate_write` 为假。
- 所有累计时长按 `stamp` 差累加；同一时间戳的帧只算一次（候选验证要“不同时间戳”）。

测试（`BridgeController.*`）：
- `SuddenOcclusionPreparesBeforeLost`（桥接设计第 5 节第一行）：可信起步后分数 0.45，按 10 Hz 喂 → 0.5 s 后 `Prepare`，再 3 个有效帧后 `LocalBridging`，`degraded` 为真，`allow_local_tracking` 为真；预算内一直保持。
- `SameTrajectoryAtFiveTenFifteenHzGivesSameStages`：同一条轨迹（同样的分数序列按时间定义）用 5 / 10 / 15 Hz 采样 → 阶段序列相同（进入准备、进入局部桥接的时刻差不超过一帧）。
- `RackOffsetNeverWritesAndIsolatesOnBudget`（T14 第二例）：联合 0.99、运动一致、`stable_verified` 为假 → `candidate_write` 始终为假；里程超过 `max_unverified_m` → `Isolated`，`over_budget` 为真。
- `StableAnchorsRefreshBudgetAndAuthorize`（T14 第一例）：`stable_verified` 为真 → `candidate_write` 为真、未验证里程清零；稳定验证一旦为假，`candidate_write` 立即为假。
- `ForbiddenConditionsAlwaysBlockWrite`（T15）：失锁、切图、假锁、乘梯、走廊退化、回滚窗口、`shadow` 各一条，其它条件全部满足 → `candidate_write` 为假；`shadow` 不改变阶段（影子模式只记）。
- `TwoCountersAreIndependent`：局部好、全局坏累计 3 s → 隔离；反过来也隔离；一次高分只清自己那一个。
- `StaleBaseProbeIsUnknown`：底图探测超过 3 s 没更新 → 不计全局不确定度，也不清（保持）。
- `ReanchorReturnsToTrustedAndClearsBudget`。
- `InvalidParamsFallBackToDefaults`：容差 0 / 上限负数 → 回落并 `valid()`。
- `SameStampCountsOnce`。

### Task 3: 流水线接线（开关关：旁算；开关开：按决策走）

- Modify: `include/algorithms/localization/localization_pipeline.h`、`src/.../localization_pipeline.cpp`；`include/slam_core/map_policy.h`（加 `canWriteVerifiedFrame`）
- Test: `src/rosiwit_slam/test/test_slam_pipeline.cpp`、`test_map_policy.cpp`

**Interfaces（Produces）:**
```cpp
// MapPolicy
bool canWriteVerifiedFrame(bool forbidden_clear, bool stable_verified, bool budget_ok, bool quality_ok) const;
// LocalizationPipeline（私有）
BridgeInputs collectBridgeInputs(const MatchResult& res, bool accepted, const CloudType::Ptr& scan_write, const PoseStamped& out_pose, double stamp);
void runBridge(const BridgeInputs&);                 // 每帧: 事实 → 状态机 → (开关开时) 按决策改 m_on_submap 等
bool m_bridge_enabled = false;  bool m_new_write_gate_enabled = false;   // 两个开关
bridge::BridgeController m_bridge;  bridge::Params m_bridge_cfg;
stable_verify::FrozenStable m_frozen_stable;  stable_verify::Params m_stable_cfg;
PoseStamped m_prev_out_pose;  bool m_have_prev_out = false;   // 短窗运动对照
bridge::Decision m_bridge_shadow;                                           // 开关关时的旁算决策 (诊断)
```

要点：
- 配置（`localization.bridge`）：`enabled`（默认 false）、`new_write_gate`（默认 false）、`budget_tolerance_m`（0.30）、`max_unverified_m`（20）、`max_unverified_s`（60）。逐键校验，非法回落到默认并报错（与 P3 的 volatility 键同一套写法）。`new_write_gate` 为真而 `budget_tolerance_m / max_unverified_*` 非法 → 拒绝打开并报错（参数未标定时保持关闭，设计决议 5.2）。`Params` 的其余字段从既有的 `monitor.* / accept.*` 装配。
- 挂接点（都在 `onLidar`，按探查的顺序）：A 处记下预测位移（`guess` 相对上一帧输出位姿的平移与偏航）；N 处（写图门前）调 `runBridge`：事实来自 `res`、`accepted`、`m_fitness_base` 与 `m_fitness_base_t`、走廊（`corridor_weak_hold` 且走廊态 ≠ Normal → `corridor_degenerate`）、电梯（`m_elevator_2d_primary || m_elevator_lock`）、回滚窗（`m_reanchor_rollback.valid`）、`shadow`、`m_status`；短窗运动一致 = |实际位移 − 预测位移| ≤ max(0.3 m, 20% 预测位移) 且偏航差 ≤ 5°；`stable_checked/verified`：处于准备或局部桥接时用 `verifyStableStructure(m_frozen_stable, *scan_write, T(out_pose))`，否则为假。
- 稳定点集的冻结：状态机进入 `Prepare` 的那一帧，用 `buildAnchoredTarget(out_pose, &w, &qual)` 经 `freezeStablePoints` 冻结；回到 `Trusted`、隔离、换图、失锁时清空。
- **开关关**：`runBridge` 只更新 `m_bridge_shadow`（旁算），阶段变化时打一行 `[bridge] shadow stage=... reason=...`，其它什么都不改。
- **开关开**：
  - `decision.prepare_joint` → `requestTargetBuild(target_center, true)`（逐帧准备联合目标）；`decision.allow_local_tracking` → `m_on_submap = true`（替代 1 Hz 块里的进入判定）；`decision.stage == Trusted` → `m_on_submap = false`。
  - 判丢（P / Q 处）：`m_bridge_enabled && m_bridge.stage() == LocalBridging && !decision.isolate` 时，`base_unhealthy` 不计入判丢（局部健康与全局不确定度分开，由状态机的计数器决定何时隔离）；`decision.isolate` → 走现有的判丢路径（清子图、INIT），日志 `[bridge] isolate reason=...`。
  - 回锚确认的两处（`base_credible_streak` 退出、探测重锚落地）与 `resetMapTrackingState` / 位姿注入 / 换图 → `m_bridge.onReanchored()` / `reset()`。
  - 1 Hz 块里原来的进入桥接判定在开关打开时跳过（避免两套逻辑打架）。
- **新写门**（`m_new_write_gate_enabled`）：`new_gate_ok = decision.candidate_write && 机器人离 m_frozen_stable.center <= 10 m`；`wg_pass = m_policy.canWriteFrame(mode_ok, quality_ok, cov_honest) || (new_gate_ok && m_policy.canWriteVerifiedFrame(true, true, !decision.over_budget, quality_ok))`。其中 `canWriteFrame` 的 `evidence_ok` 只在原路径里用（联合目标的 `w_support` 是 −1，不能当证据）；`canWriteVerifiedFrame` = 四项 AND。放行动作不变（`frame_obs.trusted = true`，投递任务），仍受回滚窗口约束。
- 诊断：`[quality]` 行加 `bridge=<stage> shadow=<0|1> err=<x> unv=<m>m/<s>s local_bad=<s> global_bad=<s> stable=<0|1|n/a>`；调试 JSON 加 `bridge{stage, enabled, new_write_gate, err_est_m, unverified_m, unverified_s, local_bad_s, global_bad_s, stable_verified, frozen_points, candidate_write}`。

测试：
- `test_map_policy.cpp`：`CanWriteVerifiedFrameNeedsAllFour`。
- `test_slam_pipeline.cpp`（友元驱动，开关关 / 开各一组）：
  - `BridgeShadowDecidesWithoutChangingBehavior`：开关关，喂 `Facts` 序列给 `runBridge` 的等价入口（直接喂状态机 + 断言 `m_on_submap`、`m_status`、`m_session_map` 没有任何变化，`m_bridge_shadow.stage` 按预期变化）。
  - `BridgeSwitchFollowsDecisions`：开关开；构造一个能通过 `onLidar` 的合成场景（沿用 `test_absolute_anchor.cpp` 的真 YAML + PCD + pp_icp + radius_submap 做法）：可信起步后，扫描前半被一面近墙挡住（底图分数掉到 0.5 以下），但保留一个墙角 → 不在原判丢前判丢、`m_on_submap` 变真、状态仍 LOCALIZED、`[bridge]` 日志；稳定点集冻结非空。
  - `NewWriteGateStaysClosedByDefaultAndCannotBypass`：开关关 → 写图门与以前逐位相同（`wg_pass` 序列不变）；`new_write_gate` 开但桥接开关关 → 仍然不变；两者都开、`stable_verified` 为假 → 桥接期间 `m_window_dropped` / 账本 W 不变（不写）；两者都开、稳定验证通过 → 桥接期间放行的那一帧 `frame_obs.trusted` 为真且入账；回滚窗口内一律不放行。
  - `BridgeConfigIsReadPerKey`：五个键逐个校验；`new_write_gate: true` 配 `budget_tolerance_m: 0` → 门保持关并报错。

### Task 4: 配置文件、接口层与文档

- Modify: `ros1_ws/src/rosiwit_slam_ros1/config/default.yaml`（`localization.bridge` 段，5 个键，三行注释）、`ros1_ws/src/rosiwit_slam_ros1/CMakeLists.txt`（登记两个新测试）；`ros2_ws/.../default.yaml` 不加（代码默认关）。
- Modify: `docs/dev/slam-working-map-wv-upgrade.md`（续写 P4 一节：行为变化、两个开关与回退、误差预算的标定要求、已知缺口（独立运动链、区域授权按整帧、乘梯条件不在逐帧写图门里）、T14 / T15 状态、验证记录）。

### Task 5: 统一测试

- 构建：核心 `wv_test.sh test_stable_structure_verifier test_bridge_controller test_slam_pipeline test_map_policy test_overlay_map_maintainer test_map_update_worker`；ROS1 `ros1_wm_test.sh test_stable_structure_verifier test_bridge_controller test_slam_pipeline test_working_map_save test_fitness_base_background`；ROS2 `ros2_wv.sh all`。
- 失败集中修；修完跑核心全量 + 解耦检查（后台），与 P0 基线比对。
- 提交顺序：Task 1 → Task 2 → Task 3 → Task 4。

---

## Review Focus

计划里点了名、但没有哪个任务的测试覆盖、最可能伤到使用者的五类输入（每条在归属任务里补了用例）：

1. **现场把桥接开关打开，但稳定点集一个学习锚都没有（V 还没学）** → 退回 W ≥ 锚门的点，验证照常能做，不会因为空集永远判不通过。→ Task 1 `FreezePrefersLearningAnchors`。
2. **底图探测停更（后台忙）** → 既不算全局不确定度，也不清已有的累计；不把旧结果当成新证据。→ Task 2 `StaleBaseProbeIsUnknown`。
3. **雷达帧率不是 10 Hz** → 进入准备、隔离的时刻按传感器时间，5 / 10 / 15 Hz 同轨迹同决策。→ Task 2 `SameTrajectoryAtFiveTenFifteenHzGivesSameStages`。
4. **只打开新写门、不打开桥接开关**（或反过来） → 行为与以前完全相同，不会出现“半套”逻辑；参数没标定时门保持关。→ Task 3 `NewWriteGateStaysClosedByDefaultAndCannotBypass`、`BridgeConfigIsReadPerKey`。
5. **桥接期间重锚被回滚** → 回滚窗口内新写门一律不放行，窗口内没有写入，回滚后 W / V 与进入前相同。→ 沿用既有 `ReanchorWindowHoldsLongTermWrites`（不经桥接态）；桥接期间回滚不补单独用例（记 Ruling，见台账）。


---

## 实施中裁定（2026-12-27，接线与第一次统一测试）

与计划正文不一致之处以下表为准；细节与依据见台账 `.superpowers/sdd/2026-12-27-slam-working-map-wv-p4-large-change/progress.md`。

| # | 裁定 | 为什么 |
| --- | --- | --- |
| 1 | 独立稳定结构验证通过的帧同时清 `global_bad_s`，不只刷新预算 | 桥接设计第 4 节“支持远长于固定秒数的变化区”；任务书 5.2“没有独立支撑时只允许有界桥接”。否则真变化区里底图一直低分，桥接撑不过 3 s |
| 2 | 进入准备就切到联合目标（不只是 `allow_local_tracking` 时）；准备阶段不写长期图，新点只进子图的临时层 | 还用底图目标时新结构不在目标里，“有效帧”永远凑不够 |
| 3 | 准备阶段按时长超时（3 s → `no_valid_candidate`） | 切到联合目标之后头几帧本来就不会被全局接受，按帧数会误隔离 |
| 4 | `SessionMap::update(..., force_new_kf)`：每次进入准备最多强制一帧临时层进入帧 | 机器人静止时子图不建关键帧（2026-12-02 防膨胀），新结构进不了联合目标 |
| 5 | 开关打开时 `base_credible_streak` 退出的底图下限取 `max(credible_fitness, weak_fitness)` | `credible_fitness` 配得比 `degraded_fitness` 低时状态机被反复拉回 |
| 6 | 桥接期间“底图证据不足”不计硬不健康（收敛、运动一致、分数 ≥ 桥接写入下限时）；真实匹配失败与持续分歧照旧 | `frameHardUnhealthy` 与 `base_unhealthy` 在同一帧都会把它判掉，计划只写了后者 |
| 7 | 隔离时 `dropCachedTarget()`：作废手里的联合目标与在途 / 建好未交接的构建结果 | 端到端用例抓到：隔离后下一帧对上按当前位姿注册的子图、原地重锁（桥接设计第 3 节） |
| 8 | `new_write_gate: true` 而预算键有被拒绝的 → 新写门保持关闭并报错 | 设计决议 5.2（按计划；中途曾写成照开，已改回） |
| 9 | 状态机拆成 `beginFrame` / `finishFrame`；准备阶段的“分数回升”看底图探测，切到联合目标后看新鲜探测 | 验证结果当帧生效；联合目标分数是自证的 |
| 10 | 独立验证的 `inlier_dist` 取 `matcher.inlier_dist`（≤0 时 0.3），其余参数用模块默认 | 与“算配上”的口径一致（模块头文件的约定） |
| 11 | 子图（`session_map.enabled`）关着时桥接开关拒绝打开并报错，新写门一并关 | 没有联合目标可切，进入准备后只能有界等待然后隔离；与“参数未标定时保持关闭”同一口径 |
| 12 | 底图探测的年龄按稳态钟纳秒计数算（与周期结算处相同） | 自查发现按秒算时年龄恒为 0，停更保护失效 |

**评审修复（2026-12-27，两位评审员）。** 与上面不一致之处以下为准：

| # | 裁定 | 为什么 |
| --- | --- | --- |
| 13 | 独立验证的候选位姿 = 固定平移 / 偏航 **+ 从本帧匹配上的稳定点里找出的重复周期**（0.6～4.0 m、8 个方向，平移后仍有 ≥ 60% 落在稳定点上；每 5 帧找一次、结果缓存）；法向合矢量 ≤ 0.95；次峰差加相对量（≥ 0.03 且 ≥ 0.3 × 覆盖）；子样本按索引哈希均匀抽、按覆盖率自适应放大 | 评审 A C1：固定 ±1 m 探不到柱距不是 1 m 的货架，整排错位被判“已约束”→ 未验证写入 + 无界错锁；I6：绝对次峰差惩罚“变化多”；按步长抽在“稳定点排前面”的扫描里有偏 |
| 14 | 新写门的候选授权只认有来源证明的点集（学习锚，`FrozenStable::from_learning_anchors`），且要连续 3 个新帧验证通过；退回的底图点只刷新预算 | 评审 B I-5：任务书 5.2 “缺乏来源证明时禁止据此开新写门”；A Minor：设计说“独立验证连续通过” |
| 15 | 开关关着时不做重活：冻结点集直接取手里的匹配目标（开关打开时也一样，不再 `buildAnchoredTarget`），旁算每 5 帧验证一次；只冻一次，空就是空 | 评审 A C2：旁算在跟踪线程上拿维护器锁、每帧 7 趟最近邻、打 `[TargetBuild]`，违反“关着时行为完全相同”；I5：冻结集为空时每帧重冻结、强制关键帧每帧可触发 |
| 16 | 准备阶段的有效帧要连续（无效帧清零）；进入新阶段清上一段的 `pending_*`；传感器时间小幅倒退不算新帧、倒退超过 1 s 按时钟跳变重新起算 | 评审 A I1、I2、Minor |
| 17 | 探测重锚落地不管退不退出桥接都算独立全局支持（`onReanchored` + 跳过一帧运动对照） | 评审 A I3：不退出时既不刷新预算，又把修正量算成位移 |
| 18 | 进入准备之前发布的底图探测值对状态机不算数（时间下限；旁算不能作废探测值，用同一机制） | 评审 B I-2：旁算被变化前的旧分数拉回“回升”，与开关打开后的判定不一致 |
| 19 | 布尔键解析失败报错并回落 `false`；没有维护器时两个开关保持关闭并报错；`bridge` 段不是映射时整段按默认并报错 | 评审 B I-1、I-6，A Minor |
| 20 | 禁写条件的唯一出处 `bridgeForbidden()`，状态机的事实与新写门用同一份；状态机删掉永不触发的“切图”位（换图直接复位）；原判丢路径先一步 LOST、状态机还在准备 / 局部桥接时也作废旧目标 | 评审 A I4、I7、Minor |
| 21 | 端到端的正向场景改为“不规则门洞的房间 + 1.5 m 高的货物”：只有平行墙的场景验证不通过是设计意图（沿墙不可辨） | 评审 A C1 的连带：加严候选位姿后，原场景（两面长平行墙 + 两根细柱）沿墙平移仍保留 70% 以上的稳定点 |

测试与计划的对应：`NewWriteGateStaysClosedByDefaultAndCannotBypass` 拆成 `NewWriteGateNeedsBothSwitches`（授权本身）与两条端到端（`NewWriteGateWritesDuringBridgingOnlyWhenIndependentlyVerified`、`NewWriteGateStaysShutWithoutIndependentSupport`）；`BridgeSwitchFollowsDecisions` 直接驱动 `runBridge`，端到端另由 `BridgeEndToEndSwitchOnKeepsTrackingThroughOcclusion` / `BridgeEndToEndSwitchOffBehavesAsBefore` 覆盖；“回滚窗口内不放行”沿用既有 `ReanchorWindowHoldsLongTermWrites`，没有桥接期间的单独用例（记 Ruling 不补）。

**复审（2026-12-27，对评审修复那一提交）。** 追加裁定：

| # | 裁定 | 为什么 |
| --- | --- | --- |
| 22 | 重复周期的候选向量从数据里取：抽样的匹配稳定点两两作差，按（长度 0.2 m、方位 10°）分桶数支持，支持多的桶取平均向量做候选，再用匹配率验证；每 2 帧找一次（≤ 授权要求的连续验证帧数）；去重半径 0.35 m | 复审 C-1：世界系 8 个方向的固定网格在货架行斜置（偏 22.5°）时整个漏掉；周期缓存 5 帧长于授权的 3 帧 |
| 23 | 探测重锚落地但底图分数仍不够 `credible_fitness`：保留桥接（原行为），用 `noteGlobalSupport()` 只刷新预算、清全局不确定度、跳过一帧运动对照；退出桥接才 `onReanchored()`；三处回锚后当帧刷新 `m_bridge_last` | 复审 I-1：上一轮把两个分支都 `onReanchored()`，下一帧 runBridge 会按“可信跟踪却在桥接态”退出子图，保留分支形同虚设；Minor 7：写图门会读到上一帧的候选授权 |
| 24 | 验证开销上界：候选子样本上限 1200 点（`max_offset_points_cap`）；子样本与主样本相同时省掉当前位姿那一趟；旁算固定小样本（600 / 300 点、不找周期）、冻结点集超过 5000 点不做 | 复审 I-3：覆盖 0.05 时子样本 3000、每帧 36 趟无上界，旁算也在跟踪线程上付 |
| 25 | 恢复一条正向写入的端到端（把冻结点集标成有来源证明 → 只经新写门放行、任务投递并处理）；补斜置货架、相对次峰差反例、`noteGlobalSupport`、旁算节流、假锁接线、10 m 边界的用例；状态机参数整组回落时报错；`write_fitness_bridging > min_coverage` 时提示；原判丢路径先一步 LOST 时同时退出子图；`m_bridge_last` / `m_bridge_stable` 的跨线程读写加锁；JSON 加 `stable_coverage_ref` | 复审 I-2 与各 Minor |

**补充交付（2026-12-27，任务书 7.3）。** 回放说明 `docs/dev/slam-working-map-wv-replay.md`（分组、跑法、采集、验收线、货架错位注入）；指定体素的逐项追踪钩子（`voxel_trace` 纯模块 + 维护器六处钩子 + `localization.maintainer.trace_voxel` 配置，默认关）。没有做的：底图探测停更的故障注入钩子（只能靠给设备加 CPU 压力近似）。
