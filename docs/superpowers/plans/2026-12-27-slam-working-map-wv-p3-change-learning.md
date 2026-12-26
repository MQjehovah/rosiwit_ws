# 定位工作图变化学习：P3 计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans（本会话内实施）。Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 让工作图学出每个表面的变化率 V（只在可信的独立访问之间比较），由 V 和 W 决定匹配资格与锚资格；资格的升降双向、立即传到每一个匹配目标；V 单独变化也能存盘，重启后与在线一致。

**Architecture:** V 递推、占空状态位、资格谓词、Q 是证据内核里的纯函数；访问跟踪和变化学习是 `maintainer/` 下两个不依赖 PCL 的新模块；维护器在写线程上把封存的单位结果喂给访问跟踪、在块关闭时提交结论并写 `MapModel::meta`，提交之后发布资格变化；流水线只在帧边界消费通知、建目标时做有效性过滤。

**Tech Stack:** C++14、Eigen、PCL、gtest；核心独立构建（WSL Ubuntu-22.04）、ROS1 melodic（Ubuntu-18.04）。

**Spec:** `docs/superpowers/specs/2026-12-26-slam-working-map-wv-design.md`（5.2 默认行为、5.3 配置、6 解耦边界、7 批次、8 配置一览、12 回退）；
任务书 `docs/dev/slam-working-map-wv-implementation.md` 第 2.1 节（状态位）、3.2 节（保存一致性第 4 条）、4.1 节（V 访问）、5.1～5.2 节（V 的唯一更新规则、资格、三档模式）、第 6 节 D7～D10 与“升降级必须双向传播”、第 7.1 节 T06、T07、T12、T13；
P2 后半计划 `docs/superpowers/plans/2026-12-27-slam-working-map-wv-p2b-wiring.md`（单位结算的接口）。

**工作方式（用户 2026-12-27 要求）:** 同 P2 后半——代码和测试一口气写完，整批写完后构建一次、跑一次相关测试，失败集中修；全量回归与评审放后台。提交按任务分开，提交前不单独跑测试。

## 这一批会改变的行为

- **一直生效、无开关（W08，设计决议 5.2 的裁定）**：已入图的点在 W 跌破门限后退出匹配和锚资格，回升后恢复；在线和重启后的资格一致。资格变化立即体现在每一个匹配目标上（同步目标、后台建的目标、联合目标的底图部分、纯底图探测、有界恢复、重定位器的环境点云）。
- **由 `volatility_mode` 控制**：`off`（代码默认）保留已存的 V、不学习、不用 V 调整匹配；`observe`（出厂配置）只在内存里旁算 V 和资格，诊断里能看到，不改任何生产结果；`apply` 发布 V、状态位和 `kVolatile`，易变结构退出匹配和锚资格。
- 存盘：新提交点的 meta 带 `meta[pi]` 的真实 V 和状态位（以前写死 0.5）；只变 V 也会触发保存。

## Global Constraints

- 沿用 P2 两份计划的全部约束：公式只在纯模块里；维护器只找候选、调模块、写账本和 meta；流水线只接线；两个大文件里不出现新的公式、不出现 255 / 128 / 64 的 W 运算、不出现 PCD 字段名；新头文件不包含 PCL / ROS。
- 定位跟踪的输入点云不变；不改配准残差、不改 `anchorOk`、不新增写门（新写门在 P4）。
- `volatility_mode=off` 时，所有既有测试的期望值不变。
- 既有用例不放宽断言、不删除；要改的只在用例注释里写明新旧差异和原因。
- 新增 YAML 键 5 个：`volatility_mode`、`volatility_half_life`、`volatility_enter`、`volatility_exit`、`volatility_range`。其余数值写死为命名常量。
- 配置校验不通过只拒绝那个键（回落到代码默认并报错指出键名和取值），程序继续。
- 提交只按路径添加自己的文件；提交信息不含双引号；不推送；不动另一个会话的导航改动和用户未跟踪的文档。

## 计划阶段定下的东西（任务书留白的；都记进台账）

| 事项 | 取值 | 依据 |
| --- | --- | --- |
| 学习半径 | 新键 `volatility_range`，默认 15 m | 任务书 4.1：半径随现场标定；核心没有传感器量程参数，维护器的 `radius`（60 m）是工作半径 |
| 访问块 | 5 m 平面块（地图坐标） | 任务书 4.1 建议值 |
| 离开判定 | 机器人到块边界的平面距离 > R + 2 m，且之后沿连续里程再行驶 ≥ 2 m；回到 R + 2 m 以内就重新计 | 任务书 4.1 |
| 一个结论要几个视角 | ≥ 2 个独立单位（光心基线 ≥ `view_min_trans`）支持同一结果；否则算没观察 | 任务书 5.1“建议…至少两个独立且有几何基线的有效视角” |
| 证据来源 | P2 封存后的 `UnitResult`（命中 / 穿透），不用原始观测；块要等“在它里面开始的单位”都封存后才关 | 任务书 4.2“关闭 W 单位和 V 访问前先核对水位”；同一单位不能同时生效 |
| 表面的身份 | `(体素键, 表面代号 sid)`；V 与状态位存在 `MapModel::meta[pi]` | 任务书 2.1“所有者仍是 MapModel” |
| 已删位置的记录 | 内存里有界（4096 条，先进先出），键 = 体素键 + 旧代表点位置；同层 = 同体素且离旧代表点 ≤ 0.15 m；重启、换图后清空 | 任务书 5.1“删除与复现” |
| 冲突 | 每个表面一个内存标记（没有空余的状态位，不落盘）；只撤锚资格；下一次不矛盾的结论清掉 | 任务书 5.1 |
| 清除 `kVolatile` 的“多方向一致” | 与任何结论相同：≥ 2 个独立单位支持 | 任务书 5.1 伪码的 `多方向一致` |
| 跟踪中断 | 从非定位态进入定位态、回滚时通知维护器；打开的访问全部丢弃（不算空闲）；恢复处所在的块要等到一次可信离开再比较 | 任务书 4.1“失锁…丢弃”“重启时缺少离开证明” |
| 容量 | 同时打开的访问 ≤ max(256, 2·(2⌈R/5⌉+1)²) 块（R = 15 m 时一个观测就会打开周围约 45 块，身后还有一串没关的）；每块跟踪的表面 ≤ 4096 | 任务书 4.1“设有界容量” |
| Q 通道 | `Q = W·(1−V)²`，只有状态为连续占据的点非零；`q_support`、`stable_coverage` 没有已学习的点或没有权重通道时报 −1 | 任务书 5.2 |
| 模式切换 | 启动时读配置；流水线不提供运行时切换（没有现成的热更新机制），维护器的 `setVolatilityMode` 在模块级测 | 任务书 5.2“切换模式时作废临时结果” |
| 不改的地方 | 全局重定位的库和目标不按资格过滤（既有行为，写进升级说明）；导航栅格导出不变 | 任务书 4.3 第 3 条 |

---

## 任务（按依赖顺序；全部写完后统一测试）

### Task 1: 证据内核加 V、占空状态、资格与 Q

- Modify: `src/rosiwit_slam/include/slam_core/map_evidence.h`、`include/slam_core/map_model.h`（`mapPointMatchable` 加第三个参数；`static_assert` 把 `VoxelMeta` 的状态位常量和内核的绑在一起）
- Test: `src/rosiwit_slam/test/test_map_evidence.cpp`（新 suite `MapVolatility.*`、`MapEligibility.*`）

**Interfaces（Produces）:**

```cpp
namespace map_evidence {
enum class OccState : uint8_t { Unknown = 0, Empty = 1, Occupied = 2, Confirmed = 3 };
constexpr uint8_t kOccStateMask = 0x30, kOccEmpty = 0x10, kOccOccupied = 0x20, kOccConfirmed = 0x30, kVolatile = 0x40;
constexpr double kVolatilityHalfLife = 8.0;        // 任务书 5.1
constexpr float  kVolatilityEnter = 0.6f, kVolatilityExit = 0.2f;
constexpr double kVolatilityRangeM = 15.0;         // 学习半径 (计划阶段定)

OccState decodeState(uint8_t flags);               // 掩码位 → 枚举
uint8_t   encodeState(OccState);                   // 枚举 → 掩码位 (已含位值)
bool      stateOccupied(OccState);                 // Occupied / Confirmed

struct VParams { double half_life = kVolatilityHalfLife; float enter = kVolatilityEnter; float exit = kVolatilityExit;
                 bool valid() const; };            // half_life 有限且 > 0; 0 <= exit < enter <= 1
struct VStep { float v; OccState state; bool volatile_flag; bool changed; };
// 任务书 5.1 的伪码。observed 只有 Empty / Occupied 合法; 其它、V 非法、参数非法 → changed = false, 原样返回。
//   old == Unknown: v = 0.5;  否则 changed = occupied(old) != occupied(now), v = clamp(r·v + (1−r)·changed), r = exp2(−1/H)
//   state: now == Empty → Empty; old ∈ {Occupied, Confirmed} → Confirmed; 否则 Occupied
//   volatile: v >= enter → true; v <= exit 且 consistent → false; 否则保持
VStep stepVolatility(uint8_t flags, float v, OccState observed, bool consistent, const VParams&);

enum class Eligibility : uint8_t { Dead = 0, Unmatchable = 1, Matchable = 2, Anchor = 3 };
// 任务书 5.2 的表: 存活 (W 有限, 0 < W <= 1, 无 kDead / kDrop) → 可匹配 (底图 W >= 64/255, 新点 W >= max(64/255, commit_min_w),
// isolate_volatile 时无 kVolatile) → 学习锚 (W >= anchor_min_w, V <= exit, 状态 Confirmed, 无 kVolatile, 无 conflict)。
Eligibility classify(uint8_t flags, float w, float v, float commit_min_w, float anchor_min_w,
                     const VParams&, bool isolate_volatile, bool conflict);
float anchorQ(float w, uint8_t flags, float v);    // 状态 Confirmed: w·(1−v)²; 其它 0
}
// map_model.h
inline bool mapPointMatchable(const VoxelMeta& m, float commit_min_w, bool isolate_volatile = false);   // classify(...) >= Matchable
```

测试（T06、T07 的递推部分；误差 1e−6 除非另注）：
- `FirstConclusionKeepsHalfAndSetsTheReference`：Unknown + 占据 → v 0.5、Occupied；Unknown + 空 → Empty。
- `EightSameStateComparisonsHalve`：首次占据后 8 次占据 → 0.25、Confirmed。
- `EightFlipsReachThreeQuarters`：8 次交替 → 0.75，末态是序列的最后一格。
- `ComplementarySequencesAgree`：00001111 与 11110000（首格是参照，后 7 格是比较）→ 都是 0.336625（容差 1e−5）、两者相差 ≤ 1e−6，末态相反。
- `ElevenSameStateComparisonsReach0_1928`（T07）：11 次同态 → 0.192776（容差 2e−5）。
- `ReviewIsNotAFlop`：Occupied → Confirmed 同态不计翻转（v 不变）。
- `HysteresisNeedsConsistencyToClear`：v ≥ 0.6 置位；v ≤ 0.2 且 consistent 才清除；v ≤ 0.2 但不一致保持。
- `InvalidInputChangesNothing`：v 非法、observed 为 Unknown/Confirmed、`half_life ≤ 0` → `changed == false`。
- `MapEligibility.*`：`BelowFloorOrCommitGateIsUnmatchable`（底图 56/255、kNovel 120/255 配 `commit_min_w` 128/255）；`VolatileIsIsolatedOnlyWhenAsked`；`AnchorNeedsConfirmedLowVAndAnchorWeight`（状态 Empty 永远不是锚）；`ConflictRemovesAnchorOnly`；`QIsWeightTimesOneMinusVSquared`。
- `map_model` 的 `mapPointMatchable(m, c, true)` 对 `kVolatile` 返回 false；`false` 时与以前相同。

### Task 2: 访问跟踪

- Create: `src/rosiwit_slam/include/algorithms/localization/maintainer/visit_tracker.h`、`src/rosiwit_slam/src/algorithms/localization/maintainer/visit_tracker.cpp`
- Test: `src/rosiwit_slam/test/test_working_map_visits.cpp`（新；自带 `main`）

**Interfaces（Produces）:**

```cpp
namespace visit_tracker {
constexpr double kBlockM = 5.0, kLeaveExtraM = 2.0, kLeaveOdomM = 2.0;
constexpr size_t kMaxOpenBlocks = 48, kMaxSurfacesPerBlock = 4096, kMinConclusionViews = 2;
using BlockKey = int64_t;                                   // floor(x / 5), floor(y / 5) 各 28 位打包
BlockKey blockOf(double x, double y);
struct SurfaceKey { int64_t voxel = 0; uint32_t sid = 0; struct Hash { size_t operator()(const SurfaceKey&) const; };
                     bool operator==(const SurfaceKey&) const; };
struct Conclusion { SurfaceKey surface; map_evidence::OccState observed; bool conflict; uint32_t support; };
struct ClosedBlock { BlockKey block; bool trusted_entry; std::vector<Conclusion> conclusions; };

class VisitTracker {                                        // 只在地图更新线程上使用; 不依赖 PCL
public:
    void configure(double learn_radius_m, double indep_min_trans_m);
    void restart(double x, double y);                       // 启动 / 跟踪中断恢复: 打开的访问丢弃, 记下位置
    void update(double x, double y);                        // 每个可信观测的位姿: 累计里程, 判离开
    std::vector<BlockKey> takeClosing();                    // 离开已证、等维护器核对水位后 close() 的块
    void noteObservation(double x, double y, uint32_t scan_seq);   // 位姿周围 R 内的块: 开访问或刷新 lastSeq
    uint32_t lastSeq(BlockKey) const;                       // 0 = 没打开
    ClosedBlock close(BlockKey);                            // 水位核对通过后调用; 之后这个块算已离开
    void add(BlockKey, const SurfaceKey&, bool hit, uint32_t unit_value, const Eigen::Vector2f& unit_pose);
    void discardOpen();                                     // 容量满 / 切图: 不产出结论
    size_t openBlocks() const;  size_t surfaces(BlockKey) const;  uint32_t dropped() const;
};
}
```

要点：
- 每个打开的访问记：`trusted_entry`、`last_seq`、`far_odom`（第一次超过 R + 2 m 时的里程，−1 表示没超过）、每表面一行 `{hit_first_pose, hit_indep, free_first_pose, free_indep}`。
- `trusted_entry`：块的上一次访问是被 `close()` 关掉的，或者 `restart` 时机器人在这个块的 R 之外（连续位移证明离开）。被 `discardOpen()` 丢过的块、`restart` 时机器人在它 R 之内的块 → 下一次访问 `trusted_entry = false`。
- `update`：对每个打开的块算位姿到块矩形的平面距离 d。`d > R + kLeaveExtraM`：`far_odom < 0` 就记下当前里程；里程 − `far_odom ≥ kLeaveOdomM` → 进 `closing`。`d ≤ R + kLeaveExtraM` → `far_odom = −1`。
- `add`：块没打开、或位姿到块的平面距离 > R → 忽略。这个单位对这一行是第一次见 → `indep` 保持，记 `first_pose`（没有的话）；`|unit_pose − first_pose| ≥ indep_min_trans` → `++indep`。块里跟踪的表面到上限后新表面不跟踪（计数）。
- `close` 的结论：`hit_indep ≥ 2 && free_indep ≥ 2` → conflict；`hit_indep ≥ 2` → Occupied；`free_indep ≥ 2` → Empty；其它不产出。

测试（`WorkingMapVisits.*`）：
- `ClosesOnlyAfterLeavingAndDrivingOn`：块内观测 → 走到 R + 2 m 之外 → 还没走够 2 m 不关 → 再走 2 m 关；中途回到 R + 2 m 以内重新计。
- `JitterDropsAndStillnessDoNotClose`：块边界来回、原地不动 1000 次 → 不关。
- `RestartInsideHasNoLeaveProof`：在块内 `restart` → 第一次访问 `trusted_entry == false`；在块外 `restart` 后开进去 → `true`。
- `DiscardedVisitIsNotAnEmptyConclusion`：`discardOpen` 不产出结论，下一次访问 `trusted_entry == false`。
- `CapacityIsBounded`：开 60 个块 → `openBlocks() <= 48`，`dropped() >= 12`。
- `ConclusionNeedsTwoIndependentUnits`：1 个单位 → 无结论；2 个单位同一位置 → 无；相距 2 m → Occupied。
- `OcclusionOnlyIsUnobserved`、`ToggleInsideOneVisitIsConflict`、`OneOccludedViewDoesNotVetoTwoTrusted`、`EvidenceOutOfRangeIsIgnored`（T07 的场景部分）。

### Task 3: 变化学习

- Create: `src/rosiwit_slam/include/algorithms/localization/maintainer/change_learning.h`、`src/.../maintainer/change_learning.cpp`
- Test: `src/rosiwit_slam/test/test_change_learning.cpp`（新；自带 `main`）

**Interfaces（Produces）:**

```cpp
namespace change_learning {
constexpr double kSameLayerM = 0.15;  constexpr size_t kMaxTombstones = 4096;
enum class Mode : uint8_t { Off = 0, Observe = 1, Apply = 2 };
bool parseMode(const std::string& s, Mode& out);            // off / observe / apply
struct SurfaceState { float v = 0.5f; map_evidence::OccState state = map_evidence::OccState::Unknown;
                      bool volatile_flag = false; bool conflict = false; };
class Learner {                                              // 只在地图更新线程上使用; 不依赖 PCL
public:
    void configure(Mode, const map_evidence::VParams&);
    Mode mode() const;  const map_evidence::VParams& params() const;
    void setMode(Mode);                                       // 变了就 clearTentative()
    // Off → false 且 io 不动; Observe → 结果写进旁算表 (io 不动), 有变化返回 true; Apply → 写进 io, 有变化返回 true。
    // 结论的 trusted_entry 为 false 时: io.state 已不是 Unknown → 跳过 (不改 V 和状态); Unknown → 建立参照。
    // conflict: 置 io.conflict (不改 V / 状态); 不矛盾的结论清掉 conflict。
    bool commit(const visit_tracker::SurfaceKey&, const visit_tracker::Conclusion&, bool trusted_entry, SurfaceState& io);
    SurfaceState view(const visit_tracker::SurfaceKey&, const SurfaceState& committed) const;   // Observe: 旁算优先
    void remember(const visit_tracker::SurfaceKey&, const SurfaceState&, const Eigen::Vector3f& rep);
    bool recall(int64_t voxel, const Eigen::Vector3f& rep, SurfaceState& out);   // 同体素且离旧代表点 <= 0.15 m; 取走即删
    void clearTombstones();  void clearTentative();
    struct Stats { Mode mode; uint32_t learned, volatile_n, conflicts, tombstones; bool tentative; };
    Stats stats() const;
};
}
```

测试（`ChangeLearning.*`）：`OffNeverChangesAnything`、`ObserveKeepsCommittedAndReportsTentative`、`ApplyWritesVStateAndFlag`、`SwitchingModeDiscardsTentative`、`UnprovenVisitSkipsHistoryButSetsTheReferenceForUnknown`、`ConflictClearsOnNextCleanConclusion`、`TombstoneIsInheritedOnlyByTheSameLayer`（0.10 m 继承，0.20 m 不继承且记录留着）、`TombstonesAreBounded`、`ParseMode`。

### Task 4: 维护器接线

- Modify: `src/rosiwit_slam/include/slam_core/i_map_maintainer.h`、`include/algorithms/localization/maintainer/overlay_map_maintainer.h`、`src/.../overlay_map_maintainer.cpp`、`include/slam_core/localization_stage_types.h`（`MaintainerConfig` 加 `volatility_mode`、`volatility_half_life`、`volatility_enter`、`volatility_exit`、`volatility_range`）
- Test: `src/rosiwit_slam/test/test_overlay_map_maintainer.cpp`

**Interfaces（Produces; `IMapMaintainer` 的虚函数，默认实现在括号里）:**

```cpp
struct EligibilityChange { uint64_t map_generation; int64_t voxel; uint32_t surface; Eigen::Vector3d point; float w; bool matchable; };
virtual void setVolatilityMode(change_learning::Mode) {}
virtual void noteTrackingInterrupted() {}                   // 置原子标志, 下一个观测到来时 m_visits.restart(pose)
virtual bool popEligibilityChanges(std::vector<EligibilityChange>& out) { out.clear(); return false; }
virtual void popOverlayErase(CloudType::Ptr& out) { out.reset(); }     // 资格下降的代表点, 自上次以来
virtual CloudType::Ptr filterUnmatchable(const CloudType::Ptr& cloud) const { return cloud; }
// 给目标写 w 和旁算通道, 并原地删掉不可匹配的点 (判死、跌破门限、apply 下被隔离的易变点)。
// q = anchorQ, anchor = 1 表示学习锚候选。返回 false = 没有维护器或没有通道 (调用方把 w 清空)。
virtual bool keepMatchable(CloudType::Ptr& cloud, std::vector<float>& w, std::vector<float>& q, std::vector<uint8_t>& anchor) const { w.clear(); return false; }
virtual change_learning::Learner::Stats volatilityStats() const { return {}; }
virtual std::shared_ptr<const DeadSet> unmatchableSnapshot() const { return nullptr; }   // 判死 ∪ 退出匹配 的体素键
```
删掉 `setCommitHook`（它在持有模型锁时被调用，设计决议 6.1 第 8 条不允许）。

要点：
- `MaintainerConfig` 新字段：`int volatility_mode = 0`（0 off / 1 observe / 2 apply）、`double volatility_half_life = 8.0`、`float volatility_enter = 0.6f`、`float volatility_exit = 0.2f`、`double volatility_range = 15.0`。
- 成员：`change_learning::Learner m_learn; visit_tracker::VisitTracker m_visits; std::atomic<bool> m_visit_interrupt{false}; std::vector<EligibilityChange> m_elig_pending; CloudType::Ptr m_pending_erase; std::shared_ptr<const DeadSet> m_excl_snap; bool m_excl_dirty;` 以及诊断计数。`UnitInfo` 加 `Eigen::Vector2f first_pose`。
- `promoteIfConfirmedLocked` 改名 `refreshEligibilityLocked(int64_t vk, PersistencyVoxel& v)`：`ok = mapPointMatchable(meta[pi], commit_min_w, mode == Apply) || (legacy && match_w_min <= 0)`；`ok != v.promoted` 时翻转，`++m_target_rev`，升格推 `m_pending_store`，降格推 `m_pending_erase`，两种都推 `m_elig_pending`。调用点：`addPoint`、`applyHits`、`applyFreeResults`、`killVoxelLocked`（之后一定不可匹配）、`setBaseMap` 只算初始值不发通知。
- 每个被接受的观测（`submitObservationLocked`，`shadow` 时不做）：`m_visit_interrupt.exchange(false)` 为真 → `m_visits.restart(pose)`；`m_visits.update(pose.x, pose.y)`；对 `takeClosing()` 里的每块，没有 `min_seq <= m_visits.lastSeq(b)` 的未封存单位才 `close`，结论逐条 `m_learn.commit`；apply 下有变化的表面写 `meta[pi].v` 与状态位 / `kVolatile`（掩码写），`++m_saverev`，再 `refreshEligibilityLocked`；`m_visits.noteObservation(pose.x, pose.y, seq)`。
- 封存单位（`applyFreeResults` 处的 `seal` 回调）：每条 `UnitResult` 的 Kind 是 Hit / Free 时 `m_visits.add(blockOf(代表点), {vk, sid}, kind == Hit, unit.value, 单位的 first_pose)`。
- `killVoxelLocked`：擦账本前，表面的状态不是 Unknown 时 `m_learn.remember({vk, sid}, stateOf(v), 代表点)`。`addPoint` 入账时 `m_learn.recall(vk, 新点)` 命中 → 继承 v，状态写成 Occupied（复核前不作锚），`kVolatile` 按 v 重算。
- `refreshDiagLocked`：同时发布 `m_excl_snap`（`m_dead_base` ∪ 所有 `!promoted` 的账本体素键），节奏与 `m_dead_snap` 相同。
- `overlayMetaOf`：w、v、状态位、`kVolatile` 都取 `meta[v.pi]`；`kNovel` 照旧，`kStatic` 按 w。
- `snapshotOverlayLocked` 不变；`unmatchableSnapshot` / `filterUnmatchable` 用 `m_excl_snap`。
- `setBaseMap`：清空访问、旁算表、已删位置记录、待发布通知；`promoted` 初值带 `isolate_volatile`。

测试（`OverlayVolatility.*`、`OverlayEligibility.*`；fixture 沿用 P2 的 `feed`）：
- T12 `DemotedWhenWeightDropsBelowTheGate`：kNovel 点 128/255（已升格）挨一张穿透票 → 120/255：`popEligibilityChanges` 一条 `matchable == false`，`targetRevision` 增，`popOverlayErase` 一个点，`filterUnmatchable` 剔掉它，`snapshotBaseModel` 里这个点 `w == 120/255` 且没有 `kDrop`（降格不是判死）。
- T12 `BasePointBelowFloorLeavesTheTarget`：底图 64/255 → 56/255 同上。
- T12 `PromotionAndDemotionAreEachAnnouncedOnce`：同一点回升到门限之上 → 恰好一条 `matchable == true`；再命中不重复。
- T12 `SaturatedWeightStillRecordsTheVisit`（apply）：W 已饱和的表面，一次可信的空访问后 `version().weight` 增、`anyChanged` 为真、W 不变、状态位变 Empty、`m_saverev` 增。
- T13 `RebirthInheritsVolatilityFromTheSameLayer`：判死后原位再现 → `meta` 的 v 等于旧值、状态 Occupied；偏 0.2 m 再现 → v 0.5、Unknown。
- T13 `MapSwitchClearsTombstonesVisitsAndPendingChanges`：换图后 `popEligibilityChanges` 为空、`volatilityStats().tombstones == 0`。
- `OffKeepsStoredVAndNeverLearns`：载入带 `kOccConfirmed | kVolatile`、v 0.25 的 U2 → 喂 20 帧 → `meta` 逐位不变、`unmatchableSnapshot` 不含它。
- `ObserveLeavesMetaAloneAndReportsTentative`：同样的输入，observe → `meta` 不变、`volatilityStats().tentative`、`learned > 0`、`keepMatchable` 仍保留它。
- `ApplyIsolatesVolatileAndPublishesIt`：apply → `kVolatile` 置位后 `filterUnmatchable` 剔掉、通知一条降格、`snapshotOverlayMeta` 的 flags 带 `kVolatile`。
- `TrackingInterruptedDiscardsOpenVisits`：`noteTrackingInterrupted` 后下一个观测不产出任何结论。
- `UnmatchableSnapshotIsSeparateFromDeadBase`：降格不判死的体素在 `unmatchableSnapshot` 里、不在 `deadBaseSnapshot` 里。
- 改写：`OverlayPromotion.CommittedPointReachesMatcherOnlyWhenConfirmed`、`MatchWMinZeroKeepsTheBaseFloor`、`RestartPathLoadsThroughTheSameGate` 从 `setCommitHook` 改读 `popEligibilityChanges`（期望的坐标和次数不变）；`OverlaySnapshot.MetaCarriesWeightAndFlags` 的注释更新。

### Task 5: 升降级双向传播

- Modify: `src/rosiwit_slam/include/slam_core/i_local_map_provider.h`、`include/algorithms/localization/local_map/keyframe_submap_provider.h`、`src/.../keyframe_submap_provider.cpp`、`include/algorithms/localization/localization_pipeline.h`、`src/.../localization_pipeline.cpp`、`include/slam_core/localization_stage_types.h`（`LocalMapConfig` 加 `bool isolate_volatile = false`）
- Test: `src/rosiwit_slam/test/test_slam_pipeline.cpp`、`test_w_channel.cpp`、`test_map_update_worker.cpp`

**Interfaces（Produces）:**
```cpp
// ILocalMapProvider
virtual void removeWorldPoint(float x, float y, float z, double voxel) {}      // KeyframeSubmapProvider: 命中的点 w 置 0
// LocalizationPipeline（私有）
void applyEligibilityChanges();            // 帧边界: 取空通知 → provider 增删点、store 的删除增量
```

要点：
- `KeyframeSubmapProvider::getLocalMap` 跳过 `w <= 0` 的点（以前不过滤）；`buildFromMapFallback` 用 `mapPointMatchable(meta, commit_min_w, m_cfg.isolate_volatile)`。
- 流水线删掉两处 `setCommitHook` lambda。`applyEligibilityChanges()` 在 `onLidar` 读 `maint_rev` 之前调用：`m_map_gen` 不符的通知丢弃；升格 → `m_local_map->addWorldPoint`（持 `m_local_map_mu`）；降格 → `m_local_map->removeWorldPoint` + 追加到 `m_store_erase`（新成员，与 `m_store_delta` 同一把锁、同样在帧尾交给 `m_store->erase`）。store 的插入仍走 `popOverlayDelta` → Lifelong 任务。
- 建目标的每条路：`buildAnchoredTarget` 用 `keepMatchable`（`annotateCloudWithW` + `filterDeadBaseWithW` 不再在这里调用）；`buildJointTarget`、`tryBoundedRecovery`、`checkSubmapPriorConsistency` 用 `filterUnmatchable`；纯底图探测的 `job.dead` 改拍 `unmatchableSnapshot()`。
- 重定位器：Lifelong 分支里 `snapshotOverlay()` 的结果先过 `filterUnmatchable` 再 `updateEnvironment`。
- 后台建好的目标只在 `m_spare_rev == maint_rev` 时交接，否则丢弃并 `m_target_retry = true`。
- `buildStoreFromWorkingMap`、`replayConfirmedCommits`、`setMap`/`setMapData` 里 provider 的 `isolate_volatile` 取 `m_maintainer->volatilityStats().mode == Apply`。
- `resetMapTrackingState` 清 `m_store_erase`。
- `noteTrackingInterrupted()` 的调用点：`onLidar` 里状态从非定位态变成定位态的那一帧；回滚生效处。

测试：
- `test_w_channel.cpp` `WChannel.RemovedWorldPointLeavesTheLocalMap`：`addWorldPoint` → 在；`removeWorldPoint` → 不在，其余点的 w 下标不错位。
- `test_slam_pipeline.cpp`（`LocalizationTestAccess` 友元）：
  - T12 `DemotionReachesEveryTargetAndPromotionRestoresItOnce`：关键帧注入模式的小模型，驱动 `onMapUpdateJob` 让一个提交点降格 → 不调 `applyEligibilityChanges` 时 `buildAnchoredTarget` 已不含它（有效性过滤），调了之后 provider 的 `getLocalMap` 也不含；再升格 → provider 里恰好一份、`buildAnchoredTarget` 含一份、`applyTargetToMatcher` 后 `w.size() == target->size()`。
  - T12 `RestartMatchesTheOnlineEligibility`：上面那份图落盘再载入 → `buildAnchoredTarget` 的点集与在线的相同（apply 模式带一个 `kVolatile` 点的版本也做一遍）。
  - `BackgroundTargetIsSwappedOnlyAtTheSameRevision`：`m_spare_rev` 落后于 `targetRevision()` 时不交接、`m_target_retry` 为真。
  - `ProbeJobUsesTheUnmatchableSnapshot`：降格的底图点不在 `fitness_base` 的目标里。
  - `RelocalizerEnvironmentExcludesUnmatchablePoints`（扩 `verifyEnvironmentRefresh`）。
  - `StoreErasesDemotedPoints`（`local_map: radius_submap`）：降格后帧尾 `m_store->queryRadius` 不含它。
- `test_map_update_worker.cpp`：`OverlayMaintainerLockFreeViews.*` 不变（它们用 `filterDeadBase`）；加一条 `ReadersDoNotWaitForMainLock` 的同款，读 `unmatchableSnapshot` 与 `filterUnmatchable`。

### Task 6: 存盘带完整 meta，V 单独变化可保存

- Modify: `src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp`（`requestWorkingMapSave` 不改；`mapSaveWorker` 的栅格导出不改）
- Test: `src/rosiwit_slam/test/test_slam_pipeline.cpp`、`test_overlay_map_maintainer.cpp`

要点：
- 保存触发靠 `m_saverev`：apply 下 V / 状态位 / `kVolatile` 每变一次 `++`（Task 4 已经做）。`killVoxelLocked` 也 `++m_saverev`（判死改变了要写出的点集，以前漏了）。
- 落盘线程、分片标注、`snapshotOverlayMeta` 的结构不变：底图点的 v 和状态位随 `snapshotBaseModel` 整条拷贝，新提交点的随 `overlayMetaOf`。

测试：
- `OverlaySnapshot.OverlayMetaCarriesVolatilityAndState`（替换 `MetaCarriesWeightAndFlags` 里 v 的断言）：apply 下学到的表面 `snapshotOverlayMeta` 的 `v`、`kOccStateMask`、`kVolatile` 与 `meta[pi]` 逐位相同。
- T12 `SlamPipeline.SaveCarriesVolatilityAndRestartMatches`：apply 模式，落盘后读回的 `v`、`flags` 与 `m_model` 逐点相同；只变 V 的一轮（W 饱和）之后 `requestWorkingMapSave` 返回真。
- T13 `SaveFailureKeepsTheVolatileChangePending`：模拟写入失败（目录不存在）→ 修好后同一版本可重试，读回带 V。
- 既有 `WorkingMapSaveKeepsOverlayFlags`（off）期望不变。

### Task 7: 配置、诊断、Q 通道

- Modify: `src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp`（`localization.maintainer` 读取段、`[quality]` 行、`debugStatsJson`）、`include/slam_core/localization_stage_types.h`（`MatchResult` 加 `q_support`、`stable_coverage`）、`include/algorithms/localization/registration_metrics.h` 与 `src/.../registration_metrics.cpp`、`include/slam_core/i_scan_matcher.h`、`src/.../matcher/gicp_matcher.cpp` 与头文件
- Test: `src/rosiwit_slam/test/test_slam_pipeline.cpp`、`test_w_channel.cpp`

**Interfaces（Produces）:**
```cpp
struct TargetQual { std::vector<float> q; std::vector<uint8_t> anchor; };     // registration_metrics.h; 与 w 同下标, 不参与配准
struct CoverageStats { ... double q_support = -1.0; double stable_coverage = -1.0; };   // 没有已学习的点 / 没有通道 → −1
CloudType::Ptr buildAnchoredTarget(const PoseStamped&, std::vector<float>* w, TargetQual* qual);
void applyTargetToMatcher(IScanMatcher&, const CloudType::Ptr&, const std::vector<float>& w, const TargetQual& qual);
// IScanMatcher
virtual void setTargetVoxelized(const CloudType::Ptr&, const std::vector<float>& w, const TargetQual& qual) { setTargetVoxelized(target, w); }
// GicpMatcher 覆写上面这个, 存 m_target_qual; evaluateCoverage 多收 const TargetQual*
// MatchResult
double q_support = -1.0; double stable_coverage = -1.0;
```

要点：
- 配置（接在 `persistency_unit` 之后）：`volatility_mode` 字符串（`parseMode`；未识别 → 报错回落 `off`）；`volatility_half_life`（有限且 > 0）；`volatility_enter`、`volatility_exit`（0 ≤ exit < enter ≤ 1）；`volatility_range`（有限且 > 0）。每个键单独校验，拒绝时打 `[maintainer] 配置被拒绝, 使用默认值: localization.maintainer.<键>=<值> (原因)`。读完调 `m_maintainer->setVolatilityMode` 与 `configure`（`VParams`、半径、`view_min_trans`）。
- `[quality]` 行末尾加 `vol=<off|observe|apply> learned=<n> volatile=<n> conflict=<n> visits=<open>/<closed> tomb=<n> q_sup=<x|n/a> stab_cov=<x|n/a>`；observe 下前四个数后面加 `(旁算)`。
- `debugStatsJson`：`match` 里加 `q_support`、`stable_coverage`（未知为 `null`）；`memory.maintainer` 里嵌入 `volatility{mode, tentative, learned, volatile, conflicts, visits_open, visits_closed, visits_dropped, tombstones, range_m}`。
- `Q` 只旁算：`evaluateCoverage` 里 `q_support = Σq(内点) / Σq(全部)`，`stable_coverage = #(内点且目标是学习锚) / 参与评估的扫描点数`；`Σq == 0` 或通道缺失 → 都是 −1。

测试：
- `test_w_channel.cpp` `WChannel.CoverageReportsQAndStableCoverage`（传 q/anchor：给定值；不传：−1；全是未学习的点：−1）。
- `test_slam_pipeline.cpp` `VolatilityConfigIsReadPerKey`：四个键各写合法值 → `volatilityStats()` 与 `MaintainerConfig` 对应；`volatility_half_life: 0`、`volatility_enter: 0.1`（小于 exit）、`volatility_mode: sometimes`、`volatility_range: -1` 各自回落到默认且其余键照常；`MatchResult` 在关键帧注入模式下 `q_support` 不是 −1（有已学习的点时）。
- `[quality]` 行与 JSON 的字段由 `test_localization_debug_state` 风格的字符串断言钉住（`debugStatsJson` 含 `"q_support":`）。

### Task 8: 接口层与文档

- Modify: `ros1_ws/src/rosiwit_slam_ros1/config/default.yaml`（5 个键，每个三行注释：含义、取值范围、默认）、`ros1_ws/src/rosiwit_slam_ros1/CMakeLists.txt`（登记 `test_working_map_visits`、`test_change_learning`）
- Modify: `docs/dev/slam-working-map-wv-upgrade.md`（续写 P3 一节：行为变化、配置、诊断、回退——V 的部分 `volatility_mode: off`，升降级传播没有开关只能还原提交、未覆盖路径、T06/T07/T12/T13 状态、验证记录）
- 不改：ROS2 `default.yaml`（代码默认 off）、`slam/info`（消息是外部包的，7 个字段不变）。

### Task 9: 统一测试

- 构建：核心 `wv_test.sh test_map_evidence test_working_map_visits test_change_learning test_map_model test_w_channel test_overlay_map_maintainer test_map_update_worker test_slam_pipeline test_working_map_io test_localization_debug_state`；ROS1 `ros1_wm_test.sh test_working_map_visits test_change_learning test_working_map_save test_fitness_base_background test_slam_pipeline test_overlay_map_maintainer test_w_channel`；ROS2 `ros2_wv.sh all`（接口层没改，只确认编译）。
- 失败集中修；修完跑核心全量 `wv_suite.sh` + `p1_decouple_check.sh`（后台），与 P0 基线的 10 个未通过比对。
- 提交顺序：Task 1～3（纯模块 + 测试）→ Task 4（维护器）→ Task 5～7（流水线、Q 通道、配置）→ Task 8（配置文件、文档、CMake 登记）。

---

## Review Focus

计划里点了名、但没有哪个任务的测试覆盖、最可能伤到使用者的五类输入（每条在归属任务里补了用例）：

1. **机器人一直在同一片区域里巡逻，从不离开某个块** → V 永远不变，诊断里能看到这个块一直开着；内存有上限，不会无限长。→ Task 2 `ClosesOnlyAfterLeavingAndDrivingOn`、`CapacityIsBounded`；Task 4 `OffKeepsStoredVAndNeverLearns`。
2. **配置里写错一个 `volatility_*` 键**（半衰期 0、进 0.1 出 0.2、模式拼错） → 只有那个键回落到默认并报错，其余键和整个地图维护照常。→ Task 7 `VolatilityConfigIsReadPerKey`。
3. **上次用 apply 跑过、文件里已经有 `kVolatile` 的点，这次配置改成 off** → off 不隔离这些点，也不把文件里的标志清掉（下次 apply 还认）。→ Task 4 `OffKeepsStoredVAndNeverLearns`、Task 6 `SaveCarriesVolatilityAndRestartMatches`。
4. **跟踪丢失后重定位到另一个位置** → 打开的访问丢弃而不是当作空闲；恢复处所在的块要等一次可信离开才开始比较，不让一次假锁给一片墙记上“空”。→ Task 2 `RestartInsideHasNoLeaveProof`、Task 4 `TrackingInterruptedDiscardsOpenVisits`。
5. **学习半径之外的结构**（大仓库的远端） → 永远没有访问证据，V 保持未知，不当锚，也不报错。→ Task 2 `EvidenceOutOfRangeIsIgnored`、Task 3 `UnprovenVisitSkipsHistoryButSetsTheReferenceForUnknown`。
