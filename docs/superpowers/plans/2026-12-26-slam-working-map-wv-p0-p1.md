# 定位工作图 W/V：P0 基线与 P1 单位、格式 实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task（本会话内逐任务实施，先写失败测试再改实现）. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 把工作图的 W 在内存、配置、回调、匹配输入和文件里统一成 0～1，把 `map.overlay.pcd` 升级到 U2，并证明归一化前后旧算法的每一个决策都相同。

**Architecture:** 新增一个不依赖 PCL 的证据内核 `map_evidence.h`，255 格整数运算只存在于其中；W 的刻度在 `VoxelMeta.w` 上一次性翻转，所有读 W 的模块在同一个提交里跟着换；文件读写模块 `working_map_io` 独自负责识别三代格式并写 U2；配置的单位换算只有一个纯函数，核心解析和 ROS1 的配置合并都调用它。

**Tech Stack:** C++17、PCL、yaml-cpp、GTest。核心在 WSL `Ubuntu-22.04` 独立构建；ROS1 在 WSL `Ubuntu-18.04`（melodic）用 catkin 构建。

**Spec:** `docs/superpowers/specs/2026-12-26-slam-working-map-wv-design.md`；
算法与验收依据 `docs/dev/slam-working-map-wv-implementation.md` 第 1～3 节、第 6 节 D1～D4 与 D7～D10、第 7.1 节 T01～T05。

**批次说明:** 本计划只覆盖 P0 和 P1。P2、P3、P4 各自在开工前另写一份计划，这样后面的计划建立在前一批真实的代码上。

## Global Constraints

- W 的公开刻度是 0～1；255 格整数运算只存在于 `include/slam_core/map_evidence.h` 和旧格式适配代码里（任务书 2.2）。
- 命名数值：`64/255`、`128/255`、`16/255`、`8/255`（出厂满票）、`1/255`（类默认满票）。
- `128/255` 连扣 16 次 `8/255` 必须精确归零；`255/255` 需要 32 次。
- P1 只改表示，不改决策。除任务书列明的修复外，归一化前后升格、拒绝、删除序列一致。
- 不新增行为：`target_w_min` 仍然只读不用；`persistency_unit` 键缺失仍落到 `session`。
- 配置校验不过时只拒绝那一个键，它回落到代码默认值并报错指出键名；程序继续运行。
- 核心里不出现 ROS 头文件、类型和参数读取。同一功能只有一处实现。
- 调试点云 `slam/debug/overlay_map` 的 intensity 继续输出 0～255 刻度的 W；日志里的 W 用 0～1。
- 不通过 intensity 把 W 传给在线模块。
- 旧格式样本用独立写入夹具，不用生产 writer 自产的文件冒充。
- `default.yaml` 里每个可调参数只出现一次，关键参数写三行注释（当前值、实测依据、调大调小的后果）。
- 一个缺陷一个提交，提交信息写现象、根因、改动、验证；提交信息里不要有双引号。
- 本地 `master` 提交，不推送，不开 worktree，不部署；不动未跟踪的任务书。
- 新增测试文件后要重新配置 CMake（通配是配置期生效）。
- melodic 的 gtest 1.8 不支持 `--gtest_brief`。PCL 1.8 的 `PointXYZINormal` 必须逐字段赋值。

**命令简写**（在 PowerShell 里执行，输出用 `2>$null | Select-String -NotMatch 'localhost|N/e|CategoryInfo|FullyQualified|^\s*$|^\+|~~~' | ForEach-Object { $_.Line }` 过滤）：

- `CT(t...)`＝`wsl -d Ubuntu-22.04 -- bash /mnt/c/Users/mqjeh/AppData/Local/Temp/opencode/core_test.sh t...`（构建并运行核心测试目标，失败时非零退出）
- `RECFG`＝`wsl -d Ubuntu-22.04 -- cmake -S /mnt/e/rosiwit_ws/src/rosiwit_slam -B /mnt/e/rosiwit_ws/src/rosiwit_slam/build`
- `SUITE`＝`wsl -d Ubuntu-22.04 -- bash -lc "bash /mnt/c/Users/mqjeh/AppData/Local/Temp/opencode/core_suite.sh"`（核心全量，日志在 `core_suite.log`）
- `ROS1WM`＝`wsl -d Ubuntu-18.04 -- bash -lc "sed -i 's/\r$//' /mnt/c/Users/mqjeh/AppData/Local/Temp/opencode/ros1_wm_test.sh; bash /mnt/c/Users/mqjeh/AppData/Local/Temp/opencode/ros1_wm_test.sh"`（ROS1 库加三个工作图相关 gtest）

## Review Focus

以下是任务书隐含、但逐条对照后没有现成用例覆盖的五种情况。每一条都把测试补到拥有对应代码的任务里。

1. 现场覆盖文件带着旧刻度的 W 值（例如 `persistency_hit_gain: 8`），叠在写成新单位的出厂默认上。期望：按现场那一层自己的单位换算一次，不能被当成 8.0。→ 任务 8 `SiteConfigWeightUnits.LegacySiteLayerIsConvertedBeforeMerge`
2. 旧工作图里的 W 是 128.5 这样的非整数。期望：纯读写不取整；第一次正票仍按旧规则截断成 136。→ 任务 5 `WorkingMapIoU2.L1NonIntegerWeightIsNotRoundedByRoundTrip`、任务 1 `MapEvidence.LegacyNonIntegerWeightKeepsOldVoteRules`
3. 工作图文件是程序认不出的版本。期望：拒绝加载、报出路径和原因、文件一个字节都不变，也不拿原图把它覆盖掉。→ 任务 6 `WorkingMapFileProtection.RejectedFileIsNeverOverwritten`
4. 现场按 0～255 给调试点云配色。期望：归一化后这个话题的数值范围不变。→ 任务 4 `OverlayDebugScale.WeightedXICarriesLegacyScale`
5. 仿真配置里显式写的 `persistency_hit_gain: 1` 和 `persistency_anchor: 1`。期望：含义仍是 1/255。→ 任务 3 `MapWeightConfig.LegacyExplicitOneIsOneTick`、任务 8 对 `simulation.yaml` 的断言 `SiteConfigWeightUnits.SimulationKeepsExplicitOneMeaning`

---

## P0 基线

### Task 0.1: 记录基线

**Files:**
- Create: `docs/dev/slam-working-map-wv-baseline.md`

**Interfaces:**
- Produces: 后续每个批次回归时比对的基准：既有测试结果、环境缺项、等价性的证明方法。

- [ ] **Step 1: 跑核心全量套件和 ROS1 基线**

Run: `SUITE`，然后 `ROS1WM`
Expected: 得到每个目标的通过或失败结果。已知情况：全量 68 个目标里 10 个不是通过，其中 3 个是既有失败（`test_ceres_backend`、`test_grid_map_generator`、`test_gicp_localization` 的一个用例），7 个在这棵独立构建树里缺 Sophus 头文件编不过。

- [ ] **Step 2: 写基线记录**

`docs/dev/slam-working-map-wv-baseline.md` 包含四部分：

1. 环境：核心与 ROS1 的构建方式；WSL 的 Ubuntu-24.04 里没有 ROS2 也没有 Docker，ROS2 编译不了。
2. 核心套件结果表：目标总数、通过数、失败目标逐个列出并注明属于既有失败还是环境缺项。
3. ROS1 结果：库编译、`test_working_map_save`、`test_fitness_base_background`、`test_map_switch_rules` 的结果。
4. 基线夹具与等价性证明方法：仓库里没有旧格式工作图和录包包，夹具只能合成；等价性靠四件事证明——T01 的穷举、既有维护器用例按格数重新表述后期望值不变、任务 0.2 的黄金用例、流水线与 ROS1 的端到端保存用例。

- [ ] **Step 3: Commit**

```bash
git add docs/dev/slam-working-map-wv-baseline.md
git commit -m "docs(slam): 工作图 W/V 升级的 P0 基线记录"
```

### Task 0.2: 旧格式夹具与黄金用例

**Files:**
- Create: `src/rosiwit_slam/test/legacy_working_map_fixture.h`
- Modify: `src/rosiwit_slam/test/test_working_map_io.cpp`, `src/rosiwit_slam/test/test_overlay_map_maintainer.cpp`

**Interfaces:**
- Produces（任务 5、6、9 使用）:
  - `namespace legacy_wm_fixture`，`struct Pt { float x, y, z, intensity, nx, ny, nz, curvature, w = 0.0f, v = 0.5f; std::uint8_t flags = 0, wm_version = 2; }`
  - `struct Field { const char* name; std::uint8_t type; std::uint8_t size; }`，`type` 用 PCL 的类型码（7＝FLOAT32，2＝UINT8）
  - `kL0`、`kL1`、`kU2`：三代格式的字段表。`kL0`＝x、y、z、intensity、normal_x、normal_y、normal_z、curvature（全 FLOAT32）；`kL1`＝`kL0` 加 w（FLOAT32）、flags（UINT8）；`kU2`＝`kL1` 加 v（FLOAT32）、wm_version（UINT8）
  - `void writeRaw(const std::string& path, const std::vector<Field>& fields, const std::vector<Pt>& pts)`：手写二进制 PCD 头，再逐点按字段顺序写小端原始字节；点里没有的字段写 0。不依赖生产代码

- [ ] **Step 1: 写夹具头文件并让旧程序读它**

`writeRaw` 的头部固定写出 `FIELDS`、`SIZE`、`TYPE`、`COUNT`、`WIDTH`、`HEIGHT`、`VIEWPOINT 0 0 0 1 0 0 0`、`POINTS`、`DATA binary`。

- [ ] **Step 2: 写用例，记录旧程序对夹具的读法**

在 `test_working_map_io.cpp` 增加：

```cpp
TEST(WorkingMapIoFixtures, L0ReadByOldLoader) {
    // intensity = {0, 1, 128}, 其余字段取不同值便于核对
    // 期望: info.legacy == true; meta.w == {0, 1, 128}; 点的 intensity 全为 0
}
TEST(WorkingMapIoFixtures, L1ReadByOldLoader) {
    // w = {1, 255}, flags = {kNovel, 0}, intensity = 77, normal = (0, 0, 1), curvature = 0.25
    // 期望: info.legacy == false; meta.w == {1, 255}; flags 原样; intensity == 77; 法向和曲率原样
}
```

在 `test_overlay_map_maintainer.cpp` 增加：

```cpp
TEST(OverlayWUnits, LegacyNonIntegerWeightFirstHitTruncates) {
    // 用 kL1 夹具写一个 w = 128.5 的点, MapModel::load 后 setBaseEmbeddedWeights(true), setBaseMap
    // 一次命中后: EXPECT_EQ(m.persistencyAt(p), 136)   // 旧规则 int(128.5) + 8
}
```

- [ ] **Step 3: 运行**

Run: `CT(test_working_map_io test_overlay_map_maintainer)`
Expected: PASS。这两个夹具用例在旧程序下通过，说明夹具写法与旧程序认的格式一致。

- [ ] **Step 4: Commit**

```bash
git add src/rosiwit_slam/test/legacy_working_map_fixture.h src/rosiwit_slam/test/test_working_map_io.cpp src/rosiwit_slam/test/test_overlay_map_maintainer.cpp
git commit -m "test(slam): 独立写入的工作图旧格式夹具与旧程序读法黄金用例"
```

---

## P1 单位与格式

### Task 1: 证据内核

**Files:**
- Create: `src/rosiwit_slam/include/slam_core/map_evidence.h`, `src/rosiwit_slam/test/test_map_evidence.cpp`
- Modify: `ros1_ws/src/rosiwit_slam_ros1/CMakeLists.txt`（核心测试的通配登记列表）

**Interfaces:**
- Produces（后续所有任务使用）: `namespace rosiwit_slam::map_evidence`

```cpp
constexpr int   kMaxTicks = 255;
constexpr float kTickUnit = 1.0f / 255.0f;
constexpr float kMaxW     = 1.0f;
constexpr float kBaseMatchFloor     = 64.0f  / 255.0f;   // 旧 64
constexpr float kDefaultBaseW       = 128.0f / 255.0f;   // 旧 base_voxel_w 默认
constexpr float kDefaultAnchorW     = 128.0f / 255.0f;   // 旧 persistency_anchor 默认
constexpr float kDefaultMatchWMin   = 128.0f / 255.0f;   // 旧 match_w_min 默认
constexpr float kDefaultTargetWMin  = 16.0f  / 255.0f;   // 旧 target_w_min 默认
constexpr float kOneTickGain        = 1.0f   / 255.0f;   // 无配置时的满票
constexpr float kStaticMarkW        = 128.0f / 255.0f;   // kStatic 标记线, 此前写死的 128
constexpr float kLegacyScale        = 255.0f;            // 仅用于调试点云的对外刻度

bool  isUnitW(float w);                 // 有限且 0 <= w <= 1
float ticksToW(int ticks);              // clamp(ticks, 0, 255) / 255
int   wToTicks(float w);                // isUnitW 时 lround(double(w) * 255), 否则 -1
int   gainTicks(double gain01);         // lround(gain01 * 255); 非有限或 <= 0 返回 0
int   stepTicks(double x, double sigma, int gain_ticks); // 现 evidenceStep 原样搬入
float applyHit(float w, int step_ticks);   // 正票
float applyFree(float w, int step_ticks);  // 负票
bool  passesGate(float w, double threshold01);
```

`applyHit` 与 `applyFree` 的规则：`w` 不是合法的 0～1 值，或步长为 0，原样返回；`w×255` 离整数在 `1e-3` 格以内时走整数格（命中 `min(255, 格数+步长)`，穿透 `max(0, 格数-步长)`）；否则是旧图里的非整数 W，沿用旧规则——命中 `min(255, int(w×255)+步长)`，穿透 `w×255-步长`，小于等于 0 归零。这个头文件不包含 PCL、Eigen、yaml-cpp。

- [ ] **Step 1: 写失败测试**

`test/test_map_evidence.cpp`：

```cpp
TEST(MapEvidence, EveryTickAndStepRestoresTheInteger) {          // T01
    // t = 0..255, s = -8..8 共 256x17 组: want = clamp(t + s, 0, 255)
    // s >= 0 用 applyHit(ticksToW(t), s), s < 0 用 applyFree(ticksToW(t), -s)
    // EXPECT_EQ(wToTicks(结果), want)
}
TEST(MapEvidence, GatesSitOnBothSidesOfTheOldNumbers) {          // T01
    // passesGate(63/255, kBaseMatchFloor) false;  (64/255, kBaseMatchFloor) true
    // passesGate(127/255, kDefaultAnchorW) false; (128/255, kDefaultAnchorW) true
    // passesGate(254/255, kMaxW) false;           (1.0f, kMaxW) true
}
TEST(MapEvidence, InvalidInputChangesNothing) {                  // T01
    // applyHit(NaN, 8) 仍是 NaN; applyHit(128/255, 0) 不变; applyFree(inf, 8) 仍是 inf
    // wToTicks(-0.1f) == -1; wToTicks(1.5f) == -1
}
TEST(MapEvidence, LateralDistanceGivesSixFourTwoOneZeroTicks) {  // T02
    // sigma_free = 0.05, gain 8: x = {0.02, 0.03, 0.04, 0.05, 0.058} -> {6, 4, 2, 1, 0}
    // x = 0 -> 8; x = 0.06 (= 1.2 sigma) -> 0
}
TEST(MapEvidence, FullVotesReachZeroInSixteenAndThirtyTwo) {     // T02
    // 从 128/255 每次穿透 8 格: 第 15 次后 > 0, 第 16 次后 == 0
    // 从 1.0f:        第 31 次后 > 0, 第 32 次后 == 0
}
TEST(MapEvidence, LegacyNonIntegerWeightKeepsOldVoteRules) {
    // applyHit(128.5f/255, 8) == 136/255
    // applyFree(128.5f/255, 8) == 120.5f/255 (EXPECT_FLOAT_EQ)
    // applyFree(4.5f/255, 8) == 0
}
TEST(MapEvidence, GainTicksRoundAndReject) {
    // gainTicks(8.0/255) == 8; gainTicks(1.0/255) == 1; gainTicks(1.0) == 255
    // gainTicks(0.0) == 0; gainTicks(NaN) == 0
}
```

- [ ] **Step 2: 确认失败**

Run: `RECFG`，然后 `CT(test_map_evidence)`
Expected: 构建失败，找不到 `slam_core/map_evidence.h`。

- [ ] **Step 3: 实现内核**

把 `overlay_map_maintainer.cpp` 里的 `evidenceStep`、`kEliteAlpha`、`kEliteBeta`、`kFullLogit` 原样搬到头文件，公式和取整次序不动。维护器暂时保留自己的副本，任务 4 再切换。

- [ ] **Step 4: 运行**

Run: `CT(test_map_evidence)`
Expected: 7 个用例全部 PASS。

- [ ] **Step 5: 在 ROS1 的构建里也登记这个测试**

把 `test_map_evidence` 加进 ROS1 `CMakeLists.txt` 里核心测试的通配登记列表，并加进 `ros1_wm_test.sh` 的目标列表（之后各任务都沿用它）。
Run: `ROS1WM`
Expected: 库编译通过，`test_map_evidence` 在 melodic 下 PASS。这同时证明新头文件能在 GCC 7 上编译。

- [ ] **Step 6: Commit**

```bash
git add src/rosiwit_slam/include/slam_core/map_evidence.h src/rosiwit_slam/test/test_map_evidence.cpp ros1_ws/src/rosiwit_slam_ros1/CMakeLists.txt
git commit -m "feat(slam): 工作图证据内核, 255 格与 0 到 1 的等价换算"
```

### Task 2: VoxelMeta 增加变化率与状态位

**Files:**
- Modify: `src/rosiwit_slam/include/slam_core/map_model.h`, `src/rosiwit_slam/test/test_map_model.cpp`

**Interfaces:**
- Produces: `VoxelMeta` 依次为 `float w = 0.0f; uint8_t flags = 0; float v = 0.5f;`，新增常量 `kOccStateMask = 0x30`、`kOccUnknown = 0x00`、`kOccEmpty = 0x10`、`kOccOccupied = 0x20`、`kOccConfirmed = 0x30`、`kVolatile = 0x40`。

- [ ] **Step 1: 写失败测试**

在 `test_map_model.cpp` 增加：

```cpp
TEST(MapModel, VoxelDefaultsAndAggregateOrder) {
    // VoxelMeta m; m.w == 0, m.flags == 0, m.v == 0.5
    // VoxelMeta a{0.5f, VoxelMeta::kNovel}; a.w == 0.5f, a.flags == kNovel, a.v == 0.5f
}
TEST(MapModel, CloneDownsampleSuppressCarryV) {
    // 两个 v 不同的点: clone 后相等; downsampleVoxel 保留首个点的 v; suppressNear 后下标仍对齐
}
```

- [ ] **Step 2: 确认失败**

Run: `CT(test_map_model)`
Expected: 构建失败，`VoxelMeta` 没有 `v`。

- [ ] **Step 3: 实现**

在 `flags` 之后追加 `v`，加状态位常量。`grep -rn "VoxelMeta{" src` 逐个确认聚合初始化的字段顺序没变（目前源码里没有带值的聚合初始化）。

- [ ] **Step 4: 运行**

Run: `CT(test_map_model test_working_map_io)`
Expected: PASS。

- [ ] **Step 5: Commit**

```bash
git add src/rosiwit_slam/include/slam_core/map_model.h src/rosiwit_slam/test/test_map_model.cpp
git commit -m "feat(slam): VoxelMeta 增加变化率 v 与占空状态位"
```

### Task 3: 配置的单位标识与校验

**Files:**
- Create: `src/rosiwit_slam/include/slam_core/map_weight_config.h`
- Modify: `src/rosiwit_slam/test/test_map_evidence.cpp`

**Interfaces:**
- Consumes: 任务 1 的 `map_evidence`。
- Produces（任务 4 的流水线解析、任务 8 的 ROS1 合并使用）:

```cpp
#ifndef YAML_CPP_DISABLED
namespace rosiwit_slam::map_weight_config {
// 把 localization.maintainer 这一层的 W 键换成 0～1：按它自己的 weight_scale（缺失按 legacy255），
// 再把 weight_scale 写成 unit。校验不过的键从节点里移除，返回 "键: 原因"。不抛异常。重复调用无变化。
std::vector<std::string> normalizeLayer(YAML::Node& maintainer);
}
#endif
```

处理的键：`weight_scale`、`base_voxel_w`、`persistency_anchor`、`match_w_min`、`persistency_hit_gain`、`target_w_min`。校验规则：

- `weight_scale` 只认 `unit` 和 `legacy255`。其他值：这一层的全部 W 键都拒绝，原因写 `weight_scale`。
- legacy255 的值除以 255。unit 的值原样使用，不再换算。
- 值必须有限且在 0～1，否则该键拒绝。
- `persistency_hit_gain` 换成格数：大于 0 但不足半格（< 0.5/255）拒绝；不是整格时照常生效，原因列表里记一条“实际生效 N/255 格”的提示（不移除键）。

- [ ] **Step 1: 写失败测试**

在 `test_map_evidence.cpp` 增加（用 `YAML::Load` 造节点）：

```cpp
TEST(MapWeightConfig, LegacyExplicitOneIsOneTick) {        // T03
    // {persistency_hit_gain: 1, persistency_anchor: 1} -> 1/255, 1/255; 无拒绝; weight_scale 变成 unit
}
TEST(MapWeightConfig, LegacyExplicitEightIsConverted) {    // T03
    // {persistency_hit_gain: 8} -> 8/255
}
TEST(MapWeightConfig, UnitExplicitOneIsNotConvertedTwice) { // T03
    // {weight_scale: unit, persistency_hit_gain: 1.0} -> 1.0
}
TEST(MapWeightConfig, UnitConflictIsRejectedPerKey) {
    // {weight_scale: unit, persistency_hit_gain: 8, base_voxel_w: 0.5}
    // hit_gain 被移除并报告; base_voxel_w 保持 0.5
}
TEST(MapWeightConfig, OutOfRangeAndNonFiniteAreRejected) {
    // -1、2、NaN、inf 各自被移除并报告
}
TEST(MapWeightConfig, UnknownUnitRejectsEveryWeightKey) {
    // {weight_scale: quarter, base_voxel_w: 128} -> base_voxel_w 被移除, 报告里含 weight_scale
}
TEST(MapWeightConfig, SubTickGainIsRejectedAndOffTickGainIsReported) {
    // 0.001 被拒绝; 0.005 生效且报告里含 1/255
}
TEST(MapWeightConfig, NonWeightKeysAreUntouchedAndCallIsIdempotent) {
    // max_rmse、write_min_fitness、radius 原样; 对已归一化的节点再调用一次, 返回空且值不变
}
```

- [ ] **Step 2: 确认失败**

Run: `CT(test_map_evidence)`
Expected: 构建失败，找不到 `map_weight_config.h`。如果测试目标找不到 yaml-cpp 的头文件，改为把这些断言挪到 `test_slam_pipeline.cpp`，通过 `loc.init(配置文件)` 后读 `loc.m_maintainer_cfg` 来验证。

- [ ] **Step 3: 实现**

头文件内联实现，只用 yaml-cpp 和 `map_evidence.h`。

- [ ] **Step 4: 运行**

Run: `CT(test_map_evidence)`
Expected: 全部 PASS。

- [ ] **Step 5: Commit**

```bash
git add src/rosiwit_slam/include/slam_core/map_weight_config.h src/rosiwit_slam/test/test_map_evidence.cpp
git commit -m "feat(slam): maintainer 配置的单位标识 weight_scale 与逐键校验"
```

### Task 4: 内存里的 W 换成 0～1

这一步是一次性的刻度翻转：`VoxelMeta.w` 的含义一变，所有读它的模块必须同时跟着变。测试先按新刻度重新表述，期望的格数一个都不改。

**Files:**
- Modify: `src/rosiwit_slam/include/slam_core/localization_stage_types.h`、`map_model.h`、`i_map_maintainer.h`
- Modify: `src/rosiwit_slam/src/algorithms/localization/maintainer/overlay_map_maintainer.{h,cpp}`、`src/algorithms/map_store/map_model.cpp`、`working_map_io.cpp`、`src/algorithms/localization/localization_pipeline.cpp`、`registration_metrics.cpp`、`local_map/keyframe_submap_provider.cpp`
- Modify tests: `test_overlay_map_maintainer.cpp`、`test_w_channel.cpp`、`test_map_model.cpp`、`test_map_update_worker.cpp`、`test_slam_pipeline.cpp`、`test_localization_debug_state.cpp`；ROS1 `test/test_working_map_save.cpp`

**Interfaces:**
- Consumes: 任务 1 的内核，任务 3 的 `map_weight_config::normalizeLayer`。
- Produces（任务 5～9 使用）:
  - `MaintainerConfig`：`double persistency_anchor = 128.0/255`、`double persistency_hit_gain = 1.0/255`、`double match_w_min = 128.0/255`、`double base_voxel_w = 128.0/255`、`double target_w_min = 16.0/255`
  - `LocalMapConfig::w_min`：`double`，默认 `64.0/255`
  - `mapPointMatchable(const VoxelMeta&, float commit_min_w)`：签名不变，两个量都是 0～1
  - `OverlayMapMaintainer`：`int persistencyTicksAt(const Eigen::Vector3d&) const`（格数，无记录返回 −1）和 `bool persistencyWAt(const Eigen::Vector3d&, float& w) const`，取代原 `persistencyAt`；提交钩子 `std::function<void(const Eigen::Vector3d&, float)>` 的 `w` 是 0～1
  - `working_map_io` 在本任务里只是临时适配：读没有版本字段的文件时 `w /= 255`，写时 `w *= 255`，让磁盘上的旧格式暂时不变。任务 5 换成正式的三代识别

- [ ] **Step 1: 先把测试按新刻度重新表述**

统一规则：期望值仍是格数，读取处换成 `map_evidence::wToTicks(...)` 或 `persistencyTicksAt`；配置赋值写成 `格数 * map_evidence::kTickUnit`；本来就是浮点比较的（如 `RestartPathLoadsThroughTheSameGate` 的 `ws[k]`）改成乘 `kTickUnit` 后用 `persistencyWAt` 比较。

- `test_overlay_map_maintainer.cpp`：`persistencyAt` 全部改名为 `persistencyTicksAt`；`testCfg`、`promoteCfg` 和各用例里的 `persistency_anchor`、`persistency_hit_gain`、`match_w_min`、`base_voxel_w` 改成乘 `kTickUnit`；`annotateCloudWithW`、`snapshotOverlayWeighted`、提交钩子里的 `w` 用 `wToTicks` 比较；任务书点名的三个用例（`SettledKeyframesAdvanceViewAndFrameVotes`、`VotesPerViewNotPerFrame`、`MatchWMinZeroKeepsImmediateCommit`）期望不变。
- `test_w_channel.cpp`：并行 W 数组的字面值（128、8、200、64、255、63、127、150、40、20）全部乘 `kTickUnit`；`w_support == 0.5` 不变。
- `test_map_model.cpp`：`{128, 64}`、`{128, 0}`、`{8, 64, 128}`、`{128.5, 12, 255}` 乘 `kTickUnit`。
- `test_slam_pipeline.cpp` 的 `WorkingMapRetryAndFloorIsolation`：`w >= 64`、`w < 128`、`w == 128` 改成格数比较；`mapPointMatchable(m, 128)` 的第二参数乘 `kTickUnit`。
- `test_localization_debug_state.cpp`：核对第 54、107 行附近与 W 有关的断言。断言的是调试点云的 intensity，期望值保持 0～255；断言的是 W 本身，按格数重新表述。
- ROS1 `test_working_map_save.cpp`：`w >= 1` 改成 `w >= 1.0f/255`。
- 新增守护用例 `OverlayDebugScale.WeightedXICarriesLegacyScale`（`test_overlay_map_maintainer.cpp`）：底图一点、`base_voxel_w = 128*kTickUnit`，`buildWeightedXI` 输出的 `intensity == 128.0f`；把账本里的 W 改成 `64*kTickUnit` 后输出 `64.0f`。

- [ ] **Step 2: 确认失败**

Run: `CT(test_overlay_map_maintainer test_w_channel test_map_model test_slam_pipeline)`
Expected: 构建失败（`persistencyTicksAt` 不存在、`double` 赋给 `int` 字段把配置截成 0）。

- [ ] **Step 3: 翻转源码**

- `localization_stage_types.h`：五个字段改成 `double` 且默认值归一化；`LocalMapConfig::w_min` 改成 `double 64.0/255`。
- `map_model.h`：删除 `kMapMatchFloorW`，`mapPointMatchable` 用 `kBaseMatchFloor`。
- `i_map_maintainer.h`：`annotateCloudWithW` 的默认实现填 `kDefaultBaseW`。
- `overlay_map_maintainer.cpp`：删除本地 `evidenceStep`；`configure()` 里算一次 `m_gain_ticks = cfg.persistency_hit_gain > 0 ? gainTicks(cfg.persistency_hit_gain) : 1`。
  - `voteHit`：`if (wOf(v) < kMaxW) { wRef(v) = applyHit(wOf(v), d); ++m_saverev; }`
  - `applyFreeVotes`：`wRef(v) = applyFree(wOf(v), d)`，随后 `!(wOf(v) > 0)` 判死
  - 升格门、`getOverlayLocked`：`!(wOf(v) >= match_w_min)`；`persistencyCoverageLocked`：`wOf >= anchor`。不再 `static_cast<int>`
  - 写死的 128 全部换成命名常量：`setBaseMap`、`annotateCloudWithW`、`annotateBaseWeightsRange`、`buildWeightedXI`、`persistencyCoverageLocked` 用 `kDefaultBaseW` 或 `kDefaultAnchorW`；`annotateBaseWeightsRange` 里判 `kStatic` 的 `w >= 128.0f` 换成 `kStaticMarkW`
  - `buildWeightedXI`：`q.intensity = w * kLegacyScale`（调试刻度）；`snapshotOverlayLocked` 不再把 W 写进 intensity（重定位器只投影 xyz）
  - `persistencyAt` 换成 `persistencyTicksAt` 和 `persistencyWAt`
- `map_model.cpp`：`toWeightedCloud` 的 intensity 乘 `kLegacyScale`。
- `working_map_io.cpp`：读和写各加一行临时换算（见 Interfaces）。
- `registration_metrics.cpp`：`tw >= 128.0f` 换成 `kDefaultAnchorW`。
- `keyframe_submap_provider.cpp`：`k.w.assign(n, 128.0f)` 换成 `kDefaultAnchorW`；`kMapMatchFloorW` 换成 `kBaseMatchFloor`；无模型时的 intensity 兜底乘 `kTickUnit`。
- `localization_pipeline.cpp`：
  - maintainer 节点先 `YAML::Clone`，调用 `normalizeLayer`，逐条 `warn("maintainer.<键> 被拒绝: <原因>, 使用默认值")`；五个 W 键改用 `getv<double>` 读；删除 `match_w_min > 255` 的告警（越界已被校验拒绝）；`persistency_unit` 的字面量默认 `"session"` 保持不动
  - 初始化时打印一行生效值（一次性日志）：`[maintainer] w unit=1 base_voxel_w=… persistency_anchor=… match_w_min=… persistency_hit_gain=… gain_ticks=… target_w_min=…`
  - `m_local_map_cfg.w_min = m_maintainer_cfg.match_w_min`（double 到 double）；`commit_min_w` 直接取 double
  - `seedFreshMap(MapModel&, double)`：`w = configured > 0 ? configured : kDefaultBaseW`，`flags = w >= kStaticMarkW ? kStatic : 0`
  - 保存合并里 `m.w >= 128.0f` 换成 `kStaticMarkW`
  - `getWorkingMapCloud` 与 `getWorkingMapCloudXI` 兜底分支的 `intensity = w` 乘 `kLegacyScale`

- [ ] **Step 4: 运行核心测试**

Run: `CT(test_overlay_map_maintainer test_w_channel test_map_model test_map_update_worker test_slam_pipeline test_localization_debug_state test_map_evidence)`
Expected: 全部 PASS，期望的格数与改动前逐个相同。

- [ ] **Step 5: 运行 ROS1**

Run: `ROS1WM`
Expected: 库编译通过，`test_working_map_save` PASS。

- [ ] **Step 6: 核对解耦检查**

Run: `git grep -nE "static_cast<int>\(wOf|>= 128\.0f|< 255\.0f|min\(255" -- src/rosiwit_slam/src src/rosiwit_slam/include`
Expected: 只剩 `map_evidence.h` 与 `working_map_io.cpp` 的临时适配。

- [ ] **Step 7: Commit**

```bash
git add src/rosiwit_slam ros1_ws/src/rosiwit_slam_ros1/test/test_working_map_save.cpp
git commit -m "refactor(slam): 工作图 W 的内存刻度换成 0 到 1, 决策按格数等价"
```

### Task 5: 文件格式 U2

**Files:**
- Modify: `src/rosiwit_slam/include/algorithms/map_store/working_map_io.h`、`src/rosiwit_slam/src/algorithms/map_store/working_map_io.cpp`、`map_model.{h,cpp}`
- Modify: `src/rosiwit_slam/test/test_working_map_io.cpp`、`test_map_model.cpp`

**Interfaces:**
- Consumes: 任务 0.2 的夹具，任务 1 的内核。
- Produces（任务 6、7、9 使用）:

```cpp
enum class WorkingMapFormat { IntensityWeight = 0, FloatW = 1, U2 = 2, Unsupported = 99 };
enum class WorkingMapStatus { Ok, NotFound, Unreadable, Unsupported, Invalid, Empty };
struct WorkingMapLoadResult {
    WorkingMapFormat format = WorkingMapFormat::Unsupported;
    WorkingMapStatus status = WorkingMapStatus::NotFound;
    bool needs_rewrite = false;        // 读入 L0 或 L1 成功: 下一个允许保存的时间点升级成 U2
    bool legacy = false;               // 兼容输出: format == IntensityWeight
    std::size_t points = 0;            // 文件里的点数
    std::size_t kept = 0;              // 剔除死亡记录后保留的点数
    std::size_t finite = 0;
    std::size_t bad_v = 0;             // V 非法、被置 0.5 的点数
    std::string detail;                // 失败时的字段或原因
};
bool loadWorkingMap(const std::string& path, CloudType& points, std::vector<VoxelMeta>& meta,
                    WorkingMapLoadResult* info = nullptr);
bool saveWorkingMap(const std::string& path, const CloudType& points,
                    const std::vector<VoxelMeta>& meta, std::string* error = nullptr);   // 只写 U2
bool MapModel::load(const std::string& path, WorkingMapLoadResult* info = nullptr);
bool MapModel::save(const std::string& path, std::string* error = nullptr);
```

识别规则（任务书 3.1）：

| 文件特征 | 结论 | W 的处理 |
| --- | --- | --- |
| 没有 `w`、`v`、`wm_version`，x、y、z、intensity 都是 FLOAT32 | L0 | `intensity / 255`，intensity 置 0，flags 0，v 0.5 |
| 有 FLOAT32 的 `w`，没有 `v` 和 `wm_version` | L1 | `w / 255`，反射率、法向、flags 原样，状态位和 `kVolatile` 清零，v 0.5 |
| 有 `w`、`v`、`wm_version`，类型分别是 FLOAT32、FLOAT32、UINT8，且每个点的版本都是 2 | U2 | 原样读取 |
| 其余：只带部分新字段、类型不符、版本不一致或未知 | 拒绝 | `Unsupported`，`detail` 写明问题 |

- 先查字段名、类型、COUNT，再分配解码类型。不按 W 的数值大小猜版本。
- U2 里 W 非有限或不在 0～1：整份文件 `Invalid`，不补种。
- U2 里 V 非有限或不在 0～1：这个点 v 置 0.5、状态位和 `kVolatile` 清零，`++bad_v`。
- 载入时剔除 `w <= 0`、带 `kDrop` 或 `kDead` 的记录，防止死点复活。剔除后为空返回 `Empty`。
- 保存：点数为空、点与 meta 数量不符、xyz 或 W 非法时拒绝并返回原因。文件不存在与读不了分开报。
- 删除任务 4 的临时换算。

- [ ] **Step 1: 写失败测试**

`test_working_map_io.cpp`（用任务 0.2 的夹具）：

```cpp
TEST(WorkingMapIoU2, L0OneBecomesOneTick) {                 // T04
    // kL0, intensity = {1, 255}: meta.w == {1/255, 1.0}; intensity 全 0; format == IntensityWeight;
    // needs_rewrite == true; legacy == true
}
TEST(WorkingMapIoU2, L1OneBecomesOneTickAndKeepsTheRest) {  // T04
    // kL1, w = 1, intensity = 77, normal = (0,0,1), flags = kNovel|kVolatile|kOccConfirmed:
    // meta.w == 1/255; intensity == 77; normal 原样; flags == kNovel (新增位清零); v == 0.5
}
TEST(WorkingMapIoU2, L1NonIntegerWeightIsNotRoundedByRoundTrip) {   // T04
    // kL1, w = 128.5: 读入 meta.w == 128.5f/255; 保存再读, 两次都相等
}
TEST(WorkingMapIoU2, U2FullWeightStaysFullAndRoundTrips) {   // T04
    // kU2, w = {1.0, 1.0}, v = {0.25, 0.75}, flags = {kNovel|kOccConfirmed|kVolatile, kStatic}:
    // 读入全部原样; format == U2; needs_rewrite == false
}
TEST(WorkingMapIoU2, ResavingDoesNotShrink) {
    // L1 -> 读 -> 存 -> 读 -> 存 -> 读: 三次的 w 逐点相等
}
TEST(WorkingMapIoU2, WrongFieldTypeIsRejected) {             // T05
    // 字段表把 w 写成 UINT8 (size 1): status == Unsupported, detail 含 w, 返回 false
}
TEST(WorkingMapIoU2, PartialNewFieldsAreRejected) {          // T05
    // 只有 v 没有 wm_version; 只有 wm_version 没有 v: 都是 Unsupported
}
TEST(WorkingMapIoU2, MixedOrUnknownVersionIsRejected) {      // T05
    // wm_version = {2, 2, 3}; 全为 1: 都是 Unsupported, detail 含 wm_version
}
TEST(WorkingMapIoU2, IllegalWeightRejectsTheWholeFile) {     // T05
    // kU2, w = {0.5, NaN}; 另一份 w = {0.5, 1.5}: status == Invalid, 返回 false, points 为空
}
TEST(WorkingMapIoU2, IllegalVIsALocalDowngrade) {            // T05
    // kU2, v = {NaN, 0.25, 2.0}, 第一个点带 kVolatile: 读入 v == {0.5, 0.25, 0.5}; bad_v == 2;
    // 第一个点没有 kVolatile; status == Ok
}
TEST(WorkingMapIoU2, DeadRecordsAreCulledOnLoad) {
    // kU2 五个点: 正常、w = 0、kDrop、kDead、kDrop: 保留 2 个; points == 5; kept == 2
}
TEST(WorkingMapIoU2, SaveRefusesEmptyMismatchedAndInvalid) { // T05
    // 空模型 -> false; meta 与点数不符 -> false; w = NaN -> false; 目标文件不存在
}
```

同时把任务 0.2 的两个夹具用例和原有三个用例改成新口径：`info.format` 代替 `info.legacy`，W 的期望值除以 255。

- [ ] **Step 2: 确认失败**

Run: `CT(test_working_map_io test_map_model test_slam_pipeline)`
Expected: 构建失败，`WorkingMapLoadResult` 没有 `format` 和 `needs_rewrite`。

- [ ] **Step 3: 实现**

`MapPointW` 增加 `float v` 和 `std::uint8_t wm_version`，注册点结构时追加这两个字段。解码前按字段表校验。L0 和 L1 的 `needs_rewrite = true`。

- [ ] **Step 4: 运行**

Run: `CT(test_working_map_io test_map_model test_slam_pipeline)`
Expected: 全部 PASS。

- [ ] **Step 5: Commit**

```bash
git add src/rosiwit_slam/include src/rosiwit_slam/src src/rosiwit_slam/test
git commit -m "feat(slam): 工作图文件格式 U2, 三代识别与非法文件保护"
```

### Task 6: 两条加载路径的保护

**Files:**
- Modify: `src/rosiwit_slam/include/algorithms/localization/localization_pipeline.h`, `src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp`
- Modify: `src/rosiwit_slam/test/test_slam_pipeline.cpp`

**Interfaces:**
- Consumes: 任务 5 的 `WorkingMapLoadResult`，任务 0.2 的夹具。
- Produces: 流水线成员 `std::atomic<bool> m_working_map_needs_rewrite{false}` 和 `std::atomic<bool> m_working_map_rejected{false}`。

行为：

- 工作图文件不存在：照旧从原图生成，但改成先写 `.tmp` 再改名。
- 文件在但被拒绝（`Unsupported`、`Invalid`、`Empty`、`Unreadable`）：报错写出路径和 `detail`；用原图在内存里播种做只读定位；不生成、不保存，`requestWorkingMapSave` 直接返回 false。
- 读入 L0 或 L1：`m_working_map_needs_rewrite` 置真；保存请求里“版本没变化就不存”的判断对它放行；成功保存后清掉。
- `setMap` 和 `setMapData` 走同一套逻辑。

- [ ] **Step 1: 写失败测试**

在 `test_slam_pipeline.cpp` 的 `LocalizationTestAccess` 里加静态 `verify*` 函数，再加对应用例：

```cpp
TEST(LocalizationPipeline, WorkingMapFileProtectionRejectedFileIsNeverOverwritten) {
    // 在 workingMapPath 放一份版本混用的 kU2 文件, 记下文件字节
    // setMapData 后: 定位仍可用 (模型来自传入的点云); m_working_map_rejected 为真
    // 驱动一次 requestWorkingMapSave(loc.m_next_save): 返回 false
    // 文件字节与之前完全相同
}
TEST(LocalizationPipeline, WorkingMapFileProtectionMissingFileIsGeneratedAtomically) {
    // 工作图不存在: setMapData 后文件存在, 读回 format == U2; 目录里没有 .tmp 残留
}
TEST(LocalizationPipeline, WorkingMapFileProtectionLegacyLoadIsRewrittenAsU2) {
    // 放一份 kL1 文件 (w = {128, 64}): setMapData 后 m_working_map_needs_rewrite 为真
    // 没有投任何票, 驱动保存: 返回 true; 新文件 format == U2, w == {128, 64} * kTickUnit
}
TEST(LocalizationPipeline, WorkingMapFileProtectionLegacyFileWithUnitConfigMatchesUnitFileWithLegacyConfig) {  // T03
    // 同一组点: (a) kL1 文件 w = 128 + weight_scale: unit, match_w_min: 0.5019607843137255
    //           (b) U2 文件 w = 128/255 + weight_scale: legacy255, match_w_min: 128
    // 两种配置下 buildStoreFromWorkingMap 保留的点数相同, m_local_map_cfg.w_min 相等
}
```

- [ ] **Step 2: 确认失败**

Run: `CT(test_slam_pipeline)`
Expected: 构建失败，找不到两个新成员。

- [ ] **Step 3: 实现**

`setMap` 和 `setMapData` 里把 `model->load(working_map, &legacy)` 换成带 `WorkingMapLoadResult` 的版本，按上面的行为分支。首次生成的 `wm->save(working_map)` 改成存到 `working_map + ".tmp"` 再 `std::rename`。`requestWorkingMapSave` 开头加 `m_working_map_rejected` 的判断，“没变化”的判断加 `m_working_map_needs_rewrite` 的放行；`mapSaveWorker` 成功后把标记清掉。

- [ ] **Step 4: 运行**

Run: `CT(test_slam_pipeline test_map_files)`
Expected: PASS。

- [ ] **Step 5: Commit**

```bash
git add src/rosiwit_slam/include/algorithms/localization/localization_pipeline.h src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp src/rosiwit_slam/test/test_slam_pipeline.cpp
git commit -m "fix(slam): 认不出的工作图不覆盖不重生成, 旧图首次加载后升级为 U2, 首次生成走临时文件"
```

### Task 7: 保存交接带完整元数据

**Files:**
- Modify: `src/rosiwit_slam/include/slam_core/i_map_maintainer.h`, `src/rosiwit_slam/include/algorithms/localization/maintainer/overlay_map_maintainer.h`, `src/rosiwit_slam/src/algorithms/localization/maintainer/overlay_map_maintainer.cpp`
- Modify: `src/rosiwit_slam/include/algorithms/localization/localization_pipeline.h`, `src/rosiwit_slam/src/algorithms/localization/localization_pipeline.cpp`
- Modify: `src/rosiwit_slam/test/test_overlay_map_maintainer.cpp`

**Interfaces:**
- Produces:
  - `IMapMaintainer::virtual void snapshotOverlayMeta(CloudType::Ptr& out, std::vector<VoxelMeta>& meta)`。默认实现调用 `snapshotOverlayWeighted` 后只填 `w`。
  - 流水线成员 `std::vector<VoxelMeta> m_save_overlay_meta` 取代 `m_save_overlay_w`。
  - `snapshotOverlayWeighted` 保留，但不再作为保存输入。

本任务里叠加层快照给出的 meta 与现在保存合并处写死的规则相同：`w` 取账本，`flags = kNovel`，`w >= kStaticMarkW` 时再加 `kStatic`，`v = 0.5`（账本要到 P3 才有 V）。保存后的文件内容不变。

- [ ] **Step 1: 写失败测试**

```cpp
TEST(OverlaySnapshot, MetaCarriesWeightAndFlags) {
    // 账本里一个 w = 136/255 的新点和 w = 8/255 的新点
    // snapshotOverlayMeta: 两个点的 w 相等; 前者 flags == kNovel|kStatic, 后者 flags == kNovel; v == 0.5
    // 与 snapshotOverlayWeighted 的 w 逐点一致
}
```

`test_slam_pipeline.cpp`：

```cpp
TEST(LocalizationPipeline, WorkingMapSaveKeepsOverlayFlags) {
    // 提交并升格一个新结构后保存, MapModel::load 读回: 该点 flags 含 kNovel 和 kStatic
}
```

- [ ] **Step 2: 确认失败**

Run: `CT(test_overlay_map_maintainer test_slam_pipeline)`
Expected: 构建失败，`snapshotOverlayMeta` 不存在。

- [ ] **Step 3: 实现**

`advanceSaveAnnotation` 的收尾改调 `snapshotOverlayMeta`；`mapSaveWorker` 的合并直接用 `m_save_overlay_meta[i]`，删掉从 W 重建 flags 的那段。

- [ ] **Step 4: 运行**

Run: `CT(test_overlay_map_maintainer test_slam_pipeline)`，然后 `ROS1WM`
Expected: PASS。`test_working_map_save` 连续三次落盘的用例仍通过。

- [ ] **Step 5: Commit**

```bash
git add src/rosiwit_slam/include src/rosiwit_slam/src src/rosiwit_slam/test
git commit -m "refactor(slam): 工作图保存交接携带完整元数据, 不再只靠 W 重建标志"
```

### Task 8: ROS1 配置与合并层

**Files:**
- Modify: `ros1_ws/src/rosiwit_slam_ros1/config/default.yaml`, `config/simulation.yaml`
- Modify: `ros1_ws/src/rosiwit_slam_ros1/src/engine/site_config.h`, `src/interface/assembly.cpp`, `src/interface/ros1_slam_interface.h`
- Modify: `ros1_ws/src/rosiwit_slam_ros1/test/test_site_config.cpp`

**Interfaces:**
- Consumes: 任务 3 的 `map_weight_config::normalizeLayer`。
- Produces: `loadEffectiveConfig` 在叠加重场文件之前，先对现场文件的 `localization.maintainer` 调用 `normalizeLayer`，被拒绝的键记入 `report.rejected`，前缀 `localization.maintainer.`。

- [ ] **Step 1: 写失败测试**

在 `test_site_config.cpp` 增加：

```cpp
TEST(SiteConfigWeightUnits, LegacySiteLayerIsConvertedBeforeMerge) {
    // 出厂: weight_scale: unit, persistency_hit_gain: 0.03137254901960784, match_w_min: 0.5019607843137255
    // 现场: {localization: {maintainer: {persistency_hit_gain: 8, match_w_min: 64}}}
    // 期望生效值: 8/255, 64/255; rejected 为空; weight_scale == unit
}
TEST(SiteConfigWeightUnits, InvalidSiteWeightIsRejectedAndFactoryKept) {
    // 现场: {weight_scale: unit, persistency_hit_gain: 8}: 该键保留出厂值, rejected 里含这个键
}
TEST(SiteConfigWeightUnits, SimulationKeepsExplicitOneMeaning) {  // Review Focus 5
    // 读 simulation.yaml: weight_scale == legacy255, persistency_hit_gain == 1, persistency_anchor == 1
}
```

- [ ] **Step 2: 确认失败**

把 `test_site_config` 加进 `ros1_wm_test.sh` 的目标列表，Run: `ROS1WM`
Expected: 前两个用例失败或构建失败；第三个在 `simulation.yaml` 改好之前失败。

- [ ] **Step 3: 实现与配置**

- `site_config.h`：现场节点改成可修改的副本，合并前调用 `normalizeLayer`。
- `default.yaml` 的 `localization.maintainer`：加 `weight_scale: unit`；五个 W 键换成 `0.5019607843137255`、`0.5019607843137255`、`0.5019607843137255`、`0.03137254901960784`、`0.06274509803921569`；每个键保留或补齐三行注释，注释里写出对应的格数；把“intensity = w”的过时注释改掉。
- `simulation.yaml`：显式写出 `weight_scale: legacy255`，注释说明这里的 1 表示 1/255；数值不动。
- `assembly.cpp`：删掉直接读 `persistency_anchor` 的那段；`ros1_slam_interface.h`：删掉 `overlay_anchor_`。

- [ ] **Step 4: 运行**

Run: `ROS1WM`
Expected: 库编译通过，四个 gtest 全部 PASS。`test_working_map_save.cpp` 和 `test_fitness_base_background.cpp` 里内嵌的 YAML（`base_voxel_w: 128`、没有 `weight_scale`）不用改，它们走 legacy255。

- [ ] **Step 5: Commit**

```bash
git add ros1_ws/src/rosiwit_slam_ros1/config ros1_ws/src/rosiwit_slam_ros1/src ros1_ws/src/rosiwit_slam_ros1/test/test_site_config.cpp
git commit -m "feat(ros1): maintainer 配置标明 W 的单位, 现场覆盖按层换算后合并"
```

### Task 9: 工具

**Files:**
- Modify: `ros1_ws/src/rosiwit_slam_ros1/src/tools/map_convert.cpp`, `ros1_ws/src/rosiwit_slam_ros1/test/test_convert.cpp`（先确认它测的是什么）
- Modify: `tools/wmap_diff.py`, `tools/bench/covcache_bench.cpp`

**Interfaces:**
- Consumes: 任务 5 的 `loadWorkingMap` 和 `saveWorkingMap`。
- Produces: `map_convert` 的退出码：0 成功；1 读不了或文件非法；2 用法错误；3 输入已经是 U2，不需要迁移。`--base` 的反射率回填只对 L0 生效。

- [ ] **Step 1: 改 `map_convert.cpp`**

删除它自带的点类型和字段注册，改调核心的 `loadWorkingMap` 和 `saveWorkingMap`。用法行保持 `--old/--out/--base/--leaf`。按 `info.format` 分支：L0 回填反射率后迁移；L1 直接迁移；U2 打印提示并以 3 退出；其余以 1 退出并打印 `detail`。

- [ ] **Step 2: 在离线副本上验证**

把任务 0.2 夹具生成的三份文件（L0、L1、U2）复制到临时目录。Run（Ubuntu-18.04）: 构建 `map_convert`，逐个运行。
Expected: L0 和 L1 生成 U2 文件，日志里的 w 的最小值、最大值在 0～1；U2 输入以 3 退出；版本混用的文件以 1 退出。用 `test_working_map_io` 同样的读法确认输出可读。

- [ ] **Step 3: 改两个仓库工具**

- `tools/wmap_diff.py`：按头部的 `FIELDS`、`SIZE`、`COUNT` 定位字段，W 从 `w` 取（L1 除以 255，U2 原样），没有 `w` 时从 `intensity` 取并除以 255；输出统一成格数。删除“点长必须是 32”的断言。
- `tools/bench/covcache_bench.cpp`：文件头注释写明它读的是反射率，L1 之后 intensity 不再是 W。

Run（Ubuntu-22.04）: `python3 tools/wmap_diff.py <L0> <L1>`、`<L1> <U2 输出>`
Expected: 正常输出差异，不抛异常。

- [ ] **Step 4: Commit**

```bash
git add ros1_ws/src/rosiwit_slam_ros1/src/tools/map_convert.cpp ros1_ws/src/rosiwit_slam_ros1/test/test_convert.cpp tools/wmap_diff.py tools/bench/covcache_bench.cpp
git commit -m "feat(slam): map_convert 复用核心编解码, wmap_diff 认三代工作图格式"
```

### Task 10: 文档与回归

**Files:**
- Modify: `docs/architecture/SCHEME_PERSISTENT_MAP.md`（参数表里 `persistency_hit_gain`、`persistency_anchor`、`match_w_min`、`base_voxel_w`、`target_w_min` 的单位与说明）
- Create: `docs/dev/slam-working-map-wv-upgrade.md`

- [ ] **Step 1: 写升级说明（P1 部分）**

章节：文件格式的三代识别表；配置的 `weight_scale` 与现场覆盖文件的换算；校验失败时的行为；调试点云仍是 0～255；工具变化；回退步骤（还原提交，并恢复升级前的工作图副本和配套配置，U2 文件不能交给旧程序读）；已知的未覆盖路径（ROS2 未编译，实车回放与设备性能未做）。

- [ ] **Step 2: 全量回归**

Run: `SUITE`，然后 `ROS1WM`
Expected: 与 P0 基线逐目标比对，不出现新的失败。既有失败和环境缺项的名单不变。

- [ ] **Step 3: 核对解耦检查**

Run: `git grep -nE "intensity\s*=\s*.*\.w\b|intensity\s*=\s*wOf" -- src/rosiwit_slam/src`
Expected: 只剩调试导出函数（`getWorkingMapCloud`、`getWorkingMapCloudXI` 兜底、`buildWeightedXI`、`toWeightedCloud`），且都乘了 `kLegacyScale`。

- [ ] **Step 4: Commit**

```bash
git add docs/architecture/SCHEME_PERSISTENT_MAP.md docs/dev/slam-working-map-wv-upgrade.md
git commit -m "docs(slam): 工作图 W 单位与 U2 格式的升级说明"
```

---

## 自查记录

- **任务书覆盖:** T01（任务 1）、T02 的数值部分（任务 1）、T03（任务 3、6、8）、T04（任务 5）、T05（任务 5、6）；D1（任务 2、4）、D2（任务 5、9）、D3（任务 3、4、8）、D4（任务 4）、D7 的单位部分（任务 4）、D8 的单位部分（任务 4）、D9 的完整读写部分（任务 7）、D10（任务 4、8）。
- **本计划有意不做的:**
  - “同一冻结版本的快照”（任务书 3.2 第 1 条的分块写时复制）与 V、状态的版本号放到 P3，因为它们只在 V 和状态可以独立变化后才有意义。
  - 局部图提供器的 intensity 兜底和 `setKeyframes` 的 128 占位在 P1 只做单位换算，不删除。删除属于 D7 的行为部分，放到 P2。
  - `wRef` 在点下标越界时静默丢写的问题放到 P2 的证据链里一起处理。
- **留给后面批次的:** P2 的证据链、访问与桥接，P3 的变化学习，P4 的大变化区。
