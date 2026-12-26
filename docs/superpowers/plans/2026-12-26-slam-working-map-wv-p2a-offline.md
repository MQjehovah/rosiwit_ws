# 定位工作图证据链：P2 前半（离线模块）实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task（本会话内逐任务实施，先写失败测试再改实现）. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 把 P2 要用的四个纯模块做出来并用合成数据验证——光束表、射线与表面分类、采集时的计票单位与按单位聚合、观测台账——不接入任何运行路径。

**Architecture:** 四个模块都是不依赖 ROS、配置结构和流水线的类型，各自有独立测试。`lidar_beams`（标准库 + Eigen）从整帧点算每束光的最近回波，并标出不可靠的束；`ray_surface` 判定一束光与代表点的关系（命中、穿透、遮挡、未知），只用光束到点的精确距离，没有采样步进；`view_voting` 在采集时按连续局部运动生成视角号，并把一个单位内的最强命中与最强穿透合成一个净结果；`obs_ledger` 给每帧扫描唯一身份，记录它的生命周期，给出丢弃回执与水位。维护器和流水线在 P2 后半才接线。

**Tech Stack:** C++17、Eigen、GTest。核心在 WSL `Ubuntu-22.04` 独立构建；ROS1 在 WSL `Ubuntu-18.04`（melodic）用 catkin 构建并登记新测试。

**Spec:** `docs/superpowers/specs/2026-12-26-slam-working-map-wv-design.md`（第 5.8、6、7、9 节）；
算法与验收依据 `docs/dev/slam-working-map-wv-implementation.md` 第 4 节、第 6 节 D5～D6、第 7 节的 P2 行与 T02（射线部分）、T08～T11；
射线规则细节 `docs/dev/slam-persistent-working-map-design.md` 第 4、5.2、6.2 节。

**批次说明:** 任务书的 P2 是“D4～D6，先离线对比射线与去重，再接入正式更新”。它改的是行为本身，涉及维护器、写图队列、会话子图和八千行流水线的结算与回滚，还要改三个旧测试。所以拆成两半：

- **前半（本计划）**：只新增文件和测试，不改任何现有函数。做完后给出离线对比的结果，这是一个检查点。
- **后半（检查点之后另写计划）**：把模块接进维护器的单一入口、队列、关键帧和流水线；改三个旧测试；加默认关的兼容开关。它建立在前半真实的代码上，所以到那时再写。

## Global Constraints

- **行为零变化。** 本计划不改任何现有函数的签名或逻辑，不新增 YAML 键。唯一改到的现有文件是 ROS1 的 `CMakeLists.txt`（登记新测试）。
- **新头文件不包含 PCL、ROS、配置结构、流水线和线程**（设计决议 6.1 第 1 条）。只依赖标准库和 Eigen。
- 射线分类沿用原参数：`σ_hit = 0.25 m`、`σ_free = 0.05 m`、回波保护带 `0.30 m`（任务书 4.3 第 3 条）。命中搜索上界是 `1.2σ_hit = 0.30 m`。
- 自由证据的近线条件：`d + 2·σ_perp < 1.2·σ_free = 0.06 m`。`σ_perp` 未标定为 0，与现有实现的 6 cm 近线容差等价（持久工作图设计 4.2）。
- 横距与票强度的对应（T02）：`0.02 / 0.03 / 0.04 / 0.05 / 0.058 m → 6 / 4 / 2 / 1 / 0 格`。0 格不扣。
- 视角：相对当前视角的参照位姿，位移 ≥ `2 m` 或旋转 ≥ `30°` 才进入新视角；阈值 ≤ 0 回落到 `0.2 m / 2°`（现有 `view_min_trans`、`view_min_rot_deg` 的语义）。
- 视角号只在采集时按采集顺序和连续局部运动生成；重锚、瞬移和切图不算运动（任务书 4.1、持久工作图设计 5.2）。
- 同一个单位内：可信同面命中优先，即使量化为 0 也阻止这个单位扣分；只聚合，不结算，所以结果不依赖帧内和单位内的处理顺序（任务书 4.3 第 5 条、W07）。
- 同一观测只记一次；丢弃要有回执；被丢弃且采集时受信的观测最多补交一次（任务书 4.2）。
- 票强度一律用 `rosiwit_slam::map_evidence::stepTicks`，不写第二份公式。
- 一个缺陷一个提交，提交信息写现象、根因、改动、验证；提交信息里不要有双引号。
- 在本地 `master` 提交；推送只在用户要求时做；不开 worktree；不动未跟踪的任务书。
- 新增测试文件后要重新配置 CMake（`test_*.cpp` 的通配在配置期生效）。核心源文件的通配带 `CONFIGURE_DEPENDS`，新增 `.cpp` 自动生效。
- melodic 的编译器是 GCC 7.5、gtest 1.8：不用 C++20 特性，不用 `--gtest_brief`。
- 临时脚本放在 `C:\Users\mqjeh\AppData\Local\Temp\opencode\`，不进仓库。

**命令简写**（在 PowerShell 里执行，输出用 `2>$null | Select-String -NotMatch 'localhost|N/e|CategoryInfo|FullyQualified|^\s*$|^\+|~~~' | ForEach-Object { $_.Line }` 过滤）：

- `CT(t...)`＝`wsl -d Ubuntu-22.04 -- bash -lc "bash /mnt/c/Users/mqjeh/AppData/Local/Temp/opencode/wv_test.sh t..."`（自动重新配置，增量构建并运行给定目标，失败时非零退出）
- `SUITE`＝`wsl -d Ubuntu-22.04 -- bash -lc "bash /mnt/c/Users/mqjeh/AppData/Local/Temp/opencode/wv_suite.sh"`（核心全量，日志在 `wv_suite.log.ctest`）
- `ROS1WM`＝`wsl -d Ubuntu-18.04 -- bash -lc "bash /mnt/c/Users/mqjeh/AppData/Local/Temp/opencode/ros1_wm_test.sh"`（ROS1 库加工作图相关的 gtest）

## 本计划做的裁定

下面几条任务书没有写死，是我按它的意图定的。实施前请确认。

1. **拆成前后两半**（见批次说明）。
2. **“按方向遮挡”在本批只产出标签。** 用遮挡标签过滤局部匹配目标（局部显隐）放到 P3：设计决议第 1 节的对应表把局部显隐归在 P3，而 5.2 节又把它写在 P2，两处不一致。过滤匹配目标会改变定位的输入，单独成批更稳妥。
3. **消息里没有线号时，光束只支持命中，不出自由证据。** 没有线号无法证明一个回波是首回波（任务书 4.3 第 1 条、持久工作图设计 4.1）。设备的点云消息带 `ring`（`cloud_utils.cpp:90-96` 的实测注释），不受影响；没有线号的雷达会因此不再清除已消失的结构。
4. **没有逐点时间时同样不出自由证据**，光心按帧末处理（任务书 4.3 第 1 条）。
5. **三个首版暂定值**：回波后方 `0.30 m` 横距内算被遮挡；同一端点附近深度差超过 `0.15 m`（体素的一半）算另一层表面；原地旋转产生的新视角，对同一个面要有 ≥ 15° 的新视线方向才算独立观测。它们都写成命名常量，P3 标定时再调。
6. **首版不做掠射检查。** 设计 4.2 的穿透条件里有“非掠射”，但工作图的点没有可靠的法向，无法判定。现有实现同样没有这项检查，靠多视角累计和既有的走廊、远墙用例约束（`CorridorApproachDoesNotErodeFarWall`、`OffsetWallIsNotEroded`）。代价：贴着墙面掠过的光束仍可能给出穿透票，与现在相同。

## Review Focus

以下是任务书隐含、但现有的用例都不覆盖的五种输入。每一条都把测试放到拥有对应代码的任务里。

1. 消息里没有 `ring` 字段。期望：每束光都能用于命中，但没有一束能出自由证据。→ 任务 1 `LidarBeams.NoRingFrameIsHitsOnly`
2. 最近回波落在自车遮罩或量程过滤里被删掉。期望：这束光整束作废，不能让后面的远点顶替成首回波。→ 任务 1 `LidarBeams.FilteredFirstReturnInvalidatesTheBeam`、任务 2 `RaySurface.FilteredBeamContributesNothing`
3. 同一束光的端点附近有两层表面（间距 < 0.30 m）。期望：只有端点所在的那一层得到命中。→ 任务 2 `RaySurface.HitGoesOnlyToTheNearestDepthLayer`
4. 驱动没有填逐点时间。期望：光心无法去畸变，不出自由证据，按帧末处理。→ 任务 1 `LidarBeams.MissingTimeDisablesCarving`、`LidarBeams.NoTimeBeamUsesTheEndOfFrame`
5. 原地来回旋转。期望：每次转 30° 是新视角，但对同一个面不是新的独立观测。→ 任务 4 `UnitSettlement.IndependentUnitNeedsBaselineOrNewBearing`

---

## 文件结构

| 模块 | 头文件 | 实现 | 测试 |
| --- | --- | --- | --- |
| 光束表 | `src/rosiwit_slam/include/slam_core/lidar_beams.h` | `src/rosiwit_slam/src/slam_core/lidar_beams.cpp` | `test/test_lidar_beams.cpp` |
| 射线与表面分类 | `src/rosiwit_slam/include/algorithms/localization/maintainer/ray_surface.h` | `src/rosiwit_slam/src/algorithms/localization/maintainer/ray_surface.cpp` | `test/test_ray_surface.cpp` |
| 计票单位与按单位聚合 | `src/rosiwit_slam/include/algorithms/localization/maintainer/view_voting.h` | `src/rosiwit_slam/src/algorithms/localization/maintainer/view_voting.cpp` | `test/test_view_voting.cpp`、`test/test_unit_settlement.cpp` |
| 观测台账 | `src/rosiwit_slam/include/algorithms/localization/maintainer/observation_ledger.h` | `src/rosiwit_slam/src/algorithms/localization/maintainer/observation_ledger.cpp` | `test/test_observation_ledger.cpp` |

依赖方向：`观测台账 → 计票单位`；`按单位聚合 → 射线分类`（只用到它的输出结构 `Relation`）。其余互不依赖。

---

### Task 1: 光束表

**Files:**
- Create: `src/rosiwit_slam/include/slam_core/lidar_beams.h`
- Create: `src/rosiwit_slam/src/slam_core/lidar_beams.cpp`
- Test: `src/rosiwit_slam/test/test_lidar_beams.cpp`

**Interfaces:**
- Consumes: `rosiwit_slam::map_evidence::stepTicks`（本任务不用，任务 2 用）。
- Produces（命名空间 `rosiwit_slam`，任务 2、P2 后半的接口层和维护器使用）:

```cpp
constexpr uint16_t kNoRing = 0xFFFF;

struct RawPoint {                 // 接口层在抽稀、过滤之前从整帧里取出的点
    float x = 0, y = 0, z = 0;    // 雷达系
    float t_ms = NAN;             // 采样时刻 (ms, 相对帧首); 未知为 NaN
    uint16_t ring = kNoRing;      // 线号; 消息没有线号为 kNoRing
};

enum BeamFlag : uint8_t {
    kBeamValid    = 0x01,   // 有最近回波, 可用于命中与遮挡判定
    kBeamCarve    = 0x02,   // 最近回波可靠 (有线号、有采样时间、未被过滤): 可出自由证据
    kBeamFiltered = 0x04,   // 最近回波被量程或自车过滤删掉: 这束光什么都不提供
    kBeamNoRing   = 0x08,   // 原因: 没有线号
    kBeamNoTime   = 0x10,   // 原因: 没有采样时间
};
inline bool beamHasEndpoint(uint8_t flags);   // flags & kBeamValid
inline bool beamCanCarve(uint8_t flags);      // flags & kBeamCarve

struct Beam {
    float x = 0, y = 0, z = 0;    // 最近回波, 雷达系
    float t_ms = NAN;
    uint16_t ring = kNoRing;
    uint8_t flags = 0;
};

struct BeamTable {
    std::vector<Beam> beams;     // 每束一行
    uint32_t raw_points = 0;     // 传入的点数
    uint32_t carveable = 0;      // beamCanCarve 的束数
};

// removed_by_filter: 这个点是否会被接口层的量程或自车过滤删掉 (不包含抽稀)。
BeamTable buildBeamTable(const RawPoint* pts, size_t n,
                         const std::function<bool(const RawPoint&)>& removed_by_filter);

struct BeamRay {                 // 一束光在帧末车体系里的射线
    Eigen::Vector3f origin = Eigen::Vector3f::Zero();   // 光心
    Eigen::Vector3f dir = Eigen::Vector3f::UnitX();     // 单位方向
    float range = 0.f;                                  // 光心到回波的距离
    uint8_t flags = 0;
};
struct BeamRays {
    std::vector<BeamRay> rays;
    uint32_t carveable = 0;
};

// at(alpha) 给出采样时刻 alpha ∈ [0,1] 处 雷达系(该时刻) → 帧末车体系 的变换, 与去畸变用同一套插值。
// 没有采样时间的束按 alpha = 1 处理。光心 = 同一个变换作用在 (0,0,0) 上。
using BeamPoseAt = std::function<Eigen::Isometry3d(double alpha)>;
BeamRays transformBeams(const BeamTable& table, double span_ms, const BeamPoseAt& at);

BeamRays toWorld(const BeamRays& rays, const Eigen::Matrix3d& rot, const Eigen::Vector3d& trans);
```

`buildBeamTable` 的规则:
1. 非有限点跳过。
2. 所有点都有线号时，按线号分桶，桶内按方位角 `atan2(y, x)` 升序排序；容差 `tol = clamp(0.5 × base, 1e-5, 0.035 rad)`，`base` 是桶内相邻方位角之差里大于 `1e-4 rad` 的那些的中位数（没有这样的差值时 `tol = 1e-5`）；相邻方位角之差 ≤ `tol` 的点归为一束，首尾相接处（跨越 ±π）同样处理；每束取三维距离最小的点作为最近回波。
3. 有任何一点没有线号时，整帧按无线号处理：每个有限点自成一束，带 `kBeamNoRing`。
4. 每束的标志：最近回波被过滤 → `kBeamFiltered`；否则 `kBeamValid`。在此之上，有线号、时间有限且未被过滤 → 再加 `kBeamCarve`；时间非有限 → 再加 `kBeamNoTime`。

- [ ] **Step 1: 写失败的测试** `src/rosiwit_slam/test/test_lidar_beams.cpp`

```cpp
#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <functional>
#include <vector>
#include <Eigen/Geometry>
#include "slam_core/lidar_beams.h"
using namespace rosiwit_slam;

namespace {
RawPoint pt(float x, float y, float z, float t, uint16_t ring) { RawPoint p; p.x = x; p.y = y; p.z = z; p.t_ms = t; p.ring = ring; return p; }
float rangeOf(const Beam& b) { return std::sqrt(b.x * b.x + b.y * b.y + b.z * b.z); }
const std::function<bool(const RawPoint&)> kKeepAll = [](const RawPoint&) { return false; };
}

// 同一条线、同一方位的两个回波只留近的那个。
TEST(LidarBeams, NearestReturnWinsWithinABeam) {
    const float a = 0.3f;
    const std::vector<RawPoint> pts = {
        pt(3.f * std::cos(a), 3.f * std::sin(a), 0.f, 10.f, 7),     // 近回波
        pt(8.f * std::cos(a), 8.f * std::sin(a), 0.f, 10.f, 7),     // 同一束的远回波
        pt(5.f, 0.f, 0.f, 20.f, 7)};                                 // 另一束
    const BeamTable t = buildBeamTable(pts.data(), pts.size(), kKeepAll);
    ASSERT_EQ(t.beams.size(), 2u);
    std::vector<float> r = {rangeOf(t.beams[0]), rangeOf(t.beams[1])};
    std::sort(r.begin(), r.end());
    EXPECT_FLOAT_EQ(r[0], 3.f);
    EXPECT_FLOAT_EQ(r[1], 5.f);
    EXPECT_EQ(t.raw_points, 3u);
    EXPECT_EQ(t.carveable, 2u);
}

// 最近回波被过滤删掉: 整束作废, 远处的第二个回波不能顶替成首回波。
TEST(LidarBeams, FilteredFirstReturnInvalidatesTheBeam) {
    const std::vector<RawPoint> pts = {pt(3.f, 0.f, 0.f, 10.f, 7), pt(8.f, 0.f, 0.f, 10.f, 7), pt(5.f, 1.f, 0.f, 10.f, 7)};
    const auto removed = [](const RawPoint& p) { return std::sqrt(p.x * p.x + p.y * p.y) < 4.f; };
    const BeamTable t = buildBeamTable(pts.data(), pts.size(), removed);
    ASSERT_EQ(t.beams.size(), 2u);
    const Beam& dead = t.beams[0].y == 0.f ? t.beams[0] : t.beams[1];
    EXPECT_FLOAT_EQ(rangeOf(dead), 3.f);            // 记的仍是近回波
    EXPECT_FALSE(beamHasEndpoint(dead.flags));
    EXPECT_FALSE(beamCanCarve(dead.flags));
    EXPECT_TRUE(dead.flags & kBeamFiltered);
    EXPECT_EQ(t.carveable, 1u);                      // 只有 (5,1) 那束可雕刻
}

TEST(LidarBeams, NoRingFrameIsHitsOnly) {
    const std::vector<RawPoint> pts = {pt(3.f, 0.f, 0.f, 10.f, kNoRing), pt(0.f, 4.f, 0.f, 20.f, kNoRing)};
    const BeamTable t = buildBeamTable(pts.data(), pts.size(), kKeepAll);
    ASSERT_EQ(t.beams.size(), 2u);
    for (const auto& b : t.beams) {
        EXPECT_TRUE(beamHasEndpoint(b.flags));
        EXPECT_TRUE(b.flags & kBeamNoRing);
        EXPECT_FALSE(beamCanCarve(b.flags));
    }
    EXPECT_EQ(t.carveable, 0u);
}

TEST(LidarBeams, MissingTimeDisablesCarving) {
    const std::vector<RawPoint> pts = {pt(3.f, 0.f, 0.f, NAN, 7)};
    const BeamTable t = buildBeamTable(pts.data(), pts.size(), kKeepAll);
    ASSERT_EQ(t.beams.size(), 1u);
    EXPECT_TRUE(beamHasEndpoint(t.beams[0].flags));
    EXPECT_TRUE(t.beams[0].flags & kBeamNoTime);
    EXPECT_FALSE(beamCanCarve(t.beams[0].flags));
}

TEST(LidarBeams, RingAndTimeMakeTheBeamCarveable) {
    const std::vector<RawPoint> pts = {pt(3.f, 0.f, 0.f, 10.f, 7)};
    const BeamTable t = buildBeamTable(pts.data(), pts.size(), kKeepAll);
    EXPECT_TRUE(beamCanCarve(t.beams[0].flags));
    EXPECT_EQ(t.carveable, 1u);
}

// 跨越 ±π 的两个回波属于同一束。
TEST(LidarBeams, RingWraparoundIsOneBeam) {
    std::vector<RawPoint> pts;
    const double step = 2.0 * M_PI / 360.0;
    for (int k = 0; k < 360; ++k) {
        const double az = -M_PI + k * step;
        pts.push_back(pt(5.f * float(std::cos(az)), 5.f * float(std::sin(az)), 0.f, float(k), 3));
    }
    pts.push_back(pt(-9.f, 0.f, 0.f, 0.f, 3));       // 与第一束同方位的远回波
    const BeamTable t = buildBeamTable(pts.data(), pts.size(), kKeepAll);
    ASSERT_EQ(t.beams.size(), 360u);
    for (const auto& b : t.beams) EXPECT_FLOAT_EQ(rangeOf(b), 5.f);
}

// 光心 = 同一个变换作用在 (0,0,0) 上; 端点与扫描点走同一条路; 范围在刚体变换下不变。
TEST(LidarBeams, TransformKeepsRangeAndPutsOriginOnTheSensorPath) {
    const std::vector<RawPoint> pts = {pt(3.f, 4.f, 0.f, 50.f, 0)};
    const BeamTable t = buildBeamTable(pts.data(), pts.size(), kKeepAll);
    const BeamPoseAt at = [](double alpha) {             // 雷达每帧沿 x 移动 0.5 m
        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.translation() = Eigen::Vector3d(0.5 * alpha, 0.0, 0.0);
        return T;
    };
    const BeamRays r = transformBeams(t, 100.0, at);
    ASSERT_EQ(r.rays.size(), 1u);
    EXPECT_NEAR(r.rays[0].origin.x(), 0.25, 1e-6);
    EXPECT_NEAR(r.rays[0].dir.x(), 0.6, 1e-6);
    EXPECT_NEAR(r.rays[0].dir.y(), 0.8, 1e-6);
    EXPECT_NEAR(r.rays[0].range, 5.0, 1e-5);
    EXPECT_NEAR((r.rays[0].origin + r.rays[0].range * r.rays[0].dir).x(), 3.25, 1e-5);
}

TEST(LidarBeams, NoTimeBeamUsesTheEndOfFrame) {
    const std::vector<RawPoint> pts = {pt(3.f, 0.f, 0.f, NAN, 0)};
    const BeamTable t = buildBeamTable(pts.data(), pts.size(), kKeepAll);
    int calls = 0;
    const BeamPoseAt at = [&calls](double alpha) {
        ++calls;
        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.translation() = Eigen::Vector3d(alpha, 0.0, 0.0);
        return T;
    };
    const BeamRays r = transformBeams(t, 100.0, at);
    EXPECT_EQ(calls, 1);
    EXPECT_NEAR(r.rays[0].origin.x(), 1.0, 1e-6);
    EXPECT_FLOAT_EQ(r.rays[0].range, 3.f);
}

TEST(LidarBeams, ToWorldAppliesThePose) {
    BeamRays b;
    BeamRay ray;
    ray.origin = Eigen::Vector3f(0.25f, 0.f, 0.f);
    ray.dir = Eigen::Vector3f(0.6f, 0.8f, 0.f);
    ray.range = 5.f;
    b.rays.push_back(ray);
    const BeamRays w = toWorld(b, Eigen::Matrix3d(Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ())), Eigen::Vector3d(10.0, 0.0, 0.0));
    EXPECT_NEAR(w.rays[0].dir.x(), -0.8, 1e-6);
    EXPECT_NEAR(w.rays[0].dir.y(), 0.6, 1e-6);
    EXPECT_NEAR(w.rays[0].origin.x(), 10.0, 1e-6);
    EXPECT_NEAR(w.rays[0].origin.y(), 0.25, 1e-6);
    EXPECT_FLOAT_EQ(w.rays[0].range, 5.f);
}

// 合成帧上的耗时 (x86, WSL; 不代表设备)。只防退化成平方级。
TEST(LidarBeams, BuildTimeOnSyntheticFrames) {
    std::vector<RawPoint> pts;
    for (int ring = 0; ring < 32; ++ring)
        for (int k = 0; k < 1800; ++k) {
            const double az = 2.0 * M_PI * k / 1800.0;
            pts.push_back(pt(12.f * float(std::cos(az)), 12.f * float(std::sin(az)), 0.3f * float(ring), float(k % 100), uint16_t(ring)));
        }
    const auto t0 = std::chrono::steady_clock::now();
    const BeamTable t = buildBeamTable(pts.data(), pts.size(), kKeepAll);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    std::cout << "[beams] " << pts.size() << " points, " << t.beams.size() << " beams: " << ms << " ms" << std::endl;
    EXPECT_EQ(t.beams.size(), pts.size());
    EXPECT_LT(ms, 300.0);
}
```

- [ ] **Step 2: 运行，确认编译失败** — `CT(test_lidar_beams)`；Expected: `fatal error: slam_core/lidar_beams.h: No such file or directory`
- [ ] **Step 3: 实现** `lidar_beams.h` 与 `lidar_beams.cpp`，签名按 Interfaces，规则按上面的四条。`transformBeams` 对每束取 `alpha = clamp(t_ms / span_ms, 0, 1)`（时间非有限取 1），`T = at(alpha)`，`origin = T·(0,0,0)`，`end = T·(x,y,z)`，`range = |end − origin|`，`dir = (end − origin) / range`；`range` 非有限或 ≤ 0 的束 `flags &= ~kBeamValid`。`toWorld` 对每束 `origin ← rot·origin + trans`，`dir ← rot·dir`，`range` 不变。
- [ ] **Step 4: 运行，确认通过** — `CT(test_lidar_beams)`；Expected: `[  PASSED  ] 10 tests.`，并记下 `[beams]` 那一行
- [ ] **Step 5: 提交** `git add src/rosiwit_slam/include/slam_core/lidar_beams.h src/rosiwit_slam/src/slam_core/lidar_beams.cpp src/rosiwit_slam/test/test_lidar_beams.cpp`；`git commit -m "feat(slam): 光束表, 从整帧点取每束光的最近回波并标出不可靠的束"`

---

### Task 2: 射线与表面分类

**Files:**
- Create: `src/rosiwit_slam/include/algorithms/localization/maintainer/ray_surface.h`
- Create: `src/rosiwit_slam/src/algorithms/localization/maintainer/ray_surface.cpp`
- Test: `src/rosiwit_slam/test/test_ray_surface.cpp`

**Interfaces:**
- Consumes: 任务 1 的 `BeamRay`、`beamCanCarve`、`kBeamFiltered`；`map_evidence::stepTicks(double x, double sigma, int gain_ticks)`。
- Produces（命名空间 `rosiwit_slam::ray_surface`，任务 4 和 P2 后半的维护器使用）:

```cpp
struct Params {
    double sigma_hit = 0.25;      // m
    double sigma_free = 0.05;     // m
    double end_guard = 0.30;      // m: 回波前后的保护带
    double sigma_perp = 0.0;      // m: 横向不确定度, 未标定为 0
    double layer_gap = 0.15;      // m: 端点附近超过这个深度差算另一层表面
    double occlusion_tol = 0.30;  // m: 回波后方多少横距内算被这束光遮挡
    int gain_ticks = 8;
};

enum class Label : uint8_t { None = 0, Hit, Free, Occluded, Unknown };

struct Relation {
    Label label = Label::None;
    float lateral = 0.f;    // 横距 d (m)
    float along = 0.f;      // 投影 s (m)
    int ticks = 0;          // 命中或穿透的票强度 (格); 其余为 0
};

struct Stats {
    uint32_t beams = 0, carveable = 0, candidates = 0;
    uint32_t hit = 0, free = 0, occluded = 0, unknown = 0;
};

// 一束光对一组候选代表点的判定 (射线与候选在同一坐标系)。返回与 candidates 等长的结果。
std::vector<Relation> classifyBeam(const BeamRay& ray,
                                   const std::vector<Eigen::Vector3f>& candidates,
                                   const Params& p, Stats* stats = nullptr);
```

`classifyBeam` 对每个候选点 `q` 的规则（`v = q − origin`，`s = v·dir`，`d = |v − s·dir|`，`Δ = range − s`，`e = origin + range·dir`）:
1. 射线的 `range` 非有限或 ≤ 0，或束带 `kBeamFiltered`：全部 `None`。
2. `s ≤ 0`（在传感器后方）：`None`。
3. `|Δ| ≤ end_guard`：若 `|e − q| ≤ 1.2·sigma_hit`，记为命中候选，`ticks = stepTicks(|e − q|, sigma_hit, gain_ticks)`；否则 `Unknown`。
4. `Δ > end_guard`（在回波之前）：只有 `beamCanCarve` 的束且 `d + 2·sigma_perp < 1.2·sigma_free` 时才算穿透，`ticks = stepTicks(d, sigma_free, gain_ticks)`；`ticks > 0` 给 `Free`，`ticks == 0` 给 `None`（0 格不扣）。不满足近线条件给 `None`。
5. `Δ < −end_guard`（在回波之后）：`d ≤ occlusion_tol` 给 `Occluded`，否则 `None`。
6. 命中候选里只有端点所在的那一层得 `Hit`：`|Δ| ≤ layer_gap` 的候选构成端点层。端点层非空时，端点层给 `Hit`（`ticks` 可为 0），其余命中候选改成 `Unknown`（隔着前表面不给后表面加票）；端点层为空时（只有离端点较远的候选），全部命中候选给 `Hit`。

- [ ] **Step 1: 写失败的测试** `src/rosiwit_slam/test/test_ray_surface.cpp`

```cpp
#include <gtest/gtest.h>
#include <cmath>
#include <vector>
#include <Eigen/Core>
#include "slam_core/lidar_beams.h"
#include "algorithms/localization/maintainer/ray_surface.h"
using namespace rosiwit_slam;
using namespace rosiwit_slam::ray_surface;

namespace {
using V3f = Eigen::Vector3f;
BeamRay ray(float range, uint8_t flags = kBeamValid | kBeamCarve) {   // 光心在原点, 沿 +x
    BeamRay r;
    r.range = range;
    r.flags = flags;
    return r;
}
Relation one(const BeamRay& r, const V3f& q) {
    return classifyBeam(r, {q}, Params{}).front();
}
}

// T02 的射线部分。
TEST(RaySurface, LateralDistanceGivesSixFourTwoOneZeroTicks) {
    const double d[] = {0.02, 0.03, 0.04, 0.05, 0.058};
    const int want[] = {6, 4, 2, 1, 0};
    for (int i = 0; i < 5; ++i) {
        const Relation r = one(ray(5.f), V3f(3.f, float(d[i]), 0.f));
        EXPECT_NEAR(r.lateral, d[i], 1e-6) << "d=" << d[i];
        EXPECT_EQ(r.ticks, want[i]) << "d=" << d[i];
        EXPECT_EQ(r.label, want[i] > 0 ? Label::Free : Label::None) << "d=" << d[i];
    }
    EXPECT_EQ(one(ray(5.f), V3f(3.f, 0.07f, 0.f)).label, Label::None);   // 离线太远: 不是证据
}

// T09 第一例: 3 m 的货挡住 8 m 的墙。
TEST(RaySurface, PointBehindTheReturnIsOccludedNotFree) {
    const Relation pallet = one(ray(3.f), V3f(3.f, 0.f, 0.f));
    const Relation wall = one(ray(3.f), V3f(8.f, 0.f, 0.f));
    EXPECT_EQ(pallet.label, Label::Hit);
    EXPECT_EQ(pallet.ticks, 8);
    EXPECT_EQ(wall.label, Label::Occluded);
    EXPECT_EQ(wall.ticks, 0);
    // 货搬走, 首回波变成 8 m
    const Relation oldPallet = one(ray(8.f), V3f(3.f, 0.f, 0.f));      // 旧货得 FREE
    EXPECT_EQ(oldPallet.label, Label::Free);
    EXPECT_EQ(oldPallet.ticks, 8);
    EXPECT_EQ(one(ray(8.f), V3f(8.f, 0.f, 0.f)).label, Label::Hit);
}

// T09 第二例: 2 m、4 m 两处旧面, 首回波 7 m, 另有 9 m 旧面。
TEST(RaySurface, EveryVanishedLayerBeforeTheReturnGetsFree) {
    const std::vector<V3f> q = {V3f(2.f, 0.f, 0.f), V3f(4.f, 0.f, 0.f), V3f(9.f, 0.f, 0.f)};
    const auto r = classifyBeam(ray(7.f), q, Params{});
    ASSERT_EQ(r.size(), 3u);
    EXPECT_EQ(r[0].label, Label::Free);
    EXPECT_EQ(r[0].ticks, 8);
    EXPECT_EQ(r[1].label, Label::Free);
    EXPECT_EQ(r[1].ticks, 8);
    EXPECT_NE(r[2].label, Label::Free);
    EXPECT_EQ(r[2].ticks, 0);
}

// W04: 端点附近的两层表面, 只有最近的一层得命中。
TEST(RaySurface, HitGoesOnlyToTheNearestDepthLayer) {
    const std::vector<V3f> q = {V3f(5.2f, 0.f, 0.f), V3f(5.f, 0.f, 0.f), V3f(5.05f, 0.1f, 0.f)};
    const auto r = classifyBeam(ray(5.f), q, Params{});
    ASSERT_EQ(r.size(), 3u);
    EXPECT_EQ(r[0].label, Label::Unknown);     // 后面 0.2 m 的那一层
    EXPECT_EQ(r[0].ticks, 0);
    EXPECT_EQ(r[1].label, Label::Hit);
    EXPECT_EQ(r[1].ticks, 8);
    EXPECT_EQ(r[2].label, Label::Hit);         // 同一层的邻点
    EXPECT_GT(r[2].ticks, 0);
}

TEST(RaySurface, GuardBandIsUnknown) {
    const Relation r = one(ray(5.f), V3f(4.75f, 0.2f, 0.f));   // |Δ| = 0.25, 离端点 0.32
    EXPECT_EQ(r.label, Label::Unknown);
    EXPECT_EQ(r.ticks, 0);
}

TEST(RaySurface, HitStrengthDecaysWithEndpointDistance) {
    const float d[] = {0.f, 0.05f, 0.125f, 0.25f};
    const int want[] = {8, 7, 5, 1};
    for (int i = 0; i < 4; ++i) {
        const Relation r = one(ray(5.f), V3f(5.f + d[i], 0.f, 0.f));
        EXPECT_EQ(r.label, Label::Hit);
        EXPECT_EQ(r.ticks, want[i]) << "d=" << d[i];
    }
    const Relation weak = one(ray(5.f), V3f(5.29f, 0.f, 0.f));
    EXPECT_EQ(weak.label, Label::Hit);      // 可靠的同面命中, 即使量化为 0
    EXPECT_EQ(weak.ticks, 0);
}

TEST(RaySurface, FilteredBeamContributesNothing) {
    const BeamRay r = ray(5.f, kBeamFiltered);
    EXPECT_EQ(one(r, V3f(5.f, 0.f, 0.f)).label, Label::None);
    EXPECT_EQ(one(r, V3f(3.f, 0.f, 0.f)).label, Label::None);
}

TEST(RaySurface, BeamThatCannotCarveGivesNoFree) {
    const BeamRay r = ray(5.f, kBeamValid);
    EXPECT_EQ(one(r, V3f(3.f, 0.f, 0.f)).label, Label::None);
    EXPECT_EQ(one(r, V3f(5.f, 0.f, 0.f)).label, Label::Hit);
}

// 持久工作图设计第 9 节: 垂距 4 cm 的旧点, 不随沿束位置变化, 都是 4 cm、2 格。
TEST(RaySurface, ExactDistanceDoesNotDependOnSamplingOrVoxelEdges) {
    const float along[] = {2.90f, 2.95f, 3.00f, 3.05f, 3.10f, 3.15f};
    for (const float a : along) {
        const Relation r = one(ray(5.f), V3f(a, 0.04f, 0.f));
        EXPECT_NEAR(r.lateral, 0.04, 1e-6) << "along=" << a;
        EXPECT_EQ(r.ticks, 2) << "along=" << a;
    }
}

// T10: 墙前移只遮挡旧面, 后移有穿透才退旧面。
TEST(RaySurface, WallShiftForwardOnlyOccludes) {
    EXPECT_EQ(one(ray(3.f), V3f(3.4f, 0.f, 0.f)).label, Label::Occluded);
    EXPECT_EQ(one(ray(3.f), V3f(3.4f, 0.f, 0.f)).ticks, 0);
    EXPECT_EQ(one(ray(3.4f), V3f(3.f, 0.f, 0.f)).label, Label::Free);
}

TEST(RaySurface, OcclusionNeedsLateralCloseness) {
    EXPECT_EQ(one(ray(3.f), V3f(8.f, 0.2f, 0.f)).label, Label::Occluded);
    EXPECT_EQ(one(ray(3.f), V3f(8.f, 0.5f, 0.f)).label, Label::None);
}

TEST(RaySurface, DegenerateRayAndPointsBehindTheSensorGiveNone) {
    EXPECT_EQ(one(ray(0.f), V3f(0.f, 0.f, 0.f)).label, Label::None);
    EXPECT_EQ(one(ray(5.f), V3f(-1.f, 0.f, 0.f)).label, Label::None);
}

TEST(RaySurface, StatsCountEveryLabel) {
    Stats st;
    classifyBeam(ray(3.f), {V3f(3.f, 0.f, 0.f), V3f(8.f, 0.f, 0.f), V3f(1.f, 0.f, 0.f), V3f(2.8f, 0.f, 0.f)}, Params{}, &st);
    EXPECT_EQ(st.beams, 1u);
    EXPECT_EQ(st.carveable, 1u);
    EXPECT_EQ(st.candidates, 4u);
    EXPECT_EQ(st.hit, 1u);
    EXPECT_EQ(st.free, 1u);
    EXPECT_EQ(st.occluded, 1u);
    EXPECT_EQ(st.unknown, 1u);
}
```

- [ ] **Step 2: 运行，确认编译失败** — `CT(test_ray_surface)`；Expected: `algorithms/localization/maintainer/ray_surface.h: No such file or directory`
- [ ] **Step 3: 实现** `ray_surface.h` 与 `ray_surface.cpp`，签名按 Interfaces，规则按上面的六条。
- [ ] **Step 4: 运行，确认通过** — `CT(test_ray_surface)`；Expected: `[  PASSED  ] 13 tests.`
- [ ] **Step 5: 提交** `git add src/rosiwit_slam/include/algorithms/localization/maintainer/ray_surface.h src/rosiwit_slam/src/algorithms/localization/maintainer/ray_surface.cpp src/rosiwit_slam/test/test_ray_surface.cpp`；`git commit -m "feat(slam): 射线与表面分类, 按光束到代表点的精确距离判定命中穿透遮挡与未知"`

---

### Task 3: 采集时的计票单位

**Files:**
- Create: `src/rosiwit_slam/include/algorithms/localization/maintainer/view_voting.h`
- Create: `src/rosiwit_slam/src/algorithms/localization/maintainer/view_voting.cpp`
- Test: `src/rosiwit_slam/test/test_view_voting.cpp`

**Interfaces:**
- Produces（命名空间 `rosiwit_slam::view_voting`，任务 4、5 和 P2 后半的流水线使用）:

```cpp
enum class VoteUnit : uint8_t { Frame = 0, View = 1, Session = 2, Day = 3 };   // 与 persistency_unit 的 0..3 一致

struct UnitKey {
    VoteUnit kind = VoteUnit::View;
    uint32_t value = 0;
    friend bool operator==(const UnitKey& a, const UnitKey& b);
    friend bool operator!=(const UnitKey& a, const UnitKey& b);
    struct Hash { size_t operator()(const UnitKey& k) const; };
};

// 按配置的单位取这一帧的键: Frame → scan_seq, View → view_id, Session → session_seq, Day → stamp / 86400。
UnitKey unitFor(VoteUnit kind, uint32_t view_id, uint32_t scan_seq, uint32_t session_seq, double stamp);

class ViewTracker {
public:
    void configure(double min_trans, double min_rot_deg);   // ≤ 0 回落到 0.2 m / 2°
    void reset();                                           // 切图后从视角 1 重新开始
    uint32_t current() const;
    uint32_t onScan(const Eigen::Matrix3d& rot, const Eigen::Vector3d& trans);   // 采集线程调用
    void rebase(const Eigen::Matrix4d& world_correction);   // 世界系被整体修正: 参照位姿一起搬, 不算运动
};

// session / day 两种兼容单位, 语义与现有实现相同: 会话从首个观测起算, 超过 session_hours 换新; day = stamp / 86400。
class UnitClock {
public:
    void configure(double session_hours);                   // ≤ 0: 不自动换会话
    void reset();
    std::pair<uint32_t, uint32_t> onScan(double stamp);     // (session_seq, day_index)
};
```

`ViewTracker::onScan` 的规则: 没有参照位姿时，记下它并返回当前视角号。否则，位移 `‖trans − 参照.trans‖ ≥ min_trans` 或旋转角（`rot · 参照.rotᵀ` 的转角）`≥ min_rot` 时视角号加 1，并把参照位姿换成这一帧的。`rebase` 把参照位姿换成 `world_correction` 作用后的结果。

- [ ] **Step 1: 写失败的测试** `src/rosiwit_slam/test/test_view_voting.cpp`

```cpp
#include <gtest/gtest.h>
#include <cmath>
#include <vector>
#include <Eigen/Geometry>
#include "algorithms/localization/maintainer/view_voting.h"
using namespace rosiwit_slam::view_voting;

namespace {
constexpr double kPi = 3.141592653589793;
Eigen::Matrix3d yaw(double deg) { return Eigen::AngleAxisd(deg * kPi / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix(); }
Eigen::Vector3d at(double x) { return Eigen::Vector3d(x, 0.0, 0.0); }
}

TEST(ViewTracker, ViewAdvancesOnTranslation) {
    ViewTracker v;
    v.configure(2.0, 30.0);
    EXPECT_EQ(v.onScan(Eigen::Matrix3d::Identity(), at(0.0)), 1u);
    EXPECT_EQ(v.onScan(Eigen::Matrix3d::Identity(), at(1.99)), 1u);
    EXPECT_EQ(v.onScan(Eigen::Matrix3d::Identity(), at(2.00)), 2u);
    EXPECT_EQ(v.current(), 2u);
}

TEST(ViewTracker, ViewAdvancesOnRotation) {
    ViewTracker v;
    v.configure(2.0, 30.0);
    v.onScan(Eigen::Matrix3d::Identity(), at(0.0));
    EXPECT_EQ(v.onScan(yaw(29.9), at(0.0)), 1u);
    EXPECT_EQ(v.onScan(yaw(30.0), at(0.0)), 2u);
}

TEST(ViewTracker, StationaryScansKeepTheView) {
    ViewTracker v;
    v.configure(2.0, 30.0);
    for (int i = 0; i < 100; ++i) EXPECT_EQ(v.onScan(Eigen::Matrix3d::Identity(), at(0.0)), 1u);
}

TEST(ViewTracker, RebaseIsNotMotion) {
    ViewTracker v;
    v.configure(2.0, 30.0);
    v.onScan(Eigen::Matrix3d::Identity(), at(0.0));
    Eigen::Matrix4d c = Eigen::Matrix4d::Identity();     // 重锚把世界系整体平移 5 m
    c(0, 3) = 5.0;
    v.rebase(c);
    EXPECT_EQ(v.onScan(Eigen::Matrix3d::Identity(), at(5.0)), 1u);     // 没有 rebase 会变成 2
    EXPECT_EQ(v.onScan(Eigen::Matrix3d::Identity(), at(7.0)), 2u);
}

TEST(ViewTracker, RebaseCarriesRotation) {
    ViewTracker v;
    v.configure(2.0, 30.0);
    v.onScan(Eigen::Matrix3d::Identity(), at(0.0));
    Eigen::Matrix4d c = Eigen::Matrix4d::Identity();     // 世界系整体转 90°
    c.block<3, 3>(0, 0) = yaw(90.0);
    v.rebase(c);
    EXPECT_EQ(v.onScan(yaw(90.0), at(0.0)), 1u);
}

TEST(ViewTracker, NonPositiveThresholdsFallBack) {
    ViewTracker v;
    v.configure(0.0, 0.0);
    v.onScan(Eigen::Matrix3d::Identity(), at(0.0));
    EXPECT_EQ(v.onScan(Eigen::Matrix3d::Identity(), at(0.19)), 1u);
    EXPECT_EQ(v.onScan(Eigen::Matrix3d::Identity(), at(0.20)), 2u);
}

TEST(ViewTracker, ResetStartsOver) {
    ViewTracker v;
    v.configure(2.0, 30.0);
    v.onScan(Eigen::Matrix3d::Identity(), at(0.0));
    v.onScan(Eigen::Matrix3d::Identity(), at(5.0));
    v.reset();
    EXPECT_EQ(v.onScan(Eigen::Matrix3d::Identity(), at(5.0)), 1u);
}

// T11 的一部分: 同一条轨迹按 5 / 10 / 15 Hz 采样, 视角的数目相同, 边界相差不超过一个采样间隔。
TEST(ViewTracker, FrameRateDoesNotChangeViewBoundaries) {
    std::vector<std::vector<double>> bounds;
    for (const double hz : {5.0, 10.0, 15.0}) {
        ViewTracker v;
        v.configure(2.0, 30.0);
        std::vector<double> b;
        uint32_t last = v.onScan(Eigen::Matrix3d::Identity(), at(0.0));
        const int n = int(20.0 * hz);                   // 20 s, 0.5 m/s; 整数下标, 避免累加误差
        for (int k = 1; k <= n; ++k) {
            const double t = k / hz;
            const uint32_t now = v.onScan(Eigen::Matrix3d::Identity(), at(0.5 * t));
            if (now != last) b.push_back(0.5 * t);
            last = now;
        }
        bounds.push_back(b);
    }
    ASSERT_EQ(bounds[0].size(), 5u);       // 10 m / 2 m
    ASSERT_EQ(bounds[1].size(), 5u);
    ASSERT_EQ(bounds[2].size(), 5u);
    for (size_t i = 0; i < 5; ++i) {
        EXPECT_LE(std::fabs(bounds[0][i] - bounds[2][i]), 0.1);   // 5 Hz 一个采样间隔是 0.1 m
        EXPECT_LE(std::fabs(bounds[1][i] - bounds[2][i]), 0.05);
    }
}

TEST(ViewVoting, UnitKeyEqualityAndHash) {
    const UnitKey a{VoteUnit::View, 3}, b{VoteUnit::View, 3}, c{VoteUnit::Session, 3};
    EXPECT_TRUE(a == b);
    EXPECT_FALSE(a != b);
    EXPECT_FALSE(a == c);
    EXPECT_EQ(UnitKey::Hash()(a), UnitKey::Hash()(b));
    EXPECT_NE(UnitKey::Hash()(a), UnitKey::Hash()(c));
}

TEST(ViewVoting, UnitForFollowsTheConfiguredKind) {
    EXPECT_EQ(unitFor(VoteUnit::Frame, 4, 77, 2, 90000.0).value, 77u);
    EXPECT_EQ(unitFor(VoteUnit::View, 4, 77, 2, 90000.0).value, 4u);
    EXPECT_EQ(unitFor(VoteUnit::Session, 4, 77, 2, 90000.0).value, 2u);
    EXPECT_EQ(unitFor(VoteUnit::Day, 4, 77, 2, 90000.0).value, 1u);
    EXPECT_EQ(unitFor(VoteUnit::Day, 4, 77, 2, 90000.0).kind, VoteUnit::Day);
}

TEST(UnitClock, KeepsTheLegacyMeaning) {
    UnitClock c;
    c.configure(12.0);
    EXPECT_EQ(c.onScan(80000.0), std::make_pair(1u, 0u));
    EXPECT_EQ(c.onScan(80000.0 + 43199.0), std::make_pair(1u, 1u));     // 12 小时内还是同一会话, 已跨日
    EXPECT_EQ(c.onScan(80000.0 + 43201.0), std::make_pair(2u, 1u));
}
```

- [ ] **Step 2: 运行，确认编译失败** — `CT(test_view_voting)`；Expected: `view_voting.h: No such file or directory`
- [ ] **Step 3: 实现** `view_voting.h` 与 `view_voting.cpp` 中本任务的三个类型（`VoteUnit`、`UnitKey`、`unitFor`、`ViewTracker`、`UnitClock`）。
- [ ] **Step 4: 运行，确认通过** — `CT(test_view_voting)`；Expected: `[  PASSED  ] 11 tests.`
- [ ] **Step 5: 提交** `git add src/rosiwit_slam/include/algorithms/localization/maintainer/view_voting.h src/rosiwit_slam/src/algorithms/localization/maintainer/view_voting.cpp src/rosiwit_slam/test/test_view_voting.cpp`；`git commit -m "feat(slam): 采集时按连续局部运动生成视角号与计票单位, 重锚不算运动"`

---

### Task 4: 按单位聚合

**Files:**
- Modify: `src/rosiwit_slam/include/algorithms/localization/maintainer/view_voting.h`、`src/rosiwit_slam/src/algorithms/localization/maintainer/view_voting.cpp`
- Test: `src/rosiwit_slam/test/test_unit_settlement.cpp`

**Interfaces:**
- Consumes: 任务 2 的 `ray_surface::Relation`、`ray_surface::Label`；任务 3 的 `UnitKey`、`VoteUnit`。
- Produces（同一个命名空间 `rosiwit_slam::view_voting`）:

```cpp
struct UnitResult {
    UnitKey unit;
    uint64_t surface = 0;        // 表面代号, 由调用方定义
    int net_ticks = 0;           // > 0 命中, < 0 穿透, 0 不改 W
    enum class Kind : uint8_t { None = 0, Hit, Free } kind = Kind::None;
    Eigen::Vector3f origin = Eigen::Vector3f::Zero();   // 最强证据那束光的光心
};

class UnitAggregator {
public:
    void add(const UnitKey& unit, uint64_t surface, const ray_surface::Relation& rel, const Eigen::Vector3f& origin);
    void noteIncomplete(const UnitKey& unit);            // 这个单位有观测被丢弃或作废
    template <class Sink> size_t seal(const UnitKey& unit, Sink sink);   // 产出 UnitResult 并清掉这个单位
    bool sealed(const UnitKey& unit) const;              // 这个单位或比它更早的同类单位已封存
    size_t openUnits() const;
    size_t openSurfaces() const;
};

Eigen::Vector3f bearingTo(const Eigen::Vector3f& origin, const Eigen::Vector3f& surface);
// 这个单位对这个面算不算一个新的独立视角: 光心相对上一次有 ≥ min_trans 的基线, 或视线方向差 ≥ min_bearing_deg。
bool unitIsIndependent(const Eigen::Vector3f& last_origin, const Eigen::Vector3f& last_bearing,
                       const Eigen::Vector3f& origin, const Eigen::Vector3f& surface,
                       double min_trans, double min_bearing_deg = 15.0);
```

聚合规则（每个 `(单位, 表面)` 各记一份）:
- `rel.label == Hit`：记下“有同面命中”，`hit_ticks = max(hit_ticks, rel.ticks)`，记 `origin`。
- `rel.label == Free`：`free_ticks = max(free_ticks, rel.ticks)`，记 `origin`。
- `Occluded`、`Unknown`、`None`：不记。
- `seal` 对每个表面产出一条 `UnitResult`：有同面命中 → `Hit`，`net_ticks = +hit_ticks`；否则有穿透且这个单位完整 → `Free`，`net_ticks = −free_ticks`；否则 `None`，`net_ticks = 0`。
- `sealed(unit)` 为真时 `add` 和 `noteIncomplete` 直接忽略。判法：按单位类型记下已封存的最大 `value`，`unit.value ≤ 它` 即已封存。封存后 `openUnits`、`openSurfaces` 相应减少。

- [ ] **Step 1: 写失败的测试** `src/rosiwit_slam/test/test_unit_settlement.cpp`

```cpp
#include <gtest/gtest.h>
#include <cmath>
#include <vector>
#include <Eigen/Core>
#include "algorithms/localization/maintainer/ray_surface.h"
#include "algorithms/localization/maintainer/view_voting.h"
using namespace rosiwit_slam::ray_surface;
using namespace rosiwit_slam::view_voting;

namespace {
using V3f = Eigen::Vector3f;
Relation rel(Label l, int ticks) { Relation r; r.label = l; r.ticks = ticks; return r; }
std::vector<UnitResult> sealAll(UnitAggregator& a, const UnitKey& u) {
    std::vector<UnitResult> out;
    a.seal(u, [&](const UnitResult& r) { out.push_back(r); });
    return out;
}
const UnitResult* find(const std::vector<UnitResult>& v, uint64_t s) {
    for (const auto& r : v) if (r.surface == s) return &r;
    return nullptr;
}
const V3f kOrigin = V3f(0.f, 0.f, 0.f);
}

// W07、T11: 单位内先穿透后命中、先命中后穿透, 结果相同。
TEST(UnitSettlement, OrderInsideAUnitDoesNotMatter) {
    const UnitKey u{VoteUnit::View, 1};
    UnitAggregator a, b;
    a.add(u, 7, rel(Label::Free, 8), kOrigin);
    a.add(u, 7, rel(Label::Hit, 6), kOrigin);
    b.add(u, 7, rel(Label::Hit, 6), kOrigin);
    b.add(u, 7, rel(Label::Free, 8), kOrigin);
    const auto ra = sealAll(a, u), rb = sealAll(b, u);
    ASSERT_EQ(ra.size(), 1u);
    ASSERT_EQ(rb.size(), 1u);
    EXPECT_EQ(ra[0].kind, UnitResult::Kind::Hit);
    EXPECT_EQ(ra[0].net_ticks, 6);
    EXPECT_EQ(rb[0].kind, ra[0].kind);
    EXPECT_EQ(rb[0].net_ticks, ra[0].net_ticks);
}

TEST(UnitSettlement, ZeroTickHitStillBlocksFree) {
    const UnitKey u{VoteUnit::View, 1};
    UnitAggregator a;
    a.add(u, 7, rel(Label::Hit, 0), kOrigin);
    a.add(u, 7, rel(Label::Free, 8), kOrigin);
    const auto r = sealAll(a, u);
    ASSERT_EQ(r.size(), 1u);
    EXPECT_EQ(r[0].net_ticks, 0);
    EXPECT_EQ(r[0].kind, UnitResult::Kind::Hit);
}

TEST(UnitSettlement, StrongestEvidenceWins) {
    const UnitKey u{VoteUnit::View, 1};
    UnitAggregator a;
    a.add(u, 7, rel(Label::Hit, 3), kOrigin);
    a.add(u, 7, rel(Label::Hit, 6), kOrigin);
    a.add(u, 7, rel(Label::Free, 2), kOrigin);
    a.add(u, 7, rel(Label::Free, 8), kOrigin);
    const auto r = sealAll(a, u);
    ASSERT_EQ(r.size(), 1u);
    EXPECT_EQ(r[0].net_ticks, 6);
}

TEST(UnitSettlement, FreeOnlyUnitDeducts) {
    const UnitKey u{VoteUnit::View, 1};
    UnitAggregator a;
    a.add(u, 7, rel(Label::Free, 8), kOrigin);
    a.add(u, 7, rel(Label::Free, 2), kOrigin);
    const auto r = sealAll(a, u);
    ASSERT_EQ(r.size(), 1u);
    EXPECT_EQ(r[0].kind, UnitResult::Kind::Free);
    EXPECT_EQ(r[0].net_ticks, -8);
}

// 任务书 4.2: 缺帧的单位不接受孤立的负票; 命中保留。
TEST(UnitSettlement, IncompleteUnitDropsFreeKeepsHit) {
    const UnitKey u{VoteUnit::View, 1};
    UnitAggregator a;
    a.add(u, 1, rel(Label::Free, 8), kOrigin);
    a.add(u, 2, rel(Label::Hit, 5), kOrigin);
    a.noteIncomplete(u);
    const auto r = sealAll(a, u);
    ASSERT_EQ(r.size(), 2u);
    EXPECT_EQ(find(r, 1)->net_ticks, 0);
    EXPECT_EQ(find(r, 1)->kind, UnitResult::Kind::None);
    EXPECT_EQ(find(r, 2)->net_ticks, 5);
}

TEST(UnitSettlement, SealedUnitRejectsLateEvidence) {
    const UnitKey u{VoteUnit::View, 1};
    UnitAggregator a;
    a.add(u, 7, rel(Label::Free, 8), kOrigin);
    EXPECT_EQ(sealAll(a, u).size(), 1u);
    EXPECT_EQ(a.openSurfaces(), 0u);
    EXPECT_EQ(a.openUnits(), 0u);
    EXPECT_TRUE(a.sealed(u));
    a.add(u, 7, rel(Label::Hit, 8), kOrigin);      // 迟到
    EXPECT_EQ(a.openSurfaces(), 0u);
    EXPECT_EQ(sealAll(a, u).size(), 0u);
}

TEST(UnitSettlement, UnitOlderThanASealedOneIsRefused) {
    UnitAggregator a;
    const UnitKey u2{VoteUnit::View, 2}, u1{VoteUnit::View, 1};
    a.add(u2, 7, rel(Label::Hit, 8), kOrigin);
    sealAll(a, u2);
    a.add(u1, 7, rel(Label::Free, 8), kOrigin);
    EXPECT_TRUE(a.sealed(u1));
    EXPECT_EQ(a.openSurfaces(), 0u);
}

TEST(UnitSettlement, OccludedAndUnknownAreNoEvidence) {
    const UnitKey u{VoteUnit::View, 1};
    UnitAggregator a;
    a.add(u, 7, rel(Label::Occluded, 0), kOrigin);
    a.add(u, 7, rel(Label::Unknown, 0), kOrigin);
    a.add(u, 7, rel(Label::None, 0), kOrigin);
    const auto r = sealAll(a, u);
    EXPECT_TRUE(r.empty());
}

TEST(UnitSettlement, SurfacesAreIndependent) {
    const UnitKey u{VoteUnit::View, 1};
    UnitAggregator a;
    a.add(u, 1, rel(Label::Hit, 5), kOrigin);
    a.add(u, 2, rel(Label::Free, 8), kOrigin);
    const auto r = sealAll(a, u);
    ASSERT_EQ(r.size(), 2u);
    EXPECT_EQ(find(r, 1)->net_ticks, 5);
    EXPECT_EQ(find(r, 2)->net_ticks, -8);
}

TEST(UnitSettlement, IndependentUnitNeedsBaselineOrNewBearing) {
    const V3f surface(10.f, 0.f, 0.f);
    const V3f straight = bearingTo(kOrigin, surface);
    EXPECT_FALSE(unitIsIndependent(kOrigin, straight, V3f(0.f, 0.f, 0.f), surface, 2.0));     // 原地: 同光心同方向
    EXPECT_FALSE(unitIsIndependent(kOrigin, straight, V3f(0.5f, 0.f, 0.f), surface, 2.0));    // 挪了 0.5 m, 方向没变
    EXPECT_TRUE(unitIsIndependent(kOrigin, straight, V3f(2.f, 0.f, 0.f), surface, 2.0));      // 基线 2 m
    const V3f turned = bearingTo(kOrigin, V3f(10.f, 3.f, 0.f));                               // 视线方向差约 16.7°
    EXPECT_TRUE(unitIsIndependent(kOrigin, straight, kOrigin, V3f(10.f, 3.f, 0.f), 2.0));
    EXPECT_FALSE(unitIsIndependent(kOrigin, straight, kOrigin, V3f(10.f, 1.f, 0.f), 2.0));    // 只差 5.7°
}
```

- [ ] **Step 2: 运行，确认编译失败** — `CT(test_unit_settlement)`；Expected: `error: 'UnitAggregator' was not declared in this scope`
- [ ] **Step 3: 实现**：在 `view_voting.h/.cpp` 里加上 Interfaces 里的 `UnitResult`、`UnitAggregator`、`bearingTo`、`unitIsIndependent`。
- [ ] **Step 4: 运行，确认通过** — `CT(test_unit_settlement test_view_voting)`；Expected: `[  PASSED  ] 10 tests.` 与 `[  PASSED  ] 11 tests.`
- [ ] **Step 5: 提交** `git add src/rosiwit_slam/include/algorithms/localization/maintainer/view_voting.h src/rosiwit_slam/src/algorithms/localization/maintainer/view_voting.cpp src/rosiwit_slam/test/test_unit_settlement.cpp`；`git commit -m "feat(slam): 按计票单位聚合最强命中与最强穿透, 单位内结果不依赖处理顺序"`

---

### Task 5: 观测台账

**Files:**
- Create: `src/rosiwit_slam/include/algorithms/localization/maintainer/observation_ledger.h`
- Create: `src/rosiwit_slam/src/algorithms/localization/maintainer/observation_ledger.cpp`
- Test: `src/rosiwit_slam/test/test_observation_ledger.cpp`

**Interfaces:**
- Consumes: 任务 3 的 `view_voting::UnitKey`。
- Produces（命名空间 `rosiwit_slam::obs_ledger`，P2 后半的流水线、写图队列和维护器使用）:

```cpp
struct ObservationId {           // 原始扫描的身份, 采集端分配
    uint64_t map_generation = 0;
    uint32_t session_id = 0;
    uint16_t sensor_id = 0;
    uint32_t scan_seq = 0;
    friend bool operator==(const ObservationId& a, const ObservationId& b);
    struct Hash { size_t operator()(const ObservationId& id) const; };
};

struct ObservationRef {          // 实时写入与子图结算共用的观测引用
    ObservationId id;
    double stamp = 0;            // 采集时间 (帧末)
    view_voting::UnitKey unit;   // 采集时的计票单位
    bool trusted = false;        // 采集时的准入结论: 全局可信且过了写图门
};

enum class ObsState : uint8_t { Unknown, Enqueued, Aggregated, Committed, VoidDropped };

enum class SubmitResult : uint8_t {
    Accepted,              // 应当处理这一帧
    Duplicate,             // 已经入队、聚合或提交过: 不再处理
    VoidUntrusted,         // 采集时没有通过准入: 不能补交
    VoidBeyondWatermark,   // 比它早的观测都已处理完, 无法保证顺序
    VoidStaleGeneration,   // 属于旧的地图代号或会话
};

class ObservationLedger {
public:
    static constexpr size_t kMaxRecords = 4096;
    void reset(uint64_t map_generation, uint32_t session_id);   // 换图
    SubmitResult submit(const ObservationRef& obs);             // 单写线程: 唯一入口
    void noteDropped(const ObservationId& id);                  // 任意线程: 队列丢弃的回执
    void noteAggregated(const ObservationId& id);               // 单写线程
    void noteCommitted(const ObservationId& id);                // 单写线程
    ObsState state(const ObservationId& id) const;
    uint32_t watermark() const;
    size_t size() const;
};
```

规则:
- 台账只记录 `scan_seq > watermark` 的观测，最多 `kMaxRecords` 条；超出时把水位提到 `最新序号 − kMaxRecords`，并丢掉水位及以下的记录。
- `submit`:
  - `map_generation` 或 `session_id` 与当前不符 → `VoidStaleGeneration`。
  - 已是 `Enqueued`、`Aggregated`、`Committed` → `Duplicate`。
  - 是 `VoidDropped`：受信且 `scan_seq > watermark` → 改回 `Enqueued`，`Accepted`（补交一次）；否则受信给 `VoidBeyondWatermark`，不受信给 `VoidUntrusted`。
  - 没有记录：不受信 → `VoidUntrusted`；`scan_seq ≤ watermark` → `VoidBeyondWatermark`；否则记为 `Enqueued`，`Accepted`。
- `noteDropped`：没有记录且 `scan_seq > watermark` 时记为 `VoidDropped`（之后受信的补交才有着落）；`Enqueued` 改成 `VoidDropped`；其余状态不变。
- 类内部用一把互斥锁保护，因为 `noteDropped` 来自跟踪线程，其余来自地图更新线程。

- [ ] **Step 1: 写失败的测试** `src/rosiwit_slam/test/test_observation_ledger.cpp`

```cpp
#include <gtest/gtest.h>
#include <thread>
#include <vector>
#include "algorithms/localization/maintainer/observation_ledger.h"
using namespace rosiwit_slam::obs_ledger;
using rosiwit_slam::view_voting::UnitKey;
using rosiwit_slam::view_voting::VoteUnit;

namespace {
ObservationRef ref(uint32_t seq, bool trusted = true, uint64_t gen = 1) {
    ObservationRef o;
    o.id.map_generation = gen;
    o.id.session_id = 1;
    o.id.sensor_id = 0;
    o.id.scan_seq = seq;
    o.stamp = 100.0 + 0.1 * seq;
    o.unit = UnitKey{VoteUnit::View, 1};
    o.trusted = trusted;
    return o;
}
ObservationLedger ready() {
    ObservationLedger l;
    l.reset(1, 1);
    return l;
}
}

TEST(ObservationLedger, FirstTrustedSubmitIsAcceptedAndResubmitIsDuplicate) {
    auto l = ready();
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::Accepted);
    EXPECT_EQ(l.state(ref(1).id), ObsState::Enqueued);
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::Duplicate);
}

TEST(ObservationLedger, CountedObservationsAreNeverCountedTwice) {
    auto l = ready();
    l.submit(ref(1));
    l.noteAggregated(ref(1).id);
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::Duplicate);
    l.noteCommitted(ref(1).id);
    EXPECT_EQ(l.state(ref(1).id), ObsState::Committed);
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::Duplicate);
}

TEST(ObservationLedger, DroppedTrustedObservationCanBeResubmittedOnce) {
    auto l = ready();
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::Accepted);
    l.noteDropped(ref(1).id);
    EXPECT_EQ(l.state(ref(1).id), ObsState::VoidDropped);
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::Accepted);
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::Duplicate);
}

TEST(ObservationLedger, UntrustedObservationIsNeverAdmitted) {
    auto l = ready();
    EXPECT_EQ(l.submit(ref(1, false)), SubmitResult::VoidUntrusted);
    EXPECT_EQ(l.submit(ref(2, false)), SubmitResult::VoidUntrusted);
    l.noteDropped(ref(3).id);
    EXPECT_EQ(l.submit(ref(3, false)), SubmitResult::VoidUntrusted);
    EXPECT_EQ(l.submit(ref(3)), SubmitResult::Accepted);     // 没有记录、受信、在水位内
}

TEST(ObservationLedger, LateObservationBeyondWatermarkIsVoid) {
    auto l = ready();
    for (uint32_t s = 1; s <= 5000; ++s) {
        EXPECT_EQ(l.submit(ref(s)), SubmitResult::Accepted) << "seq=" << s;
        l.noteCommitted(ref(s).id);
    }
    EXPECT_LE(l.size(), ObservationLedger::kMaxRecords);
    EXPECT_GT(l.watermark(), 0u);
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::VoidBeyondWatermark);     // 记录已被清掉, 且在水位之下
}

TEST(ObservationLedger, StaleGenerationIsVoid) {
    auto l = ready();
    l.reset(2, 1);
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::VoidStaleGeneration);
    EXPECT_EQ(l.submit(ref(1, true, 2)), SubmitResult::Accepted);
}

TEST(ObservationLedger, ResetForgetsHistory) {
    auto l = ready();
    l.submit(ref(1));
    l.noteCommitted(ref(1).id);
    l.reset(1, 1);
    EXPECT_EQ(l.submit(ref(1)), SubmitResult::Accepted);
    EXPECT_EQ(l.watermark(), 0u);
}

TEST(ObservationLedger, DroppedNoticeFromAnotherThreadIsSafe) {
    auto l = ready();
    std::thread t([&l] {
        for (uint32_t s = 100000; s < 102000; ++s) l.noteDropped(ref(s).id);
    });
    for (uint32_t s = 1; s <= 2000; ++s) {
        l.submit(ref(s));
        l.noteCommitted(ref(s).id);
    }
    t.join();
    EXPECT_LE(l.size(), ObservationLedger::kMaxRecords);
}
```

- [ ] **Step 2: 运行，确认编译失败** — `CT(test_observation_ledger)`；Expected: `observation_ledger.h: No such file or directory`
- [ ] **Step 3: 实现** `observation_ledger.h` 与 `observation_ledger.cpp`，签名与规则按上面两段。
- [ ] **Step 4: 运行，确认通过** — `CT(test_observation_ledger)`；Expected: `[  PASSED  ] 8 tests.`
- [ ] **Step 5: 提交** `git add src/rosiwit_slam/include/algorithms/localization/maintainer/observation_ledger.h src/rosiwit_slam/src/algorithms/localization/maintainer/observation_ledger.cpp src/rosiwit_slam/test/test_observation_ledger.cpp`；`git commit -m "feat(slam): 观测台账, 每帧扫描唯一身份, 生命周期, 丢弃回执与水位"`

---

### Task 6: 离线对比与收尾

**Files:**
- Modify: `ros1_ws/src/rosiwit_slam_ros1/CMakeLists.txt:181`（把五个新测试加进 foreach 列表）
- Temporary（不提交，做完删除）: `src/rosiwit_slam/test/zz_offline_compare.cpp`

**Interfaces:**
- Consumes: 任务 1～5 的全部接口；现有的 `OverlayMapMaintainer` 公共接口 `configure`、`setBaseMap`、`onLocalized`、`mergeChunk`、`persistencyTicksAt`。
- Produces: 一张新旧对照表（写进检查点汇报和台账，不进仓库）。

离线对比是任务书对 P2 的要求（“先离线对比射线与去重，再接入正式更新”）。对比用临时的 gtest 文件驱动**现有**维护器，再对同一几何调用新模块，把两边的数字并排打印。三组场景:

| 场景 | 几何（光心在原点，光束沿 +x） | 现有实现的预期 | 新分类器的预期 |
| --- | --- | --- | --- |
| S1 漏票（W02） | 底图点 `(3.05, 0.04, 0)`，扫描端点 `(5, 0, 0)` | 采样点在 3.0 和 3.1，离旧点 0.064 m，超出 0.06 m：W 不变 | 横距 0.04 m：FREE，2 格 |
| S2 顺序相关（W07） | 先提交一个新点（W = 8 格），位移进入新视角后先给穿透、再给命中；另一份维护器顺序相反 | 先穿透：W 归零判死，命中找不到它。先命中：W = 16 | 两份都是 `Hit +8` |
| S3 邻层加分（W04） | 底图点 `(5, 0, 0)` 与 `(5.2, 0, 0)`，扫描端点 `(5, 0, 0)` | 待实测：设计文档说两层会互相加票，代码探查的结论不一致 | 前层 `Hit`，后层 `Unknown` |

S1、S3 用 `test_overlay_map_maintainer.cpp` 里的做法：`testCfg()` 一类的配置、单点或两点底图、`onLocalized(mkPose(0), scan, confidentMatch(), true)`，读 `persistencyTicksAt`。S2 用 `persistency_unit = 1`、`persist_hits = 1` 提交新点。新分类器一侧直接调用 `classifyBeam`。每个场景一个 `TEST(OfflineCompare, ...)`，用 `std::cout` 打印 `[compare] S1 legacy=... new=...`，并断言**新分类器**的结果；现有实现的数字只打印，不断言（它们在 P2 后半会变）。

- [ ] **Step 1: 写临时对比文件** `src/rosiwit_slam/test/zz_offline_compare.cpp`（三个 `TEST(OfflineCompare, ...)`，内容按上表）
- [ ] **Step 2: 运行并抄下三行结果** — `CT(test_zz_offline_compare)`；Expected: 3 个用例通过；把 `[compare]` 三行记下来
- [ ] **Step 3: 删除临时文件** `git status --short src/rosiwit_slam/test` 里不应出现它；`CT(test_lidar_beams)` 确认重新配置后它不在测试清单里
- [ ] **Step 4: 在 ROS1 登记新测试** — `ros1_ws/src/rosiwit_slam_ros1/CMakeLists.txt:181` 的 foreach 列表末尾加 `test_lidar_beams test_ray_surface test_view_voting test_unit_settlement test_observation_ledger`
- [ ] **Step 5: ROS1 回归** — `ROS1WM`（脚本改用 WSL 文件系统里的新构建树 `~/ros1_wm_build`、`~/ros1_wm_devel`）；Expected: `ROS1 WM BASELINE fail=0`，新测试各通过，旧的七组不变
- [ ] **Step 6: 核心全量与解耦检查** — `SUITE`，然后 `bash /mnt/c/Users/mqjeh/AppData/Local/Temp/opencode/p1_decouple_check.sh`；Expected: 69 + 5 个目标里未通过的仍只有基线那 10 个；`DECOUPLING CHECK OK`
- [ ] **Step 7: 提交** `git add ros1_ws/src/rosiwit_slam_ros1/CMakeLists.txt`；`git commit -m "test(ros1): 在 catkin 下登记证据链的五个新测试"`

---

## P2 后半的范围（检查点之后另写计划）

只列范围，不写步骤。它建立在前半真实的代码上。

1. **观测身份贯穿全链**：`LidarFrame` 带扫描序号；流水线在 `onLidar` 里分配 `(map_generation, session_id, sensor_id, scan_seq)` 和采集时的单位（`ViewTracker` 放在跟踪线程，重锚与回滚时 `rebase`）；`MapUpdateWorker::Job`（`map_update_worker.h:37-51`）和 `SessionMap::EpKf`（`session_map.h:111-116`）带 `ObservationRef`；关键帧记下采集时的可信标记。
2. **单一入口与去重（W05）**：`onLocalized` 与 `mergeChunk` 归到维护器的同一个入口，先过台账；结算只补交被丢弃的受信观测，不再自动传可信、不再用历史位姿推进视角；队列丢弃时发回执；被丢弃过的单位封存时丢掉穿透。
3. **射线分类接入（W02、W04、W06）**：接口层在抽稀前取光束表（ROS1、ROS2），核心在写图路径把束变换到车体系；维护器用体素遍历找候选、用精确距离判定；没有可雕刻的束时只支持命中；保留远墙不侵蚀等既有用例。
4. **按单位结算接入（W07）**：先聚合，单位关闭时一次性应用；视角切换并越过水位后关闭上一单位；视角长期不变时限时封存。
5. **活点索引与替换候选（W03）**：关联索引覆盖活着的点（含低 W），判死的点不再挡住原位重建；`0.30～0.50 m` 的移动结构进替换候选；判死点再现时用新的表面代号。
6. **新面入账（W01）**：候选按合格视角计数，连续 3 个合格视角入账，第 3 次只给一次首票；改写 `VotesPerViewNotPerFrame` 与 `SettledKeyframesAdvanceViewAndFrameVotes`。
7. **回滚不污染**：重锚观察窗（现在写死 15 秒）内不提交长期修改，回滚时丢弃；`settleSubmap` 不再无条件清掉回滚快照；不可信的关键帧提交数为 0；补流水线级的结算、回滚、切图用例。
8. **`match_w_min = 0` 的新语义与默认关的兼容开关**：改写 `MatchWMinZeroKeepsImmediateCommit`，新增一个键并在 `default.yaml` 显式写出。
9. 升级说明补 P2 一节（T08～T11 的状态、W01～W07 的落点、回退方式）。
