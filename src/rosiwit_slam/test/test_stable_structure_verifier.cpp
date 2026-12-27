// test/test_stable_structure_verifier.cpp
//
// 独立稳定结构验证的契约（任务书 5.2；桥接设计第 2 节；2026-12-27，P4）：
// 对冻结的稳定点集单独评分；墙角加柱子能约束，只有一面平行墙、重复货架错位、输入不足都不能约束；
// 总覆盖很低但剩余稳定结构分散可辨时仍能约束。合成几何，不构造流水线。
#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "algorithms/localization/local_map/stable_structure_verifier.h"

using namespace rosiwit_slam;
using namespace rosiwit_slam::stable_verify;

namespace {

constexpr double kPi = 3.14159265358979323846;

PointType mkPt(double x, double y, double z, double nx = 0.0, double ny = 0.0, double nz = 0.0) {
    PointType p{};
    p.x = static_cast<float>(x);
    p.y = static_cast<float>(y);
    p.z = static_cast<float>(z);
    p.normal_x = static_cast<float>(nx);
    p.normal_y = static_cast<float>(ny);
    p.normal_z = static_cast<float>(nz);
    return p;
}

// 一面墙：x 固定，沿 y 从 y0 到 y1，每 step 一个点，三层高度；法向指向 −x。
void addWallX(CloudType& c, double x, double y0, double y1, double step = 0.1) {
    for (double y = y0; y <= y1 + 1e-9; y += step)
        for (double z = 0.5; z <= 1.5; z += 0.5) c.push_back(mkPt(x, y, z, -1.0, 0.0, 0.0));
}
// 一面墙：y 固定，沿 x；法向指向 −y。
void addWallY(CloudType& c, double y, double x0, double x1, double step = 0.1) {
    for (double x = x0; x <= x1 + 1e-9; x += step)
        for (double z = 0.5; z <= 1.5; z += 0.5) c.push_back(mkPt(x, y, z, 0.0, -1.0, 0.0));
}
// 一根柱子：竖直，四个朝向的法向各一层。
void addPillar(CloudType& c, double x, double y, double r = 0.15) {
    const double dirs[4][2] = {{1.0, 0.0}, {-1.0, 0.0}, {0.0, 1.0}, {0.0, -1.0}};
    for (const auto& d : dirs)
        for (double z = 0.3; z <= 2.0; z += 0.3) c.push_back(mkPt(x + r * d[0], y + r * d[1], z, d[0], d[1], 0.0));
}

CloudType::Ptr mkCornerRoom() {
    CloudType::Ptr c(new CloudType());
    addWallX(*c, 5.0, -3.0, 5.0);     // x = 5 的墙，法向 −x
    addWallY(*c, 5.0, 2.0, 5.0);      // y = 5 的墙，法向 −y
    addPillar(*c, 7.0, 2.0);
    addPillar(*c, 7.0, 7.0);
    c->width = static_cast<uint32_t>(c->size());
    c->height = 1;
    return c;
}

// 从稳定点集“看到”的扫描：把稳定点原样当成扫描（传感器在原点，位姿为单位）。
CloudType::Ptr scanFrom(const CloudType& stable, int every = 1) {
    CloudType::Ptr s(new CloudType());
    for (size_t i = 0; i < stable.size(); i += static_cast<size_t>(every)) s->push_back(stable.points[i]);
    s->width = static_cast<uint32_t>(s->size());
    s->height = 1;
    return s;
}

FrozenStable freeze(const CloudType::Ptr& c) {
    FrozenStable f;
    f.points = c;
    f.center = Eigen::Vector3d::Zero();
    return f;
}

}  // namespace

// 墙角（两个法向扇区）加柱子：能约束。
TEST(StableStructureVerifier, CornerIsConstrained) {
    const CloudType::Ptr room = mkCornerRoom();
    const CloudType::Ptr scan = scanFrom(*room, 2);
    const Result r = verifyStableStructure(freeze(room), *scan, Eigen::Matrix4d::Identity());
    ASSERT_TRUE(r.valid);
    EXPECT_GE(r.effective, 30);
    EXPECT_GE(r.sectors, 2);
    EXPECT_GE(r.span_xy, 2.0);
    EXPECT_NEAR(r.mean_residual, 0.0, 1e-6);
    EXPECT_GE(r.margin, 0.10);
    EXPECT_TRUE(r.constrained);
}

TEST(StableStructureVerifier, StratifiedSamplingHasAnExactBudget) {
    const auto room = mkCornerRoom();
    Params p;
    p.max_points = 3000;
    for (const size_t n : {2999u, 3001u, 4753u, 4814u, 8192u}) {
        CloudType scan;
        for (size_t i = 0; i < n; ++i) scan.push_back(room->points[i % room->size()]);
        const auto r = verifyStableStructure(freeze(room), scan, Eigen::Matrix4d::Identity(), p);
        ASSERT_TRUE(r.valid);
        EXPECT_EQ(r.evaluated, std::min(static_cast<int>(n), p.max_points)) << "scan size " << n;
        EXPECT_EQ(r.effective, r.evaluated);
    }
}

// 只有一面平行墙：法向只有一个扇区，不能确认沿墙方向。
TEST(StableStructureVerifier, SingleParallelWallIsRejected) {
    CloudType::Ptr wall(new CloudType());
    addWallX(*wall, 5.0, -10.0, 10.0);
    wall->width = static_cast<uint32_t>(wall->size());
    wall->height = 1;
    const CloudType::Ptr scan = scanFrom(*wall, 3);
    const Result r = verifyStableStructure(freeze(wall), *scan, Eigen::Matrix4d::Identity());
    ASSERT_TRUE(r.valid);
    EXPECT_EQ(r.sectors, 1);
    EXPECT_GE(r.effective, 30);
    EXPECT_FALSE(r.constrained);
}

// T14 第二例的几何：一排等间距的柱子，位姿按一个柱距错位——扫描仍能对上柱子，偏移一个柱距也一样，
// 次峰差为零：重复结构有多解时不强行选最高峰。
TEST(StableStructureVerifier, ShiftedRackRowIsNotConstrained) {
    CloudType::Ptr rack(new CloudType());
    for (int k = 0; k < 12; ++k) addPillar(*rack, 8.0, 1.0 * k);
    rack->width = static_cast<uint32_t>(rack->size());
    rack->height = 1;
    CloudType::Ptr scan(new CloudType());
    for (int k = 0; k < 12; ++k) addPillar(*scan, 8.0, 1.0 * k);
    // 位姿错开一个柱距 (0, 1): 扫描里的第 k 根柱子落在稳定集的第 k+1 根上
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T(1, 3) = 1.0;
    const Result r = verifyStableStructure(freeze(rack), *scan, T);
    ASSERT_TRUE(r.valid);
    EXPECT_GT(r.coverage, 0.9) << "错位后仍能对上柱子";
    EXPECT_GE(r.alias_count, 1) << "柱距被识别成重复周期";
    EXPECT_LT(r.margin, 0.10) << "偏移一个柱距同样对得上: 没有次峰差";
    EXPECT_FALSE(r.constrained);
}

// P4 评审 A C1：柱距不是 1 m 的货架（1.37 / 1.5 / 2.0 / 2.7 / 3.3 m）整排错位一个柱距, 同样不能判“已约束”。
// 固定的几个偏移位姿探不到这些周期, 周期要从本帧匹配上的稳定点里找。
TEST(StableStructureVerifier, RackPitchOtherThanOneMetreIsNotConstrained) {
    for (const double pitch : {1.37, 1.5, 2.0, 2.7, 3.3}) {
        CloudType::Ptr rack(new CloudType());
        CloudType::Ptr scan(new CloudType());
        for (int k = 0; k < 12; ++k) {
            addPillar(*rack, 8.0, pitch * k);
            addPillar(*scan, 8.0, pitch * k);
        }
        rack->width = static_cast<uint32_t>(rack->size());
        rack->height = 1;
        Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
        T(1, 3) = pitch;                    // 位姿错开一个柱距
        const Result r = verifyStableStructure(freeze(rack), *scan, T);
        ASSERT_TRUE(r.valid) << pitch;
        EXPECT_GT(r.coverage, 0.9) << "pitch=" << pitch;
        EXPECT_GE(r.alias_count, 1) << "pitch=" << pitch << ": 周期被找到";
        EXPECT_LT(r.margin, 0.10) << "pitch=" << pitch;
        EXPECT_FALSE(r.constrained) << "pitch=" << pitch;
    }
}

// 只有货架、没有别的结构：即使在真实位姿也是多解（整排错位一个柱距一样对得上）→ 不约束。错半个柱距则对不上。
// （上一个用例不是因为“货架永远不约束”才通过的：真实位姿与错位一个柱距的覆盖都高、次峰差都为零，是重复周期
// 被找到才判的多解；加上一面墙就不再多解，见 RackRowWithAWallIsConstrained。）
TEST(StableStructureVerifier, RackRowAloneIsAmbiguousEvenAtTruePose) {
    CloudType::Ptr rack(new CloudType());
    for (int k = 0; k < 12; ++k) addPillar(*rack, 8.0, 1.5 * k);
    rack->width = static_cast<uint32_t>(rack->size());
    rack->height = 1;
    const CloudType::Ptr scan = scanFrom(*rack, 2);
    const Result r = verifyStableStructure(freeze(rack), *scan, Eigen::Matrix4d::Identity());
    ASSERT_TRUE(r.valid);
    EXPECT_GT(r.coverage, 0.9);
    EXPECT_GE(r.alias_count, 1);
    EXPECT_LT(r.margin, 0.10);
    EXPECT_FALSE(r.constrained);
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T(1, 3) = 0.75;                        // 半个柱距: 对不上
    const Result half = verifyStableStructure(freeze(rack), *scan, T);
    EXPECT_LT(half.coverage, 0.5) << "错半个柱距对不上";
}

// 同一排货架加一面不平行于它的墙：错位一个柱距会丢了墙 → 有次峰差，能约束。
TEST(StableStructureVerifier, RackRowWithAWallIsConstrained) {
    CloudType::Ptr rack(new CloudType());
    for (int k = 0; k < 12; ++k) addPillar(*rack, 8.0, 1.5 * k);
    addWallY(*rack, 16.0, -2.0, 14.0);     // y = 16 的墙 (法向 −y), 沿 x: 与货架行垂直, 错位一个柱距就对不上
    rack->width = static_cast<uint32_t>(rack->size());
    rack->height = 1;
    const CloudType::Ptr scan = scanFrom(*rack, 2);
    const Result r = verifyStableStructure(freeze(rack), *scan, Eigen::Matrix4d::Identity());
    ASSERT_TRUE(r.valid);
    EXPECT_GE(r.margin, 0.10) << "错位一个柱距: 墙对不上";
    EXPECT_TRUE(r.constrained);
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T(1, 3) = 1.5;
    const Result shifted = verifyStableStructure(freeze(rack), *scan, T);
    EXPECT_LT(shifted.coverage, 0.7) << "错位一个柱距: 墙的点对不上";
    EXPECT_FALSE(shifted.constrained);
}

// P4 评审 A I6：次峰差是相对量 —— 新货物占了扫描的九成以上 (总分 0.08)、剩余稳定结构唯一且够多时仍能约束。
TEST(StableStructureVerifier, VeryLowCoverageStillConstrainsWhenUnique) {
    const CloudType::Ptr room = mkCornerRoom();
    CloudType::Ptr scan(new CloudType());
    *scan += *scanFrom(*room, 2);          // 稳定结构 (约 100 点)
    int goods = 0;
    for (double x = 0.2; x <= 3.0; x += 0.3)    // 新货物: 约 1200 点, 离任何稳定点都超过 0.3 m
        for (double y = -6.0; y <= 1.0; y += 0.3)
            for (double z = 0.2; z <= 1.8; z += 0.4) {
                scan->push_back(mkPt(x, y, z));
                ++goods;
            }
    scan->width = static_cast<uint32_t>(scan->size());
    scan->height = 1;
    const Result r = verifyStableStructure(freeze(room), *scan, Eigen::Matrix4d::Identity());
    ASSERT_TRUE(r.valid);
    EXPECT_GT(r.coverage, 0.03);
    EXPECT_LT(r.coverage, 0.16) << "总分很低";
    EXPECT_GE(r.effective, 30);
    EXPECT_GE(r.margin, 0.03) << "剩余结构唯一: 候选位姿都对不上";
    EXPECT_GE(r.margin, 0.3 * r.coverage) << "相对量: 最好的候选位姿至少丢掉三成稳定证据";
    EXPECT_TRUE(r.constrained) << "覆盖很低但稳定结构唯一、够多";
}

// P4 评审 A Minor：两面墙夹角只有 23° —— 落在两个扇区里, 但法向几乎一致, 只算一个方向。
TEST(StableStructureVerifier, NearlyParallelWallsAreOneDirection) {
    CloudType::Ptr walls(new CloudType());
    addWallX(*walls, 5.0, -6.0, 6.0);      // 法向 (−1, 0)
    const double a = 23.0 * kPi / 180.0;
    for (double t = -6.0; t <= 6.0 + 1e-9; t += 0.1)
        for (double z = 0.5; z <= 1.5; z += 0.5)
            walls->push_back(mkPt(1.0 + t * std::sin(a), -2.0 + t * std::cos(a), z,
                                  -std::cos(a), std::sin(a), 0.0));   // 方向从 +y 转 23°, 法向从 −x 转 23°
    walls->width = static_cast<uint32_t>(walls->size());
    walls->height = 1;
    const CloudType::Ptr scan = scanFrom(*walls, 2);
    const Result r = verifyStableStructure(freeze(walls), *scan, Eigen::Matrix4d::Identity());
    ASSERT_TRUE(r.valid);
    EXPECT_GE(r.sectors, 2) << "扇区判据 alone 会放过它";
    EXPECT_GT(r.normal_resultant, 0.95);
    EXPECT_FALSE(r.constrained);
}

// 底图没有法向：扇区数为 0、合矢量按 1, 永远不约束 (没有来源证明就不授权)。
TEST(StableStructureVerifier, ZeroNormalsNeverConstrain) {
    const CloudType::Ptr room = mkCornerRoom();
    CloudType::Ptr bare(new CloudType());
    for (const auto& p : room->points) bare->push_back(mkPt(p.x, p.y, p.z));
    bare->width = static_cast<uint32_t>(bare->size());
    bare->height = 1;
    const CloudType::Ptr scan = scanFrom(*bare, 2);
    const Result r = verifyStableStructure(freeze(bare), *scan, Eigen::Matrix4d::Identity());
    ASSERT_TRUE(r.valid);
    EXPECT_EQ(r.sectors, 0);
    EXPECT_DOUBLE_EQ(r.normal_resultant, 1.0);
    EXPECT_GE(r.effective, 30);
    EXPECT_FALSE(r.constrained);
}

// 参数校验：距离 / 范围 / 残差 / 抽样数为正, 比例在 (0, 1]; 非法时结果 invalid (不是悄悄按默认跑)。
TEST(StableStructureVerifier, InvalidParamsGiveInvalidResult) {
    const CloudType::Ptr room = mkCornerRoom();
    const CloudType::Ptr scan = scanFrom(*room, 2);
    EXPECT_TRUE(Params{}.valid());
    Params p;
    p.inlier_dist = 0.0;
    EXPECT_FALSE(p.valid());
    EXPECT_FALSE(verifyStableStructure(freeze(room), *scan, Eigen::Matrix4d::Identity(), p).valid);
    Params q;
    q.min_margin_rel = 1.5;
    EXPECT_FALSE(q.valid());
}

// T14 第一例的几何：底图整体覆盖只有 0.4（扫描里 60% 是新货物），剩余是分散的墙角和柱子 → 仍能约束。
TEST(StableStructureVerifier, LowTotalCoverageStillConstrains) {
    const CloudType::Ptr room = mkCornerRoom();
    CloudType::Ptr scan(new CloudType());
    *scan += *scanFrom(*room, 3);          // 稳定结构 (约 200 点)
    for (double x = 1.0; x <= 3.0; x += 0.5)    // 新货物 (约 275 点): 离任何稳定点都超过 0.3 m
        for (double y = -4.0; y <= 1.0; y += 0.5)
            for (double z = 0.2; z <= 1.8; z += 0.4) scan->push_back(mkPt(x, y, z));
    scan->width = static_cast<uint32_t>(scan->size());
    scan->height = 1;
    const Result r = verifyStableStructure(freeze(room), *scan, Eigen::Matrix4d::Identity());
    ASSERT_TRUE(r.valid);
    EXPECT_LT(r.coverage, 0.5) << "总分很低";
    EXPECT_GT(r.coverage, 0.2);
    EXPECT_GE(r.effective, 30);
    EXPECT_TRUE(r.constrained) << "剩余的墙角和柱子分散、可辨";
}

// 输入不足：稳定点为空、扫描为空 → 未知，不是通过也不是不通过。
TEST(StableStructureVerifier, InputsMissingIsInvalid) {
    const CloudType::Ptr room = mkCornerRoom();
    const CloudType::Ptr scan = scanFrom(*room, 2);
    FrozenStable none;
    EXPECT_FALSE(verifyStableStructure(none, *scan, Eigen::Matrix4d::Identity()).valid);
    CloudType::Ptr empty(new CloudType());
    EXPECT_FALSE(verifyStableStructure(freeze(room), *empty, Eigen::Matrix4d::Identity()).valid);
}

// 位姿偏了 0.5 m：残差与次峰差都能看出来。
TEST(StableStructureVerifier, HalfMetrePoseErrorIsVisible) {
    const CloudType::Ptr room = mkCornerRoom();
    const CloudType::Ptr scan = scanFrom(*room, 2);
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T(0, 3) = 0.5;
    const Result r = verifyStableStructure(freeze(room), *scan, T);
    ASSERT_TRUE(r.valid);
    EXPECT_FALSE(r.constrained);
    EXPECT_LT(r.coverage, 0.6);
}

// 冻结：有学习锚时只取学习锚；没有时取 W >= 阈值的点；范围外的不要。
TEST(StableStructureVerifier, FreezePrefersLearningAnchors) {
    CloudType::Ptr target(new CloudType());
    addPillar(*target, 6.0, 0.0);
    addPillar(*target, 6.0, 2.0);
    addPillar(*target, 6.0, 4.0);
    addPillar(*target, 60.0, 0.0);      // 范围外
    target->width = static_cast<uint32_t>(target->size());
    target->height = 1;
    ASSERT_EQ(target->size() % 4u, 0u);
    const size_t per = target->size() / 4;
    std::vector<float> w(target->size(), 0.5f);
    std::vector<uint8_t> anchor(target->size(), 0u);
    for (size_t i = 0; i < 2u * per; ++i) anchor[i] = 1u;      // 前两根柱子是学习锚
    const FrozenStable a = freezeStablePoints(target, &w, &anchor, 0.5f, Eigen::Vector3d::Zero(), 30.0);
    EXPECT_EQ(a.size(), 2u * per);
    EXPECT_TRUE(a.from_learning_anchors) << "学习锚: 有来源证明";
    std::vector<uint8_t> no_anchor(target->size(), 0u);
    std::vector<float> w2(target->size(), 0.5f);
    for (size_t i = per; i < 2u * per; ++i) w2[i] = 0.1f;      // 第二根柱子 W 低
    const FrozenStable b = freezeStablePoints(target, &w2, &no_anchor, 0.5f, Eigen::Vector3d::Zero(), 30.0);
    EXPECT_EQ(b.size(), 2u * per) << "没有学习锚: 取 W >= 阈值的点 (第一、三根柱子), 范围外的不要";
    EXPECT_FALSE(b.from_learning_anchors) << "退回的底图点: 没有来源证明";
    EXPECT_TRUE(freezeStablePoints(target, nullptr, nullptr, 0.5f, Eigen::Vector3d::Zero(), 30.0).empty());
}


// P4 复审 C-1: 货架行在地图里斜着放 (偏离坐标轴 22.5°)、柱子细 (r = 0.04)、柱距 2.7 m —— 周期向量必须从数据里取,
// 世界系 8 个方向的固定网格在这个朝向上整个漏掉 (方向差 22.5° 时 2.7 m 的位移横向偏 1 m)。
TEST(StableStructureVerifier, RackRowRotatedOffAxisIsNotConstrained) {
    const double a = 22.5 * kPi / 180.0, pitch = 2.7;
    for (const double yaw_deg : {10.0, 22.5, 41.0}) {
        const double a = yaw_deg * kPi / 180.0;
        CloudType::Ptr rack(new CloudType());
        CloudType::Ptr scan(new CloudType());
        for (int k = 0; k < 12; ++k) {
            const double px = 2.0 + pitch * k * std::cos(a), py = pitch * k * std::sin(a);
            addPillar(*rack, px, py, 0.04);
            addPillar(*scan, px - pitch * std::cos(a), py - pitch * std::sin(a));   // 位姿沿货架行错开一个柱距
        }
        rack->width = static_cast<uint32_t>(rack->size());
        rack->height = 1;
        const Result r = verifyStableStructure(freeze(rack), *scan, Eigen::Matrix4d::Identity());
        ASSERT_TRUE(r.valid) << yaw_deg;
        EXPECT_GT(r.coverage, 0.85) << "yaw=" << yaw_deg << ": 错位后仍能对上柱子";
        EXPECT_GE(r.alias_count, 1) << "yaw=" << yaw_deg << ": 斜置的周期被找到";
        EXPECT_LT(r.margin, 0.10) << "yaw=" << yaw_deg;
        EXPECT_FALSE(r.constrained) << "yaw=" << yaw_deg;
    }
}

// P4 复审 Minor 9: 相对次峰差的反例 —— 一面 8 m 长墙加一小段横向墙 (不到两成), 覆盖约 0.3: 沿墙平移仍保留八成以上的
// 稳定证据, 绝对次峰差落在 [0.03, 0.10) 里, 地板挡不住它, 是相对量 (不足 0.3 × 覆盖) 把它判成不约束的。
TEST(StableStructureVerifier, LongWallWithSmallCrossFeatureIsNotConstrained) {
    CloudType::Ptr stable(new CloudType());
    addWallX(*stable, 5.0, -3.0, 5.0);      // x = 5 的墙沿 y, 8 m (法向 -x)
    addWallY(*stable, 5.0, 4.0, 5.0);       // y = 5 的墙沿 x, 1 m (法向 -y): 横向特征只占一小块
    stable->width = static_cast<uint32_t>(stable->size());
    stable->height = 1;
    CloudType::Ptr scan(new CloudType());
    *scan += *stable;
    for (double x = 0.5; x <= 3.5; x += 0.5)     // 新货物: 离任何稳定点都超过 0.3 m
        for (double y = -4.0; y <= 4.0; y += 0.5)
            for (double z = 0.2; z <= 1.8; z += 0.4) scan->push_back(mkPt(x, y, z));
    scan->width = static_cast<uint32_t>(scan->size());
    scan->height = 1;
    const Result r = verifyStableStructure(freeze(stable), *scan, Eigen::Matrix4d::Identity());
    ASSERT_TRUE(r.valid);
    EXPECT_GT(r.coverage, 0.2);
    EXPECT_LT(r.coverage, 0.4);
    EXPECT_GE(r.sectors, 2);
    EXPECT_LE(r.normal_resultant, 0.95) << "扇区与法向分布这两关它是过的";
    EXPECT_GE(r.margin, 0.03) << "绝对量的地板挡不住它";
    EXPECT_LT(r.margin, 0.10);
    EXPECT_LT(r.margin, 0.3 * r.coverage_ref) << "相对量不足: 最好的候选位姿只丢了一小部分稳定证据";
    EXPECT_FALSE(r.constrained);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
