// test/test_view_voting.cpp
//
// 采集时的计票单位（任务书 4.1；持久工作图设计 5.2）：
//   视角号在采集时按采集顺序和连续局部运动生成，不在后台按任务出队顺序或修正后的位姿重新生成；
//   重锚、瞬移和切图不能被解释为走了 2 m。frame / session / day 三种兼容单位保持原有语义。
#include <gtest/gtest.h>

#include <cmath>
#include <utility>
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

// catkin_add_gtest (melodic) 不链 gtest_main: 自带 main, 与其它在 catkin 下登记的核心测试一致。
int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
