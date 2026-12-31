#include <gtest/gtest.h>
#include "algorithms/localization/landmark/corridor_fingerprint.h"
#include "algorithms/localization/corridor_monitor.h"

namespace {
using namespace rosiwit_slam;
using namespace corridor_fp;
struct Point {
    double x, y, z;
};
using Cloud = std::vector<Point>;

Cloud corridor(int pattern = 1, double right_shift = 0.) {
    Cloud c;
    for (int i = -180; i <= 180; ++i) {
        for (int j = 0; j < 6; ++j) {
            const double z = j % 3 == 0 ? .3 : j % 3 == 1 ? .9 : 1.7;
            const bool detail = pattern == 2 ? std::abs(i % 20) == 0 || (i + 1) % 20 == 0
                                             : pattern == 1 && (std::abs(i + 67 - 5 * j) <= 2 ||
                                                                std::abs(i - 11 - 2 * j) <= 1 ||
                                                                std::abs(i - 85 + 4 * j) <= 3);
            c.push_back(
                {.1 * i + (j >= 3 ? right_shift : 0.), (j >= 3 ? -1 : 1) * (detail ? 1.74 : 2.), z});
        }
    }
    return c;
}

Cloud view(const Cloud& map, double x) {
    Cloud c;
    for (const auto& p : map)
        if (std::abs(p.x - x) < 10.) c.push_back({p.x - x, p.y, p.z});
    return c;
}

Observation sample(Tracker& t, const Cloud& map, const Cloud& scan, double x, double time,
                   Vec axis = Vec::UnitX()) {
    return t.observe(map, scan, {x, 0, 0}, Eigen::Matrix3d::Identity(), axis, time);
}

TEST(CorridorFingerprint, CrossViewSignCacheAndReversal) {
    const Cloud map = corridor();
    for (double shift : {-.8, 1.5}) {
        Tracker t;
        auto first = sample(t, map, view(map, 0), -shift, 1);
        ASSERT_TRUE(first.result.valid) << first.result.reason;
        EXPECT_NEAR(first.result.offset, shift, .03);
        EXPECT_TRUE(first.rebuilt);
        EXPECT_FALSE(first.confirmed);
        EXPECT_FALSE(sample(t, map, view(map, 0), -shift, 1.1).sampled);
        EXPECT_FALSE(sample(t, map, view(map, 0), -shift, 1.3).confirmed);
        auto second = sample(t, map, view(map, .5), .5 - shift, 1.6, -Vec::UnitX());
        EXPECT_TRUE(second.confirmed) << second.result.reason;
        EXPECT_FALSE(second.rebuilt);
        EXPECT_NEAR(second.result.offset, shift, .03);
        EXPECT_FALSE(sample(t, map, view(map, .5), .5 - shift, 1.9).confirmed);
        EXPECT_FALSE(sample(t, map, view(map, 1.), 1. - shift, .5).confirmed);
        t.reset();
        EXPECT_FALSE(sample(t, map, view(map, 1.5), 1.5 - shift, 1.).confirmed);
    }
}

TEST(CorridorFingerprint, SparseTargetAgainstDenseScan) {
    const auto dense = corridor();
    Cloud sparse;
    for (size_t i = 0; i < dense.size(); ++i)
        if ((i / 6) % 3 == 0) sparse.push_back(dense[i]);  // 0.30 m longitudinal sampling
    Tracker t;
    auto a = sample(t, sparse, view(dense, 0), -.7, 1.);
    ASSERT_TRUE(a.result.valid) << a.result.reason << " " << a.result.score << " " << a.result.second;
    EXPECT_NEAR(a.result.offset, .7, .12);
}

TEST(CorridorFingerprint, RotatedWorldAndSensorHeight) {
    auto map = corridor();
    auto scan = view(map, 0);
    for (auto& p : map) {
        std::swap(p.x, p.y);
        p.x = -p.x;
    }
    for (auto& p : scan) p.z -= .85;
    Tracker t;
    const auto R = Eigen::AngleAxisd(.5 * M_PI, Vec::UnitZ()).toRotationMatrix();
    auto a = t.observe(map, scan, {0., -.9, .85}, R, Vec::UnitY(), 1.);
    ASSERT_TRUE(a.result.valid) << a.result.reason;
    EXPECT_NEAR(a.result.offset, .9, .03);
}

TEST(CorridorFingerprint, RepeatedDoorsFlatWallsBoundaryAndSideConflict) {
    Tracker t;
    auto map = corridor(2);
    EXPECT_STREQ(sample(t, map, view(map, 0), 0., 1.).result.reason, "ambiguous");
    t.reset();
    map = corridor(0);
    EXPECT_FALSE(sample(t, map, view(map, 0), 0., 2.).result.valid);
    t.reset();
    map = corridor();
    EXPECT_STREQ(sample(t, map, view(map, 0), -3., 3.).result.reason, "boundary");
    auto inconsistent = view(corridor(1, 1.), 0.);
    t.cfg.min_score = .4;
    EXPECT_STREQ(sample(t, map, inconsistent, 0., 4.).result.reason, "side_conflict");
}

TEST(CorridorFingerprint, OnlyTraversedBandIsFreeAndForegroundMasksBackground) {
    Config c;
    Profile map(c, 50), live(c, 50);
    for (int i = -40; i <= 40; ++i)
        for (double z : {.3, .9, 1.7}) map.point(i * .1, 2., z);
    map.finishMap();
    live.ray({0, 0, .9}, {0, 1., .9}, map.wall);
    EXPECT_FALSE(live.cell(50, 1).seen());
    live.ray({0, 0, .9}, {0, 4., .9}, map.wall);
    EXPECT_TRUE(live.cell(50, 1).free);
    for (int j : {0, 2, 3, 4, 5}) EXPECT_FALSE(live.cell(50, j).seen());
    live.point(0, 1., .9);
    live.describe(map.wall);
    EXPECT_EQ(scoreAt(map, live, 0, 0, 100).overlap, 0.);
    EXPECT_LT(live.feature(50, 1).depth, 0.);
}

TEST(CorridorFingerprint, NoConfirmationOnSlipStaleOrInterruptedEvidence) {
    Views v;
    Config c;
    c.min_baseline_m = .15;
    Result r;
    r.valid = true;
    EXPECT_FALSE(v.confirm(c, r, 0, 1));
    r.offset = -.19;
    EXPECT_FALSE(v.confirm(c, r, .19, 2));
    EXPECT_FALSE(v.confirm(c, r, .5, 10));
    EXPECT_FALSE(v.confirm(c, Result{}, .8, 11));
    EXPECT_FALSE(v.confirm(c, r, 1., 12));
    EXPECT_TRUE(v.confirm(c, r, 1.5, 13));
}

CorridorMonitor entered() {
    CorridorMonitor m;
    CorridorConfig c;
    c.exit_verify_s = 1.;
    c.exit_frames = 2;
    c.suspect_frames = 1;
    c.enter_travel_m = .5;
    m.configure(c);
    CorridorInput i;
    i.converged = i.trans_valid = true;
    i.trans_ratio = .01;
    i.weak_dir = Vec::UnitY();
    m.update(i);
    i.pos.y() = 1.;
    i.time = 1.;
    EXPECT_TRUE(m.update(i).entered);
    return m;
}

CorridorInput recovery(double time) {
    CorridorInput i;
    i.time = time;
    i.converged = i.trans_valid = i.exit_observation_ok = true;
    i.trans_ratio = .8;
    i.weak_dir = Vec::UnitX();
    i.pos.y() = 1.;
    return i;
}

TEST(CorridorExit, FreezeAxisAndRequireContinuousAcceptedObservations) {
    auto m = entered();
    auto a = m.update(recovery(1.1));
    EXPECT_TRUE(a.verifying_exit);
    EXPECT_DOUBLE_EQ(a.dir_y, 1.);
    EXPECT_FALSE(m.update(recovery(1.6)).exited);
    auto bad = recovery(1.8);
    bad.exit_observation_ok = false;
    EXPECT_FALSE(m.update(bad).exited);
    EXPECT_FALSE(m.update(recovery(2.)).exited);
    EXPECT_FALSE(m.update(recovery(2.6)).exited);
    EXPECT_TRUE(m.update(recovery(3.1)).exited);
}

TEST(CorridorExit, MissingFeaturesDoNotLatchAnIsolatedConflictForever) {
    auto m = entered();
    auto i = recovery(1.2);
    i.axis_conflict = true;
    EXPECT_FALSE(m.update(i).exited);
    for (double time : {1.6, 2.2, 2.8}) {
        auto a = m.update(recovery(time));
        EXPECT_FALSE(a.exit_failed);
        EXPECT_FALSE(a.exited);
    }
    EXPECT_TRUE(m.update(recovery(3.3)).exited);
}

TEST(CorridorExit, FreshConfirmationReleasesAndPersistentConflictFails) {
    auto m = entered();
    auto i = recovery(1.2);
    i.axis_verified = true;
    EXPECT_FALSE(m.update(i).exited);
    EXPECT_TRUE(m.update(recovery(1.5)).exited);
    m = entered();
    i.axis_verified = false;
    i.axis_conflict = true;
    EXPECT_FALSE(m.update(i).exited);
    EXPECT_FALSE(m.update(recovery(1.9)).exited);
    i.time = 2.4;
    auto a = m.update(i);
    EXPECT_TRUE(a.exit_failed);
    EXPECT_EQ(a.state, CorridorState::Corridor);
    i.time = 2.6;
    i.axis_conflict = false;
    i.axis_verified = true;
    EXPECT_TRUE(m.update(i).exited);
}
}  // namespace
