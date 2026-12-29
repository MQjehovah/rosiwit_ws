#include <gtest/gtest.h>
#include <cmath>
#include <chrono>
#include "algorithms/localization/fusion/ekf_pose_fusion.h"
#include "algorithms/localization/motion_prior/ekf_motion_prior.h"
#include <memory>

#include "algorithms/localization/localization_pipeline.h"
#include "algorithms/localization/motion_prior/constant_velocity_prior.h"

namespace rosiwit_slam {

struct LocalizationTestAccess {
    static void deskew(double dx, double rotation_deg, bool timed, bool expected) {
        LocalizationPipeline lp;
        lp.m_pose.time = 1.0;
        lp.m_pose.trans.setZero();
        lp.m_pose.rot.setIdentity();
        PoseStamped end = lp.m_pose;
        end.time = 1.1;
        end.trans.x() = dx;
        end.rot = Eigen::AngleAxisd(rotation_deg * M_PI / 180., V3D::UnitZ()).toRotationMatrix();
        LidarFrame f;
        f.start_time = 1.;
        f.end_time = end.time;
        f.cloud.reset(new CloudType);
        const V3D wall(5., 0., 0.);
        for (int i = 0; i <= 100; ++i) {
            const double u = i * .01;
            const V3D measured = Eigen::AngleAxisd(-rotation_deg * M_PI / 180. * u, V3D::UnitZ())
                * (wall - end.trans * u);
            PointType q{};
            q.x = measured.x();
            q.y = measured.y();
            q.curvature = timed ? i : 0;
            f.cloud->push_back(q);
        }
        auto scan = lp.deskewScan(f, end);
        ASSERT_EQ(scan->size(), f.cloud->size());
        if (!expected) {
            EXPECT_EQ(scan, f.cloud);
            return;
        }
        for (const auto& q : *scan) {
            const V3D aligned = end.rot * V3D(q.x, q.y, q.z) + end.trans;
            EXPECT_LT((aligned - wall).norm(), 1e-5);
        }
    }

    static void freshness() {
        LocalizationPipeline lp;
        lp.m_initialized = true;
        lp.m_status = ILocalization::LOCALIZED;
        lp.m_last_match.fitness = .92;
        const double now = std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        lp.updateSnapshotLocked(5., now, true);
        ASSERT_EQ(lp.getStatus(), ILocalization::LOCALIZED);
        lp.m_imu_stamp = 8.;
        EXPECT_EQ(lp.getStatus(), ILocalization::LOST);
        EXPECT_DOUBLE_EQ(lp.confidence(), 0.);
        PoseStamped pose;
        Eigen::Matrix<double, 6, 6> cov;
        EXPECT_TRUE(lp.getPose(pose));
        EXPECT_FALSE(lp.getPoseWithCov(pose, cov));
        lp.updateSnapshotLocked(8., now, true);
        EXPECT_EQ(lp.getStatus(), ILocalization::LOST);
        lp.updateSnapshotLocked(8.1, now, false);
        lp.updateSnapshotLocked(8.2, now, true);
        EXPECT_EQ(lp.getStatus(), ILocalization::LOST);
        lp.updateSnapshotLocked(8.3, now, true);
        EXPECT_EQ(lp.getStatus(), ILocalization::LOCALIZED);
        lp.m_scan_wall = now - 3.;
        EXPECT_EQ(lp.getStatus(), ILocalization::LOST);
    }

    static void prediction() {
        LocalizationPipeline lp;
        lp.m_initialized = true;
        lp.m_prior = std::make_unique<ConstantVelocityPrior>();
        lp.m_pose.time = 2.;
        lp.m_pose.trans.setZero();
        lp.m_pose.rot.setIdentity();
        lp.m_pose.vel.setZero();
        lp.updateSnapshotLocked(-1., -1., false);
        auto raw = lp.m_pose;
        raw.trans.x() = .35;
        raw.rot = Eigen::AngleAxisd(.17, V3D::UnitZ()).toRotationMatrix();
        lp.m_prior->reset(raw);
        PoseStamped pred;
        for (double dt : {0., .0005, .02, .05}) {
            ASSERT_TRUE(lp.predictAt(2. + dt, pred));
            EXPECT_DOUBLE_EQ(pred.time, 2. + dt);
            EXPECT_LE(pred.trans.norm(), lp.m_out_v_max * dt + 1e-8);
            EXPECT_LE(std::abs(std::atan2(pred.rot(1,0), pred.rot(0,0))),
                      lp.m_out_wz_max * dt + 1e-8);
        }
    }
};

TEST(LocalizationStraight, DeskewsTranslationAcrossAngleThreshold) {
    for (double d : {-.08, .04, .08})
        for (double a : {0., .19, .21}) LocalizationTestAccess::deskew(d, a, true, true);
}

TEST(LocalizationStraight, SkipsStationaryMissingTimeAndJumps) {
    LocalizationTestAccess::deskew(.001, 0., true, false);
    LocalizationTestAccess::deskew(.08, 0., false, false);
    LocalizationTestAccess::deskew(1., 0., true, false);
}

TEST(LocalizationStraight, PublishedPoseBoundsHighRatePrediction) {
    LocalizationTestAccess::prediction();
}

TEST(LocalizationStraight, MovingPriorDoesNotAccumulateOneBadMatch) {
    PlanarMatchConsensus c;
    for (int i = 0; i < 10; ++i) {
        const double x = i * .08;
        const double bad = i == 5 ? .35 : 0.;
        EXPECT_EQ(c.confirm(.1 * i, x, 0., x + bad, 0.), i != 5);
    }
}

TEST(LocalizationStraight, OnlyConsecutiveDistinctCandidatesCanSwitch) {
    PlanarMatchConsensus c;
    ASSERT_TRUE(c.confirm(0., 0., 0., 0., 0.));
    EXPECT_FALSE(c.confirm(.1, .08, 0., .43, 0.));
    EXPECT_FALSE(c.confirm(.1, .08, 0., .43, 0.));
    EXPECT_FALSE(c.confirm(.2, .16, 0., .51, 0.));
    c.cancelPending();
    EXPECT_FALSE(c.confirm(.4, .32, 0., .67, 0.));
    EXPECT_FALSE(c.confirm(.5, .40, 0., .75, 0.));
    EXPECT_TRUE(c.confirm(.6, .48, 0., .83, 0.));
}

TEST(LocalizationStraight, RejectInvalidAndReorderedScansBeforeUpdatingState) {
    LocalizationPipeline lp;
    LidarFrame f;
    f.start_time = 4.9;
    f.end_time = 5.;
    EXPECT_TRUE(lp.processLidar(f));
    EXPECT_FALSE(lp.processLidar(f));
    f.start_time = 4.8;
    f.end_time = 4.9;
    EXPECT_FALSE(lp.processLidar(f));
    f.start_time = 1.;
    f.end_time = 1.1;
    EXPECT_FALSE(lp.processLidar(f));
    f.start_time = 5.2;
    f.end_time = 5.1;
    EXPECT_FALSE(lp.processLidar(f));
    f.start_time = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(lp.processLidar(f));
    f.start_time = 5.;
    EXPECT_TRUE(lp.processLidar(f));
}

TEST(LocalizationStraight, ScanOutageRequiresConsecutiveFixes) {
    LocalizationTestAccess::freshness();
}

TEST(LocalizationStraight, ReadOnlyHistoryCannotReopenMatchWindow) {
    EkfPoseFusion f;
    PoseFusionConfig cfg;
    cfg.chi2_gate = 0.;
    f.configure(cfg);
    PoseStamped p;
    p.time = 3.;
    f.reset(p);
    p.trans.x() = .1;
    const Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Identity() * 1e-4;
    f.onMatch(p, cov, MatchResult{});
    ASSERT_GT(f.predict(3.).trans.x(), .01);
    EXPECT_NEAR(f.predict(3.).trans.x(), f.predict(3.00001).trans.x(), 1e-8);
    IMUSample imu;
    imu.acc = V3D(0., 0., 9.81);
    imu.gyro = V3D(0., 0., .5);
    for (int i = 0; i <= 20; ++i) {
        imu.time = 3. + .01 * i;
        f.onImu(imu);
    }
    p = f.predict(3.18);
    f.onMatch(p, cov, MatchResult{});
    ASSERT_TRUE(f.covers(3.14));
    EXPECT_FALSE(f.covers(2.99));
    EXPECT_FALSE(f.covers(3.41));
    const M3D dr = f.predict(3.14).rot.transpose() * f.predict(3.18).rot;
    EXPECT_NEAR(std::atan2(dr(1,0), dr(0,0)), .02, 1e-5);
    p.time = 3.14;
    f.onMatch(p, cov, MatchResult{});
    EXPECT_EQ(f.diag().rejected_stale, 1);
}

TEST(LocalizationStraight, SlowSpinIsNotStaticAndTailAnchorIsContinuous) {
    MotionPriorConfig cfg;
    cfg.use_odom = true;
    cfg.imu_calib_samples = 200;
    cfg.static_gyro_std = .02;
    cfg.static_accel_std = .15;
    cfg.gravity = 9.81;
    for (double w : {-.1, .1, .03, 0.}) {
        EkfMotionPrior prior;
        prior.configure(cfg);
        PoseStamped p;
        p.time = 1.;
        prior.reset(p);
        IMUSample imu;
        imu.acc = V3D(0., 0., 9.81);
        imu.gyro = V3D(0., 0., w + .01);
        for (int i = 1; i <= 200; ++i) {
            imu.time = 1. + i * .005;
            prior.onImu(imu);
            if (i % 4 == 0) {
                p.time = imu.time;
                p.rot = Eigen::AngleAxisd(w * (p.time - 1.), V3D::UnitZ()).toRotationMatrix();
                prior.onOdom(p);
            }
        }
        EXPECT_NEAR(prior.gyroBiasZ(), w == 0. ? .01 : 0., 1e-7);
        p.trans.x() = .06;
        prior.onAnchor(p);
        EXPECT_NEAR(prior.predict(2.).trans.x(), .06, 1e-8);
        EXPECT_NEAR(prior.predict(2.00001).trans.x(), .06, 1e-6);
    }
}

}  // namespace rosiwit_slam
