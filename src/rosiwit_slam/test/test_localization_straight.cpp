#include <gtest/gtest.h>
#include <cmath>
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

    static void prediction() {
        LocalizationPipeline lp;
        lp.m_initialized = true;
        lp.m_prior = std::make_unique<ConstantVelocityPrior>();
        lp.m_pose.time = 2.;
        lp.m_pose.trans.setZero();
        lp.m_pose.rot.setIdentity();
        lp.m_pose.vel.setZero();
        lp.updateSnapshotLocked();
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

}  // namespace rosiwit_slam
