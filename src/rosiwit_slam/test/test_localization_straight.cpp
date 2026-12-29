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
    static void verifyEmptyHeightBand() {
        LocalizationPipeline lp;
        auto& c = lp.m_matcher_cfg;
        c.match_z_filter = c.crop_r_valid = true;
        c.crop_r.setIdentity();
        c.crop_t = V3D(0., 0., .8);
        c.match_z_min = .15;
        c.match_z_max = 2.;
        LidarFrame f;
        f.cloud.reset(new CloudType);
        PointType p{};
        p.x = 1.;
        p.z = -.8f;
        f.cloud->push_back(p);
        p.z = 1.5f;
        f.cloud->push_back(p);
        CloudType::Ptr full;
        const auto cropped = lp.prepareScan(f, PoseStamped{}, &full, nullptr);
        ASSERT_TRUE(full);
        EXPECT_EQ(2u, full->size());
        ASSERT_TRUE(cropped);
        EXPECT_TRUE(cropped->empty());
        c.match_z_filter = false;
        EXPECT_EQ(2u, lp.prepareScan(f, PoseStamped{}, nullptr, nullptr)->size());
    }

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

    static void splitMount() {
        LocalizationPipeline lp;
        const M3D r_bi = (Eigen::AngleAxisd(.65, V3D::UnitX()) *
                          Eigen::AngleAxisd(.3, V3D::UnitZ())).toRotationMatrix();
        const V3D t_bi(.42, -.03, .9);
        const M3D r_il = Eigen::AngleAxisd(-.45, V3D::UnitY()).toRotationMatrix();
        const V3D t_il(.08, .04, -.06);
        lp.setMountExtrinsic(r_bi * r_il, r_il,
                             t_il, r_bi * t_il + t_bi);
        EXPECT_TRUE(lp.m_base_r.isApprox(r_bi, 1e-9));
        EXPECT_TRUE(lp.m_mount_t.isApprox(t_bi, 1e-9));
        EXPECT_TRUE(lp.m_fusion_cfg.up_body.isApprox(r_bi.transpose() * V3D::UnitZ(), 1e-9));
        EXPECT_TRUE(lp.m_motion_cfg.lever_arm.isApprox(r_bi.transpose() * t_bi, 1e-9));
        EXPECT_TRUE(lp.m_matcher_cfg.crop_r.isApprox(r_bi, 1e-9));
        EXPECT_TRUE(lp.m_matcher_cfg.crop_t.isApprox(t_bi, 1e-9));

        lp.m_matcher_cfg.match_z_filter = false;
        LocalizationPipeline::DeskewModel dm;
        dm.valid = true;
        dm.span_ms = 100.;
        dm.qf = Eigen::Quaterniond(r_bi);
        dm.q1 = Eigen::Quaterniond(Eigen::AngleAxisd(.16, V3D::UnitZ()) * r_bi);
        dm.tf = t_bi;
        dm.te = Eigen::AngleAxisd(.16, V3D::UnitZ()) * t_bi;
        LidarFrame frame;
        frame.cloud.reset(new CloudType);
        auto beams = std::make_shared<BeamTable>();
        const V3D target(3., -1., 1.3);
        for (double u : {0., .5, 1.}) {
            const V3D t = dm.tf + u * (dm.te - dm.tf);
            const V3D point = r_il.transpose() *
                (dm.qf.slerp(u, dm.q1).conjugate() * (target - t) - t_il);
            PointType p{};
            p.x = point.x(); p.y = point.y(); p.z = point.z();
            p.curvature = u * dm.span_ms;
            frame.cloud->push_back(p);
            Beam b;
            b.x = p.x; b.y = p.y; b.z = p.z; b.t_ms = p.curvature;
            b.flags = kBeamValid | kBeamCarve;
            beams->beams.push_back(b);
        }
        frame.beams = beams;
        const auto scan = lp.prepareScan(frame, PoseStamped{}, nullptr, &dm);
        const auto rays = lp.prepareBeams(frame, dm);
        ASSERT_TRUE(rays);
        ASSERT_EQ(scan->size(), 3u);
        ASSERT_EQ(rays->rays.size(), 3u);
        for (size_t i = 0; i < 3; ++i) {
            const auto& p = scan->points[i];
            const auto& ray = rays->rays[i];
            const V3D hit = (ray.origin + ray.dir * ray.range).cast<double>();
            EXPECT_LT((dm.q1 * V3D(p.x,p.y,p.z) + dm.te - target).norm(), 2e-6);
            EXPECT_LT((dm.q1 * hit + dm.te - target).norm(), 2e-6);
            const double u = .5 * i;
            const V3D origin = dm.qf.slerp(u, dm.q1) * t_il + dm.tf + u * (dm.te - dm.tf);
            EXPECT_LT((dm.q1 * ray.origin.cast<double>() + dm.te - origin).norm(), 2e-6);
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

TEST(LocalizationStraight, EmptyHeightBandPreservesOnlyTheGroundInput) {
    LocalizationTestAccess::verifyEmptyHeightBand();
}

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

TEST(LocalizationStraight, SplitImuLidarUsesOneBodyFrameForMatchesAndBeams) {
    LocalizationTestAccess::splitMount();
}

TEST(LocalizationStraight, RotationAboutStationaryBaseHasNoTranslation) {
    const M3D mount = (Eigen::AngleAxisd(1.5, V3D::UnitZ()) *
                       Eigen::AngleAxisd(.7, V3D::UnitX())).toRotationMatrix();
    const V3D offset(.42, -.03, .95);
    const V3D lever = mount.transpose() * offset;
    const V3D up = mount.transpose() * V3D::UnitZ();
    PoseStamped seed;
    seed.time = 1.;
    seed.rot = mount;
    seed.trans = offset;
    MotionPriorConfig mc;
    PoseFusionConfig fc;
    mc.imu_calib_samples = 0;
    mc.max_dt = .1;
    mc.lever_valid = fc.lever_valid = true;
    mc.up_body_valid = fc.up_body_valid = true;
    mc.lever_arm = fc.lever_arm = lever;
    mc.r_base_lidar = fc.r_base_lidar = mount;
    mc.up_body = fc.up_body = up;
    EkfMotionPrior prior;
    EkfPoseFusion fusion;
    prior.configure(mc); fusion.configure(fc);
    prior.reset(seed); fusion.reset(seed);
    IMUSample imu;
    imu.acc = 9.81 * up;
    imu.gyro = 1.5 * up;
    for (int i = 0; i <= 100; ++i) {
        imu.time = 1. + i * .02;
        prior.onImu(imu);
        fusion.onImu(imu);
    }
    const auto check = [&](double t) {
        for (const auto& p : {prior.predict(t), fusion.predict(t)}) {
            EXPECT_LT((p.trans - p.rot * lever).norm(), 1e-8) << "t=" << t;
            EXPECT_NEAR(p.time, t, 1e-8);
        }
    };
    check(3.);
    check(3.18);
    imu.time = 3.45;
    prior.onImu(imu);
    fusion.onImu(imu);
    check(3.45);
}

TEST(LocalizationStraight, AheadOfImuYawFixKeepsTheRotationCenterStationary) {
    const V3D lever(.42, -.03, .95);
    PoseStamped seed;
    seed.time = 1.;
    seed.rot.setIdentity();
    seed.trans = lever;
    MotionPriorConfig mc;
    PoseFusionConfig fc;
    mc.imu_calib_samples = 0;
    mc.lever_valid = fc.lever_valid = true;
    mc.lever_arm = fc.lever_arm = lever;
    mc.r_base_lidar.setIdentity();
    fc.r_base_lidar.setIdentity();
    mc.up_body_valid = fc.up_body_valid = true;
    mc.up_body = fc.up_body = V3D::UnitZ();
    fc.chi2_gate = 0.;
    fc.reject_in_place_trans = true;
    fc.in_place_yaw_step_deg = 1.;
    EkfMotionPrior prior;
    EkfPoseFusion fusion;
    prior.configure(mc); fusion.configure(fc);
    prior.reset(seed); fusion.reset(seed);
    const Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Identity() * .001;
    fusion.onMatch(seed, cov, MatchResult{});
    IMUSample imu;
    imu.acc = 9.81 * V3D::UnitZ();
    imu.gyro = V3D::UnitZ();
    for (double t : {1., 1.02, 1.04}) {
        imu.time = t;
        prior.onImu(imu);
        fusion.onImu(imu);
    }
    PoseStamped fix = prior.predict(1.14);
    fix.rot = Eigen::AngleAxisd(.08, V3D::UnitZ()) * fix.rot;
    fix.trans = fix.rot * lever;
    prior.onAnchor(fix);
    fusion.onMatch(fix, cov, MatchResult{});
    ASSERT_EQ(1, fusion.diag().rejected_in_place);
    EXPECT_LT((prior.predict(fix.time).trans - fix.trans).norm(), 1e-8);
    for (double t : {1.04, 1.14}) {
        for (const auto& p : {prior.predict(t), fusion.predict(t)})
            EXPECT_LT((p.trans - p.rot * lever).norm(), 1e-8) << "t=" << t;
    }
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
