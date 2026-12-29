#include <gtest/gtest.h>
#include <Eigen/Eigen>
#include <cmath>
#include "algorithms/ceres_backend/ceres_backend.h"

using namespace rosiwit_slam;

TEST(CeresBackendTest, EmptyInit) {
    CeresBackend backend;
    EXPECT_TRUE(backend.init("nonexistent.yaml"));

    std::vector<PoseStamped> poses;
    EXPECT_FALSE(backend.getUpdatedPoses(poses));

    EXPECT_FALSE(backend.optimize());
}

TEST(CeresBackendTest, SingleKeyframe) {
    CeresBackend backend;
    backend.init("nonexistent.yaml");

    KeyFrame kf;
    kf.id = "0";
    kf.pose.trans = Eigen::Vector3d(0, 0, 0);
    kf.pose.rot = Eigen::Matrix3d::Identity();
    backend.addKeyFrame(kf);

    EXPECT_FALSE(backend.optimize());

    std::vector<PoseStamped> poses;
    EXPECT_TRUE(backend.getUpdatedPoses(poses));
    ASSERT_EQ(poses.size(), 1);
}

TEST(CeresBackendTest, ThreeKeyframesOdometryOnly) {
    CeresBackend backend;
    backend.init("nonexistent.yaml");

    KeyFrame kf0;
    kf0.id = "0";
    kf0.pose.trans = Eigen::Vector3d(0, 0, 0);
    kf0.pose.rot = Eigen::Matrix3d::Identity();
    backend.addKeyFrame(kf0);

    KeyFrame kf1;
    kf1.id = "1";
    kf1.pose.trans = Eigen::Vector3d(1, 0, 0);
    kf1.pose.rot = Eigen::Matrix3d::Identity();
    backend.addKeyFrame(kf1);

    KeyFrame kf2;
    kf2.id = "2";
    kf2.pose.trans = Eigen::Vector3d(2, 0, 0);
    kf2.pose.rot = Eigen::Matrix3d::Identity();
    backend.addKeyFrame(kf2);

    ASSERT_TRUE(backend.optimize());

    std::vector<PoseStamped> poses;
    ASSERT_TRUE(backend.getUpdatedPoses(poses));
    ASSERT_EQ(poses.size(), 3);

    EXPECT_NEAR(poses[0].trans.x(), 0.0, 1e-6);
    EXPECT_NEAR(poses[0].trans.y(), 0.0, 1e-6);
    EXPECT_NEAR(poses[0].trans.z(), 0.0, 1e-6);

    EXPECT_NEAR(poses[1].trans.x(), 1.0, 1e-6);
    EXPECT_NEAR(poses[1].trans.y(), 0.0, 1e-6);
    EXPECT_NEAR(poses[1].trans.z(), 0.0, 1e-6);

    EXPECT_NEAR(poses[2].trans.x(), 2.0, 1e-6);
    EXPECT_NEAR(poses[2].trans.y(), 0.0, 1e-6);
    EXPECT_NEAR(poses[2].trans.z(), 0.0, 1e-6);
}

TEST(CeresBackendTest, LoopClosureConstraint) {
    CeresBackend backend;
    backend.init("nonexistent.yaml");

    KeyFrame kf0;
    kf0.id = "0";
    kf0.pose.trans = Eigen::Vector3d(0, 0, 0);
    kf0.pose.rot = Eigen::Matrix3d::Identity();
    backend.addKeyFrame(kf0);

    KeyFrame kf1;
    kf1.id = "1";
    kf1.pose.trans = Eigen::Vector3d(1.0, 0.1, 0);
    kf1.pose.rot = Eigen::Matrix3d::Identity();
    backend.addKeyFrame(kf1);

    KeyFrame kf2;
    kf2.id = "2";
    kf2.pose.trans = Eigen::Vector3d(1.9, 0.2, 0);
    kf2.pose.rot = Eigen::Matrix3d::Identity();
    backend.addKeyFrame(kf2);

    Constraint loop;
    loop.from_kf = "0";
    loop.to_kf = "2";
    loop.relative_pose.trans = Eigen::Vector3d(2, 0, 0);
    loop.relative_pose.rot = Eigen::Matrix3d::Identity();
    // 两段里程计各 sigma=0.10m，强回环 sigma=0.05m，cov 传方差。
    loop.cov = 0.05 * 0.05;
    backend.addConstraints({loop});

    ASSERT_TRUE(backend.optimize());

    std::vector<PoseStamped> poses;
    ASSERT_TRUE(backend.getUpdatedPoses(poses));
    ASSERT_EQ(poses.size(), 3);

    EXPECT_NEAR(poses[2].trans.x(), 2.0, 0.1);
    EXPECT_NEAR(poses[2].trans.y(), 0.0, 0.05);
}

TEST(CeresBackendTest, AddedPoseConstraintBeforeKeyframe) {
    CeresBackend backend;
    backend.init("nonexistent.yaml");

    Constraint c;
    c.from_kf = "0";
    c.to_kf = "1";
    c.relative_pose.trans = Eigen::Vector3d(1, 0, 0);
    c.relative_pose.rot = Eigen::Matrix3d::Identity();
    // 与单段里程计等方差，两条约束的折中解应在 0.75m 附近。
    c.cov = 0.10 * 0.10;
    backend.addConstraints({c});

    KeyFrame kf0;
    kf0.id = "0";
    kf0.pose.trans = Eigen::Vector3d(0, 0, 0);
    kf0.pose.rot = Eigen::Matrix3d::Identity();
    backend.addKeyFrame(kf0);

    KeyFrame kf1;
    kf1.id = "1";
    kf1.pose.trans = Eigen::Vector3d(0.5, 0, 0);
    kf1.pose.rot = Eigen::Matrix3d::Identity();
    backend.addKeyFrame(kf1);

    ASSERT_TRUE(backend.optimize());

    std::vector<PoseStamped> poses;
    ASSERT_TRUE(backend.getUpdatedPoses(poses));
    ASSERT_EQ(poses.size(), 2);

    EXPECT_NEAR(poses[1].trans.x(), 0.75, 0.05);
}

TEST(CeresBackendTest, UpdateExistingKeyframe) {
    CeresBackend backend;
    backend.init("nonexistent.yaml");

    KeyFrame kf0;
    kf0.id = "0";
    kf0.pose.trans = Eigen::Vector3d(0, 0, 0);
    kf0.pose.rot = Eigen::Matrix3d::Identity();
    backend.addKeyFrame(kf0);

    KeyFrame kf0_updated;
    kf0_updated.id = "0";
    kf0_updated.pose.trans = Eigen::Vector3d(5, 0, 0);
    kf0_updated.pose.rot = Eigen::Matrix3d::Identity();
    backend.addKeyFrame(kf0_updated);

    KeyFrame kf1;
    kf1.id = "1";
    kf1.pose.trans = Eigen::Vector3d(6, 0, 0);
    kf1.pose.rot = Eigen::Matrix3d::Identity();
    backend.addKeyFrame(kf1);

    ASSERT_TRUE(backend.optimize());

    std::vector<PoseStamped> poses;
    ASSERT_TRUE(backend.getUpdatedPoses(poses));
    ASSERT_EQ(poses.size(), 2);

    EXPECT_NEAR(poses[0].trans.x(), 5.0, 1e-6);
    EXPECT_NEAR(poses[1].trans.x(), 6.0, 1e-6);
}

// 2D 部分可观测回环: 两个轴都强可观测时, 正交方向的大误差也必须被一致性守卫剔除;
// 旧实现只检查信息矩阵主特征轴, 各向同性时主方向任意, 另一个轴错了也不会被剔除.
TEST(CeresBackendTest, Drops2DLoopWithLargeOrthogonalResidual) {
    CeresBackend backend;
    backend.init("nonexistent.yaml");

    for (int i = 0; i < 3; ++i) {
        KeyFrame kf;
        kf.id = std::to_string(i);
        kf.pose.trans = Eigen::Vector3d(static_cast<double>(i), 0.0, 0.0);
        kf.pose.rot = Eigen::Matrix3d::Identity();
        backend.addKeyFrame(kf);
    }

    Constraint loop;
    loop.from_kf = "0";
    loop.to_kf = "2";
    loop.m2d_x = 2.0;
    loop.m2d_y = 3.0;   // 坏回环: 正交方向偏 3m
    loop.m2d_yaw = 0.0;
    loop.relative_pose.trans = Eigen::Vector3d(2.0, 3.0, 0.0);
    loop.relative_pose.rot = Eigen::Matrix3d::Identity();
    loop.cov = 0.1;
    loop.w_xx = 1.0 / 0.06;
    loop.w_xy = 0.0;
    loop.w_yy = 1.0 / 0.06;
    loop.w_yaw = 1.0 / (0.5 * M_PI / 180.0);
    backend.addConstraints({loop});

    ASSERT_TRUE(backend.optimize());
    std::vector<PoseStamped> poses;
    ASSERT_TRUE(backend.getUpdatedPoses(poses));
    ASSERT_EQ(poses.size(), 3u);
    EXPECT_NEAR(poses[2].trans.x(), 2.0, 0.05);
    EXPECT_LT(std::fabs(poses[2].trans.y()), 0.05)
        << "bad 2D loop with 3m orthogonal error must be dropped; y=" << poses[2].trans.y();
}

// 扩展建图: 旧图关键帧作为固定锚点, 新会话与旧图的 2D 回环应能把会话轨迹拉回锚点.
TEST(CeresBackendTest, PriorAnchorConstrainsSessionTrajectory) {
    CeresBackend backend;
    backend.init("nonexistent.yaml");
    PoseStamped prior;
    prior.trans = Eigen::Vector3d(0.0, 0.0, 0.0);
    prior.rot = Eigen::Matrix3d::Identity();
    backend.addPriorPose("prior:0", prior);

    for (int i = 1; i <= 2; ++i) {
        KeyFrame kf;
        kf.id = std::to_string(i);
        kf.pose.trans = Eigen::Vector3d(0.5 * i, 0.0, 0.0);
        kf.pose.rot = Eigen::Matrix3d::Identity();
        backend.addKeyFrame(kf);
    }

    Constraint loop;
    loop.from_kf = "prior:0";
    loop.to_kf = "2";
    loop.m2d_x = 2.0;   // 旧图锚点看到的新会话位置应为 (2,0)
    loop.m2d_y = 0.0;
    loop.m2d_yaw = 0.0;
    loop.relative_pose.trans = Eigen::Vector3d(2.0, 0.0, 0.0);
    loop.relative_pose.rot = Eigen::Matrix3d::Identity();
    loop.cov = 0.1;
    loop.w_xx = 1.0 / 0.06;
    loop.w_xy = 0.0;
    loop.w_yy = 1.0 / 0.06;
    loop.w_yaw = 1.0 / (0.5 * M_PI / 180.0);
    backend.addConstraints({loop});

    ASSERT_TRUE(backend.optimize());
    std::vector<PoseStamped> poses;
    ASSERT_TRUE(backend.getUpdatedPoses(poses));
    ASSERT_EQ(poses.size(), 2u);
    EXPECT_NEAR(poses[1].trans.x(), 2.0, 0.15);
    EXPECT_NEAR(poses[1].trans.y(), 0.0, 0.05);
}

// namespace

TEST(CeresBackendTest, WeakConflictingAndInvalidLoopsCannotOverrideOdometry) {
    CeresBackend backend;
    ASSERT_TRUE(backend.init("nonexistent.yaml"));
    for (int i = 0; i < 2; ++i) {
        KeyFrame kf;
        kf.id = std::to_string(i);
        kf.pose.trans.x() = .5 * i;
        backend.addKeyFrame(kf);
    }
    Constraint c;
    c.from_kf = "0";
    c.to_kf = "1";
    c.relative_pose.trans.x() = 1.;
    backend.addConstraints({c});  // 原来测试的默认方差 1，残差超过 0.4m，应被剔除。
    c.cov = 0.;
    backend.addConstraints({c});
    c.w_xx = c.w_yy = 10.;
    c.m2d_x = std::numeric_limits<double>::quiet_NaN();
    backend.addConstraints({c});
    ASSERT_TRUE(backend.optimize());
    std::vector<PoseStamped> poses;
    ASSERT_TRUE(backend.getUpdatedPoses(poses));
    ASSERT_EQ(2u, poses.size());
    EXPECT_NEAR(.5, poses[1].trans.x(), 1e-5);
    c = Constraint{};
    c.from_kf = "0";
    c.to_kf = "1";
    c.relative_pose.trans.x() = .7;
    c.cov = .5;
    backend.addConstraints({c});
    ASSERT_TRUE(backend.optimize());
    ASSERT_TRUE(backend.getUpdatedPoses(poses));
    EXPECT_NEAR(.5 + .2 / 51., poses[1].trans.x(), 1e-4);
    ASSERT_TRUE(backend.rollbackLastOptimize());
    ASSERT_TRUE(backend.optimize());
    ASSERT_TRUE(backend.getUpdatedPoses(poses));
    EXPECT_NEAR(.5, poses[1].trans.x(), 1e-5);
}
