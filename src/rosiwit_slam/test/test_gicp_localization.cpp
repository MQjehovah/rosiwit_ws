#include <gtest/gtest.h>
#include <cstdio>
#include <pcl/io/pcd_io.h>
#include "algorithms/gicp_localization/gicp_localization.h"

using namespace rosiwit_slam;

TEST(GicpLocalizationTest, CreateAndInit) {
    GicpLocalization loc;
    EXPECT_TRUE(loc.init("nonexistent.yaml"));
    EXPECT_EQ(loc.getStatus(), ILocalization::INIT);
}

TEST(GicpLocalizationTest, InitWithoutMapReturnsLOST) {
    GicpLocalization loc;
    loc.init("nonexistent.yaml");

    PoseStamped init_pose;
    init_pose.trans = V3D(0, 0, 0);
    loc.setInitPose(init_pose);

    LidarFrame frame;
    frame.cloud.reset(new CloudType());
    frame.cloud->push_back(PointType());
    loc.onLidar(frame);

    EXPECT_EQ(loc.getStatus(), ILocalization::LOST);
}

TEST(GicpLocalizationTest, InitNeedsMapAndTimestampedPose) {
    GicpLocalization loc;
    ASSERT_TRUE(loc.init("nonexistent.yaml"));
    PoseStamped out;
    EXPECT_FALSE(loc.getPose(out));
    PoseStamped seed;
    seed.time = 1.;
    seed.trans.x() = 5.;
    loc.setInitPose(seed);
    EXPECT_FALSE(loc.getPose(out));

    LidarFrame frame;
    frame.cloud.reset(new CloudType);
    CloudType map;
    for (int i = -4; i <= 4; ++i) {
        for (int j = -4; j <= 4; ++j) {
            PointType p{};
            p.x = .5f * i; p.y = .5f * j; p.z = .1f * i * j;
            frame.cloud->push_back(p);
            p.x += 5.f;
            map.push_back(p);
        }
    }
    const std::string path = ::testing::TempDir() + "rosiwit_gicp_seed.pcd";
    ASSERT_EQ(0, pcl::io::savePCDFileBinary(path, map));
    const bool loaded = loc.setMap(path);
    std::remove(path.c_str());
    ASSERT_TRUE(loaded);
    EXPECT_FALSE(loc.getPose(out));
    loc.setInitPose(seed);
    ASSERT_TRUE(loc.getPose(out));
    EXPECT_DOUBLE_EQ(5., out.trans.x());
    for (double t : {1.1, 1.2}) {
        frame.end_time = t;
        loc.onLidar(frame);
        ASSERT_EQ(ILocalization::LOCALIZED, loc.getStatus());
        ASSERT_TRUE(loc.getPose(out));
        EXPECT_DOUBLE_EQ(t, out.time);
        EXPECT_LT((out.trans - seed.trans).norm(), 1e-4);
        EXPECT_LT(out.vel.norm(), 1e-3);
    }
    // Future samples must not change the last scan's published snapshot.
    IMUSample imu;
    imu.acc = V3D(0., 0., 9.81);
    imu.gyro = V3D::UnitZ();
    for (double t : {1.21, 1.22, 1.32}) {
        imu.time = t;
        loc.onImu(imu);
    }
    PoseStamped latest;
    ASSERT_TRUE(loc.getPose(latest));
    EXPECT_DOUBLE_EQ(out.time, latest.time);
    EXPECT_LT((out.rot - latest.rot).norm(), 1e-10);
    EXPECT_LT((out.trans - latest.trans).norm(), 1e-10);
    EXPECT_FALSE(loc.processLidar(frame));  // duplicate
    frame.end_time = 1.15;
    EXPECT_FALSE(loc.processLidar(frame));  // out of order
    ASSERT_TRUE(loc.getPose(latest));
    EXPECT_DOUBLE_EQ(out.time, latest.time);

    // A short scan cannot support the GICP covariance neighbourhood.
    frame.end_time = 1.3;
    frame.cloud->resize(5);
    EXPECT_TRUE(loc.processLidar(frame));
    EXPECT_EQ(ILocalization::LOST, loc.getStatus());
    EXPECT_FALSE(loc.getPose(latest));
}

TEST(GicpLocalizationTest, GetPoseFailsWhenLost) {
    GicpLocalization loc;
    loc.init("nonexistent.yaml");
    loc.setInitPose(PoseStamped());
    LidarFrame frame;
    frame.cloud.reset(new CloudType());
    loc.onLidar(frame);
    PoseStamped out;
    EXPECT_FALSE(loc.getPose(out));
}

TEST(GicpLocalizationTest, SetInitPoseWorks) {
    GicpLocalization loc;
    loc.init("nonexistent.yaml");

    PoseStamped init_pose;
    init_pose.trans = V3D(1.0, 2.0, 3.0);
    loc.setInitPose(init_pose);

    GicpLocalization loc2;
    loc2.init("nonexistent.yaml");
    PoseStamped init_pose2;
    init_pose2.trans = V3D(4.0, 5.0, 6.0);
    loc2.setInitPose(init_pose2);

    SUCCEED();
}

TEST(GicpLocalizationTest, OnImuNoCrash) {
    GicpLocalization loc;
    loc.init("nonexistent.yaml");
    IMUSample imu;
    imu.acc = V3D(0, 0, 9.81);
    imu.gyro = V3D::Zero();
    loc.onImu(imu);
    SUCCEED();
}

TEST(GicpLocalizationTest, GetStatusReturnsInitAfterConstruction) {
    GicpLocalization loc;
    EXPECT_EQ(loc.getStatus(), ILocalization::INIT);
}
