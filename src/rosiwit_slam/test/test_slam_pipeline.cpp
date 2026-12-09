#include <gtest/gtest.h>
#include "slam_core/slam_pipeline.h"
#include "slam_core/slam_factory.h"

#include <fstream>
#include <string>

using namespace rosiwit_slam;

TEST(SlamPipeline, CreatePipeline) {
    auto pipe = std::make_unique<SlamPipeline>();
    EXPECT_FALSE(pipe->init("nonexistent.yaml"));
}

TEST(SlamPipeline, CreateFromFactory) {
    auto algo = SlamFactory::create("fast_lio2_pipeline");
    EXPECT_NE(algo, nullptr);
}

// ---- 雷达 -> IMU 外参: 只从 global.extrinsics 读 (2026-12-09) ----
// SlamPipeline 用它把定位模式输出的 body_cloud / world_cloud 转到 IMU 系 (handleLocalization);
// 与建图前端、定位管线读同一处配置 (见 test_extrinsic_config_location.cpp)。旧位置 (根节点
// r_il / t_il, ROS2 层以前写在这里) 不再读, 也没有"先读新位置、没有再读旧位置"的回退。
// ROS2 层从 TF 解析到外参时, 写进 override YAML 的就是 global.extrinsics 这一段。
// 配置里没有 modules 段时, init 读完模式和配置就返回 true, 不建任何模块。
namespace {

std::string writeCfg(const std::string& name, const std::string& text) {
    const std::string path = std::string("/tmp/") + name;
    std::ofstream f(path);
    f << text;
    return path;
}

// 绕 z 转 90 度 (行优先)
Eigen::Matrix3f rotZ90() {
    Eigen::Matrix3f R;
    R << 0, 0, 1, 0, 1, 0, -1, 0, 0;
    return R;
}

Eigen::Matrix4f transform(const Eigen::Matrix3f& R, const Eigen::Vector3f& t) {
    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    T.block<3, 3>(0, 0) = R;
    T.block<3, 1>(0, 3) = t;
    return T;
}

}  // namespace

TEST(SlamPipeline, InitReadsLidarImuExtrinsicFromGlobalExtrinsics) {
    auto pipe = std::make_unique<SlamPipeline>();
    ASSERT_TRUE(pipe->init(writeCfg("rosiwit_test_slampipe_ext_new.yaml",
        "global:\n"
        "  startup_mode: idle\n"
        "  extrinsics:\n"
        "    imu_lidar_rotation: [0, 0, 1, 0, 1, 0, -1, 0, 0]\n"
        "    imu_lidar_translation: [0.1, 0.2, 0.3]\n")));
    Eigen::Matrix4f T = Eigen::Matrix4f::Zero();
    ASSERT_TRUE(pipe->getLidarToImu(T));
    const Eigen::Matrix4f want = transform(rotZ90(), Eigen::Vector3f(0.1f, 0.2f, 0.3f));
    EXPECT_TRUE(T.isApprox(want, 1e-6f)) << "got:\n" << T << "\nwant:\n" << want;
}

// 旧位置 (根节点 r_il / t_il) 不读
TEST(SlamPipeline, InitDoesNotReadLegacyRootLidarImuExtrinsic) {
    auto pipe = std::make_unique<SlamPipeline>();
    ASSERT_TRUE(pipe->init(writeCfg("rosiwit_test_slampipe_ext_legacy.yaml",
        "r_il: [0, 0, 1, 0, 1, 0, -1, 0, 0]\n"
        "t_il: [9.0, 8.0, 7.0]\n"
        "global:\n"
        "  startup_mode: idle\n")));
    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    EXPECT_FALSE(pipe->getLidarToImu(T));
}

// 两处都有: 只认 global.extrinsics
TEST(SlamPipeline, InitIgnoresLegacyRootKeysWhenGlobalExtrinsicsPresent) {
    auto pipe = std::make_unique<SlamPipeline>();
    ASSERT_TRUE(pipe->init(writeCfg("rosiwit_test_slampipe_ext_both.yaml",
        "r_il: [0, 0, 1, 0, 1, 0, -1, 0, 0]\n"
        "t_il: [9.0, 8.0, 7.0]\n"
        "global:\n"
        "  startup_mode: idle\n"
        "  extrinsics:\n"
        "    imu_lidar_rotation: [1, 0, 0, 0, 1, 0, 0, 0, 1]\n"
        "    imu_lidar_translation: [0.0, 0.0, 0.0905]\n")));
    Eigen::Matrix4f T = Eigen::Matrix4f::Zero();
    ASSERT_TRUE(pipe->getLidarToImu(T));
    const Eigen::Matrix4f want =
        transform(Eigen::Matrix3f::Identity(), Eigen::Vector3f(0.0f, 0.0f, 0.0905f));
    EXPECT_TRUE(T.isApprox(want, 1e-6f)) << "got:\n" << T << "\nwant:\n" << want;
}

// 配置里没有外参: 没有这个变换 (定位模式输出的点云保持雷达系, 与改动前一致)
TEST(SlamPipeline, InitWithoutExtrinsicHasNoLidarImuTransform) {
    auto pipe = std::make_unique<SlamPipeline>();
    ASSERT_TRUE(pipe->init(writeCfg("rosiwit_test_slampipe_ext_none.yaml",
        "global:\n"
        "  startup_mode: idle\n")));
    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    EXPECT_FALSE(pipe->getLidarToImu(T));
}

// 只有旋转 (平移缺失或格式不对): 旋转照用, 平移按 0 (与定位管线的读法一致)
TEST(SlamPipeline, InitExtrinsicRotationOnlyUsesZeroTranslation) {
    auto pipe = std::make_unique<SlamPipeline>();
    ASSERT_TRUE(pipe->init(writeCfg("rosiwit_test_slampipe_ext_rotonly.yaml",
        "global:\n"
        "  startup_mode: idle\n"
        "  extrinsics:\n"
        "    imu_lidar_rotation: [0, 0, 1, 0, 1, 0, -1, 0, 0]\n"
        "    imu_lidar_translation: [0.1, 0.2]\n")));
    Eigen::Matrix4f T = Eigen::Matrix4f::Zero();
    ASSERT_TRUE(pipe->getLidarToImu(T));
    const Eigen::Matrix4f want = transform(rotZ90(), Eigen::Vector3f::Zero());
    EXPECT_TRUE(T.isApprox(want, 1e-6f)) << "got:\n" << T << "\nwant:\n" << want;
}

// 旋转元素个数不对: 当作没有外参 (不越界读)
TEST(SlamPipeline, InitRejectsMalformedExtrinsicRotation) {
    auto pipe = std::make_unique<SlamPipeline>();
    ASSERT_TRUE(pipe->init(writeCfg("rosiwit_test_slampipe_ext_bad.yaml",
        "global:\n"
        "  startup_mode: idle\n"
        "  extrinsics:\n"
        "    imu_lidar_rotation: [0, 0, 1, 0, 1, 0, -1, 0]\n"
        "    imu_lidar_translation: [0.1, 0.2, 0.3]\n")));
    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    EXPECT_FALSE(pipe->getLidarToImu(T));
}
