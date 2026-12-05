// test/test_absolute_anchor.cpp
//
// 绝对强锚 (2026-12-05): 3D 匹配失效的帧由可信的绝对观测支撑.
//
// 背景: 电梯轿厢里斜装的 3D 雷达对 0.3m 体素底图的匹配 fitness ~0.13, 3D 匹配本身给不出证据,
// 节点切图后整个乘梯过程锁不上 (靠弱证据收支要 ~10s). 仓库自实现的 2D 激光 AMCL
// (algorithms/localization/amcl) 在轿厢里对各方向 sigma 只有几厘米 / 2~3deg, 经 onAbsolute
// 交给流水线. 这里验证流水线对这种帧的处理:
//   - 各方向可信的绝对观测 -> 强证据: 连续 localized_patience 帧锁定, 不看 3D 匹配得分;
//   - 锁定后 3D 匹配持续失败也不判丢, 位姿跟到绝对观测上;
//   - 绝对观测有不可信方向 (走廊沿廊) -> 不是强锚, 不能当证据;
//   - 没有绝对观测时行为不变 (垃圾扫描照常判丢); strong_sigma <= 0 关闭.
//
// 写法上适配本工具链: PointType 是 pcl::PointXYZINormal (没有 (x,y,z) 构造), googletest 较旧
// (没有 TempDir, 夹具构造函数里不能用 ASSERT_*). (test_localization_pipeline.cpp 正因前两点编不过.)
#include <gtest/gtest.h>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <pcl/io/pcd_io.h>
#include "algorithms/localization/localization_pipeline.h"

using namespace rosiwit_slam;

namespace {

PointType mkPoint(float x, float y, float z) {
    PointType p{};
    p.x = x;
    p.y = y;
    p.z = z;
    return p;
}

// 合成一个 8m x 8m 房间: 地面 + 四面墙 + 两个柱子 (与 test_localization_pipeline.cpp 的 makeScene 相同).
CloudType::Ptr makeScene() {
    CloudType::Ptr c(new CloudType());
    const double S = 8.0;
    for (double x = 0; x <= S; x += 0.1)
        for (double y = 0; y <= S; y += 0.1)
            c->push_back(mkPoint(static_cast<float>(x), static_cast<float>(y), 0.0f));
    for (double t = 0; t <= S; t += 0.05)
        for (double z = 0.2; z <= 2.0; z += 0.1) {
            c->push_back(mkPoint(static_cast<float>(t), 0.0f, static_cast<float>(z)));
            c->push_back(mkPoint(static_cast<float>(t), static_cast<float>(S), static_cast<float>(z)));
            c->push_back(mkPoint(0.0f, static_cast<float>(t), static_cast<float>(z)));
            c->push_back(mkPoint(static_cast<float>(S), static_cast<float>(t), static_cast<float>(z)));
        }
    for (double z = 0.0; z <= 2.0; z += 0.05) {
        for (double a = 0; a < 6.28; a += 0.2) {
            c->push_back(mkPoint(3.0f + 0.2f * static_cast<float>(std::cos(a)),
                                 3.0f + 0.2f * static_cast<float>(std::sin(a)),
                                 static_cast<float>(z)));
            c->push_back(mkPoint(6.0f + 0.2f * static_cast<float>(std::cos(a)),
                                 5.0f + 0.2f * static_cast<float>(std::sin(a)),
                                 static_cast<float>(z)));
        }
    }
    return c;
}

PoseStamped makePose(double x, double y, double z, double yaw_deg, double t = 0.0) {
    PoseStamped p;
    p.time = t;
    p.trans = V3D(x, y, z);
    p.rot = Eigen::AngleAxisd(yaw_deg * M_PI / 180.0, V3D::UnitZ()).toRotationMatrix();
    return p;
}

// 落在地图范围内、但与场景毫无关系的随机点 (车体系): 参与匹配的点不少, 却对不上任何结构 ——
// 模拟轿厢里 3D 雷达对底图匹配失效 (实测 fitness ~0.13).
CloudType::Ptr makeGarbageScan(int n, unsigned seed) {
    CloudType::Ptr c(new CloudType());
    unsigned s = seed;
    const auto rnd = [&s]() { s = s * 1664525u + 1013904223u; return (s >> 8) / 16777216.0; };
    for (int i = 0; i < n; ++i)
        c->push_back(mkPoint(static_cast<float>(-4.0 + 8.0 * rnd()),
                             static_cast<float>(-4.0 + 8.0 * rnd()),
                             static_cast<float>(0.3 + 1.2 * rnd())));
    return c;
}

// 可信绝对观测的协方差 (旋转 [roll, pitch, yaw], 平移 [x, y, z]): 平面 sigma 5cm, 航向 0.02rad;
// z / roll / pitch 不可信 (2D 激光观测不到).
Eigen::Matrix<double, 6, 6> trustedAbsCov() {
    Eigen::Matrix<double, 6, 6> C = Eigen::Matrix<double, 6, 6>::Identity();
    C(0, 0) = C(1, 1) = 1.0;
    C(2, 2) = 0.02 * 0.02;
    C(3, 3) = C(4, 4) = 0.05 * 0.05;
    C(5, 5) = 1.0;
    return C;
}

// 把地图和配置写到 /tmp, 返回配置路径; 失败返回空串. extra 追加在 absolute 段末尾.
std::string writeFiles(const std::string& tag, const CloudType::Ptr& map, const std::string& extra) {
    const std::string base = "/tmp/rosiwit_test_absolute_anchor_" + tag;
    const std::string pcd = base + ".pcd";
    const std::string cfg = base + ".yaml";
    if (pcl::io::savePCDFileBinary(pcd, *map) != 0) return std::string();
    std::ofstream f(cfg);
    f << "localization:\n"
         "  pipeline:\n"
         "    relocalizer: none\n"
         "    motion_prior: constant_velocity\n"
         "    local_map: global\n"
         "    matcher: pp_icp\n"
         "    monitor: threshold\n"
         "    map_maintainer: none\n"
         "  matcher:\n"
         "    voxel_resolution: 0.2\n"
         "    max_iterations: 50\n"
         "    corr_dist_init: 1.5\n"
         "    corr_dist_min: 0.5\n"
         "    degeneracy_gate: false\n"
         "  accept:\n"
         "    mode: 0\n"
         "    min_coverage: 0.4\n"
         "  monitor:\n"
         "    credible_fitness: 0.6\n"
         "    lost_fitness: 0.4\n"
         "    lost_patience: 30\n"
         "  absolute:\n"
         "    enabled: true\n"
         "    window: 0.5\n"
         "    alpha: 0.5\n"
         "    max_trans: 2.0\n"
         "    max_yaw_deg: 30.0\n"
      << extra;
    f.close();
    return f.good() ? cfg : std::string();
}

// 第 i 帧 (0.1s 一帧): 垃圾扫描; with_abs 时在帧开始时刻注入位于 (3,3) 的绝对观测.
void feedFrame(LocalizationPipeline& lp, int i, bool with_abs,
               const Eigen::Matrix<double, 6, 6>* cov = nullptr) {
    LidarFrame f;
    f.cloud = makeGarbageScan(1500, 7u + static_cast<unsigned>(i));
    f.start_time = i * 0.1;
    f.end_time = i * 0.1 + 0.1;
    if (with_abs) {
        PoseStamped a = makePose(3.0, 3.0, 0.0, 0.0, 0.0);
        a.time = f.start_time;   // 帧结束前 0.1s (有效窗 0.5s 内)
        lp.onAbsolute(a, cov ? *cov : trustedAbsCov());
    }
    lp.onLidar(f);
}

}  // namespace

// 3D 匹配对不上的帧, 每帧都有一个各方向可信的绝对观测: 3 帧锁定, 之后不会因 3D 匹配持续失败
// 而判丢, 位姿跟到绝对观测上.
TEST(AbsoluteAnchorTest, TrustedAbsoluteAnchorsFramesWhenScanMatchFails) {
    const CloudType::Ptr map = makeScene();
    const std::string cfg = writeFiles("trusted", map, "");
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_trusted.pcd");
    lp.setInitPose(makePose(3.3, 2.8, 0.0, 0.0));     // 种子偏 0.42m

    feedFrame(lp, 0, true);
    feedFrame(lp, 1, true);
    EXPECT_EQ(lp.getStatus(), ILocalization::INIT) << "强证据要连续 localized_patience=3 帧";
    feedFrame(lp, 2, true);
    EXPECT_EQ(lp.getStatus(), ILocalization::LOCALIZED);
    for (int i = 3; i < 43; ++i) feedFrame(lp, i, true);
    EXPECT_EQ(lp.getStatus(), ILocalization::LOCALIZED) << "3D 匹配持续失败不应判丢";
    PoseStamped e;
    ASSERT_TRUE(lp.getPose(e));
    EXPECT_LT(std::hypot(e.trans.x() - 3.0, e.trans.y() - 3.0), 0.03) << "位姿跟到绝对观测上";
}

// 对照: 同样的垃圾扫描, 没有绝对观测 -> 锁不上, lost_patience 帧后 LOST.
TEST(AbsoluteAnchorTest, GarbageScanWithoutAbsoluteGoesLost) {    const CloudType::Ptr map = makeScene();
    const std::string cfg = writeFiles("noabs", map, "");
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_noabs.pcd");
    lp.setInitPose(makePose(3.0, 3.0, 0.0, 0.0));
    for (int i = 0; i < 45; ++i) feedFrame(lp, i, false);
    EXPECT_EQ(lp.getStatus(), ILocalization::LOST);
}

// 绝对观测有不可信方向 (走廊: 沿廊 sigma 2m): 不是强锚, 不能拿它当证据 —— 垃圾扫描照常判丢.
TEST(AbsoluteAnchorTest, UntrustedAbsoluteDoesNotAnchorFrames) {
    const CloudType::Ptr map = makeScene();
    const std::string cfg = writeFiles("untrusted", map, "");
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_untrusted.pcd");
    lp.setInitPose(makePose(3.0, 3.0, 0.0, 0.0));
    Eigen::Matrix<double, 6, 6> C = trustedAbsCov();
    C(3, 3) = 4.0;                                     // x 方向 sigma 2m: 不可信
    for (int i = 0; i < 45; ++i) feedFrame(lp, i, true, &C);
    EXPECT_EQ(lp.getStatus(), ILocalization::LOST);
}

// strong_sigma <= 0: 关闭绝对强锚, 回到只看 3D 匹配的行为.
TEST(AbsoluteAnchorTest, StrongAnchorCanBeDisabled) {
    const CloudType::Ptr map = makeScene();
    const std::string cfg = writeFiles("disabled", map, "    strong_sigma: 0.0\n");
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_disabled.pcd");
    lp.setInitPose(makePose(3.0, 3.0, 0.0, 0.0));
    for (int i = 0; i < 45; ++i) feedFrame(lp, i, true);
    EXPECT_EQ(lp.getStatus(), ILocalization::LOST);
}

// 斜装雷达 (本机 3D 雷达俯装 43deg): 核心体系 = 雷达系, 体系的 z 轴不是重力轴.
// 绝对观测在 base 系里是 "绕水平轴的转动不可信 (大方差), 绕重力轴 (航向) 可信"; 转到体系后
// 大方差会混进 z 分量 (0.25 * sin^2(43deg) = 0.117 -> sigma 0.34 rad). 航向 sigma 必须取旋转协方差
// 在重力轴 (up_body) 上的分量, 否则各方向都可信的 2D 位姿永远到不了强锚门限, 航向也永远不会被采纳.
// 抓的错: 回放实测 (2026-12-05, remap_20261203 舱内切图) 强锚一次都没触发.
TEST(AbsoluteAnchorTest, TiltedMountYawSigmaUsesGravityAxis) {
    const CloudType::Ptr map = makeScene();
    const std::string cfg = writeFiles("tilted", map, "");
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    // base <- lidar: 绕 x 轴俯装 43deg
    const M3D R_mount = Eigen::AngleAxisd(43.0 * M_PI / 180.0, V3D::UnitX()).toRotationMatrix();
    lp.setMountExtrinsic(R_mount, M3D::Identity(), V3D::Zero(), V3D(0.48, 0.0, 0.90));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_tilted.pcd");
    lp.setInitPose(makePose(3.3, 2.8, 0.0, 0.0));

    // 绝对观测在 base 系: 航向 sigma 0.02rad, roll/pitch 不可信 (0.5rad); 平面位置 sigma 5cm (map 系).
    // 旋转矢量换到核心 (雷达) 系按逆变换 theta_imu = R^T theta_base (与 ROS 层 absoluteCB 一致).
    const M3D R_base = Eigen::AngleAxisd(0.0, V3D::UnitZ()).toRotationMatrix();   // base 航向 = 0
    const M3D Drot_base = Eigen::Vector3d(0.25, 0.25, 0.02 * 0.02).asDiagonal();
    Eigen::Matrix<double, 6, 6> C = Eigen::Matrix<double, 6, 6>::Zero();
    C.block<3, 3>(0, 0) = R_mount.transpose() * Drot_base * R_mount;
    C(3, 3) = C(4, 4) = 0.05 * 0.05;      // 平面 (map 系 x/y)
    C(5, 5) = 1.0;                        // z 不可信
    PoseStamped a;                         // 核心系位姿 = base 位姿 (x, y, 航向 0) + 安装角
    a.rot = R_base * R_mount;
    int localised_at = -1;
    for (int i = 0; i < 12; ++i) {
        LidarFrame f;
        f.cloud = makeGarbageScan(2500, 7u + static_cast<unsigned>(i));
        f.start_time = i * 0.1;
        f.end_time = i * 0.1 + 0.1;
        a.time = f.start_time;
        a.trans = V3D(3.0, 3.0, 0.0);
        lp.onAbsolute(a, C);
        lp.onLidar(f);
        if (lp.getStatus() == ILocalization::LOCALIZED && localised_at < 0) localised_at = i;
    }
    EXPECT_GE(localised_at, 0) << "斜装雷达下各方向可信的绝对观测没有被当成强锚";
    EXPECT_EQ(lp.getStatus(), ILocalization::LOCALIZED);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
