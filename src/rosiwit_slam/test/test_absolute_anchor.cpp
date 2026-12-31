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
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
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

// 带非对称柱子的 8m 房间: rotated=false 柱子在地图 A 的位置, rotated=true 是 A 绕房间中心
// (4,4) 旋转 180° 后的副本. 用来构造"当前朝向匹配较差、180° 翻转别名反而完美匹配"的对称场景.
CloudType::Ptr makeRoomWithRotatedPillars(bool rotated) {
    CloudType::Ptr c(new CloudType());
    const double S = 8.0;
    for (double t = 0; t <= S; t += 0.05)
        for (double z = 0.2; z <= 2.0; z += 0.1) {
            c->push_back(mkPoint(static_cast<float>(t), 0.0f, static_cast<float>(z)));
            c->push_back(mkPoint(static_cast<float>(t), static_cast<float>(S), static_cast<float>(z)));
            c->push_back(mkPoint(0.0f, static_cast<float>(t), static_cast<float>(z)));
            c->push_back(mkPoint(static_cast<float>(S), static_cast<float>(t), static_cast<float>(z)));
        }
    // 3 个非共线柱子: 绕 (4,4) 旋转 180° 后不能靠平移与另一组完全重合.
    const double base[3][2] = {{2.3, 2.2}, {3.1, 5.4}, {6.2, 4.1}};
    for (const auto& add : base) {
        const double cx = rotated ? 8.0 - add[0] : add[0];
        const double cy = rotated ? 8.0 - add[1] : add[1];
        for (double z = 0.0; z <= 2.0; z += 0.05) {
            for (double a = 0; a < 6.28; a += 0.2) {
                c->push_back(mkPoint(static_cast<float>(cx + 0.2 * std::cos(a)),
                                     static_cast<float>(cy + 0.2 * std::sin(a)),
                                     static_cast<float>(z)));
            }
        }
    }
    return c;
}

// 机器人在 (4,4, yaw=0) 看到 roomA 的车体系扫描 (地图点减 robot pose).
CloudType::Ptr roomScanAtCenter() {
    CloudType::Ptr map = makeRoomWithRotatedPillars(false);
    CloudType::Ptr out(new CloudType());
    out->reserve(map->size());
    for (const auto& p : map->points)
        out->push_back(mkPoint(p.x - 4.0f, p.y - 4.0f, p.z));
    return out;
}

// 把地图和配置写到 /tmp, 返回配置路径; 失败返回空串. extra 追加在 absolute 段末尾 (所以 extra 里
// localization 下的键要退回 2 空格缩进).
// local_map: global (默认) 模式下管道假定匹配器自带全图 (经地图账本), 本夹具没有账本, 匹配器
// 实际拿不到目标 —— 扫描匹配恒失败. 需要"匹配被接受"的测试用 radius_submap.
std::string writeFiles(const std::string& tag, const CloudType::Ptr& map, const std::string& extra,
                       const std::string& local_map = "global",
                       const std::string& matcher = "pp_icp",
                       double min_coverage = 0.4) {
    const std::string base = "/tmp/rosiwit_test_absolute_anchor_" + tag;
    const std::string pcd = base + ".pcd";
    const std::string cfg = base + ".yaml";
    if (pcl::io::savePCDFileBinary(pcd, *map) != 0) return std::string();
    std::ofstream f(cfg);
    f << "localization:\n"
         "  pipeline:\n"
         "    relocalizer: none\n"
         "    motion_prior: constant_velocity\n"
         "    local_map: " << local_map << "\n"
         "    matcher: " << matcher << "\n"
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
         "    min_coverage: " << min_coverage << "\n"
         "  monitor:\n"
         "    credible_fitness: 0.6\n"
         "    lost_fitness: 0.4\n"
         "    lost_patience: 30\n"
         "  absolute:\n"
         "    enabled: true\n"
         "    window: 0.5\n"
         "    alpha: 0.5\n"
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

// ---- 长走廊 + 反光贴 (2026-12-05) ----
// 合成一条长走廊: 两侧平行长墙 (y = 0 / y = 3), x ∈ [-20, 120]. 沿廊 (x) 平移不可观测 ——
// 匹配沿 x 是退化的, 但两侧墙的覆盖率很高, 帧照常被接受. 长走廊里反光贴要补的正是这一维.
CloudType::Ptr makeCorridor() {
    CloudType::Ptr c(new CloudType());
    for (double x = -20.0; x <= 120.0; x += 0.1)
        for (double z = 0.0; z <= 2.5; z += 0.1) {
            c->push_back(mkPoint(static_cast<float>(x), 0.0f, static_cast<float>(z)));
            c->push_back(mkPoint(static_cast<float>(x), 3.0f, static_cast<float>(z)));
        }
    return c;
}

// 机器人在 (5, 1.5) 朝 +x 时看到的走廊 (车体系, 前后 8 m 内), 与地图一致 (完美观测).
CloudType::Ptr corridorScan() {
    CloudType::Ptr c(new CloudType());
    for (double dx = -8.0; dx <= 8.0; dx += 0.2)
        for (double z = 0.0; z <= 2.5; z += 0.2) {
            c->push_back(mkPoint(static_cast<float>(dx), -1.5f, static_cast<float>(z)));
            c->push_back(mkPoint(static_cast<float>(dx), 1.5f, static_cast<float>(z)));
        }
    return c;
}

// 沿走廊两侧墙在若干 x 处放高强反光贴 (只改 intensity, 几何不变);
// body_shift 模拟反光贴在车体系里整体错位 (估计位姿沿廊偏差).
CloudType::Ptr corridorScanWithReflectors(float body_shift) {
    CloudType::Ptr c = corridorScan();
    const float targets[] = {-4.0f, 0.0f, 4.0f};
    for (auto& p : c->points) {
        for (float t : targets) {
            if (std::fabs(p.x - (t + body_shift)) < 1e-3f) p.intensity = 1000.0f;
        }
    }
    return c;
}

// 在长走廊弱轴方向注入一个 2D AMCL 风格、已偏移 300m 的 untrusted 绝对观测:
// AMCL 沿走廊弱轴(地图 x)的 sigma 0.3m (<= sigma_max), 垂直方向 sigma 2m (非强锚).
// 修复前该观测会把原始 300m 偏移直接灌进 ESKF onAbsolute, 位姿沿廊瞬移几十米;
// 修复后应拒绝这种超过 reset_trans 的弱轴大修正, 位姿留在 (5,1.5) 附近.
TEST(AbsoluteAnchorTest, FarUntrustedWeakAxisAbsoluteDoesNotJumpCorridorPose) {
    const CloudType::Ptr map = makeCorridor();
    const std::string extra =
        "  local_map:\n    radius: 20.0\n"
        "  pose_fusion: eskf\n"
        "  global:\n    relocation_fitness: 0.80\n"
        "  corridor:\n"
        "    ratio_enter: 2.0\n"
        "    suspect_frames: 1\n"
        "    enter_travel_m: 0.0\n"
        "    relock_enabled: false\n"
        "  fusion:\n    trans_update_mode: 1\n";
    const std::string cfg = writeFiles("far_abs", map, extra, "radius_submap", "gicp");
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_far_abs.pcd");
    lp.setInitPose(makePose(5.0, 1.5, 0.0, 0.0));
    for (int i = 0; i < 5; ++i) {
        LidarFrame f;
        f.cloud = corridorScan();
        f.start_time = i * 0.1;
        f.end_time = i * 0.1 + 0.1;
        lp.onLidar(f);
    }
    // 第 5 帧注入远偏 AMCL 观测 (untrusted)
    LidarFrame f;
    f.cloud = corridorScan();
    f.start_time = 0.5;
    f.end_time = 0.6;
    Eigen::Matrix<double, 6, 6> C = trustedAbsCov();
    C(3, 3) = 0.30 * 0.30;    // 沿廊弱轴 x: sigma 0.3m
    C(4, 4) = 2.0 * 2.0;      // 垂直方向不可信
    PoseStamped a = makePose(305.0, 1.5, 0.0, 0.0);
    a.time = f.start_time;
    lp.onAbsolute(a, C, /*trusted=*/false);
    lp.onLidar(f);
    PoseStamped e;
    ASSERT_TRUE(lp.getPose(e));
    EXPECT_LT(std::fabs(e.trans.x() - 5.0), 1.0) << "远偏 2D 绝对观测不应让走廊位姿瞬移";
    EXPECT_NEAR(e.trans.y(), 1.5, 0.5);
    // 高频输出 (HMI/定位状态) 直接来自融合 predict, 不受 OutLim 限幅; 同样不能跳到别处.
    PoseStamped pred;
    ASSERT_TRUE(lp.predictAt(0.6, pred));
    EXPECT_LT(std::fabs(pred.trans.x() - 5.0), 2.0) << "融合预测位姿同样不能瞬移";
    // 再跑 10 帧正常走廊帧, 位姿不应沿廊被拖走.
    for (int i = 0; i < 10; ++i) {
        LidarFrame nf;
        nf.cloud = corridorScan();
        nf.start_time = 0.6 + i * 0.1;
        nf.end_time = 0.7 + i * 0.1;
        lp.onLidar(nf);
    }
    ASSERT_TRUE(lp.getPose(e));
    EXPECT_LT(std::fabs(e.trans.x() - 5.0), 1.0) << "后续正常帧不应被远偏绝对观测留下偏移";
}

// 弱轴注入必须始终走 ESKF 协方差限幅更新 —— 即使本帧 3D 匹配被拒 (accepted=false).
// 实机 140045E5: 走廊里大量匹配帧被 mahalanobis 拒收; 旧 else 分支直接 out_pose += d2_use,
// 把 0.55~1.4m 的整段沿轴修正一帧加到输出位姿 (OutLim 6~8m/s, 前后跳).
TEST(AbsoluteAnchorTest, WeakAxisInjectionOnRejectedMatchDoesNotJumpPose) {
    const CloudType::Ptr map = makeCorridor();
    const std::string extra =
        "    corridor_weak_confirm_frames: 1\n"
        "    corridor_weak_gain_max: 0.10\n"
        "    corridor_weak_robust_scale: 0.05\n"
        "  local_map:\n    radius: 20.0\n"
        "  pose_fusion: eskf\n"
        "  fusion:\n    trans_update_mode: 1\n";
    // min_coverage=1.5 保证走廊匹配（fitness<1）全部被拒收, 但仍收敛并给出沿 x 的弱轴.
    const std::string cfg = writeFiles("weak_rejected", map, extra, "radius_submap", "gicp", 1.5);
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_weak_rejected.pcd");
    lp.setInitPose(makePose(5.0, 1.5, 0.0, 0.0));

    for (int i = 0; i < 4; ++i) {
        LidarFrame f;
        f.cloud = corridorScan();
        f.start_time = i * 0.1;
        f.end_time = i * 0.1 + 0.1;
        lp.onLidar(f);
    }
    PoseStamped before;
    ASSERT_TRUE(lp.getPose(before));
    EXPECT_NEAR(before.trans.x(), 5.0, 0.05);

    // 沿廊弱轴 2D 观测偏 +0.8m (弱轴 sigma 0.3m, 垂直 sigma 2m -> 非强锚 -> kWeakAxisOnly).
    Eigen::Matrix<double, 6, 6> C = trustedAbsCov();
    C(3, 3) = 0.30 * 0.30;
    C(4, 4) = 2.0 * 2.0;
    LidarFrame f;
    f.cloud = corridorScan();
    f.start_time = 0.4;
    f.end_time = 0.5;
    PoseStamped a = makePose(5.8, 1.5, 0.0, 0.0);
    a.time = f.start_time;
    lp.onAbsolute(a, C, /*trusted=*/true);
    lp.onLidar(f);

    PoseStamped after;
    ASSERT_TRUE(lp.getPose(after));
    const double step = std::fabs(after.trans.x() - before.trans.x());
    EXPECT_GT(step, 0.01) << "确认后的弱轴注入应产生有界修正, step=" << step;
    EXPECT_LE(step, 0.25) << "accepted=false 的弱轴注入不能整段跳到输出位姿, step=" << step;
    EXPECT_NEAR(after.trans.y(), 1.5, 0.03);
}

// 重做后的弱轴纵向融合: 1Hz、连续一致的沿轴观测应逐拍有界地把位姿拉回;
// 旧实现被无上限 Cauchy 方差压成几乎 0, 永远修不动.
TEST(AbsoluteAnchorTest, WeakAxisFusionConvergesGraduallyFromConsistentObservations) {
    const CloudType::Ptr map = makeCorridor();
    const std::string extra =
        "    corridor_weak_confirm_frames: 2\n"
        "    corridor_weak_consistency_m: 0.5\n"
        "    corridor_weak_robust_scale: 0.05\n"
        "    corridor_weak_max_offset_m: 2.0\n"
        "    corridor_weak_min_sigma_m: 0.15\n"
        "    corridor_weak_max_step_m: 0.20\n"
        "  local_map:\n    radius: 20.0\n"
        "  pose_fusion: eskf\n"
        "  fusion:\n    trans_update_mode: 1\n";
    // min_coverage=1.5 让 3D 匹配全部被拒收, 单独观察弱轴融合对位姿的作用.
    const std::string cfg = writeFiles("weak_converge", map, extra, "radius_submap", "gicp", 1.5);
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_weak_converge.pcd");
    lp.setInitPose(makePose(5.0, 1.5, 0.0, 0.0));

    Eigen::Matrix<double, 6, 6> C = trustedAbsCov();
    C(3, 3) = 0.30 * 0.30;   // 沿廊弱轴
    C(4, 4) = 2.0 * 2.0;     // 垂直方向不可信
    double prev_x = 5.0;
    double max_step = 0.0;
    // 40 帧 x 0.1s = 4s; 第 5/15/25/35 帧 (1Hz) 各注入一次同一绝对观测 (偏 +0.8m).
    for (int i = 0; i < 40; ++i) {
        LidarFrame f;
        f.cloud = corridorScan();
        f.start_time = i * 0.1;
        f.end_time = i * 0.1 + 0.1;
        if (i >= 4 && (i - 4) % 10 == 0) {
            PoseStamped a = makePose(5.8, 1.5, 0.0, 0.0);
            a.time = f.start_time;
            lp.onAbsolute(a, C, /*trusted=*/true);
        }
        lp.onLidar(f);
        PoseStamped e;
        ASSERT_TRUE(lp.getPose(e));
        max_step = std::max(max_step, std::fabs(e.trans.x() - prev_x));
        prev_x = e.trans.x();
    }
    EXPECT_LE(max_step, 0.21) << "单帧修正不能跳变, max_step=" << max_step;
    EXPECT_GT(prev_x, 5.3) << "连续一致的弱轴观测应把纵向误差拉回来, x=" << prev_x;
    EXPECT_LT(prev_x, 5.86);
    PoseStamped e;
    ASSERT_TRUE(lp.getPose(e));
    EXPECT_NEAR(e.trans.y(), 1.5, 0.05);
}

// 纯平行墙缺乏纵向约束。静止重看同一组贴纸不能建立绝对地标。
TEST(AbsoluteAnchorTest, StationaryReflectorsCannotBootstrapFromParallelWalls) {
    const CloudType::Ptr map = makeCorridor();
    const std::string extra =
        "  corridor:\n"
        "    ratio_enter: 2.0\n"
        "    suspect_frames: 1\n"
        "    enter_travel_m: 0.0\n"
        "    relock_enabled: false\n"
        "    reflector_landmark:\n"
        "      enabled: true\n"
        "      shadow: false\n"
        "      use_intensity_landmarks: true\n"
        "      learn_min_fitness: 0.5\n"
        "      learn_min_hits: 2\n"
        "      learn_conflict_m: 0.30\n"
        "      learn_voxel_m: 0.35\n"
        "      min_landmark_points: 1\n"
        "      min_match_landmarks: 2\n"
        "      confirm_frames: 2\n"
        "      confirm_timeout_s: 1.0\n"
        "      confirm_consistency_m: 0.25\n"
        "      match_lateral_tol_m: 0.5\n"
        "      match_cluster_m: 0.25\n"
        "      match_inlier_m: 0.30\n"
        "      joint_vote_tol_m: 0.10\n"
        "      joint_min_votes: 2\n"
        "      joint_min_margin: 1\n"
        "      max_offset_m: 0.8\n"
        "      scan2d_intensity_min: 200.0\n"
        "      scan3d_intensity_min: 150.0\n"
        "  local_map:\n    radius: 20.0\n"
        "  pose_fusion: eskf\n"
        "  fusion:\n    trans_update_mode: 1\n"
        "  global:\n    relocation_fitness: 0.80\n";
    const std::string cfg = writeFiles("lm_confirm", map, extra, "radius_submap", "gicp");
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_lm_confirm.pcd");
    lp.setInitPose(makePose(5.0, 1.5, 0.0, 0.0));

    // 连续八帧无视角变化，即使超过 learn_min_hits 也不能用于绝对纠偏。
    for (int i = 0; i < 8; ++i) {
        LidarFrame f;
        f.cloud = corridorScanWithReflectors(0.0f);
        f.start_time = i * 0.1;
        f.end_time = i * 0.1 + 0.1;
        lp.onLidar(f);
    }
    PoseStamped before;
    ASSERT_TRUE(lp.getPose(before));
    EXPECT_NEAR(before.trans.x(), 5.0, 0.05);

    // 反光贴在车体系整体 +0.4m，静止重复观测不应拉动车体。
    double prev_x = before.trans.x();
    double max_step = 0.0;
    for (int i = 0; i < 20; ++i) {
        LidarFrame f;
        f.cloud = corridorScanWithReflectors(0.4f);
        f.start_time = 0.8 + i * 0.1;
        f.end_time = 0.9 + i * 0.1;
        lp.onLidar(f);
        PoseStamped e;
        ASSERT_TRUE(lp.getPose(e));
        max_step = std::max(max_step, std::fabs(e.trans.x() - prev_x));
        prev_x = e.trans.x();
    }
    EXPECT_LE(max_step, 0.05) << "没有独立地标时不能跟随反光组跳变";
    EXPECT_NEAR(prev_x, before.trans.x(), .05);
}

TEST(AbsoluteAnchorTest, SelfLearnedLandmarksConfirmAndAnchorLongitudinalDrift) {
    const std::string extra =
        "    strong_sigma: 0.10\n"
        "  odom_mode: fuse\n"
        "  local_map:\n    radius: 20.0\n"
        "  pose_fusion: eskf\n"
        "  fusion:\n    trans_update_mode: 1\n"
        "  corridor:\n"
        "    ratio_enter: 2.0\n"
        // 将进入走廊安排在可信观测结束后，让同一序列覆盖学习、失去强锚和恢复。
        "    suspect_frames: 23\n"
        "    enter_travel_m: 0.0\n"
        "    relock_enabled: false\n"
        "    reflector_landmark:\n"
        "      enabled: true\n"
        "      shadow: false\n"
        "      use_intensity_landmarks: true\n"
        "      learn_min_fitness: 0.5\n"
        "      learn_min_hits: 2\n"
        "      learn_voxel_m: 0.35\n"
        "      min_match_landmarks: 2\n"
        "      confirm_frames: 2\n"
        "      max_offset_m: 0.8\n"
        "      scan3d_intensity_min: 150.0\n";
    const auto cfg = writeFiles("lm_travel", makeCorridor(), extra, "radius_submap", "gicp");
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    ASSERT_TRUE(lp.setMap("/tmp/rosiwit_test_absolute_anchor_lm_travel.pcd"));
    lp.setInitPose(makePose(5., 1.5, 0., 0.));
    double prev_x = 5.;
    constexpr int frames = 80;
    for (int i = 1; i <= frames; ++i) {
        LidarFrame f;
        f.start_time = (i - 1) * .1;
        f.end_time = i * .1;
        for (int j = 1; j <= 10; ++j) {
            IMUSample imu;
            imu.time = f.start_time + .01 * j;
            lp.onImu(imu);
            if (j % 5 == 0) {
                auto wheel = makePose(.5 * imu.time, 0., 0., 0.);
                wheel.time = imu.time;
                lp.onOdom(wheel);
            }
        }
        // 前半段有可信绝对观测，沿走廊以 0.5m/s 行进，跨视角学习固定贴纸。
        const double travel = .5 * f.end_time;
        if (i <= 25) {
            auto anchor = makePose(5. + travel, 1.5, 0., 0.);
            anchor.time = f.end_time;
            lp.onAbsolute(anchor, trustedAbsCov(), true);
        }
        // 轮速持续报前进，33～40 帧车体实际未动，累计 0.4 m 纵向误差。
        const double slipped = .05 * std::clamp(i - 32, 0, 8);
        f.cloud = corridorScan();
        for (float x : {-3.8f, -1.7f, -.2f, 3.2f, 5.8f})
            for (float y : {-1.5f, 1.5f})
                for (float z : {.4f, .6f, .8f}) {
                    auto p = mkPoint(x - travel + slipped, y, z);
                    p.intensity = 1000.f;
                    f.cloud->push_back(p);
                }
        lp.onLidar(f);
        PoseStamped pose;
        ASSERT_TRUE(lp.getPose(pose));
        if (i == 40) EXPECT_GT(pose.trans.x() - (5. + travel - slipped), .30);
        if (i == 32) EXPECT_NEAR(pose.trans.x(), 5. + travel, .1);
        EXPECT_LE(std::abs(pose.trans.x() - prev_x), .18);
        prev_x = pose.trans.x();
    }
    const double uncorrected = 5. + .05 * frames;
    EXPECT_NEAR(prev_x, uncorrected - .40, .10) << "已跨视角确认的贴纸应逐步消除空转误差";
}

// 静止状态下的 bounded recovery 不应接受 180° 翻转的对称别名.
// 地图里只有 roomA 的 180° 旋转副本 (柱子位置绕 (4,4) 旋转 180°), 当前位姿朝 0° 的扫描
// 对当前朝向只匹配墙/地, 对 180° 翻转解柱子也完全重合 -> 旧搜索 ±180° 会锁到翻转解.
// 恢复候选必须受当前航向邻域约束: 应留在接近 0° 的解, 而不是翻到 ±180°.
TEST(AbsoluteAnchorTest, BoundedRecoveryRejectsFlippedYawAliasWhileStationary) {
    const CloudType::Ptr map = makeRoomWithRotatedPillars(true);
    const std::string extra =
        "  local_map:\n    radius: 20.0\n"
        "  pose_fusion: direct\n"
        "  global:\n"
        "    relocation_fitness: 0.70\n"
        "    retry_interval: 1\n";
    const std::string cfg = writeFiles("alias", map, extra, "radius_submap");
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_alias.pcd");
    lp.setInitPose(makePose(4.0, 4.0, 0.0, 0.0));
    for (int i = 0; i < 3; ++i) {
        LidarFrame f;
        f.cloud = roomScanAtCenter();
        f.start_time = i * 0.1;
        f.end_time = i * 0.1 + 0.1;
        lp.onLidar(f);
    }
    for (int i = 3; i < 40; ++i) {
        LidarFrame f;
        f.cloud.reset(new CloudType());   // 空帧: 连续 lost_patience 帧后稳定判 LOST
        f.start_time = i * 0.1;
        f.end_time = i * 0.1 + 0.1;
        lp.onLidar(f);
    }
    ASSERT_EQ(lp.getStatus(), ILocalization::LOST);
    for (int k = 0; k < 3; ++k) {
        LidarFrame f;
        f.cloud = roomScanAtCenter();
        f.start_time = 4.5 + k * 0.1;
        f.end_time = 4.6 + k * 0.1;
        lp.onLidar(f);
    }
    PoseStamped e;
    ASSERT_TRUE(lp.getPose(e));
    const double yaw_deg = std::atan2(e.rot(1, 0), e.rot(0, 0)) * 180.0 / M_PI;
    double err = std::fabs(yaw_deg);
    while (err > 180.0) err = std::fabs(360.0 - err);
    EXPECT_LT(err, 30.0) << "静止恢复不能锁到 180° 翻转的走廊别名, yaw=" << yaw_deg;
}

// 每帧扫描匹配都被接受 (沿廊退化), 同时有一个各方向可信的绝对观测说车沿廊在 seed + 0.8 m 处
// (修正量 < reset_trans). 0.1s 一帧, 共 20 帧; 结束位姿写到 out.
bool runCorridorAbsolute(int trans_update_mode, const std::string& tag, PoseStamped* out) {
    const CloudType::Ptr map = makeCorridor();
    // extra 接在 absolute 段 (2 空格) 的键之后: 退回 2 空格缩进才是 localization 下的键.
    const std::string extra =
        "  local_map:\n    radius: 20.0\n"
        "  pose_fusion: eskf\n  fusion:\n    trans_update_mode: " +
        std::to_string(trans_update_mode) + "\n";
    const std::string cfg = writeFiles(tag, map, extra, "radius_submap");
    if (cfg.empty()) return false;
    LocalizationPipeline lp;
    if (!lp.init(cfg)) return false;
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_" + tag + ".pcd");
    lp.setInitPose(makePose(5.0, 1.5, 0.0, 0.0));     // 种子: 沿廊差 0.8 m, 横向准确
    for (int i = 0; i < 20; ++i) {
        LidarFrame f;
        f.cloud = corridorScan();                     // 每帧新建 (管道可能就地处理点云)
        f.start_time = i * 0.1;
        f.end_time = i * 0.1 + 0.1;
        PoseStamped a = makePose(5.8, 1.5, 0.0, 0.0);
        a.time = f.start_time;
        lp.onAbsolute(a, trustedAbsCov());
        lp.onLidar(f);
    }
    return lp.getPose(*out);
}

// 带高度和横滚的位姿 (core 系): 验证"2D 观测没观测的自由度不被改动"用.
PoseStamped makeTilted(double x, double y) {
    PoseStamped p = makePose(x, y, 0.9, 0.0, 0.0);      // 雷达离地 0.9 m
    p.rot = p.rot * Eigen::AngleAxisd(3.0 * M_PI / 180.0, V3D::UnitX()).toRotationMatrix();
    return p;
}

double rollDeg(const M3D& R) { return std::atan2(R(2, 1), R(2, 2)) * 180.0 / M_PI; }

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

// 长走廊反光贴 (2026-12-05): 走廊帧被接受但沿廊退化; 反光贴观测说车沿廊偏了 0.8 m (< reset_trans).
// 修正量 < reset_trans 的绝对修正必须落到位姿上 —— 由它自己的协方差决定增益, 而不是被扫描匹配
// "沿廊不可观"的 (近) 零增益吃掉.
// 抓的错: 旧实现把混入绝对修正的 out_pose 当作扫描匹配结果喂给融合层 (带的是匹配的协方差).
// 方向性模式 (14004361 现场配置) 下沿廊分量被 axis_hold 整个丢掉, 输出位姿停在种子处.
TEST(AbsoluteAnchorTest, CorridorReflectorsCorrectAlongCorridorDirectional) {
    PoseStamped e;
    ASSERT_TRUE(runCorridorAbsolute(1, "corridor_dir", &e));
    EXPECT_NEAR(e.trans.x(), 5.8, 0.05) << "沿廊的绝对修正 (< reset_trans) 要落到位姿上";
    EXPECT_NEAR(e.trans.y(), 1.5, 0.03) << "横向本来是准的, 不能动";
}

// 出厂默认是 legacy 模式 (trans_update_mode 0): 沿廊的大方差落在世界 x 轴上, 增益同样≈0.
// 同一个错与融合模式无关.
TEST(AbsoluteAnchorTest, CorridorReflectorsCorrectAlongCorridorLegacy) {
    PoseStamped e;
    ASSERT_TRUE(runCorridorAbsolute(0, "corridor_legacy", &e));
    EXPECT_NEAR(e.trans.x(), 5.8, 0.05) << "沿廊的绝对修正 (< reset_trans) 要落到位姿上";
    EXPECT_NEAR(e.trans.y(), 1.5, 0.03);
}

// 反光贴首次锚定修正量可能 >0.5m: 不能单帧硬跳 (回放无 AMCL 时首贴纸 1.2m 一帧跳).
// 可信观测按 trusted_max_step/帧 限幅渐进拉回, 最终收敛到观测位姿且不破坏 z/横滚.
TEST(AbsoluteAnchorTest, TrustedAbsoluteLargeCorrectionIsRateLimited) {
    const CloudType::Ptr map = makeScene();
    const std::string cfg = writeFiles(
        "rated", map,
        "    trusted_max_step: 0.25\n    trusted_max_yaw_deg: 2.0\n");
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_rated.pcd");
    lp.setInitPose(makePose(3.0, 3.0, 0.0, 0.0));
    double prev_x = 3.0;
    double max_step = 0.0;
    for (int i = 0; i < 20; ++i) {
        LidarFrame f;
        f.cloud = makeGarbageScan(1500, 7u + static_cast<unsigned>(i));
        f.start_time = i * 0.1;
        f.end_time = i * 0.1 + 0.1;
        PoseStamped a = makePose(5.0, 3.0, 0.0, 0.0);
        a.time = f.start_time;
        lp.onAbsolute(a, trustedAbsCov());
        lp.onLidar(f);
        PoseStamped e;
        ASSERT_TRUE(lp.getPose(e));
        max_step = std::max(max_step, std::fabs(e.trans.x() - prev_x));
        prev_x = e.trans.x();
    }
    EXPECT_LE(max_step, 0.30) << "可信绝对观测单帧修正必须限幅";
    PoseStamped e;
    ASSERT_TRUE(lp.getPose(e));
    EXPECT_NEAR(e.trans.x(), 5.0, 0.05) << "限幅后仍应收敛到观测位姿";
}

// ---- 2D 观测没观测的自由度 (z / roll / pitch) 不被采纳 ----
// 反光板 / AMCL 这类 2D 观测只观测平面位置和航向; 反光板节点发的位姿是 z=0、姿态水平.

// 大修正走整体重锚: 旧实现直接拿整份观测当位姿 -> z 被拉到 0、横滚被拉平.
TEST(AbsoluteAnchorTest, RelockKeepsUnobservedDofFromCurrentPose) {
    const CloudType::Ptr map = makeScene();
    // 关闭可信限幅, 走大修正重锚路径 (限幅路径见 TrustedAbsoluteLargeCorrectionIsRateLimited)
    const std::string cfg = writeFiles("relock_dof", map, "    trusted_max_step: 0.0\n");
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_relock_dof.pcd");
    lp.setInitPose(makeTilted(3.0, 3.0));
    for (int i = 0; i < 10; ++i) {
        LidarFrame f;
        f.cloud = makeGarbageScan(1500, 7u + static_cast<unsigned>(i));
        f.start_time = i * 0.1;
        f.end_time = i * 0.1 + 0.1;
        PoseStamped a = makePose(5.0, 3.0, 0.0, 0.0, 0.0);      // +2 m (-> 整体重锚); z=0、水平
        a.time = f.start_time;
        lp.onAbsolute(a, trustedAbsCov());
        lp.onLidar(f);
    }
    PoseStamped e;
    ASSERT_TRUE(lp.getPose(e));
    EXPECT_NEAR(e.trans.x(), 5.0, 0.05) << "平面位置被观测: 采纳";
    EXPECT_NEAR(e.trans.z(), 0.9, 1e-6) << "z 没被观测: 沿用当前位姿";
    EXPECT_NEAR(rollDeg(e.rot), 3.0, 1e-6) << "横滚没被观测: 沿用当前位姿";
}

// 小修正路径 (未被接收的帧 / direct 融合): 节点把没观测的自由度报成 0 方差, 旧实现据此把
// 它们当成"可信"一并采纳 —— z 和横滚每帧被拉向观测值一半.
TEST(AbsoluteAnchorTest, SmallCorrectionIgnoresUnobservedDof) {
    const CloudType::Ptr map = makeScene();
    const std::string cfg = writeFiles("small_dof", map, "");
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_small_dof.pcd");
    lp.setInitPose(makeTilted(3.0, 3.0));
    Eigen::Matrix<double, 6, 6> C = Eigen::Matrix<double, 6, 6>::Zero();   // 反光板节点的填法: 只有 x/y/yaw
    C(2, 2) = 0.02 * 0.02;
    C(3, 3) = C(4, 4) = 0.05 * 0.05;
    for (int i = 0; i < 10; ++i) {
        LidarFrame f;
        f.cloud = makeGarbageScan(1500, 7u + static_cast<unsigned>(i));
        f.start_time = i * 0.1;
        f.end_time = i * 0.1 + 0.1;
        PoseStamped a = makePose(3.3, 3.0, 0.0, 0.0, 0.0);      // +0.3 m (< reset_trans); z=0、水平
        a.time = f.start_time;
        lp.onAbsolute(a, C);
        lp.onLidar(f);
    }
    PoseStamped e;
    ASSERT_TRUE(lp.getPose(e));
    EXPECT_GT(e.trans.x(), 3.2) << "平面位置被观测: 采纳";
    EXPECT_NEAR(e.trans.z(), 0.9, 1e-6) << "z 没被观测, 即使观测把 z 方差报成 0";
    EXPECT_NEAR(rollDeg(e.rot), 3.0, 1e-6) << "横滚没被观测, 即使观测把旋转方差报成 0";
}

// ---- 电梯出梯交接由核心确认 (2026-12-25 E01) ----
// 机器人在 (x, y) 朝 +x 看到的场景 (车体系, 7m 内): "3D 好"的帧 (能对上地图).
CloudType::Ptr sceneScanAt(double x, double y) {
    const CloudType::Ptr map = makeScene();
    CloudType::Ptr out(new CloudType());
    for (const auto& p : map->points) {
        const float dx = p.x - static_cast<float>(x), dy = p.y - static_cast<float>(y);
        if (dx * dx + dy * dy > 49.0f) continue;
        out->push_back(mkPoint(dx, dy, p.z));
    }
    return out;
}

// 第 i 帧 (0.1s 一帧): 垃圾扫描 (3D 弱) 或真实场景扫描 (3D 好), 带一个不可信的强 2D 观测
// (NDT/AMCL 经绝对约束通路进来的样子), 时间 = 帧起始. with_2d=false 只喂扫描 (2D 断流).
void feedElevatorFrame(LocalizationPipeline& lp, double t0, const PoseStamped& abs, bool good_3d,
                       bool with_2d = true) {
    LidarFrame f;
    f.cloud = good_3d ? sceneScanAt(abs.trans.x(), abs.trans.y())
                      : makeGarbageScan(1500, 7u + static_cast<unsigned>(t0 * 10.0));
    f.start_time = t0;
    f.end_time = t0 + 0.1;
    if (with_2d) {
        PoseStamped a = abs;
        a.time = t0;
        lp.onAbsolute(a, trustedAbsCov(), /*trusted=*/false);
    }
    lp.onLidar(f);
}

// 进梯 -> 20 帧 2D 强观测支撑 (LOCALIZED, 位姿在 (3,3)), 仍在 Active.
// min_coverage=0.9: 垃圾扫描 (fitness≈0.5) 被拒 = "3D 弱", 真实场景扫描 (fitness=1.0) 被接收 = "3D 好".
std::unique_ptr<LocalizationPipeline> makeElevatorActive(const std::string& tag) {
    const std::string extra = "  local_map:\n    radius: 20.0\n";
    const std::string cfg = writeFiles(tag, makeScene(), extra, "radius_submap", "gicp", 0.9);
    std::unique_ptr<LocalizationPipeline> lp(new LocalizationPipeline());
    if (cfg.empty() || !lp->init(cfg)) return nullptr;
    lp->setMap("/tmp/rosiwit_test_absolute_anchor_" + tag + ".pcd");
    lp->setInitPose(makePose(3.3, 2.8, 0.0, 0.0));
    lp->setElevatorActive(true);
    const PoseStamped at3 = makePose(3.0, 3.0, 0.0, 0.0);
    for (int i = 0; i < 20; ++i) feedElevatorFrame(*lp, i * 0.1, at3, false);
    return lp;
}

// 进梯 -> 2D 支撑 -> 应用层报"出梯完成". 相位只在下一帧开头 (worker) 才变成 ExitPending:
// setElevatorActive() 跑在 ROS 回调线程, 只留请求, 不写相位.
std::unique_ptr<LocalizationPipeline> makeExitPending(const std::string& tag) {
    std::unique_ptr<LocalizationPipeline> lp = makeElevatorActive(tag);
    if (!lp) return nullptr;
    lp->setElevatorActive(false);
    return lp;
}

// 相位只由 worker 在帧边界推进. ROS 回调线程的 setElevatorActive 只留下请求 —— 否则关闭落在
// 一帧中间 (匹配进行到一半) 时, worker 读到 ExitPending 却还拿着上一次的计时起点 (或初值 -1),
// 立刻判"超时降级"并释放电梯锁: 假的交接超时 + 出舱门那一截姿态失去保护, 正是 E01 要防的.
TEST(ElevatorHandoverPipeline, CloseRequestIsAppliedOnWorkerFrameBoundary) {
    std::unique_ptr<LocalizationPipeline> lp = makeElevatorActive("elev_close_boundary");
    ASSERT_NE(lp, nullptr);
    ASSERT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::Active));
    lp->setElevatorActive(false);
    EXPECT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::Active))
            << "ROS 线程不写相位: 关闭请求到下一帧开头才生效";
    // 之后的第一帧 (3D 弱): 才进入 ExitPending, 计时起点就是这一帧, 不能立刻判超时
    feedElevatorFrame(*lp, 2.0, makePose(3.0, 3.0, 0.0, 0.0), false);
    EXPECT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::ExitPending));
    EXPECT_EQ(lp->elevatorDiag().handover_result, 0) << "刚请求退出的第一帧不能判超时";
    EXPECT_EQ(lp->getStatus(), ILocalization::LOCALIZED);
}

// 应用层报退出后 3D 仍弱: 2D 观测必须继续被核心**完整采纳** (不是发了被忽略), 直到核心确认 3D 接管.
TEST(ElevatorHandoverPipeline, ExitKeepsUntrusted2dUntil3dTakesOver) {
    std::unique_ptr<LocalizationPipeline> lp = makeExitPending("elev_keep2d");
    ASSERT_NE(lp, nullptr);
    EXPECT_EQ(lp->getStatus(), ILocalization::LOCALIZED);
    PoseStamped e;
    ASSERT_TRUE(lp->getPose(e));
    EXPECT_LT(std::hypot(e.trans.x() - 3.0, e.trans.y() - 3.0), 0.05);
    // 请求已发出, 但相位由 worker 在下一帧开头推进
    EXPECT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::Active));

    // 退出后 2D 说车挪到了 (3.1, 3.0): 位姿要跟着走
    const PoseStamped moved = makePose(3.1, 3.0, 0.0, 0.0);
    for (int i = 0; i < 10; ++i) feedElevatorFrame(*lp, 2.0 + i * 0.1, moved, false);
    EXPECT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::ExitPending));
    EXPECT_EQ(lp->getStatus(), ILocalization::LOCALIZED);
    ASSERT_TRUE(lp->getPose(e));
    EXPECT_NEAR(e.trans.x(), 3.1, 0.05) << "2D 仍被完整采纳, x=" << e.trans.x();
    EXPECT_EQ(lp->elevatorDiag().handover_result, 0) << "超时前不能推断交接结果";
}

// 单帧 3D 高分不能结束交接.
TEST(ElevatorHandoverPipeline, SingleGood3dFrameDoesNotFinishHandover) {
    std::unique_ptr<LocalizationPipeline> lp = makeExitPending("elev_single");
    ASSERT_NE(lp, nullptr);
    const PoseStamped at3 = makePose(3.0, 3.0, 0.0, 0.0);
    feedElevatorFrame(*lp, 2.0, at3, /*good_3d=*/true);
    EXPECT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::ExitPending))
            << "单帧 3D 高分 match=" << lp->confidence();
    EXPECT_EQ(lp->elevatorDiag().handover_good, 1);
}

// 连续 15 帧 3D 稳定且与 2D 一致: 核心确认接管, 电梯流程结束.
TEST(ElevatorHandoverPipeline, FifteenGoodFramesTakeOver) {
    std::unique_ptr<LocalizationPipeline> lp = makeExitPending("elev_takeover");
    ASSERT_NE(lp, nullptr);
    const PoseStamped at3 = makePose(3.0, 3.0, 0.0, 0.0);
    int frame = 0;
    for (; frame < 14; ++frame) {
        feedElevatorFrame(*lp, 2.0 + frame * 0.1, at3, /*good_3d=*/true);
        ASSERT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::ExitPending))
                << "第 " << frame + 1 << " 帧就结束了交接, match=" << lp->confidence();
    }
    feedElevatorFrame(*lp, 2.0 + frame * 0.1, at3, /*good_3d=*/true);
    EXPECT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::Off));
    EXPECT_EQ(lp->elevatorDiag().handover_result, static_cast<int>(ElevatorHandoverOutcome::kTakenOver));
    EXPECT_EQ(lp->getStatus(), ILocalization::LOCALIZED);
}

// 3D 一直没恢复: 等待超过 handover_timeout 后进入**明确的**超时降级 (不是悄悄当成接管成功).
TEST(ElevatorHandoverPipeline, HandoverTimesOutWithExplicitState) {
    std::unique_ptr<LocalizationPipeline> lp = makeExitPending("elev_timeout");
    ASSERT_NE(lp, nullptr);
    const PoseStamped at3 = makePose(3.0, 3.0, 0.0, 0.0);
    for (int i = 0; i < 29; ++i) {
        feedElevatorFrame(*lp, 2.0 + i * 0.1, at3, false);
        ASSERT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::ExitPending)) << i;
    }
    // 第 30 帧: 距请求退出 3.0s (20 帧 x 0.1s 已在 ExitPending... 超时在第 30 帧后生效)
    for (int i = 29; i < 35; ++i) {
        feedElevatorFrame(*lp, 2.0 + i * 0.1, at3, false);
        if (lp->elevatorPhase() == static_cast<int>(ElevatorHandoverPhase::Off)) break;
    }
    EXPECT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::Off));
    EXPECT_EQ(lp->elevatorDiag().handover_result, static_cast<int>(ElevatorHandoverOutcome::kTimedOut));
}

// 交接等待期间换图 (舱内切层): 接管计数清零, 相位保持.
TEST(ElevatorHandoverPipeline, MapSwitchResetsHandoverCounters) {
    std::unique_ptr<LocalizationPipeline> lp = makeExitPending("elev_mapswitch");
    ASSERT_NE(lp, nullptr);
    const PoseStamped at3 = makePose(3.0, 3.0, 0.0, 0.0);
    feedElevatorFrame(*lp, 2.0, at3, /*good_3d=*/true);
    feedElevatorFrame(*lp, 2.1, at3, /*good_3d=*/true);
    ASSERT_EQ(lp->elevatorDiag().handover_good, 2);
    lp->setMap("/tmp/rosiwit_test_absolute_anchor_elev_mapswitch.pcd");
    lp->setInitPose(makePose(3.0, 3.0, 0.0, 0.0));
    EXPECT_EQ(lp->elevatorDiag().handover_good, 0);
    EXPECT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::ExitPending));
}

// ---- 2D 主模式 (amcl_primary) 的启动 / 退出等待环 (2026-12-25 E10) ----
std::unique_ptr<LocalizationPipeline> makePrimary(const std::string& tag) {
    const std::string extra =
        "  elevator:\n    mode: amcl_primary\n"
        "  local_map:\n    radius: 20.0\n";
    const std::string cfg = writeFiles(tag, makeScene(), extra, "radius_submap", "gicp", 0.9);
    std::unique_ptr<LocalizationPipeline> lp(new LocalizationPipeline());
    if (cfg.empty() || !lp->init(cfg)) return nullptr;
    // 2D base 位姿 -> 核心 lidar 位姿的换算需要 base<-lidar 外参 (这里单位外参).
    lp->setMountExtrinsic(M3D::Identity(), M3D::Identity(), V3D::Zero(), V3D::Zero());
    lp->setMap("/tmp/rosiwit_test_absolute_anchor_" + tag + ".pcd");
    lp->setInitPose(makePose(3.3, 2.8, 0.0, 0.0));
    return lp;
}

// 进梯 -> 2D 就绪并成为主输出 -> 20 帧稳定在 (3,3) -> 应用层报退出.
std::unique_ptr<LocalizationPipeline> makePrimaryExitPending(const std::string& tag) {
    std::unique_ptr<LocalizationPipeline> lp = makePrimary(tag);
    if (!lp) return nullptr;
    lp->setElevatorActive(true);
    const PoseStamped at3 = makePose(3.0, 3.0, 0.0, 0.0);
    for (int i = 0; i < 20; ++i) feedElevatorFrame(*lp, i * 0.1, at3, false);
    lp->setElevatorActive(false);
    return lp;
}

// 启动: 2D 就绪 (首个新鲜 2D 位姿) 之前不切主输出, 核心照常跑 3D ——
// 旧实现一打开就切主输出并回 INIT, 而 ROS 播种又要等"开门后发布的位姿", 双方互相等.
TEST(ElevatorPrimaryPipeline, WaitsFor2dReadyBeforeSwitchingPrimary) {
    std::unique_ptr<LocalizationPipeline> lp = makePrimary("elev_primary_ready");
    ASSERT_NE(lp, nullptr);
    lp->setElevatorActive(true);
    const PoseStamped at3 = makePose(3.0, 3.0, 0.0, 0.0);
    for (int i = 0; i < 10; ++i) feedElevatorFrame(*lp, i * 0.1, at3, false, /*with_2d=*/false);
    EXPECT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::Active));
    EXPECT_FALSE(lp->elevatorDiag().primary) << "2D 未就绪就切了主输出";
    PoseStamped e;
    EXPECT_TRUE(lp->getPose(e)) << "2D 就绪前核心照常输出 (非主模式快照有效)";
    EXPECT_NE(lp->getStatus(), ILocalization::LOST);

    feedElevatorFrame(*lp, 1.0, at3, false);
    EXPECT_TRUE(lp->elevatorDiag().primary) << "首个新鲜 2D 到达后应切为主输出";
    EXPECT_EQ(lp->getStatus(), ILocalization::LOCALIZED);
    ASSERT_TRUE(lp->getPose(e));
    EXPECT_LT(std::hypot(e.trans.x() - 3.0, e.trans.y() - 3.0), 0.05);
}

// 退出: 3D 恢复得比 handover_timeout 晚. 超时不是"接管成功", 但 2D 仍是唯一依据: 继续输出 2D
// (状态 INIT, 相位 ExitTimedOut), 等 3D 连续稳定后才真正接管.
TEST(ElevatorPrimaryPipeline, HandoverTimeoutKeeps2dOutputThen3dTakesOver) {
    std::unique_ptr<LocalizationPipeline> lp = makePrimaryExitPending("elev_primary_timeout");
    ASSERT_NE(lp, nullptr);
    // 关闭请求已发出; 相位在下一帧开头由 worker 推进成 ExitPending
    ASSERT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::Active));
    const PoseStamped moved = makePose(3.1, 3.0, 0.0, 0.0);
    for (int i = 0; i < 40; ++i) {
        feedElevatorFrame(*lp, 2.0 + i * 0.1, moved, false);
        if (i < 30) {
            ASSERT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::ExitPending)) << i;
        }
    }
    EXPECT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::ExitTimedOut));
    EXPECT_EQ(lp->elevatorDiag().handover_result, static_cast<int>(ElevatorHandoverOutcome::kTimedOut));
    EXPECT_EQ(lp->getStatus(), ILocalization::INIT) << "交接没确认, 不能报 LOCALIZED";
    EXPECT_TRUE(lp->elevatorDiag().primary) << "超时后 2D 仍是主输出";
    PoseStamped e;
    ASSERT_TRUE(lp->getPose(e));
    EXPECT_NEAR(e.trans.x(), 3.1, 0.05) << "位姿仍跟 2D";

    for (int i = 0; i < 15; ++i) {
        feedElevatorFrame(*lp, 6.0 + i * 0.1, moved, /*good_3d=*/true);
    }
    EXPECT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::Off));
    EXPECT_EQ(lp->elevatorDiag().handover_result, static_cast<int>(ElevatorHandoverOutcome::kTakenOver));
    EXPECT_FALSE(lp->elevatorDiag().primary);
    EXPECT_EQ(lp->getStatus(), ILocalization::LOCALIZED);
}

// 2D 途中断流: 旧实现每帧清计数并回 INIT, 永远等不到接管. 断流超过 handover_timeout 后退出主模式,
// 之后 3D 恢复要能靠常规捕获重新 LOCALIZED (独立的 3D 重新捕获路径).
TEST(ElevatorPrimaryPipeline, SecondFloor2dDropoutExitsTo3dRecapture) {
    std::unique_ptr<LocalizationPipeline> lp = makePrimaryExitPending("elev_primary_dropout");
    ASSERT_NE(lp, nullptr);
    const PoseStamped at3 = makePose(3.0, 3.0, 0.0, 0.0);
    for (int i = 0; i < 10; ++i) feedElevatorFrame(*lp, 2.0 + i * 0.1, at3, false);
    for (int i = 10; i < 45; ++i) {
        feedElevatorFrame(*lp, 2.0 + i * 0.1, at3, false, /*with_2d=*/false);
        if (lp->elevatorPhase() == static_cast<int>(ElevatorHandoverPhase::Off)) break;
    }
    EXPECT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::Off)) << "2D 断流超时后应退出主模式";
    EXPECT_FALSE(lp->elevatorDiag().primary);
    EXPECT_EQ(lp->getStatus(), ILocalization::INIT);
    for (int i = 0; i < 6; ++i) {
        feedElevatorFrame(*lp, 7.0 + i * 0.1, at3, /*good_3d=*/true, /*with_2d=*/false);
    }
    EXPECT_EQ(lp->getStatus(), ILocalization::LOCALIZED) << "3D 恢复后应靠常规捕获重新定位";
    PoseStamped e;
    ASSERT_TRUE(lp->getPose(e));
    EXPECT_LT(std::hypot(e.trans.x() - 3.0, e.trans.y() - 3.0), 0.10);
}

// 交接期间应用层又发 lift_type=1 (退了一半又进梯): 回到 Active, 位姿不重置.
TEST(ElevatorPrimaryPipeline, ReopenDuringExitPendingReturnsToActive) {
    std::unique_ptr<LocalizationPipeline> lp = makePrimaryExitPending("elev_primary_reopen");
    ASSERT_NE(lp, nullptr);
    const PoseStamped at3 = makePose(3.0, 3.0, 0.0, 0.0);
    feedElevatorFrame(*lp, 2.0, at3, false);
    feedElevatorFrame(*lp, 2.1, at3, false);
    PoseStamped before;
    ASSERT_TRUE(lp->getPose(before));
    lp->setElevatorActive(true);
    EXPECT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::ExitPending))
            << "重新打开的请求到下一帧开头才生效 (worker 单写者)";
    feedElevatorFrame(*lp, 2.2, at3, false);
    EXPECT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::Active));
    EXPECT_TRUE(lp->elevatorDiag().primary) << "主输出不中断";
    PoseStamped after;
    ASSERT_TRUE(lp->getPose(after));
    EXPECT_LT((after.trans - before.trans).norm(), 0.01);
    EXPECT_EQ(lp->getStatus(), ILocalization::LOCALIZED);
}

// 2D 从未就绪就收到关闭: 没有东西可以交接, 不进入交接等待.
TEST(ElevatorPrimaryPipeline, CloseBefore2dReadyGoesOff) {
    std::unique_ptr<LocalizationPipeline> lp = makePrimary("elev_primary_close");
    ASSERT_NE(lp, nullptr);
    lp->setElevatorActive(true);
    const PoseStamped at3 = makePose(3.0, 3.0, 0.0, 0.0);
    for (int i = 0; i < 5; ++i) feedElevatorFrame(*lp, i * 0.1, at3, false, /*with_2d=*/false);
    lp->setElevatorActive(false);
    EXPECT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::Active)) << "请求先挂在下一帧";
    feedElevatorFrame(*lp, 0.5, at3, false, /*with_2d=*/false);
    EXPECT_EQ(lp->elevatorPhase(), static_cast<int>(ElevatorHandoverPhase::Off))
            << "2D 从未就绪: 没有可交接的主输出, 直接 Off";
    EXPECT_FALSE(lp->elevatorDiag().primary);
}

// ---- 绝对观测的应用规则 (2026-12-25 E03/E04/E05/E06/E09) ----
// 一帧垃圾扫描 (3D 被拒) + 一个绝对观测 (时间 = 帧起始).
void feedAbsFrame(LocalizationPipeline& lp, double t0, const PoseStamped& abs,
                  const Eigen::Matrix<double, 6, 6>& cov, bool trusted) {
    LidarFrame f;
    f.cloud = makeGarbageScan(1500, 7u + static_cast<unsigned>(t0 * 10.0));
    f.start_time = t0;
    f.end_time = t0 + 0.1;
    PoseStamped a = abs;
    a.time = t0;
    lp.onAbsolute(a, cov, trusted);
    lp.onLidar(f);
}

// E04: 3D 被拒的帧, 2D 修正只改了帧输出 (out_pose) 没进 ESKF; 高频输出读 ESKF -> 两路相差一个修正量,
// 静止时每帧在"修正后/未修正"之间来回跳. 修正必须进同一个估计器.
TEST(AbsoluteApply, Rejected3dFeedsSameEstimatorAsHighRate) {
    const std::string cfg = writeFiles("abs_e04", makeScene(), "  pose_fusion: eskf\n");
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_abs_e04.pcd");
    lp.setInitPose(makePose(3.0, 3.0, 0.0, 0.0));
    const PoseStamped target = makePose(3.2, 3.0, 0.0, 0.0);
    for (int i = 0; i < 20; ++i) {
        const double t0 = i * 0.1;
        feedAbsFrame(lp, t0, target, trustedAbsCov(), /*trusted=*/true);
        if (i < 4) continue;
        PoseStamped e, pred;
        ASSERT_TRUE(lp.getPose(e));
        ASSERT_TRUE(lp.predictAt(t0 + 0.1, pred));
        EXPECT_LT(std::fabs(e.trans.x() - pred.trans.x()), 0.01) << "frame " << i;
        EXPECT_LT(std::fabs(e.trans.y() - pred.trans.y()), 0.01) << "frame " << i;
    }
    PoseStamped e;
    ASSERT_TRUE(lp.getPose(e));
    EXPECT_NEAR(e.trans.x(), 3.2, 0.03);
    EXPECT_NEAR(e.trans.y(), 3.0, 0.01);
}

// 匹配连续被拒时, coast 重锚只用于给 ICP 一个起点, 不能把对外帧输出冻结在
// 最后一次接受位姿上; 否则帧输出(10Hz)与 ESKF 高频预测(20Hz)分叉, 在走廊里
// 表现为位姿在旧位置和预测位置之间来回跳 (录包 14004B44: 最大跳 1.78m).
TEST(AbsoluteApply, RejectedFramesKeepOutputOnHighRatePrediction) {
    const std::string extra =
        "  pose_fusion: eskf\n"
        "  odom_mode: fuse\n"
        "  fusion:\n    trans_update_mode: 1\n";
    const std::string cfg = writeFiles("abs_reject_coast", makeScene(), extra,
                                       "radius_submap", "gicp", 0.9);
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_abs_reject_coast.pcd");
    lp.setInitPose(makePose(2.0, 4.0, 0.0, 0.0));

    const double v = 0.8;
    auto odomAt = [&](int i) {
        const double t = i * 0.1;
        PoseStamped o = makePose(0.0 + v * t, 0.0, 0.0, 0.0);
        o.time = t;
        return o;
    };
    double imu_t = 0.0;
    auto feedImuTo = [&](double t_end) {
        while (imu_t + 0.02 <= t_end + 1e-6) {
            imu_t += 0.02;
            IMUSample s;
            s.time = imu_t;
            s.gyro = V3D::Zero();
            s.acc = V3D(0.0, 0.0, 9.81);
            lp.onImu(s);
        }
    };
    // 先正常跟踪 20 帧, 让 ESKF 的速度观测稳定并可被 high-rate predict 使用.
    for (int i = 0; i < 20; ++i) {
        const double t = i * 0.1;
        lp.onOdom(odomAt(i));
        feedImuTo(t + 0.1);
        LidarFrame f;
        f.cloud = sceneScanAt(2.0 + v * (t + 0.1), 4.0);
        f.start_time = t;
        f.end_time = t + 0.1;
        lp.onLidar(f);
    }
    ASSERT_EQ(lp.getStatus(), ILocalization::LOCALIZED);
    PoseStamped before;
    ASSERT_TRUE(lp.getPose(before));

    // 连续垃圾扫描 (3D 匹配被拒) 并保持轮速/IMU 运动; coast 重锚在 5 帧后触发.
    for (int i = 20; i < 32; ++i) {
        const double t = i * 0.1;
        lp.onOdom(odomAt(i));
        feedImuTo(t + 0.1);
        LidarFrame f;
        f.cloud = makeGarbageScan(1500, 7u + static_cast<unsigned>(i));
        f.start_time = t;
        f.end_time = t + 0.1;
        lp.onLidar(f);
    }
    const double t_end = 32 * 0.1;
    PoseStamped e, pred;
    ASSERT_TRUE(lp.getPose(e));
    ASSERT_TRUE(lp.predictAt(t_end, pred));
    EXPECT_LT(std::fabs(e.trans.x() - pred.trans.x()), 0.03)
        << "拒帧输出必须与高频预测同源: out_x=" << e.trans.x()
        << " pred_x=" << pred.trans.x() << " before_x=" << before.trans.x();
    EXPECT_GT(e.trans.x(), before.trans.x() + 0.4)
        << "拒帧期间不能冻结在最后一次接受位姿";
}

// E05 数值反例: 平面协方差 X/Y sigma 0.05/0.8m, 残差 (1.2, 2.0). 方向门控只留 X (0.5625m, 触发重锚),
// 旧实现重锚时把**原始** XY 和完整航向差写回 -> Y 被拉走 2m, 不可信航向也被整份采纳.
TEST(AbsoluteApply, BigUntrustedCorrectionKeepsUntrustedAxes) {
    const std::string cfg = writeFiles("abs_e05a", makeScene(), "");
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_abs_e05a.pcd");
    lp.setInitPose(makePose(3.0, 3.0, 0.0, 0.0));
    lp.setElevatorActive(true);
    Eigen::Matrix<double, 6, 6> C = Eigen::Matrix<double, 6, 6>::Identity();
    C(0, 0) = C(1, 1) = 0.25;          // roll/pitch 不可信
    C(2, 2) = 0.3 * 0.3;               // 航向 sigma 0.3rad (> yaw_sigma_max 0.10): 不可信
    C(3, 3) = 0.05 * 0.05;             // x 可信
    C(4, 4) = 0.8 * 0.8;               // y 不可信
    C(5, 5) = 1.0;
    const PoseStamped obs = makePose(4.2, 5.0, 0.0, 10.0);   // +1.2m / +2.0m / +10deg
    for (int i = 0; i < 3; ++i) feedAbsFrame(lp, i * 0.1, obs, C, /*trusted=*/false);
    PoseStamped e;
    ASSERT_TRUE(lp.getPose(e));
    EXPECT_NEAR(e.trans.y(), 3.0, 0.01) << "Y 方向不可信 (sigma 0.8m), 不能被拉走";
    const double yaw_deg = std::atan2(e.rot(1, 0), e.rot(0, 0)) * 180.0 / M_PI;
    EXPECT_NEAR(yaw_deg, 0.0, 0.5) << "航向不可信 (sigma 0.3rad), 不能被改写";
}

// 电梯 NDT 的大创新: 协方差再小也要连续独立观测 + 运动一致确认后才重锚, 且不跳变 (输出限速仍有效).
TEST(AbsoluteApply, BigUntrustedCorrectionNeedsConfirmation) {
    const std::string cfg = writeFiles("abs_e05b", makeScene(), "");
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_abs_e05b.pcd");
    lp.setInitPose(makePose(3.0, 3.0, 0.0, 0.0));
    lp.setElevatorActive(true);
    const PoseStamped obs = makePose(4.2, 3.0, 0.0, 0.0);   // +1.2m: 各方向可信但不可信来源
    feedAbsFrame(lp, 0.0, obs, trustedAbsCov(), /*trusted=*/false);
    PoseStamped e;
    ASSERT_TRUE(lp.getPose(e));
    EXPECT_LT(std::fabs(e.trans.x() - 3.0), 0.02) << "第一份观测不能直接触发重锚";

    feedAbsFrame(lp, 0.1, obs, trustedAbsCov(), /*trusted=*/false);
    ASSERT_TRUE(lp.getPose(e));
    EXPECT_GT(e.trans.x(), 3.0) << "连续两份一致观测后应开始重锚";
    EXPECT_LT(e.trans.x(), 4.2);
    EXPECT_LE(e.trans.x() - 3.0, 0.21) << "输出限速 2m/s x 0.1s: 单帧最多 0.2m, x=" << e.trans.x();

    for (int i = 2; i < 17; ++i) feedAbsFrame(lp, i * 0.1, obs, trustedAbsCov(), /*trusted=*/false);
    ASSERT_TRUE(lp.getPose(e));
    EXPECT_NEAR(e.trans.x(), 4.2, 0.05);
    EXPECT_NEAR(e.trans.y(), 3.0, 0.02);
}

// E06: 修正量用当前帧位姿算、却打上观测的旧时间戳交给融合器 -> 新息里混进 v·延迟 的虚假项.
// 车以 1m/s 直线走, 可信观测打在**帧起始**时刻的真值上; 残差必须相对观测时刻的估计计算.
TEST(AbsoluteApply, ResidualUsesEstimateAtObservationTime) {
    const auto run = [](const char* tag, bool with_abs) -> double {
        const std::string extra =
            "  local_map:\n    radius: 20.0\n"
            "  pose_fusion: eskf\n"
            "  fusion:\n    gain_trans: 0.98\n";   // 融合器基本跟准 (滞后 ~2mm): "两个估计都准确"
        const std::string cfg = writeFiles(tag, makeScene(), extra, "radius_submap", "gicp");
        LocalizationPipeline lp;
        if (cfg.empty() || !lp.init(cfg)) return 1e9;
        lp.setMap(std::string("/tmp/rosiwit_test_absolute_anchor_") + tag + ".pcd");
        lp.setInitPose(makePose(2.0, 4.0, 0.0, 0.0));
        double x_end = 2.0;
        for (int i = 0; i < 40; ++i) {
            const double t0 = i * 0.1;
            x_end = 2.0 + 1.0 * (t0 + 0.1);
            if (with_abs) {
                // 观测时刻 (帧起始) 的真值; 两个估计都准确时残差只应反映真实滞后
                PoseStamped a = makePose(2.0 + 1.0 * t0, 4.0, 0.0, 0.0);
                a.time = t0;
                lp.onAbsolute(a, trustedAbsCov());
            }
            LidarFrame f;
            f.cloud = sceneScanAt(x_end, 4.0);   // 帧末时刻的扫描 (四面墙 + 两根柱子: x/yaw 都可观)
            f.start_time = t0;
            f.end_time = t0 + 0.1;
            lp.onLidar(f);
        }
        PoseStamped e;
        if (!lp.getPose(e)) return 1e9;
        return std::fabs(x_end - e.trans.x());
    };
    const double lag_with = run("abs_e06a", true);
    const double lag_without = run("abs_e06b", false);
    EXPECT_LT(lag_with, 1e8) << "有观测运行失败";
    EXPECT_LT(lag_without, 1e8) << "无观测运行失败";
    // 两个估计都跟得住时, 打在帧起始真值上的观测不应带 v x 延迟 的虚假回拉项.
    // 实测 (本夹具, ESKF 无 IMU 传播): 旧实现 (残差相对当前帧位姿) 末帧滞后 0.13m, 按观测时刻的
    // 估计计算后 0.08m; 没有观测时跟踪直接掉队 (>2m).
    EXPECT_LE(lag_with, 0.5 * lag_without)
            << "按观测时刻对齐后, 观测应把滞后拉回: lag_with=" << lag_with
            << " lag_without=" << lag_without;
    EXPECT_LT(lag_with, 0.10) << "不应有系统性回拉: lag_with=" << lag_with;
}

// E09: 跟踪级 2D 观测 (平面 sigma 0.25m, 不构成强锚) 在电梯窗口内仍可用于跟踪:
// 已锁定时不能因为它不强就判丢 (保留相对传播并带不确定度), 但也不能拿它当锁定证据.
TEST(AbsoluteApply, TrackingGrade2dExemptsLostButNotAcquisition) {
    const std::string cfg = writeFiles("abs_e09", makeScene(), "");
    ASSERT_FALSE(cfg.empty());
    Eigen::Matrix<double, 6, 6> track = trustedAbsCov();
    track(3, 3) = track(4, 4) = 0.25 * 0.25;   // 平面 sigma 0.25m: > strong_sigma (0.15), <= sigma_max

    // A) 先靠强观测锁定, 再换成跟踪级观测: 不判丢, 位姿仍跟着走
    {
        LocalizationPipeline lp;
        ASSERT_TRUE(lp.init(cfg));
        lp.setMap("/tmp/rosiwit_test_absolute_anchor_abs_e09.pcd");
        lp.setInitPose(makePose(3.0, 3.0, 0.0, 0.0));
        lp.setElevatorActive(true);
        for (int i = 0; i < 5; ++i) {
            feedAbsFrame(lp, i * 0.1, makePose(3.0, 3.0, 0.0, 0.0), trustedAbsCov(), false);
        }
        ASSERT_EQ(lp.getStatus(), ILocalization::LOCALIZED);
        for (int i = 5; i < 45; ++i) {
            feedAbsFrame(lp, i * 0.1, makePose(3.1, 3.0, 0.0, 0.0), track, false);
        }
        EXPECT_EQ(lp.getStatus(), ILocalization::LOCALIZED)
                << "跟踪级 2D 仍被作用: 不能因 3D 弱判丢 (> lost_patience 帧)";
        PoseStamped e;
        ASSERT_TRUE(lp.getPose(e));
        EXPECT_NEAR(e.trans.x(), 3.1, 0.05);
    }
    // B) 只有跟踪级观测: 不能当锁定证据
    {
        LocalizationPipeline lp;
        ASSERT_TRUE(lp.init(cfg));
        lp.setMap("/tmp/rosiwit_test_absolute_anchor_abs_e09.pcd");
        lp.setInitPose(makePose(3.0, 3.0, 0.0, 0.0));
        lp.setElevatorActive(true);
        for (int i = 0; i < 45; ++i) {
            feedAbsFrame(lp, i * 0.1, makePose(3.0, 3.0, 0.0, 0.0), track, false);
        }
        EXPECT_NE(lp.getStatus(), ILocalization::LOCALIZED) << "跟踪级观测不是锁定证据";
    }
}

// E03 (消费校验): 换图后, 早于新图第一帧采样的观测属于旧图, 核心必须丢弃.
TEST(AbsoluteApply, ObservationOlderThanMapLoadIsDropped) {
    const std::string cfg = writeFiles("abs_e03", makeScene(), "");
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_abs_e03.pcd");
    lp.setInitPose(makePose(3.0, 3.0, 0.0, 0.0));
    for (int i = 0; i < 5; ++i) {
        feedAbsFrame(lp, i * 0.1, makePose(3.0, 3.0, 0.0, 0.0), trustedAbsCov(), true);
    }
    ASSERT_EQ(lp.getStatus(), ILocalization::LOCALIZED);
    // 换图 (同一张图重新加载); 一个"晚返回的旧任务"带着换图前的时间戳送到
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_abs_e03.pcd");
    lp.setInitPose(makePose(3.0, 3.0, 0.0, 0.0));
    PoseStamped stale = makePose(5.0, 3.0, 0.0, 0.0);
    stale.time = 9.95;
    lp.onAbsolute(stale, trustedAbsCov(), true);
    LidarFrame f;
    f.cloud = makeGarbageScan(1500, 99u);
    f.start_time = 10.0;
    f.end_time = 10.1;
    lp.onLidar(f);
    EXPECT_EQ(lp.elevatorDiag().abs_stale_dropped, 1u);
    PoseStamped e;
    ASSERT_TRUE(lp.getPose(e));
    EXPECT_NEAR(e.trans.x(), 3.0, 0.05) << "换图前的观测不能作用到新图";
    EXPECT_NEAR(e.trans.y(), 3.0, 0.05);
}

// ---- 3D 局部目标为空 (2026-12-25 E07) ----
// 轿厢在楼层图里缺关键帧时, 按位姿裁出的局部目标是空的. 旧实现在这里回退旧位姿、复位融合器并
// 提前 return: 2D 主输出和 NDT 绝对观测都没机会执行, 即使 NDT 有效也一起被截断.
// 现在: 当作"本帧无 3D 证据", 继续跑 2D / 运动传播 / 健康判定.

// 走廊地图, 机器人在 (5, 20): 离最近的墙 (y=0/3) 17m, 半径 3m 的局部目标是空的.
std::string emptyTargetConfig(const std::string& tag) {
    return writeFiles(tag, makeCorridor(), "  local_map:\n    radius: 3.0\n", "radius_submap",
                      "gicp", 0.9);
}

TEST(EmptyTargetTest, Empty3dTargetStillConsumes2dAbsolute) {
    const std::string cfg = emptyTargetConfig("empty_tgt_abs");
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_empty_tgt_abs.pcd");
    lp.setInitPose(makePose(5.0, 20.0, 0.0, 0.0));
    for (int i = 0; i < 5; ++i) {
        feedAbsFrame(lp, i * 0.1, makePose(5.0, 20.0, 0.0, 0.0), trustedAbsCov(), true);
    }
    EXPECT_EQ(lp.getStatus(), ILocalization::LOCALIZED) << "未过期的平面证据仍要被消费 (强锚)";
    PoseStamped e;
    ASSERT_TRUE(lp.getPose(e));
    EXPECT_NEAR(std::hypot(e.trans.x() - 5.0, e.trans.y() - 20.0), 0.0, 0.05);
    for (int i = 5; i < 10; ++i) {
        feedAbsFrame(lp, i * 0.1, makePose(5.2, 20.0, 0.0, 0.0), trustedAbsCov(), true);
    }
    ASSERT_TRUE(lp.getPose(e));
    EXPECT_NEAR(e.trans.x(), 5.2, 0.05) << "绝对观测的修正要落到输出位姿";
}

// 没有任何证据: 如实降级 (连续不健康帧后 LOST), 而不是停在 INIT 或冻在旧位姿上.
TEST(EmptyTargetTest, Empty3dTargetWithoutEvidenceDegradesToLost) {
    const std::string cfg = emptyTargetConfig("empty_tgt_lost");
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_empty_tgt_lost.pcd");
    lp.setInitPose(makePose(5.0, 20.0, 0.0, 0.0));
    for (int i = 0; i < 35; ++i) {
        LidarFrame f;
        f.cloud = makeGarbageScan(1500, 7u + static_cast<unsigned>(i));
        f.start_time = i * 0.1;
        f.end_time = i * 0.1 + 0.1;
        lp.onLidar(f);
    }
    EXPECT_EQ(lp.getStatus(), ILocalization::LOST);
}

// 电梯姿态锁在帧输出端生效 (planarizePose); 高频预测走同一条约束, 两路的 z / yaw 一致.
TEST(EmptyTargetTest, HighRatePoseStaysFiniteUnderElevatorLock) {
    const std::string cfg = writeFiles("empty_tgt_lock", makeScene(), "  local_map:\n    radius: 20.0\n",
                                       "radius_submap", "gicp", 0.9);
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_empty_tgt_lock.pcd");
    lp.setMountExtrinsic(M3D::Identity(), M3D::Identity(), V3D::Zero(), V3D::Zero());
    lp.setInitPose(makePose(3.0, 3.0, 0.0, 0.0));
    const PoseStamped at3 = makePose(3.0, 3.0, 0.0, 0.0);
    for (int i = 0; i < 6; ++i) feedElevatorFrame(lp, i * 0.1, at3, /*good_3d=*/true, /*with_2d=*/false);
    ASSERT_EQ(lp.getStatus(), ILocalization::LOCALIZED);
    lp.setElevatorActive(true);
    feedElevatorFrame(lp, 0.6, at3, /*good_3d=*/true, /*with_2d=*/false);
    PoseStamped e, pred;
    ASSERT_TRUE(lp.getPose(e));
    ASSERT_TRUE(lp.predictAt(0.65, pred));
    EXPECT_TRUE(pred.trans.allFinite());
    EXPECT_DOUBLE_EQ(pred.trans.z(), e.trans.z());
    const auto yaw_of = [](const PoseStamped& p) { return std::atan2(p.rot(1, 0), p.rot(0, 0)); };
    EXPECT_DOUBLE_EQ(yaw_of(pred), yaw_of(e));
}

// 传感器时间倒退 (use_sim_time 时钟重置 / 回放循环): 换图时间基准要跟着重置, 否则之后所有绝对
// 观测的时间戳都小于基准, 全被当成"换图前的旧观测"丢弃, 2D 辅助定位从此失效.
TEST(AbsoluteApply, ObservationAcceptedAfterTimeJumpBackwards) {
    const std::string cfg = writeFiles("abs_timejump", makeScene(), "");
    ASSERT_FALSE(cfg.empty());
    LocalizationPipeline lp;
    ASSERT_TRUE(lp.init(cfg));
    lp.setMap("/tmp/rosiwit_test_absolute_anchor_abs_timejump.pcd");
    lp.setInitPose(makePose(3.0, 3.0, 0.0, 0.0));
    for (int i = 0; i < 5; ++i) {
        feedAbsFrame(lp, 100.0 + i * 0.1, makePose(3.0, 3.0, 0.0, 0.0), trustedAbsCov(), true);
    }
    ASSERT_EQ(lp.getStatus(), ILocalization::LOCALIZED);
    ASSERT_EQ(lp.elevatorDiag().abs_stale_dropped, 0u);
    for (int i = 0; i < 6; ++i) {
        feedAbsFrame(lp, 5.0 + i * 0.1, makePose(3.2, 3.0, 0.0, 0.0), trustedAbsCov(), true);
    }
    EXPECT_EQ(lp.elevatorDiag().abs_stale_dropped, 0u) << "时间倒退后观测不能被当成换图前的旧观测";
    PoseStamped e;
    ASSERT_TRUE(lp.getPose(e));
    EXPECT_GT(e.trans.x(), 3.05) << "观测应被消费";
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
