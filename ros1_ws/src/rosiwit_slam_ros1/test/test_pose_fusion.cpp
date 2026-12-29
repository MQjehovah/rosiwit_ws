// pose_fusion 单元测试：相对位姿观测(LIO)与 direct 直通语义
//
// 覆盖两件事（后续任务会继续追加用例）：
//   1) 相对观测能把滤波器位姿朝 LIO 报告的增量方向拉，且受单帧限幅约束；
//   2) direct 实现必须忽略相对观测（回退语义）。
#include <gtest/gtest.h>
#include <Eigen/Eigen>
#include <cmath>

#include "algorithms/localization/fusion/direct_pose_fusion.h"
#include "algorithms/localization/fusion/ekf_pose_fusion.h"
#include "algorithms/localization/maintainer/insert_gate.h"

using namespace rosiwit_slam;

namespace {

// 观测协方差下限很小 -> 增益接近上限，便于观察"被拉向观测"的行为。
Eigen::Matrix<double, 6, 6> SmallCov() {
    return Eigen::Matrix<double, 6, 6>::Identity() * 1e-4;
}

PoseStamped MakePose(double t, double x = 0.0, double y = 0.0, double yaw = 0.0) {
    PoseStamped p;
    p.time = t;
    p.trans = Eigen::Vector3d(x, y, 0.0);
    p.rot = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return p;
}

}  // namespace

// LIO 报告前进 0.10 m，滤波内部预测前进 0 m -> 位姿应朝 0.10 m 方向移动，
// 但单帧修正受 max_correction_trans(0.15) 限制，不会一步到位。
TEST(PoseFusion, RelativeMeasurementPullsTowardsLio) {
    EkfPoseFusion f;
    PoseFusionConfig cfg;
    cfg.chi2_gate = 0.0;   // 本用例只验证方向与限幅
    f.configure(cfg);

    const PoseStamped p0 = MakePose(1.0);
    f.reset(p0);

    f.onRelative(p0, SmallCov());                       // 第一帧只做锚定
    f.onRelative(MakePose(1.1, 0.10), SmallCov());      // 第二帧才产生修正

    const PoseStamped out = f.predict(1.1);
    EXPECT_GT(out.trans.x(), 0.01);      // 确实被拉动了
    EXPECT_LE(out.trans.x(), 0.10);      // 但没有一步跨过去
    EXPECT_EQ(f.diag().relative_accepted, 1);
    EXPECT_GT(f.diag().last_rel_residual, 0.0);
}

// direct 模式：相对观测必须被忽略（保持"配准直通"的回退语义）。
// 该用例验证的是 IPoseFusion 默认实现被 direct 继承，因此写完后即刻通过。
TEST(PoseFusion, DirectIgnoresRelative) {
    DirectPoseFusion f;
    const PoseStamped p = MakePose(1.0, 1.0, 2.0);
    f.reset(p);

    PoseStamped lio = p;
    lio.trans.x() = 9.0;
    f.onRelative(lio, SmallCov());

    const PoseStamped out = f.predict(1.0);
    EXPECT_NEAR(out.trans.x(), 1.0, 1e-9);
    EXPECT_NEAR(out.trans.y(), 2.0, 1e-9);
}

// 持续打滑: 两次匹配之间真实只走了 0.02 m，odom 却报 0.20 m ->
// 独立对照 (匹配位移 vs odom 位移) 必须把 odom 权重压下来。
TEST(PoseFusion, OdomSlipDetectedBetweenMatches) {
    EkfPoseFusion f;
    PoseFusionConfig cfg;
    cfg.slip_ratio_lo = 0.6;
    cfg.slip_ratio_hi = 1.6;
    cfg.odom_weight_min = 0.0;
    f.configure(cfg);

    const PoseStamped p = MakePose(0.0);
    f.reset(p);
    MatchResult res;
    res.trans_observability_valid = true;
    res.trans_ratio = 1.0;
    f.onOdom(MakePose(0.1, 0.0));                               // 与匹配 1 同时刻
    f.onMatch(MakePose(0.1), SmallCov(), res);                  // 匹配 1: 原点
    f.onOdom(MakePose(0.2, 0.20));                              // odom 报前进 0.20 m
    f.onMatch(MakePose(0.2, 0.02), SmallCov(), res);            // 匹配 2: 只前进 0.02 m

    f.onOdom(MakePose(0.3, 0.20));                              // 消费上面的权重
    EXPECT_LT(f.diag().odom_weight, 0.2);
}

// 正常行驶: 匹配与 odom 的位移一致时, 权重必须保持接近 1 (不能把好数据压掉)。
TEST(PoseFusion, OdomWeightStaysHighWhenMatchesAgree) {
    EkfPoseFusion f;
    PoseFusionConfig cfg;   // 默认门限
    f.configure(cfg);

    const PoseStamped p = MakePose(0.0);
    f.reset(p);
    MatchResult res;
    res.trans_observability_valid = true;
    res.trans_ratio = 1.0;
    f.onOdom(MakePose(0.1, 0.0));
    f.onMatch(MakePose(0.1), SmallCov(), res);
    f.onOdom(MakePose(0.2, 0.10));
    f.onMatch(MakePose(0.2, 0.10), SmallCov(), res);

    f.onOdom(MakePose(0.3, 0.10));
    EXPECT_GT(f.diag().odom_weight, 0.9);
}

// P0-1 回归：观测时间晚于最新 IMU 时，零新息不能因为状态时钟/外推重复积分而多转一段。
TEST(PoseFusion, FutureObservationDoesNotDoubleCountExtrapolation) {
    EkfPoseFusion f;
    PoseFusionConfig cfg;
    cfg.up_body = V3D::UnitZ();
    cfg.up_body_valid = true;
    cfg.chi2_gate = 0.0;
    f.configure(cfg);
    f.reset(MakePose(0.0));
    double t = 0.0;
    for (int i = 0; i < 800; ++i) {     // 4.0s @200Hz, 0.6 rad/s
        t += 0.005;
        IMUSample s;
        s.time = t;
        s.gyro = V3D(0.0, 0.0, 0.6);
        s.acc = V3D(0.0, 0.0, 9.81);
        f.onImu(s);
    }
    const double t_obs = t + 0.030;
    const PoseStamped prediction = f.predict(t_obs);
    const double yaw_before = std::atan2(prediction.rot(1, 0), prediction.rot(0, 0));
    f.onMatch(prediction, SmallCov(), MatchResult{});
    const double yaw_after = std::atan2(f.predict(t_obs).rot(1, 0), f.predict(t_obs).rot(0, 0));
    // 零新息仅允许极小数值误差；旧实现会额外加入 30ms 转角 ~0.018 rad。
    EXPECT_NEAR(yaw_after, yaw_before, 1e-4);
}

// 模式切出 LOCALIZATION / 重定位时，相对观测的锚点必须清空，
// 否则重新进入后第一次相对观测会把"跨模式位移"当成真实增量。
TEST(PoseFusion, RelativeStateClearedOnReset) {
    EkfPoseFusion f;
    PoseFusionConfig cfg;
    f.configure(cfg);

    const PoseStamped p = MakePose(1.0);
    f.reset(p);
    f.onRelative(p, SmallCov());   // 锚定
    f.reset(p);                    // 模拟模式切换/重定位

    f.onRelative(MakePose(1.1, 5.0), SmallCov());   // 复位后的首帧只记录锚点
    EXPECT_EQ(f.diag().relative_accepted, 0);
}

// LIO 复位或长时间中断后位姿会跳变: 必须重新锚定, 不能当成真实位移。
TEST(PoseFusion, RelativeJumpReanchors) {
    EkfPoseFusion f;
    PoseFusionConfig cfg;
    f.configure(cfg);

    const PoseStamped p = MakePose(1.0);
    f.reset(p);
    f.onRelative(p, SmallCov());                    // 锚定

    f.onRelative(MakePose(1.1, 5.0), SmallCov());   // 5 m 跳变 -> 重新锚定
    EXPECT_NEAR(f.predict(1.1).trans.x(), 0.0, 1e-9);
    EXPECT_EQ(f.diag().relative_accepted, 0);
    EXPECT_EQ(f.diag().relative_reanchored, 1);

    // 重新锚定之后的正常增量应继续生效
    f.onRelative(MakePose(1.2, 5.05), SmallCov());
    EXPECT_EQ(f.diag().relative_accepted, 1);
}

// 地图插入门控: 非 TRACKING / 本帧匹配未被接受 / LIO-S2M 分歧过大时都不得写入叠加层。
TEST(MapGate, RejectsWhenNotTrackingOrDiverged) {
    MaintainerConfig cfg;
    cfg.max_insert_divergence = 0.2;

    EXPECT_FALSE(allowMapInsert(false, true, 0.01, cfg));   // 非 TRACKING
    EXPECT_FALSE(allowMapInsert(true, false, 0.01, cfg));   // 匹配未被接受
    EXPECT_FALSE(allowMapInsert(true, true, 0.50, cfg));    // LIO/S2M 分歧过大
    EXPECT_TRUE (allowMapInsert(true, true, 0.05, cfg));    // 全部满足

    // 0 = 关闭分歧门控 (默认行为兼容)
    cfg.max_insert_divergence = 0.0;
    EXPECT_TRUE(allowMapInsert(true, true, 100.0, cfg));

    // NaN 不能放行 (NaN > 阈值恒为 false, 不显式检查会漏)
    cfg.max_insert_divergence = 0.2;
    EXPECT_FALSE(allowMapInsert(true, true, std::nan(""), cfg));
}

// 相对观测新息门控: 平滑但错误的 LIO 增量不能每帧都拉满限幅。
TEST(PoseFusion, RelativeInnovationGateRejectsOutlier) {
    EkfPoseFusion f;
    PoseFusionConfig cfg;
    cfg.rel_chi2_gate = 16.0;
    f.configure(cfg);

    const PoseStamped p = MakePose(1.0);
    f.reset(p);
    f.onRelative(p, SmallCov());                        // 锚定
    f.onRelative(MakePose(1.1, 1.5), SmallCov());       // 状态没动, LIO 说走了 1.5 m

    EXPECT_EQ(f.diag().relative_rejected, 1);
    EXPECT_EQ(f.diag().relative_accepted, 0);
    EXPECT_NEAR(f.predict(1.1).trans.x(), 0.0, 1e-9);
}

int main(int argc, char ** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}

// ---------------------------------------------------------------------------
// 2026-11-26 根因回归 (发布航向与匹配解恒差 11°): 融合层的零偏口径。
//
// yaw 角速度必须按 slam_types.h 的约定 = (gyro - bias)·up_body。旧实现先投影再减
// 传感器系 z 分量 (gyro·up - b_z): IMU 俯装 ~39° 时二者不等, 静止机器人以差值自转
// (实机 b_z 误差 0.103 rad/s -> 5.9°/s), 被 yaw_gain(0.05) 平衡成
// 19 × 0.1s × 0.103 的恒定航向偏差。杆臂轨道项的 ω_s 同理必须去零偏 (与运动先验同口径)。
TEST(PoseFusion, GyroBiasUsesSameProjectionAsAngularVelocity) {
    EkfPoseFusion f;
    PoseFusionConfig cfg;
    cfg.gravity = 9.81;
    const double tilt = 39.37 * M_PI / 180.0;                       // 实车: IMU 俯装
    const Eigen::Matrix3d r_base_lidar =
        Eigen::AngleAxisd(tilt, Eigen::Vector3d::UnitX()).toRotationMatrix();
    cfg.r_base_lidar = r_base_lidar;
    cfg.up_body = r_base_lidar.transpose() * Eigen::Vector3d::UnitZ();   // (0, 0.634, 0.773)
    cfg.up_body_valid = true;
    cfg.lever_arm = Eigen::Vector3d(0.0, 0.304, 1.024);             // 实车杆臂 (传感器系)
    cfg.lever_valid = true;
    f.configure(cfg);

    // 与实机同量级的零偏 (y/z 分量大): 静止时陀螺读数就等于它
    const Eigen::Vector3d bias(0.004, -0.12, 0.10);
    f.setGyroBias(bias);

    f.reset(MakePose(0.0));

    double t = 0.0;
    for (int i = 0; i < 2000; ++i) {              // 10 s @200Hz
        t += 0.005;
        IMUSample s;
        s.time = t;
        s.gyro = bias;                            // 静止: 陀螺 = 零偏
        s.acc = cfg.up_body * 9.81;
        f.onImu(s);
    }
    const PoseStamped out = f.predict(t);
    // 旧实现: yaw_rate = bias·up - b_z = -0.0988 rad/s -> 10s 转 -56.6°
    EXPECT_NEAR(std::atan2(out.rot(1, 0), out.rot(0, 0)), 0.0, 1e-6);
    // 旧实现杆臂项用原始陀螺: |bias × ρ| ≈ 0.15 m/s -> 10s 漂 ~1.5m
    EXPECT_LT(out.trans.norm(), 1e-6);
}

// 对照: 去零偏不能吃掉真实转动。绕重力轴 0.3 rad/s 转 2s -> 航向 0.6 rad (模 2π)。
TEST(PoseFusion, GyroBiasDoesNotEatRealRotation) {
    EkfPoseFusion f;
    PoseFusionConfig cfg;
    cfg.gravity = 9.81;
    const double tilt = 39.37 * M_PI / 180.0;
    const Eigen::Matrix3d r_base_lidar =
        Eigen::AngleAxisd(tilt, Eigen::Vector3d::UnitX()).toRotationMatrix();
    cfg.up_body = r_base_lidar.transpose() * Eigen::Vector3d::UnitZ();
    cfg.up_body_valid = true;
    f.configure(cfg);

    const Eigen::Vector3d bias(0.004, -0.12, 0.10);
    f.setGyroBias(bias);
    f.reset(MakePose(0.0));

    const double rate = 0.3;                      // rad/s, 绕重力轴
    double t = 0.0;
    {   // 融合层按设计丢弃 reset 后的第一个样本 (dt 未知): 先喂一拍把它消耗掉
        t += 0.005;
        IMUSample s;
        s.time = t;
        s.gyro = bias + cfg.up_body * rate;
        s.acc = cfg.up_body * 9.81;
        f.onImu(s);
    }
    for (int i = 0; i < 400; ++i) {               // 2 s @200Hz
        t += 0.005;
        IMUSample s;
        s.time = t;
        s.gyro = bias + cfg.up_body * rate;       // 零偏 + 真实角速度
        s.acc = cfg.up_body * 9.81;
        f.onImu(s);
    }
    const PoseStamped out = f.predict(t);
    double yaw = std::atan2(out.rot(1, 0), out.rot(0, 0));
    while (yaw > M_PI) yaw -= 2.0 * M_PI;
    while (yaw < -M_PI) yaw += 2.0 * M_PI;
    EXPECT_NEAR(yaw, 0.6, 1e-6);
}

// 2026-12-02 长走廊根因回归 (yaw 持续自转 0.7°/s, 丢后 6°/s 旋转):
// 静态零偏之后仍有 ~0.012 rad/s 的残余零偏, 旧实现 yaw 用固定 5% 互补增益,
// 匹配每帧正确地给 +0.12° 修正却只采纳 0.006° —— 陀螺漂多少位姿就转多少。
// 现在: (1) yaw 按协方差增益 (匹配 yaw 可观 -> 增益自动大); (2) 残余零偏作为状态
// 在线估计。给"带残余零偏的陀螺 + 每帧报告真实 yaw 的匹配", 10s 后:
//   融合 yaw 贴近真值, 零偏估计收敛到残余零偏 —— 不需要任何阈值。
TEST(PoseFusion, OnlineYawBiasAbsorbsResidualGyroBias) {
    EkfPoseFusion f;
    PoseFusionConfig cfg;
    cfg.chi2_gate = 0.0;   // 本用例只验证收敛
    f.configure(cfg);
    f.setGyroBias(Eigen::Vector3d::Zero());   // 静态零偏已清, 只剩残余
    f.reset(MakePose(0.0));

    const double resid = 0.012;               // rad/s 残余零偏 (实机 0.7°/s)
    double t = 0.0;
    double max_yaw_err = 0.0;
    double b_at_10s = 0.0;
    double b_at_40s = 0.0;
    for (int k = 0; k < 24000; ++k) {         // 120 s @200Hz
        t += 0.005;
        IMUSample s;
        s.time = t;
        s.gyro = Eigen::Vector3d(0.0, 0.0, resid);
        s.acc = Eigen::Vector3d(0.0, 0.0, 9.81);
        f.onImu(s);
        if (k % 40 == 39) {                  // 5Hz 匹配: 真实 yaw = 0
            f.onMatch(MakePose(t), SmallCov(), MatchResult{});
            const PoseStamped out = f.predict(t);
            max_yaw_err = std::max(max_yaw_err,
                                   std::fabs(std::atan2(out.rot(1, 0), out.rot(0, 0))));
            if (k == 1999) b_at_10s = f.diag().yaw_bias;
            if (k == 7999) b_at_40s = f.diag().yaw_bias;
        }
    }
    const PoseStamped out = f.predict(t);
    // 旧实现: 10s 后 yaw 漂 -0.12 rad (-6.9°); 现在匹配一到位姿就贴住真值
    EXPECT_NEAR(std::atan2(out.rot(1, 0), out.rot(0, 0)), 0.0, 0.3 * M_PI / 180.0);
    EXPECT_LT(max_yaw_err, 2.0 * M_PI / 180.0);
    // 零偏按"未解释的漂移"学习 (强 yaw 观测下新息很小, 时间常数 ~30s):
    // 10s >15%, 40s >50%, 120s 收敛到 ±20% 以内; 且从未触到物理上限
    EXPECT_GT(b_at_10s, 0.15 * resid);
    EXPECT_GT(b_at_40s, 0.5 * resid);
    EXPECT_NEAR(f.diag().yaw_bias, resid, 0.2 * resid);
    EXPECT_EQ(f.diag().bias_clamped, 0);
    // 匹配 yaw 可观 (SmallCov) 时增益应自动大, 而不是固定 0.05
    EXPECT_GT(f.diag().last_gain_yaw, 0.5);
}

// 对照: 匹配 yaw 不可观 (大协方差) 时, 增益自动变小, 陀螺主导 —— 不需要门控。
TEST(PoseFusion, YawGainFollowsObservability) {
    EkfPoseFusion f;
    PoseFusionConfig cfg;
    cfg.chi2_gate = 0.0;
    f.configure(cfg);
    f.setGyroBias(Eigen::Vector3d::Zero());
    f.reset(MakePose(0.0));
    double t = 0.0;
    auto feed = [&](int n) {
        for (int k = 0; k < n; ++k) {
            t += 0.005;
            IMUSample s; s.time = t; s.acc = Eigen::Vector3d(0.0, 0.0, 9.81);
            f.onImu(s);
        }
    };
    feed(40);
    // reset 后的第一帧是锚定帧 (全量采纳, 不算增益): 先用它把锚定消耗掉
    f.onMatch(MakePose(t), SmallCov(), MatchResult{});
    // 匹配说 yaw 偏了 1°, 但 yaw 观测协方差很大 (1e-1 rad^2) -> 增益自动小
    feed(40);
    Eigen::Matrix<double, 6, 6> cov = SmallCov();
    cov(2, 2) = 0.1;
    f.onMatch(MakePose(t, 0.0, 0.0, 1.0 * M_PI / 180.0), cov, MatchResult{});
    const double k_weak = f.diag().last_gain_yaw;
    EXPECT_LT(k_weak, 0.2);
    // 同样的新息, yaw 协方差很小 -> 增益大
    feed(40);
    f.onMatch(MakePose(t, 0.0, 0.0, 1.0 * M_PI / 180.0), SmallCov(), MatchResult{});
    EXPECT_GT(f.diag().last_gain_yaw, 0.5);
}

// ---------------------------------------------------------------------------
// 2026-12-17 根因回归 (14004361 停桩 7.5h 后陀螺零偏垂直重力轴分量涨到 0.124 rad/s,
// 起步后预测位姿以 0.09 m/s 漂出 8m): 绝对观测的航向修正绕错了轴。
//
// onAbsolute 的新息 e_rot = rotLog(pose.rot * S_a.rot^T) 是**世界系**旋转向量, 却对
// **传感器系**的重力轴 up_body 点乘, 修正也绕这个向量做左乘: 雷达俯装 42° 时它是一个
// 与世界 z 夹角 42° 的"世界轴"。结果每次绝对航向修正只有 55% (0.742²) 落在航向上,
// 另外 67% 变成绕水平轴的倾斜进了融合状态 —— 也就是运动先验的锚点; 锚点带倾斜,
// 先验的 up_sensor = Rᵀẑ 就偏离重力轴, 零偏学习被带到水平方向 (见 test_ekf_prior)。
// 2D 绝对观测只观测绕重力轴 (世界 z) 的航向: 修正必须绕世界 z, roll/pitch 一点不动。
TEST(PoseFusion, AbsoluteYawObservationRotatesAboutWorldVerticalOnly) {
    const double d2r = M_PI / 180.0;
    auto rotZ = [](double a) {
        return Eigen::AngleAxisd(a, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    };
    // 实车安装 R_bl = Rz(89.927°)·Ry(1.444°)·Rx(42.112°)
    const M3D R_bl = rotZ(89.927 * d2r) *
                     Eigen::AngleAxisd(1.444 * d2r, Eigen::Vector3d::UnitY()).toRotationMatrix() *
                     Eigen::AngleAxisd(42.112 * d2r, Eigen::Vector3d::UnitX()).toRotationMatrix();
    const V3D up_body = (R_bl.transpose() * V3D::UnitZ()).normalized();   // (-0.025, 0.670, 0.742)

    EkfPoseFusion f;
    PoseFusionConfig cfg;
    cfg.gain_rot = 0.8;          // 强观测下航向增益取这个上限 (重置后 P_rot=0.05 ≫ 观测方差)
    cfg.up_body = up_body;
    cfg.up_body_valid = true;
    f.configure(cfg);

    const double base_yaw = 1.2 * d2r;                 // 车体朝向 (实车停桩)
    PoseStamped p0;
    p0.time = 0.0;
    p0.rot = rotZ(base_yaw) * R_bl;
    f.reset(p0);

    double t = 0.0;
    for (int i = 0; i < 40; ++i) {                    // 0.2 s @200Hz 静止 IMU
        t += 0.005;
        IMUSample s;
        s.time = t;
        s.acc = up_body * 9.81;
        f.onImu(s);
    }

    // 绝对观测: 航向比状态多 3°, 位置相同, 强观测协方差
    PoseStamped ab = p0;
    ab.time = t;
    ab.rot = rotZ(base_yaw + 3.0 * d2r) * R_bl;
    f.onAbsolute(ab, SmallCov());

    const PoseStamped out = f.predict(t);
    // 航向 (传感器位姿 = 车体朝向 + 安装偏航 89.927°): 强观测下增益取上限 0.8 -> 采纳 0.8 × 3°
    // (旧实现先对传感器系 up 点乘, 只剩 0.742 × 0.8 × 3°)
    const double yaw = std::atan2(out.rot(1, 0), out.rot(0, 0));
    EXPECT_NEAR(yaw, (1.2 + 89.927 + 0.8 * 3.0) * d2r, 1e-6);
    // roll/pitch: 2D 观测不观测倾斜, 必须保持标称安装角 (旧实现被带偏约 1.6°)
    const double roll = std::atan2(out.rot(2, 1), out.rot(2, 2));
    const double pitch = std::asin(-out.rot(2, 0));
    EXPECT_NEAR(roll, 42.112 * d2r, 1e-9);
    EXPECT_NEAR(pitch, 1.444 * d2r, 1e-9);
}

// ---------------------------------------------------------------------------
// 2026-12-17 14004361 走廊回撤回归: 3D 匹配单帧沿走廊跳 6.8m 时, 融合层的
// "匹配位移 -> 速度观测" 不能把 6.8m/0.1s≈68m/s 的假速度灌进 ESKF; 否则
// predict 会用这个速度把位姿外推数米 (实车 18:07:36 位姿回跳 5.5m 后丢失).
TEST(PoseFusion, CorridorMatchJumpDoesNotSpikeVelocity) {
    EkfPoseFusion f;
    PoseFusionConfig cfg;
    cfg.chi2_gate = 0.0;          // 本用例只看速度观测是否被离谱跳变污染
    cfg.trans_update_mode = 1;
    cfg.match_vel_r = 0.3;
    cfg.match_vel_min_ratio = 0.30;
    cfg.max_odom_speed = 3.0;
    cfg.up_body = V3D::UnitZ();
    cfg.up_body_valid = true;
    f.configure(cfg);

    f.reset(MakePose(1.0, 0.0, 0.0));
    f.setAlongAxisHold(true);     // 走廊态: 沿弱轴 (x) 不应跟匹配平移
    IMUSample imu;
    imu.time = 1.0;               // 非零起点: predict 的 dt=t-m_last_imu_time 才会外推
    imu.acc = V3D(0.0, 0.0, 9.81);
    f.onImu(imu);

    Eigen::Matrix<double, 6, 6> cov = SmallCov();
    cov.block<3, 3>(3, 3) = Eigen::Vector3d(1.0, 1e-4, 1e-4).asDiagonal();
    MatchResult res;
    res.trans_ratio = 0.5;        // 即便原始匹配自认可观, 走廊态也不该喂匹配速度
    res.trans_weak_dir = V3D::UnitX();

    f.onMatch(MakePose(1.1, 0.0, 0.07), cov, res);
    f.onMatch(MakePose(1.2, 0.0, 0.14), cov, res);
    // 单帧沿弱轴错 6.8m (对应实车 18:07:36 的错解位移)
    f.onMatch(MakePose(1.3, -6.8, 0.21), cov, res);

    const PoseStamped out = f.predict(1.3);
    // 旧实现: 速度被污染到约 -60m/s, predict 把 x 外推到十几米外
    EXPECT_LT(std::abs(out.trans.x()), 0.5);
}

// 断流/重置后不得复用旧角速度外推，且外推在 0.2s 上限后保持连续（不在 0.5s 处突然回退）。
TEST(PoseFusion, ImuGapAndResetDoNotReuseStaleAngularVelocity) {
    EkfPoseFusion f;
    PoseFusionConfig cfg;
    cfg.up_body = V3D::UnitZ();
    cfg.up_body_valid = true;
    f.configure(cfg);
    f.reset(MakePose(0.0));
    double t = 0.0;
    for (int i = 0; i < 200; ++i) {     // 1s @200Hz, 绕 z 0.6 rad/s
        t += 0.005;
        IMUSample s;
        s.time = t;
        s.gyro = V3D(0.0, 0.0, 0.6);
        s.acc = V3D(0.0, 0.0, 9.81);
        f.onImu(s);
    }
    auto yawOf = [](const PoseStamped& p) {
        return std::atan2(p.rot(1, 0), p.rot(0, 0));
    };
    const double y21 = yawOf(f.predict(1.21));
    const double y50 = yawOf(f.predict(1.50));
    const double y52 = yawOf(f.predict(1.52));
    // 超过 0.2s 上限后冻结在最后有效外推值，不因跨越 0.5s 突然回退
    EXPECT_NEAR(y50, y21, 1e-9);
    EXPECT_NEAR(y52, y21, 1e-9);
    // 断流后首包到达：状态补齐到同一外推点，输出连续
    IMUSample still;
    still.time = 1.60;
    still.gyro = V3D::Zero();
    still.acc = V3D(0.0, 0.0, 9.81);
    f.onImu(still);
    EXPECT_NEAR(yawOf(f.predict(1.60)), y52, 1e-6);

    // 重置到零航向后首条静态 IMU：不得沿用重置前 0.6 rad/s 的旧角速度
    f.reset(MakePose(2.0));
    IMUSample s0;
    s0.time = 2.005;
    s0.gyro = V3D::Zero();
    s0.acc = V3D(0.0, 0.0, 9.81);
    f.onImu(s0);
    EXPECT_NEAR(yawOf(f.predict(2.055)), 0.0, 1e-9);
}

// 相对观测修正后必须同步历史缓冲与协方差，predict 在观测时刻与后续时刻连续。
TEST(PoseFusion, RelativeMeasurementUpdatesHistoryAndCovariance) {
    EkfPoseFusion f;
    PoseFusionConfig cfg;
    cfg.chi2_gate = 0.0;
    cfg.up_body = V3D::UnitZ();
    cfg.up_body_valid = true;
    f.configure(cfg);
    f.reset(MakePose(1.0));
    double t = 1.0;
    for (int i = 0; i < 20; ++i) {       // 供历史条目到 1.10
        t += 0.005;
        IMUSample s;
        s.time = t;
        s.acc = V3D(0.0, 0.0, 9.81);
        f.onImu(s);
    }
    Eigen::Matrix<double, 6, 6> cov_before;
    ASSERT_TRUE(f.getCov(cov_before));
    f.onRelative(MakePose(1.0), SmallCov());
    f.onRelative(MakePose(1.1, 0.10), SmallCov());
    // 历史尾部已同步：观测时刻 (1.1) 的预测位姿已包含相对修正，且不跳到旧值
    const PoseStamped at_obs = f.predict(1.1);
    EXPECT_GT(at_obs.trans.x(), 0.01);
    Eigen::Matrix<double, 6, 6> cov_after;
    ASSERT_TRUE(f.getCov(cov_after));
    const double trace_before = cov_before.block<3, 3>(3, 3).trace();
    const double trace_after = cov_after.block<3, 3>(3, 3).trace();
    EXPECT_LT(trace_after, trace_before);
}

// 早于历史窗口的迟到/乱序观测必须拒绝，不能退回当前状态当新观测应用。
TEST(PoseFusion, StaleMatchOlderThanHistoryIsRejected) {
    EkfPoseFusion f;
    PoseFusionConfig cfg;
    cfg.chi2_gate = 0.0;
    cfg.up_body = V3D::UnitZ();
    cfg.up_body_valid = true;
    f.configure(cfg);
    f.reset(MakePose(1.0));
    double t = 1.0;
    for (int i = 0; i < 40; ++i) {
        t += 0.005;
        IMUSample s;
        s.time = t;
        s.acc = V3D(0.0, 0.0, 9.81);
        f.onImu(s);
    }
    const int acc_before = f.diag().accepted;
    // 0.5s 早于缓冲起点的旧观测
    f.onMatch(MakePose(0.5, 5.0), SmallCov(), MatchResult{});
    EXPECT_EQ(f.diag().rejected_stale, 1);
    EXPECT_EQ(f.diag().accepted, acc_before);
    EXPECT_NEAR(f.predict(t).trans.x(), 0.0, 1e-9);
}

// 普通区域 (非走廊) 同样不能让单帧离谱错解 (6.8m/0.1s) 变成匹配速度观测。
TEST(PoseFusion, OutlierMatchJumpDoesNotSpikeVelocity) {
    EkfPoseFusion f;
    PoseFusionConfig cfg;
    cfg.chi2_gate = 0.0;
    cfg.trans_update_mode = 1;
    cfg.match_vel_r = 0.3;
    cfg.match_vel_min_ratio = 0.30;
    cfg.max_odom_speed = 3.0;
    cfg.up_body = V3D::UnitZ();
    cfg.up_body_valid = true;
    f.configure(cfg);
    f.reset(MakePose(1.0, 0.0, 0.0));
    IMUSample imu;
    imu.time = 1.0;
    imu.acc = V3D(0.0, 0.0, 9.81);
    f.onImu(imu);

    MatchResult res;
    res.trans_ratio = 0.5;
    res.trans_weak_dir = V3D::UnitX();
    f.onMatch(MakePose(1.1, 0.0, 0.07), SmallCov(), res);
    f.onMatch(MakePose(1.2, 0.0, 0.14), SmallCov(), res);
    f.onMatch(MakePose(1.3, -6.8, 0.21), SmallCov(), res);

    const PoseStamped out = f.predict(1.3);
    EXPECT_LT(std::abs(out.trans.x()), 0.5);
}
