// test/test_ndt2d_localizer.cpp
//
// 2D NDT 电梯定位 (algorithms/localization/ndt2d, 2026-12-21 试验): localization.elevator.mode = ndt
// 用"压扁的 3D 点云"当 2D 扫描, 对 0.05m 占据栅格做 2D NDT 配准 (确定性 Gauss-Newton, 从先验出发).
// 这里验证: 从有偏差的种子收敛; 按里程计跟踪运动; 对不上的扫描被拒绝; 单帧修正量钳位
// (正常态 10cm/0.2rad, 重定位态放宽); 协方差反映可观性 (走廊沿廊方向不可观 -> 大);
// 静止不漂; 同输入可复现; 重定位态在连续稳定后退出; explained 与 AMCL 同口径.
#include <gtest/gtest.h>
#include <cmath>
#include <iostream>
#include <vector>

#include "algorithms/localization/ndt2d/ndt2d_localizer.h"

using namespace rosiwit_slam;

namespace {

constexpr double kPi = 3.14159265358979323846;

// 房间 [0,W]x[0,H]: 四面墙 + 一根柱子 (偏心, 破对称; pillar=false 不放). 0.05m 栅格, 障碍=100, 内部=0.
PlanarGrid makeRoom(double W = 6.0, double H = 4.0, double res = 0.05, bool pillar = true) {
    PlanarGrid g;
    g.resolution = res;
    g.origin_x = -0.5;
    g.origin_y = -0.5;
    g.width = static_cast<int>((W + 1.0) / res);
    g.height = static_cast<int>((H + 1.0) / res);
    g.data.assign(static_cast<size_t>(g.width) * g.height, 0);
    const auto occ = [&](double x, double y) {
        const int ix = static_cast<int>((x - g.origin_x) / res);
        const int iy = static_cast<int>((y - g.origin_y) / res);
        if (ix >= 0 && iy >= 0 && ix < g.width && iy < g.height)
            g.data[static_cast<size_t>(iy) * g.width + ix] = 100;
    };
    for (double t = -0.1; t <= W + 0.1; t += res / 2) { occ(t, 0.0); occ(t, H); }
    for (double t = -0.1; t <= H + 0.1; t += res / 2) { occ(0.0, t); occ(W, t); }
    if (!pillar) return g;
    const double pcx = 0.72 * W, pcy = 0.62 * H;
    for (double x = pcx - 0.2; x <= pcx + 0.2; x += res / 2)
        for (double y = pcy - 0.2; y <= pcy + 0.2; y += res / 2) occ(x, y);
    return g;
}

// 从位姿 (x, y, yaw_deg) 处的 2D 雷达 (车体系前移 0.47m, 250 度视场) 对栅格做射线投射, 返回车体系下的点.
std::vector<PlanarPoint> castScan(const PlanarGrid& g, double x, double y, double yaw_deg) {
    const double yaw = yaw_deg * kPi / 180.0;
    const double lx = x + 0.47 * std::cos(yaw), ly = y + 0.47 * std::sin(yaw);
    std::vector<PlanarPoint> pts;
    for (double a = -125.0; a <= 125.0; a += 0.5) {
        const double th = yaw + a * kPi / 180.0;
        const double dx = std::cos(th), dy = std::sin(th);
        for (double r = 0.15; r < 10.0; r += 0.01) {
            const double wx = lx + r * dx, wy = ly + r * dy;
            const int ix = static_cast<int>((wx - g.origin_x) / g.resolution);
            const int iy = static_cast<int>((wy - g.origin_y) / g.resolution);
            if (ix < 0 || iy < 0 || ix >= g.width || iy >= g.height) break;
            if (g.data[static_cast<size_t>(iy) * g.width + ix] >= 100) {
                PlanarPoint p;
                p.x = r * std::cos(a * kPi / 180.0) + 0.47;
                p.y = r * std::sin(a * kPi / 180.0);
                pts.push_back(p);
                break;
            }
        }
    }
    return pts;
}

// 地图里没有的圆弧 (与 AMCL 测试相同的构造): 模拟"扫描和地图对不上".
std::vector<PlanarPoint> makeArcScan(double r) {
    std::vector<PlanarPoint> pts;
    for (double a = -125.0; a <= 125.0; a += 0.5) {
        PlanarPoint p;
        p.x = r * std::cos(a * kPi / 180.0) + 0.47;
        p.y = r * std::sin(a * kPi / 180.0);
        pts.push_back(p);
    }
    return pts;
}

Ndt2dLocalizer makeLocalizer(const PlanarGrid& g, double x, double y, double yaw_deg,
                             double sigma_xy, double sigma_yaw_deg) {
    Ndt2dLocalizer loc;
    loc.configure(Ndt2dConfig());
    loc.setMap(g);
    const double sy = sigma_yaw_deg * kPi / 180.0;
    loc.initPose(x, y, yaw_deg * kPi / 180.0, sigma_xy * sigma_xy, 0.0, sigma_xy * sigma_xy, sy * sy);
    loc.setOdometry(0.0, 0.0, 0.0);
    return loc;
}

bool updateSensor(Ndt2dLocalizer& loc, const std::vector<PlanarPoint>& scan) {
    return loc.update(scan, 0.47, 0.0);   // 雷达在车体前 0.47m (与实车 TF base_link<-laser 一致)
}

double yawErrDeg(double a_rad, double b_deg) {
    double d = a_rad * 180.0 / kPi - b_deg;
    while (d > 180.0) d -= 360.0;
    while (d < -180.0) d += 360.0;
    return std::fabs(d);
}

const PlanarGrid& room() {
    static const PlanarGrid r = makeRoom();
    return r;
}

}  // namespace

// ---- 基本行为 ----

// 种子偏 0.26m / 6° (真值 1.0, 1.0, 30°): 第一帧就应配准到 2 格 / 2° 内 (NDT 从先验出发).
TEST(Ndt2dLocalizer, ConvergesFromSeededOffset) {
    const PlanarGrid small = makeRoom(3.0, 3.0);
    Ndt2dLocalizer loc = makeLocalizer(small, 1.22, 1.14, 36.0, 0.3, 10.0);
    const std::vector<PlanarPoint> scan = castScan(small, 1.0, 1.0, 30.0);
    ASSERT_TRUE(updateSensor(loc, scan));
    const AmclEstimate e = loc.estimate();
    ASSERT_TRUE(e.valid);
    EXPECT_LT(std::hypot(e.x - 1.0, e.y - 1.0), 0.06);
    EXPECT_LT(yawErrDeg(e.yaw, 30.0), 2.0);
    EXPECT_GT(e.explained, 0.65);
    EXPECT_GE(e.cluster_weight, 0.99);
    // 多喂几帧更稳
    for (int i = 0; i < 4; ++i) ASSERT_TRUE(updateSensor(loc, scan));
    const AmclEstimate e2 = loc.estimate();
    EXPECT_LT(std::hypot(e2.x - 1.0, e2.y - 1.0), 0.04);
    EXPECT_LT(yawErrDeg(e2.yaw, 30.0), 1.5);
}

// 刚播种 (initPose) 在重定位态: 放宽单帧修正上限; 连续 N 帧稳定后退出.
TEST(Ndt2dLocalizer, SeedStartsRelocalizingAndClearsAfterStableFrames) {
    const PlanarGrid small = makeRoom(3.0, 3.0);
    Ndt2dLocalizer loc = makeLocalizer(small, 1.22, 1.14, 36.0, 0.3, 10.0);
    EXPECT_TRUE(loc.relocalizing());
    const std::vector<PlanarPoint> scan = castScan(small, 1.0, 1.0, 30.0);
    for (int i = 0; i < 10 && loc.relocalizing(); ++i) ASSERT_TRUE(updateSensor(loc, scan));
    EXPECT_FALSE(loc.relocalizing()) << "连续稳定帧后应退出重定位态";
}

// 按里程计前进 0.4m (车头方向), 航向不变: 估计跟着走.
TEST(Ndt2dLocalizer, TracksMotion) {
    Ndt2dLocalizer loc = makeLocalizer(room(), 2.0, 2.0, 30.0, 0.1, 5.0);
    const std::vector<PlanarPoint> scan0 = castScan(room(), 2.0, 2.0, 30.0);
    for (int i = 0; i < 3; ++i) ASSERT_TRUE(updateSensor(loc, scan0));
    // 里程计系相对地图转了 -30° (播种时里程计航向 0 = 车头 30°): 前进 0.4m = 里程计 +x.
    loc.setOdometry(0.4, 0.0, 0.0);
    const double bx = 2.0 + 0.4 * std::cos(30.0 * kPi / 180.0);
    const double by = 2.0 + 0.4 * std::sin(30.0 * kPi / 180.0);
    ASSERT_TRUE(updateSensor(loc, castScan(room(), bx, by, 30.0)));
    const AmclEstimate e = loc.estimate();
    ASSERT_TRUE(e.valid);
    EXPECT_LT(std::hypot(e.x - bx, e.y - by), 0.06);
    EXPECT_LT(yawErrDeg(e.yaw, 30.0), 2.0);
}

// 扫描和地图对不上 (地图里没有的圆弧): 被拒绝 (返回 false, valid=false), 位姿不被拉走.
TEST(Ndt2dLocalizer, RejectsUnexplainedScan) {
    Ndt2dLocalizer loc = makeLocalizer(room(), 2.0, 2.0, 30.0, 0.1, 5.0);
    const std::vector<PlanarPoint> scan = castScan(room(), 2.0, 2.0, 30.0);
    for (int i = 0; i < 5; ++i) ASSERT_TRUE(updateSensor(loc, scan));
    const AmclEstimate before = loc.estimate();
    const std::vector<PlanarPoint> arc = makeArcScan(1.2);
    EXPECT_FALSE(updateSensor(loc, arc));
    const AmclEstimate after = loc.estimate();
    EXPECT_FALSE(after.valid);
    EXPECT_LT(std::hypot(after.x - before.x, after.y - before.y), 0.01);
    EXPECT_LT(loc.explainedAt(2.0, 2.0, 30.0 * kPi / 180.0, arc, 0.47, 0.0), 0.1);
}

// 点数太少: 不更新.
TEST(Ndt2dLocalizer, RejectsTooFewPoints) {
    Ndt2dLocalizer loc = makeLocalizer(room(), 2.0, 2.0, 30.0, 0.1, 5.0);
    std::vector<PlanarPoint> few(5, PlanarPoint{1.0, 0.2});
    EXPECT_FALSE(updateSensor(loc, few));
    EXPECT_FALSE(loc.estimate().valid);
}

// 修正量钳位: 退出重定位态后, 单帧相对先验的修正 > 10cm/0.2rad 的配准被拒绝, 位姿保持先验.
TEST(Ndt2dLocalizer, RejectsTooLargeCorrectionOnceRelocalized) {
    Ndt2dLocalizer loc = makeLocalizer(room(), 2.0, 2.0, 30.0, 0.1, 5.0);
    const std::vector<PlanarPoint> scan = castScan(room(), 2.0, 2.0, 30.0);
    for (int i = 0; i < 10; ++i) ASSERT_TRUE(updateSensor(loc, scan));
    ASSERT_FALSE(loc.relocalizing());
    const AmclEstimate before = loc.estimate();
    // 里程计没动 (先验还在上一帧位姿), 但扫描来自 1.2m 外: 正常态不允许一帧拉过去.
    ASSERT_FALSE(updateSensor(loc, castScan(room(), 3.2, 2.0, 30.0)));
    const AmclEstimate after = loc.estimate();
    EXPECT_FALSE(after.valid);
    EXPECT_LT(std::hypot(after.x - before.x, after.y - before.y), 1e-6) << "被拒绝后位姿应保持先验";
    EXPECT_GT(std::hypot(after.x - 3.2, after.y - 2.0), 1.0) << "不应被拉到错扫描的位置";
}

// 重定位态 (刚播种) 放宽到 1m/30°: 40cm 的种子偏差能收敛回来.
TEST(Ndt2dLocalizer, RelocalizingAllowsLargerCorrection) {
    const PlanarGrid small = makeRoom(3.0, 3.0);
    Ndt2dLocalizer loc = makeLocalizer(small, 1.35, 1.25, 30.0, 0.3, 10.0);   // 偏 0.43m
    const std::vector<PlanarPoint> scan = castScan(small, 1.0, 1.0, 30.0);
    ASSERT_TRUE(updateSensor(loc, scan));
    const AmclEstimate e = loc.estimate();
    ASSERT_TRUE(e.valid);
    EXPECT_LT(std::hypot(e.x - 1.0, e.y - 1.0), 0.08);
}

// ---- 协方差 ----

// 40m 长走廊 (两面平行墙, 端墙 20m 外不在扫描里): 横向被墙约束 (sigma_y 小), 沿廊方向不可观 (cov_xx 大).
TEST(Ndt2dLocalizer, CovarianceReflectsObservability) {
    const PlanarGrid hall = makeRoom(40.0, 2.0);
    Ndt2dLocalizer loc = makeLocalizer(hall, 20.0, 1.0, 0.0, 0.5, 10.0);
    const std::vector<PlanarPoint> scan = castScan(hall, 20.0, 1.0, 0.0);
    for (int i = 0; i < 3; ++i) ASSERT_TRUE(updateSensor(loc, scan));
    const AmclEstimate e = loc.estimate();
    ASSERT_TRUE(e.valid);
    EXPECT_LT(std::sqrt(e.cov_yy), 0.06);
    EXPECT_GT(std::sqrt(e.cov_xx), 0.15) << "沿廊方向不可观, 协方差必须大 (不能假装精确)";
    EXPECT_GT(e.cov_xx, 9.0 * e.cov_yy);
    EXPECT_LT(yawErrDeg(e.yaw, 0.0), 2.0);
}

// 3x3 小房间 (各方向都可观): 收敛后协方差小到能过核心的强锚门限 (strong_sigma 0.15m / 0.06rad).
TEST(Ndt2dLocalizer, ConvergedCovarianceIsSmall) {
    const PlanarGrid small = makeRoom(3.0, 3.0);
    Ndt2dLocalizer loc = makeLocalizer(small, 1.0, 1.0, 30.0, 0.1, 5.0);
    const std::vector<PlanarPoint> scan = castScan(small, 1.0, 1.0, 30.0);
    for (int i = 0; i < 3; ++i) ASSERT_TRUE(updateSensor(loc, scan));
    const AmclEstimate e = loc.estimate();
    ASSERT_TRUE(e.valid);
    EXPECT_GT(e.cov_xx, 0.0);
    EXPECT_GT(e.cov_yy, 0.0);
    EXPECT_GT(e.cov_yaw, 0.0);
    EXPECT_LE(std::sqrt(e.cov_xx), 0.15);
    EXPECT_LE(std::sqrt(e.cov_yy), 0.15);
    EXPECT_LE(std::sqrt(e.cov_yaw), 0.06);
}

// ---- 稳定性 ----

// 车不动: 反复喂同一帧不漂.
TEST(Ndt2dLocalizer, StationaryDoesNotDrift) {
    Ndt2dLocalizer loc = makeLocalizer(room(), 2.0, 2.0, 30.0, 0.1, 5.0);
    const std::vector<PlanarPoint> scan = castScan(room(), 2.0, 2.0, 30.0);
    ASSERT_TRUE(updateSensor(loc, scan));
    const AmclEstimate first = loc.estimate();
    for (int i = 0; i < 20; ++i) ASSERT_TRUE(updateSensor(loc, scan));
    const AmclEstimate last = loc.estimate();
    EXPECT_LT(std::hypot(last.x - first.x, last.y - first.y), 0.01);
    EXPECT_LT(yawErrDeg(last.yaw, first.yaw * 180.0 / kPi), 0.2);
}

// 同输入 -> 同输出 (确定性).
TEST(Ndt2dLocalizer, IsDeterministic) {
    const PlanarGrid small = makeRoom(3.0, 3.0);
    const std::vector<PlanarPoint> scan = castScan(small, 1.0, 1.0, 30.0);
    Ndt2dLocalizer a = makeLocalizer(small, 1.22, 1.14, 36.0, 0.3, 10.0);
    Ndt2dLocalizer b = makeLocalizer(small, 1.22, 1.14, 36.0, 0.3, 10.0);
    for (int i = 0; i < 3; ++i) {
        ASSERT_TRUE(updateSensor(a, scan));
        ASSERT_TRUE(updateSensor(b, scan));
    }
    const AmclEstimate ea = a.estimate(), eb = b.estimate();
    EXPECT_DOUBLE_EQ(ea.x, eb.x);
    EXPECT_DOUBLE_EQ(ea.y, eb.y);
    EXPECT_DOUBLE_EQ(ea.yaw, eb.yaw);
    EXPECT_DOUBLE_EQ(ea.cov_xx, eb.cov_xx);
}

// explainedAt: 贴合时高, 对不上时低 (与 AMCL 同口径).
TEST(Ndt2dLocalizer, ExplainedAtIsAbsolute) {
    Ndt2dLocalizer loc = makeLocalizer(room(), 2.0, 2.0, 30.0, 0.1, 5.0);
    const std::vector<PlanarPoint> scan = castScan(room(), 2.0, 2.0, 30.0);
    EXPECT_GT(loc.explainedAt(2.0, 2.0, 30.0 * kPi / 180.0, scan, 0.47, 0.0), 0.65);
    // 航向差 45°: 墙点不再贴着地图的墙 -> 解释度大幅下降
    // (注意: 沿长方形的长墙平移 1m 墙点仍在同一面墙上, 解释度不会降多少 —— 那是几何本身如此)
    EXPECT_LT(loc.explainedAt(2.0, 2.0, 75.0 * kPi / 180.0, scan, 0.47, 0.0), 0.35);
    EXPECT_LT(loc.explainedAt(2.0, 2.0, 30.0 * kPi / 180.0, makeArcScan(1.2), 0.47, 0.0), 0.1);
}

// ---- 重定位态收敛判据 (2026-12-25 E08) ----
// 旧判据比较相邻两帧的**最终位姿**: 要求帧间位移 < 2cm. 以 0.35m/s、10Hz 匀速进梯时理想帧间
// 位移就是 3.5cm —— 完全跟准也永远退不出重定位态 (单帧修正上限一直是 1m 而不是 10cm).
// 新判据: 估计相对**同期里程计预测**的修正量 dxy_corr/dyaw_corr 足够小, 且响应与有效覆盖达标.

// 长房间 (12m x 3m), 车在 y=1.5 沿 x 每 0.1s 走 0.035m (0.35m/s). dir=+1 前进, -1 倒车.
Ndt2dLocalizer driveLocalizer(double dir) {
    const PlanarGrid long_room = makeRoom(12.0, 3.0);
    Ndt2dLocalizer loc;
    loc.configure(Ndt2dConfig());
    loc.setMap(long_room);
    const double x0 = dir > 0 ? 3.0 : 8.0;
    const double sy = 5.0 * kPi / 180.0;
    loc.initPose(x0 + 0.15, 1.5, 0.0, 0.09, 0.0, 0.09, sy * sy);   // 种子偏 15cm
    loc.setOdometry(0.0, 0.0, 0.0);
    return loc;
}

TEST(Ndt2dLocalizer, RelocalizingExitsWhileDrivingForward) {
    const PlanarGrid long_room = makeRoom(12.0, 3.0);
    Ndt2dLocalizer loc = driveLocalizer(+1.0);
    ASSERT_TRUE(loc.relocalizing());
    int frames = 0;
    for (; frames < 10 && loc.relocalizing(); ++frames) {
        const double x = 3.0 + 0.035 * (frames + 1);
        loc.setOdometry(0.035 * (frames + 1), 0.0, 0.0);
        ASSERT_TRUE(loc.update(castScan(long_room, x, 1.5, 0.0), 0.47, 0.0, 0.1 * frames))
                << "frame " << frames;
    }
    EXPECT_FALSE(loc.relocalizing()) << "行驶中也应在几帧内收敛";
    EXPECT_LE(frames, 5) << "收敛用时 frames=" << frames;
    const AmclEstimate e = loc.estimate();
    const double x_true = 3.0 + 0.035 * frames;
    EXPECT_LT(std::hypot(e.x - x_true, e.y - 1.5), 0.06);
}

TEST(Ndt2dLocalizer, RelocalizingExitsWhileReversing) {
    const PlanarGrid long_room = makeRoom(12.0, 3.0);
    Ndt2dLocalizer loc = driveLocalizer(-1.0);
    ASSERT_TRUE(loc.relocalizing());
    int frames = 0;
    for (; frames < 10 && loc.relocalizing(); ++frames) {
        const double x = 8.0 - 0.035 * (frames + 1);
        loc.setOdometry(-0.035 * (frames + 1), 0.0, 0.0);
        ASSERT_TRUE(loc.update(castScan(long_room, x, 1.5, 0.0), 0.47, 0.0, 0.1 * frames))
                << "frame " << frames;
    }
    EXPECT_FALSE(loc.relocalizing());
    EXPECT_LE(frames, 5) << "倒车收敛用时 frames=" << frames;
    const AmclEstimate e = loc.estimate();
    const double x_true = 8.0 - 0.035 * frames;
    EXPECT_LT(std::hypot(e.x - x_true, e.y - 1.5), 0.06);
}

// "两好、一坏、一好": 被拒绝的帧要打断稳定计数, 之后重新连续 3 帧稳定才退出.
TEST(Ndt2dLocalizer, RejectedFrameBreaksRelocStableCount) {
    Ndt2dLocalizer loc = makeLocalizer(room(), 2.0, 2.0, 30.0, 0.1, 5.0);
    const std::vector<PlanarPoint> scan = castScan(room(), 2.0, 2.0, 30.0);
    ASSERT_TRUE(loc.update(scan, 0.47, 0.0, 0.0));
    ASSERT_TRUE(loc.update(scan, 0.47, 0.0, 0.1));
    ASSERT_TRUE(loc.relocalizing()) << "只有 2 帧稳定, 还不该退出";
    EXPECT_FALSE(loc.update(makeArcScan(1.2), 0.47, 0.0, 0.2)) << "对不上的扫描被拒绝";
    EXPECT_TRUE(loc.update(scan, 0.47, 0.0, 0.3));
    EXPECT_TRUE(loc.relocalizing()) << "坏帧之后稳定计数应从头起算";
    EXPECT_TRUE(loc.update(scan, 0.47, 0.0, 0.4));
    EXPECT_TRUE(loc.relocalizing());
    EXPECT_TRUE(loc.update(scan, 0.47, 0.0, 0.5));
    EXPECT_FALSE(loc.relocalizing()) << "重新连续 3 帧稳定后退出";
}

// 两次更新间隔太久 (任务被延迟/降频): 中间的运动没有约束, 稳定计数不能接着算.
TEST(Ndt2dLocalizer, LongGapClearsRelocStableCount) {
    Ndt2dLocalizer loc = makeLocalizer(room(), 2.0, 2.0, 30.0, 0.1, 5.0);
    const std::vector<PlanarPoint> scan = castScan(room(), 2.0, 2.0, 30.0);
    ASSERT_TRUE(loc.update(scan, 0.47, 0.0, 0.0));
    ASSERT_TRUE(loc.update(scan, 0.47, 0.0, 0.1));
    ASSERT_TRUE(loc.update(scan, 0.47, 0.0, 0.9));   // 间隔 0.8s > 0.5s
    EXPECT_TRUE(loc.relocalizing()) << "长间隔之后的这一帧只能算第 1 帧稳定";
    ASSERT_TRUE(loc.update(scan, 0.47, 0.0, 1.0));
    EXPECT_TRUE(loc.relocalizing());
    ASSERT_TRUE(loc.update(scan, 0.47, 0.0, 1.1));
    EXPECT_FALSE(loc.relocalizing());
}

// 搜索期上限: 一直不稳定的重定位态不能无限保持 1m 的宽松修正上限.
TEST(Ndt2dLocalizer, RelocalizingEndsAtFrameCap) {
    const PlanarGrid long_room = makeRoom(12.0, 3.0);
    Ndt2dConfig cfg;
    cfg.reloc_max_frames = 6;
    Ndt2dLocalizer loc;
    loc.configure(cfg);
    loc.setMap(long_room);
    loc.initPose(3.0, 1.5, 0.0, 0.09, 0.0, 0.09, 0.01);
    loc.setOdometry(0.0, 0.0, 0.0);
    // 里程计说没动, 扫描却每帧往前挪 5cm: 每帧都要 5cm 修正 (> 稳定门限 2cm), 永远"不稳定".
    for (int i = 0; i < 5; ++i) {
        ASSERT_TRUE(loc.update(castScan(long_room, 3.0 + 0.05 * (i + 1), 1.5, 0.0), 0.47, 0.0,
                               0.1 * i));
        EXPECT_TRUE(loc.relocalizing()) << "第 " << (i + 1) << " 次更新";
    }
    ASSERT_TRUE(loc.update(castScan(long_room, 3.3, 1.5, 0.0), 0.47, 0.0, 0.5));
    EXPECT_FALSE(loc.relocalizing()) << "到达搜索期帧数上限后必须退出重定位态";
}

// ---- 候选峰差 (2026-12-25 E09) ----
// 无柱方舱: 旋转 90°/180° 的位姿对同一份扫描解释得一样好 —— 航向没有独立证据,
// 协方差再小也不能当"楼层重锚"的锚点.
TEST(Ndt2dLocalizer, SquareCabinYawIsAmbiguous) {
    const PlanarGrid cabin = makeRoom(2.0, 2.0, 0.05, /*pillar=*/false);
    Ndt2dLocalizer loc;
    loc.configure(Ndt2dConfig());
    loc.setMap(cabin);
    loc.initPose(1.0, 1.0, 0.0, 0.01, 0.0, 0.01, 0.0025);
    loc.setOdometry(0.0, 0.0, 0.0);
    ASSERT_TRUE(loc.update(castScan(cabin, 1.0, 1.0, 0.0), 0.47, 0.0));
    const AmclEstimate e = loc.estimate();
    ASSERT_TRUE(e.valid);
    EXPECT_GT(e.explained, 0.5) << "方舱里扫描本身是贴合的";
    EXPECT_LT(e.peak_margin, 0.2) << "旋转别名同样解释扫描: peak_margin=" << e.peak_margin;
}

// 带偏心柱子的房间 / 非正方形房间: 旋转别名解释不了扫描.
TEST(Ndt2dLocalizer, PillarBreaksYawAmbiguity) {
    Ndt2dLocalizer loc = makeLocalizer(room(), 2.0, 2.0, 30.0, 0.1, 5.0);
    ASSERT_TRUE(loc.update(castScan(room(), 2.0, 2.0, 30.0), 0.47, 0.0));
    const AmclEstimate e = loc.estimate();
    ASSERT_TRUE(e.valid);
    EXPECT_GE(e.peak_margin, 0.2) << "peak_margin=" << e.peak_margin;
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
