// test/test_amcl_localizer.cpp
//
// AMCL 自实现 (algorithms/localization/amcl, 2026-12-05).
//   背景: 轿厢内斜装的 3D 雷达只能看到几条细线, 对 0.3m 体素底图 fitness ~0.13; 2D 激光在离地
//   0.19m 看到完整的三面墙 (离散 ±1cm). 电梯期间由 AMCL 用 2D 激光对 0.05m 栅格维持定位.
// 这里验证: 距离场正确 (含空白边); 从有偏差的种子收敛; 跟踪运动 (前进 / 倒车 / 慢速倒车); 全局初始化配合
//   原地旋转能收敛;
//   协方差反映可观性 (走廊沿廊不可观 -> 协方差保持先验), 多峰时协方差大; 车不动时位姿不漂;
//   同种子结果可复现; 粒子数在范围内且收敛后 KLD 明显减少粒子; 扫描对不上时平均似然明显下降;
//   车被搬走后随机粒子恢复能找回.
//
// 阈值的依据 (不是照结果填):
//   - 位置: 一个栅格 5cm. 收敛后的位置误差主要来自似然场本身 (格心距离 + 单侧墙的不对称),
//     实测 2~6cm; 断言取 8~10cm (约 2 格).
//   - 航向: 似然峰宽 ~3deg @ 1m 墙距; 收敛后实测 0.3~1.3deg, 断言取 1.5~2deg.
//   - 收敛速度: 逐束立方求和的权重与"贴合束数"近似线性, 单帧对比度弱, 从 0.3m / 15deg 的偏差
//     收敛到上面精度需要 ~10 帧 (0.67s @ 15Hz); 断言按 10 帧写.
//   - 走廊横向 sigma: < 1 格 (5cm); 沿廊 sigma 保持先验 0.5m (允许重采样的随机起伏).
#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <random>
#include <vector>
#include <iostream>
#include "algorithms/localization/amcl/amcl_localizer.h"

using namespace rosiwit_slam;

namespace {

constexpr double kPi = 3.14159265358979323846;

// 房间 [0,W]x[0,H]: 四面墙 + 一根柱子 (偏心, 破对称). 0.05m 栅格, 障碍=100, 内部=0.
PlanarGrid makeRoom(double W = 6.0, double H = 4.0, double res = 0.05) {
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
        if (ix >= 0 && iy >= 0 && ix < g.width && iy < g.height) g.data[static_cast<size_t>(iy) * g.width + ix] = 100;
    };
    for (double t = -0.1; t <= W + 0.1; t += res / 2) { occ(t, 0.0); occ(t, H); }
    for (double t = -0.1; t <= H + 0.1; t += res / 2) { occ(0.0, t); occ(W, t); }
    const double pcx = 0.72 * W, pcy = 0.62 * H;
    for (double x = pcx - 0.2; x <= pcx + 0.2; x += res / 2)
        for (double y = pcy - 0.2; y <= pcy + 0.2; y += res / 2) occ(x, y);
    return g;
}

// 从位姿 (x, y, yaw_deg) 处的 2D 雷达 (车体系前移 0.47m, 250° 视场) 对栅格做射线投射, 返回车体系下的点.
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

AmclLocalizer makeLocalizer(const PlanarGrid& g, double x, double y, double yaw_deg,
                            double sigma_xy, double sigma_yaw_deg, int max_particles = 3000,
                            uint64_t seed = 12345) {
    AmclLocalizer loc;
    AmclConfig cfg;
    cfg.min_particles = 500;
    cfg.max_particles = max_particles;
    cfg.seed = seed;
    loc.configure(cfg);
    loc.setMap(g);
    const double sy = sigma_yaw_deg * kPi / 180.0;
    loc.initPose(x, y, yaw_deg * kPi / 180.0, sigma_xy * sigma_xy, 0.0, sigma_xy * sigma_xy, sy * sy);
    loc.setOdometry(0.0, 0.0, 0.0);
    return loc;
}

// 测试里的 castScan 雷达装在车体前 0.47m (与实车 TF base_link<-laser 一致)
bool updateSensor(AmclLocalizer& loc, const std::vector<PlanarPoint>& scan) {
    return loc.update(scan, 0.47, 0.0);
}

void feed(AmclLocalizer& loc, const std::vector<PlanarPoint>& scan, int n) {
    for (int i = 0; i < n; ++i) updateSensor(loc, scan);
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

// 车体系下以雷达为中心、半径 r 的圆弧 (与雷达同样的 250° 视场). 地图里没有圆弧障碍: 在真值处
// 几乎没有束落在墙上 (explained < 0.1) —— 用来模拟"扫描与地图对不上". 注意全图仍有一批错解:
// 圆弧与墙 / 柱子棱相切的位置 (explained ~0.3), 见 RecoversAfterLost.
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

}  // namespace

namespace {
// Original step-by-step Bresenham, including strict ties, end margin, and
// "occupied then non-occupied" semantics. Use as the oracle for accelerated rays.
bool referenceRay(const PlanarGrid& g, double x, double y, double ex, double ey, double margin)
{
    const double dx = ex - x, dy = ey - y;
    const double len = std::hypot(dx, dy);
    if (!(len > margin + g.resolution)) return false;
    const double f = std::max(0., (len - margin) / len);
    const double inv = 1. / g.resolution;
    int ix = int(std::floor((x - g.origin_x) * inv));
    int iy = int(std::floor((y - g.origin_y) * inv));
    const int tx = int(std::floor((x + dx*f - g.origin_x) * inv));
    const int ty = int(std::floor((y + dy*f - g.origin_y) * inv));
    const int ax = std::abs(tx - ix), ay = std::abs(ty - iy);
    const int sx = tx > ix ? 1 : -1, sy = ty > iy ? 1 : -1;
    int err = ax - ay;
    bool hit = false;
    while (ix != tx || iy != ty) {
        int twice = 2 * err;
        if (twice > -ay) { err -= ay; ix += sx; }
        if (twice < ax) { err += ax; iy += sy; }
        if (ix >= 0 && iy >= 0 && ix < g.width && iy < g.height &&
            g.data[iy * g.width + ix] >= 100) hit = true;
        else if (hit) return true;
    }
    return false;
}
}  // namespace

TEST(AmclMap, RaysMatchCellTraversalAtWallsCornersAndMapEdges)
{
    std::mt19937 rng(3588);
    for (double res : {0.025, 0.05, 0.1}) {
        PlanarGrid g;
        g.width = 181; g.height = 149;
        g.origin_x = -2.; g.origin_y = -1.; g.resolution = res;
        g.data.resize(g.width * g.height);
        for (int y = 0; y < g.height; ++y) {
            for (int x = 0; x < g.width; ++x) {
                const bool wall = (x == 110 && y != 86) || (y == x && x < 75);
                g.data[y*g.width+x] = wall || rng()%400 == 0 ? 100 : (rng()%9 ? 0 : -1);
            }
        }
        AmclMap map;
        map.setGrid(g);
        for (int i = 0; i < 50000; ++i) {
            auto coord = [&](int n) { return (int(rng() % (n + 8)) - 4 + (i%2)*.5) * res; };
            const double x = g.origin_x + coord(g.width), y = g.origin_y + coord(g.height);
            const double ex = i%13 == 0 ? x : g.origin_x + coord(g.width);
            const double ey = i%17 == 0 ? y : g.origin_y + coord(g.height);
            const double margin = i%3 == 0 ? .10 : 0.;
            ASSERT_EQ(referenceRay(g, x, y, ex, ey, margin),
                      map.rayPassesThroughObstacle(x, y, ex, ey, margin))
                << res << " (" << x << "," << y << ") to (" << ex << "," << ey << ")";
        }
    }
}

TEST(AmclMap, MatchesNearestObstacleAndPreservesFreeCellOrder)
{
    std::mt19937 rng(42);
    AmclMap map;
    for (int w : {1, 19, 47}) for (int h : {1, 16, 45}) {
        PlanarGrid g;
        g.width = w; g.height = h; g.resolution = .125;
        g.data.resize(w * h);
        std::vector<int> occupied, free;
        for (int i = 0; i < w * h; ++i) {
            g.data[i] = rng()%31 == 0 ? 100 : (rng()%4 ? 0 : -1);
            if (g.data[i] >= 100) occupied.push_back(i);
            else if (g.data[i] >= 0) free.push_back(i);
        }
        map.setGrid(g);
        EXPECT_EQ(free, map.freeCellIndex());
        for (int i = 0; i < w*h; ++i) {
            double best = map.maxOccDist();
            for (int k : occupied)
                best = std::min(best, std::hypot(i%w - k%w, i/w - k/w)*g.resolution);
            EXPECT_EQ(static_cast<float>(best), map.distanceAt((i%w+.5)*g.resolution, (i/w+.5)*g.resolution));
        }
    }
}

// ---- 地图: 似然场 ----

// 障碍格距离为 0; 沿轴向离墙 k 格的自由格, 距离 = k * 分辨率 (精确欧氏距离).
TEST(AmclMap, DistanceFieldIsExact) {
    AmclMap map;
    EXPECT_FALSE(map.ready());
    map.setGrid(room());
    ASSERT_TRUE(map.ready());
    EXPECT_NEAR(map.distanceAt(3.025, 0.025), 0.0, 1e-9);      // 墙格中心
    EXPECT_NEAR(map.distanceAt(3.025, 0.225), 0.20, 1e-6);     // 离下墙 4 格
    EXPECT_NEAR(map.distanceAt(3.025, 3.825), 0.20, 1e-6);     // 离上墙 4 格
    EXPECT_NEAR(map.distanceAt(1.525, 3.225), 0.80, 1e-6);     // 离上墙 16 格
    // 斜向: 到柱子角格中心的欧氏距离. 柱子左下角格 [4.10,4.15)x[2.25,2.30) 中心 (4.125, 2.275);
    // 查询格 [3.60,3.65)x[1.75,1.80) 中心 (3.625, 1.775) -> 相差 (10 格, 10 格)
    EXPECT_NEAR(map.distanceAt(3.62, 1.78), std::hypot(0.5, 0.5), 1e-6);
    EXPECT_GT(map.distanceAt(100.0, 100.0), 0.5);               // 越界: 上限
    EXPECT_FALSE(map.freeCellIndex().empty());
}

// 地图左侧/下方有一整片没有障碍的空白边 (真实地图常见): 这些列/行的距离场也要算出来, 不能漏.
TEST(AmclMap, DistanceFieldHandlesEmptyMargin) {
    PlanarGrid g = room();
    PlanarGrid padded;
    padded.resolution = g.resolution;
    padded.width = g.width + 60;      // 左边 3m 空白
    padded.height = g.height + 40;   // 下边 2m 空白
    padded.origin_x = g.origin_x - 3.0;
    padded.origin_y = g.origin_y - 2.0;
    padded.data.assign(static_cast<size_t>(padded.width) * padded.height, -1);   // 未知
    for (int y = 0; y < g.height; ++y)
        for (int x = 0; x < g.width; ++x)
            padded.data[static_cast<size_t>(y + 40) * padded.width + (x + 60)] = g.data[static_cast<size_t>(y) * g.width + x];
    AmclMap map;
    map.setGrid(padded);
    ASSERT_TRUE(map.ready());
    // 空白边里离左墙 (x=0) 1.0m 的点
    EXPECT_NEAR(map.distanceAt(-1.0, 2.0), 1.0, 0.05);
    // 空白边里离下墙 (y=0) 1.5m 的点
    EXPECT_NEAR(map.distanceAt(3.0, -1.5), 1.5, 0.05);
    // 原房间内的值与未加空白时一致
    EXPECT_NEAR(map.distanceAt(3.025, 0.225), 0.20, 1e-6);
}

// ---- 收敛 (3x3 小房间: 四壁都在 2m 内, 各方向都可观, 与轿舱类似) ----

// 种子偏 0.3m / 15° (真值 1.0, 1.0, 30°): 10 帧后收敛到 2 格 / 2° 内.
TEST(AmclLocalizer, ConvergesFromOffsetSeed) {
    const PlanarGrid small = makeRoom(3.0, 3.0);
    AmclLocalizer loc = makeLocalizer(small, 1.3, 1.25, 15.0, 0.3, 15.0);
    const std::vector<PlanarPoint> scan = castScan(small, 1.0, 1.0, 30.0);
    feed(loc, scan, 10);
    const AmclEstimate e = loc.estimate();
    ASSERT_TRUE(e.valid);
    EXPECT_LT(std::hypot(e.x - 1.0, e.y - 1.0), 0.08);
    EXPECT_LT(yawErrDeg(e.yaw, 30.0), 2.0);
    // 收敛后全体粒子的协方差要收缩 (否则上层按 sigma 判断不可信, 永远不采信这个位姿)
    EXPECT_LT(e.cov_xx, 0.02);
    EXPECT_LT(e.cov_yy, 0.02);
    EXPECT_LT(e.cov_yaw, 0.02);
    EXPECT_GT(e.cluster_weight, 0.95);
}

// 航向先验可信时, 种子航向差 8° (sigma 10°): 10 帧后航向回到 1.5° 内.
TEST(AmclLocalizer, ConvergesFromHeadingErrorWithinPrior) {
    const PlanarGrid small = makeRoom(3.0, 3.0);
    AmclLocalizer loc = makeLocalizer(small, 1.2, 1.5, 8.0, 0.2, 10.0);   // 真值航向 0°
    feed(loc, castScan(small, 1.2, 1.5, 0.0), 10);
    const AmclEstimate e = loc.estimate();
    ASSERT_TRUE(e.valid);
    EXPECT_LT(yawErrDeg(e.yaw, 0.0), 1.5);
    // 位置: 这个位姿上 x 只由右墙 + 柱子少数束约束 (单侧), 后验均值相对似然峰偏 ~6cm (见文件头)
    EXPECT_LT(std::hypot(e.x - 1.2, e.y - 1.5), 0.10);
}

// 按里程计走了一段 (前进 0.4m 并转 10°): 估计跟着走. 位置 8 帧内跟到 8cm 内; 航向收敛比位置慢
// (单帧权重对比度弱, 且选择性重采样在停下后减少重采样), 20 帧内到 3° 内 (实测 ~2°).
TEST(AmclLocalizer, TracksMotion) {
    AmclLocalizer loc = makeLocalizer(room(), 2.0, 2.0, 30.0, 0.1, 5.0);
    feed(loc, castScan(room(), 2.0, 2.0, 30.0), 3);
    const double bx = 2.0 + 0.4 * std::cos(35.0 * kPi / 180.0), by = 2.0 + 0.4 * std::sin(35.0 * kPi / 180.0);
    loc.setOdometry(0.4 * std::cos(35.0 * kPi / 180.0), 0.4 * std::sin(35.0 * kPi / 180.0), 10.0 * kPi / 180.0);
    const std::vector<PlanarPoint> scan2 = castScan(room(), bx, by, 40.0);
    feed(loc, scan2, 8);
    AmclEstimate e = loc.estimate();
    ASSERT_TRUE(e.valid);
    EXPECT_LT(std::hypot(e.x - bx, e.y - by), 0.08);
    feed(loc, scan2, 12);
    e = loc.estimate();
    EXPECT_LT(std::hypot(e.x - bx, e.y - by), 0.05);
    EXPECT_LT(yawErrDeg(e.yaw, 40.0), 3.0);
}

// 倒车 (现场就是这样: 车面朝轿厢内壁, 倒车退出). 回放实测 (2026-12-05, 两张图): 原地转 40 s 都跟得住,
// 倒车起步的第一帧 (门还关着, 扫描全是轿厢墙) 粒子云就散了. 原实现把噪声按 |drot1| 算, 而倒车时平移
// 方向相对车头是 180° -> 每个粒子的航向 / 平移方向被随机打乱 -> 扫描对不上 -> 注入 -> 彻底丢.
// 机体并没有转 180°: 参考实现 (ROS1 noetic amcl_odom.cpp) 对 rot1 / rot2 的噪声取 |角| 与 |角 - 180°|
// 中小的那个 ("treat backward and forward motion symmetrically").
// 每帧 2.3cm (约 0.35 m/s @ 15Hz), 倒 0.5m, 航向不变: 全程不注入, 位置 8cm / 航向 3° 内.
// 里程计自洽 (位移沿车头 / 车尾方向): 这里里程计系相对地图转了 -30°, 车头在里程计系里是 0°, 倒车 = 沿
// 里程计 -x. (早先的写法给里程计航向 0° 却让它沿地图系 210° 平移 = "侧着倒车", 模型算出的噪声是 30° 量级,
// 那是用例的错, 不是滤波器的.)
TEST(AmclLocalizer, TracksReverseMotion) {
    AmclLocalizer loc = makeLocalizer(room(), 2.0, 2.0, 30.0, 0.1, 5.0);
    feed(loc, castScan(room(), 2.0, 2.0, 30.0), 30);
    const double c = std::cos(30.0 * kPi / 180.0), s = std::sin(30.0 * kPi / 180.0);
    bool injected = false;
    double px = 2.0, py = 2.0;
    for (int i = 1; i <= 22; ++i) {
        const double d = 0.023 * i;                     // 累计倒车距离
        px = 2.0 - d * c;
        py = 2.0 - d * s;
        loc.setOdometry(-d, 0.0, 0.0);                  // 里程计系: 车头 0°, 沿 -x 倒车
        updateSensor(loc, castScan(room(), px, py, 30.0));
        injected = injected || loc.recoveryFraction() > 0.0;
        if (std::getenv("AMCL_TRACE")) {
            const AmclEstimate t = loc.estimate();
            const double lag = (t.x - px) * c + (t.y - py) * s;          // 沿车头方向 (正 = 在真值前方)
            const double lat = -(t.x - px) * s + (t.y - py) * c;
            std::cout << "[rev " << i << "] est=(" << t.x << ", " << t.y << ", " << t.yaw * 180.0 / kPi
                      << ") true=(" << px << ", " << py << ") lag=" << lag << " lat=" << lat
                      << " expl=" << t.explained << " inj=" << loc.recoveryFraction()
                      << " sd=(" << std::sqrt(t.cov_xx) << ", " << std::sqrt(t.cov_yy) << ", "
                      << std::sqrt(t.cov_yaw) * 180.0 / kPi << ") cw=" << t.cluster_weight << " n=" << t.particles
                      << " wfast/wslow=" << loc.wFast() / loc.wSlow() << std::endl;
        }
    }
    const AmclEstimate e = loc.estimate();
    std::cout << "[reverse] explained=" << e.explained << " sd=(" << std::sqrt(e.cov_xx) << ", "
              << std::sqrt(e.cov_yy) << ", " << std::sqrt(e.cov_yaw) * 180.0 / kPi << "deg) err="
              << std::hypot(e.x - px, e.y - py) << " " << yawErrDeg(e.yaw, 30.0) << "deg" << std::endl;
    EXPECT_FALSE(injected) << "倒车不是丢失, 不该注入";
    EXPECT_GT(e.explained, 0.6);
    EXPECT_LT(std::hypot(e.x - px, e.y - py), 0.08);
    EXPECT_LT(yawErrDeg(e.yaw, 30.0), 3.0);
}

// 慢速倒车 (每帧 5mm, 约 0.075 m/s): 位移小于 1cm 时方向角没有意义 (原地转时里程计有毫米级的抖动),
// 不能默认当成前进 —— 否则粒子往反方向走, 每帧差 1cm. 方向按车体系纵向分量的符号定.
// 倒 0.3m: 全程不注入; 停下 10 帧后位置 5cm / 航向 3° 内.
TEST(AmclLocalizer, TracksSlowReverseMotion) {
    AmclLocalizer loc = makeLocalizer(room(), 2.0, 2.0, 30.0, 0.1, 5.0);
    feed(loc, castScan(room(), 2.0, 2.0, 30.0), 30);
    const double c = std::cos(30.0 * kPi / 180.0), s = std::sin(30.0 * kPi / 180.0);
    bool injected = false;
    double px = 2.0, py = 2.0;
    for (int i = 1; i <= 60; ++i) {
        const double d = 0.005 * i;
        px = 2.0 - d * c;
        py = 2.0 - d * s;
        loc.setOdometry(-d, 0.0, 0.0);                  // 同上: 沿里程计 -x 倒车
        updateSensor(loc, castScan(room(), px, py, 30.0));
        injected = injected || loc.recoveryFraction() > 0.0;
    }
    const AmclEstimate m = loc.estimate();
    const double err_moving = std::hypot(m.x - px, m.y - py);
    feed(loc, castScan(room(), px, py, 30.0), 10);
    const AmclEstimate e = loc.estimate();
    std::cout << "[slow reverse] err while moving=" << err_moving << " after stop=" << std::hypot(e.x - px, e.y - py)
              << " " << yawErrDeg(e.yaw, 30.0) << "deg explained=" << e.explained << std::endl;
    EXPECT_FALSE(injected) << "慢速倒车不是丢失, 不该注入";
    EXPECT_LT(err_moving, 0.12);
    EXPECT_LT(std::hypot(e.x - px, e.y - py), 0.05);
    EXPECT_LT(yawErrDeg(e.yaw, 30.0), 3.0);
}

// 全局初始化 (不给初值) + 原地转一圈: 收敛到真值.
TEST(AmclLocalizer, GlobalInitWithRotationConverges) {
    const PlanarGrid small = makeRoom(3.0, 3.0);
    AmclLocalizer loc = makeLocalizer(small, 1.2, 1.5, 0.0, 0.1, 5.0, 20000);
    ASSERT_TRUE(loc.initGlobal());
    loc.setOdometry(0.0, 0.0, 0.0);
    const double tx = 1.2, ty = 1.5;
    for (int yaw = 0; yaw < 360; yaw += 15) {
        loc.setOdometry(0.0, 0.0, yaw * kPi / 180.0);
        feed(loc, castScan(small, tx, ty, yaw), 2);
    }
    // 转完一圈再静止喂 20 帧: 刚辨出唯一模式时粒子云还宽 (实测 sigma ~19cm), 收敛需要时间
    const std::vector<PlanarPoint> last = castScan(small, tx, ty, 345.0);
    feed(loc, last, 20);
    const AmclEstimate e = loc.estimate();
    ASSERT_TRUE(e.valid);
    EXPECT_LT(std::hypot(e.x - tx, e.y - ty), 0.12);
    EXPECT_LT(yawErrDeg(e.yaw, 345.0), 4.0);
    EXPECT_LT(e.cov_xx, 0.02);
}

// ---- 协方差 ----

// 40m 长走廊里面向一端: 横向被墙约束 (sigma_y < 1 格), 沿廊不可观 —— 协方差必须保持先验大小, 不能假装精确.
TEST(AmclLocalizer, CovarianceReflectsObservability) {
    const PlanarGrid hall = makeRoom(40.0, 2.0);
    AmclLocalizer loc = makeLocalizer(hall, 20.0, 1.0, 0.0, 0.5, 10.0);
    feed(loc, castScan(hall, 20.0, 1.0, 0.0), 20);
    const AmclEstimate e = loc.estimate();
    ASSERT_TRUE(e.valid);
    EXPECT_LT(std::sqrt(e.cov_yy), 0.05);
    // 沿廊方向 (x): 里程计没动、观测无约束 -> 保持初始 sigma 0.5m (cov 0.25); 允许重采样的随机起伏
    EXPECT_GT(e.cov_xx, 0.10);
    EXPECT_LT(e.cov_xx, 0.40);
    EXPECT_GT(e.cov_xx, 25.0 * e.cov_yy);
    EXPECT_LT(yawErrDeg(e.yaw, 0.0), 2.0);
}

// 多峰时 (全局初始化后还没转车, 粒子撒满房间): 位姿估计虽给出最大模式, 但协方差必须大 —— 上层不能信.
TEST(AmclLocalizer, CovarianceIsLargeWhenMultimodal) {
    const PlanarGrid small = makeRoom(3.0, 3.0);
    AmclLocalizer loc = makeLocalizer(small, 1.2, 1.5, 0.0, 0.1, 5.0, 20000);
    ASSERT_TRUE(loc.initGlobal());
    loc.setOdometry(0.0, 0.0, 0.0);
    feed(loc, castScan(small, 1.2, 1.5, 0.0), 2);
    const AmclEstimate e = loc.estimate();
    ASSERT_TRUE(e.valid);
    EXPECT_GT(e.cov_xx, 0.10);
    EXPECT_GT(e.cov_yy, 0.10);
    EXPECT_GT(e.cov_yaw, 0.3);
    EXPECT_LT(e.cluster_weight, 0.6);
}

// ---- 稳定性 ----

// 扫描被地图解释的程度 (explained = 平均似然 / 全部束都贴合时的似然): 贴合时接近 1, 地图解释不了时
// 接近 0. 这是与环境无关的绝对量. 为什么要它: 似然平坦时 (图里没有 2D 雷达看到的墙) 权重均匀,
// 粒子云并不会散开 —— 协方差照样很小, 但位姿其实只是里程计推算. 上层据此决定这个位姿有没有观测支撑.
// (回放实测: 测试图 map3d 的 PGM 里电梯厅没有墙, 2D 扫描只有 3% 落在障碍格附近.)
TEST(AmclLocalizer, ExplainedFractionIsAbsolute) {
    AmclLocalizer loc = makeLocalizer(room(), 2.0, 2.0, 30.0, 0.05, 2.0);
    feed(loc, castScan(room(), 2.0, 2.0, 30.0), 8);
    // 完美贴合的理论值: 射线打在占据格边界上, 离格心 2.5~3.5cm (sigma_hit = 0.1) -> 0.83~0.90;
    // 粒子云有限宽时略低 (实测 ~0.70). 真实轿厢内实测 0.91.
    EXPECT_GT(loc.estimate().explained, 0.65);
    // 地图里没有的圆弧: 解释不了
    std::vector<PlanarPoint> arc;
    for (double a = -125.0; a <= 125.0; a += 0.5) {
        PlanarPoint p;
        p.x = 1.2 * std::cos(a * kPi / 180.0) + 0.47;
        p.y = 1.2 * std::sin(a * kPi / 180.0);
        arc.push_back(p);
    }
    updateSensor(loc, arc);
    EXPECT_LT(loc.estimate().explained, 0.1);
    // 同一帧里粒子云的协方差并不会因为"解释不了"而变大 —— 所以才需要这个指标
    EXPECT_LT(loc.estimate().cov_xx, 0.02);
}

// 射线一致性: 端点似然场只看"束端离障碍近不近", 会奖励那些激光实际穿过地图障碍的位姿
// (例如地图里左有右无的扶梯/隔墙, 或扫描看到远处墙但射线穿过了地图上的障碍). 加入光束穿障检查后:
//   - 射线穿过地图隔墙才到右墙的扫描 -> 解释度必须显著下降;
//   - 同样几何但位于隔墙右侧、射线一路无遮挡的扫描 -> 解释度保持接近贴合 (不能误伤正常光束).
TEST(AmclLocalizer, RayConsistencyPenalizesBeamsPassingThroughObstacle) {
    PlanarGrid g = makeRoom(6.0, 4.0);
    // 在 x=2.5 加一道贯穿房间的隔墙 (与房间墙同样的占据格)
    const int ix_wall = static_cast<int>((2.5 - g.origin_x) / g.resolution);
    for (double y = 0.0; y <= 4.0 + 1e-9; y += g.resolution * 0.5) {
        const int iy = static_cast<int>((y - g.origin_y) / g.resolution);
        if (iy >= 0 && iy < g.height && ix_wall >= 0 && ix_wall < g.width)
            g.data[static_cast<size_t>(iy) * g.width + ix_wall] = 100;
    }
    // 位姿 (1.0, 2.0, 0deg) 在隔墙左侧; 扫描所有束都假设打到右侧墙 x=6.0 -> 端点似然场完美贴合,
    // 但每条射线都要穿过 x=2.5 的隔墙.
    std::vector<PlanarPoint> through_wall;
    for (double a = -20.0; a <= 20.0; a += 0.5) {
        const double ar = a * kPi / 180.0;
        const double r = (6.0 - (1.0 + 0.47)) / std::cos(ar);
        PlanarPoint p;
        p.x = r * std::cos(ar) + 0.47;
        p.y = r * std::sin(ar);
        through_wall.push_back(p);
    }
    AmclLocalizer blocked = makeLocalizer(g, 1.0, 2.0, 0.0, 0.05, 1.0, 2000, 12345);
    feed(blocked, through_wall, 3);
    EXPECT_LT(blocked.estimate().explained, 0.25);

    // 隔墙右侧 (4.0, 0.8): 同样的"看右墙"扫描, 射线一路无遮挡 -> 不能误判.
    std::vector<PlanarPoint> clear_scan;
    for (double a = -20.0; a <= 20.0; a += 0.5) {
        const double ar = a * kPi / 180.0;
        const double r = (6.0 - (4.0 + 0.47)) / std::cos(ar);
        PlanarPoint p;
        p.x = r * std::cos(ar) + 0.47;
        p.y = r * std::sin(ar);
        clear_scan.push_back(p);
    }
    AmclLocalizer clear = makeLocalizer(g, 4.0, 0.8, 0.0, 0.05, 1.0, 2000, 12345);
    feed(clear, clear_scan, 3);
    EXPECT_GT(clear.estimate().explained, 0.65);
}

// 单帧位姿似然评估 (供 /initialpose 校验用): 与 measurementUpdate 同一套距离场 + 射线一致性,
// 不改变粒子云. 明显对不上扫描的候选位姿得分低, 贴合位姿得分高, 才能用来拒绝错误的初始位姿.
TEST(AmclLocalizer, ExplainedAtEvaluatesPoseWithRayConsistency) {
    PlanarGrid g = makeRoom(6.0, 4.0);
    const int ix_wall = static_cast<int>((2.5 - g.origin_x) / g.resolution);
    for (double y = 0.0; y <= 4.0 + 1e-9; y += g.resolution * 0.5) {
        const int iy = static_cast<int>((y - g.origin_y) / g.resolution);
        if (iy >= 0 && iy < g.height && ix_wall >= 0 && ix_wall < g.width)
            g.data[static_cast<size_t>(iy) * g.width + ix_wall] = 100;
    }
    std::vector<PlanarPoint> through_wall;
    for (double a = -20.0; a <= 20.0; a += 0.5) {
        const double ar = a * kPi / 180.0;
        const double r = (6.0 - (1.0 + 0.47)) / std::cos(ar);
        PlanarPoint p;
        p.x = r * std::cos(ar) + 0.47;
        p.y = r * std::sin(ar);
        through_wall.push_back(p);
    }
    std::vector<PlanarPoint> clear_scan;
    for (double a = -20.0; a <= 20.0; a += 0.5) {
        const double ar = a * kPi / 180.0;
        const double r = (6.0 - (4.0 + 0.47)) / std::cos(ar);
        PlanarPoint p;
        p.x = r * std::cos(ar) + 0.47;
        p.y = r * std::sin(ar);
        clear_scan.push_back(p);
    }
    AmclLocalizer loc;
    AmclConfig cfg;
    cfg.seed = 12345;
    loc.configure(cfg);
    loc.setMap(g);
    EXPECT_LT(loc.explainedAt(1.0, 2.0, 0.0, through_wall, 0.47, 0.0), 0.25);
    EXPECT_GT(loc.explainedAt(4.0, 0.8, 0.0, clear_scan, 0.47, 0.0), 0.65);
    // 同一帧扫描: 正确位姿的得分必须显著高于被隔墙挡住的错误位姿
    EXPECT_GT(loc.explainedAt(4.0, 0.8, 0.0, clear_scan, 0.47, 0.0),
              loc.explainedAt(1.0, 2.0, 0.0, clear_scan, 0.47, 0.0) + 0.2);
}

// 重新播种时里程计参考点跟着回到最新里程计 (回归保护): AMCL 空闲一段时间 (期间里程计已走了很远)
// 后再播种, 第一帧更新不能把这段路程当成一步运动.
TEST(AmclLocalizer, ReseedResetsOdometryReference) {
    AmclLocalizer loc = makeLocalizer(room(), 2.0, 2.0, 30.0, 0.1, 5.0);
    const std::vector<PlanarPoint> scan = castScan(room(), 2.0, 2.0, 30.0);
    feed(loc, scan, 3);
    loc.setOdometry(3.0, 0.0, 0.0);                               // 空闲期间里程计走了 3m
    loc.initPose(2.0, 2.0, 30.0 * kPi / 180.0, 0.01, 0.0, 0.01, 0.01);
    loc.setOdometry(3.0, 0.0, 0.0);
    ASSERT_TRUE(updateSensor(loc, scan));
    const AmclEstimate e = loc.estimate();
    EXPECT_LT(std::hypot(e.x - 2.0, e.y - 2.0), 0.08);
}

// 车不动: 收敛后再喂 50 帧, 位姿变化在半个峰宽以内 (位置 3cm / 航向 1.5deg), 没有系统性漂移.
TEST(AmclLocalizer, StationaryKeepsPose) {
    AmclLocalizer loc = makeLocalizer(room(), 2.0, 2.0, 30.0, 0.1, 5.0);
    const std::vector<PlanarPoint> scan = castScan(room(), 2.0, 2.0, 30.0);
    feed(loc, scan, 8);
    const AmclEstimate a = loc.estimate();
    feed(loc, scan, 50);
    const AmclEstimate b = loc.estimate();
    EXPECT_LT(std::hypot(a.x - b.x, a.y - b.y), 0.03);
    EXPECT_LT(std::fabs(a.yaw - b.yaw) * 180.0 / kPi, 1.5);
    // 并且两帧都还在真值附近
    EXPECT_LT(std::hypot(b.x - 2.0, b.y - 2.0), 0.05);
    EXPECT_LT(yawErrDeg(b.yaw, 30.0), 2.0);
}

// 同样的配置 (含随机种子) + 同样的输入 -> 每个粒子都完全相同.
TEST(AmclLocalizer, IsDeterministicWithSameSeed) {
    const std::vector<PlanarPoint> scan = castScan(room(), 2.0, 2.0, 30.0);
    AmclLocalizer a = makeLocalizer(room(), 2.3, 2.25, 15.0, 0.3, 15.0);
    AmclLocalizer b = makeLocalizer(room(), 2.3, 2.25, 15.0, 0.3, 15.0);
    feed(a, scan, 8);
    feed(b, scan, 8);
    EXPECT_EQ(a.estimate().x, b.estimate().x);
    EXPECT_EQ(a.estimate().y, b.estimate().y);
    EXPECT_EQ(a.estimate().yaw, b.estimate().yaw);
    EXPECT_EQ(a.particleCount(), b.particleCount());
    ASSERT_EQ(a.particles().size(), b.particles().size());
    for (size_t i = 0; i < a.particles().size(); ++i) {
        EXPECT_EQ(a.particles()[i].x, b.particles()[i].x);
        EXPECT_EQ(a.particles()[i].y, b.particles()[i].y);
    }
}

// 粒子数始终在 [min, max] 内; 收敛后 KLD 按非空箱数 (0.5m / 10deg) 给出的粒子数明显低于上限,
// 且重采样后的粒子都在真值附近 (多样性没丢错地方).
TEST(AmclLocalizer, ParticleCountWithinBoundsAndKldShrinks) {
    const PlanarGrid small = makeRoom(3.0, 3.0);
    AmclLocalizer loc = makeLocalizer(small, 1.3, 1.25, 15.0, 0.3, 15.0);
    const std::vector<PlanarPoint> scan = castScan(small, 1.0, 1.0, 30.0);
    int max_seen = 0;
    for (int i = 0; i < 30; ++i) {
        updateSensor(loc, scan);
        EXPECT_GE(loc.particleCount(), loc.config().min_particles);
        EXPECT_LE(loc.particleCount(), loc.config().max_particles);
        max_seen = std::max(max_seen, loc.particleCount());
    }
    EXPECT_EQ(max_seen, loc.config().max_particles);   // 初始 (云最宽) 时在上限
    // 收敛后: 粒子云只占几个箱 -> KLD 上限远低于 max_particles
    EXPECT_LT(loc.particleCount(), loc.config().max_particles / 2);
    int near = 0;
    for (const AmclParticle& p : loc.particles())
        if (std::hypot(p.x - 1.0, p.y - 1.0) < 0.20) ++near;
    EXPECT_GE(near, static_cast<int>(loc.particles().size()) * 9 / 10);
}

// ---- 识别"扫描对不上" ----

// 别处 (几米外) 的扫描: 粒子平均似然降到正确扫描的 1/3 以下 —— 恢复机制与上层都靠这个量识别失配.
//   (逐束立方求和的模型里 p ~ 1 + 0.86 * 贴合束数; 贴合束降到 1/4 以下时 p 的比 >= 3.5)
TEST(AmclLocalizer, LikelihoodDropsWhenScanIsNotExplained) {
    AmclLocalizer loc = makeLocalizer(room(), 2.0, 2.0, 30.0, 0.05, 2.0);
    feed(loc, castScan(room(), 2.0, 2.0, 30.0), 3);
    const double good = loc.estimate().avg_likelihood;
    EXPECT_GT(good, 30.0);
    updateSensor(loc, castScan(room(), 0.8, 3.2, -150.0));
    const double bad = loc.estimate().avg_likelihood;
    EXPECT_LT(bad, good / 3.0);
}

// ---- 随机粒子恢复 ----

// 注入不能自我维持 (抓的错, 回放实测 2026-12-05 现场图): 主模式一直好好的, 平均似然有 1.4% 的起伏 ->
// 注入 1% 随机粒子 -> 这些粒子似然很低, 把"全体粒子"的平均似然拉低 -> w_fast 下降 -> 注入 13% -> 30%
// 并一直维持 (参考实现注释里的 "spiraling off into complete randomness"). 恢复统计量必须只看主模式.
// 流程: 在家收敛 -> 圆弧 (触发注入) -> 回家: 统计量要随主模式一起恢复, 注入比例回到 0.
TEST(AmclLocalizer, InjectionStopsOnceTrackIsGood) {
    const PlanarGrid g = room();
    const std::vector<PlanarPoint> home = castScan(g, 2.0, 2.0, 30.0);
    const std::vector<PlanarPoint> alien = makeArcScan(1.2);
    AmclLocalizer loc = makeLocalizer(g, 2.0, 2.0, 30.0, 0.1, 5.0, 2000, 7);
    feed(loc, home, 45);
    feed(loc, alien, 25);
    EXPECT_GT(loc.recoveryFraction(), 0.3) << "丢失期间应注入";
    // 回家: 主模式 (家里的粒子) 的似然立刻恢复, 统计量应跟着恢复
    feed(loc, home, 60);
    EXPECT_DOUBLE_EQ(loc.recoveryFraction(), 0.0) << "主模式已经好了, 注入还在继续";
    const AmclEstimate e = loc.estimate();
    EXPECT_LT(std::hypot(e.x - 2.0, e.y - 2.0), 0.15);
    EXPECT_LT(e.cov_xx, 0.05) << "持续注入会把协方差撑大";
}

// 噪声不触发注入: 车不动、扫描不变, 粒子云收紧过程中平均似然有百分之几的起伏 —— 低于死区, 不注入,
// 协方差保持紧 (注入 1% 的远处粒子就会把 sigma 撑到 0.3m, 掉出强锚门限).
TEST(AmclLocalizer, LikelihoodNoiseDoesNotInject) {
    const PlanarGrid g = room();
    const std::vector<PlanarPoint> home = castScan(g, 2.0, 2.0, 30.0);
    AmclLocalizer loc = makeLocalizer(g, 2.1, 2.1, 27.0, 0.15, 6.0, 2000, 3);
    feed(loc, home, 120);
    EXPECT_DOUBLE_EQ(loc.recoveryFraction(), 0.0);
    EXPECT_LT(loc.estimate().cov_xx, 0.01);
    EXPECT_LT(loc.estimate().cov_yy, 0.01);
}

// 收敛后丢失 —— 扫描换成这张地图解释不了的东西: 以车为中心 1.2m 的圆弧 (地图里没有圆弧障碍,
// 在真值处几乎没有束落在墙上). 不用"别处的扫描"当丢失: 同图里另一处的扫描在原位仍有
// ~18% 的束碰巧贴墙, 走廊扫描的侧壁能贴上房间的长墙 (实测 L=25, 高于在家时的 7.5), 滤波器有理由
// 跟着"对扫描的最佳解释"走到别处 —— 那不是丢失.
// 流程: 平均似然骤降 -> 注入随机粒子; 扫描恢复后在家里重新收敛.
// 随机过程, 固定 3 个种子都要在 600 帧内找回.
// 先在家跑满恢复基线的预热 (recovery_warmup=30) 再丢失: 基线必须是收敛后的水平.
TEST(AmclLocalizer, RecoversAfterLost) {
    const PlanarGrid g = room();
    const std::vector<PlanarPoint> home = castScan(g, 2.0, 2.0, 30.0);
    const std::vector<PlanarPoint> alien = makeArcScan(1.2);
    int recovered = 0;
    for (uint64_t seed : {1ull, 2ull, 3ull}) {
        AmclLocalizer loc = makeLocalizer(g, 2.0, 2.0, 30.0, 0.1, 5.0, 2000, seed);
        feed(loc, home, 45);
        const AmclEstimate h = loc.estimate();
        const double l0 = h.avg_likelihood;
        feed(loc, alien, 15);
        {
            const AmclEstimate e = loc.estimate();
            std::cout << "[kidnap] seed " << seed << ": home explained=" << h.explained << "; after 15 alien frames best fit ("
                      << e.x << ", " << e.y << ", " << e.yaw * 180.0 / kPi << "deg) cluster_w=" << e.cluster_weight
                      << " explained=" << e.explained << " inject=" << loc.recoveryFraction() << std::endl;
        }
        // 失配已被识别: 注入在进行 (恢复比例 > 0.3), 且所报位姿处扫描不到一半被解释.
        // explained 是"所报位姿 (主模式) 处"的解释度, 不是全体粒子的平均: 丢失 15 帧后注入的粒子已经在全图
        // 找到圆弧似然最高的错解 —— 与墙 / 柱子棱相切处 (相切点 ±24deg 内的束都落在 sigma_hit 以内),
        // 实测 (3 个种子) 0.27~0.32, 簇权重只有 6%~27% (几个相切解并存). 旧的"全体平均"读数 < 0.1 是被
        // 大量低似然随机粒子稀释出来的, 不是所报位姿的真实解释度.
        EXPECT_LT(loc.estimate().explained, 0.5);
        EXPECT_GT(loc.recoveryFraction(), 0.3);
        int at = -1;
        for (int k = 0; k < 600 && at < 0; ++k) {
            updateSensor(loc, home);
            const AmclEstimate e = loc.estimate();
            if (std::hypot(e.x - 2.0, e.y - 2.0) < 0.15 && yawErrDeg(e.yaw, 30.0) < 5.0 && e.cov_xx < 0.05 &&
                e.cov_yy < 0.05 && e.cluster_weight > 0.8)
                at = k;
        }
        std::cout << "[kidnap] seed " << seed << ": " << (at < 0 ? std::string("NOT recovered in 600")
                                                                 : "recovered after " + std::to_string(at) + " updates")
                  << std::endl;
        if (at >= 0) ++recovered;
    }
    EXPECT_EQ(recovered, 3);
}

// ---- 耗时: 只报告, 上限很宽松 (防退化), 不是性能指标 ----

TEST(AmclLocalizer, TimingReport) {
    PlanarGrid big;        // 现场图大小 (871x618)
    big.width = 871; big.height = 618; big.resolution = 0.05;
    big.data.assign(static_cast<size_t>(big.width) * big.height, 0);
    for (int x = 0; x < big.width; ++x) { big.data[x] = 100; big.data[static_cast<size_t>(big.height - 1) * big.width + x] = 100; }
    for (int y = 0; y < big.height; ++y) { big.data[static_cast<size_t>(y) * big.width] = 100; big.data[static_cast<size_t>(y) * big.width + big.width - 1] = 100; }
    AmclMap map;
    const auto t0 = std::chrono::steady_clock::now();
    map.setGrid(big);
    const double ms_grid = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

    AmclLocalizer loc = makeLocalizer(room(), 2.0, 2.0, 30.0, 0.3, 15.0, 2000);
    const std::vector<PlanarPoint> scan = castScan(room(), 2.0, 2.0, 30.0);   // ~500 束, 抽稀到 60 束打分
    const auto t1 = std::chrono::steady_clock::now();
    feed(loc, scan, 20);
    const double ms_update = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count() / 20.0;
    std::cout << "[timing] AmclMap::setGrid(871x618): " << ms_grid << " ms; update (" << loc.particleCount()
              << " particles x " << loc.config().laser_max_beams << " beams): " << ms_update
              << " ms per update (this machine)" << std::endl;
    EXPECT_LT(ms_update, 40.0);
    EXPECT_LT(ms_grid, 500.0);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
