// AMCL 自实现 (algorithms/localization/amcl, 2026-12-05). 接口与算法约定见同目录 .h.
#include "algorithms/localization/amcl/amcl_localizer.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>

namespace rosiwit_slam
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kInf = 1e20;

double wrapPi(double a)
{
    while (a > kPi) a -= 2.0 * kPi;
    while (a < -kPi) a += 2.0 * kPi;
    return a;
}

/// 一维平方距离变换 (Felzenszwalb & Huttenlocher): f[q] 为各格初始平方距离,
/// 输出 d[q] = min_p (q - p)^2 + f[p]. f 为无穷的格不产生抛物线 (整行都无穷时输出全无穷).
void edt1d(const double * f, int n, double * d, int * v, double * z)
{
    int first = 0;
    while (first < n && !(f[first] < kInf)) ++first;
    for (int q = 0; q < n; ++q) d[q] = kInf;
    if (first >= n) return;
    int k = 0;
    v[0] = first;
    z[0] = -kInf;
    z[1] = kInf;
    for (int q = first + 1; q < n; ++q) {
        if (!(f[q] < kInf)) continue;
        double s = ((f[q] + static_cast<double>(q) * q) - (f[v[k]] + static_cast<double>(v[k]) * v[k])) /
                   (2.0 * q - 2.0 * v[k]);
        while (s <= z[k]) {
            --k;
            s = ((f[q] + static_cast<double>(q) * q) - (f[v[k]] + static_cast<double>(v[k]) * v[k])) /
                 (2.0 * q - 2.0 * v[k]);
        }
        ++k;
        v[k] = q;
        z[k] = s;
        z[k + 1] = kInf;
    }
    k = 0;
    for (int q = 0; q < n; ++q) {
        while (z[k + 1] < q) ++k;
        d[q] = static_cast<double>(q - v[k]) * (q - v[k]) + f[v[k]];
    }
}

/// 标准正态分布的上分位 (Acklam 有理逼近, 相对误差 < 1.15e-9).
double normalQuantile(double p)
{
    static const double a[] = {-3.969683028665376e+01, 2.209460984245205e+02, -2.759285104469687e+02,
                               1.383577518672690e+02, -3.066479806614716e+01, 2.506628277459239e+00};
    static const double b[] = {-5.447609879822406e+01, 1.615858368580409e+02, -1.556989798598866e+02,
                               6.680131188771972e+01, -1.328068155288572e+01};
    static const double c[] = {-7.784894002430293e-03, -3.223964580411365e-01, -2.400758277161838e+00,
                               -2.549732539343734e+00, 4.374664141464968e+00, 2.938163982698783e+00};
    static const double d[] = {7.784695709041462e-03, 3.224671290700398e-01, 2.445134137142996e+00,
                               3.754408661907416e+00};
    const double plow = 0.02425;
    const double phigh = 1.0 - plow;
    double q, r;
    if (p < plow) {
        q = std::sqrt(-2.0 * std::log(p));
        return (((((c[0] * q + c[1]) * q + c[2]) * q + c[3]) * q + c[4]) * q + c[5]) /
               ((((d[0] * q + d[1]) * q + d[2]) * q + d[3]) * q + 1.0);
    }
    if (p <= phigh) {
        q = p - 0.5;
        r = q * q;
        return (((((a[0] * r + a[1]) * r + a[2]) * r + a[3]) * r + a[4]) * r + a[5]) * q /
               (((((b[0] * r + b[1]) * r + b[2]) * r + b[3]) * r + b[4]) * r + 1.0);
    }
    q = std::sqrt(-2.0 * std::log(1.0 - p));
    return -(((((c[0] * q + c[1]) * q + c[2]) * q + c[3]) * q + c[4]) * q + c[5]) /
           ((((d[0] * q + d[1]) * q + d[2]) * q + d[3]) * q + 1.0);
}

bool inKernel(const AmclParticle & p, double cx, double cy, double cyaw, double r_xy, double r_yaw)
{
    return std::hypot(p.x - cx, p.y - cy) <= r_xy && std::fabs(wrapPi(p.yaw - cyaw)) <= r_yaw;
}

}  // namespace

// ==================== AmclMap ====================

void AmclMap::setGrid(const PlanarGrid & grid)
{
    dist_.clear();
    free_cells_.clear();
    grid_ = grid;
    if (!grid.ready()) return;
    const int w = grid.width, h = grid.height;
    const size_t n = static_cast<size_t>(w) * h;
    // Binary occupancy: exact vertical distance in two row-major sweeps.
    // Empty columns use h as a sentinel and never contribute a parabola.
    std::vector<int> vertical(n);
    for (int x = 0; x < w; ++x) vertical[x] = grid.data[x] >= 100 ? 0 : h;
    for (size_t i = w; i < n; ++i) {
        const int above = vertical[i - w];
        vertical[i] = grid.data[i] >= 100 ? 0 : above + (above < h);
    }

    dist_.resize(n);
    const double cap_cells = max_occ_dist_ / grid.resolution;
    const double cap_sq = cap_cells * cap_cells;
    std::vector<double> f(w), d(w), z(static_cast<size_t>(w) + 1);
    std::vector<int> v(w);
    for (int y = h - 1; y >= 0; --y) {
        const size_t row = static_cast<size_t>(y) * w;
        if (y + 1 < h) {
            for (int x = 0; x < w; ++x) {
                const int below = vertical[row + w + x];
                vertical[row + x] = std::min(vertical[row + x], below + (below < h));
            }
        }
        for (int x = 0; x < w; ++x) {
            const int dy = vertical[row + x];
            f[x] = dy == h ? kInf : static_cast<double>(dy) * dy;
        }
        edt1d(f.data(), w, d.data(), v.data(), z.data());
        for (int x = 0; x < w; ++x)
            dist_[row + x] = static_cast<float>(std::sqrt(std::min(d[x], cap_sq)) * grid.resolution);
    }
    for (size_t i = 0; i < n; ++i) {
        if (grid.data[i] >= 0 && grid.data[i] < 100) free_cells_.push_back(static_cast<int>(i));
    }
}

double AmclMap::distanceAt(double x, double y) const
{
    const int ix = static_cast<int>(std::floor((x - grid_.origin_x) / grid_.resolution));
    const int iy = static_cast<int>(std::floor((y - grid_.origin_y) / grid_.resolution));
    if (ix < 0 || iy < 0 || ix >= grid_.width || iy >= grid_.height || dist_.empty()) return max_occ_dist_;
    return dist_[static_cast<size_t>(iy) * grid_.width + ix];
}

bool AmclMap::rayPassesThroughObstacle(double x0, double y0, double x1, double y1, double margin) const
{
    if (!ready() || !(grid_.resolution > 0.0)) return false;
    const double dx = x1 - x0, dy = y1 - y0;
    const double dist = std::hypot(dx, dy);
    if (!(dist > margin + grid_.resolution)) return false;
    const double stop_frac = std::max(0.0, (dist - margin) / dist);
    const double inv_res = 1.0 / grid_.resolution;
    const double sx = x0 + dx * stop_frac;
    const double sy = y0 + dy * stop_frac;
    int cx = static_cast<int>(std::floor((x0 - grid_.origin_x) * inv_res));
    int cy = static_cast<int>(std::floor((y0 - grid_.origin_y) * inv_res));
    const int ex = static_cast<int>(std::floor((sx - grid_.origin_x) * inv_res));
    const int ey = static_cast<int>(std::floor((sy - grid_.origin_y) * inv_res));
    const int adx = std::abs(ex - cx), ady = std::abs(ey - cy);
    const int steps = std::max(adx, ady);
    if (steps == 0) return false;
    const int stepx = ex > cx ? 1 : -1;
    const int stepy = ey > cy ? 1 : -1;
    const int8_t * data = grid_.data.data();
    const int w = grid_.width, h = grid_.height;
    const bool ends_inside = cx >= 0 && cy >= 0 && cx < w && cy < h && ex >= 0 && ey >= 0 && ex < w && ey < h;
    int err = adx - ady;
    bool seen_occ = false;
    if (ends_inside) {
        // Encode the original strict Bresenham ties as an integer remainder.
        // Every major step moves at most sqrt(2) cells. A capped Euclidean
        // distance still gives a lower bound, so we can jump across empty
        // space without skipping a wall. Inspect the landing cell as usual.
        long long idx = static_cast<long long>(cy) * w + cx;
        const long long y_step = static_cast<long long>(stepy) * w;
        const long long major_step = adx >= ady ? stepx : y_step;
        const long long minor_step = adx >= ady ? y_step : stepx;
        const int minor = std::min(adx, ady);
        int rem = (steps - 1) / 2;
        const double safe_steps = inv_res * 0.707106;  // rounded down for float dist_
        for (int left = steps; left > 0;) {
            const double jump = dist_[idx] * safe_steps;
            if (jump >= 5.0) {
                if (jump > left) return false;
                const int count = static_cast<int>(jump);
                const long long sum = rem + static_cast<long long>(count) * minor;
                idx += count * major_step + (sum / steps) * minor_step;
                rem = static_cast<int>(sum % steps);
                left -= count;
            } else {
                idx += major_step;
                rem += minor;
                if (rem >= steps) { rem -= steps; idx += minor_step; }
                --left;
            }
            if (data[idx] >= 100) seen_occ = true;
            else if (seen_occ) return true;
        }
        return false;
    }
    for (int i = 0; i < steps; ++i) {
        const int e2 = 2 * err;
        if (e2 > -ady) { err -= ady; cx += stepx; }
        if (e2 < adx) { err += adx; cy += stepy; }
        if (cx >= 0 && cy >= 0 && cx < w && cy < h && data[static_cast<size_t>(cy) * w + cx] >= 100) {
            seen_occ = true;
        } else if (seen_occ) {
            return true;   // 先进入过障碍格, 随后又回到非障碍格: 射线穿障
        }
    }
    return false;
}

// ==================== AmclLocalizer ====================

void AmclLocalizer::configure(const AmclConfig & cfg)
{
    cfg_ = cfg;
    cfg_.min_particles = std::max(10, cfg_.min_particles);
    cfg_.max_particles = std::max(cfg_.min_particles, cfg_.max_particles);
    cfg_.laser_max_beams = std::max(1, cfg_.laser_max_beams);
    cfg_.laser_sigma_hit = std::max(1e-3, cfg_.laser_sigma_hit);
    cfg_.laser_range_max = std::max(0.1, cfg_.laser_range_max);
    cfg_.resample_interval = std::max(1, cfg_.resample_interval);
    cfg_.update_min_d = std::max(0.0, cfg_.update_min_d);
    cfg_.update_min_a = std::max(0.0, cfg_.update_min_a);
    cfg_.kld_err = std::min(0.5, std::max(1e-6, cfg_.kld_err));
    cfg_.kld_conf = std::min(0.999999, std::max(0.5, cfg_.kld_conf));
    cfg_.spatial_resolution_xy = std::max(0.05, cfg_.spatial_resolution_xy);
    cfg_.spatial_resolution_yaw_deg = std::max(1.0, cfg_.spatial_resolution_yaw_deg);
    cfg_.jitter_min_xy = std::max(0.0, cfg_.jitter_min_xy);
    cfg_.jitter_max_xy = std::max(cfg_.jitter_min_xy, cfg_.jitter_max_xy);
    cfg_.jitter_min_yaw_deg = std::max(0.0, cfg_.jitter_min_yaw_deg);
    cfg_.jitter_max_yaw_deg = std::max(cfg_.jitter_min_yaw_deg, cfg_.jitter_max_yaw_deg);
    rng_.seed(cfg.seed != 0 ? cfg.seed : std::random_device{}());
}

void AmclLocalizer::setMap(const PlanarGrid & grid)
{
    map_.setGrid(grid);
    particles_.clear();
    est_ = AmclEstimate();
    w_slow_ = w_fast_ = 0.0;
    updates_since_resample_ = 0;
    ever_updated_ = false;
}

void AmclLocalizer::refreshMap(const PlanarGrid & grid)
{
    // 仅替换似然场; 粒子、恢复统计、里程计参考点都保留 (地图坐标系未变, 只是窗口移动).
    map_.setGrid(grid);
}

bool AmclLocalizer::inFree(double x, double y) const
{
    if (!map_.ready()) return true;
    const PlanarGrid & g = map_.grid();
    const int ix = static_cast<int>(std::floor((x - g.origin_x) / g.resolution));
    const int iy = static_cast<int>(std::floor((y - g.origin_y) / g.resolution));
    if (ix < 0 || iy < 0 || ix >= g.width || iy >= g.height) return false;
    const int8_t v = g.data[static_cast<size_t>(iy) * g.width + ix];
    return v >= 0 && v < 100;
}

void AmclLocalizer::resetFilterState()
{
    w_slow_ = w_fast_ = 0.0;
    updates_since_resample_ = 0;
    updates_since_seed_ = 0;
    ever_updated_ = false;
    est_ = AmclEstimate();
    if (have_odom_) {
        ref_odom_x_ = odom_x_;
        ref_odom_y_ = odom_y_;
        ref_odom_yaw_ = odom_yaw_;
    }
}

void AmclLocalizer::initPose(double x, double y, double yaw,
                             double cov_xx, double cov_xy, double cov_yy, double cov_yaw)
{
    particles_.clear();
    resetFilterState();
    if (!map_.ready()) return;
    // 平移协方差的 Cholesky 分解 (不是正定则退回对角)
    double l11 = std::sqrt(std::max(1e-12, cov_xx)), l21 = 0.0, l22 = 0.0;
    const double det = cov_xx * cov_yy - cov_xy * cov_xy;
    if (det > 1e-12 && cov_yy > 1e-12) {
        l21 = cov_xy / l11;
        l22 = std::sqrt(std::max(1e-12, cov_yy - l21 * l21));
    }
    const double sy = std::sqrt(std::max(0.0, cov_yaw));
    std::normal_distribution<double> gauss(0.0, 1.0);
    const int n = cfg_.max_particles;
    particles_.reserve(n);
    for (int i = 0; i < n; ++i) {
        AmclParticle p;
        // 落在障碍/未知格里的样本重抽; 实在抽不到就放在给定的中心 (不再检查, 交由测量更新淘汰)
        for (int tries = 0; tries < 50; ++tries) {
            const double g1 = gauss(rng_), g2 = gauss(rng_);
            p.x = x + l11 * g1;
            p.y = y + l21 * g1 + l22 * g2;
            p.yaw = wrapPi(yaw + sy * gauss(rng_));
            if (inFree(p.x, p.y)) break;
            if (tries == 49) {
                p.x = x;
                p.y = y;
            }
        }
        p.weight = 1.0 / n;
        particles_.push_back(p);
    }
}

bool AmclLocalizer::initGlobal()
{
    particles_.clear();
    resetFilterState();
    if (!map_.ready() || map_.freeCellIndex().empty()) return false;
    const PlanarGrid & g = map_.grid();
    std::uniform_real_distribution<double> uniform(0.0, 1.0);
    std::uniform_int_distribution<int> pick(0, static_cast<int>(map_.freeCellIndex().size()) - 1);
    const int n = cfg_.max_particles;
    particles_.reserve(n);
    for (int i = 0; i < n; ++i) {
        const int idx = map_.freeCellIndex()[static_cast<size_t>(pick(rng_))];
        const int ix = idx % g.width, iy = idx / g.width;
        AmclParticle p;
        p.x = g.origin_x + (ix + uniform(rng_)) * g.resolution;
        p.y = g.origin_y + (iy + uniform(rng_)) * g.resolution;
        p.yaw = (2.0 * uniform(rng_) - 1.0) * kPi;
        p.weight = 1.0 / n;
        particles_.push_back(p);
    }
    return true;
}

void AmclLocalizer::setOdometry(double x, double y, double yaw)
{
    odom_x_ = x;
    odom_y_ = y;
    odom_yaw_ = yaw;
    if (!have_odom_) {
        ref_odom_x_ = x;
        ref_odom_y_ = y;
        ref_odom_yaw_ = yaw;
    }
    have_odom_ = true;
}

void AmclLocalizer::sampleMotion(double dx, double dy, double dyaw)
{
    // 差速里程计模型 (概率机器人 5.4.2; 已对照 ROS1 noetic amcl_odom.cpp UpdateAction).
    // dx, dy, dyaw: 距上次更新的里程计增量 (里程计系).
    const double dtrans = std::hypot(dx, dy);
    double drot1 = 0.0;
    if (dtrans > 0.01) {
        // 平移方向相对起步航向的夹角 (车体系): 0 = 前进, ±pi = 倒车. 位移 >= 1cm 时方向角才有意义.
        drot1 = wrapPi(std::atan2(dy, dx) - ref_odom_yaw_);
    } else if (dx * std::cos(ref_odom_yaw_) + dy * std::sin(ref_odom_yaw_) < 0.0) {
        // 位移 < 1cm (原地转时里程计的毫米级抖动) 时方向角没有意义, 按车体系纵向分量的符号定.
        // 参考实现在这种情况下一律当前进: 慢速倒车 (每帧 < 1cm) 时粒子往反方向走 (实测 60 帧偏 0.27m).
        drot1 = kPi;
    }
    const double drot2 = wrapPi(dyaw - drot1);
    // 噪声的尺度对前进 / 倒车对称 ("pose flips"): 倒车时 drot1 = ±pi 只是把"前进"翻成"后退"的表示方式,
    // 机体并没有转. 旋转噪声的尺度取 |角| 与 |角 - pi| 中小的那个; 方差 = alpha1 * 尺度^2 +
    // alpha2 * 位移^2 (与参考实现相同. 概率机器人表 5.6 是 alpha1 * |角| + alpha2 * 位移, 参考实现改成了平方).
    // 抓的错 (回放实测 2026-12-05, 两张图): 原来按 |drot1| 线性相加, 倒车时 = alpha1 * pi = 36deg ——
    // 每个粒子的航向 / 平移方向被随机打乱, 出舱倒车起步的第一帧 (门还关着) 粒子云就散了.
    const double rot1 = std::min(std::fabs(drot1), std::fabs(wrapPi(drot1 - kPi)));
    // 只有 drot1 处于倒车表示(|drot1|≈π)时，drot2 的 π 对称折叠才表示"倒车时的小航向变化"；
    // 正常前进/原地旋转下 drot2≈π 是真实的 180° 转向，不能折叠成 0。
    const bool reverse_repr = std::fabs(wrapPi(std::fabs(drot1) - kPi)) < 0.5 * kPi;
    const double rot2 = reverse_repr
        ? std::min(std::fabs(drot2), std::fabs(wrapPi(drot2 - kPi)))
        : std::fabs(drot2);
    const AmclConfig & c = cfg_;
    const double s1 = std::sqrt(c.odom_alpha1 * rot1 * rot1 + c.odom_alpha2 * dtrans * dtrans);
    const double st = std::sqrt(c.odom_alpha3 * dtrans * dtrans +
                                c.odom_alpha4 * (rot1 * rot1 + rot2 * rot2));
    const double s2 = std::sqrt(c.odom_alpha1 * rot2 * rot2 + c.odom_alpha2 * dtrans * dtrans);
    std::normal_distribution<double> gauss(0.0, 1.0);
    const auto noise = [&](double sigma) { return sigma > 0.0 ? sigma * gauss(rng_) : 0.0; };
    for (AmclParticle & p : particles_) {
        const double r1 = drot1 - noise(s1);
        const double tr = dtrans + noise(st);
        const double r2 = drot2 - noise(s2);
        p.x += tr * std::cos(p.yaw + r1);
        p.y += tr * std::sin(p.yaw + r1);
        p.yaw = wrapPi(p.yaw + r1 + r2);
    }
}

void AmclLocalizer::measurementUpdate(const std::vector<PlanarPoint> & pts_base,
                                      double sensor_x, double sensor_y)
{
    const int n = static_cast<int>(pts_base.size());
    const int np = static_cast<int>(particles_.size());
    if (n == 0 || np == 0) return;
    // 束等间隔抽稀 (参考实现 amcl_laser.cpp 的步长: (n - 1) / (max_beams - 1), 至少 1)
    const int step = (cfg_.laser_max_beams > 1 && n > 1)
                         ? std::max(1, (n - 1) / (cfg_.laser_max_beams - 1))
                         : 1;
    const double denom = 2.0 * cfg_.laser_sigma_hit * cfg_.laser_sigma_hit;
    const double z_rand_mult = cfg_.laser_z_rand / cfg_.laser_range_max;
    // 似然场模型 (已对照 ROS1 noetic amcl_laser.cpp LikelihoodFieldModel::WeightFunction):
    //   每束 pz = z_hit * exp(-d^2 / 2 sigma^2) + z_rand / range_max, d = 束端点到最近障碍格的距离,
    //   越界按 max_occ_dist 计; 粒子权重 p = 1 + sum_beams pz^3 (逐束立方后求和), 新权重 = 旧权重 * p.
    //   (立方是参考实现"ad-hoc weighting scheme": 让贴合的束权重更高; 对不上的束 pz ~ 0.0017, 立方后可忽略.)
    // 点在车体系, 按粒子位姿转到地图系 (参考实现把雷达外参加到位姿上, 等价).
    std::vector<double> w_old(np);
    for (int i = 0; i < np; ++i) w_old[i] = particles_[i].weight;
    double total = 0.0;
    for (int i = 0; i < np; ++i) {
        const AmclParticle & p = particles_[i];
        const double c = std::cos(p.yaw), s = std::sin(p.yaw);
        const double ox = p.x + c * sensor_x - s * sensor_y;
        const double oy = p.y + s * sensor_x + c * sensor_y;
        double pz_sum = 1.0;
        for (int j = 0; j < n; j += step) {
            const double ex = p.x + c * pts_base[j].x - s * pts_base[j].y;
            const double ey = p.y + s * pts_base[j].x + c * pts_base[j].y;
            const double d = map_.distanceAt(ex, ey);
            double pz = cfg_.laser_z_hit * std::exp(-(d * d) / denom) + z_rand_mult;
            // 射线占用一致性: 端点贴合但射线先穿过地图障碍再继续走 -> 该束不能作为命中证据.
            // 终点前 0.10m 内碰到障碍不算穿障 (允许贴墙/轨道端面误差).
            if (pz != z_rand_mult && map_.rayPassesThroughObstacle(ox, oy, ex, ey, 0.10)) {
                pz = z_rand_mult;
            }
            pz_sum += pz * pz * pz;
        }
        particles_[i].weight = w_old[i] * pz_sum;
        total += particles_[i].weight;
    }
    if (!(total > 0.0) || !std::isfinite(total)) {
        for (AmclParticle & p : particles_) p.weight = 1.0 / np;
        total = 0.0;   // 似然全为 0: 本帧不更新恢复统计量
    } else {
        for (AmclParticle & p : particles_) p.weight /= total;
    }
    ++updates_since_seed_;
    // 估计 + 恢复统计量 (主模式的平均似然, 只看权重集中的那个模式: 见 computeEstimate)
    computeEstimate(w_old, total);
    const double avg = est_.avg_likelihood;
    if (cfg_.recovery_alpha_slow > 0.0 && cfg_.recovery_alpha_fast > 0.0 && std::isfinite(avg) && avg > 0.0) {
        if (updates_since_seed_ <= cfg_.recovery_warmup) {
            // 预热: 基线取预热结束时的平均似然 (此时滤波器应已收敛), 而不是第一次更新的低值
            if (updates_since_seed_ >= cfg_.recovery_warmup) w_slow_ = w_fast_ = avg;
        } else {
            w_slow_ += cfg_.recovery_alpha_slow * (avg - w_slow_);
            w_fast_ += cfg_.recovery_alpha_fast * (avg - w_fast_);
        }
    }
    // 全部束都贴合时的似然: 每束 pz_max = z_hit + z_rand / range_max (d = 0)
    int beams_used = 0;
    for (int j = 0; j < n; j += step) ++beams_used;
    const double pz_max = cfg_.laser_z_hit + z_rand_mult;
    const double max_likelihood = 1.0 + static_cast<double>(beams_used) * pz_max * pz_max * pz_max;
    est_.explained = (max_likelihood > 1.0 && std::isfinite(avg) && avg > 0.0)
                         ? std::max(0.0, std::min(1.0, avg / max_likelihood)) : 0.0;
}

double AmclLocalizer::explainedAt(double x, double y, double yaw,
                                  const std::vector<PlanarPoint> & pts_base,
                                  double sensor_x, double sensor_y) const
{
    const int n = static_cast<int>(pts_base.size());
    if (n == 0 || !map_.ready()) return 0.0;
    const int step = (cfg_.laser_max_beams > 1 && n > 1)
                         ? std::max(1, (n - 1) / (cfg_.laser_max_beams - 1))
                         : 1;
    const double denom = 2.0 * cfg_.laser_sigma_hit * cfg_.laser_sigma_hit;
    const double z_rand_mult = cfg_.laser_z_rand / cfg_.laser_range_max;
    const double c = std::cos(yaw), s = std::sin(yaw);
    const double ox = x + c * sensor_x - s * sensor_y;
    const double oy = y + s * sensor_x + c * sensor_y;
    double pz_sum = 1.0;
    int beams = 0;
    for (int j = 0; j < n; j += step) {
        ++beams;
        const double ex = x + c * pts_base[j].x - s * pts_base[j].y;
        const double ey = y + s * pts_base[j].x + c * pts_base[j].y;
        const double d = map_.distanceAt(ex, ey);
        double pz = cfg_.laser_z_hit * std::exp(-(d * d) / denom) + z_rand_mult;
        if (pz != z_rand_mult && map_.rayPassesThroughObstacle(ox, oy, ex, ey, 0.10)) pz = z_rand_mult;
        pz_sum += pz * pz * pz;
    }
    const double pz_max = cfg_.laser_z_hit + z_rand_mult;
    const double max_likelihood = 1.0 + static_cast<double>(beams) * pz_max * pz_max * pz_max;
    if (!(max_likelihood > 1.0) || !std::isfinite(pz_sum)) return 0.0;
    return std::max(0.0, std::min(1.0, pz_sum / max_likelihood));
}

void AmclLocalizer::computeEstimate(const std::vector<double> & w_old, double total)
{
    const int np = static_cast<int>(particles_.size());
    AmclEstimate e;
    e.particles = np;
    if (np == 0) {
        est_ = e;
        return;
    }
    double wsum = 0.0, w2 = 0.0, wmax = -1.0;
    int best = 0;
    for (int i = 0; i < np; ++i) {
        const double w = particles_[i].weight;
        wsum += w;
        w2 += w * w;
        if (w > wmax) { wmax = w; best = i; }
    }
    e.n_effective = (w2 > 0.0) ? 1.0 / w2 : static_cast<double>(np);

    // ---- 全体粒子的加权均值与离散度 ----
    double tx = 0.0, ty = 0.0, tc = 0.0, ts = 0.0;
    for (const AmclParticle & p : particles_) {
        tx += p.weight * p.x;
        ty += p.weight * p.y;
        tc += p.weight * std::cos(p.yaw);
        ts += p.weight * std::sin(p.yaw);
    }
    double cxx = 0.0, cxy = 0.0, cyy = 0.0;
    for (const AmclParticle & p : particles_) {
        const double dx = p.x - tx, dy = p.y - ty;
        cxx += p.weight * dx * dx;
        cxy += p.weight * dx * dy;
        cyy += p.weight * dy * dy;
    }
    cxx /= wsum;
    cxy /= wsum;
    cyy /= wsum;
    // 协方差报全体粒子的离散度 (含其它模式): 多峰时变大, 上层据此不信这个位姿
    e.cov_xx = cxx;
    e.cov_xy = cxy;
    e.cov_yy = cyy;
    const double r = std::hypot(tc, ts) / wsum;   // 航向平均合成长度: 1 = 一致, 0 = 完全分散
    e.cov_yaw = (r > 1e-6) ? std::min(-2.0 * std::log(r), kPi * kPi) : kPi * kPi;

    // ---- 位姿估计 ----
    const double r_xy = cfg_.spatial_resolution_xy;
    const double r_yaw = kPi / 6.0;
    double cx = tx / wsum, cy = ty / wsum, cyaw = std::atan2(ts, tc);
    double W = 0.0;
    for (const AmclParticle & p : particles_)
        if (inKernel(p, cx, cy, cyaw, r_xy, r_yaw)) W += p.weight;
    bool unimodal = (W >= 0.5 * wsum);
    if (!unimodal) {
        // 多峰 (全局均值周围没有多少权重): 从最高权重粒子出发做均值漂移, 取权重最大模式的核内均值
        cx = particles_[best].x;
        cy = particles_[best].y;
        cyaw = particles_[best].yaw;
        for (int iter = 0; iter < 8; ++iter) {
            W = 0.0;
            double sx = 0.0, sy = 0.0, sc = 0.0, ss = 0.0;
            for (const AmclParticle & p : particles_) {
                if (!inKernel(p, cx, cy, cyaw, r_xy, r_yaw)) continue;
                W += p.weight;
                sx += p.weight * p.x;
                sy += p.weight * p.y;
                sc += p.weight * std::cos(p.yaw);
                ss += p.weight * std::sin(p.yaw);
            }
            if (W <= 1e-15) break;
            const double nx = sx / W, ny = sy / W;
            const double nyaw = std::atan2(ss, sc);
            const double moved = std::hypot(nx - cx, ny - cy) + std::fabs(wrapPi(nyaw - cyaw)) * r_xy / r_yaw;
            cx = nx;
            cy = ny;
            cyaw = nyaw;
            if (moved < 1e-4) break;
        }
        if (W <= 1e-15) {   // 最高权重粒子周围没有别的粒子: 退回全局均值
            unimodal = true;
            cx = tx / wsum;
            cy = ty / wsum;
            cyaw = std::atan2(ts, tc);
            W = 0.0;
            for (const AmclParticle & p : particles_)
                if (inKernel(p, cx, cy, cyaw, r_xy, r_yaw)) W += p.weight;
        }
    }
    e.x = cx;
    e.y = cy;
    e.yaw = cyaw;
    e.cluster_weight = W / wsum;
    e.valid = true;

    // 所取模式内部的离散度 (重采样抖动的尺度用); 单峰时就是全体协方差
    if (unimodal) {
        e.cluster_cov_xx = cxx;
        e.cluster_cov_xy = cxy;
        e.cluster_cov_yy = cyy;
    } else {
        double lxx = 0.0, lxy = 0.0, lyy = 0.0, laa = 0.0;
        for (const AmclParticle & p : particles_) {
            if (!inKernel(p, cx, cy, cyaw, r_xy, r_yaw)) continue;
            const double dx = p.x - cx, dy = p.y - cy, da = wrapPi(p.yaw - cyaw);
            lxx += p.weight * dx * dx;
            lxy += p.weight * dx * dy;
            lyy += p.weight * dy * dy;
            laa += p.weight * da * da;
        }
        e.cluster_cov_xx = lxx / W;
        e.cluster_cov_xy = lxy / W;
        e.cluster_cov_yy = lyy / W;
        e.cluster_cov_yaw = laa / W;
    }
    if (unimodal) e.cluster_cov_yaw = e.cov_yaw;
    // 恢复统计量 (Probabilistic Robotics p.543): **所取模式** (权重集中的那个模式) 的平均似然
    //   = Σ_mode w_old·p / Σ_mode w_old = (Σ_mode w_new)·total / Σ_mode w_old  (w_new 已按 total 归一化).
    // 不用全体粒子: 随机注入的粒子似然很低, 计入后会拉低平均 -> w_fast 下降 -> 注入更多, 自我强化.
    // 回放实测 (2026-12-05 现场图): 主模式一直好好的, 平均似然有 1.4% 的起伏 -> 注入 1% -> 下一帧
    // 这些粒子把"全体"的平均拉低 -> 注入 13% -> 30% 并一直维持 (参考实现注释称之为 "spiraling off
    // into complete randomness", 它靠注入一次后清零统计量来避免, 代价是恢复只有一次机会).
    // 真丢的时候这个模式本身的似然就低, 照样触发; 注入的粒子若落到正确位置会成为权重最大的模式,
    // 统计量随之恢复. 单峰时就是全体, 即 "按旧权重加权的平均似然" Σ w_i p_i / Σ w_i (与粒子数无关).
    if (total > 0.0 && static_cast<int>(w_old.size()) == np) {
        double num = 0.0, den = 0.0;
        for (int i = 0; i < np; ++i) {
            if (!inKernel(particles_[i], cx, cy, cyaw, r_xy, r_yaw)) continue;
            num += particles_[i].weight;
            den += w_old[i];
        }
        if (den > 1e-12) e.avg_likelihood = (num / den) * total;
    }
    est_ = e;
}

int AmclLocalizer::kldLimit(int k) const
{
    if (k <= 1) return cfg_.min_particles;
    // KLD 采样 (Fox 2001): M = (k-1) / (2 eps) * (1 - 2/(9(k-1)) + sqrt(2/(9(k-1))) * z)^3
    const double z = normalQuantile(cfg_.kld_conf);
    const double kk = static_cast<double>(k) - 1.0;
    const double m = kk / (2.0 * cfg_.kld_err) *
                     std::pow(1.0 - 2.0 / (9.0 * kk) + std::sqrt(2.0 / (9.0 * kk)) * z, 3);
    const int mi = static_cast<int>(std::ceil(std::max(1.0, m)));
    return std::min(std::max(mi, cfg_.min_particles), cfg_.max_particles);
}

int64_t AmclLocalizer::binKey(double x, double y, double yaw) const
{
    const double bin_yaw = cfg_.spatial_resolution_yaw_deg * kPi / 180.0;
    const int64_t kx = static_cast<int64_t>(std::floor(x / cfg_.spatial_resolution_xy)) + (1 << 20);
    const int64_t ky = static_cast<int64_t>(std::floor(y / cfg_.spatial_resolution_xy)) + (1 << 20);
    const int64_t ka = static_cast<int64_t>(std::floor((wrapPi(yaw) + kPi) / bin_yaw));
    return (kx << 42) ^ (ky << 21) ^ ka;
}

void AmclLocalizer::drawRandomFree(AmclParticle & p)
{
    const PlanarGrid & g = map_.grid();
    std::uniform_real_distribution<double> uniform(0.0, 1.0);
    std::uniform_int_distribution<int> pick(0, static_cast<int>(map_.freeCellIndex().size()) - 1);
    const int idx = map_.freeCellIndex()[static_cast<size_t>(pick(rng_))];
    p.x = g.origin_x + (idx % g.width + uniform(rng_)) * g.resolution;
    p.y = g.origin_y + (idx / g.width + uniform(rng_)) * g.resolution;
    p.yaw = (2.0 * uniform(rng_) - 1.0) * kPi;
}

double AmclLocalizer::recoveryFraction() const
{
    if (!(w_slow_ > 0.0) || !(w_fast_ > 0.0)) return 0.0;
    // 随机粒子注入比例: 主模式平均似然相对基线下降超过 recovery_min_drop 之后才开始注入,
    // (下降比例 - 死区) / (1 - 死区), 夹在 [0, 1]. 死区滤掉粒子云收紧 / 重采样带来的百分之几的起伏 ——
    // 1% 的注入就会把 sigma 撑到 0.3m (远处的随机粒子), 让核心的"绝对强锚"间歇性掉线.
    const double raw = 1.0 - w_fast_ / w_slow_;
    const double band = std::max(0.0, std::min(0.99, cfg_.recovery_min_drop));
    return std::min(1.0, std::max(0.0, (raw - band) / (1.0 - band)));
}

void AmclLocalizer::resample()
{
    const int n = static_cast<int>(particles_.size());
    if (n == 0) return;
    // 随机粒子注入的比例: 1 - w_fast / w_slow, 夹在 [0, 1] (似然恢复正常时 w_fast >= w_slow, 比例为 0)
    const double w_diff = recoveryFraction();
    // 注入节拍 (见 AmclConfig::recovery_inject_period): 待注入期间隔次注入, 注入帧之间留正常重采样,
    // 让落到正确位置的粒子繁殖.
    const bool inject_now = w_diff > 0.0 && !map_.freeCellIndex().empty() &&
                            (cfg_.recovery_inject_period <= 1 ||
                             (resample_count_ % cfg_.recovery_inject_period) == 0);
    // 累积权重 (末尾强制为 1, 避免浮点误差)
    std::vector<double> cum(n);
    double acc = 0.0;
    for (int i = 0; i < n; ++i) {
        acc += particles_[i].weight;
        cum[i] = acc;
    }
    cum[n - 1] = 1.0;
    const auto pickIndex = [&](double u) {
        int i = std::upper_bound(cum.begin(), cum.end(), u) - cum.begin();
        return std::min(i, n - 1);
    };
    // 重采样抖动的尺度: 沿模式内协方差的两个主轴各取 sigma_i = jitter_ratio * sqrt(lambda_i),
    // 夹在 [min, max] 之间 (见 AmclConfig::resample_jitter). 各向异性: 走廊里沿廊不可观的方向
    // 不会把可观的横向也撑宽. 航向单独一个尺度.
    double j1 = 0.0, j2 = 0.0, jyaw = 0.0, e1x = 1.0, e1y = 0.0, e2x = 0.0, e2y = 1.0;
    if (cfg_.resample_jitter) {
        const double cxx = est_.cluster_cov_xx, cxy = est_.cluster_cov_xy, cyy = est_.cluster_cov_yy;
        const double tr = cxx + cyy;
        const double disc = std::sqrt(std::max(0.0, 0.25 * tr * tr - (cxx * cyy - cxy * cxy)));
        const double l1 = std::max(0.0, 0.5 * tr + disc), l2 = std::max(0.0, 0.5 * tr - disc);
        if (std::fabs(cxy) > 1e-12) {
            // 对称 2x2 矩阵的最大特征向量 (cxy, l1 - cxx), 归一化
            const double n = std::hypot(cxy, l1 - cxx);
            e1x = cxy / n;
            e1y = (l1 - cxx) / n;
            e2x = -e1y;
            e2y = e1x;
        } else if (cyy > cxx) {
            e1x = 0.0; e1y = 1.0; e2x = 1.0; e2y = 0.0;
        }
        const auto clampTo = [](double v, double lo, double hi) { return std::min(std::max(v, lo), hi); };
        j1 = clampTo(cfg_.jitter_ratio * std::sqrt(l1), cfg_.jitter_min_xy, cfg_.jitter_max_xy);
        j2 = clampTo(cfg_.jitter_ratio * std::sqrt(l2), cfg_.jitter_min_xy, cfg_.jitter_max_xy);
        jyaw = clampTo(cfg_.jitter_ratio * std::sqrt(est_.cluster_cov_yaw), cfg_.jitter_min_yaw_deg * kPi / 180.0,
                       cfg_.jitter_max_yaw_deg * kPi / 180.0);
    }
    std::uniform_real_distribution<double> uniform(0.0, 1.0);
    std::normal_distribution<double> gauss(0.0, 1.0);

    // ---- 第一遍: 按 max_particles 的步长做一次系统扫描, 数非空箱数 k, 按序贯 KLD 规则定粒子数 ----
    //   每抽一个样本都检查 "已抽数 >= max(min_particles, M(k))", 不能只在落入新箱时检查
    //   (粒子全在一个箱子里时 k 不再变, 否则永远不会停).
    int limit = cfg_.max_particles;
    {
        std::unordered_set<int64_t> bins;
        int k = 0;
        const double pos0 = uniform(rng_);
        for (int cnt = 0; cnt < cfg_.max_particles; ++cnt) {
            // 低方差系统重采样: 采样点 (cnt + pos) / M 均匀铺满 [0, 1), 且恒小于 1
            const AmclParticle & p = particles_[pickIndex((cnt + pos0) / static_cast<double>(cfg_.max_particles))];
            if (bins.insert(binKey(p.x, p.y, p.yaw)).second) ++k;
            if (cnt + 1 >= cfg_.min_particles && cnt + 1 >= kldLimit(k)) {
                limit = cnt + 1;
                break;
            }
        }
    }
    // ---- 第二遍: 以 1/limit 的步长重新做系统扫描, 覆盖整个累积权重区间 ----
    //   (直接用第一遍的前 limit 个样本会只覆盖 [0, limit/max) 这一段, 是有偏的)
    std::vector<AmclParticle> next;
    next.reserve(static_cast<size_t>(limit));
    {
        const double pos1 = uniform(rng_);
        for (int cnt = 0; cnt < limit; ++cnt) {
            AmclParticle p = particles_[pickIndex((cnt + pos1) / static_cast<double>(limit))];
            if (inject_now && uniform(rng_) < w_diff) {
                drawRandomFree(p);
            } else if (j1 > 0.0 || j2 > 0.0 || jyaw > 0.0) {
                const double g1 = gauss(rng_), g2 = gauss(rng_);
                p.x += j1 * g1 * e1x + j2 * g2 * e2x;
                p.y += j1 * g1 * e1y + j2 * g2 * e2y;
                p.yaw = wrapPi(p.yaw + jyaw * gauss(rng_));
            }
            p.weight = 1.0 / limit;
            next.push_back(p);
        }
    }
    particles_.swap(next);
    ++resample_count_;
}

bool AmclLocalizer::update(const std::vector<PlanarPoint> & pts_base)
{
    return update(pts_base, 0.0, 0.0);
}

bool AmclLocalizer::update(const std::vector<PlanarPoint> & pts_base, double sensor_x, double sensor_y)
{
    if (particles_.empty() || !map_.ready()) return false;
    // 里程计增量 (相对上一次更新)
    double dx = 0.0, dy = 0.0, dyaw = 0.0;
    if (have_odom_) {
        dx = odom_x_ - ref_odom_x_;
        dy = odom_y_ - ref_odom_y_;
        dyaw = wrapPi(odom_yaw_ - ref_odom_yaw_);
    }
    // 里程计跳变 (复位/换坐标系): 一次更新间隔内不可能走这么远, 不当运动用
    const bool odom_jump = std::hypot(dx, dy) > 10.0;
    if (odom_jump) { dx = dy = dyaw = 0.0; }
    const bool moved = !ever_updated_ || std::hypot(dx, dy) >= cfg_.update_min_d ||
                       std::fabs(dyaw) >= cfg_.update_min_a;
    // 未达到最小位移/转角阈值时保留参考点，让增量跨帧累积；只有真正执行更新
    // 或里程计发生跳变(复位参考系)时才推进参考点。
    if (!moved && !odom_jump) return false;
    if (have_odom_) {
        ref_odom_x_ = odom_x_;
        ref_odom_y_ = odom_y_;
        ref_odom_yaw_ = odom_yaw_;
    }
    if (!moved) return false;
    if (!odom_jump) sampleMotion(dx, dy, dyaw);
    measurementUpdate(pts_base, sensor_x, sensor_y);
    ever_updated_ = true;
    if (++updates_since_resample_ >= cfg_.resample_interval) {
        updates_since_resample_ = 0;
        // 选择性重采样: 权重还很均匀 (n_eff > ratio * N) 且后验单峰时不重采样 —— 没有信息可提炼,
        // 重采样只会白白减少不同的粒子、并靠扰动把粒子云重新撑宽. 有随机粒子待注入、或多峰时必须
        // 重采样 (见 AmclConfig::selective_resampling).
        const bool skip = cfg_.selective_resampling && recoveryFraction() <= 0.0 &&
                          est_.cluster_weight >= cfg_.selective_min_cluster_weight &&
                          est_.n_effective > cfg_.resample_neff_ratio * static_cast<double>(particles_.size());
        if (!skip) resample();
    }
    return true;
}

}  // namespace rosiwit_slam
