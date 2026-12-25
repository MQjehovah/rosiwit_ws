// 2D NDT 电梯定位 (试验). 接口与算法约定见同目录 .h.
#include "algorithms/localization/ndt2d/ndt2d_localizer.h"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>

namespace rosiwit_slam
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
}

void Ndt2dLocalizer::configure(const Ndt2dConfig & cfg)
{
    cfg_ = cfg;
    cfg_.resolution = std::max(0.05, cfg_.resolution);
    cfg_.cov_regular = std::max(1e-5, cfg_.cov_regular);
    cfg_.max_iterations = std::max(1, cfg_.max_iterations);
    cfg_.step_max_trans = std::max(1e-4, cfg_.step_max_trans);
    cfg_.step_max_yaw = std::max(1e-5, cfg_.step_max_yaw);
    cfg_.stop_trans = std::max(1e-6, cfg_.stop_trans);
    cfg_.stop_yaw = std::max(1e-7, cfg_.stop_yaw);
    cfg_.min_points = std::max(3, cfg_.min_points);
    cfg_.laser_max_beams = std::max(1, cfg_.laser_max_beams);
    cfg_.laser_sigma_hit = std::max(1e-3, cfg_.laser_sigma_hit);
    cfg_.laser_range_max = std::max(0.1, cfg_.laser_range_max);
    cfg_.cov_scale = std::max(0.0, cfg_.cov_scale);
    cfg_.min_sigma_xy = std::max(1e-4, cfg_.min_sigma_xy);
    cfg_.max_sigma_xy = std::max(cfg_.min_sigma_xy, cfg_.max_sigma_xy);
    cfg_.min_sigma_yaw = std::max(1e-4, cfg_.min_sigma_yaw);
    cfg_.max_sigma_yaw = std::max(cfg_.min_sigma_yaw, cfg_.max_sigma_yaw);
    cfg_.reloc_max_frames = std::max(1, cfg_.reloc_max_frames);
    cfg_.reloc_stable_max_gap_s = std::max(0.0, cfg_.reloc_stable_max_gap_s);
}

double Ndt2dLocalizer::wrapPi(double a) const
{
    while (a > kPi) a -= 2.0 * kPi;
    while (a <= -kPi) a += 2.0 * kPi;
    return a;
}

const Ndt2dLocalizer::Cell * Ndt2dLocalizer::lookup(double x, double y) const
{
    const int ix = static_cast<int>(std::floor((x - ox_) / res_));
    const int iy = static_cast<int>(std::floor((y - oy_) / res_));
    if (ix < 0 || iy < 0 || ix >= ncx_ || iy >= ncy_) return nullptr;
    const int32_t idx = cell_index_[static_cast<size_t>(iy) * ncx_ + ix];
    return idx >= 0 ? &cells_[static_cast<size_t>(idx)] : nullptr;
}

void Ndt2dLocalizer::setMap(const PlanarGrid & grid)
{
    cells_.clear();
    cell_index_.clear();
    ncx_ = ncy_ = 0;
    ready_ = false;
    seeded_ = false;
    reloc_ = false;
    reloc_stable_count_ = 0;
    reloc_frames_ = 0;
    reloc_have_stamp_ = false;
    est_ = AmclEstimate();
    exp_map_.setGrid(grid);
    if (!grid.ready()) return;

    const double res = std::max(0.05, cfg_.resolution);
    const double to_cell = grid.resolution / res;
    const int gx = static_cast<int>(std::ceil(grid.width * grid.resolution / res));
    const int gy = static_cast<int>(std::ceil(grid.height * grid.resolution / res));
    if (gx <= 0 || gy <= 0 || static_cast<long long>(gx) * gy > 16000000LL) return;

    struct Acc
    {
        double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0, syy = 0.0;
        int n = 0;
    };
    std::vector<Acc> acc(static_cast<size_t>(gx) * gy);
    for (int iy = 0; iy < grid.height; ++iy) {
        for (int ix = 0; ix < grid.width; ++ix) {
            if (grid.data[static_cast<size_t>(iy) * grid.width + ix] < 100) continue;
            const double wx = grid.origin_x + (ix + 0.5) * grid.resolution;
            const double wy = grid.origin_y + (iy + 0.5) * grid.resolution;
            const int cx = static_cast<int>(std::floor((ix + 0.5) * to_cell));
            const int cy = static_cast<int>(std::floor((iy + 0.5) * to_cell));
            if (cx < 0 || cy < 0 || cx >= gx || cy >= gy) continue;
            Acc & a = acc[static_cast<size_t>(cy) * gx + cx];
            a.sx += wx;
            a.sy += wy;
            a.sxx += wx * wx;
            a.sxy += wx * wy;
            a.syy += wy * wy;
            ++a.n;
        }
    }

    cell_index_.assign(acc.size(), -1);
    for (size_t k = 0; k < acc.size(); ++k) {
        const Acc & a = acc[k];
        if (a.n == 0) continue;
        const double n = static_cast<double>(a.n);
        const double mx = a.sx / n, my = a.sy / n;
        double cxx = std::max(0.0, a.sxx / n - mx * mx) + cfg_.cov_regular;
        double cxy = a.sxy / n - mx * my;
        double cyy = std::max(0.0, a.syy / n - my * my) + cfg_.cov_regular;
        // 2x2 协方差的特征分解: 线状墙面 (细长分布) 只保留法向约束; 各向同性 (角/柱子) 两个方向都保留.
        // 为什么: 一整面直墙对沿线方向的平移本来不可观; 有限大小的格子会在沿墙方向造出周期性的假约束,
        // 让协方差看起来很小 (走廊里 2D 沿廊方向会假装精确). 只取横向 (lambda_min) 方向就如实了.
        const double tr = cxx + cyy;
        const double disc = std::sqrt(std::max(0.0, (cxx - cyy) * (cxx - cyy) + 4.0 * cxy * cxy));
        const double lam1 = std::max(1e-9, 0.5 * (tr - disc));   // 小特征值 (横向)
        const double lam2 = std::max(1e-9, 0.5 * (tr + disc));   // 大特征值 (沿墙)
        double vx = 1.0, vy = 0.0;                               // lambda1 对应特征向量
        if (std::fabs(cxy) > 1e-12) {
            vx = cxy;
            vy = lam1 - cxx;
        } else if (cxx > cyy) {
            vx = 0.0;
            vy = 1.0;
        }
        const double vn = std::hypot(vx, vy);
        if (vn > 1e-12) { vx /= vn; vy /= vn; } else { vx = 1.0; vy = 0.0; }
        const double w1 = 1.0 / lam1;
        const double w2 = (lam2 > 4.0 * lam1) ? 0.0 : 1.0 / lam2;   // 细长墙面: 沿墙方向不给信息
        // Lambda_eff = w1 * v1 v1^T + w2 * v2 v2^T, v2 = (-vy, vx)
        const double ux = -vy, uy = vx;
        Cell c;
        c.mx = mx;
        c.my = my;
        c.l00 = w1 * vx * vx + w2 * ux * ux;
        c.l01 = w1 * vx * vy + w2 * ux * uy;
        c.l11 = w1 * vy * vy + w2 * uy * uy;
        cell_index_[k] = static_cast<int>(cells_.size());
        cells_.push_back(c);
    }
    if (cells_.empty()) return;
    ncx_ = gx;
    ncy_ = gy;
    ox_ = grid.origin_x;
    oy_ = grid.origin_y;
    res_ = res;
    ready_ = true;
}

void Ndt2dLocalizer::initPose(double x, double y, double yaw,
                              double cov_xx, double cov_xy, double cov_yy, double cov_yaw)
{
    est_ = AmclEstimate();
    seeded_ = false;
    reloc_ = false;
    reloc_stable_count_ = 0;
    reloc_frames_ = 0;
    reloc_have_stamp_ = false;
    if (!ready_) return;
    seeded_ = true;
    reloc_ = true;
    prev_x_ = x;
    prev_y_ = y;
    prev_yaw_ = wrapPi(yaw);
    if (have_odom_) {
        ref_odom_x_ = odom_x_;
        ref_odom_y_ = odom_y_;
        ref_odom_yaw_ = odom_yaw_;
    }
    est_.valid = true;
    est_.x = prev_x_;
    est_.y = prev_y_;
    est_.yaw = prev_yaw_;
    est_.cov_xx = std::max(0.0, cov_xx);
    est_.cov_xy = cov_xy;
    est_.cov_yy = std::max(0.0, cov_yy);
    est_.cov_yaw = std::max(0.0, cov_yaw);
    est_.cluster_weight = 0.0;
}

void Ndt2dLocalizer::setOdometry(double x, double y, double yaw)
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

bool Ndt2dLocalizer::update(const std::vector<PlanarPoint> & pts_base, double sensor_x,
                            double sensor_y, double stamp)
{
    if (!ready_ || !seeded_) return false;
    const int n = static_cast<int>(pts_base.size());
    if (n < cfg_.min_points) {
        est_.valid = false;
        est_.cluster_weight = 0.0;
        reloc_stable_count_ = 0;   // 没有有效观测: 稳定计数不能接着算 (E08)
        return false;
    }
    // 相邻两次成功更新间隔太久 (任务被延迟/降频): 中间的运动没有被约束, 稳定计数从头起算.
    if (reloc_have_stamp_ && stamp > 0.0 && reloc_last_stamp_ > 0.0 &&
        stamp - reloc_last_stamp_ > cfg_.reloc_stable_max_gap_s) {
        reloc_stable_count_ = 0;
    }

    // ---- 先验: 上一帧输出位姿 + 里程计增量 (与 AMCL 的运动模型同一约定: 增量在里程计系) ----
    double dx = 0.0, dy = 0.0, dyaw = 0.0;
    const double ref_yaw = ref_odom_yaw_;
    if (have_odom_) {
        dx = odom_x_ - ref_odom_x_;
        dy = odom_y_ - ref_odom_y_;
        dyaw = wrapPi(odom_yaw_ - ref_odom_yaw_);
        if (std::hypot(dx, dy) > 10.0) { dx = dy = dyaw = 0.0; }   // 里程计跳变 (复位/换系): 不当运动用
        ref_odom_x_ = odom_x_;
        ref_odom_y_ = odom_y_;
        ref_odom_yaw_ = odom_yaw_;
    }
    const double dtrans = std::hypot(dx, dy);
    double drot1 = 0.0;
    if (dtrans > 0.01) {
        drot1 = wrapPi(std::atan2(dy, dx) - ref_yaw);
    } else if (dx * std::cos(ref_yaw) + dy * std::sin(ref_yaw) < 0.0) {
        drot1 = kPi;   // 位移 < 1cm: 方向按车体系纵向分量的符号定 (慢速倒车)
    }
    const double drot2 = wrapPi(dyaw - drot1);
    const double prior_x = prev_x_ + dtrans * std::cos(prev_yaw_ + drot1);
    const double prior_y = prev_y_ + dtrans * std::sin(prev_yaw_ + drot1);
    const double prior_yaw = wrapPi(prev_yaw_ + drot1 + drot2);

    // ---- Gauss-Newton 配准 (从先验出发) ----
    // 最大化 S(x,y,yaw) = sum_i exp(-0.5 (p_i' - mu_k)^T Lambda_k (p_i' - mu_k)).
    // g = -dS/dtheta = sum e * J^T Lambda q;  H = sum e * J^T Lambda J (Gauss-Newton 信息矩阵);
    // 更新 theta -= (H + damp I)^-1 g  (单点核对: q = x-mu > 0 时 g > 0, 要往回退).
    double x = prior_x, y = prior_y, yaw = prior_yaw;
    Eigen::Matrix3d H_raw = Eigen::Matrix3d::Zero();
    double final_score = 0.0, final_ratio = 0.0;
    bool converged = false;
    for (int it = 0; it < cfg_.max_iterations; ++it) {
        const double c = std::cos(yaw), s = std::sin(yaw);
        Eigen::Vector3d g = Eigen::Vector3d::Zero();
        Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
        double sum_e = 0.0;
        int scored = 0;
        for (int i = 0; i < n; ++i) {
            const double px = pts_base[i].x, py = pts_base[i].y;
            const double X = x + c * px - s * py;
            const double Y = y + s * px + c * py;
            const Cell * cell = lookup(X, Y);
            if (!cell) continue;
            ++scored;
            const double qx = X - cell->mx, qy = Y - cell->my;
            const double d1x = cell->l00 * qx + cell->l01 * qy;
            const double d1y = cell->l01 * qx + cell->l11 * qy;
            const double ee = std::exp(-0.5 * (qx * d1x + qy * d1y));
            if (ee < 1e-6) continue;   // 可忽略的权重
            const double jx = -s * px - c * py;   // dX/dyaw
            const double jy = c * px - s * py;    // dY/dyaw
            g[0] += ee * d1x;
            g[1] += ee * d1y;
            g[2] += ee * (jx * d1x + jy * d1y);
            const double ljx = cell->l00 * jx + cell->l01 * jy;
            const double ljy = cell->l01 * jx + cell->l11 * jy;
            H(0, 0) += ee * cell->l00;
            H(0, 1) += ee * cell->l01;
            H(1, 1) += ee * cell->l11;
            H(0, 2) += ee * ljx;
            H(1, 2) += ee * ljy;
            H(2, 2) += ee * (jx * ljx + jy * ljy);
            sum_e += ee;
        }
        H(1, 0) = H(0, 1);
        H(2, 0) = H(0, 2);
        H(2, 1) = H(1, 2);
        if (scored == 0) break;
        final_score = sum_e / static_cast<double>(scored);
        final_ratio = static_cast<double>(scored) / static_cast<double>(n);
        H_raw = H;
        const double tr = H.trace();
        if (!(tr > 1e-12)) break;
        const Eigen::Matrix3d Hd = H + Eigen::Matrix3d::Identity() * (1e-6 * tr / 3.0 + 1e-12);
        const Eigen::Vector3d delta = Hd.ldlt().solve(g);
        if (!delta.allFinite()) break;
        double dxs = -delta[0], dys = -delta[1], dyaws = -delta[2];
        const double dt = std::hypot(dxs, dys);
        if (dt > cfg_.step_max_trans) {
            dxs *= cfg_.step_max_trans / dt;
            dys *= cfg_.step_max_trans / dt;
        }
        if (std::fabs(dyaws) > cfg_.step_max_yaw) {
            dyaws = std::copysign(cfg_.step_max_yaw, dyaws);
        }
        x += dxs;
        y += dys;
        yaw = wrapPi(yaw + dyaws);
        if (std::hypot(dxs, dys) < cfg_.stop_trans && std::fabs(dyaws) < cfg_.stop_yaw) {
            converged = true;
            break;
        }
    }

    // ---- 接受判据 ----
    const double dxy = std::hypot(x - prior_x, y - prior_y);
    const double dyaw_corr = std::fabs(wrapPi(yaw - prior_yaw));
    const double lim_trans = reloc_ ? cfg_.reloc_max_correction_trans : cfg_.max_correction_trans;
    const double lim_yaw = reloc_ ? cfg_.reloc_max_correction_yaw : cfg_.max_correction_yaw;
    const bool accepted = converged && final_ratio >= cfg_.min_scored_ratio &&
                          final_score >= cfg_.min_score &&
                          dxy <= lim_trans && dyaw_corr <= lim_yaw;
    if (!accepted) {
        est_ = AmclEstimate();
        est_.x = prior_x;
        est_.y = prior_y;
        est_.yaw = prior_yaw;
        est_.valid = false;
        prev_x_ = prior_x;
        prev_y_ = prior_y;
        prev_yaw_ = prior_yaw;
        reloc_stable_count_ = 0;   // 被拒绝的帧打断稳定计数 (E08: 旧实现提前返回, 计数留着)
        return false;
    }

    // ---- 协方差: cov = cov_scale * H^-1 (H 加相对阻尼后求逆; 不可观方向自然很大), 再夹到上下限 ----
    double cov_xx = 0.0, cov_xy = 0.0, cov_yy = 0.0, cov_yaw = 0.0;
    {
        const double tr = H_raw.trace();
        Eigen::Matrix3d Hd = H_raw + Eigen::Matrix3d::Identity() * (1e-4 * std::max(tr, 1e-12) / 3.0 + 1e-12);
        const Eigen::Matrix3d Cov = Hd.ldlt().solve(Eigen::Matrix3d::Identity());
        if (Cov.allFinite()) {
            cov_xx = Cov(0, 0) * cfg_.cov_scale;
            cov_xy = Cov(0, 1) * cfg_.cov_scale;
            cov_yy = Cov(1, 1) * cfg_.cov_scale;
            cov_yaw = Cov(2, 2) * cfg_.cov_scale;
        }
        const double min_xy = cfg_.min_sigma_xy * cfg_.min_sigma_xy;
        const double max_xy = cfg_.max_sigma_xy * cfg_.max_sigma_xy;
        const double min_yaw = cfg_.min_sigma_yaw * cfg_.min_sigma_yaw;
        const double max_yaw = cfg_.max_sigma_yaw * cfg_.max_sigma_yaw;
        cov_xx = std::min(max_xy, std::max(min_xy, cov_xx));
        cov_yy = std::min(max_xy, std::max(min_xy, cov_yy));
        cov_yaw = std::min(max_yaw, std::max(min_yaw, cov_yaw));
        const double cap = 0.95 * std::sqrt(cov_xx * cov_yy);
        cov_xy = std::min(cap, std::max(-cap, cov_xy));
    }

    // ---- 重定位态: 连续稳定帧后退出 ----
    // 稳定 = 本帧修正量 (相对同期里程计预测的先验) 足够小, 且响应/有效覆盖达标.
    // 不比较相邻两帧的最终位姿: 车在行驶时帧间位姿本来就在变 (0.35m/s@10Hz = 3.5cm > 2cm),
    // 旧判据下完全跟准也永远退不出重定位态, 1m 的宽松修正上限一直保留 (E08).
    ++reloc_frames_;
    if (reloc_) {
        const bool stable = dxy < cfg_.reloc_stable_trans && dyaw_corr < cfg_.reloc_stable_yaw &&
                            final_score >= cfg_.reloc_stable_min_score &&
                            final_ratio >= cfg_.min_scored_ratio;
        if (stable) {
            if (++reloc_stable_count_ >= cfg_.reloc_stable_frames) reloc_ = false;
        } else {
            reloc_stable_count_ = 0;
        }
        // 搜索期上限: 一直不稳定也必须退出, 不能无限保持宽松修正.
        if (reloc_ && reloc_frames_ >= cfg_.reloc_max_frames) reloc_ = false;
        if (!reloc_) reloc_stable_count_ = 0;
    }
    if (stamp > 0.0) {
        reloc_last_stamp_ = stamp;
        reloc_have_stamp_ = true;
    }
    prev_x_ = x;
    prev_y_ = y;
    prev_yaw_ = yaw;

    AmclEstimate e;
    e.valid = true;
    e.x = x;
    e.y = y;
    e.yaw = yaw;
    e.cov_xx = cov_xx;
    e.cov_xy = cov_xy;
    e.cov_yy = cov_yy;
    e.cov_yaw = cov_yaw;
    e.cluster_cov_xx = cov_xx;
    e.cluster_cov_xy = cov_xy;
    e.cluster_cov_yy = cov_yy;
    e.cluster_cov_yaw = cov_yaw;
    e.cluster_weight = 1.0;              // 收敛 = 单一解 (NDT 没有多峰概念)
    e.particles = 0;
    e.n_effective = 0.0;
    e.avg_likelihood = final_score;      // 平均 NDT 响应 (0~1)
    e.explained = explainedAt(x, y, yaw, pts_base, sensor_x, sensor_y);
    // 候选峰差 (E09): 把同一份扫描放到旋转 90°/180° 的别名位姿上, 看地图还能解释多少.
    // 近方形轿厢里别名同样贴合 -> peak_margin≈0: 这个解只能用于局部跟踪, 不能当楼层重锚的锚点.
    // (协方差反映不了这种多解 —— 局部解很尖锐, 协方差照样很小.)
    {
        double alt = 0.0;
        for (double dyaw : {0.5 * kPi, -0.5 * kPi, kPi}) {
            alt = std::max(alt, explainedAt(x, y, wrapPi(yaw + dyaw), pts_base, sensor_x, sensor_y));
        }
        e.peak_margin = (e.explained > 1e-9) ? std::max(0.0, std::min(1.0, (e.explained - alt) / e.explained))
                                             : 0.0;
    }
    est_ = e;
    return true;
}

double Ndt2dLocalizer::explainedAt(double x, double y, double yaw,
                                   const std::vector<PlanarPoint> & pts_base,
                                   double sensor_x, double sensor_y) const
{
    const int n = static_cast<int>(pts_base.size());
    if (n == 0 || !exp_map_.ready()) return 0.0;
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
        const double d = exp_map_.distanceAt(ex, ey);
        double pz = cfg_.laser_z_hit * std::exp(-(d * d) / denom) + z_rand_mult;
        if (exp_map_.rayPassesThroughObstacle(ox, oy, ex, ey, 0.10)) pz = z_rand_mult;
        pz_sum += pz * pz * pz;
    }
    const double pz_max = cfg_.laser_z_hit + z_rand_mult;
    const double max_likelihood = 1.0 + static_cast<double>(beams) * pz_max * pz_max * pz_max;
    if (!(max_likelihood > 1.0) || !std::isfinite(pz_sum)) return 0.0;
    return std::max(0.0, std::min(1.0, pz_sum / max_likelihood));
}

}  // namespace rosiwit_slam
