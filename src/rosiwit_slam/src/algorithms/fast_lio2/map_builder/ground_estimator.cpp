#include "ground_estimator.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace {
constexpr int kSectors = 36;                // 方位扇区数 (10° 一个)
constexpr double kLowMargin = 0.04;         // 每个扇区只取最低的 4 cm
constexpr int kMinSectorPoints = 5;         // 扇区里至少这么多候选点才参与
constexpr double kInlierThresh = 0.03;      // 内点迭代阈值 (m)
constexpr int kInlierIters = 6;
constexpr int kMinInliers = 50;
constexpr int kMinSectorsWithInliers = 6;   // 内点至少覆盖 6 个扇区 (60°)
constexpr double kMaxRms = 0.02;            // 内点 rms 上限 (m)
constexpr double kMinNormalZ = 0.866;       // 法向与竖直夹角不超过 30°
constexpr double kMinAspect = 0.05;         // 内点分布不能是一条线: 次小/最大特征值 >= 0.05
constexpr double kInitBand = 0.10;          // 初值只取比最低点高 10 cm 以内的点 (地面是脚下的最低面)
constexpr double kBelowMargin = 0.10;       // "最低层"里的点在拟合平面下方超过它, 说明这不是最低的面
constexpr int kMaxBelow = 20;               // 允许的下方点个数 (少量噪声) 与 2% 比例, 两者都超过才判无效
}  // namespace

bool GroundEstimator::estimate(const CloudType::Ptr &cloud, const M3D &r_wl, const V3D &t_wl, const V3D &t_imu,
                               const Config &cfg, Result &out) const
{
    out = Result();
    if (!cloud || cloud->size() < 50) { out.why = "no-cloud"; return false; }
    const double rmin = cfg.ground_min_range;
    const double rmax = cfg.ground_max_range;
    const double min_depress = std::sin(2.0 * M_PI / 180.0);   // 至少低于水平面 2°

    // 1) 候选点: 距离窗内、在地平线以下, 用 IMU 原点作原点表示 (世界系, 重力对齐)
    std::vector<V3D, Eigen::aligned_allocator<V3D>> cand;
    cand.reserve(cloud->size() / 2);
    std::vector<int> sector_of;
    sector_of.reserve(cloud->size() / 2);
    std::vector<int> cnt(kSectors, 0);
    std::vector<double> zmin(kSectors, std::numeric_limits<double>::infinity());
    for (const PointType &p : cloud->points)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const V3D pw = r_wl * V3D(p.x, p.y, p.z) + t_wl;
        const V3D d = pw - t_imu;
        const double r = d.norm();
        if (r < rmin || r > rmax || d.z() > -min_depress * r) continue;
        const double az = std::atan2(d.y(), d.x());
        int s = static_cast<int>((az + M_PI) / (2.0 * M_PI / kSectors));
        s = std::min(std::max(s, 0), kSectors - 1);
        cand.push_back(d);
        sector_of.push_back(s);
        ++cnt[s];
        if (d.z() < zmin[s]) zmin[s] = d.z();
    }
    if (cand.size() < static_cast<size_t>(kMinInliers)) { out.why = "few-candidates"; return false; }

    // 2) 每个扇区取最低的一层
    std::vector<V3D, Eigen::aligned_allocator<V3D>> low;
    std::vector<int> low_sector;
    for (size_t i = 0; i < cand.size(); ++i)
    {
        const int s = sector_of[i];
        if (cnt[s] < kMinSectorPoints) continue;
        if (cand[i].z() < zmin[s] + kLowMargin)
        {
            low.push_back(cand[i]);
            low_sector.push_back(s);
        }
    }
    out.n_inliers = static_cast<int>(low.size());
    if (low.size() < static_cast<size_t>(kMinInliers)) { out.why = "few-low"; return false; }

    // 3) 初值取自"最低的一层": 比最低点高 10 cm 以内的点. 地面是脚下的最低面, 车体、货物、行人都在它
    //    之上. 窄通道里地面只在正前方远处看得见、车体顶面又密又大时, 全部"最低层"点的 PCA 会被车体
    //    带跑 (实车日志里约 9% 的帧把 0.27 m 高的车体当地面); 按"最低 20%"取也不行 —— 地面点太少时
    //    车体会被卷进初值. 最低层里的点要是凑不出一张面, 这一帧就没有地面.
    std::vector<char> inlier(low.size(), 0);
    V3D mean = V3D::Zero();
    V3D normal = V3D::UnitZ();
    int n_in = 0;
    double lam_mid = 0.0, lam_max = 0.0;

    auto refine_from = [&](const std::vector<char> &init, V3D &mean_out, V3D &normal_out, int &n_in_out,
                           double &lam_mid_out, double &lam_max_out) -> bool {
        inlier = init;
        for (int iter = 0; iter <= kInlierIters; ++iter)
        {
            mean_out.setZero();
            int n = 0;
            for (size_t i = 0; i < low.size(); ++i)
                if (inlier[i]) { mean_out += low[i]; ++n; }
            if (n < kMinInliers) return false;
            mean_out /= static_cast<double>(n);
            Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
            for (size_t i = 0; i < low.size(); ++i)
                if (inlier[i]) { const V3D d = low[i] - mean_out; cov += d * d.transpose(); }
            cov /= static_cast<double>(n);
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
            if (es.info() != Eigen::Success) return false;
            lam_mid_out = es.eigenvalues()(1);
            lam_max_out = es.eigenvalues()(2);
            normal_out = es.eigenvectors().col(0).normalized();
            if (normal_out.z() < 0.0) normal_out = -normal_out;
            n_in_out = n;
            if (iter == kInlierIters) break;
            int n_in = 0;
            for (size_t i = 0; i < low.size(); ++i)
            {
                inlier[i] = (std::fabs(normal_out.dot(low[i] - mean_out)) < kInlierThresh) ? 1 : 0;
                n_in += inlier[i];
            }
            if (n_in < kMinInliers) return false;
        }
        return true;
    };

    std::vector<char> lowest(low.size(), 0);
    {
        const double zmin_all = std::min_element(low.begin(), low.end(),
                                                 [](const V3D &a, const V3D &b) { return a.z() < b.z(); })->z();
        for (size_t i = 0; i < low.size(); ++i) lowest[i] = (low[i].z() < zmin_all + kInitBand) ? 1 : 0;
    }
    if (!refine_from(lowest, mean, normal, n_in, lam_mid, lam_max)) { out.why = "few-inliers"; return false; }

    // 4) 统计内点、rms、扇区覆盖; 并确认拟合出的是最低的面: "最低层"里还有成片点在它下方 10 cm 以上
    //    (比如只看得见一小块更低的地坪) 时, 这张平面不代表脚下的地面.
    double sum2 = 0.0;
    n_in = 0;
    int below = 0;
    int sec_cnt[kSectors] = {0};
    for (size_t i = 0; i < low.size(); ++i)
    {
        const double r = normal.dot(low[i] - mean);
        if (r < -kBelowMargin) ++below;
        if (!inlier[i]) continue;
        sum2 += r * r;
        ++n_in;
        ++sec_cnt[low_sector[i]];
    }
    int n_sec = 0;
    for (int s = 0; s < kSectors; ++s)
        if (sec_cnt[s] > 0) ++n_sec;
    out.n_inliers = n_in;
    out.n_sectors = n_sec;
    out.rms = n_in > 0 ? std::sqrt(sum2 / static_cast<double>(n_in)) : -1.0;

    // 5) 有效性: 样本够、是一张面 (不是一条线)、够平、不陡、覆盖足够的方位、是最低的面
    if (n_in < kMinInliers) { out.why = "few-inliers"; return false; }
    if (lam_mid < kMinAspect * lam_max) { out.why = "degenerate"; return false; }
    if (out.rms > kMaxRms) { out.why = "rough"; return false; }
    if (normal.z() < kMinNormalZ) { out.why = "too-steep"; return false; }
    if (n_sec < kMinSectorsWithInliers) { out.why = "narrow"; return false; }
    if (below > kMaxBelow && below * 50 > static_cast<int>(low.size())) { out.why = "not-lowest"; return false; }

    // 6) 法向 (世界系, 朝上) 与 IMU 原点到地面的垂直距离: 点都相对 IMU 原点表示, 平面过 mean,
    //    距离 = -n·mean (与位姿平移无关). 离传感器太近的"平面"是车体自身, 不是地面.
    out.normal_w = normal;
    out.height = -normal.dot(mean);
    if (out.height < cfg.ground_min_height) { out.why = "too-high"; return false; }
    out.valid = true;
    out.why = "ok";
    return true;
}
