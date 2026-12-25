// src/algorithms/localization/corridor_relock.cpp
#include "algorithms/localization/corridor_relock.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "algorithms/localization/axis_search.h"

namespace rosiwit_slam {

namespace {

inline double normAngle(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

inline int64_t cellKey(int32_t ix, int32_t iy) {
    return corridorRelockCellKey(ix, iy);
}

}  // namespace

CorridorRelockGeometry decomposeCorridorRelock(const PoseStamped& guess,
                                               const PoseStamped& refined,
                                               const Eigen::Vector3d& weak_dir) {
    CorridorRelockGeometry g;
    Eigen::Vector3d weak = weak_dir;
    if (!weak.allFinite() || weak.head<2>().norm() < 1e-6) weak = Eigen::Vector3d::UnitX();
    weak.normalize();
    const Eigen::Vector3d dp = refined.trans - guess.trans;
    g.along = dp.dot(weak);
    const Eigen::Vector3d perp = dp - g.along * weak;
    g.lateral = perp.head<2>().norm();
    g.vertical = std::fabs(dp.z());
    const Eigen::Matrix3d R = refined.rot * guess.rot.transpose();
    g.yaw_deg = std::atan2(R(1, 0), R(0, 0)) * 180.0 / M_PI;
    const Eigen::Matrix3d Rz =
        Eigen::AngleAxisd(g.yaw_deg * M_PI / 180.0, Eigen::Vector3d::UnitZ())
            .toRotationMatrix();
    const double c = std::max(-1.0, std::min(1.0, ((Rz.transpose() * R).trace() - 1.0) * 0.5));
    g.tilt_deg = std::acos(c) * 180.0 / M_PI;
    g.valid = std::isfinite(g.along) && std::isfinite(g.lateral) &&
              std::isfinite(g.vertical) && std::isfinite(g.yaw_deg) &&
              std::isfinite(g.tilt_deg);
    return g;
}

bool corridorRelockGeometryOk(const CorridorRelockGeometry& g,
                              const CorridorRelockConfig& cfg) {
    if (!g.valid) return false;
    if (std::fabs(g.along) > cfg.radius_m + 0.5) return false;
    if (std::fabs(g.yaw_deg) > cfg.max_yaw_deg) return false;
    if (g.lateral > cfg.max_lateral_m) return false;
    if (g.vertical > cfg.max_vertical_m) return false;
    if (g.tilt_deg > cfg.max_tilt_deg) return false;
    return true;
}

namespace {

/// 猜测位姿附近的工作图 2D 占据栅格 (高度带内, 每格至少一个点)。
class OccupancyGrid {
public:
    OccupancyGrid(const CloudType::Ptr& target, const Eigen::Vector3d& center, double cell,
                  double z_half, double half_extent) {
        m_cell = std::max(0.05, cell);
        if (!target || target->empty()) return;
        const double zmin = center.z() - z_half;
        const double zmax = center.z() + z_half;
        const double half2 = half_extent * half_extent;
        m_cells.reserve(target->size() / 4 + 16);
        for (const auto& p : target->points) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            if (p.z < zmin || p.z > zmax) continue;
            const double dx = p.x - center.x();
            const double dy = p.y - center.y();
            if (dx * dx + dy * dy > half2) continue;
            const int32_t ix = static_cast<int32_t>(std::floor(dx / m_cell));
            const int32_t iy = static_cast<int32_t>(std::floor(dy / m_cell));
            m_cells.emplace(cellKey(ix, iy), 1);
        }
    }

    bool empty() const { return m_cells.empty(); }

    /// 命中 = 该格或相邻格被占据 (容忍栅格离散化误差)。
    bool hit(double dx, double dy) const {
        const int32_t ix = static_cast<int32_t>(std::floor(dx / m_cell));
        const int32_t iy = static_cast<int32_t>(std::floor(dy / m_cell));
        for (int ox = -1; ox <= 1; ++ox) {
            for (int oy = -1; oy <= 1; ++oy) {
                if (m_cells.find(cellKey(ix + ox, iy + oy)) != m_cells.end()) return true;
            }
        }
        return false;
    }

private:
    double m_cell = 0.3;
    std::unordered_map<int64_t, uint8_t> m_cells;
};

}  // namespace

CorridorRelockWorker::CorridorRelockWorker(std::unique_ptr<IScanMatcher> matcher,
                                           const ScanMatcherConfig& matcher_cfg,
                                           const CorridorRelockConfig& cfg)
    : m_matcher(std::move(matcher)), m_cfg(cfg) {
    if (m_matcher) m_matcher->configure(matcher_cfg);
}

CorridorRelockWorker::~CorridorRelockWorker() { stop(); }

void CorridorRelockWorker::start() {
    std::lock_guard<std::mutex> lk(m_mu);
    if (m_thread.joinable()) return;
    m_stop = false;
    m_thread = std::thread(&CorridorRelockWorker::run, this);
}

void CorridorRelockWorker::stop() {
    {
        std::lock_guard<std::mutex> lk(m_mu);
        m_stop = true;
    }
    m_cv.notify_all();
    if (m_thread.joinable()) m_thread.join();
}

bool CorridorRelockWorker::submit(CorridorRelockJob job) {
    std::lock_guard<std::mutex> lk(m_mu);
    if (m_stop || m_have_pending || m_processing) return false;
    if (!job.scan || job.scan->empty() || !job.target || job.target->empty()) return false;
    m_pending = std::move(job);
    m_have_pending = true;
    m_cv.notify_one();
    return true;
}

bool CorridorRelockWorker::take(CorridorRelockResult& out) {
    std::lock_guard<std::mutex> lk(m_mu);
    if (!m_have_result) return false;
    out = m_result;
    m_have_result = false;
    return true;
}

void CorridorRelockWorker::cancel() {
    std::lock_guard<std::mutex> lk(m_mu);
    m_have_pending = false;
    m_have_result = false;
}

bool CorridorRelockWorker::busy() const {
    std::lock_guard<std::mutex> lk(m_mu);
    return m_have_pending || m_processing;
}

void CorridorRelockWorker::run() {
    for (;;) {
        CorridorRelockJob job;
        {
            std::unique_lock<std::mutex> lk(m_mu);
            m_cv.wait(lk, [&] { return m_stop || m_have_pending; });
            if (m_stop) return;
            job = std::move(m_pending);
            m_have_pending = false;
            m_processing = true;
        }
        CorridorRelockResult res = process(job);
        {
            std::lock_guard<std::mutex> lk(m_mu);
            m_processing = false;
            // 只保留最新一个结果 (跟踪线程来不及取时, 旧结果没有意义)。
            m_result = res;
            m_have_result = true;
        }
    }
}

CorridorRelockResult CorridorRelockWorker::process(const CorridorRelockJob& job) {
    CorridorRelockResult out;
    out.fitness_now = job.fitness_now;
    out.stamp = job.stamp;
    out.generation = job.generation;
    out.corridor_epoch = job.corridor_epoch;
    out.pose_version = job.pose_version;
    out.weak_dir = job.weak_dir;
    if (!m_matcher || !job.scan || job.scan->empty() || !job.target || job.target->empty()) {
        return out;
    }

    Eigen::Vector2d weak(job.weak_dir.x(), job.weak_dir.y());
    if (weak.norm() < 1e-6) weak = Eigen::Vector2d(1.0, 0.0);
    weak.normalize();
    const Eigen::Vector3d weak3(weak.x(), weak.y(), 0.0);

    // ---- 1) 工作图 → 2D 占据栅格 (以 guess 为中心裁一块) ----
    OccupancyGrid grid(job.target, job.guess.trans, m_cfg.cell_m, m_cfg.z_half_m,
                       m_cfg.radius_m + 10.0);
    if (grid.empty()) return out;

    // ---- 2) 扫描点预先转到 guess 姿态 (旋转后加 offset/yaw 即可) ----
    const Eigen::Matrix3d R_g = job.guess.rot;
    const Eigen::Vector3d t_g = job.guess.trans;
    std::vector<Eigen::Vector3d> pts;
    const size_t total = job.scan->size();
    const size_t stride = std::max<size_t>(
        1, total / static_cast<size_t>(std::max(50, m_cfg.max_scan_pts)));
    pts.reserve(total / stride + 1);
    for (size_t i = 0; i < total; i += stride) {
        const auto& p = job.scan->points[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        pts.push_back(R_g * Eigen::Vector3d(p.x, p.y, p.z));
    }
    if (pts.size() < 30) return out;

    // ---- 3) 1D 打分: 候选位姿 = 绕雷达原点转 yaw, 再沿弱轴平移 ----
    AxisSearchSpec spec;
    spec.radius = m_cfg.radius_m;
    spec.step = m_cfg.step_m;
    spec.yaw_half_deg = m_cfg.yaw_deg;
    spec.yaw_step_deg = std::max(1.0, m_cfg.yaw_deg);
    spec.keep = std::max(1, m_cfg.candidates);
    spec.min_margin = 1.2;
    spec.min_score = 0.15;   // 粗筛只做"能不能明显更好"的筛选, 精配用真实 fitness

    auto score = [&](double offset, double yaw_deg) -> double {
        const double a = yaw_deg * M_PI / 180.0;
        const double ca = std::cos(a), sa = std::sin(a);
        const Eigen::Vector2d d = offset * weak;
        int hits = 0;
        for (const auto& wp : pts) {
            const double x = ca * wp.x() - sa * wp.y() + t_g.x() + d.x();
            const double y = sa * wp.x() + ca * wp.y() + t_g.y() + d.y();
            if (grid.hit(x - t_g.x(), y - t_g.y())) ++hits;
        }
        return static_cast<double>(hits) / static_cast<double>(pts.size());
    };

    const AxisSearchResult sel = selectAxisCandidates(spec, score);
    if (sel.cands.empty()) return out;
    out.peak_ok = sel.peak_ok;
    if (!sel.peak_ok) return out;   // 平坦或双峰: 不猜

    // ---- 4) 前 K 个候选做完整 GICP 精配 ----
    m_matcher->setTarget(job.target);
    MatchResult best;
    bool have_best = false;
    for (const auto& c : sel.cands) {
        const double a = c.yaw_deg * M_PI / 180.0;
        const Eigen::Matrix3d Rz = Eigen::AngleAxisd(a, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        PoseStamped guess_c = job.guess;
        guess_c.rot = Rz * job.guess.rot;
        guess_c.trans = t_g + c.offset * weak3;
        MatchResult r;
        if (!m_matcher->match(job.scan, guess_c, r)) continue;
        if (!r.converged) continue;
        if (!have_best || r.fitness > best.fitness) {
            best = r;
            have_best = true;
        }
    }
    if (!have_best) return out;

    out.ok = true;
    out.fitness_refined = best.fitness;
    out.R_corr = best.pose.rot * job.guess.rot.transpose();
    out.t_corr = best.pose.trans - out.R_corr * job.guess.trans;
    const CorridorRelockGeometry geom =
        decomposeCorridorRelock(job.guess, best.pose, weak3);
    out.offset_along = geom.along;
    out.offset_lateral = geom.lateral;
    out.offset_vertical = geom.vertical;
    out.tilt_deg = geom.tilt_deg;
    out.yaw_deg = geom.yaw_deg;
    out.weak_dir = weak3;
    return out;
}

}  // namespace rosiwit_slam
