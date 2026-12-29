// src/algorithms/scan_context/batch_loop_refine.cpp
// 批量回环精化: 匹配 -> 按可观测方向建回环 -> 鲁棒位姿图. 设计说明见 batch_loop_refine.h.
#include "algorithms/scan_context/batch_loop_refine.h"
#include <ceres/ceres.h>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <map>
#include <sstream>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace rosiwit_slam {

namespace {

int batchThreads(int requested) {
#ifdef _OPENMP
    return requested > 0 ? std::min(requested, omp_get_num_procs()) : omp_get_max_threads();
#else
    (void)requested;
    return 1;
#endif
}

double wrapPi(double a) {
    while (a > M_PI) a -= 2 * M_PI;
    while (a < -M_PI) a += 2 * M_PI;
    return a;
}

void buildSubmap(const std::vector<BatchLoopKeyframe>& kfs, int c, int half, double fine_voxel,
                 ScanMatcher2D::Points& fine, ScanMatcher2D::Points& coarse,
                 const std::vector<double>* poses = nullptr) {
    // 复核优化后对齐率时，子图内部各帧也必须按待验轨迹拼接。
    const auto x = [&](int i) { return poses ? (*poses)[3*i] : kfs[i].x; };
    const auto y = [&](int i) { return poses ? (*poses)[3*i+1] : kfs[i].y; };
    const auto yaw = [&](int i) { return poses ? (*poses)[3*i+2] : kfs[i].yaw; };
    const double cc = std::cos(yaw(c)), sc = std::sin(yaw(c));
    const int lo = std::max(0, c - half), hi = std::min((int)kfs.size() - 1, c + half);
    for (int i = lo; i <= hi; ++i) {
        const BatchLoopKeyframe& r = kfs[i];
        if (r.fine.x.empty()) continue;
        const double dx = x(i) - x(c), dy = y(i) - y(c);
        const double ox = cc * dx + sc * dy, oy = -sc * dx + cc * dy;
        ScanMatcher2D::appendTransformed(fine.x, fine.y, r.fine.x, r.fine.y, wrapPi(yaw(i) - yaw(c)), ox, oy);
        if (!poses) ScanMatcher2D::appendTransformed(coarse.x, coarse.y, r.coarse.x, r.coarse.y, wrapPi(yaw(i) - yaw(c)), ox, oy);
    }
    ScanMatcher2D::decimate(fine.x, fine.y, fine_voxel);
    if (!poses) ScanMatcher2D::decimate(coarse.x, coarse.y, 0.20);
}

// 2D 相对位姿残差 (高斯, 无鲁棒核): pred = R(-yaw_a)(p_b - p_a), dyaw = yaw_b - yaw_a - meas
struct Rel2D {
    Rel2D(double dx, double dy, double dyaw, double wxx, double wxy, double wyy, double wyaw)
        : dx_(dx), dy_(dy), dyaw_(dyaw), wxx_(wxx), wxy_(wxy), wyy_(wyy), wyaw_(wyaw) {}
    template <typename T>
    bool operator()(const T* const a, const T* const b, T* r) const {
        const T c = ceres::cos(a[2]), s = ceres::sin(a[2]);
        const T ex = c * (b[0] - a[0]) + s * (b[1] - a[1]) - T(dx_);
        const T ey = -s * (b[0] - a[0]) + c * (b[1] - a[1]) - T(dy_);
        T d = b[2] - a[2] - T(dyaw_);
        d = d - T(2.0 * M_PI) * ceres::floor((d + T(M_PI)) / T(2.0 * M_PI));
        r[0] = T(wxx_) * ex + T(wxy_) * ey;
        r[1] = T(wxy_) * ex + T(wyy_) * ey;
        r[2] = d * T(wyaw_);
        return true;
    }
    double dx_, dy_, dyaw_, wxx_, wxy_, wyy_, wyaw_;
};

void loopResidual(BatchLoop& l, const std::vector<double>& p) {
    const double ax = p[l.j * 3], ay = p[l.j * 3 + 1], ath = p[l.j * 3 + 2];
    const double bx = p[l.i * 3], by = p[l.i * 3 + 1], bth = p[l.i * 3 + 2];
    const double c = std::cos(ath), s = std::sin(ath);
    l.ex = c * (bx - ax) + s * (by - ay) - l.tx;
    l.ey = -s * (bx - ax) + c * (by - ay) - l.ty;
    l.eth = wrapPi(bth - ath - l.tyaw);
    const double rx = l.w_xx * l.ex + l.w_xy * l.ey, ry = l.w_xy * l.ex + l.w_yy * l.ey, rz = l.eth * l.w_yaw;
    l.resid = std::sqrt(rx * rx + ry * ry + rz * rz);
}

}  // namespace

namespace {

// 远距子图: 中心帧前后各 half 帧的远距点, 拼到中心帧水平机体系
void buildFarSubmap(const std::vector<BatchLoopKeyframe>& kfs, int c, int half,
                    ScanMatcher2D::Points& fine, ScanMatcher2D::Points& coarse) {
    const BatchLoopKeyframe& k = kfs[c];
    const double cc = std::cos(k.yaw), sc = std::sin(k.yaw);
    const int lo = std::max(0, c - half), hi = std::min((int)kfs.size() - 1, c + half);
    for (int i = lo; i <= hi; ++i) {
        const BatchLoopKeyframe& r = kfs[i];
        if (r.far.x.empty()) continue;
        const double dx = r.x - k.x, dy = r.y - k.y;
        const double ox = cc * dx + sc * dy, oy = -sc * dx + cc * dy;
        ScanMatcher2D::appendTransformed(fine.x, fine.y, r.far.x, r.far.y, wrapPi(r.yaw - k.yaw), ox, oy);
    }
    ScanMatcher2D::decimate(fine.x, fine.y, 0.30);
    coarse = fine;
    ScanMatcher2D::decimate(coarse.x, coarse.y, 0.60);
}

}  // namespace

void BatchLoopRefine::match(const std::vector<BatchLoopKeyframe>& kfs, const BatchLoopParams& p,
                            std::vector<BatchMatchRecord>& out) {
    out.clear();
    const int n = (int)kfs.size();
    // 远距匹配按对判断 (有的帧可能没有远距点); 只要配置了 far_radius 就准备远距子图
    const bool want_far = p.far_radius > 0.0 && p.far_radius > p.radius;
    const double radius = want_far ? p.far_radius : p.radius;
    if (!(radius > 0.) || !std::isfinite(radius) || n < 2) return;
    const int gap = std::max(1, p.gap), stride = std::max(1, p.stride);
    const auto t_start = std::chrono::steady_clock::now();
    // 按半径分桶，只查相邻九格。保持 (i,j) 顺序，保证时间预算下结果可复现。
    std::map<std::pair<double, double>, std::vector<int>> cells;
    std::vector<std::pair<int, int>> pairs;
    std::vector<unsigned char> needed(n);
    std::vector<int> neighbors;
    for (int i = 0; i < n; i += stride) {
        const auto& k = kfs[i];
        if (!std::isfinite(k.x) || !std::isfinite(k.y)) return;
        const double cx = std::floor(k.x / radius), cy = std::floor(k.y / radius);
        neighbors.clear();
        for (int u = -1; u <= 1; ++u) for (int v = -1; v <= 1; ++v) {
            const auto it = cells.find({cx + u, cy + v});
            if (it == cells.end()) continue;
            for (int j : it->second) {
                if (i - j < gap) break;
                if (std::hypot(k.x - kfs[j].x, k.y - kfs[j].y) <= radius)
                    neighbors.push_back(j);
            }
        }
        std::sort(neighbors.begin(), neighbors.end());
        for (int j : neighbors) {
            pairs.emplace_back(i, j);
            needed[i] = needed[j] = 1;
        }
        cells[{cx, cy}].push_back(i);
    }
    if (pairs.empty()) return;
    std::vector<ScanMatcher2D::Points> sub_fine(n), sub_coarse(n);
#pragma omp parallel for schedule(dynamic, 4) num_threads(batchThreads(p.threads))
    for (int i = 0; i < n; ++i)
        if (needed[i]) buildSubmap(kfs, i, p.submap_half, p.submap_voxel, sub_fine[i], sub_coarse[i]);
    const bool have_far = want_far;
    std::vector<ScanMatcher2D::Points> far_fine, far_coarse;
    if (have_far) {
        far_fine.resize(n); far_coarse.resize(n);
#pragma omp parallel for schedule(dynamic, 4) num_threads(batchThreads(p.threads))
        for (int i = 0; i < n; ++i) if (needed[i]) buildFarSubmap(kfs, i, p.far_half, far_fine[i], far_coarse[i]);
    }
    // 初始化为无效记录 (-1): 时间预算耗尽后未匹配的配对在 buildLoops/alignedPairCount 里被跳过
    out.assign(pairs.size(), BatchMatchRecord{});
    for (auto& r : out) { r.i = -1; r.j = -1; }
    MatcherConfig2D mc;
    mc.t_max = p.t_max;
    mc.yaw_max_deg = p.yaw_max_deg;
    ScanMatcher2D matcher(mc);
    // 远距匹配器: 点稀 (0.3 m 抽稀), 内点容差 0.3 m, 可观测性探测位移放大到 0.8 m
    MatcherConfig2D fc;
    fc.t_max = p.far_t_max;
    fc.yaw_max_deg = p.far_yaw_max_deg;
    fc.t_step_coarse = 0.5;
    fc.t_step_fine = 0.10;
    fc.yaw_step_fine_deg = 0.5;
    fc.inlier_dist = 0.30;
    fc.cell = 0.60;
    fc.icp_iters = 20;
    fc.t_probe = 0.80;
    fc.amb_radius = 1.0;
    fc.amb_tight = 0.80;
    fc.obs_min_drop = p.far_obs_min_drop;
    ScanMatcher2D far_matcher(fc);
#pragma omp parallel for schedule(dynamic, 4) num_threads(batchThreads(p.threads))
    for (int q = 0; q < (int)pairs.size(); ++q) {
        if (p.time_budget_s > 0.0) {
            const double elapsed = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - t_start).count();
            if (elapsed > p.time_budget_s) continue;
        }
        const int i = pairs[q].first, j = pairs[q].second;
        BatchMatchRecord& rec = out[q];
        rec.i = i; rec.j = j;
        const double dx = kfs[i].x - kfs[j].x, dy = kfs[i].y - kfs[j].y;
        const double cc = std::cos(kfs[j].yaw), sc = std::sin(kfs[j].yaw);
        const double ox = cc * dx + sc * dy, oy = -sc * dx + cc * dy, oth = wrapPi(kfs[i].yaw - kfs[j].yaw);
        if (std::hypot(dx, dy) <= p.radius && sub_fine[i].x.size() >= 30 && sub_fine[j].x.size() >= 30) {
            rec.m = matcher.match(sub_fine[i], sub_coarse[i], sub_fine[j], ox, oy, oth);
            rec.near_done = true;
        }
        if (have_far && far_fine[i].x.size() >= 60 && far_fine[j].x.size() >= 60) {
            rec.mf = far_matcher.match(far_fine[i], far_coarse[i], far_fine[j], ox, oy, oth);
            rec.has_far = rec.mf.ok;
        }
    }
}

void BatchLoopRefine::buildLoops(const std::vector<BatchLoopKeyframe>& kfs, const BatchLoopParams& p,
                                 const std::vector<BatchMatchRecord>& recs, std::vector<BatchLoop>& loops,
                                 size_t stats[4], size_t* demoted_out, size_t* n_far_out) {
    loops.clear();
    for (int k = 0; k < 4; ++k) stats[k] = 0;
    struct Info { int i = 0, j = 0; double wx = 0, wy = 0; bool gain_only = false; double ox = 0, oy = 0; };
    std::vector<Info> info;
    // ---------- 远距回环: 只在很可信时建约束 ----------
    size_t n_far = 0, n_far_weak = 0;
    for (const BatchMatchRecord& rec : recs) {
        if (!rec.has_far) continue;
        const MatchResult2D& f = rec.mf;
        if (f.inlier_fwd < p.far_inlier_min || f.inlier_rev < p.far_inlier_min) continue;
        if (f.ambiguous || f.ambiguous_loose) continue;
        if (f.tight_drop < 2.0 * p.far_obs_min_drop || f.loose_drop < p.far_obs_min_drop) continue;
        const int i = rec.i, j = rec.j;
        const double dx = kfs[i].x - kfs[j].x, dy = kfs[i].y - kfs[j].y;
        const double cc = std::cos(kfs[j].yaw), sc = std::sin(kfs[j].yaw);
        const double ox = cc * dx + sc * dy, oy = -sc * dx + cc * dy, oth = wrapPi(kfs[i].yaw - kfs[j].yaw);
        const double utx = std::cos(f.tight_axis), uty = std::sin(f.tight_axis), ulx = -uty, uly = utx;
        BatchLoop l;
        l.i = i; l.j = j; l.m = f; l.far = true;
        l.corr_t = (f.tx - ox) * utx + (f.ty - oy) * uty;
        l.corr_l = (f.tx - ox) * ulx + (f.ty - oy) * uly;
        l.corr_yaw = wrapPi(f.yaw - oth);
        l.level_t = (f.tight_drop >= 2.0 * p.far_obs_min_drop + 0.2) ? 2 : 1;
        l.level_l = (f.loose_drop >= 2.0 * p.far_obs_min_drop + 0.2) ? 2 : 1;
        l.level_yaw = (f.yaw_sharp >= 0.30) ? 2 : ((f.yaw_sharp >= p.far_obs_min_drop) ? 1 : 0);
        Info in;
        in.i = i; in.j = j; in.ox = ox; in.oy = oy;
        info.push_back(in);
        loops.push_back(l);
        if (l.level_t == 1 || l.level_l == 1) ++n_far_weak;
        ++n_far;
    }
    const size_t n_far_loops = loops.size();
    // ---------- 近距回环 ----------
    for (const BatchMatchRecord& rec : recs) {
        if (!rec.near_done) continue;
        const MatchResult2D& m = rec.m;
        if (!m.ok) { ++stats[0]; continue; }
        if (m.inlier_fwd < p.inlier_min || m.inlier_rev < p.inlier_rev_min) { ++stats[1]; continue; }
        if (m.ambiguous) { ++stats[2]; continue; }
        const bool obs_t = m.tight_drop >= p.obs_min;
        // loose 轴: 0.3m 内有下降, 且 (米级尺度上有结构 或 纵向测量相对先验有足够增益), 且纵向 1m 外无相近的解
        const bool obs_l = m.loose_drop >= p.obs_min && !(p.loose_amb_check && m.ambiguous_loose) &&
                           (m.loose_far <= p.loose_far_max || m.loose_gain >= p.loose_gain_min);
        const bool obs_yaw = m.yaw_sharp >= p.obs_min;
        if (!obs_t && !obs_l && !obs_yaw) { ++stats[3]; continue; }
        // 里程计相对位姿 (j 的水平机体系)
        const int i = rec.i, j = rec.j;
        const double dx = kfs[i].x - kfs[j].x, dy = kfs[i].y - kfs[j].y;
        const double cc = std::cos(kfs[j].yaw), sc = std::sin(kfs[j].yaw);
        const double ox = cc * dx + sc * dy, oy = -sc * dx + cc * dy, oth = wrapPi(kfs[i].yaw - kfs[j].yaw);
        const double utx = std::cos(m.tight_axis), uty = std::sin(m.tight_axis), ulx = -uty, uly = utx;
        double c_t = (m.tx - ox) * utx + (m.ty - oy) * uty;
        double c_l = (m.tx - ox) * ulx + (m.ty - oy) * uly;
        BatchLoop l;
        l.i = i; l.j = j; l.m = m;
        if (obs_t) l.level_t = (m.tight_drop >= p.obs_strong) ? 2 : 1;
        if (obs_l) l.level_l = (m.loose_drop >= p.obs_strong && m.loose_far <= p.loose_far_max) ? 2 : 1;
        double dth = wrapPi(m.yaw - oth);
        if (obs_yaw) l.level_yaw = (m.yaw_sharp >= p.yaw_strong) ? 2 : 1;
        if (l.level_yaw == 0 && std::fabs(dth) > p.yaw_free_cap_deg * M_PI / 180.0) dth = 0.0;
        l.corr_t = c_t; l.corr_l = c_l; l.corr_yaw = dth;
        Info in;
        in.i = i; in.j = j; in.ox = ox; in.oy = oy;
        // 修正量换到世界系 (两帧之间 i 相对 j 的平移修正)
        in.wx = cc * (m.tx - ox) - sc * (m.ty - oy);
        in.wy = sc * (m.tx - ox) + cc * (m.ty - oy);
        // 只靠 "增益" 被接受的纵向测量 (稀疏结构, 单对的纵向极值可能跳到别的门洞): 需要邻域共识
        in.gain_only = obs_l && m.loose_far > p.loose_far_max;
        info.push_back(in);
        loops.push_back(l);
    }
    // 组装测量与权重 (level 0 = 修正量置 0, 用里程计, 近似不约束)
    auto assemble = [&](BatchLoop& l, const Info& in) {
        const double utx = std::cos(l.m.tight_axis), uty = std::sin(l.m.tight_axis), ulx = -uty, uly = utx;
        const double c_t = l.level_t > 0 ? l.corr_t : 0.0;
        const double c_l = l.level_l > 0 ? l.corr_l : 0.0;
        const double s_tight = l.far ? p.sigma_far : p.sigma_tight;
        const double s_weak = l.far ? p.sigma_far_weak : p.sigma_weak;
        const double st = l.level_t == 2 ? s_tight : (l.level_t == 1 ? s_weak : p.sigma_free);
        const double sl = l.level_l == 2 ? s_tight : (l.level_l == 1 ? s_weak : p.sigma_free);
        l.tx = in.ox + c_t * utx + c_l * ulx;
        l.ty = in.oy + c_t * uty + c_l * uly;
        l.tyaw = wrapPi(wrapPi(kfs[l.i].yaw - kfs[l.j].yaw) + l.corr_yaw);
        const double wt = 1.0 / st, wl = 1.0 / sl;
        l.w_xx = wt * utx * utx + wl * ulx * ulx;
        l.w_xy = wt * utx * uty + wl * ulx * uly;
        l.w_yy = wt * uty * uty + wl * uly * uly;
        double syaw;
        if (l.far) syaw = l.level_yaw == 2 ? p.sigma_far_yaw_deg : (l.level_yaw == 1 ? p.sigma_far_yaw_weak_deg : p.sigma_yaw_free_deg);
        else syaw = l.level_yaw == 2 ? p.sigma_yaw_deg : (l.level_yaw == 1 ? p.sigma_yaw_weak_deg : p.sigma_yaw_free_deg);
        l.w_yaw = 1.0 / (syaw * M_PI / 180.0);
    };
    // 邻域共识: 同两趟里相邻的配对 (i, j 各在窗口内) 必须给出同一个世界系修正量 (容差 loose_consist_m).
    // 纵向极值偶尔跳到别的门洞的那一对, 与周围都不一致 -> 退回不可观测 (用里程计).
    const int s2 = std::max(1, p.stride * p.stride);
    const int min_support = std::max(2, (p.loose_consensus_min + s2 - 1) / s2);
    size_t demoted = 0;
    for (size_t q = 0; q < loops.size(); ++q) {
        if (loops[q].far || !info[q].gain_only) continue;
        int support = 0;
        for (size_t r = n_far_loops; r < loops.size(); ++r) {
            if (r == q) continue;
            if (std::abs(info[r].i - info[q].i) > p.loose_consensus_win || std::abs(info[r].j - info[q].j) > p.loose_consensus_win) continue;
            if (std::hypot(info[r].wx - info[q].wx, info[r].wy - info[q].wy) < p.loose_consist_m) ++support;
        }
        if (support < min_support) { loops[q].level_l = 0; ++demoted; }
    }
    for (size_t q = 0; q < loops.size(); ++q) assemble(loops[q], info[q]);
    if (demoted_out) *demoted_out = demoted;
    if (n_far_out) *n_far_out = n_far;
}

std::string BatchLoopRefine::solve(const std::vector<BatchLoopKeyframe>& kfs, const BatchLoopParams& p,
                                   std::vector<BatchLoop>& loops, std::vector<double>& poses, bool* sane) {
    std::ostringstream log;
    const int n = (int)kfs.size();
    if (sane) *sane = false;
    poses.clear();
    if (!n || p.iters < 1 || !(p.odom_yaw_deg > 0.) || !(p.odom_sigma > 0.) ||
        !std::isfinite(p.drop_frac) || p.drop_frac < 0. || p.drop_frac > 1.)
        return "invalid batch graph parameters";
    for (const auto& l : loops)
        if (l.active && (l.i < 0 || l.i >= n || l.j < 0 || l.j >= n || l.i == l.j))
            return "invalid batch edge";
    poses.assign(3 * n, 0.0);
    for (int i = 0; i < n; ++i) { poses[3 * i] = kfs[i].x; poses[3 * i + 1] = kfs[i].y; poses[3 * i + 2] = kfs[i].yaw; }
    std::vector<double*> blocks(n);
    for (int i = 0; i < n; ++i) blocks[i] = &poses[3 * i];
    const double w_yaw_odom = 1.0 / (p.odom_yaw_deg * M_PI / 180.0);
    const double inv_s = 1.0 / p.odom_sigma;
    size_t n_active = loops.size();

    // 最后一轮仍剔除边时，再求解一次保留下来的图。验收轨迹必须与输出边集一致。
    for (int it = 0; it <= p.iters; ++it) {
        ceres::Problem problem;
        for (int i = 0; i < n; ++i) problem.AddParameterBlock(blocks[i], 3);
        problem.SetParameterBlockConstant(blocks[0]);
        for (int i = 1; i < n; ++i) {
            const double dx = kfs[i].x - kfs[i - 1].x, dy = kfs[i].y - kfs[i - 1].y;
            const double c = std::cos(kfs[i - 1].yaw), s = std::sin(kfs[i - 1].yaw);
            const double ox = c * dx + s * dy, oy = -s * dx + c * dy;
            problem.AddResidualBlock(new ceres::AutoDiffCostFunction<Rel2D, 3, 3, 3>(
                new Rel2D(ox, oy, wrapPi(kfs[i].yaw - kfs[i - 1].yaw), inv_s, 0.0, inv_s, w_yaw_odom)),
                nullptr, blocks[i - 1], blocks[i]);
        }
        for (const BatchLoop& l : loops)
            if (l.active)
                problem.AddResidualBlock(new ceres::AutoDiffCostFunction<Rel2D, 3, 3, 3>(
                    new Rel2D(l.tx, l.ty, l.tyaw, l.w_xx, l.w_xy, l.w_yy, l.w_yaw)), nullptr, blocks[l.j], blocks[l.i]);
        ceres::Solver::Options options;
        options.max_num_iterations = 200;
        options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
        options.function_tolerance = 1e-10;
        ceres::Solver::Summary summary;
        ceres::Solve(options, &problem, &summary);
        if (!summary.IsSolutionUsable() ||
            !std::all_of(poses.begin(), poses.end(), [](double x) { return std::isfinite(x); }))
            return "batch solve failed: " + summary.message;
        std::vector<BatchLoop*> act;
        for (BatchLoop& l : loops) if (l.active) { loopResidual(l, poses); act.push_back(&l); }
        std::sort(act.begin(), act.end(), [](const BatchLoop* a, const BatchLoop* b) { return a->resid > b->resid; });
        double s2 = 0;
        for (const BatchLoop* l : act) s2 += l->resid * l->resid;
        const size_t max_drop = std::max<size_t>(3, (size_t)(p.drop_frac * act.size()));
        size_t n_drop = 0;
        while (it < p.iters && n_drop < max_drop && n_drop < act.size() && act[n_drop]->resid > p.resid_thr) { act[n_drop]->active = false; ++n_drop; }
        log << "iter " << it << ": solver " << (summary.IsSolutionUsable() ? "ok" : "FAILED")
            << " (" << summary.iterations.size() << " it, cost " << summary.initial_cost << " -> " << summary.final_cost
            << "), active loops " << n_active << ", residual rms " << std::sqrt(s2 / std::max<size_t>(1, act.size()))
            << ", median " << (act.empty() ? 0.0 : act[act.size() / 2]->resid) << ", max " << (act.empty() ? 0.0 : act[0]->resid)
            << " (kf " << (act.empty() ? 0 : act[0]->j + 1) << "<->" << (act.empty() ? 0 : act[0]->i + 1) << "), dropped " << n_drop;
        for (size_t k = 0; k < n_drop; ++k) {
            const BatchLoop* l = act[k];
            log << "\n    drop kf " << l->j + 1 << "<->" << l->i + 1 << (l->far ? " [far]" : "") << " resid " << l->resid << " err ("
                << l->ex << ", " << l->ey << ", " << l->eth * 180.0 / M_PI << "deg) inlier " << l->m.inlier_fwd << "/"
                << l->m.inlier_rev << " drops " << l->m.tight_drop << "/" << l->m.loose_drop << "/" << l->m.yaw_sharp
                << " corr " << l->corr_t << "/" << l->corr_l << "/" << l->corr_yaw * 180.0 / M_PI;
        }
        log << "\n";
        n_active -= n_drop;
        if (n_drop == 0) break;
    }
    // 轨迹应变: 相邻关键帧的步长/航向增量相对里程计被改变了多少. 正常的精化把修正摊在整条轨迹上
    // (单步几厘米); 出现米级的单步改变说明有一段被撕开/带偏 (例如混进了发散的关键帧), 不能用.
    if (sane) {
        double max_ds = 0.0, max_dth = 0.0;
        for (int i = 1; i < n; ++i) {
            // 比较各自上一帧系下的位移向量。仅比较长度会漏掉等长侧滑或反向跳变。
            const int a = 3 * (i - 1);
            const double angle = poses[a + 2] - kfs[i - 1].yaw;
            const double dx = kfs[i].x - kfs[i - 1].x, dy = kfs[i].y - kfs[i - 1].y;
            const double ds = std::hypot(poses[a + 3] - poses[a] - (cos(angle)*dx - sin(angle)*dy),
                                         poses[a + 4] - poses[a + 1] - (sin(angle)*dx + cos(angle)*dy));
            double dth = wrapPi(poses[3 * i + 2] - poses[3 * (i - 1) + 2] - wrapPi(kfs[i].yaw - kfs[i - 1].yaw));
            max_ds = std::max(max_ds, std::fabs(ds));
            max_dth = std::max(max_dth, std::fabs(dth));
        }
        // 2026-12-18: 原门限 1.0m / 5deg 过松, 实测 0.80m/0.55deg 的批量精化
        // 通过了校验但地图纵向被压短 20+ 米. 正常精化把修正摊在整条轨迹上,
        // 单步只有几厘米, 收紧到 0.25m / 1deg; 超过说明有一段被撕开/带偏.
        *sane = max_ds <= 0.25 && max_dth <= 1.0 * M_PI / 180.0;
        log << "strain: max step-vector change " << max_ds << " m, max yaw-increment change "
            << max_dth * 180.0 / M_PI << " deg (limits 0.25m/1deg) -> "
            << (*sane ? "ok" : "NOT SANE, refine rejected") << "\n";
    }
    // 解后整体残差门限: 即使单步应变没超限, 大量约束仍互相矛盾 (中位数/rms 偏高)
    // 也会把轨迹整体压短/拉歪. 只在应变检查通过时再检查, 避免重复日志.
    if (sane && *sane) {
        std::vector<double> r;
        for (const BatchLoop& l : loops) if (l.active) r.push_back(l.resid);
        std::sort(r.begin(), r.end());
        double s2 = 0.0;
        for (double v : r) s2 += v * v;
        const double rms = r.empty() ? 0.0 : std::sqrt(s2 / r.size());
        const double med = r.empty() ? 0.0 : r[r.size() / 2];
        const bool ok = r.empty() || (med <= p.resid_median_max && rms <= p.resid_rms_max);
        log << "residual gate: active " << r.size() << ", median " << med << ", rms " << rms
            << " (limits " << p.resid_median_max << "/" << p.resid_rms_max << ") -> "
            << (ok ? "ok" : "NOT SANE, refine rejected") << "\n";
        if (!ok) *sane = false;
    }
    return log.str();
}

size_t BatchLoopRefine::alignedPairCount(const std::vector<BatchLoopKeyframe>& kfs, const BatchLoopParams& p,
                                         const std::vector<BatchMatchRecord>& recs, const std::vector<double>& poses) {
    const int n = (int)kfs.size();
    if (poses.size() != 3 * kfs.size()) return 0;
    std::vector<unsigned char> needed(n);
    for (const auto& r : recs)
        if ((r.near_done || r.has_far) && r.i >= 0 && r.j >= 0 && r.i < n && r.j < n)
            needed[r.i] = needed[r.j] = 1;
    std::vector<ScanMatcher2D::Points> sub_fine(n);
#pragma omp parallel for schedule(dynamic, 4) num_threads(batchThreads(p.threads))
    for (int i = 0; i < n; ++i) if (needed[i]) {
        ScanMatcher2D::Points unused;
        buildSubmap(kfs, i, p.submap_half, p.submap_voxel, sub_fine[i], unused, &poses);
    }
    const double inl = 0.10;
    size_t cnt = 0;
    for (const BatchMatchRecord& r : recs) {
        if (r.i < 0 || r.j < 0 || r.i >= n || r.j >= n) continue;
        if (!r.near_done && !r.has_far) continue;   // 时间预算跳过/未匹配的配对不参与统计
        if (sub_fine[r.i].size() < 30 || sub_fine[r.j].size() < 30) continue;
        const double yaw = wrapPi(poses[3 * r.i + 2] - poses[3 * r.j + 2]);
        const double c = std::cos(poses[3 * r.j + 2]), s = std::sin(poses[3 * r.j + 2]);
        const double dx = poses[3 * r.i] - poses[3 * r.j], dy = poses[3 * r.i + 1] - poses[3 * r.j + 1];
        const double tx = c * dx + s * dy, ty = -s * dx + c * dy;
        if (ScanMatcher2D::inlierFraction(sub_fine[r.i], sub_fine[r.j], yaw, tx, ty, inl) < p.inlier_min) continue;
        // 逆变换: p_src = R(-yaw) p_tgt - R(-yaw) t
        const double cw = std::cos(yaw), sw = std::sin(yaw);
        const double bx = -(cw * tx + sw * ty), by = -(-sw * tx + cw * ty);
        if (ScanMatcher2D::inlierFraction(sub_fine[r.j], sub_fine[r.i], -yaw, bx, by, inl) >= p.inlier_rev_min) ++cnt;
    }
    return cnt;
}

void BatchLoopRefine::loadParams(const YAML::Node& b, BatchLoopParams& p) {
    if (!b) return;
    if (b["loose_gain_min"]) p.loose_gain_min = b["loose_gain_min"].as<double>();
    if (b["loose_amb_check"]) p.loose_amb_check = b["loose_amb_check"].as<bool>();
    if (b["loose_consist_m"]) p.loose_consist_m = b["loose_consist_m"].as<double>();
    if (b["loose_consensus_min"]) p.loose_consensus_min = b["loose_consensus_min"].as<int>();
    if (b["loose_consensus_win"]) p.loose_consensus_win = b["loose_consensus_win"].as<int>();
    if (b["far_radius"]) p.far_radius = b["far_radius"].as<double>();
    if (b["far_half"]) p.far_half = b["far_half"].as<int>();
    if (b["far_t_max"]) p.far_t_max = b["far_t_max"].as<double>();
    if (b["far_inlier_min"]) p.far_inlier_min = b["far_inlier_min"].as<double>();
    if (b["far_gain_min"]) p.far_gain_min = b["far_gain_min"].as<double>();
    if (b["sigma_far"]) p.sigma_far = b["sigma_far"].as<double>();
    if (b["radius"]) p.radius = b["radius"].as<double>();
    if (b["gap"]) p.gap = b["gap"].as<int>();
    if (b["stride"]) p.stride = b["stride"].as<int>();
    if (b["time_budget_s"]) p.time_budget_s = b["time_budget_s"].as<double>();
    if (b["t_max"]) p.t_max = b["t_max"].as<double>();
    if (b["yaw_max_deg"]) p.yaw_max_deg = b["yaw_max_deg"].as<double>();
    if (b["submap_half"]) p.submap_half = b["submap_half"].as<int>();
    if (b["submap_voxel"]) p.submap_voxel = b["submap_voxel"].as<double>();
    if (b["dump_dir"]) p.dump_dir = b["dump_dir"].as<std::string>();
    if (b["threads"]) p.threads = b["threads"].as<int>();
    if (b["resid_thr"]) p.resid_thr = b["resid_thr"].as<double>();
    if (b["resid_median_max"]) p.resid_median_max = b["resid_median_max"].as<double>();
    if (b["resid_rms_max"]) p.resid_rms_max = b["resid_rms_max"].as<double>();
    if (b["drop_frac"]) p.drop_frac = b["drop_frac"].as<double>();
    if (b["iters"]) p.iters = b["iters"].as<int>();
    if (b["odom_sigma"]) p.odom_sigma = b["odom_sigma"].as<double>();
    if (b["odom_yaw_deg"]) p.odom_yaw_deg = b["odom_yaw_deg"].as<double>();
    if (b["inlier_min"]) p.inlier_min = b["inlier_min"].as<double>();
    if (b["inlier_rev_min"]) p.inlier_rev_min = b["inlier_rev_min"].as<double>();
    if (b["obs_min"]) p.obs_min = b["obs_min"].as<double>();
    if (b["obs_strong"]) p.obs_strong = b["obs_strong"].as<double>();
    if (b["loose_far_max"]) p.loose_far_max = b["loose_far_max"].as<double>();
    if (b["yaw_strong"]) p.yaw_strong = b["yaw_strong"].as<double>();
    if (b["sigma_tight"]) p.sigma_tight = b["sigma_tight"].as<double>();
    if (b["sigma_weak"]) p.sigma_weak = b["sigma_weak"].as<double>();
    if (b["sigma_free"]) p.sigma_free = b["sigma_free"].as<double>();
    if (b["sigma_yaw_deg"]) p.sigma_yaw_deg = b["sigma_yaw_deg"].as<double>();
    if (b["sigma_yaw_weak_deg"]) p.sigma_yaw_weak_deg = b["sigma_yaw_weak_deg"].as<double>();
    if (b["yaw_free_cap_deg"]) p.yaw_free_cap_deg = b["yaw_free_cap_deg"].as<double>();
}

}  // namespace rosiwit_slam
