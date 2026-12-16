// src/algorithms/scan_context/scan_matcher_2d.cpp
#include "algorithms/scan_context/scan_matcher_2d.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numeric>

namespace rosiwit_slam {

namespace {

// 目标点的均匀栅格 (CSR), 只做半径查询.
struct Grid {
    std::vector<float> gx, gy;
    std::vector<int> starts;
    int NX = 0, NY = 0;
    double x0 = 0.0, y0 = 0.0, c = 0.3;

    void build(const ScanMatcher2D::Points& p, double cell) {
        c = cell;
        const size_t n = p.x.size();
        if (n == 0) { NX = NY = 0; starts.assign(1, 0); return; }
        float xmin = p.x[0], xmax = p.x[0], ymin = p.y[0], ymax = p.y[0];
        for (size_t i = 1; i < n; ++i) {
            xmin = std::min(xmin, p.x[i]); xmax = std::max(xmax, p.x[i]);
            ymin = std::min(ymin, p.y[i]); ymax = std::max(ymax, p.y[i]);
        }
        x0 = xmin - 1.0; y0 = ymin - 1.0;
        NX = std::max(1, static_cast<int>((xmax - x0) / c) + 3);
        NY = std::max(1, static_cast<int>((ymax - y0) / c) + 3);
        std::vector<int> id(n);
        std::vector<int> counts(static_cast<size_t>(NX) * NY + 1, 0);
        for (size_t i = 0; i < n; ++i) {
            int ix = static_cast<int>(std::floor((p.x[i] - x0) / c));
            int iy = static_cast<int>(std::floor((p.y[i] - y0) / c));
            ix = std::min(std::max(ix, 0), NX - 1);
            iy = std::min(std::max(iy, 0), NY - 1);
            id[i] = ix * NY + iy;
            ++counts[id[i] + 1];
        }
        starts.assign(counts.size(), 0);
        for (size_t k = 1; k < counts.size(); ++k) starts[k] = starts[k - 1] + counts[k - 1];
        gx.resize(n); gy.resize(n);
        std::vector<int> fill(starts.begin(), starts.end() - 1);
        for (size_t i = 0; i < n; ++i) {
            const int pos = fill[id[i]]++;
            gx[pos] = p.x[i]; gy[pos] = p.y[i];
        }
    }

    // 半径 r 内最近点距离, 没有返回 -1
    inline double nearest(double px, double py, double r) const {
        int cx = static_cast<int>(std::floor((px - x0) / c));
        int cy = static_cast<int>(std::floor((py - y0) / c));
        const int rc = std::max(1, static_cast<int>(std::ceil(r / c)));
        double best = r * r;
        for (int ox = -rc; ox <= rc; ++ox) {
            const int ix = cx + ox;
            if (ix < 0 || ix >= NX) continue;
            for (int oy = -rc; oy <= rc; ++oy) {
                const int iy = cy + oy;
                if (iy < 0 || iy >= NY) continue;
                const int cell = ix * NY + iy;
                for (int k = starts[cell]; k < starts[cell + 1]; ++k) {
                    const double dx = gx[k] - px, dy = gy[k] - py;
                    const double d2 = dx * dx + dy * dy;
                    if (d2 < best) best = d2;
                }
            }
        }
        return best < r * r ? std::sqrt(best) : -1.0;
    }

    // 源点按 (Rz(th), t) 变换后落在 inlier 内的个数; acc 非空时累加 Procrustes 所需的和
    inline int score(const std::vector<float>& sx, const std::vector<float>& sy,
                     double ct, double st, double tx, double ty, double inl,
                     double* acc = nullptr) const {
        int cnt = 0;
        const double inl2 = inl * inl;
        for (size_t i = 0; i < sx.size(); ++i) {
            const double px = ct * sx[i] - st * sy[i] + tx;
            const double py = st * sx[i] + ct * sy[i] + ty;
            int cx = static_cast<int>(std::floor((px - x0) / c));
            int cy = static_cast<int>(std::floor((py - y0) / c));
            const int rc = std::max(1, static_cast<int>(std::ceil(inl / c)));
            double best = inl2; double bx = 0.0, by = 0.0;
            for (int ox = -rc; ox <= rc; ++ox) {
                const int ix = cx + ox;
                if (ix < 0 || ix >= NX) continue;
                for (int oy = -rc; oy <= rc; ++oy) {
                    const int iy = cy + oy;
                    if (iy < 0 || iy >= NY) continue;
                    const int cell = ix * NY + iy;
                    for (int k = starts[cell]; k < starts[cell + 1]; ++k) {
                        const double dx = gx[k] - px, dy = gy[k] - py;
                        const double d2 = dx * dx + dy * dy;
                        if (d2 < best) { best = d2; bx = gx[k]; by = gy[k]; }
                    }
                }
            }
            if (best < inl2) {
                ++cnt;
                if (acc) {
                    // a = 变换后的源点, b = 最近目标点 (都在 tgt 系, 旋转中心 = tgt 原点)
                    acc[0] += px * bx; acc[1] += px * by; acc[2] += py * bx; acc[3] += py * by;
                    acc[4] += bx - px; acc[5] += by - py; acc[6] += best;
                    acc[7] += px; acc[8] += py;
                }
            }
        }
        return cnt;
    }
};

}  // namespace

void ScanMatcher2D::decimate(std::vector<float>& x, std::vector<float>& y, double vox) {
    const size_t n = x.size();
    if (n < 2) return;
    const double inv = 1.0 / vox;
    std::vector<int64_t> key(n);
    std::vector<int> order(n);
    for (size_t i = 0; i < n; ++i) {
        // 加大偏移避免负数 floor 的边界问题; 范围 ±20km 足够
        const int64_t ix = static_cast<int64_t>(std::floor(x[i] * inv)) + 1000000;
        const int64_t iy = static_cast<int64_t>(std::floor(y[i] * inv)) + 1000000;
        key[i] = ix * 4000000 + iy;
        order[i] = static_cast<int>(i);
    }
    std::sort(order.begin(), order.end(), [&](int a, int b) { return key[a] < key[b]; });
    std::vector<float> nx, ny;
    nx.reserve(n / 2 + 1); ny.reserve(n / 2 + 1);
    int64_t last = 0; bool first = true;
    for (size_t k = 0; k < n; ++k) {
        const int i = order[k];
        if (first || key[i] != last) { nx.push_back(x[i]); ny.push_back(y[i]); last = key[i]; first = false; }
    }
    x.swap(nx); y.swap(ny);
}

void ScanMatcher2D::appendTransformed(std::vector<float>& x, std::vector<float>& y,
                                      const std::vector<float>& bx, const std::vector<float>& by,
                                      double dth, double dx, double dy) {
    const double ct = std::cos(dth), st = std::sin(dth);
    x.reserve(x.size() + bx.size()); y.reserve(y.size() + by.size());
    for (size_t i = 0; i < bx.size(); ++i) {
        x.push_back(static_cast<float>(ct * bx[i] - st * by[i] + dx));
        y.push_back(static_cast<float>(st * bx[i] + ct * by[i] + dy));
    }
}

MatchResult2D ScanMatcher2D::match(const Points& src_fine, const Points& src_coarse,
                                   const Points& tgt_fine,
                                   double init_tx, double init_ty, double init_yaw) const {
    MatchResult2D r;
    if (src_fine.size() < 30 || tgt_fine.size() < 30 || src_coarse.size() < 10) return r;

    Grid g;
    g.build(tgt_fine, cfg_.cell);
    const double inl = cfg_.inlier_dist;
    const double d2r = M_PI / 180.0;

    // ---- 1. 粗搜: 以里程计先验为中心的 平移 × yaw 网格, 用抽稀源点数内点
    const int nt = static_cast<int>(std::lround(2.0 * cfg_.t_max / cfg_.t_step_coarse)) + 1;
    const int ny = static_cast<int>(std::lround(2.0 * cfg_.yaw_max_deg / cfg_.yaw_step_coarse_deg)) + 1;
    std::vector<int> S(static_cast<size_t>(ny) * nt * nt, 0);
    auto SC = [&](int a, int b, int c) -> int& { return S[(static_cast<size_t>(a) * nt + b) * nt + c]; };
    for (int a = 0; a < ny; ++a) {
        const double th = init_yaw + (cfg_.yaw_step_coarse_deg * (a - (ny - 1) / 2.0)) * d2r;
        const double ct = std::cos(th), st = std::sin(th);
        for (int b = 0; b < nt; ++b) {
            const double tx = init_tx + cfg_.t_step_coarse * (b - (nt - 1) / 2.0);
            for (int c = 0; c < nt; ++c) {
                const double ty = init_ty + cfg_.t_step_coarse * (c - (nt - 1) / 2.0);
                SC(a, b, c) = g.score(src_coarse.x, src_coarse.y, ct, st, tx, ty, inl);
            }
        }
    }
    auto argmax = [&](int& ba, int& bb, int& bc) {
        int best = -1;
        for (int a = 0; a < ny; ++a)
            for (int b = 0; b < nt; ++b)
                for (int c = 0; c < nt; ++c)
                    if (SC(a, b, c) > best) { best = SC(a, b, c); ba = a; bb = b; bc = c; }
        return best;
    };
    int ba = 0, bb = 0, bc = 0;
    const int best = argmax(ba, bb, bc);
    if (best <= 0) return r;
    // 非极大值抑制后找次极大 (只用于诊断日志)
    {
        const int rt = std::max(1, static_cast<int>(std::ceil(0.5 / cfg_.t_step_coarse)));
        const int ry = std::max(1, static_cast<int>(std::ceil(2.0 / cfg_.yaw_step_coarse_deg)));
        std::vector<int> masked = S;
        auto MC = [&](int a, int b, int c) -> int& { return masked[(static_cast<size_t>(a) * nt + b) * nt + c]; };
        for (int a = std::max(0, ba - ry); a <= std::min(ny - 1, ba + ry); ++a)
            for (int b = std::max(0, bb - rt); b <= std::min(nt - 1, bb + rt); ++b)
                for (int c = std::max(0, bc - rt); c <= std::min(nt - 1, bc + rt); ++c)
                    MC(a, b, c) = -1;
        int sa = 0, sb = 0, sc = 0;
        int second = -1;
        for (int a = 0; a < ny; ++a)
            for (int b = 0; b < nt; ++b)
                for (int c = 0; c < nt; ++c)
                    if (MC(a, b, c) > second) { second = MC(a, b, c); sa = a; sb = b; sc = c; }
        (void)sa; (void)sb; (void)sc;
        r.second = second > 0 ? static_cast<double>(second) / best : 0.0;
    }

    // ---- 2. 精搜: 主极大附近细网格 (fine 点)
    const double th0 = init_yaw + (cfg_.yaw_step_coarse_deg * (ba - (ny - 1) / 2.0)) * d2r;
    const double tx0 = init_tx + cfg_.t_step_coarse * (bb - (nt - 1) / 2.0);
    const double ty0 = init_ty + cfg_.t_step_coarse * (bc - (nt - 1) / 2.0);
    const int ntf = 11, nyf = static_cast<int>(std::lround(4.0 / cfg_.yaw_step_fine_deg)) + 1;
    double th = th0, tx = tx0, ty = ty0;
    int bestf = -1;
    for (int a = 0; a < nyf; ++a) {
        const double t_a = th0 + (cfg_.yaw_step_fine_deg * (a - (nyf - 1) / 2.0)) * d2r;
        const double ct = std::cos(t_a), st = std::sin(t_a);
        for (int b = 0; b < ntf; ++b) {
            const double t_x = tx0 + cfg_.t_step_fine * (b - (ntf - 1) / 2.0);
            for (int c = 0; c < ntf; ++c) {
                const double t_y = ty0 + cfg_.t_step_fine * (c - (ntf - 1) / 2.0);
                const int v = g.score(src_fine.x, src_fine.y, ct, st, t_x, t_y, inl);
                if (v > bestf) { bestf = v; th = t_a; tx = t_x; ty = t_y; }
            }
        }
    }

    // ---- 3. 截断 ICP 精化 (内点 Procrustes, 绕目标原点)
    for (int it = 0; it < cfg_.icp_iters; ++it) {
        const double ct = std::cos(th), st = std::sin(th);
        double acc[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
        const int cnt = g.score(src_fine.x, src_fine.y, ct, st, tx, ty, inl, acc);
        if (cnt < 20) break;
        const double dth = std::atan2(acc[1] - acc[2], acc[0] + acc[3]);
        // 绕原点旋转 dth 后再平移: p'' = R(dth) p' + s',  s' = mean(b) - R(dth) mean(a)
        const double max_ = acc[7] / cnt, may = acc[8] / cnt;
        const double cd = std::cos(dth), sd = std::sin(dth);
        const double sx = acc[4] / cnt + max_ - (cd * max_ - sd * may);
        const double sy = acc[5] / cnt + may - (sd * max_ + cd * may);
        // p' = R(th) p + t  ->  p'' = R(dth) p' + s': th += dth, t = R(dth) t + s'
        const double ntx = cd * tx - sd * ty + sx;
        const double nty = sd * tx + cd * ty + sy;
        th += dth; tx = ntx; ty = nty;
        if (std::fabs(dth) < 1e-5 && std::hypot(sx, sy) < 1e-4) break;
    }

    // ---- 4. 评分
    const double ct = std::cos(th), st = std::sin(th);
    double acc[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    const int cnt = g.score(src_fine.x, src_fine.y, ct, st, tx, ty, inl, acc);
    if (cnt <= 0) return r;
    r.ok = true;
    r.yaw = th; r.tx = tx; r.ty = ty;
    r.inlier_fwd = static_cast<double>(cnt) / src_fine.size();
    r.rmse = std::sqrt(acc[6] / cnt);
    // 反向: 目标点经逆变换落到源点附近
    {
        Grid gs;
        gs.build(src_fine, cfg_.cell);
        int hit = 0;
        const double cti = std::cos(-th), sti = std::sin(-th);
        for (size_t i = 0; i < tgt_fine.size(); ++i) {
            const double qx = tgt_fine.x[i] - tx, qy = tgt_fine.y[i] - ty;
            const double px = cti * qx - sti * qy, py = sti * qx + cti * qy;
            if (gs.nearest(px, py, inl) >= 0.0) ++hit;
        }
        r.inlier_rev = static_cast<double>(hit) / tgt_fine.size();
    }
    // ---- 5. 可观测性: 偏离最优时内点率的相对下降 (越大越可观测)
    const double s0 = cnt;
    const double dyaw = cfg_.yaw_probe_deg * d2r;
    double sm = 0.0;
    for (double sgn : {1.0, -1.0}) {
        const double t_a = th + sgn * dyaw;
        sm = std::max(sm, static_cast<double>(g.score(src_fine.x, src_fine.y, std::cos(t_a), std::sin(t_a), tx, ty, inl)));
    }
    r.yaw_sharp = (s0 - sm) / s0;
    const double dirs[4] = {0.0, 45.0, 90.0, 135.0};
    for (int k = 0; k < 4; ++k) {
        const double phi = dirs[k] * d2r, ux = std::cos(phi), uy = std::sin(phi);
        double m = 0.0;
        for (double sgn : {1.0, -1.0}) {
            m = std::max(m, static_cast<double>(g.score(src_fine.x, src_fine.y, ct, st,
                                                        tx + sgn * cfg_.t_probe * ux, ty + sgn * cfg_.t_probe * uy, inl)));
        }
        r.drop[k] = (s0 - m) / s0;
        r.trans_sharp = std::max(r.trans_sharp, r.drop[k]);
    }
    // 可观测性二次型: drop(phi) = a cos²phi + 2b cos phi sin phi + c sin²phi, 4 个方向最小二乘
    {
        const double d0 = r.drop[0], d1 = r.drop[1], d2 = r.drop[2], d3 = r.drop[3];
        const double r0 = d0 + 0.5 * (d1 + d3);
        const double r1 = 0.5 * (d1 + d3) + d2;
        const double a = (1.5 * r0 - 0.5 * r1) / 2.0;
        const double c = (1.5 * r1 - 0.5 * r0) / 2.0;
        const double b = 0.5 * (d1 - d3);
        const double half_tr = 0.5 * (a + c);
        const double rad = 0.5 * std::sqrt((a - c) * (a - c) + 4.0 * b * b);
        r.tight_drop = std::max(0.0, half_tr + rad);
        r.loose_drop = std::max(0.0, half_tr - rad);
        r.tight_axis = 0.5 * std::atan2(2.0 * b, a - c);
        r.loose_axis = r.tight_axis + M_PI / 2.0;
        r.trans_sharp = r.tight_drop;
    }
    // loose 轴上的大尺度结构: 偏 +-loose_probe 后剩余的分数比例
    {
        const double ux = std::cos(r.loose_axis), uy = std::sin(r.loose_axis);
        double sm = 0.0;
        for (double sgn : {1.0, -1.0}) {
            sm = std::max(sm, static_cast<double>(g.score(src_fine.x, src_fine.y, ct, st,
                                                        tx + sgn * cfg_.loose_probe * ux,
                                                        ty + sgn * cfg_.loose_probe * uy, inl)));
        }
        r.loose_far = s0 > 0 ? sm / s0 : 0.0;
    }
    // loose 轴测量相对先验的增益: 横向/yaw 保持最优, 纵向退回里程计先验时的内点数之差
    {
        const double ux = std::cos(r.loose_axis), uy = std::sin(r.loose_axis);
        const double c_l = (tx - init_tx) * ux + (ty - init_ty) * uy;
        const double px = tx - c_l * ux, py = ty - c_l * uy;
        const double sp = static_cast<double>(g.score(src_fine.x, src_fine.y, ct, st, px, py, inl));
        r.loose_gain = src_fine.size() > 0 ? (s0 - sp) / static_cast<double>(src_fine.size()) : 0.0;
    }
    // ---- 6. 多解检测: 在可观测方向上是否还有分数相近的另一个解 (周期结构)
    {
        const bool tr_obs = r.tight_drop >= cfg_.obs_min_drop;
        if (tr_obs) {
            const double thr = cfg_.amb_ratio * best;
            const double ctight = std::cos(r.tight_axis), stight = std::sin(r.tight_axis);
            for (int a = 0; a < ny && !r.ambiguous; ++a) {
                for (int b = 0; b < nt && !r.ambiguous; ++b) {
                    for (int c = 0; c < nt; ++c) {
                        if (SC(a, b, c) < thr) continue;
                        const double dtx = (b - bb) * cfg_.t_step_coarse;
                        const double dty = (c - bc) * cfg_.t_step_coarse;
                        if (std::hypot(dtx, dty) < cfg_.amb_radius) continue;
                        if (std::fabs(dtx * ctight + dty * stight) > cfg_.amb_tight) { r.ambiguous = true; break; }
                    }
                }
            }
        }
        // loose 轴: 同一横向位置上, 纵向 1m 以外还有分数 >= amb_ratio * 最优 的解 -> 周期门柱或平坦山脊,
        // 这时的纵向极值不可信 (周期结构会选错周期; 平坦山脊的极值由边缘效应决定)
        if (tr_obs && r.loose_drop >= cfg_.obs_min_drop) {
            const double thr = cfg_.amb_ratio * best;
            const double ctight = std::cos(r.tight_axis), stight = std::sin(r.tight_axis);
            const double cloose = std::cos(r.loose_axis), sloose = std::sin(r.loose_axis);
            for (int a = 0; a < ny && !r.ambiguous_loose; ++a) {
                for (int b = 0; b < nt && !r.ambiguous_loose; ++b) {
                    for (int c = 0; c < nt; ++c) {
                        if (SC(a, b, c) < thr) continue;
                        const double dtx = (b - bb) * cfg_.t_step_coarse;
                        const double dty = (c - bc) * cfg_.t_step_coarse;
                        if (std::fabs(dtx * ctight + dty * stight) > cfg_.amb_tight) continue;
                        if (std::fabs(dtx * cloose + dty * sloose) >= 1.0) { r.ambiguous_loose = true; break; }
                    }
                }
            }
        }
    }
    return r;
}

double ScanMatcher2D::inlierFraction(const Points& src, const Points& tgt, double yaw, double tx, double ty,
                                     double inl_dist) {
    if (src.size() == 0 || tgt.size() == 0) return 0.0;
    Grid g;
    g.build(tgt, 0.3);
    return static_cast<double>(g.score(src.x, src.y, std::cos(yaw), std::sin(yaw), tx, ty, inl_dist)) /
           static_cast<double>(src.size());
}

}  // namespace rosiwit_slam
