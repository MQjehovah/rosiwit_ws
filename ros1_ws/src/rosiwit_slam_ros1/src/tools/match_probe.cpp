// match_probe: 对指定的一对关键帧跑 ScanMatcher2D, 并打印先验/解处的分数和沿给定方向的分数剖面.
// usage: match_probe <kfs.bin> <i> <j> [--tmax 4] [--yaw 10] [--half 3] [--profile ux uy]
//   i, j 为 1-based 关键帧号; 源 = i 的子图, 目标 = j 的子图 (与 batch 一致: 约束 j -> i)
#include "algorithms/scan_context/scan_matcher_2d.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>
#include <cmath>

using namespace rosiwit_slam;

namespace {
struct Kf2D { double x = 0, y = 0, yaw = 0; ScanMatcher2D::Points fine, coarse; };
double wrapPi(double a) { while (a > M_PI) a -= 2 * M_PI; while (a < -M_PI) a += 2 * M_PI; return a; }

// 暴力最近邻 (0.1 m) 统计
int countInliers(const ScanMatcher2D::Points& src, const ScanMatcher2D::Points& tgt, double ct, double st, double tx, double ty, double inl) {
    int cnt = 0;
    for (size_t a = 0; a < src.x.size(); ++a) {
        const double px = ct * src.x[a] - st * src.y[a] + tx, py = st * src.x[a] + ct * src.y[a] + ty;
        double best = inl * inl;
        for (size_t b = 0; b < tgt.x.size(); ++b) {
            const double dx = tgt.x[b] - px, dy = tgt.y[b] - py, d2 = dx * dx + dy * dy;
            if (d2 < best) best = d2;
        }
        if (best < inl * inl) ++cnt;
    }
    return cnt;
}
}

int main(int argc, char** argv) {
    if (argc < 4) { std::fprintf(stderr, "usage: match_probe <kfs.bin> <i> <j> [--tmax 4] [--yaw 10] [--half 3] [--profile ux uy] [--far]\n"); return 1; }
    double tmax = 4.0, ymax = 10.0, pux = 1.0, puy = 0.0; int half = 3; bool far = false;
    for (int a = 4; a < argc; ++a) {
        if (!std::strcmp(argv[a], "--tmax")) tmax = std::atof(argv[++a]);
        else if (!std::strcmp(argv[a], "--yaw")) ymax = std::atof(argv[++a]);
        else if (!std::strcmp(argv[a], "--half")) half = std::atoi(argv[++a]);
        else if (!std::strcmp(argv[a], "--profile")) { pux = std::atof(argv[++a]); puy = std::atof(argv[++a]); }
        else if (!std::strcmp(argv[a], "--far")) far = true;   // 远距模式: 6~30m, z 0.35~2.5, 内点 0.3m
    }
    const double inl = far ? 0.30 : 0.10, rmin = far ? 6.0 : 0.0, rmax = far ? 30.0 : 8.0;
    const double zlo = far ? 0.35 : 0.25, zhi = far ? 2.5 : 2.0, vfine = far ? 0.30 : 0.05, vcoarse = far ? 0.60 : 0.20;
    std::ifstream f(argv[1], std::ios::binary);
    int32_t n; f.read((char*)&n, 4);
    std::vector<Kf2D> kfs(n); std::vector<float> buf;
    for (int i = 0; i < n; ++i) {
        int32_t id, m; double p[3]; f.read((char*)&id, 4); f.read((char*)p, 24); f.read((char*)&m, 4);
        buf.resize((size_t)m * 3); f.read((char*)buf.data(), (size_t)m * 12);
        Kf2D& k = kfs[id - 1]; k.x = p[0]; k.y = p[1]; k.yaw = p[2];
        // 点已在水平机体系 (yaw-only frame), 不再旋转
        for (int j = 0; j < m; ++j) {
            const double x = buf[j * 3], y = buf[j * 3 + 1], z = buf[j * 3 + 2];
            const double r = std::hypot(x, y);
            if (r > rmax || r < rmin || z < zlo || z > zhi) continue;
            k.fine.x.push_back((float)x); k.fine.y.push_back((float)y);
        }
        ScanMatcher2D::decimate(k.fine.x, k.fine.y, vfine);
        k.coarse = k.fine; ScanMatcher2D::decimate(k.coarse.x, k.coarse.y, vcoarse);
    }
    const int i = std::atoi(argv[2]) - 1, j = std::atoi(argv[3]) - 1;
    auto sub = [&](int c, ScanMatcher2D::Points& fine, ScanMatcher2D::Points& coarse) {
        const Kf2D& k = kfs[c]; const double cc = std::cos(k.yaw), sc = std::sin(k.yaw);
        for (int q = std::max(0, c - half); q <= std::min(n - 1, c + half); ++q) {
            const Kf2D& r = kfs[q]; if (r.fine.x.empty()) continue;
            const double dx = r.x - k.x, dy = r.y - k.y;
            ScanMatcher2D::appendTransformed(fine.x, fine.y, r.fine.x, r.fine.y, wrapPi(r.yaw - k.yaw), cc * dx + sc * dy, -sc * dx + cc * dy);
            ScanMatcher2D::appendTransformed(coarse.x, coarse.y, r.coarse.x, r.coarse.y, wrapPi(r.yaw - k.yaw), cc * dx + sc * dy, -sc * dx + cc * dy);
        }
        ScanMatcher2D::decimate(fine.x, fine.y, vfine); ScanMatcher2D::decimate(coarse.x, coarse.y, vcoarse);
    };
    ScanMatcher2D::Points sf, sco, tf, tco; sub(i, sf, sco); sub(j, tf, tco);
    const double dx = kfs[i].x - kfs[j].x, dy = kfs[i].y - kfs[j].y;
    const double cc = std::cos(kfs[j].yaw), sj = std::sin(kfs[j].yaw);
    const double ox = cc * dx + sj * dy, oy = -sj * dx + cc * dy, oth = wrapPi(kfs[i].yaw - kfs[j].yaw);
    std::printf("kf %d -> %d: prior in tgt frame t=(%.2f,%.2f) yaw=%.1f deg; src pts %d/%d (fine/coarse), tgt %d/%d%s\n",
                i + 1, j + 1, ox, oy, oth * 180.0 / M_PI, (int)sf.x.size(), (int)sco.x.size(), (int)tf.x.size(), (int)tco.x.size(), far ? " [FAR]" : "");
    MatcherConfig2D mc; mc.t_max = tmax; mc.yaw_max_deg = ymax;
    if (far) {
        mc.t_step_coarse = 0.5; mc.t_step_fine = 0.10; mc.yaw_step_fine_deg = 0.5;
        mc.inlier_dist = 0.30; mc.cell = 0.60; mc.icp_iters = 20;
    }
    ScanMatcher2D m(mc);
    const MatchResult2D r = m.match(sf, sco, tf, ox, oy, oth);
    std::printf("match: ok=%d t=(%.2f,%.2f) yaw=%.2f deg  corr=(%.2f,%.2f,%.2f deg) inlier %.3f/%.3f rmse %.3f drops t/l=%.2f/%.2f loose_far %.2f gain %.2f yaw_sharp %.2f amb %d/%d second %.2f axis %.0f deg\n",
                r.ok, r.tx, r.ty, r.yaw * 180.0 / M_PI, r.tx - ox, r.ty - oy, wrapPi(r.yaw - oth) * 180.0 / M_PI,
                r.inlier_fwd, r.inlier_rev, r.rmse, r.tight_drop, r.loose_drop, r.loose_far, r.loose_gain, r.yaw_sharp, r.ambiguous, r.ambiguous_loose, r.second, r.tight_axis * 180.0 / M_PI);
    // 先验处的分数
    std::printf("brute inliers (fine, %.2fm): at prior %d / %d = %.3f\n", inl, countInliers(sf, tf, std::cos(oth), std::sin(oth), ox, oy, inl), (int)sf.x.size(),
                countInliers(sf, tf, std::cos(oth), std::sin(oth), ox, oy, inl) / double(sf.x.size()));
    if (r.ok)
        std::printf("   at solution %d / %d = %.3f\n", countInliers(sf, tf, std::cos(r.yaw), std::sin(r.yaw), r.tx, r.ty, inl), (int)sf.x.size(),
                    countInliers(sf, tf, std::cos(r.yaw), std::sin(r.yaw), r.tx, r.ty, inl) / double(sf.x.size()));
    // 剖面: 沿 (pux,puy) (tgt 系) 偏移, yaw 固定为 oth
    std::printf("profile along tgt-frame direction (%.1f,%.1f), yaw = prior:\n", pux, puy);
    for (double s = -tmax; s <= tmax + 1e-9; s += far ? 1.0 : 0.25) {
        const int c = countInliers(sco, tco, std::cos(oth), std::sin(oth), ox + s * pux, oy + s * puy, inl);
        std::printf("  s=%5.2f  coarse inliers %4d / %d\n", s, c, (int)sco.x.size());
    }
    // 目标/源子图的世界系范围 (粗略)
    auto ext = [&](const ScanMatcher2D::Points& p, const Kf2D& k, const char* name) {
        double ax0 = 1e9, ax1 = -1e9, ay0 = 1e9, ay1 = -1e9;
        const double c = std::cos(k.yaw), s = std::sin(k.yaw);
        for (size_t a = 0; a < p.x.size(); ++a) {
            const double wx = k.x + c * p.x[a] - s * p.y[a], wy = k.y + s * p.x[a] + c * p.y[a];
            ax0 = std::min(ax0, wx); ax1 = std::max(ax1, wx); ay0 = std::min(ay0, wy); ay1 = std::max(ay1, wy);
        }
        std::printf("%s submap world x[%.1f,%.1f] y[%.1f,%.1f]\n", name, ax0, ax1, ay0, ay1);
    };
    ext(sf, kfs[i], "src"); ext(tf, kfs[j], "tgt");
    return 0;
}
