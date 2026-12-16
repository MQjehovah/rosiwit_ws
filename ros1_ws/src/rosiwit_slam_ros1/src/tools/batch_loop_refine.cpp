// batch_loop_refine: 离线跑 BatchLoopRefine (与建图结束时的批量回环精化同一份代码).
//
// 用法:
//   batch_loop_refine match <kfs.bin> <matches.bin> [--radius 4] [--gap 30] [--tmax 4] [--yaw 10] [--threads 8]
//          [--stride 1] [--submap-voxel 0.10] [--far-radius 6] [--far-half 6] [--far-tmax 6] [--no-far]
//   batch_loop_refine solve <kfs.bin> <matches.bin> <out_poses.txt>
//          [--resid 5] [--drop-frac 0.05] [--iters 30] [--odom-sigma 0.1] [--odom-yaw 0.3]
//          [--yaw-strong 0.5] [--sigma-weak 0.5] [--out-cons cons.txt] [--out-reject rejected.txt]
// kfs.bin: int32 N; 每帧 int32 id, float64 x,y,yaw, int32 n, float32 xyz[n] (点在水平机体系).
// 近距点 = r<=8, z 0.25~2.0 (0.05 m 抽稀); 远距点 = 6<r<=30, z 0.35~2.5 (0.3 m 抽稀).
// match 只算一遍匹配 (慢), 结果全部写入 matches.bin; solve 只做位姿图 (秒级), 可以反复试参数.
#include "algorithms/scan_context/batch_loop_refine.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <chrono>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>
#include <cmath>

using namespace rosiwit_slam;

namespace {

constexpr int NF = 22;   // 每个 MatchResult2D 的字段数 (double)
constexpr int NR = 2 * NF + 1;   // 每个配对: 近距记录, 远距记录, 标志位 (near_done + 2*has_far)

bool loadKeyframes(const std::string& bin, std::vector<BatchLoopKeyframe>& kfs) {
    std::ifstream f(bin, std::ios::binary);
    if (!f) { std::fprintf(stderr, "cannot open %s\n", bin.c_str()); return false; }
    int32_t n; f.read((char*)&n, 4);
    kfs.resize(n);
    std::vector<float> buf;
    size_t n_far_total = 0;
    for (int i = 0; i < n; ++i) {
        int32_t id, m; double p[3];
        f.read((char*)&id, 4); f.read((char*)p, 24); f.read((char*)&m, 4);
        buf.resize((size_t)m * 3); f.read((char*)buf.data(), (size_t)m * 12);
        if (!f) { std::fprintf(stderr, "truncated keyframe file at %d\n", i); return false; }
        BatchLoopKeyframe& k = kfs[id - 1];
        k.x = p[0]; k.y = p[1]; k.yaw = p[2];
        // bin 里的点已经是水平机体系 (yaw-only frame: 世界 = pos + Rz(yaw) * p), 与在线的 pts_fine
        // (= R(-yaw) * R(pose) * cloud, 只去倾斜不去航向) 同一口径, 这里不能再转.
        for (int j = 0; j < m; ++j) {
            const double x = buf[j * 3], y = buf[j * 3 + 1], z = buf[j * 3 + 2];
            const double r = std::hypot(x, y);
            if (r <= 8.0 && z >= 0.25 && z <= 2.0) { k.fine.x.push_back((float)x); k.fine.y.push_back((float)y); }
            if (r > 6.0 && r <= 30.0 && z >= 0.35 && z <= 2.5) { k.far.x.push_back((float)x); k.far.y.push_back((float)y); }
        }
        ScanMatcher2D::decimate(k.fine.x, k.fine.y, 0.05);
        k.coarse = k.fine;
        ScanMatcher2D::decimate(k.coarse.x, k.coarse.y, 0.20);
        ScanMatcher2D::decimate(k.far.x, k.far.y, 0.30);
        n_far_total += k.far.x.size();
    }
    std::cout << "loaded " << n << " keyframes (" << (n_far_total / std::max<size_t>(1, n)) << " far pts/kf)" << std::endl;
    return true;
}

void toRecord(const MatchResult2D& m, double* r) {
    r[0] = m.ok ? 1.0 : 0.0; r[1] = m.yaw; r[2] = m.tx; r[3] = m.ty;
    r[4] = m.inlier_fwd; r[5] = m.inlier_rev; r[6] = m.rmse; r[7] = m.yaw_sharp;
    for (int k = 0; k < 4; ++k) r[8 + k] = m.drop[k];
    r[12] = m.trans_sharp; r[13] = m.tight_axis; r[14] = m.loose_axis;
    r[15] = m.tight_drop; r[16] = m.loose_drop; r[17] = m.loose_far;
    r[18] = m.ambiguous ? 1.0 : 0.0; r[19] = m.second;
    r[20] = m.loose_gain; r[21] = m.ambiguous_loose ? 1.0 : 0.0;
}

void fromRecord(const double* r, MatchResult2D& m) {
    m.ok = r[0] > 0.5; m.yaw = r[1]; m.tx = r[2]; m.ty = r[3];
    m.inlier_fwd = r[4]; m.inlier_rev = r[5]; m.rmse = r[6]; m.yaw_sharp = r[7];
    for (int k = 0; k < 4; ++k) m.drop[k] = r[8 + k];
    m.trans_sharp = r[12]; m.tight_axis = r[13]; m.loose_axis = r[14];
    m.tight_drop = r[15]; m.loose_drop = r[16]; m.loose_far = r[17];
    m.ambiguous = r[18] > 0.5; m.second = r[19];
    m.loose_gain = r[20]; m.ambiguous_loose = r[21] > 0.5;
}

int runMatch(int argc, char** argv) {
    const std::string bin = argv[2], outm = argv[3];
    BatchLoopParams p;
    for (int i = 4; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--radius") && i + 1 < argc) p.radius = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--gap") && i + 1 < argc) p.gap = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--stride") && i + 1 < argc) p.stride = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--tmax") && i + 1 < argc) p.t_max = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--yaw") && i + 1 < argc) p.yaw_max_deg = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--half") && i + 1 < argc) p.submap_half = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--threads") && i + 1 < argc) p.threads = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--submap-voxel") && i + 1 < argc) p.submap_voxel = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--far-radius") && i + 1 < argc) p.far_radius = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--far-half") && i + 1 < argc) p.far_half = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--far-tmax") && i + 1 < argc) p.far_t_max = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--no-far")) p.far_radius = 0.0;
    }
    std::vector<BatchLoopKeyframe> kfs;
    if (!loadKeyframes(bin, kfs)) return 1;
    std::vector<BatchMatchRecord> recs;
    const auto t0 = std::chrono::steady_clock::now();
    BatchLoopRefine::match(kfs, p, recs);
    const double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    size_t n_far = 0, n_near = 0;
    for (const auto& r : recs) { n_far += r.has_far; n_near += r.near_done; }
    std::cout << "candidate pairs " << recs.size() << " (radius " << p.radius << " m, far radius " << p.far_radius
              << " m, gap " << p.gap << ", stride " << p.stride << "); near matched " << n_near << ", far matched " << n_far
              << ", " << el << " s (" << recs.size() / std::max(1e-9, el) << " pairs/s)" << std::endl;

    std::ofstream o(outm, std::ios::binary);
    int32_t np = (int32_t)recs.size();
    o.write((char*)&np, 4);
    std::vector<double> rec(NR);
    for (int q = 0; q < np; ++q) {
        toRecord(recs[q].m, &rec[0]);
        toRecord(recs[q].mf, &rec[NF]);
        rec[2 * NF] = (recs[q].near_done ? 1.0 : 0.0) + (recs[q].has_far ? 2.0 : 0.0);
        o.write((char*)&recs[q].i, 4); o.write((char*)&recs[q].j, 4);
        o.write((char*)rec.data(), NR * 8);
    }
    std::cout << "wrote " << outm << std::endl;
    return 0;
}

void writeLoops(const std::string& path, const std::vector<BatchLoop*>& ls) {
    std::ofstream oc(path);
    oc << "# j i tx ty tyaw_deg wxx wxy wyy wyaw resid ex ey eth_deg inlier_fwd inlier_rev drop_t drop_l drop_yaw loose_far corr_t corr_l corr_yaw_deg level_t level_l level_yaw far\n";
    for (const BatchLoop* l : ls) {
        oc << l->j + 1 << ' ' << l->i + 1 << ' ' << l->tx << ' ' << l->ty << ' ' << l->tyaw * 180.0 / M_PI << ' '
           << l->w_xx << ' ' << l->w_xy << ' ' << l->w_yy << ' ' << l->w_yaw << ' ' << l->resid << ' ' << l->ex << ' ' << l->ey << ' '
           << l->eth * 180.0 / M_PI << ' ' << l->m.inlier_fwd << ' ' << l->m.inlier_rev << ' ' << l->m.tight_drop << ' '
           << l->m.loose_drop << ' ' << l->m.yaw_sharp << ' ' << l->m.loose_far << ' ' << l->corr_t << ' ' << l->corr_l << ' '
           << l->corr_yaw * 180.0 / M_PI << ' ' << l->level_t << ' ' << l->level_l << ' ' << l->level_yaw << ' ' << (l->far ? 1 : 0) << '\n';
    }
}

int runSolve(int argc, char** argv) {
    const std::string bin = argv[2], matches = argv[3], outp = argv[4];
    BatchLoopParams p;
    std::string outcons, outrej;
    for (int i = 5; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--resid") && i + 1 < argc) p.resid_thr = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--drop-frac") && i + 1 < argc) p.drop_frac = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--iters") && i + 1 < argc) p.iters = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--odom-sigma") && i + 1 < argc) p.odom_sigma = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--odom-yaw") && i + 1 < argc) p.odom_yaw_deg = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--yaw-strong") && i + 1 < argc) p.yaw_strong = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--sigma-weak") && i + 1 < argc) p.sigma_weak = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--stride") && i + 1 < argc) p.stride = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--no-far") && i + 1 < argc) p.far_radius = 0.0;
        else if (!std::strcmp(argv[i], "--far-inlier-min") && i + 1 < argc) p.far_inlier_min = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--sigma-far") && i + 1 < argc) p.sigma_far = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--out-cons") && i + 1 < argc) outcons = argv[++i];
        else if (!std::strcmp(argv[i], "--out-reject") && i + 1 < argc) outrej = argv[++i];
    }
    std::vector<BatchLoopKeyframe> kfs;
    if (!loadKeyframes(bin, kfs)) return 1;
    const int n = (int)kfs.size();

    std::ifstream f(matches, std::ios::binary);
    if (!f) { std::fprintf(stderr, "cannot open %s\n", matches.c_str()); return 1; }
    int32_t np = 0; f.read((char*)&np, 4);
    std::vector<BatchMatchRecord> recs(np);
    std::vector<double> rec(NR);
    for (int q = 0; q < np && f; ++q) {
        int32_t i, j; f.read((char*)&i, 4); f.read((char*)&j, 4);
        f.read((char*)rec.data(), NR * 8);
        recs[q].i = i; recs[q].j = j;
        fromRecord(rec.data(), recs[q].m);
        fromRecord(rec.data() + NF, recs[q].mf);
        recs[q].near_done = std::fmod(rec[2 * NF], 2.0) >= 0.5;
        recs[q].has_far = rec[2 * NF] >= 1.5;
    }
    std::vector<BatchLoop> loops;
    size_t stats[4], demoted = 0, n_far = 0;
    BatchLoopRefine::buildLoops(kfs, p, recs, loops, stats, &demoted, &n_far);
    size_t n_strong = 0, n_weak = 0, n_yaw_tight = 0;
    for (const BatchLoop& l : loops) {
        if (l.far) continue;
        if (l.level_t == 2 || l.level_l == 2) ++n_strong;
        if (l.level_t == 1 || l.level_l == 1) ++n_weak;
        if (l.level_yaw == 2) ++n_yaw_tight;
    }
    std::cout << "candidate pairs " << np << ": near loops " << loops.size() - n_far << " (match failed " << stats[0]
              << ", inlier " << stats[1] << ", ambiguous " << stats[2] << ", unobservable " << stats[3]
              << "; longitudinal demoted " << demoted << ")"
              << "  with strong axis " << n_strong << ", with weak axis " << n_weak << ", tight yaw " << n_yaw_tight
              << "; far loops " << n_far << " (far radius " << p.far_radius << ")" << std::endl;

    std::vector<double> poses;
    std::cout << BatchLoopRefine::solve(kfs, p, loops, poses) << std::flush;
    {
        std::vector<double> pre(3 * n);
        for (int i = 0; i < n; ++i) { pre[3 * i] = kfs[i].x; pre[3 * i + 1] = kfs[i].y; pre[3 * i + 2] = kfs[i].yaw; }
        std::cout << "aligned revisit pairs (same pairs): pre " << BatchLoopRefine::alignedPairCount(kfs, p, recs, pre)
                  << " -> post " << BatchLoopRefine::alignedPairCount(kfs, p, recs, poses) << " of " << recs.size() << std::endl;
    }
    std::vector<BatchLoop*> act, rej;
    for (BatchLoop& l : loops) (l.active ? act : rej).push_back(&l);
    if (outcons.size()) writeLoops(outcons, act);
    if (outrej.size()) writeLoops(outrej, rej);

    // 轨迹应变检查: 每一步相对里程计被拉长了多少 (撕开 / 折弯会在这里露出来)
    {
        double s1 = 0, s2 = 0, mx = 0, myaw = 0;
        for (int i = 1; i < n; ++i) {
            const double d = std::hypot(poses[3 * i] - poses[3 * (i - 1)], poses[3 * i + 1] - poses[3 * (i - 1) + 1]) -
                             std::hypot(kfs[i].x - kfs[i - 1].x, kfs[i].y - kfs[i - 1].y);
            double dy = poses[3 * i + 2] - poses[3 * (i - 1) + 2] - (kfs[i].yaw - kfs[i - 1].yaw);
            while (dy > M_PI) dy -= 2 * M_PI;
            while (dy < -M_PI) dy += 2 * M_PI;
            s1 += d; s2 += d * d; mx = std::max(mx, std::fabs(d)); myaw = std::max(myaw, std::fabs(dy));
        }
        std::cout << "odometry strain: step-length change mean " << s1 / (n - 1) << " rms " << std::sqrt(s2 / (n - 1))
                  << " max " << mx << " m; yaw-increment change max " << myaw * 180.0 / M_PI << " deg" << std::endl;
    }

    std::ofstream o(outp);
    for (int i = 0; i < n; ++i) o << poses[3 * i] << " " << poses[3 * i + 1] << " " << poses[3 * i + 2] << "\n";
    std::cout << "wrote " << outp << " (" << n << " poses), active loops " << act.size() << ", rejected " << rej.size() << std::endl;
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 5) {
        std::fprintf(stderr, "usage: batch_loop_refine match <kfs.bin> <matches.bin> [--radius 4] [--gap 30] [--tmax 4] [--yaw 10] [--threads 8]\n"
                             "       batch_loop_refine solve <kfs.bin> <matches.bin> <out_poses.txt> [--resid 5] [--drop-frac 0.05] [--iters 30]\n"
                             "                        [--odom-sigma 0.1] [--odom-yaw 0.3] [--out-cons f] [--out-reject f]\n");
        return 1;
    }
    if (!std::strcmp(argv[1], "match")) return runMatch(argc, argv);
    if (!std::strcmp(argv[1], "solve")) return runSolve(argc, argv);
    std::fprintf(stderr, "unknown mode %s\n", argv[1]);
    return 1;
}
