// 离线回环链路验证 (开发工具, 不安装): 用导出的关键帧 (水平机体系局部点 + 位姿) 回放
// "入图 -> 每 N 帧检测 -> 约束进 CeresBackend -> 优化 -> 位姿回写" 的完整流程,
// 使用的就是在线的 ScanContextLoopClosure / CeresBackend 代码. 输出优化后的位姿,
// 由外部脚本 (passalign.py 等) 评估多趟一致性, 不需要重跑 46 分钟的建图.
//
// 用法: offline_loop_test <kfs.bin> <config.yaml> <out_poses.txt> [--period 15] [--quiet]
//   kfs.bin: dump_all.py 生成 (int32 N; 每帧: int32 id, double x,y,yaw, int32 n, float xyz[n*3])
#include "algorithms/scan_context/scan_context_lc.h"
#include "algorithms/ceres_backend/ceres_backend.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

using namespace rosiwit_slam;

int main(int argc, char** argv) {
    if (argc < 4) {
        std::fprintf(stderr, "usage: offline_loop_test <kfs.bin> <config.yaml> <out_poses.txt> [--period 15] [--quiet]\n");
        return 1;
    }
    const std::string bin = argv[1], cfg = argv[2], outp = argv[3];
    int period = 15; bool quiet = false; int end_kf = -1;
    for (int i = 4; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--period") && i + 1 < argc) period = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--quiet")) quiet = true;
        else if (!std::strcmp(argv[i], "--end") && i + 1 < argc) end_kf = std::atoi(argv[++i]);
    }
    std::ifstream f(bin, std::ios::binary);
    if (!f) { std::fprintf(stderr, "cannot open %s\n", bin.c_str()); return 1; }
    int32_t n; f.read((char*)&n, 4);
    std::vector<KeyFrame> kfs(n);
    std::vector<float> buf;
    for (int i = 0; i < n; ++i) {
        int32_t id, m; double p[3];
        f.read((char*)&id, 4); f.read((char*)p, 24); f.read((char*)&m, 4);
        buf.resize((size_t)m * 3); f.read((char*)buf.data(), (size_t)m * 12);
        KeyFrame& kf = kfs[id - 1];
        kf.id = std::to_string(id);
        kf.timestamp = id;
        kf.pose.time = id * 0.1;
        kf.pose.rot = Eigen::AngleAxisd(p[2], Eigen::Vector3d::UnitZ()).toRotationMatrix();
        kf.pose.trans = Eigen::Vector3d(p[0], p[1], 0.0);
        kf.cloud.reset(new CloudType());
        kf.cloud->resize(m);
        for (int j = 0; j < m; ++j) {
            (*kf.cloud)[j].x = buf[j * 3]; (*kf.cloud)[j].y = buf[j * 3 + 1]; (*kf.cloud)[j].z = buf[j * 3 + 2];
            (*kf.cloud)[j].intensity = 0.f;
            (*kf.cloud)[j].normal_x = (*kf.cloud)[j].normal_y = (*kf.cloud)[j].normal_z = 0.f;
            (*kf.cloud)[j].curvature = 0.f;
        }
        kf.cloud->width = m; kf.cloud->height = 1;
    }
    std::cout << "loaded " << n << " keyframes" << std::endl;
    if (end_kf > 0 && end_kf < n) n = end_kf;

    ScanContextLoopClosure lc;
    if (!lc.init(cfg)) return 1;
    CeresBackend backend;
    if (!backend.init(cfg)) return 1;

    std::ofstream null_sink;
    if (quiet) {
        // 静默模式: 算法内部日志全部丢弃, 只输出本工具的统计
        std::cout.rdbuf(null_sink.rdbuf());
    }
    int n_detect = 0, n_loops = 0, n_reject = 0, n_txn_reject = 0;
    double t_detect_ms = 0.0, t_opt_ms = 0.0;
    // 与在线流程一致: 新关键帧的原始位姿叠加"前沿锚点" (上一次优化后帧的 修正位姿 * 原始位姿^-1)
    PoseStamped anchor;   // raw -> corrected, 初始为单位阵
    anchor.rot = Eigen::Matrix3d::Identity();
    anchor.trans = Eigen::Vector3d::Zero();
    for (int i = 0; i < n; ++i) {
        KeyFrame kf = kfs[i];
        kf.pose.rot = anchor.rot * kfs[i].pose.rot;
        kf.pose.trans = anchor.rot * kfs[i].pose.trans + anchor.trans;
        lc.addKeyFrame(kf);
        backend.addKeyFrame(kf);
        if ((i + 1) % period != 0) continue;
        const auto t0 = std::chrono::steady_clock::now();
        bool any = false;
        std::vector<Constraint> cs = lc.detectConstraints(any);
        const auto t1 = std::chrono::steady_clock::now();
        t_detect_ms += std::chrono::duration<double, std::milli>(t1 - t0).count();
        ++n_detect;
        if (!any) continue;
        const size_t added = cs.size();
        backend.addConstraints(cs);
        const bool ok = backend.optimize();
        t_opt_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count();
        if (ok) {
            std::vector<PoseStamped> corrected;
            if (backend.getUpdatedPoses(corrected) && !corrected.empty()) {
                lc.updatePoses(corrected);
                n_loops += static_cast<int>(added);
                // anchor = G_last * R_last^-1 (同一帧: 最后一帧的修正位姿 / 原始位姿)
                const PoseStamped& G = corrected.back();
                const PoseStamped& R = kfs[i].pose;
                anchor.rot = G.rot * R.rot.transpose();
                anchor.trans = G.trans - anchor.rot * R.trans;
            }
        } else {
            n_txn_reject += static_cast<int>(added);
        }
    }
    std::cout.flush();
    if (quiet) std::cout.rdbuf(std::cerr.rdbuf());
    std::vector<PoseStamped> poses;
    backend.getUpdatedPoses(poses);
    std::ofstream o(outp);
    for (const auto& p : poses) {
        const double yaw = std::atan2(p.rot(1, 0), p.rot(0, 0));
        o << p.trans.x() << " " << p.trans.y() << " " << yaw << "\n";
    }
    std::cout << "offline_loop_test: detections=" << n_detect << " loops=" << n_loops
              << " txn_reject=" << n_txn_reject
              << " detect_ms(avg/max n/a)=" << (n_detect ? t_detect_ms / n_detect : 0.0)
              << " opt_ms(avg)=" << (n_detect ? t_opt_ms / n_detect : 0.0)
              << " -> " << outp << std::endl;
    return 0;
}
