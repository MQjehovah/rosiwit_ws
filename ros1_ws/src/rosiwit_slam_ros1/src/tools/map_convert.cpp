// src/tools/map_convert.cpp
//
// 工作图格式迁移工具（2026-11-30 建立；2026-12-26 改为复用核心的读写，任务书 3.1）。
//
//   读：核心的 loadWorkingMap 认三代格式 ——
//       L0  intensity 当 W（0～255）；L1  float w（0～255）+ flags；U2  w + v + flags + wm_version（0～1）。
//   写：核心的 saveWorkingMap，只写 U2。
// 以前这个工具自带一份点类型和字段注册，把任何输入都当成最旧的一代：喂给它 L1 或 U2 的文件，
// 会把反射率写进 w、把标志清零。现在编解码只有核心里那一份。
//
// 用法:
//   map_convert --old <overlay.pcd> --out <new.pcd> [--base <map.pcd>] [--leaf 0.3]
//   （--old 也可写成 --in。--base 可选，只对 L0 生效：按体素用底图回填反射率，未命中的点 intensity 置 0。）
//
// 退出码: 0 成功；1 读不了或文件非法（不会写出任何文件）；2 用法错误；
//         3 输入已经是 U2，不需要迁移（原样保留，不做无损转存）。

#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <cmath>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <exception>
#include <sys/stat.h>
#include <unistd.h>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <unordered_map>
#include <vector>

#include "algorithms/map_store/working_map_io.h"
#include "slam_core/map_evidence.h"

namespace {

using rosiwit_slam::CloudType;
using rosiwit_slam::PointType;
using rosiwit_slam::VoxelMeta;
using rosiwit_slam::WorkingMapFormat;
using rosiwit_slam::WorkingMapLoadResult;
using rosiwit_slam::WorkingMapStatus;

constexpr int kExitIo = 1;
constexpr int kExitUsage = 2;
constexpr int kExitAlreadyU2 = 3;

const char* formatName(WorkingMapFormat f) {
    switch (f) {
        case WorkingMapFormat::IntensityWeight: return "L0 (intensity 当 W, 0~255)";
        case WorkingMapFormat::FloatW: return "L1 (float w, 0~255)";
        case WorkingMapFormat::U2: return "U2 (w + v + flags + wm_version, 0~1)";
        default: return "认不出";
    }
}

const char* statusName(WorkingMapStatus s) {
    switch (s) {
        case WorkingMapStatus::Ok: return "Ok";
        case WorkingMapStatus::NotFound: return "文件不存在";
        case WorkingMapStatus::Unreadable: return "读不了";
        case WorkingMapStatus::Unsupported: return "格式认不出";
        case WorkingMapStatus::Invalid: return "内容非法";
        case WorkingMapStatus::Empty: return "没有有效的点";
        default: return "?";
    }
}

std::int64_t voxelKey(float x, float y, float z, double leaf) {
    const double v = leaf > 0 ? leaf : 0.3;
    const std::int64_t ix = static_cast<std::int64_t>(std::floor(x / v)) & 0x1FFFFF;
    const std::int64_t iy = static_cast<std::int64_t>(std::floor(y / v)) & 0x1FFFFF;
    const std::int64_t iz = static_cast<std::int64_t>(std::floor(z / v)) & 0x1FFFFF;
    return (ix << 42) | (iy << 21) | iz;
}

/// 底图的反射率索引（按体素；同体素多个点时第一个胜出，与此前一致）。读不了返回空表。
std::unordered_map<std::int64_t, float> loadBaseReflectance(const std::string& base_path, double leaf,
                                                            std::size_t& base_pts) {
    std::unordered_map<std::int64_t, float> index;
    base_pts = 0;
    pcl::PointCloud<pcl::PointXYZINormal> base;
    if (pcl::io::loadPCDFile(base_path, base) != 0 || base.empty()) {
        std::cerr << "[map_convert] base unreadable, reflectance left 0\n";
        return index;
    }
    base_pts = base.size();
    index.reserve(base.size() * 2);
    for (const auto& p : base.points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        index.emplace(voxelKey(p.x, p.y, p.z, leaf), p.intensity);
    }
    return index;
}

// 输出必须与输入和只读底图分离，包括经由符号链接、硬链接访问的同一文件。
bool safeDestination(const std::string& path, const std::string& input, const std::string& base) {
    struct stat dst{};
    if (::lstat(path.c_str(), &dst) != 0) return errno == ENOENT;
    if (!S_ISREG(dst.st_mode)) return false;
    for (const auto* src : {&input, &base}) {
        if (src->empty()) continue;
        struct stat st{};
        if (::stat(src->c_str(), &st) == 0 && st.st_dev == dst.st_dev && st.st_ino == dst.st_ino)
            return false;
    }
    return true;
}

bool publishConverted(const std::string& path, const CloudType& points,
                      const std::vector<VoxelMeta>& meta, std::string& err) {
    std::string tmp = path + ".tmp.XXXXXX";
    const int fd = ::mkstemp(&tmp[0]);
    if (fd < 0) { err = std::strerror(errno); return false; }
    ::close(fd);
    try {
        if (rosiwit_slam::saveWorkingMap(tmp, points, meta, &err)) {
            if (::rename(tmp.c_str(), path.c_str()) == 0) return true;
            err = std::strerror(errno);
        }
    } catch (const std::exception& ex) {
        err = ex.what();
    }
    ::unlink(tmp.c_str());
    return false;
}

int usage() {
    std::cerr << "usage: map_convert --old <overlay.pcd> --out <new.pcd> "
                 "[--base <map.pcd>] [--leaf 0.3]\n"
                 "  读三代工作图 (L0 / L1 / U2), 写出 U2。已经是 U2 的输入不迁移 (退出码 3)。\n"
                 "  --base 只对 L0 生效: 按体素回填反射率, 未命中置 0。\n";
    return kExitUsage;
}

}  // namespace

int main(int argc, char** argv) {
    std::string in_path, base_path, out_path;
    double leaf = 0.3;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto next = [&](std::string& dst) {
            if (i + 1 >= argc) return false;
            dst = argv[++i];
            return true;
        };
        if (a == "--old" || a == "--in") {
            if (!next(in_path)) return usage();
        } else if (a == "--base") {
            if (!next(base_path)) return usage();
        } else if (a == "--out") {
            if (!next(out_path)) return usage();
        } else if (a == "--leaf") {
            std::string v;
            if (!next(v)) return usage();
            char* end = nullptr;
            leaf = std::strtod(v.c_str(), &end);
            if (*end || !std::isfinite(leaf) || leaf <= 0) return usage();
        } else {
            return usage();
        }
    }
    if (in_path.empty() || out_path.empty()) return usage();

    // ---- 读：交给核心，三代格式它认 ----
    CloudType points;
    std::vector<VoxelMeta> meta;
    WorkingMapLoadResult info;
    if (!rosiwit_slam::loadWorkingMap(in_path, points, meta, &info)) {
        std::cerr << "[map_convert] cannot read " << in_path << ": " << info.detail
                  << " (" << statusName(info.status) << ")\n";
        return kExitIo;   // 认不出的文件不动：不写出任何东西
    }
    const std::size_t culled = info.points - info.kept;
    std::cout << "[map_convert] input: " << in_path << "\n"
              << "  format: " << formatName(info.format) << "\n"
              << "  points: " << info.points << " read, " << info.kept << " kept"
              << (culled ? " (" + std::to_string(culled) + " dead / non-finite records culled)" : "")
              << ", finite=" << info.finite << ", bad_v=" << info.bad_v << "\n";
    if (info.format == WorkingMapFormat::U2) {
        std::cerr << "[map_convert] input is already U2: nothing to migrate, output not written\n";
        return kExitAlreadyU2;
    }

    // ---- 反射率回填：只对 L0（L1 起文件自带反射率）----
    if (!base_path.empty()) {
        if (info.format == WorkingMapFormat::IntensityWeight) {
            std::size_t base_pts = 0;
            const auto index = loadBaseReflectance(base_path, leaf, base_pts);
            std::size_t hit = 0, finite = 0;
            for (auto& p : points.points) {
                if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
                ++finite;
                const auto it = index.find(voxelKey(p.x, p.y, p.z, leaf));
                if (it != index.end()) {
                    p.intensity = it->second;
                    ++hit;
                } else {
                    p.intensity = 0.0f;
                }
            }
            std::cout << "[map_convert] base: " << base_pts << " pts, " << index.size() << " voxels ("
                      << base_path << ")\n"
                      << "[map_convert] reflectance backfill: " << hit << "/" << finite << " ("
                      << (finite ? 100.0 * hit / finite : 0.0) << "%)\n";
        } else {
            std::cout << "[map_convert] --base ignored: input keeps its own reflectance\n";
        }
    }

    // ---- 统计（格数 0~255；内存里的 w 是 0~1）----
    double sum_ticks = 0.0;
    int min_ticks = 255, max_ticks = 0, alive = 0;
    for (const auto& m : meta) {
        if (!(m.w > 0.0f)) continue;
        const int t = rosiwit_slam::map_evidence::wToTicks(m.w);
        sum_ticks += t;
        min_ticks = std::min(min_ticks, t);
        max_ticks = std::max(max_ticks, t);
        ++alive;
    }
    std::cout << "[map_convert] w (ticks of 255): alive=" << alive
              << " mean=" << (alive ? sum_ticks / alive : 0.0) << " min=" << (alive ? min_ticks : 0)
              << " max=" << (alive ? max_ticks : 0) << "\n";

    // ---- 写：只写 U2 ----
    if (!safeDestination(out_path, in_path, base_path)) {
        std::cerr << "[map_convert] unsafe output path: " << out_path << "\n";
        return kExitIo;
    }
    std::string err;
    if (!publishConverted(out_path, points, meta, err)) {
        std::cerr << "[map_convert] cannot write " << out_path << ": " << err << "\n";
        return kExitIo;
    }
    std::cout << "[map_convert] wrote " << points.size() << " pts -> " << out_path << " (U2)\n";
    return 0;
}
