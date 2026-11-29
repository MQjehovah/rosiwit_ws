// src/tools/map_convert.cpp
//
// 工作图格式迁移工具 (2026-11-30)
//   旧: map.overlay.pcd 用 intensity 存持久度 w (float 0..255)
//   新: intensity = 反射率; w / flags 作为独立字段
//
// 用法:
//   map_convert --old map.overlay.pcd --base map.pcd --out map.new.pcd
//   (--base 可选: 用于按体素回填反射率; 未命中的点 intensity 置 0)
//
// 回填口径: 把 map.pcd 按 leaf(默认 0.3m) 建体素索引 -> 反射率,
//           overlay 每个点用自身体素 key 查一次; 命中即用底图的值。

#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <string>
#include <unordered_map>

namespace {

// 新格式点: 标准字段 + w + flags
struct EIGEN_ALIGN16 MapPointW {
  PCL_ADD_POINT4D;
  float intensity = 0.0f;
  float normal_x = 0.0f;
  float normal_y = 0.0f;
  float normal_z = 0.0f;
  float curvature = 0.0f;
  float w = 0.0f;
  std::uint8_t flags = 0;
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

}  // namespace

POINT_CLOUD_REGISTER_POINT_STRUCT(
    MapPointW, (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)
                   (float, normal_x, normal_x)(float, normal_y, normal_y)
                       (float, normal_z, normal_z)(float, curvature, curvature)
                           (float, w, w)(std::uint8_t, flags, flags))

namespace {

std::int64_t voxelKey(float x, float y, float z, double leaf) {
  const double v = leaf > 0 ? leaf : 0.3;
  const std::int64_t ix = static_cast<std::int64_t>(std::floor(x / v)) & 0x1FFFFF;
  const std::int64_t iy = static_cast<std::int64_t>(std::floor(y / v)) & 0x1FFFFF;
  const std::int64_t iz = static_cast<std::int64_t>(std::floor(z / v)) & 0x1FFFFF;
  return (ix << 42) | (iy << 21) | iz;
}

int usage() {
  std::cerr << "usage: map_convert --old <overlay.pcd> --out <new.pcd> "
               "[--base <map.pcd>] [--leaf 0.3]\n";
  return 2;
}

}  // namespace

int main(int argc, char** argv) {
  std::string old_path, base_path, out_path;
  double leaf = 0.3;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&](std::string& dst) {
      if (i + 1 >= argc) return false;
      dst = argv[++i];
      return true;
    };
    if (a == "--old") { if (!next(old_path)) return usage(); }
    else if (a == "--base") { if (!next(base_path)) return usage(); }
    else if (a == "--out") { if (!next(out_path)) return usage(); }
    else if (a == "--leaf") {
      std::string v; if (!next(v)) return usage();
      leaf = std::atof(v.c_str());
    } else return usage();
  }
  if (old_path.empty() || out_path.empty()) return usage();

  pcl::PointCloud<pcl::PointXYZINormal> old_cloud;
  if (pcl::io::loadPCDFile(old_path, old_cloud) != 0 || old_cloud.empty()) {
    std::cerr << "[map_convert] cannot read " << old_path << "\n";
    return 1;
  }
  std::cout << "[map_convert] old: " << old_cloud.size() << " pts ("
            << old_path << ")\n";

  // 底图反射率索引 (按体素)
  std::unordered_map<std::int64_t, float> base_intensity;
  if (!base_path.empty()) {
    pcl::PointCloud<pcl::PointXYZINormal> base;
    if (pcl::io::loadPCDFile(base_path, base) == 0 && !base.empty()) {
      base_intensity.reserve(base.size() * 2);
      for (const auto& p : base.points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        base_intensity.emplace(voxelKey(p.x, p.y, p.z, leaf), p.intensity);
      }
      std::cout << "[map_convert] base: " << base.size() << " pts, "
                << base_intensity.size() << " voxels (" << base_path << ")\n";
    } else {
      std::cerr << "[map_convert] base unreadable, reflectance left 0\n";
    }
  }

  pcl::PointCloud<MapPointW> out;
  out.reserve(old_cloud.size());
  std::size_t hit = 0, finite = 0;
  double w_sum = 0.0, w_min = 1e9, w_max = -1e9;
  for (const auto& p : old_cloud.points) {
    MapPointW q;
    q.x = p.x; q.y = p.y; q.z = p.z;
    q.normal_x = p.normal_x; q.normal_y = p.normal_y; q.normal_z = p.normal_z;
    q.curvature = p.curvature;
    // 旧格式: intensity 就是持久度 w
    q.w = p.intensity;
    q.flags = 0;
    if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
      ++finite;
      auto it = base_intensity.find(voxelKey(p.x, p.y, p.z, leaf));
      if (it != base_intensity.end()) { q.intensity = it->second; ++hit; }
      else { q.intensity = 0.0f; }
    } else {
      q.intensity = 0.0f;
    }
    if (q.w > 0.0f) { w_sum += q.w; if (q.w < w_min) w_min = q.w; if (q.w > w_max) w_max = q.w; }
    out.push_back(q);
  }
  out.width = static_cast<std::uint32_t>(out.size());
  out.height = 1;
  out.is_dense = false;

  if (pcl::io::savePCDFileBinary(out_path, out) != 0) {
    std::cerr << "[map_convert] cannot write " << out_path << "\n";
    return 1;
  }

  std::cout << "[map_convert] wrote " << out.size() << " pts -> " << out_path << "\n"
            << "[map_convert] reflectance backfill: " << hit << "/" << finite
            << " (" << (finite ? 100.0 * hit / finite : 0.0) << "%)\n"
            << "[map_convert] w>0: mean="
            << (w_max >= 0 ? w_sum / std::max<std::size_t>(1, out.size()) : 0.0)
            << " min=" << (w_max >= 0 ? w_min : 0.0)
            << " max=" << (w_max >= 0 ? w_max : 0.0) << "\n";
  return 0;
}
