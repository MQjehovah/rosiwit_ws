// ============================================================
// int64 网格体素降采样（质心 + 颜色平均）
//
// 为什么不用 pcl::VoxelGrid：
//   它用 int32 网格索引，当 (extent/leaf)^3 超过 int32 时索引溢出，
//   结果会塌成极少几个点（比"返回原始点云"更糟，地图直接看不见）。
//   实测一段 181 s 的 NTU 序列（场景约 100 m、leaf 0.1 m）会从 25 M 点
//   塌到 3893 点。
//
// 这里每个轴 21 bit（|index| <= 2^20-1，1 cm 叶节点约 ±10 km），
// 三个轴打包进一个 int64 key，不会溢出；非有限值直接丢弃。
// ============================================================
#ifndef ROSIWIT_SLAM__VOXEL_DOWNSAMPLE_H_
#define ROSIWIT_SLAM__VOXEL_DOWNSAMPLE_H_

#include <cmath>
#include <cstdint>
#include <unordered_map>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace rosiwit_slam {

namespace voxel_detail {

struct VoxelAccum
{
  double x = 0.0, y = 0.0, z = 0.0;
  double r = 0.0, g = 0.0, b = 0.0;
  uint32_t n = 0;
};

inline int64_t voxelKey(int64_t ix, int64_t iy, int64_t iz)
{
  constexpr int64_t kMask = (1LL << 21) - 1;
  return ((ix & kMask) << 42) | ((iy & kMask) << 21) | (iz & kMask);
}

}  // namespace voxel_detail

/// 体素降采样（每个体素取质心与平均颜色）。leaf <= 0 时原样拷贝。
inline void voxelDownsampleRGB(const pcl::PointCloud<pcl::PointXYZRGB> & in,
                               double leaf,
                               pcl::PointCloud<pcl::PointXYZRGB> & out)
{
  out.clear();
  if (leaf <= 0.0 || in.empty()) {
    out = in;
    return;
  }

  const double inv_leaf = 1.0 / leaf;
  const int64_t limit = (1LL << 20) - 1;
  std::unordered_map<int64_t, voxel_detail::VoxelAccum> voxels;
  voxels.reserve(in.size() / 4 + 1);

  for (const auto & p : in.points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {continue;}
    const int64_t ix = static_cast<int64_t>(std::floor(p.x * inv_leaf));
    const int64_t iy = static_cast<int64_t>(std::floor(p.y * inv_leaf));
    const int64_t iz = static_cast<int64_t>(std::floor(p.z * inv_leaf));
    if (ix < -limit || ix > limit || iy < -limit || iy > limit || iz < -limit || iz > limit) {
      continue;
    }
    voxel_detail::VoxelAccum & a = voxels[voxel_detail::voxelKey(ix, iy, iz)];
    a.x += p.x;
    a.y += p.y;
    a.z += p.z;
    a.r += p.r;
    a.g += p.g;
    a.b += p.b;
    ++a.n;
  }

  out.reserve(voxels.size());
  for (const auto & kv : voxels) {
    const voxel_detail::VoxelAccum & a = kv.second;
    if (a.n == 0) {continue;}
    pcl::PointXYZRGB p;
    p.x = static_cast<float>(a.x / a.n);
    p.y = static_cast<float>(a.y / a.n);
    p.z = static_cast<float>(a.z / a.n);
    p.r = static_cast<uint8_t>(a.r / a.n);
    p.g = static_cast<uint8_t>(a.g / a.n);
    p.b = static_cast<uint8_t>(a.b / a.n);
    out.push_back(p);
  }
  out.width = static_cast<uint32_t>(out.size());
  out.height = 1;
  out.is_dense = false;
}

/// 流式彩色体素累加器: 逐帧 add(), 不再保存原始彩色点云, 也不需要在运行期对整张图
/// 反复做 voxelDownsampleRGB (那会在 ARM 上对 6M~12M 点做一次数秒的 hash 重建,
/// 而且调用点在跟踪线程持 core_mu_ 期间 -> 输入队列打满丢 IMU 发散).
/// 每个体素只保留下标与累加均值, 内存随实际占据体素数有界增长.
class VoxelAccumulatorRGB {
 public:
  struct Acc {
    float x = 0, y = 0, z = 0;
    float r = 0, g = 0, b = 0;
    uint32_t n = 0;
  };

  explicit VoxelAccumulatorRGB(double leaf) : leaf_(leaf > 0.0 ? leaf : 0.1) {}

  inline void addPoint(float px, float py, float pz, uint8_t pr, uint8_t pg, uint8_t pb) {
    if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {return;}
    const double inv_leaf = 1.0 / leaf_;
    const int64_t ix = static_cast<int64_t>(std::floor(px * inv_leaf));
    const int64_t iy = static_cast<int64_t>(std::floor(py * inv_leaf));
    const int64_t iz = static_cast<int64_t>(std::floor(pz * inv_leaf));
    if (ix < -kLimit || ix > kLimit || iy < -kLimit || iy > kLimit || iz < -kLimit || iz > kLimit) {
      return;
    }
    Acc & a = voxels_[voxel_detail::voxelKey(ix, iy, iz)];
    a.x += px;
    a.y += py;
    a.z += pz;
    a.r += pr;
    a.g += pg;
    a.b += pb;
    ++a.n;
  }

  void add(const pcl::PointCloud<pcl::PointXYZRGB> & cloud) {
    for (const auto & p : cloud.points) addPoint(p.x, p.y, p.z, p.r, p.g, p.b);
  }

  void emit(pcl::PointCloud<pcl::PointXYZRGB> & out) const {
    out.clear();
    out.reserve(voxels_.size());
    for (const auto & kv : voxels_) {
      const Acc & a = kv.second;
      if (a.n == 0) {continue;}
      pcl::PointXYZRGB p;
      p.x = a.x / static_cast<float>(a.n);
      p.y = a.y / static_cast<float>(a.n);
      p.z = a.z / static_cast<float>(a.n);
      p.r = static_cast<uint8_t>(a.r / static_cast<float>(a.n));
      p.g = static_cast<uint8_t>(a.g / static_cast<float>(a.n));
      p.b = static_cast<uint8_t>(a.b / static_cast<float>(a.n));
      out.push_back(p);
    }
    out.width = static_cast<uint32_t>(out.size());
    out.height = 1;
    out.is_dense = false;
  }

  bool empty() const { return voxels_.empty(); }
  size_t size() const { return voxels_.size(); }
  void clear() { voxels_.clear(); }

 private:
  static constexpr int64_t kLimit = (1LL << 20) - 1;
  double leaf_;
  std::unordered_map<int64_t, Acc> voxels_;
};


/// 流式体素累加器 (与 voxelDownsampleXYZI 同一结果): 多片点云可以逐片加入, 不必先拼成
/// 一整张点云. 全量地图重建时省掉那份 35M 点 (~1.7GB) 的临时拼接点云, 降低峰值内存.
class VoxelAccumulatorXYZI {
 public:
  struct Acc { double x = 0, y = 0, z = 0, i = 0; uint32_t n = 0; };

  explicit VoxelAccumulatorXYZI(double leaf) : leaf_(leaf) {}
  void reserve(size_t expected_points) { voxels_.reserve(expected_points / 4 + 1); }

  inline void add(float px, float py, float pz, float pi) {
    if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {return;}
    const double inv_leaf = 1.0 / leaf_;
    const int64_t ix = static_cast<int64_t>(std::floor(px * inv_leaf));
    const int64_t iy = static_cast<int64_t>(std::floor(py * inv_leaf));
    const int64_t iz = static_cast<int64_t>(std::floor(pz * inv_leaf));
    if (ix < -kLimit || ix > kLimit || iy < -kLimit || iy > kLimit || iz < -kLimit || iz > kLimit) {
      return;
    }
    Acc & a = voxels_[voxel_detail::voxelKey(ix, iy, iz)];
    a.x += px; a.y += py; a.z += pz; a.i += pi; ++a.n;
  }

  void add(const pcl::PointCloud<pcl::PointXYZINormal> & cloud) {
    for (const auto & p : cloud.points) {add(p.x, p.y, p.z, p.intensity);}
  }

  void emit(pcl::PointCloud<pcl::PointXYZINormal> & out) const {
    out.clear();
    out.reserve(voxels_.size());
    for (const auto & kv : voxels_) {
      const Acc & a = kv.second;
      if (a.n == 0) {continue;}
      pcl::PointXYZINormal p;
      p.x = static_cast<float>(a.x / a.n);
      p.y = static_cast<float>(a.y / a.n);
      p.z = static_cast<float>(a.z / a.n);
      p.intensity = static_cast<float>(a.i / a.n);
      out.push_back(p);
    }
    out.width = static_cast<uint32_t>(out.size());
    out.height = 1;
    out.is_dense = false;
  }

 private:
  static constexpr int64_t kLimit = (1LL << 20) - 1;
  double leaf_;
  std::unordered_map<int64_t, Acc> voxels_;
};

/// 同 voxelDownsampleRGB, 但作用于 PointXYZINormal (地图点云): 质心平均 + 强度平均.
/// 关键帧回头重投影重建全图时 (611 帧 x 1.6 万点) 必须用 int64 key 的版本:
/// pcl::VoxelGrid 在"含少量远点 + 0.3 m 叶节点"时 int32 索引会溢出并静默返回原始点云,
/// 实测把 10.1 M 点原样写盘 (193 MB).
inline void voxelDownsampleXYZI(const pcl::PointCloud<pcl::PointXYZINormal> & in,
                                double leaf,
                                pcl::PointCloud<pcl::PointXYZINormal> & out)
{
  out.clear();
  if (leaf <= 0.0 || in.empty()) {
    out = in;
    return;
  }
  VoxelAccumulatorXYZI acc(leaf);
  acc.reserve(in.size());
  acc.add(in);
  acc.emit(out);
}

}  // namespace rosiwit_slam

#endif  // ROSIWIT_SLAM__VOXEL_DOWNSAMPLE_H_
