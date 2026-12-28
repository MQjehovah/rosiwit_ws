#include "rosiwit_navigation/nav_core/rgbd_obstacle_filter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rosiwit_navigation
{
namespace core
{
namespace
{

double sanitizeNonNeg(double v, double fallback)
{
  return std::isfinite(v) && v >= 0.0 ? v : fallback;
}

}  // namespace

RgbdObstacleFilter::RgbdObstacleFilter(const RgbdObstacleConfig & config)
{
  setConfig(config);
}

void RgbdObstacleFilter::setConfig(const RgbdObstacleConfig & config)
{
  config_ = config;
  if (!std::isfinite(config_.voxel_size) || config_.voxel_size < 0.01) {
    config_.voxel_size = 0.01;
  }
  config_.min_range = sanitizeNonNeg(config_.min_range, 0.0);
  if (!std::isfinite(config_.max_range) || config_.max_range < config_.min_range) {
    config_.max_range = config_.min_range;
  }
  if (!std::isfinite(config_.min_height)) config_.min_height = 0.0;
  if (!std::isfinite(config_.max_height)) config_.max_height = config_.min_height;
  if (config_.min_height > config_.max_height) {
    std::swap(config_.min_height, config_.max_height);
  }
  if (config_.min_cell_points < 1) config_.min_cell_points = 1;
  if (config_.confirm_window < 1) config_.confirm_window = 1;
  if (config_.confirm_hits < 1) config_.confirm_hits = 1;
  if (config_.confirm_hits > config_.confirm_window) {
    config_.confirm_hits = config_.confirm_window;
  }
  config_.self_margin = sanitizeNonNeg(config_.self_margin, 0.0);
}

void RgbdObstacleFilter::reset()
{
  cells_.clear();
  cycle_ = 0;
}

int64_t RgbdObstacleFilter::keyOf(int ix, int iy)
{
  return static_cast<int64_t>(static_cast<uint32_t>(ix)) << 32 |
         static_cast<int64_t>(static_cast<uint32_t>(iy));
}

double RgbdObstacleFilter::distanceToPolygon(double x, double y, const Footprint & polygon)
{
  double best = std::numeric_limits<double>::max();
  const size_t n = polygon.size();
  for (size_t i = 0; i < n; ++i) {
    const auto & a = polygon[i];
    const auto & b = polygon[(i + 1) % n];
    const double vx = b.first - a.first;
    const double vy = b.second - a.second;
    const double len2 = vx * vx + vy * vy;
    double t = 0.0;
    if (len2 > 1e-12) {
      t = ((x - a.first) * vx + (y - a.second) * vy) / len2;
      t = std::max(0.0, std::min(1.0, t));
    }
    const double px = a.first + t * vx;
    const double py = a.second + t * vy;
    best = std::min(best, std::hypot(x - px, y - py));
  }
  return best;
}

bool RgbdObstacleFilter::insideExpandedFootprint(double local_x, double local_y) const
{
  const Footprint & poly = config_.footprint;
  if (poly.size() < 3) return false;
  bool inside = false;
  for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const double xi = poly[i].first, yi = poly[i].second;
    const double xj = poly[j].first, yj = poly[j].second;
    if (((yi > local_y) != (yj > local_y)) &&
        (local_x < (xj - xi) * (local_y - yi) / (yj - yi) + xi)) {
      inside = !inside;
    }
  }
  if (inside) return true;
  return distanceToPolygon(local_x, local_y, poly) <= config_.self_margin;
}

std::vector<Point3D> RgbdObstacleFilter::process(
  const std::vector<Point3D> & map_points,
  const Point3D & sensor_origin,
  const RgbdRobotPose & robot_pose)
{
  ++cycle_;
  if (cycle_ == 0) cycle_ = 1;  // 溢出保护 (实际不会到达)

  const double voxel = config_.voxel_size;
  const double cos_yaw = std::cos(robot_pose.yaw);
  const double sin_yaw = std::sin(robot_pose.yaw);
  const double min_range2 = config_.min_range * config_.min_range;
  const double max_range2 = config_.max_range * config_.max_range;

  std::unordered_map<int64_t, FrameHit> frame_hits;
  frame_hits.reserve(map_points.size());
  for (const auto & p : map_points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;

    const double sx = p.x - sensor_origin.x;
    const double sy = p.y - sensor_origin.y;
    const double sz = p.z - sensor_origin.z;
    const double range2 = sx * sx + sy * sy + sz * sz;
    if (!(range2 >= min_range2 && range2 <= max_range2)) continue;

    const double height = p.z - robot_pose.z;
    if (height < config_.min_height || height > config_.max_height) continue;

    const double wx = p.x - robot_pose.x;
    const double wy = p.y - robot_pose.y;
    const double local_x = cos_yaw * wx + sin_yaw * wy;
    const double local_y = -sin_yaw * wx + cos_yaw * wy;
    if (insideExpandedFootprint(local_x, local_y)) continue;

    const int ix = static_cast<int>(std::floor(p.x / voxel));
    const int iy = static_cast<int>(std::floor(p.y / voxel));
    FrameHit & hit = frame_hits[keyOf(ix, iy)];
    if (hit.count == 0) {
      hit.ix = ix;
      hit.iy = iy;
    }
    ++hit.count;
    hit.z_sum += p.z;
  }

  for (const auto & entry : frame_hits) {
    const FrameHit & hit = entry.second;
    if (hit.count < config_.min_cell_points) continue;
    Cell & cell = cells_[entry.first];
    cell.ix = hit.ix;
    cell.iy = hit.iy;
    cell.z = hit.z_sum / static_cast<double>(hit.count);
    cell.hits.push_back(cycle_);
  }

  std::vector<Point3D> out;
  const uint64_t window = static_cast<uint64_t>(config_.confirm_window);
  const size_t min_hits = static_cast<size_t>(config_.confirm_hits);
  for (auto it = cells_.begin(); it != cells_.end();) {
    Cell & cell = it->second;
    while (!cell.hits.empty() &&
           cell.hits.front() + window <= cycle_) {
      cell.hits.pop_front();
    }
    if (cell.hits.empty()) {
      it = cells_.erase(it);
      continue;
    }
    if (cell.hits.size() >= min_hits) {
      Point3D p;
      p.x = (static_cast<double>(cell.ix) + 0.5) * voxel;
      p.y = (static_cast<double>(cell.iy) + 0.5) * voxel;
      p.z = cell.z;
      out.push_back(p);
    }
    ++it;
  }

  std::sort(out.begin(), out.end(), [&robot_pose](const Point3D & a, const Point3D & b) {
    const double da = (a.x - robot_pose.x) * (a.x - robot_pose.x) +
                      (a.y - robot_pose.y) * (a.y - robot_pose.y);
    const double db = (b.x - robot_pose.x) * (b.x - robot_pose.x) +
                      (b.y - robot_pose.y) * (b.y - robot_pose.y);
    if (da != db) return da < db;
    if (a.x != b.x) return a.x < b.x;
    if (a.y != b.y) return a.y < b.y;
    return a.z < b.z;
  });
  if (out.size() > config_.max_points) out.resize(config_.max_points);
  return out;
}

}  // namespace core
}  // namespace rosiwit_navigation
