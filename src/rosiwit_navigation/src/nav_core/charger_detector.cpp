#include "rosiwit_navigation/nav_core/charger_detector.hpp"

#include <cmath>
#include <limits>

namespace rosiwit_navigation
{
namespace core
{
namespace
{

double normalizeAngle(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

struct Cluster
{
  int start = -1;
  int end = -1;
  int hits = 0;
};

}  // namespace

ChargerDetector::ChargerDetector(const ChargerDetectorConfig & config)
{
  setConfig(config);
}

void ChargerDetector::setConfig(const ChargerDetectorConfig & config)
{
  config_ = config;
  if (config_.min_cluster_span < 1) config_.min_cluster_span = 1;
  if (!(config_.max_cluster_point_distance > 0.0)) {
    config_.max_cluster_point_distance = 0.01;
  }
  if (config_.min_range < 0.0) config_.min_range = 0.0;
}

ChargerPose ChargerDetector::detect(const std::vector<ChargerScanPoint> & samples,
                                    const Pose2D & robot_pose) const
{
  ChargerPose out;
  std::vector<Cluster> clusters;
  Cluster cur;

  for (size_t idx = 0; idx < samples.size(); ++idx) {
    const ChargerScanPoint & p = samples[idx];
    bool qualifying = p.valid && std::isfinite(p.x) && std::isfinite(p.y) &&
      std::isfinite(p.range) && std::isfinite(p.intensity) &&
      p.range > 0.0 && p.range >= config_.min_range && p.range < config_.max_distance &&
      p.intensity >= config_.intensity_threshold;
    if (qualifying) {
      const double bearing = normalizeAngle(
        std::atan2(p.y - robot_pose.y, p.x - robot_pose.x) - robot_pose.theta);
      if (std::fabs(bearing) >= config_.max_angle) qualifying = false;
    }
    if (!qualifying) continue;

    const int i = static_cast<int>(idx);
    if (cur.start < 0) {
      cur.start = i;
      cur.end = i;
      cur.hits = 1;
      continue;
    }
    const ChargerScanPoint & prev = samples[static_cast<size_t>(cur.end)];
    const double chord = std::hypot(p.x - prev.x, p.y - prev.y);
    // A single missing beam is tolerable, but never count gaps as hits.
    if (i - cur.end <= 2 && chord < config_.max_cluster_point_distance) {
      cur.end = i;
      ++cur.hits;
    } else {
      if (cur.hits - 1 > config_.min_cluster_span) clusters.push_back(cur);
      cur.start = i;
      cur.end = i;
      cur.hits = 1;
    }
  }
  if (cur.start >= 0 && cur.hits - 1 > config_.min_cluster_span) {
    clusters.push_back(cur);
  }
  if (clusters.empty()) return out;

  const Cluster * best = nullptr;
  double min_dist = std::numeric_limits<double>::max();
  for (const Cluster & c : clusters) {
    const double d = 0.5 * (samples[static_cast<size_t>(c.start)].range +
                            samples[static_cast<size_t>(c.end)].range);
    if (d < min_dist) {
      min_dist = d;
      best = &c;
    }
  }
  if (best == nullptr || !std::isfinite(min_dist) || min_dist < config_.min_range) {
    return out;
  }

  const ChargerScanPoint & start = samples[static_cast<size_t>(best->start)];
  const ChargerScanPoint & end = samples[static_cast<size_t>(best->end)];
  out.valid = true;
  out.x = 0.5 * (start.x + end.x);
  out.y = 0.5 * (start.y + end.y);
  out.yaw = std::atan2(start.x - end.x, end.y - start.y);
  // Some lasers enumerate beams clockwise. Keep the normal facing the
  // panel irrespective of scan order.
  if ((out.x-robot_pose.x)*std::cos(out.yaw) + (out.y-robot_pose.y)*std::sin(out.yaw) < 0)
    out.yaw = normalizeAngle(out.yaw + M_PI);
  out.width = std::hypot(end.x-start.x, end.y-start.y);
  out.distance = min_dist;
  return out;
}

}  // namespace core
}  // namespace rosiwit_navigation
