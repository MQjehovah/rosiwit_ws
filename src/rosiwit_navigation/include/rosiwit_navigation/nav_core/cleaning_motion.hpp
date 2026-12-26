#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>
#include "rosiwit_navigation/nav_core/types.hpp"

namespace rosiwit_navigation { namespace core {

// Hysteretic derating, evaluated only on independent fresh samples. A wheel/IMU
// mismatch is diagnostic evidence, not a calibrated friction measurement.
class CleaningMotion
{
public:
  void observe(double t, double wheel_yaw, double gyro, double current,
               double yaw_limit, double current_limit)
  {
    if (!std::isfinite(t) || !std::isfinite(wheel_yaw) || !std::isfinite(gyro) ||
        !std::isfinite(current) || t <= last_) return;
    if (t-last_ > 0.5) { bad_ = good_ = 0; }
    last_ = t;
    const bool high = (yaw_limit > 0 && std::fabs(wheel_yaw-gyro) > yaw_limit) ||
                      (current_limit > 0 && std::fabs(current) > current_limit);
    if (high) {
      good_ = 0;
      if (++bad_ >= 3) { limited_ = true; bad_ = 3; }
    } else {
      bad_ = 0;
      if (++good_ >= 10) { limited_ = false; good_ = 10; }
    }
  }
  bool limited() const { return limited_; }
  static int64_t ticks(uint32_t now, uint32_t prev) {
    const uint32_t delta = now-prev;
    return delta <= 0x7fffffffU ? int64_t(delta) : int64_t(delta)-4294967296LL;
  }
private:
  double last_ = -1;
  int bad_ = 0, good_ = 0;
  bool limited_ = false;
};

// Preserve direction/curvature when a wheel reaches its linear speed bound.
inline void limitWheels(double track, double limit, double & v, double & w)
{
  if (!(track > 0 && limit > 0)) return;
  const double peak = std::fabs(v) + std::fabs(w)*track/2;
  if (peak > limit) { v *= limit/peak; w *= limit/peak; }
}

// Geometry only. A speed of zero may be a normal braking sample.
inline bool turnEvent(const Pose2D & a, const Pose2D & b) {
  return a.distanceTo(b) < 1e-3 && std::fabs(std::remainder(b.theta-a.theta,2*M_PI)) > 1e-3;
}

inline size_t obstructionIndex(const std::vector<Pose2D> & route, const Pose2D & pose,
                               size_t cursor, double distance)
{
  if (route.empty()) return 0;
  size_t i = std::min(cursor, route.size()-1);
  double best = pose.distanceTo(route[i]), travel = 0;
  for (size_t k=i+1; k<route.size(); ++k) {
    travel += route[k].distanceTo(route[k-1]);
    if (travel > 1.0) break;
    const double d = pose.distanceTo(route[k]);
    if (d < best) { i=k; best=d; }
  }
  while (distance > 0 && i+1<route.size()) {
    distance -= route[i+1].distanceTo(route[i]);
    ++i;
  }
  return i;
}
}}
