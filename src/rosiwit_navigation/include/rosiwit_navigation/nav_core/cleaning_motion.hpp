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

// State is committed only after the final safety gate. A stop or a tighter
// external speed cap always takes precedence over the comfort envelope.
class WheelEnvelope
{
public:
  void reset() { *this = WheelEnvelope{}; }

  void project(double track, double speed, double accel, double jerk, double dt,
               double & v, double & w) const {
    if (!(track > 0 && speed > 0 && accel > 0 && dt > 0) ||
        !std::isfinite(track+speed+accel+jerk+dt+v+w) || jerk < 0) {
      v = w = 0;
      return;
    }
    if (v == 0 && w == 0) return;
    limitWheels(track, speed, v, w);
    double next[2];
    for (int i=0; i<2; ++i) {
      const double target = v + (i ? 1 : -1)*w*track/2;
      double lo = -accel, hi = accel;
      if (jerk > 0) {
        // Reserve room to ramp acceleration back to zero before saturation.
        auto bound = [&](double room) {
          const double step = jerk*dt;
          return std::sqrt(step*step + 2*jerk*std::max(0.,room)) - step;
        };
        lo = std::max(lo, std::max(a_[i]-jerk*dt, -bound(speed+u_[i])));
        hi = std::min(hi, std::min(a_[i]+jerk*dt, bound(speed-u_[i])));
        if (lo > hi) { // changed dt or externally clipped previous command
          lo = hi = std::max(-accel, std::min(accel, a_[i] > 0 ? lo : hi));
        }
      }
      const double a = std::max(lo,std::min(hi,(target-u_[i])/dt));
      next[i] = std::max(-speed,std::min(speed,u_[i]+dt*a));
    }
    v = (next[0]+next[1])/2;
    w = (next[1]-next[0])/track;
  }

  void applied(double track, double dt, double v, double w) {
    if (!(dt > 0) || (v == 0 && w == 0)) { reset(); return; }
    for (int i=0; i<2; ++i) {
      const double u = v + (i ? 1 : -1)*w*track/2;
      a_[i] = (u-u_[i])/dt;
      u_[i] = u;
    }
  }
private:
  double u_[2]{}, a_[2]{};
};

inline bool freshCommand(uint64_t generation, uint64_t current, int64_t start_ms,
                         int64_t now_ms, double timeout) {
  return generation == current && now_ms >= start_ms &&
         (timeout <= 0 || now_ms-start_ms < 1000.*timeout);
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
