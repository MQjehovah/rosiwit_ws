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
    const double dt = std::min(.5,t-last_);
    if (t-last_ > .5) { bad_ = good_ = samples_ = 0; }
    samples_ = std::min(samples_+1,10);
    const double ratio = std::max(yaw_limit>0 ? std::fabs(wheel_yaw-gyro)/yaw_limit : 0.,
                                  current_limit>0 ? std::fabs(current)/current_limit : 0.);
    // Fast attack, slow release. Preserve the last restriction across dropouts.
    const double target = std::clamp((ratio-.75)/1.5,0.,1.);
    const double tau = target>severity_ ? .12 : 1.5;
    severity_ += (target-severity_)*(1.-std::exp(-dt/tau));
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
  double confidence(double now) const {
    if (!samples_ || !std::isfinite(now) || now<last_) return 0.;
    return std::min(1., samples_/5.)*std::clamp((.5-(now-last_))/.3,0.,1.);
  }
  double severity() const { return severity_; }
  static int64_t ticks(uint32_t now, uint32_t prev) {
    const uint32_t delta = now-prev;
    return delta <= 0x7fffffffU ? int64_t(delta) : int64_t(delta)-4294967296LL;
  }
private:
  int samples_ = 0;
  double severity_ = 0.;
  double last_ = -1;
  int bad_ = 0, good_ = 0;
  bool limited_ = false;
};

struct AdaptiveLimits {
  double severity = 0, confidence = 1, speed = 1, turn = 1, acceleration = 1;
  void include(const CleaningMotion & channel, double now) {
    const double c = channel.confidence(now);
    confidence = std::min(confidence,c);
    // Missing evidence must never release a restriction. New channels with
    // no samples start conservatively until fresh feedback is established.
    severity = std::max({severity,channel.severity(),.6*(1.-c),
                         channel.limited() ? .6 : 0.});
    speed = 1.-.67*severity;
    turn = 1.-.72*severity;
    acceleration = 1.-.8*severity;
  }
  // Bound acceleration away from zero only. Never delay a braking request.
  double ramp(double requested, double applied, double limit, double dt) const {
    const double initial = applied*requested>0 ? std::fabs(applied) : 0.;
    return std::copysign(std::min(std::fabs(requested),
      initial+std::max(0.,limit*dt)*acceleration), requested);
  }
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
// Coverage rows/headland corners can also be emitted as a short step with a
// sharp heading change instead of a co-located pivot point. Treat those as
// leg boundaries so the rotation executor handles them in place; otherwise
// PurePursuit chases a lookahead point across the cusp and can spin forever,
// especially around an offset drive axle.
inline bool turnEvent(const Pose2D & a, const Pose2D & b) {
  const double d = a.distanceTo(b);
  const double dyaw = std::fabs(std::remainder(b.theta - a.theta, 2*M_PI));
  if (d < 1e-3) { return dyaw > 1e-3; }
  return d < 0.10 && dyaw > 1.0;
}

// Last point of the translating leg, before any co-located yaw change.
inline size_t coverageLegEnd(const Path & path, size_t first) {
  const auto & pts = path.points;
  size_t last = first;
  while (last + 1 < pts.size() && !turnEvent(pts[last].pose, pts[last+1].pose)) ++last;
  return last;
}

struct CoverageTurnStep {
  bool settled;
  int direction;
};

inline CoverageTurnStep coverageTurnStep(double error, double omega, int previous) {
  // The next leg must not start while the chassis is coasting through the target.
  if (std::fabs(error) < 0.06) return {std::fabs(omega) <= 0.10, 0};
  int direction = error > 0.0 ? 1 : -1;
  if (previous && std::fabs(error) > M_PI - 0.25) direction = previous;
  // Brake before reversing after an overshoot, then correct any residual error.
  if (omega * direction < -0.10) return {false, 0};
  return {false, direction};
}

// Scan points intersecting the upcoming sweep, including points near the
// polygon boundary. Limit by arc length so a nearby return row cannot trigger.
template<class Point>
std::vector<Pose2D> coverageObstructions(const std::vector<Pose2D> & route,
    size_t cursor, const std::vector<Point> & scan, double horizon, double half_width, double front)
{
  std::vector<Pose2D> hits;
  if (cursor >= route.size() || !(horizon > 0 && half_width > 0)) return hits;
  const auto & start = route[cursor];
  for (const auto & p : scan) {
    const double range = std::hypot(p.x - start.x, p.y - start.y);
    if (!std::isfinite(range) || range > horizon + half_width) continue;
    double left = horizon;
    for (size_t i = cursor + 1; i < route.size() && left > 0; ++i) {
      const auto & a = route[i-1];
      const double len = a.distanceTo(route[i]);
      if (len < 1e-4) continue;
      const double c = (route[i].x - a.x) / len, s = (route[i].y - a.y) / len;
      const double dx = p.x - a.x, dy = p.y - a.y;
      const double along = c*dx + s*dy;
      if (along >= 0 && along <= std::min(len + front, left) &&
          std::fabs(c*dy - s*dx) <= half_width) {
        hits.emplace_back(p.x, p.y, 0.0);
        break;
      }
      left -= len;
    }
  }
  return hits;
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
