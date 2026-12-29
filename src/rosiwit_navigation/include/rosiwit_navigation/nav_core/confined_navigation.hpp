#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>
#include "rosiwit_navigation/nav_core/footprint.hpp"
#include "rosiwit_navigation/nav_core/edge_cleaning.hpp"

namespace rosiwit_navigation { namespace core {

using BodyScan = std::vector<std::pair<double, double>>;

// Equal longitudinal weights prevent a dense door jamb from dominating a fit.
// Require two parallel walls observed over the same section of the passage.
inline bool guideNarrowPassage(const BodyScan & scan, const FootprintBounds & body,
                              double speed_limit, VelocityCommand & cmd)
{
  const double v = cmd.linear_x;
  if (!(speed_limit > 0 && v >= .05) || std::fabs(cmd.angular_z) > std::min(.24, v) ||
      !std::isfinite(cmd.angular_z + v)) return false;
  const double half = std::max(body.max_y, -body.min_y);
  if (!(half > 0 && body.max_x > 0)) return false;
  std::array<BodyScan::value_type, 14> left{}, right{};
  for (auto p : scan) {
    const double x = p.first, y = p.second;
    if (!std::isfinite(x+y)) return false;
    if (x < -.30 || x >= 1.38) continue;
    if (std::fabs(y) < half+.02 && x >= body.max_x && x < body.max_x+.55) return false;
    if (std::fabs(y) < half-.08 || std::fabs(y) > half+.40) continue;
    const size_t idx = static_cast<size_t>((x+.30)/.12);
    if (idx >= left.size()) continue;
    auto & bin = y > 0 ? left[idx] : right[idx];
    if (!bin.second || std::fabs(y)<std::fabs(bin.second)) bin = p;
  }
  BodyScan l,r;
  int last=-1;
  for (int i=0; i<static_cast<int>(left.size()); ++i) {
    if (!left[i].second || !right[i].second) continue;
    if (last<0 ? i>4 : i-last>3) return false;
    last=i;
    l.push_back(left[i]); r.push_back(right[i]);
  }
  EdgeCleaningConfig fit;
  fit.min_support=.60;
  fit.max_residual=.018;
  EdgeLine a,b;
  if (l.size()<6 || last<7 || !fitEdgeLine(l,1,fit,a) || !fitEdgeLine(r,-1,fit,b) ||
      std::fabs(a.tangent_y-b.tangent_y)>.055 || std::fabs(a.tangent_y)>.22 ||
      std::fabs(b.tangent_y)>.22) return false;
  const double spare = a.gap+b.gap-2*half;
  if (spare < .05 || spare > .46) return false;
  const double heading = std::atan2(a.tangent_y+b.tangent_y,a.tangent_x+b.tangent_x);
  const double speed = std::min(v, speed_limit);
  const double turn = std::clamp(speed*(3.0*heading+1.5*(a.gap-b.gap)), -.16, .16);
  const double w = .15*cmd.angular_z*speed/v + .85*turn;
  // Check all measured points against the offset front and rear overhang.
  for (int i=0; i<=8; ++i) {
    const double t=.1*i, h=w*t, c=std::cos(h), s=std::sin(h);
    const double x=speed*t*std::cos(.5*h), y=speed*t*std::sin(.5*h);
    for (auto p : scan) {
      const double dx=p.first-x, dy=p.second-y;
      const double bx=c*dx+s*dy, by=-s*dx+c*dy;
      if (bx>=body.min_x-.02 && bx<=body.max_x+.02 &&
          by>=body.min_y-.02 && by<=body.max_y+.02) return false;
    }
  }
  cmd.linear_x = speed;
  cmd.angular_z = w;
  return true;
}

// Check the farthest corner of an offset chassis for a complete revolution.
// Unknown cells, map borders and partially intersected cells cannot be used.
inline bool turnDiskClear(const Costmap & map, const Pose2D & p, double radius)
{
  const double res=map.resolution;
  if (!(radius>0 && res>0) || !std::isfinite(radius+res+p.x+p.y+map.origin_x+map.origin_y) ||
      map.data.empty() || map.data.size()!=static_cast<size_t>(map.width)*map.height) return false;
  const double x=p.x-map.origin_x, y=p.y-map.origin_y;
  if (x<=radius || y<=radius || x+radius>=map.width*res || y+radius>=map.height*res) return false;
  for (int iy=static_cast<int>((y-radius)/res); iy<=(y+radius)/res; ++iy) {
    for (int ix=static_cast<int>((x-radius)/res); ix<=(x+radius)/res; ++ix) {
      const int cost=map.data[static_cast<size_t>(iy)*map.width+ix];
      if (cost>=0 && cost<100) continue;
      const double dx=std::max(0.,std::fabs(x-(ix+.5)*res)-.5*res);
      const double dy=std::max(0.,std::fabs(y-(iy+.5)*res)-.5*res);
      if (dx*dx+dy*dy<=radius*radius) return false;
    }
  }
  return true;
}

inline bool rearObserved(const BodyScan & scan, double distance, const FootprintBounds & body)
{
  const double half=std::max(-body.min_y,body.max_y)+.04;
  const double depth=distance-body.min_x+.10;
  unsigned seen=0;
  for (const auto & p : scan) {
    if (!std::isfinite(p.first+p.second)) return false;
    if (p.first>=0) continue;
    if (-p.first<=depth && std::fabs(p.second)<=half) return false;
    if (-p.first<=depth) continue;
    const double lateral=p.second*depth/(-p.first);
    if (std::fabs(lateral)>half) continue;
    seen |= std::fabs(lateral)<half*.25 ? 1u : (lateral>0 ? 2u : 4u);
  }
  return seen==7u;
}

inline bool turnScanClear(const BodyScan & scan, double back, double radius)
{
  if (scan.empty()) return false;
  for (const auto & p : scan) {
    const double x=p.first+back, y=p.second;
    if (!std::isfinite(x+y) || x*x+y*y<=radius*radius) return false;
  }
  return true;
}

// The caller also checks the translating footprint and revalidates at rest.
inline double findTurnPocket(const Costmap & map, const BodyScan & scan,
                             const Pose2D & start, const FootprintBounds & body,
                             double radius, double max_back)
{
  for (int i=0; i<=20 && .10*i<=max_back+1e-6; ++i) {
    const double back=.10*i;
    if (i && back<.30) continue;
    if (i && !rearObserved(scan,back,body)) continue;
    const Pose2D center(start.x-back*std::cos(start.theta),start.y-back*std::sin(start.theta),start.theta);
    if (turnScanClear(scan,back,radius) && turnDiskClear(map,center,radius)) return back;
  }
  return -1.;
}

// A transient CLEAR or a repeated zero command must not reset the deadline.
struct BlockedProgress {
  double since=-1.;
  Pose2D anchor;
  void begin(const Pose2D & pose,double now) {
    if (since<0) { since=now; anchor=pose; }
  }
  bool expired(const Pose2D & pose,double now,double timeout) {
    if (since<0) return false;
    if (pose.distanceTo(anchor)>.35) { since=-1.; return false; }
    return timeout>0 && now-since>=timeout;
  }
};

}}  // namespace rosiwit_navigation::core
