#pragma once
#include "rosiwit_navigation/nav_core/edge_cleaning.hpp"

namespace rosiwit_navigation { namespace core {

// Work in a mirrored left-wall frame. A hypothesis is rebuilt from the
// current scan on every call. Old endpoints alone never authorize travel.
inline EdgeCleaningCommand followBoundary(const Pose2D & pose, int side,
    const std::vector<std::pair<double,double>> & points, double now,
    const EdgeCleaningConfig & cfg, EdgeCleaningState & state)
{
  using Point = std::pair<double,double>;
  auto lost = [&](const char * reason) {
    state.reason = reason;
    state.tracking = false;
    state.lost = true;
    EdgeCleaningCommand out;
    out.reason = reason;
    return out;
  };
  if (cfg.body.size()<3 || points.size()<4 || points.size()>8192 ||
      !std::isfinite(now) || (side!=1 && side!=-1)) return lost("insufficient_scan");
  double front=0, rear=0, width=0;
  for (auto p : cfg.body) {
    front=std::max(front,p.first);
    rear=std::max(rear,-p.first);
    width=std::max(width,std::fabs(p.second));
  }
  const double pad=cfg.min_clearance+.015;
  std::vector<Point> wall;
  for (auto p : points) {
    if (!std::isfinite(p.first+p.second)) return lost("invalid_scan");
    if (side*p.second>.03 && side*p.second<1.5) wall.push_back({p.first,side*p.second});
  }
  if (wall.size()<4) return lost("no_wall");
  std::sort(wall.begin(),wall.end());
  // Search side-facing lines through a bounded set of scan anchors. Reject
  // a far wall seen through a doorway if nearer aligned returns exist.
  double best=-1;
  EdgeLine line;
  std::vector<Point> support;
  const size_t step=std::max<size_t>(1,wall.size()/16);
  std::vector<Point> inliers;
  inliers.reserve(wall.size());
  for (size_t i=0;i<wall.size();i+=step) {
    for (size_t j=i+1;j<wall.size();j+=step) {
      const double dx=wall[j].first-wall[i].first;
      if (dx<.75*cfg.min_support) continue;
      const double m=(wall[j].second-wall[i].second)/dx;
      if (std::fabs(m)>1.3) continue;
      const double b=wall[i].second-m*wall[i].first;
      inliers.clear();
      for (auto p : wall) if (std::fabs(p.second-b-m*p.first)<.035) inliers.push_back(p);
      EdgeLine fit;
      if (inliers.size()<4 || !fitEdgeLine(inliers,1,cfg,fit) ||
          fit.confidence<cfg.min_confidence) continue;
      const double reach=std::max({0.,inliers.front().first,-inliers.back().first});
      const double score=3+fit.confidence+.3*std::min(.6,fit.support)-fit.gap-2*reach;
      if (score>best) { best=score; line=fit; support.swap(inliers); }
    }
  }
  if (support.empty()) return lost("no_supported_boundary");
  const double tx=line.tangent_x, ty=line.tangent_y;
  auto along=[&](Point p) { return tx*p.first+ty*p.second; };
  auto across=[&](Point p) { return tx*p.second-ty*p.first; };
  double end=along(support.back());
  bool door=false;
  for (size_t i=1;i<support.size();++i) {
    const double gap=along(support[i])-along(support[i-1]);
    // Once the rear overhang has cleared an opening, losing its first
    // jamb at the edge of the scan must not invalidate the new wall.
    const double rear_extent=rear*tx+width*std::fabs(ty)+pad;
    if (gap<=.18 || along(support[i]) < -rear_extent) continue;
    if (gap>1.05 || i<3 || support.size()-i<3 ||
        along(support[i-1])-along(support.front())<.12 ||
        end-along(support[i])<.12) return lost("unbounded_gap");
    door=true;
  }
  if (along(support.front())>.22 || end<-.15) return lost("no_near_wall");
  // A perpendicular run near the wall end distinguishes an inside corner
  // from the outside of a pillar. A free end is not evidence of a turn.
  double inner=0, outer=0;
  size_t in=0, out=0;
  for (auto p : wall) {
    if (std::fabs(along(p)-end)>.065) continue;
    const double offset=across(p)-line.gap;
    if (offset<-.05) { ++in; inner=std::max(inner,-offset); }
    if (offset>.05) { ++out; outer=std::max(outer,offset); }
  }
  const bool concave=in>=4 && inner>=cfg.min_support;
  const bool convex=out>=4 && outer>=cfg.min_support;
  if (convex && concave) return lost("ambiguous_corner");
  if (!convex && !concave && end<.15) return lost("open_end");
  for (auto & p : support) p.second*=side;
  auto cmd=computeEdgeCommand(pose,side,support,now,cfg,state);
  if (!cmd.tracking) return cmd;
  auto & u=cmd.command;
  if (door) {
    u.linear_x=std::min(u.linear_x,.14);
    state.reason="doorway";
  }
  if (concave && end<front+pad+.35) {
    // Reduce speed before the front overhang reaches the return wall.
    u.linear_x=std::min(u.linear_x,std::clamp(end-front-pad-.1,0.,.12));
    u.angular_z=-side*std::min(.4,cfg.max_angular);
    state.reason="inner_corner";
  } else if (convex && end<.28) {
    const double radius=std::max(line.gap,width+pad);
    u.linear_x=std::min({.14,cfg.max_linear,cfg.max_angular*radius});
    u.angular_z=side*u.linear_x/radius;
    state.reason="outer_corner";
  }
  // A foreground island inside the current tracking corridor must not be
  // averaged into the wall fit. Only steer away while it remains observed.
  size_t near=0;
  for (auto p : wall) {
    const double d=across(p);
    if (along(p)>.05 && along(p)<front+.45 && d>0 && d<line.gap-.12) ++near;
  }
  if (!concave && near>=4) {
    u.linear_x=std::min(u.linear_x,.10);
    u.angular_z=-side*std::min(.35,cfg.max_angular);
    state.reason="island";
  }
  // Both sides of the chassis, including the rear overhang while pivoting.
  double x=0,y=0,h=0;
  for (int k=0;k<=12;++k) {
    const double c=std::cos(h),s=std::sin(h);
    for (auto p : points) {
      const double dx=p.first-x,dy=p.second-y;
      const double a=c*dx+s*dy,b=c*dy-s*dx;
      if (a>=-rear-pad && a<=front+pad && std::fabs(b)<=width+pad)
        return lost("boundary_blocked");
    }
    const double dh=.05*u.angular_z;
    x+=.05*u.linear_x*std::cos(h+.5*dh);
    y+=.05*u.linear_x*std::sin(h+.5*dh);
    h+=dh;
  }
  cmd.reason=state.reason;
  return cmd;
}

}}
