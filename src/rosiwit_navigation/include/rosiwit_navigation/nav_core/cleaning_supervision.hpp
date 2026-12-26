#pragma once

#include <algorithm>
#include <cmath>
#include <vector>
#include "rosiwit_navigation/nav_core/types.hpp"

namespace rosiwit_navigation { namespace core {

// Bounded, task-local confirmation. One camera frame can contribute at most
// one vote per location. Missing detections are never votes for clean.
class InspectionVotes
{
  struct Track {
    Pose2D point;
    double first, last;
    int label, count;
  };
  std::vector<Track> tracks_;
  double latest_ = -1;
public:
  bool observe(Pose2D & p, int label, double stamp, double radius) {
    if (!std::isfinite(p.x+p.y+stamp+radius) || stamp <= 0 ||
        stamp < latest_ || radius <= 0 || label < 0 || label > 2) return false;
    latest_ = stamp;
    tracks_.erase(std::remove_if(tracks_.begin(),tracks_.end(),
      [&](const Track & t) { return stamp-t.first > 1.; }),tracks_.end());
    for (auto & t : tracks_) {
      if (t.point.distanceTo(p) > radius) continue;
      if (t.last == stamp) return false;
      if (t.label != label) { t = {p,stamp,stamp,label,1}; return false; }
      t.last = stamp;
      if (++t.count < 3 || stamp-t.first < .08) return false;
      p = t.point;
      t.count = 0;
      t.first = stamp;
      return true;
    }
    if (tracks_.size() < 256) tracks_.push_back({p,stamp,stamp,label,1});
    return false;
  }
};

enum class EdgePhase { Acquire, Track, Corner, Gap, Exit };

class EdgeSupervisor
{
  double started_ = -1, lost_ = -1, stamp_ = -1;
  double tangent_ = 0;
  int consecutive_ = 0;
  EdgePhase phase_ = EdgePhase::Acquire;
public:
  EdgePhase phase() const { return phase_; }
  bool update(double now, double stamp, bool valid, double tangent, double timeout) {
    if (phase_ == EdgePhase::Exit) return false;
    if (started_ < 0) started_ = now;
    if (!std::isfinite(now+stamp+tangent) || stamp > now || stamp < stamp_ ||
        now < started_ || now-stamp > timeout) valid = false;
    if (!valid) {
      if (lost_ < 0) lost_ = now;
      phase_ = now-lost_ >= timeout ? EdgePhase::Exit : EdgePhase::Gap;
      consecutive_ = 0;
      return false;
    }
    if (lost_ >= 0 && now-lost_ >= timeout) { phase_ = EdgePhase::Exit; return false; }
    if (stamp > stamp_) {
      const double change = std::fabs(std::remainder(tangent-tangent_,2*M_PI));
      stamp_ = stamp;
      tangent_ = tangent;
      if (consecutive_ && change > .35) {
        consecutive_ = 1;
        phase_ = EdgePhase::Corner;
        return false;
      }
      consecutive_ = std::min(3,consecutive_+1);
    }
    if (consecutive_ < 3) return false;
    lost_ = -1;
    phase_ = EdgePhase::Track;
    return true;
  }
};

}}
