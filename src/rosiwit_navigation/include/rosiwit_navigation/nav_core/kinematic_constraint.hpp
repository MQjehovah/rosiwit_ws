#pragma once
#include "rosiwit_navigation/nav_core/types.hpp"
#include <functional>
#include <string>
#include <vector>

namespace rosiwit_navigation { namespace core {

// Task-scoped extension. A replan replaces the schedule but not the measured
// history. No access to ROS topics, costmaps, actuators or safety overrides.
struct ProcessSample {
  Pose2D pose;
  double stamp=0, joint_angle=0;
  bool primary=false, secondary=false;
};

struct ProcessGeometry {
  double brush_x=0, brush_y=0, brush_width=0;
  double bar_x=0, bar_y=0, bar_width=0;
  double arm=0, swing_limit=0, margin=.01;
  bool measured_joint=false;
};

// A detached predictor for a planning worker. The in/out mask describes
// the work permitted at each route pose. It never mutates the live task.
using WorkPreview = std::function<bool(const Path &,std::vector<bool> &,double)>;

class KinematicConstraint {
public:
  virtual ~KinematicConstraint() = default;
  virtual WorkPreview workPreview() const = 0;
  virtual bool valid() const = 0;
  virtual ProcessGeometry geometry() const = 0;
  virtual Footprint envelope() const = 0;
  virtual double jointAngle() const = 0;
  virtual std::vector<Path> runouts() const = 0;
  virtual void reset() = 0;
  virtual double curvatureLimit() const = 0;
  virtual bool plan(const Path &, const std::vector<bool> & working, double stop_tolerance) = 0;
  virtual bool observe(const ProcessSample &) = 0;
  virtual bool primaryAllowed() const = 0;
  virtual bool accepts(const VelocityCommand &) const = 0;
  virtual size_t pending() const = 0;
  virtual double leadDistance() const = 0;
  virtual std::string reason() const = 0;
};
}} // namespace rosiwit_navigation::core
