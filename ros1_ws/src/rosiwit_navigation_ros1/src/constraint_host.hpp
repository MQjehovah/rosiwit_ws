#pragma once
#include <pluginlib/class_loader.hpp>
#include <ros/ros.h>
#include <rosiwit_navigation_ros1/KinematicRequest.h>
#include "rosiwit_navigation/nav_core/kinematic_constraint.hpp"
#include "rosiwit_navigation/nav_core/coverage_grid.hpp"

namespace rosiwit_navigation_ros1 {

// One instance per navigation node. Only the existing control thread mutates
// the plugin. Business decisions are acknowledged through CoveragePermit.
class ConstraintHost {
  using Extension=rosiwit_navigation::core::KinematicConstraint;
  std::unique_ptr<pluginlib::ClassLoader<Extension>> loader_;
  boost::shared_ptr<Extension> plugin_;
  ros::Publisher request_;
  ros::Time epoch_, requested_, wait_since_, draining_since_;
  bool enabled_=false, active_=false, primary_=false, planned_=false;
  double timeout_=0., speed_=0.;
  std::string frame_;

  void notify(const std::string & phase, bool work) {
    if (!active_) return;
    KinematicRequest r;
    r.header.frame_id=frame_;
    r.header.stamp=ros::Time::now();
    r.phase=phase;
    r.primary_requested=work;
    r.secondary_requested=phase!="IDLE";
    r.pending=plugin_->pending();
    r.runout_distance=plugin_->leadDistance();
    r.reason=plugin_->reason();
    request_.publish(r);
  }
public:
  void load(ros::NodeHandle & nh,ros::NodeHandle & pnh,const std::string & frame) {
    const auto name=pnh.param<std::string>("cleaning_kinematic_plugin","");
    enabled_=!name.empty();
    if (!enabled_) return;
    frame_=frame;
    timeout_=pnh.param("cleaning_runout_timeout",20.);
    speed_=pnh.param("cleaning_runout_speed",.12);
    request_=nh.advertise<KinematicRequest>("nav/kinematic_request",1,true);
    try {
      loader_.reset(new pluginlib::ClassLoader<Extension>("rosiwit_navigation_ros1",
        "rosiwit_navigation::core::KinematicConstraint"));
      plugin_=loader_->createInstance(name);
    } catch (const std::exception & e) {
      ROS_ERROR("Cannot load cleaning constraint %s: %s", name.c_str(),e.what());
    }
    if (!ready()) ROS_ERROR("Invalid cleaning constraint or calibration: %s",name.c_str());
  }
  bool enabled() const { return enabled_; }
  bool active() const { return active_; }
  bool ready() const {
    return plugin_ && plugin_->valid() && std::isfinite(speed_+timeout_) &&
      speed_>0 && timeout_>0;
  }
  Extension * operator->() const { return plugin_.get(); }
  double speed() const { return speed_; }
  bool draining() const { return !draining_since_.isZero(); }
  bool overdue() const { return draining() && (ros::Time::now()-draining_since_).toSec()>timeout_; }
  void start() {
    if (active_ || !ready()) return;
    plugin_->reset();
    epoch_=requested_=ros::Time::now();
    active_=true; primary_=planned_=false;
    notify("PREPARE",false);
  }
  void stop() {
    if (!active_) return;
    notify("IDLE",false);
    active_=planned_=false;
    wait_since_=draining_since_=ros::Time();
    plugin_->reset();
  }
  void drain() {
    if (!active_ || draining()) return;
    requested_=draining_since_=ros::Time::now();
    primary_=false;
    notify("DRAIN",false);
  }
  bool plan(const rosiwit_navigation::core::Path & path,const std::vector<bool> & work,double tol) {
    if (!active_) return true;
    planned_=plugin_->plan(path,work,tol);
    return planned_;
  }
  // Negative means terminate, zero means brake and wait for acknowledgement.
  int update(const rosiwit_navigation::core::Pose2D & pose,
             const rosiwit_navigation::core::ToolFeedback & f,ros::Time stamp,
             ros::Time joint_stamp,double freshness,bool work_allowed) {
    if (!active_) return 1;
    const auto now=ros::Time::now();
    if (overdue() || now<epoch_) return -1;
    const bool fresh=f.valid && stamp>epoch_ && stamp<=now && (now-stamp).toSec()<=freshness &&
      (!plugin_->geometry().measured_joint || (joint_stamp>epoch_ && joint_stamp<=now &&
       (now-joint_stamp).toSec()<=freshness));
    if (fresh) {
      if (!plugin_->observe({pose,now.toSec(),f.swing,f.brushing || f.spraying,f.collecting})) return -1;
      // Confirm collection before requesting the first brush pass.
      const bool work=work_allowed && f.collecting && planned_ && !draining() && plugin_->primaryAllowed();
      if (work!=primary_) { primary_=work; requested_=now; }
      notify(draining()?"DRAIN":(primary_?"WORK":"TRANSIT"),primary_);
      if (stamp>requested_ && f.collecting && f.brushing==primary_ && (!f.spraying || primary_)) {
        wait_since_=ros::Time();
        return 1;
      }
    } else if (primary_ || plugin_->pending()) {
      // Never leave a latched WORK request on the bus, or credit a sweep
      // across an interval without valid business / joint feedback.
      return -1;
    }
    if (wait_since_.isZero()) wait_since_=now;
    return (now-wait_since_).toSec()>timeout_ ? -1 : 0;
  }
};
} // namespace rosiwit_navigation_ros1
