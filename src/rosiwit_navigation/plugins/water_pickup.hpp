#pragma once
#include "rosiwit_navigation/nav_core/kinematic_constraint.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace rosiwit_navigation { namespace cleaning {
using core::Pose2D;
using core::ProcessSample;
using core::VelocityCommand;

using PickupGeometry = core::ProcessGeometry;

// Disc brush, transverse pickup segment. In the blade frame a wet disc with
// centre (u,y) cuts the blade line in y +/- sqrt(r*r-u*u). A disc is retired
// only after its trailing edge has crossed the line in the forward direction.
class WaterPickup : public core::KinematicConstraint {
  struct Point { double x,y; };
  struct Blade { double x,y,c,s; };
  struct Station { Pose2D pose; double distance; bool work; double joint=0; bool forward=true; };
  PickupGeometry g_;
  static constexpr double spacing=.02;
  std::vector<Station> stations_;
  std::vector<Point> wet_;
  ProcessSample previous_;
  bool observed_=false, allowed_=false, failed_=false;
  size_t cursor_=0;
  double limit_=0.;
  std::string reason_;
  double radius() const { return .5*g_.brush_width + .55*spacing; }

  static double wrap(double a) { return std::remainder(a,2*M_PI); }
  static Pose2D interpolate(const Pose2D & a,const Pose2D & b,double t) {
    return {a.x+t*(b.x-a.x),a.y+t*(b.y-a.y),a.theta+t*wrap(b.theta-a.theta)};
  }
  Point brush(const Pose2D & p) const {
    const double c=std::cos(p.theta),s=std::sin(p.theta);
    return {p.x+c*g_.brush_x-s*g_.brush_y,p.y+s*g_.brush_x+c*g_.brush_y};
  }
  Blade blade(const Pose2D & p,double swing=0.) const {
    const double c=std::cos(p.theta),s=std::sin(p.theta);
    const double ca=std::cos(p.theta+swing),sa=std::sin(p.theta+swing);
    return {p.x+c*(g_.bar_x+g_.arm)-s*g_.bar_y-g_.arm*ca,
            p.y+s*(g_.bar_x+g_.arm)+c*g_.bar_y-g_.arm*sa,ca,sa};
  }
  static Point local(Point q,const Blade & b) {
    const double x=q.x-b.x,y=q.y-b.y;
    return {b.c*x+b.s*y,b.c*y-b.s*x};
  }
  // Passive revolute joint. Resolve the pivot displacement normal to the
  // bar's rolling direction. The calibrated joint stops bound its swing.
  double articulate(const Pose2D & a,const Pose2D & b,double phi) const {
    if (g_.arm<=0) return 0.;
    const double da=wrap(b.theta-a.theta), h=a.theta+.5*da;
    const double dx=b.x-a.x, dy=b.y-a.y;
    const double x=std::cos(h)*dx+std::sin(h)*dy-g_.bar_y*da;
    const double y=-std::sin(h)*dx+std::cos(h)*dy+(g_.bar_x+g_.arm)*da;
    auto change=[&](double angle) { return (y*std::cos(angle)-x*std::sin(angle))/g_.arm-da; };
    return std::clamp(phi+change(phi+.5*change(phi)),-g_.swing_limit,g_.swing_limit);
  }
  int parts(const Pose2D & a,const Pose2D & b,double swing=0.) const {
    const double extent=std::max(std::hypot(g_.brush_x,g_.brush_y),
      std::hypot(g_.bar_x,g_.bar_y)+2*g_.arm+.5*g_.bar_width);
    const double travel=a.distanceTo(b)+extent*std::fabs(wrap(b.theta-a.theta))+
      (g_.arm+.5*g_.bar_width)*std::fabs(swing);
    if (!std::isfinite(travel) || travel>100.) return 0;
    return std::max(1,static_cast<int>(std::ceil(travel/spacing)));
  }
  // Bound all intermediate chords, not just the sampled endpoints.
  int crossing(Point q,const Blade & a,const Blade & b,bool predict) const {
    const Point u=local(q,a), v=local(q,b);
    const double ang=std::hypot(b.c-a.c,b.s-a.s);
    const double gap=std::hypot(b.x-a.x,b.y-a.y);
    const double swing=predict && g_.arm>0 ? 2*std::sin(.5*std::min(.03,g_.swing_limit)) : 0.;
    const double uncertainty=.001 + ang*gap + .5*ang*ang*std::hypot(u.x,u.y) +
      swing*(g_.arm+std::max(std::hypot(u.x,u.y),std::hypot(v.x,v.y)));
    const double r=radius();
    if (std::min(u.x,v.x)>r+uncertainty) return 0;
    const double nearest=std::max({0.,std::min(u.x,v.x)-uncertainty,
                                  -std::max(u.x,v.x)-uncertainty});
    if (nearest<=r && std::max(std::fabs(u.y),std::fabs(v.y))+uncertainty+
        std::sqrt(std::max(0.,r*r-nearest*nearest)) > .5*g_.bar_width-g_.margin) return -1;
    return v.x < -r-uncertainty ? 1 : 0;
  }
  // Predict a constant-curvature continuation long enough to clear current
  // obligations. Slowing without changing curvature cannot improve coverage.
  bool preview(const Pose2D & start, double curvature, const std::vector<Point> & pending,
               bool add_brush,double angle=0,core::Path * path=nullptr) const {
    if (std::fabs(curvature)>5.) return false;
    auto remaining=pending;
    if (add_brush) remaining.push_back(brush(start));
    auto a=blade(start,angle);
    Pose2D last=start;
    if (path) path->points.emplace_back(start);
    const double ds=spacing/(1.+std::fabs(curvature)*
      (std::hypot(g_.bar_x,g_.bar_y)+.5*g_.bar_width+g_.arm));
    const double end=leadDistance()*1.6+.05;
    for (double d=ds; d<=end && !remaining.empty(); d+=ds) {
      const double h=curvature*d;
      const double chord=std::fabs(h)<1e-7 ? d : 2*std::sin(.5*h)/curvature;
      Pose2D next(start.x+chord*std::cos(start.theta+.5*h),
        start.y+chord*std::sin(start.theta+.5*h),start.theta+h);
      angle=articulate(last,next,angle);
      const auto b=blade(next,angle);
      last=next;
      if (path) path->points.emplace_back(next);
      size_t count=0;
      for (auto q:remaining) {
        const int result=crossing(q,a,b,true);
        if (result<0) return false;
        if (!result) remaining[count++]=q;
      }
      remaining.resize(count);
      a=b;
    }
    return remaining.empty();
  }
  bool canFinish(size_t start,double tolerance) const {
    const auto q=brush(stations_[start].pose);
    auto a=blade(stations_[start].pose,stations_[start].joint);
    for (size_t i=start+1;i<stations_.size() && i-start<=600;++i) {
      const auto & s=stations_[i];
      if (!s.forward || s.distance<=stations_[i-1].distance+1e-7 ||
          s.distance>stations_.back().distance-tolerance) return false;
      const auto b=blade(s.pose,s.joint);
      const int result=crossing(q,a,b,true);
      if (result) return result>0;
      a=b;
    }
    return false;
  }
  bool fault(const char * message) {
    reason_=message;
    allowed_=false;
    failed_=true;
    return false;
  }
public:
  explicit WaterPickup(PickupGeometry g):g_(g) {
    if (!std::isfinite(g.brush_x+g.brush_y+g.brush_width+g.bar_x+g.bar_y+
        g.bar_width+g.arm+g.swing_limit+g.margin) ||
        g.brush_width<=0 || g.bar_width<=0 || g.margin<0 || g.arm<0 ||
        g.swing_limit<0 || g.swing_limit>.8 || (g.arm>0 && (g.arm<.05 || g.swing_limit<=0)) ||
        std::hypot(g.bar_x,g.bar_y)+std::hypot(g.brush_x,g.brush_y)+g.arm+g.bar_width>6 ||
        g.brush_x-g.bar_x<=radius()+g.margin ||
        !preview({},0.,{},true)) return;
    for (double k=.025;k<=5.;k+=.025) {
      if (!preview({},k,{},true) || !preview({},-k,{},true)) break;
      limit_=k;
    }
  }
  bool valid() const override { return limit_>0; }
  double curvatureLimit() const override { return limit_; }
  double leadDistance() const override { return g_.brush_x-g_.bar_x+radius()+g_.margin; }
  void reset() override {
    wet_.clear(); stations_.clear(); cursor_=0;
    observed_=allowed_=failed_=false;
    reason_.clear();
  }
  core::WorkPreview workPreview() const override {
    WaterPickup seed(*this);
    seed.reset();
    seed.observed_=observed_;
    seed.previous_=previous_;
    return [seed=std::move(seed)](const core::Path & path,std::vector<bool> & work,double tol) {
      WaterPickup trial(seed);
      std::vector<size_t> indices;
      if (!trial.schedule(path,work,tol,&indices)) return false;
      work.resize(indices.size());
      for (size_t i=0;i<indices.size();++i) work[i]=trial.canStart(indices[i]);
      return std::find(work.begin(),work.end(),true)!=work.end();
    };
  }
  bool plan(const core::Path & path,const std::vector<bool> & working,double tolerance) override {
    return schedule(path,working,tolerance,nullptr);
  }
private:
  bool canStart(size_t at) const {
    for (size_t i=at;i<stations_.size() &&
         stations_[i].distance-stations_[at].distance<=.10;++i)
      if (!stations_[i].work) return false;
    return true;
  }
  bool schedule(const core::Path & path,const std::vector<bool> & working,double tolerance,
                std::vector<size_t> * indices) {
    stations_.clear(); cursor_=0; allowed_=false;
    const auto & pts=path.points;
    if (!valid() || failed_ || pts.size()<2 || (!working.empty() && working.size()!=pts.size()) ||
        !std::isfinite(tolerance) || tolerance<0.) return fault("invalid_plan");
    stations_.push_back({pts.front().pose,0,false,observed_?previous_.joint_angle:0.});
    if (indices) indices->push_back(0);
    double length=0.;
    for (size_t i=1;i<pts.size();++i) {
      const auto & a=pts[i-1].pose;
      const auto & b=pts[i].pose;
      const int n=parts(a,b);
      if (!n || stations_.size()+n>60000) return fault("plan_geometry");
      const double d=a.distanceTo(b);
      const bool forward=d>.0001 && pts[i].velocity_x>=0 &&
        std::fabs(wrap(std::atan2(b.y-a.y,b.x-a.x)-b.theta))<.45;
      const bool work=forward && (working.empty() || working[i]);
      for (int j=1;j<=n;++j) {
        const auto p=interpolate(a,b,double(j)/n);
        const auto & prev=stations_.back();
        const double joint=articulate(prev.pose,p,prev.joint);
        stations_.push_back({p,length+d*j/n,work,joint,forward});
      }
      if (indices) indices->push_back(stations_.size()-1);
      length+=d;
    }
    // Do not use a pivot, a reverse or an endpoint inside the stopping
    // tolerance as a hypothetical future collecting pass.
    bool usable=false;
    for (size_t i=0;i+1<stations_.size();++i) {
      stations_[i].work=stations_[i+1].work && canFinish(i,tolerance);
      usable|=stations_[i].work;
    }
    stations_.back().work=false;
    if (!usable) return fault("no_collectible_pass");
    return true;
  }
public:
  bool observe(const ProcessSample & input) override {
    ProcessSample sample=input;
    if (!g_.measured_joint) sample.joint_angle=observed_ ? previous_.joint_angle : 0.;
    if (failed_) return false;
    const auto & p=sample.pose;
    if (!valid() || !std::isfinite(p.x+p.y+p.theta+sample.stamp+sample.joint_angle) ||
        std::fabs(sample.joint_angle)>g_.swing_limit+1e-6) return fault("invalid_observation");
    if (observed_ && sample.stamp<previous_.stamp) return fault("time_reset");
    if (observed_) {
      const double joint=sample.joint_angle-previous_.joint_angle;
      const int n=parts(previous_.pose,p,joint);
      if (!n || n>150 || (sample.stamp-previous_.stamp>.55 && (!wet_.empty() || previous_.primary)))
        return fault("motion_gap");
      auto a=blade(previous_.pose,previous_.joint_angle);
      auto last=previous_.pose;
      for (int j=1;j<=n;++j) {
        const double t=double(j)/n;
        const auto at=interpolate(previous_.pose,p,t);
        if (!g_.measured_joint) sample.joint_angle=articulate(last,at,sample.joint_angle);
        last=at;
        const auto b=blade(at,g_.measured_joint ? previous_.joint_angle+t*joint : sample.joint_angle);
        size_t count=0;
        for (auto q:wet_) {
          const int result=crossing(q,a,b,false);
          if (result<0) return fault("missed_strip");
          if ((!previous_.secondary || !sample.secondary) &&
              (result>0 || local(q,b).x<=radius())) return fault("pickup_inactive");
          if (!result) wet_[count++]=q;
        }
        wet_.resize(count);
        if (previous_.primary || sample.primary) {
          const auto q=brush(at);
          if (wet_.empty() || std::hypot(q.x-wet_.back().x,q.y-wet_.back().y)>.005)
            wet_.push_back(q);
        }
        if (wet_.size()>512) return fault("pending_limit");
        a=b;
      }
    } else if (sample.primary) {
      wet_.push_back(brush(p));
    }
    observed_=true;
    previous_=sample;
    allowed_=false;
    if (!stations_.empty()) {
      double best=std::numeric_limits<double>::infinity();
      const auto end=std::min(stations_.size(),cursor_+80);
      for (size_t i=cursor_>3 ? cursor_-3 : 0;i<end;++i) {
        const auto & s=stations_[i];
        const double err=s.pose.distanceTo(p)+.15*std::fabs(wrap(s.pose.theta-p.theta));
        if (err<best) { best=err; cursor_=i; }
      }
      const auto & s=stations_[cursor_];
      allowed_=s.work && best<.12 && std::fabs(wrap(s.pose.theta-p.theta))<.20;
      // Request shutoff before the edge of a feasible interval. The actual
      // primary/recovery acknowledgement still controls motion and history.
      allowed_=allowed_ && canStart(cursor_);
      // A dry approach may have left the joint against a mechanical stop.
      // Check feasibility from the observed state before enabling the tool.
      if (allowed_ && !sample.primary) {
        allowed_=false;
        for (double scale:{0.,.5,-.5,1.,-1.}) {
          if (preview(p,scale*limit_,wet_,true,sample.joint_angle)) {
            allowed_=true;
            break;
          }
        }
      }
    }
    reason_=sample.primary && !allowed_ ? "stop_primary" :
      (!wet_.empty() && !sample.secondary ? "enable_pickup" :
       (allowed_ ? "working" : "drain"));
    return true;
  }

  bool accepts(const VelocityCommand & cmd) const override {
    if (!std::isfinite(cmd.linear_x+cmd.lateral_y+cmd.angular_z)) return false;
    if (cmd.linear_x==0 && cmd.lateral_y==0 && cmd.angular_z==0) return true;
    if (!valid() || failed_ || !observed_ || (previous_.primary && !allowed_)) return false;
    if (wet_.empty() && !previous_.primary) return true;
    if (!previous_.secondary || cmd.linear_x<=0 || std::fabs(cmd.lateral_y)>1e-6) return false;
    const double k=cmd.angular_z/cmd.linear_x;
    return std::fabs(k)<=limit_ && preview(previous_.pose,k,wet_,previous_.primary,previous_.joint_angle);
  }
  core::Footprint envelope() const override {
    const double r=.5*g_.brush_width, half=.5*g_.bar_width;
    const double reach=half*std::sin(g_.swing_limit);
    const double lateral=std::min(std::hypot(half,g_.arm),half+g_.arm*std::sin(g_.swing_limit));
    return {{g_.brush_x-r,g_.brush_y-r},{g_.brush_x+r,g_.brush_y+r},
            {g_.bar_x-reach,g_.bar_y-lateral},
            {g_.bar_x+g_.arm*(1-std::cos(g_.swing_limit))+reach,g_.bar_y+lateral}};
  }
  PickupGeometry geometry() const override { return g_; }
  double jointAngle() const override { return previous_.joint_angle; }
  std::vector<core::Path> runouts() const override {
    std::vector<core::Path> results;
    if (!valid() || !observed_ || failed_ || previous_.primary || !previous_.secondary ||
        wet_.empty()) return results;
    for (double ratio : {0.,.2,-.2,.4,-.4,.6,-.6,.8,-.8,1.,-1.}) {
      core::Path path;
      if (preview(previous_.pose,ratio*limit_,wet_,false,previous_.joint_angle,&path))
        results.push_back(std::move(path));
    }
    return results;
  }
  size_t pending() const override { return wet_.size(); }
  bool primaryAllowed() const override { return allowed_; }
  std::string reason() const override { return reason_; }
};

}} // namespace rosiwit_navigation::cleaning
