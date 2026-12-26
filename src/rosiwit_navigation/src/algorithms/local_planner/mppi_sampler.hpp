#pragma once
#include <chrono>
#include <future>
#include <memory>
#include "mppi_controller.hpp"

namespace rosiwit_navigation { namespace controllers {

// Single owner on the control thread. The worker owns a deep snapshot and
// never accesses the node, subscribers or live controller. Deadline starts
// before copying the inputs. No waiting or queuing multiple samples.
class MppiSampler
{
  struct Key {
    uint64_t path, generation, layout;
    const MppiController * owner;
    double v, w;
    bool matches(const Key & other) const {
      return path==other.path && generation==other.generation &&
        layout==other.layout && owner==other.owner && v==other.v && w==other.w;
    }
  };
  struct Sample {
    Key key;
    int64_t start;
    core::Pose2D origin;
    core::VelocityCommand cmd;
    std::shared_ptr<MppiController> solver;
  };
  std::future<Sample> job_;
  Sample accepted_{};
  int64_t launched_ = -1;
  Key last_{};
public:
  // False requires an immediate zero, including when bootstrapping.
  bool poll(MppiController & live, const core::Pose2D & pose, const core::VelocityCommand & vel,
            uint64_t generation, uint64_t layout, int64_t now, double hz, double ttl,
            core::VelocityCommand & out) {
    out = {};
    if (!(hz > 0 && ttl > 0 && ttl <= .5) || !live.has_local_costmap_) return false;
    const Key key{live.path_version_,generation,layout,&live,live.max_vx_,live.max_vw_};
    const auto fresh = [&](const Sample & s) {
      return s.key.matches(key) && s.start <= now && now-s.start < ttl*1000 &&
        pose.distanceTo(s.origin) < .2 &&
        std::fabs(std::remainder(pose.theta-s.origin.theta,2*M_PI)) < .35;
    };
    try {
      if (job_.valid() && job_.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        auto result = job_.get();
        if (fresh(result)) {
          // Preserve the latest costmap and obstacles. Transfer only state
          // that the sampling pass changes, including progress and diagnostics.
          auto & m = *result.solver;
          using std::swap;
          swap(m.local_costmap_,live.local_costmap_);
          swap(m.has_local_costmap_,live.has_local_costmap_);
          swap(m.clearance_,live.clearance_);
          swap(m.obstacles_,live.obstacles_);
          live = std::move(m);
          result.solver.reset();
          accepted_ = result;
          if (live.hard_stop_requested_) { accepted_ = {}; return false; }
        } else accepted_ = {};
      }
      if (!job_.valid() && (!key.matches(last_) || launched_ < 0 || now-launched_ >= 1000./hz)) {
        Sample next{key,now,pose,{},std::make_shared<MppiController>(live)};
        job_ = std::async(std::launch::async,[next,vel]() mutable {
          next.cmd = next.solver->computeVelocityCommand(next.origin,vel);
          return next;
        });
        launched_ = now;
        last_ = key;
      }
    } catch (...) {
      accepted_ = {};
      return false;
    }
    if (!fresh(accepted_)) return false;
    out = accepted_.cmd;
    return true;
  }

  static bool clear(const MppiController & live, core::Pose2D p,
                    const core::VelocityCommand & cmd, double duration) {
    if (!live.has_local_costmap_ || !(duration>0 && duration<=.5) ||
        !std::isfinite(cmd.linear_x+cmd.angular_z+p.x+p.y+p.theta)) return false;
    const double res = live.local_costmap_.info.resolution;
    if (!(res>1e-6)) return false;
    const double travel = (std::fabs(cmd.linear_x)+live.circ_radius_*std::fabs(cmd.angular_z))*duration;
    if (travel > 500*res) return false;
    const int steps = std::max(2,int(std::ceil(2*travel/res)));
    for (int i=0;i<=steps;++i) {
      bool collision = false;
      if (live.clearanceAt(p,&collision,true)<=1e-6 || collision) return false;
      p = live.integrate(p,cmd.linear_x,cmd.angular_z,duration/steps);
    }
    return true;
  }
};

}}
