#include <pluginlib/class_list_macros.hpp>
#include <ros/ros.h>
#include "water_pickup.hpp"

namespace rosiwit_navigation { namespace cleaning {

class WaterPickupPlugin final : public WaterPickup {
  static PickupGeometry readGeometry() {
    ros::NodeHandle n("~water_pickup");
    PickupGeometry g;
    // Parallel frames. Translation of base_link in the drive-axle frame.
    const double dx=n.param("base_link_x",0.), dy=n.param("base_link_y",0.);
    g.brush_width=n.param("brush_width",.50);
    g.brush_x=dx+n.param("brush_x",.30);
    g.brush_y=dy+n.param("brush_y",0.);
    g.bar_width=n.param("bar_width",.81);
    g.bar_x=dx+n.param("bar_x",-.30);
    g.bar_y=dy+n.param("bar_y",0.);
    g.margin=n.param("margin",.01);
    const auto mount=n.param<std::string>("mount","hinged");
    if (mount=="hinged") {
      g.arm=n.param("arm",0.);
      g.swing_limit=n.param("swing_limit",0.);
      g.measured_joint=n.param("measured_joint",false);
      if (!(g.arm>0 && g.swing_limit>0)) g.arm=-1.;
    } else if (mount!="fixed") g.arm=-1.;
    return g;
  }
public:
  WaterPickupPlugin():WaterPickup(readGeometry()) {}
};

}}
PLUGINLIB_EXPORT_CLASS(rosiwit_navigation::cleaning::WaterPickupPlugin,
                       rosiwit_navigation::core::KinematicConstraint)
