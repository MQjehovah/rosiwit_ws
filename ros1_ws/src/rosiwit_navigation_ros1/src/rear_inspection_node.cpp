#include <ros/ros.h>
#include <geometry_msgs/PointStamped.h>
#include <sensor_msgs/Image.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include "rosiwit_navigation/nav_core/rear_inspection.hpp"

// Optional offline/shadow detector. Keep its output separate from confirmed
// defects: floor seams and reflections can look exactly like wet streaks.
class RearInspection
{
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_{buffer_};
  ros::Subscriber image_;
  ros::Publisher candidates_;
  std::string frame_, map_;
  double pitch_, front_;
  int contrast_, area_;
  ros::Time last_;
public:
  explicit RearInspection(ros::NodeHandle & nh) {
    ros::NodeHandle p("~");
    p.param<std::string>("base_frame",frame_,"base_footprint");
    p.param<std::string>("map_frame",map_,"map");
    p.param("contrast",contrast_,35);
    p.param("min_area_px",area_,12);
    if (!p.getParam("pixel_m",pitch_) || !p.getParam("front_x_m",front_) ||
        !(pitch_>0 && pitch_<1) || !std::isfinite(front_) || front_>=0 || area_<=0)
      throw std::runtime_error("Calibrate pixel_m and front_x_m on the rectified rear crop first");
    candidates_=nh.advertise<geometry_msgs::PointStamped>("cleaning_candidate",16);
    image_=nh.subscribe("rear_floor_bev",1,&RearInspection::inspect,this);
  }
  void inspect(const sensor_msgs::Image::ConstPtr & image) {
    if (image->encoding!="mono8" || image->header.stamp<=last_ || image->header.frame_id!=frame_) return;
    last_=image->header.stamp;
    const auto points=rosiwit_navigation::core::inspectFloor(image->data,image->width,
        image->height,image->step,contrast_,area_);
    if (points.empty()) return;
    try {
      const auto tf=buffer_.lookupTransform(map_,frame_,last_,ros::Duration(.05));
      for (const auto & p: points) {
        geometry_msgs::PointStamped local,out;
        local.header=image->header;
        local.point.x=front_-(p.row+.5)*pitch_;
        local.point.y=(.5*image->width-p.column-.5)*pitch_;
        tf2::doTransform(local,out,tf);
        out.header.stamp=last_;
        out.point.z=p.streak ? 2 : 1;
        candidates_.publish(out);
      }
    } catch (const tf2::TransformException & e) {
      ROS_WARN_THROTTLE(2,"rear inspection skipped: %s",e.what());
    }
  }
};

int main(int argc,char ** argv) {
  ros::init(argc,argv,"rear_inspection");
  ros::NodeHandle nh;
  try {
    RearInspection node(nh);
    ros::spin();
  } catch (const std::exception & e) {
    ROS_ERROR("%s",e.what());
    return 1;
  }
  return 0;
}
