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
  bool semantic_ = false;
  int tile_ = 1;
  ros::Time last_;
public:
  explicit RearInspection(ros::NodeHandle & nh) {
    ros::NodeHandle p("~");
    p.param<std::string>("base_frame",frame_,"base_footprint");
    p.param<std::string>("map_frame",map_,"map");
    p.param("contrast",contrast_,35);
    p.param("min_area_px",area_,12);
    p.param("semantic_bev",semantic_,false);
    p.param("label_tile_px",tile_,8);
    if (!p.getParam("pixel_m",pitch_) || !p.getParam("front_x_m",front_) ||
        !(pitch_>0 && pitch_<1) || !std::isfinite(front_) || front_>=0 || area_<=0 || tile_<1 || tile_>256)
      throw std::runtime_error("Calibrate pixel_m and front_x_m on the rectified rear crop first");
    candidates_=nh.advertise<geometry_msgs::PointStamped>(
      semantic_ ? "cleaning_defect" : "cleaning_candidate",semantic_ ? 256 : 16);
    image_=nh.subscribe(semantic_ ? "rear_floor_labels" : "rear_floor_bev",
                        1,&RearInspection::inspect,this);
  }
  void inspect(const sensor_msgs::Image::ConstPtr & image) {
    if (image->encoding!="mono8" || image->header.stamp<=last_ || image->header.frame_id!=frame_) return;
    if (image->header.stamp>ros::Time::now()) return;
    last_=image->header.stamp;
    namespace core = rosiwit_navigation::core;
    std::vector<core::FloorLabel> points;
    if (semantic_) {
      // Bound ROS message fan-out. Reject an undersized tile instead of
      // silently dropping the last part of a frame.
      const auto cols = (uint64_t(image->width)+tile_-1)/tile_;
      const auto rows = (uint64_t(image->height)+tile_-1)/tile_;
      if (cols>128 || rows>128 || cols*rows>128) {
        ROS_WARN_THROTTLE(2,"rear_floor_labels exceeds 128 tiles, increase label_tile_px");
        return;
      }
      points=core::sampleFloorLabels(image->data,image->width,image->height,image->step,tile_);
    } else {
      for (const auto & p : core::inspectFloor(image->data,image->width,
           image->height,image->step,contrast_,area_))
        points.push_back({p.column,p.row,p.streak ? 2 : 1});
    }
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
        out.point.z=p.code;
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
