// src/tools/vo_rgbd_node.cpp
//
// RGB-D 视觉里程计 (相对观测源, 2026-12-02).
//
// 目的: 长走廊里 3D 匹配沿轴不可观测, 位姿会被"匹配/门控"来回拉。
//   VO 用相机看近处结构 (地面纹理/门框/立柱), 给出米制的**相对**运动,
//   通过 LocalizationPipeline::onRelative -> EkfPoseFusion::onRelative 喂给融合层。
//   它不提供绝对位置, 只提供"这一帧相对上一帧走了多少", 语义与 LIO 里程计一致。
//
// 方法: GFTT 角点 -> LK 光流跟踪 -> depth 取上一帧点的 3D -> solvePnPRansac
//       得到两帧之间的刚体变换 -> 累积成连续里程计位姿发布。
//       每帧重新检测特征 (避免跟踪点漂走), 只跟踪一帧, 运动小、鲁棒。
//
// 话题 (可配):
//   ~color_topic  /camera_01/color/image_raw
//   ~depth_topic  /camera_01/depth/image_raw   (16UC1 mm 或 32FC1 m)
//   ~info_topic   /camera_01/color/camera_info
//   发布 ~out_topic /slam/vo_odom  (geometry_msgs/PoseWithCovarianceStamped)
//
// 注意: depth 分辨率可以低于 color (现场是 160x120 vs 640x480)。3D 点按 color
//   像素 + color 内参恢复, 深度值按比例从 depth 图采样。

#include <deque>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <opencv2/opencv.hpp>
#include <ros/ros.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>

class VoRgbdNode {
public:
    VoRgbdNode(ros::NodeHandle& nh, ros::NodeHandle& pnh) : nh_(nh), pnh_(pnh) {
        pnh_.param<std::string>("color_topic", color_topic_, "/camera_01/color/image_raw");
        pnh_.param<std::string>("depth_topic", depth_topic_, "/camera_01/depth/image_raw");
        pnh_.param<std::string>("info_topic", info_topic_, "/camera_01/color/camera_info");
        pnh_.param<std::string>("out_topic", out_topic_, "/slam/vo_odom");
        pnh_.param("max_features", max_features_, 250);
        pnh_.param("min_inliers", min_inliers_, 25);
        pnh_.param("min_depth", min_depth_, 0.3);
        pnh_.param("max_depth", max_depth_, 8.0);
        pnh_.param("depth_scale", depth_scale_, 0.001);
        pnh_.param("max_dt", max_dt_, 0.5);
        pnh_.param("depth_tol", depth_tol_, 0.10);

        pub_ = nh_.advertise<geometry_msgs::PoseWithCovarianceStamped>(out_topic_, 5);
        info_sub_ = nh_.subscribe(info_topic_, 1, &VoRgbdNode::infoCb, this);
        depth_sub_ = nh_.subscribe(depth_topic_, 2, &VoRgbdNode::depthCb, this);
        color_sub_ = nh_.subscribe(color_topic_, 2, &VoRgbdNode::colorCb, this);
        ROS_INFO("[vo_rgbd] color=%s depth=%s out=%s",
                 color_topic_.c_str(), depth_topic_.c_str(), out_topic_.c_str());
    }

private:
    void infoCb(const sensor_msgs::CameraInfoConstPtr& msg) {
        if (msg->width == 0 || msg->height == 0) return;
        K_ = (cv::Mat_<double>(3, 3) << msg->K[0], msg->K[1], msg->K[2],
                                        msg->K[3], msg->K[4], msg->K[5],
                                        msg->K[6], msg->K[7], msg->K[8]);
        dist_ = cv::Mat::zeros(5, 1, CV_64F);
        if (msg->D.size() >= 4) {
            for (int i = 0; i < 5 && i < static_cast<int>(msg->D.size()); ++i)
                dist_.at<double>(i) = msg->D[i];
        }
        have_K_ = true;
    }

    void depthCb(const sensor_msgs::ImageConstPtr& msg) {
        if (!msg || msg->data.empty()) return;
        try {
            if (msg->encoding == "16UC1") {
                cv::Mat m(msg->height, msg->width, CV_16UC1,
                          const_cast<uint8_t*>(msg->data.data()), msg->step);
                depth_img_ = m.clone();
            } else if (msg->encoding == "32FC1") {
                cv::Mat m(msg->height, msg->width, CV_32FC1,
                          const_cast<uint8_t*>(msg->data.data()), msg->step);
                depth_img_ = m.clone();
            } else {
                ROS_WARN_THROTTLE(5.0, "[vo_rgbd] unsupported depth encoding: %s",
                                  msg->encoding.c_str());
                return;
            }
            depth_stamp_ = msg->header.stamp;
            have_depth_ = true;
        } catch (const cv::Exception& e) {
            ROS_WARN_THROTTLE(5.0, "[vo_rgbd] depth decode failed: %s", e.what());
        }
    }

    // depth 图 (可能低分辨率) 在 (u,v) (color 像素) 处的深度, 单位 m; 无效返回 -1
    float depthAt(int u, int v) const {
        if (!have_depth_ || depth_img_.empty()) return -1.0f;
        const int dw = depth_img_.cols, dh = depth_img_.rows;
        if (dw <= 0 || dh <= 0 || color_w_ <= 0 || color_h_ <= 0) return -1.0f;
        int du = u, dv = v;
        if (dw != color_w_ || dh != color_h_) {
            du = static_cast<int>(u * static_cast<double>(dw) / color_w_);
            dv = static_cast<int>(v * static_cast<double>(dh) / color_h_);
        }
        if (du < 0 || dv < 0 || du >= dw || dv >= dh) return -1.0f;
        float z = -1.0f;
        if (depth_img_.type() == CV_16UC1)
            z = depth_img_.at<uint16_t>(dv, du) * static_cast<float>(depth_scale_);
        else if (depth_img_.type() == CV_32FC1)
            z = depth_img_.at<float>(dv, du);
        else
            return -1.0f;
        if (!(z >= min_depth_ && z <= max_depth_)) return -1.0f;
        return z;
    }

    bool backProject(int u, int v, const cv::Mat& K, cv::Point3f& out) const {
        const float z = depthAt(u, v);
        if (z < 0.0f) return false;
        const double fx = K.at<double>(0, 0), fy = K.at<double>(1, 1);
        const double cx = K.at<double>(0, 2), cy = K.at<double>(1, 2);
        out.x = static_cast<float>((u - cx) / fx * z);
        out.y = static_cast<float>((v - cy) / fy * z);
        out.z = z;
        return true;
    }

    void resetTrack() {
        prev_gray_.release();
        prev_pts_.clear();
        prev_obj_.clear();
        prev_stamp_ = 0.0;
    }

    void colorCb(const sensor_msgs::ImageConstPtr& msg) {
        if (!have_K_) return;
        if (!have_depth_) return;
        // 深度与彩色时间差过大 (驱动丢帧/不同步) 时不用, 等下一帧
        if (std::fabs((msg->header.stamp - depth_stamp_).toSec()) > depth_tol_) return;

        cv::Mat gray;
        if (msg->encoding == "mono8") {
            cv::Mat m(msg->height, msg->width, CV_8UC1,
                      const_cast<uint8_t*>(msg->data.data()), msg->step);
            gray = m;
        } else if (msg->encoding == "bgr8") {
            cv::Mat m(msg->height, msg->width, CV_8UC3,
                      const_cast<uint8_t*>(msg->data.data()), msg->step);
            cv::cvtColor(m, gray, cv::COLOR_BGR2GRAY);
        } else if (msg->encoding == "rgb8") {
            cv::Mat m(msg->height, msg->width, CV_8UC3,
                      const_cast<uint8_t*>(msg->data.data()), msg->step);
            cv::cvtColor(m, gray, cv::COLOR_RGB2GRAY);
        } else {
            ROS_WARN_THROTTLE(5.0, "[vo_rgbd] unsupported color encoding: %s",
                              msg->encoding.c_str());
            return;
        }
        if (gray.empty()) return;
        color_w_ = gray.cols;
        color_h_ = gray.rows;

        const double stamp = msg->header.stamp.toSec();
        // 首帧 / 断流: 只检测特征并锚定
        if (prev_gray_.empty() || prev_pts_.size() < 10 ||
            stamp - prev_stamp_ <= 0.0 || stamp - prev_stamp_ > max_dt_) {
            detectAndStore(gray, stamp);
            return;
        }

        // LK 跟踪上一帧特征
        std::vector<cv::Point2f> cur_pts;
        std::vector<unsigned char> status;
        std::vector<float> err;
        cv::calcOpticalFlowPyrLK(prev_gray_, gray, prev_pts_, cur_pts, status, err,
                                 cv::Size(21, 21), 3,
                                 cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 20, 0.03));
        std::vector<cv::Point2f> obj2d;
        std::vector<cv::Point3f> obj3d;
        obj2d.reserve(prev_pts_.size());
        obj3d.reserve(prev_pts_.size());
        for (size_t i = 0; i < prev_pts_.size(); ++i) {
            if (!status[i]) continue;
            if (err[i] > 30.0f) continue;
            if (cur_pts[i].x < 0 || cur_pts[i].y < 0 ||
                cur_pts[i].x >= gray.cols || cur_pts[i].y >= gray.rows) continue;
            obj2d.push_back(cur_pts[i]);
            obj3d.push_back(prev_obj_[i]);
        }

        if (static_cast<int>(obj2d.size()) < min_inliers_) {
            resetTrack();
            ++track_fail_;
            ROS_WARN_THROTTLE(2.0, "[vo_rgbd] track failed: %zu pairs (fail=%d)",
                              obj2d.size(), track_fail_);
            detectAndStore(gray, stamp);
            return;
        }

        cv::Mat rvec, tvec, inliers;
        bool ok = false;
        try {
            ok = cv::solvePnPRansac(obj3d, obj2d, K_, dist_, rvec, tvec, false, 100, 3.0, 0.99, inliers);
        } catch (const cv::Exception& e) {
            ROS_WARN_THROTTLE(2.0, "[vo_rgbd] pnp failed: %s", e.what());
            resetTrack();
            detectAndStore(gray, stamp);
            return;
        }
        const int n_inl = ok ? inliers.rows : 0;
        if (!ok || n_inl < min_inliers_) {
            resetTrack();
            ++track_fail_;
            ROS_WARN_THROTTLE(2.0, "[vo_rgbd] pnp weak: inliers=%d (fail=%d)", n_inl, track_fail_);
            detectAndStore(gray, stamp);
            return;
        }

        // solvePnPRansac: 把上一帧相机系 3D 点变换到当前相机系的 R,t
        cv::Mat Rcv;
        cv::Rodrigues(rvec, Rcv);
        Eigen::Matrix4d T_cur_prev = Eigen::Matrix4d::Identity();
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) T_cur_prev(r, c) = Rcv.at<double>(r, c);
        T_cur_prev(0, 3) = tvec.at<double>(0);
        T_cur_prev(1, 3) = tvec.at<double>(1);
        T_cur_prev(2, 3) = tvec.at<double>(2);
        // 里程计累积: T_wc <- T_wc * inv(T_cur_prev)
        Twc_ = Twc_ * T_cur_prev.inverse();
        publish(stamp, n_inl);

        static int log_n = 0;
        if (++log_n % 30 == 0) {
            const Eigen::Vector3d dp = T_cur_prev.inverse().block<3, 1>(0, 3);
            ROS_INFO("[vo_rgbd] inl=%d step=%.3fm dt=%.3fs ok=%d fail=%d",
                     n_inl, dp.norm(), stamp - prev_stamp_, track_ok_ + 1, track_fail_);
        }
        ++track_ok_;

        detectAndStore(gray, stamp);
    }

    void detectAndStore(const cv::Mat& gray, double stamp) {
        std::vector<cv::Point2f> pts;
        cv::goodFeaturesToTrack(gray, pts, max_features_, 0.01, 8.0);
        prev_pts_.clear();
        prev_obj_.clear();
        prev_pts_.reserve(pts.size());
        prev_obj_.reserve(pts.size());
        for (const auto& p : pts) {
            cv::Point3f q;
            if (!backProject(static_cast<int>(p.x), static_cast<int>(p.y), K_, q)) continue;
            prev_pts_.push_back(p);
            prev_obj_.push_back(q);
        }
        prev_gray_ = gray.clone();
        prev_stamp_ = stamp;

        // 诊断 (2026-12-02): 特征里有深度值的比例 + 深度图整体有效率。
        // 现场 depth 160x120 / color 640x480, 若有效率很低说明对齐/量程有问题。
        static int dbg_n = 0;
        if (++dbg_n % 20 == 1) {
            double nz = -1.0, zmin = -1.0, zmax = -1.0;
            if (have_depth_ && !depth_img_.empty()) {
                long total = 0, valid = 0;
                for (int v = 0; v < depth_img_.rows; v += 2) {
                    for (int u = 0; u < depth_img_.cols; u += 2) {
                        float z = -1.0f;
                        if (depth_img_.type() == CV_16UC1)
                            z = depth_img_.at<uint16_t>(v, u) * static_cast<float>(depth_scale_);
                        else if (depth_img_.type() == CV_32FC1)
                            z = depth_img_.at<float>(v, u);
                        ++total;
                        if (z > 0.05f && std::isfinite(z)) {
                            ++valid;
                            if (zmin < 0.0 || z < zmin) zmin = z;
                            if (z > zmax) zmax = z;
                        }
                    }
                }
                if (total > 0) nz = static_cast<double>(valid) / total;
            }
            ROS_INFO("[vo_rgbd] feats=%zu with_depth=%zu depth_valid=%.2f z=[%.2f,%.2f] "
                     "depth=%dx%d color=%dx%d",
                     pts.size(), prev_pts_.size(), nz, zmin, zmax,
                     depth_img_.cols, depth_img_.rows, color_w_, color_h_);
        }
    }

    void publish(double stamp, int inliers) {
        geometry_msgs::PoseWithCovarianceStamped msg;
        msg.header.stamp = ros::Time().fromSec(stamp);
        msg.header.frame_id = "vo_odom";
        const Eigen::Matrix3d R = Twc_.block<3, 3>(0, 0);
        const Eigen::Quaterniond q(R);
        msg.pose.pose.position.x = Twc_(0, 3);
        msg.pose.pose.position.y = Twc_(1, 3);
        msg.pose.pose.position.z = Twc_(2, 3);
        msg.pose.pose.orientation.w = q.w();
        msg.pose.pose.orientation.x = q.x();
        msg.pose.pose.orientation.y = q.y();
        msg.pose.pose.orientation.z = q.z();
        // 协方差: 旋转固定 0.02rad, 平移随内点数, 下限 3cm
        const double st = 0.03 + 0.30 / std::max(1, inliers);
        auto& c = msg.pose.covariance;
        for (int i = 0; i < 36; ++i) c[i] = 0.0;
        c[0] = c[7] = c[14] = 0.02 * 0.02;
        c[21] = c[28] = c[35] = st * st;
        pub_.publish(msg);
    }

    ros::NodeHandle nh_, pnh_;
    ros::Subscriber color_sub_, depth_sub_, info_sub_;
    ros::Publisher pub_;
    std::string color_topic_, depth_topic_, info_topic_, out_topic_;

    cv::Mat K_, dist_;
    bool have_K_ = false;

    cv::Mat depth_img_;
    ros::Time depth_stamp_;
    bool have_depth_ = false;

    cv::Mat prev_gray_;
    std::vector<cv::Point2f> prev_pts_;
    std::vector<cv::Point3f> prev_obj_;
    double prev_stamp_ = 0.0;

    Eigen::Matrix4d Twc_ = Eigen::Matrix4d::Identity();
    int color_w_ = 0, color_h_ = 0;

    int max_features_ = 250;
    int min_inliers_ = 25;
    double min_depth_ = 0.3;
    double max_depth_ = 8.0;
    double depth_scale_ = 0.001;
    double max_dt_ = 0.5;
    double depth_tol_ = 0.10;

    int track_ok_ = 0;
    int track_fail_ = 0;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "vo_rgbd");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");
    VoRgbdNode node(nh, pnh);
    ros::spin();
    return 0;
}
