#ifndef FASTER_LIO_LASER_MAPPING_H
#define FASTER_LIO_LASER_MAPPING_H

#include <pcl/filters/voxel_grid.h>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "imu_processing.hpp"
#include "ivox3d/ivox3d.h"
#include "options.h"

namespace faster_lio {

/// ROS-free laser mapping core.
///
/// The upstream ROS transport (subscribers/publishers/TF/Livox callbacks) and
/// the Livox point-cloud preprocessor were removed; point clouds and IMU
/// samples are fed through inputCloud()/inputImu() and processed synchronously
/// with processOnce(). The LIO math (IMUProcess, ObsModel, MapIncremental,
/// iVox) is unchanged.
class LaserMapping {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

#ifdef IVOX_NODE_TYPE_PHC
    using IVoxType = IVox<3, IVoxNodeType::PHC, PointType>;
#else
    using IVoxType = IVox<3, IVoxNodeType::DEFAULT, PointType>;
#endif

    LaserMapping();
    ~LaserMapping() {
        scan_down_body_ = nullptr;
        scan_undistort_ = nullptr;
        scan_down_world_ = nullptr;
        LOG(INFO) << "laser mapping deconstruct";
    }

    /// init without ros
    bool InitWithoutROS(const std::string &config_yaml);

    /// keep the upstream entry name: runs one synchronous processOnce()
    void Run();

    /// feed one lidar scan (frame start/end in seconds; curvature = per-point
    /// time offset in ms) and one core IMU sample.
    void inputCloud(const PointCloudType::Ptr &cloud, double start_time, double end_time);
    void inputImu(const IMUSample &imu);

    /// process one synchronized lidar+IMU frame; true if a scan was consumed.
    bool processOnce();

    /// sync lidar with imu
    bool SyncPackages();

    /// interface of mtk, customized obseravtion model
    void ObsModel(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data);

    /// read-only outputs for the IFrontend adapter
    bool getOdometry(PoseStamped &out) const;
    bool getBodyCloud(PointCloudType::Ptr &out) const;
    bool getWorldCloud(PointCloudType::Ptr &out) const;
    /// Current iVox nodes only (iVox is an LRU; this is not a full history).
    bool getGlobalMap(PointVector &out) const;

   private:
    void PointBodyToWorld(PointType const *pi, PointType *const po);
    void PointBodyToWorld(const common::V3F &pi, PointType *const po);

    void MapIncremental();

    bool LoadParamsFromYAML(const std::string &yaml);

    void PrintState(const state_ikfom &s);

   private:
    /// modules
    IVoxType::Options ivox_options_;
    std::shared_ptr<IVoxType> ivox_ = nullptr;    // localmap in ivox
    std::shared_ptr<ImuProcess> p_imu_ = nullptr;  // imu process

    /// local map related
    float det_range_ = 300.0f;
    double cube_len_ = 0;
    double filter_size_map_min_ = 0;
    bool localmap_initialized_ = false;

    /// params
    std::vector<double> extrinT_{3, 0.0};  // lidar-imu translation
    std::vector<double> extrinR_{9, 0.0};  // lidar-imu rotation

    /// point clouds data
    CloudPtr scan_undistort_{new PointCloudType()};   // scan after undistortion
    CloudPtr scan_down_body_{new PointCloudType()};   // downsampled scan in body
    CloudPtr scan_down_world_{new PointCloudType()};  // downsampled scan in world
    std::vector<PointVector> nearest_points_;         // nearest points of current scan
    common::VV4F corr_pts_;                           // inlier pts
    common::VV4F corr_norm_;                          // inlier plane norms
    pcl::VoxelGrid<PointType> voxel_scan_;            // voxel filter for current scan
    std::vector<float> residuals_;                    // point-to-plane residuals
    std::vector<char> point_selected_surf_;           // selected points
    common::VV4F plane_coef_;                         // plane coeffs

    std::mutex mtx_buffer_;
    std::deque<double> time_buffer_;
    std::deque<double> lidar_end_buffer_;
    std::deque<PointCloudType::Ptr> lidar_buffer_;
    std::deque<IMUPtr> imu_buffer_;

    /// options
    double last_timestamp_lidar_ = 0;
    double lidar_end_time_ = 0;
    double last_timestamp_imu_ = -1.0;
    double first_lidar_time_ = 0.0;
    bool lidar_pushed_ = false;

    /// statistics and flags ///
    bool flg_first_scan_ = true;
    bool flg_EKF_inited_ = false;
    int effect_feat_num_ = 0, frame_num_ = 0;

    ///////////////////////// EKF inputs and output ///////////////////////////////////////////////////////
    common::MeasureGroup measures_;                    // sync IMU and lidar scan
    esekfom::esekf<state_ikfom, 12, input_ikfom> kf_;  // esekf
    state_ikfom state_point_;                          // ekf current state
    vect3 pos_lidar_;                                  // lidar position after eskf update
    common::V3D euler_cur_ = common::V3D::Zero();      // rotation in euler angles
    bool extrinsic_est_en_ = true;
};

}  // namespace faster_lio

#endif  // FASTER_LIO_LASER_MAPPING_H
