#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <exception>
#include <type_traits>

#include "laser_mapping.h"
#include "utils.h"

namespace faster_lio {

namespace {

YAML::Node Child(const YAML::Node &node, const char *key) {
    return (node && node.IsMap()) ? node[key] : YAML::Node();
}

/// Read an optional key, falling back to a default. Used only for genuinely
/// optional tuning knobs; required core keys go through Require().
template <typename T>
T Read(const YAML::Node &node, const T &fallback) {
    if (!node) {
        return fallback;
    }
    try {
        return node.as<T>();
    } catch (...) {
        return fallback;
    }
}

/// Read a required key; missing/invalid values fail InitWithoutROS() instead of
/// silently falling back to zero/identity (upstream behaviour).
template <typename T>
bool Require(const YAML::Node &node, const char *key, T &out) {
    if (!node) {
        LOG(ERROR) << "missing required config: " << key;
        return false;
    }
    try {
        out = node.as<T>();
    } catch (const std::exception &e) {
        LOG(ERROR) << "invalid config " << key << ": " << e.what();
        return false;
    }
    return true;
}

}  // namespace

bool LaserMapping::InitWithoutROS(const std::string &config_yaml) {
    LOG(INFO) << "init laser mapping from " << config_yaml;
    if (!LoadParamsFromYAML(config_yaml)) {
        return false;
    }

    // localmap init (after LoadParams)
    ivox_ = std::make_shared<IVoxType>(ivox_options_);

    // esekf init
    std::vector<double> epsi(23, 0.001);
    kf_.init_dyn_share(
        get_f, df_dx, df_dw,
        [this](state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data) { ObsModel(s, ekfom_data); },
        options::NUM_MAX_ITERATIONS, epsi.data());

    if (std::is_same<IVoxType, IVox<3, IVoxNodeType::PHC, pcl::PointXYZI>>::value == true) {
        LOG(INFO) << "using phc ivox";
    } else if (std::is_same<IVoxType, IVox<3, IVoxNodeType::DEFAULT, pcl::PointXYZI>>::value == true) {
        LOG(INFO) << "using default ivox";
    }

    return true;
}

bool LaserMapping::LoadParamsFromYAML(const std::string &yaml_file) {
    // get params from yaml
    YAML::Node yaml;
    try {
        yaml = YAML::LoadFile(yaml_file);
    } catch (const std::exception &e) {
        LOG(ERROR) << "failed to load config " << yaml_file << ": " << e.what();
        return false;
    }

    const YAML::Node mapping = Child(yaml, "mapping");
    if (!mapping || !mapping.IsMap()) {
        LOG(ERROR) << "missing required config section: mapping";
        return false;
    }
    const YAML::Node preprocess = Child(yaml, "preprocess");

    // Required core keys. A typo/missing value must fail, not degrade to a
    // zero translation / identity rotation silently.
    double gyr_cov, acc_cov, b_gyr_cov, b_acc_cov, filter_size_surf_min;
    float det_range, ivox_resolution;
    if (!Require(Child(mapping, "gyr_cov"), "mapping/gyr_cov", gyr_cov) ||
        !Require(Child(mapping, "acc_cov"), "mapping/acc_cov", acc_cov) ||
        !Require(Child(mapping, "b_gyr_cov"), "mapping/b_gyr_cov", b_gyr_cov) ||
        !Require(Child(mapping, "b_acc_cov"), "mapping/b_acc_cov", b_acc_cov) ||
        !Require(Child(mapping, "det_range"), "mapping/det_range", det_range) ||
        !Require(Child(yaml, "filter_size_surf"), "filter_size_surf", filter_size_surf_min) ||
        !Require(Child(yaml, "filter_size_map"), "filter_size_map", filter_size_map_min_) ||
        !Require(Child(yaml, "ivox_grid_resolution"), "ivox_grid_resolution", ivox_resolution) ||
        !Require(Child(mapping, "extrinsic_T"), "mapping/extrinsic_T", extrinT_) ||
        !Require(Child(mapping, "extrinsic_R"), "mapping/extrinsic_R", extrinR_)) {
        return false;
    }
    if (extrinT_.size() < 3 || extrinR_.size() < 9) {
        LOG(ERROR) << "invalid mapping/extrinsic_T or mapping/extrinsic_R";
        return false;
    }

    // Optional tuning knobs (documented lenient contract in PATCHES.md).
    const int lidar_type = Read<int>(Child(preprocess, "lidar_type"), 0);
    const int ivox_nearby_type = Read<int>(Child(yaml, "ivox_nearby_type"), 18);
    options::NUM_MAX_ITERATIONS = Read<int>(Child(yaml, "max_iteration"), 4);
    options::ESTI_PLANE_THRESHOLD = Read<float>(Child(yaml, "esti_plane_threshold"), 0.1f);
    cube_len_ = Read<int>(Child(yaml, "cube_side_length"), 200);
    extrinsic_est_en_ = Read<bool>(Child(mapping, "extrinsic_est_en"), true);

    det_range_ = det_range;
    ivox_options_.resolution_ = ivox_resolution;
    ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY18;
    if (ivox_nearby_type == 0) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::CENTER;
    } else if (ivox_nearby_type == 6) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY6;
    } else if (ivox_nearby_type == 18) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY18;
    } else if (ivox_nearby_type == 26) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY26;
    } else {
        LOG(WARNING) << "unknown ivox_nearby_type, use NEARBY18";
    }

    if (lidar_type != 0) {
        // preprocess/lidar_type only mattered for the removed Livox preprocessor.
        LOG(INFO) << "ignoring preprocess/lidar_type in the ROS-free core: " << lidar_type;
    }

    voxel_scan_.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);

    const common::V3D lidar_T_wrt_IMU = common::VecFromArray<double>(extrinT_);
    const common::M3D lidar_R_wrt_IMU = common::MatFromArray<double>(extrinR_);

    p_imu_->SetExtrinsic(lidar_T_wrt_IMU, lidar_R_wrt_IMU);
    p_imu_->SetGyrCov(common::V3D(gyr_cov, gyr_cov, gyr_cov));
    p_imu_->SetAccCov(common::V3D(acc_cov, acc_cov, acc_cov));
    p_imu_->SetGyrBiasCov(common::V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
    p_imu_->SetAccBiasCov(common::V3D(b_acc_cov, b_acc_cov, b_acc_cov));

    return true;
}

LaserMapping::LaserMapping() { p_imu_.reset(new ImuProcess()); }

void LaserMapping::inputCloud(const PointCloudType::Ptr &cloud, double start_time, double end_time) {
    std::lock_guard<std::mutex> lock(mtx_buffer_);
    if (!lidar_buffer_.empty() && start_time < last_timestamp_lidar_) {
        LOG(WARNING) << "lidar loop back, clear buffer";
        lidar_buffer_.clear();
        time_buffer_.clear();
        lidar_end_buffer_.clear();
    }

    last_timestamp_lidar_ = start_time;
    lidar_buffer_.push_back(cloud);
    time_buffer_.push_back(start_time);
    lidar_end_buffer_.push_back(end_time);
}

void LaserMapping::inputImu(const IMUSample &imu) {
    IMUPtr msg = std::make_shared<const IMUSample>(imu);

    std::lock_guard<std::mutex> lock(mtx_buffer_);
    if (imu.time < last_timestamp_imu_) {
        LOG(WARNING) << "imu loop back, clear buffer";
        imu_buffer_.clear();
    }

    last_timestamp_imu_ = imu.time;
    imu_buffer_.push_back(msg);
}

void LaserMapping::Run() { processOnce(); }

bool LaserMapping::processOnce() {
    if (!SyncPackages()) {
        return false;
    }

    /// IMU process, kf prediction, undistortion
    p_imu_->Process(measures_, kf_, scan_undistort_);
    if (scan_undistort_ == nullptr || scan_undistort_->empty()) {
        LOG(WARNING) << "No point, skip this scan!";
        return false;
    }

    /// the first scan
    if (flg_first_scan_) {
        state_point_ = kf_.get_x();
        scan_down_world_->resize(scan_undistort_->size());
        for (size_t i = 0; i < scan_undistort_->size(); i++) {
            PointBodyToWorld(&scan_undistort_->points[i], &scan_down_world_->points[i]);
        }
        ivox_->AddPoints(scan_down_world_->points);
        first_lidar_time_ = measures_.lidar_bag_time_;
        flg_first_scan_ = false;
        return true;
    }
    flg_EKF_inited_ = (measures_.lidar_bag_time_ - first_lidar_time_) >= options::INIT_TIME;

    /// downsample
    Timer::Evaluate(
        [&, this]() {
            voxel_scan_.setInputCloud(scan_undistort_);
            voxel_scan_.filter(*scan_down_body_);
        },
        "Downsample PointCloud");

    int cur_pts = scan_down_body_->size();
    if (cur_pts < 5) {
        LOG(WARNING) << "Too few points, skip this scan!" << scan_undistort_->size() << ", " << scan_down_body_->size();
        return false;
    }
    scan_down_world_->resize(cur_pts);
    nearest_points_.resize(cur_pts);
    residuals_.resize(cur_pts, 0);
    point_selected_surf_.resize(cur_pts, true);
    plane_coef_.resize(cur_pts, common::V4F::Zero());

    // ICP and iterated Kalman filter update
    Timer::Evaluate(
        [&, this]() {
            // iterated state estimation
            double solve_H_time = 0;
            // update the observation model, will call nn and point-to-plane residual computation
            kf_.update_iterated_dyn_share_modified(options::LASER_POINT_COV, solve_H_time);
            // save the state
            state_point_ = kf_.get_x();
            euler_cur_ = SO3ToEuler(state_point_.rot);
            pos_lidar_ = state_point_.pos + state_point_.rot * state_point_.offset_T_L_I;
        },
        "IEKF Solve and Update");

    // update local map
    Timer::Evaluate([&, this]() { MapIncremental(); }, "    Incremental Mapping");

    LOG(INFO) << "[ mapping ]: In num: " << scan_undistort_->points.size() << " downsamp " << cur_pts
              << " Map grid num: " << ivox_->NumValidGrids() << " effect num : " << effect_feat_num_;

    // Debug variables
    frame_num_++;
    return true;
}

bool LaserMapping::SyncPackages() {
    if (lidar_buffer_.empty() || imu_buffer_.empty()) {
        return false;
    }

    /*** push a lidar scan ***/
    if (!lidar_pushed_) {
        measures_.lidar_ = lidar_buffer_.front();
        measures_.lidar_bag_time_ = time_buffer_.front();
        lidar_end_time_ = lidar_end_buffer_.front();

        if (measures_.lidar_ != nullptr && !measures_.lidar_->points.empty() &&
            lidar_end_time_ <= measures_.lidar_bag_time_) {
            // Fallback to upstream's per-point time when the caller omits end_time.
            lidar_end_time_ = measures_.lidar_bag_time_ + measures_.lidar_->points.back().curvature / double(1000);
        }
        measures_.lidar_end_time_ = lidar_end_time_;
        lidar_pushed_ = true;
    }

    if (last_timestamp_imu_ < lidar_end_time_) {
        return false;
    }

    /*** push imu_ data, and pop from imu_ buffer ***/
    measures_.imu_.clear();
    while (!imu_buffer_.empty() && imu_buffer_.front()->time <= lidar_end_time_) {
        measures_.imu_.push_back(imu_buffer_.front());
        imu_buffer_.pop_front();
    }

    lidar_buffer_.pop_front();
    time_buffer_.pop_front();
    lidar_end_buffer_.pop_front();
    lidar_pushed_ = false;
    return true;
}

void LaserMapping::PrintState(const state_ikfom &s) {
    LOG(INFO) << "state r: " << s.rot.coeffs().transpose() << ", t: " << s.pos.transpose()
              << ", off r: " << s.offset_R_L_I.coeffs().transpose() << ", t: " << s.offset_T_L_I.transpose();
}

void LaserMapping::MapIncremental() {
    PointVector points_to_add;
    PointVector point_no_need_downsample;

    int cur_pts = scan_down_body_->size();
    points_to_add.reserve(cur_pts);
    point_no_need_downsample.reserve(cur_pts);

    // GCC 7.5 has no PSTL: run serially. Both output vectors are appended here,
    // so this loop must not be parallelized without a lock.
    for (int i = 0; i < cur_pts; ++i) {
        /* transform to world frame */
        PointBodyToWorld(&(scan_down_body_->points[i]), &(scan_down_world_->points[i]));

        /* decide if need add to map */
        PointType &point_world = scan_down_world_->points[i];
        if (!nearest_points_[i].empty() && flg_EKF_inited_) {
            const PointVector &points_near = nearest_points_[i];

            Eigen::Vector3f center =
                ((point_world.getVector3fMap() / filter_size_map_min_).array().floor() + 0.5) * filter_size_map_min_;

            Eigen::Vector3f dis_2_center = points_near[0].getVector3fMap() - center;

            if (fabs(dis_2_center.x()) > 0.5 * filter_size_map_min_ &&
                fabs(dis_2_center.y()) > 0.5 * filter_size_map_min_ &&
                fabs(dis_2_center.z()) > 0.5 * filter_size_map_min_) {
                point_no_need_downsample.emplace_back(point_world);
                continue;
            }

            bool need_add = true;
            float dist = common::calc_dist(point_world.getVector3fMap(), center);
            if (points_near.size() >= options::NUM_MATCH_POINTS) {
                for (int readd_i = 0; readd_i < options::NUM_MATCH_POINTS; readd_i++) {
                    if (common::calc_dist(points_near[readd_i].getVector3fMap(), center) < dist + 1e-6) {
                        need_add = false;
                        break;
                    }
                }
            }
            if (need_add) {
                points_to_add.emplace_back(point_world);
            }
        } else {
            points_to_add.emplace_back(point_world);
        }
    }

    Timer::Evaluate(
        [&, this]() {
            ivox_->AddPoints(points_to_add);
            ivox_->AddPoints(point_no_need_downsample);
        },
        "    IVox Add Points");
}

/**
 * Lidar point cloud registration
 * will be called by the eskf custom observation model
 * compute point-to-plane residual here
 * @param s kf state
 * @param ekfom_data H matrix
 */
void LaserMapping::ObsModel(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data) {
    int cnt_pts = scan_down_body_->size();

    Timer::Evaluate(
        [&, this]() {
            auto R_wl = (s.rot * s.offset_R_L_I).cast<float>();
            auto t_wl = (s.rot * s.offset_T_L_I + s.pos).cast<float>();

            /** closest surface search and residual computation **/
            // GCC 7.5 has no PSTL: OpenMP over independent per-point state.
#pragma omp parallel for schedule(static)
            for (int i = 0; i < cnt_pts; ++i) {
                PointType &point_body = scan_down_body_->points[i];
                PointType &point_world = scan_down_world_->points[i];

                /* transform to world frame */
                common::V3F p_body = point_body.getVector3fMap();
                point_world.getVector3fMap() = R_wl * p_body + t_wl;
                point_world.intensity = point_body.intensity;

                auto &points_near = nearest_points_[i];
                if (ekfom_data.converge) {
                    /** Find the closest surfaces in the map **/
                    points_near.clear();
                    ivox_->GetClosestPoint(point_world, points_near, options::NUM_MATCH_POINTS);
                    point_selected_surf_[i] = points_near.size() >= options::MIN_NUM_MATCH_POINTS;
                    if (point_selected_surf_[i]) {
                        point_selected_surf_[i] =
                            common::esti_plane(plane_coef_[i], points_near, options::ESTI_PLANE_THRESHOLD);
                    }
                }

                if (point_selected_surf_[i]) {
                    auto temp = point_world.getVector4fMap();
                    temp[3] = 1.0;
                    float pd2 = plane_coef_[i].dot(temp);

                    bool valid_corr = p_body.norm() > 81 * pd2 * pd2;
                    if (valid_corr) {
                        point_selected_surf_[i] = true;
                        residuals_[i] = pd2;
                    } else {
                        point_selected_surf_[i] = false;
                    }
                }
            }
        },
        "    ObsModel (Lidar Match)");

    effect_feat_num_ = 0;

    corr_pts_.resize(cnt_pts);
    corr_norm_.resize(cnt_pts);
    for (int i = 0; i < cnt_pts; i++) {
        if (point_selected_surf_[i]) {
            corr_norm_[effect_feat_num_] = plane_coef_[i];
            corr_pts_[effect_feat_num_] = scan_down_body_->points[i].getVector4fMap();
            corr_pts_[effect_feat_num_][3] = residuals_[i];

            effect_feat_num_++;
        }
    }
    corr_pts_.resize(effect_feat_num_);
    corr_norm_.resize(effect_feat_num_);

    if (effect_feat_num_ < 1) {
        ekfom_data.valid = false;
        LOG(WARNING) << "No Effective Points!";
        return;
    }

    Timer::Evaluate(
        [&, this]() {
            /*** Computation of Measurement Jacobian matrix H and measurements vector ***/
            ekfom_data.h_x = Eigen::MatrixXd::Zero(effect_feat_num_, 12);  // 23
            ekfom_data.h.resize(effect_feat_num_);

            const common::M3F off_R = s.offset_R_L_I.toRotationMatrix().cast<float>();
            const common::V3F off_t = s.offset_T_L_I.cast<float>();
            const common::M3F Rt = s.rot.toRotationMatrix().transpose().cast<float>();

            // GCC 7.5 has no PSTL: OpenMP over independent rows of h_x/h.
#pragma omp parallel for schedule(static)
            for (int i = 0; i < effect_feat_num_; ++i) {
                common::V3F point_this_be = corr_pts_[i].head<3>();
                common::M3F point_be_crossmat = SKEW_SYM_MATRIX(point_this_be);
                common::V3F point_this = off_R * point_this_be + off_t;
                common::M3F point_crossmat = SKEW_SYM_MATRIX(point_this);

                /*** get the normal vector of closest surface/corner ***/
                common::V3F norm_vec = corr_norm_[i].head<3>();

                /*** calculate the Measurement Jacobian matrix H ***/
                common::V3F C(Rt * norm_vec);
                common::V3F A(point_crossmat * C);

                if (extrinsic_est_en_) {
                    common::V3F B(point_be_crossmat * off_R.transpose() * C);
                    ekfom_data.h_x.block<1, 12>(i, 0) << norm_vec[0], norm_vec[1], norm_vec[2], A[0], A[1], A[2], B[0],
                        B[1], B[2], C[0], C[1], C[2];
                } else {
                    ekfom_data.h_x.block<1, 12>(i, 0) << norm_vec[0], norm_vec[1], norm_vec[2], A[0], A[1], A[2], 0.0,
                        0.0, 0.0, 0.0, 0.0, 0.0;
                }

                /*** Measurement: distance to the closest surface/corner ***/
                ekfom_data.h(i) = -corr_pts_[i][3];
            }
        },
        "    ObsModel (IEKF Build Jacobian)");
}

/////////////////////////////////////  core getters /////////////////////////////////////////////////////

bool LaserMapping::getOdometry(PoseStamped &out) const {
    if (flg_first_scan_) {
        return false;
    }

    out.time = lidar_end_time_;
    out.rot = state_point_.rot.toRotationMatrix();
    out.trans = state_point_.pos;
    out.vel = state_point_.vel;
    return true;
}

bool LaserMapping::getBodyCloud(PointCloudType::Ptr &out) const {
    if (flg_first_scan_ || scan_down_body_ == nullptr || scan_down_body_->empty()) {
        return false;
    }
    out = scan_down_body_;
    return true;
}

bool LaserMapping::getWorldCloud(PointCloudType::Ptr &out) const {
    if (flg_first_scan_ || scan_down_world_ == nullptr || scan_down_world_->empty()) {
        return false;
    }
    out = scan_down_world_;
    return true;
}

bool LaserMapping::getGlobalMap(PointVector &out) const {
    out.clear();
    if (ivox_ == nullptr) {
        return false;
    }
    ivox_->GetAllPoints(out);
    return !out.empty();
}

///////////////////////////  private method /////////////////////////////////////////////////////////////////////

void LaserMapping::PointBodyToWorld(const PointType *pi, PointType *const po) {
    common::V3D p_body(pi->x, pi->y, pi->z);
    common::V3D p_global(state_point_.rot * (state_point_.offset_R_L_I * p_body + state_point_.offset_T_L_I) +
                         state_point_.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void LaserMapping::PointBodyToWorld(const common::V3F &pi, PointType *const po) {
    common::V3D p_body(pi.x(), pi.y(), pi.z());
    common::V3D p_global(state_point_.rot * (state_point_.offset_R_L_I * p_body + state_point_.offset_T_L_I) +
                         state_point_.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = std::abs(po->z);
}

}  // namespace faster_lio
