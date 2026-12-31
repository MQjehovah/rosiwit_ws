// src/algorithms/localization/localization_pipeline.cpp
#include "algorithms/localization/localization_pipeline.h"
#include "algorithms/localization/fusion/ekf_pose_fusion.h"
#include "algorithms/localization/motion_prior/ekf_motion_prior.h"

#include <malloc.h>
#include "algorithms/localization/localization_factory.h"
#include "algorithms/localization/localization_utils.h"
#include "algorithms/localization/localization_health.h"
#include "algorithms/localization/localization_accept.h"
#include "algorithms/localization/localization_consensus.h"
#include "algorithms/localization/recovery_sanity.h"
#include "algorithms/localization/maintainer/insert_gate.h"
#include "algorithms/localization/maintainer/observation_ledger.h"
#include "algorithms/localization/frame_perf.h"
#include "algorithms/localization/matcher/gicp_matcher.h"
#include "algorithms/localization/registration_metrics.h"
#include "algorithms/map_store/map_store_factory.h"
#include "algorithms/map_store/working_map_io.h"
#include "algorithms/map_store/grid_map_io.h"
#include "algorithms/grid_map/grid_map_factory.h"
#include "slam_core/map_evidence.h"
#include "slam_core/map_weight_config.h"
#include <unordered_map>


#include <cmath>
#include <Eigen/Geometry>
#include <iostream>
#include <fstream>
#include <iomanip>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstdio>
#include <limits>
#include <sys/stat.h>
#if defined(__linux__)
#include <sys/resource.h>
#endif
#include <unistd.h>       // nice(): 工作图落盘线程降优先级 (只需放宽, 无需特权)
#include <cerrno>
#include <cstring>
#include <pcl/io/pcd_io.h>
#include <pcl/registration/gicp.h>
#include <pcl/common/transforms.h>

#ifndef YAML_CPP_DISABLED
#include <yaml-cpp/yaml.h>
#endif

#include "slam_core/map_files.h"
#include "slam_core/diagnostics.h"
#include "slam_core/debug_json.h"
#include <sstream>

namespace rosiwit_slam {
using diag::FlightRecorder;

// ---- 诊断探针开关 (环境变量; 默认静默: 生产不刷屏、不写盘) ----
//   ROSIWIT_LOC_PROBE=1  : 逐帧 [LocProbe]/[RejectProbe]/[DeskewDiag]/[FitSweep]
//   ROSIWIT_DUMP_FRAME=1 : 首个好帧/坏帧转储 PCD 到 /tmp/slamdump{,_good} (离线对账)
// 回放/实车排查时给节点置位即可, 不用重编 (逐帧对账: /tmp/frame_lag.py).
static const bool kLocProbe = std::getenv("ROSIWIT_LOC_PROBE") != nullptr;
static const bool kYawInjectDiag = true;   // 临时: 注入位姿一致性诊断
static const bool kDumpFrame = std::getenv("ROSIWIT_DUMP_FRAME") != nullptr;

namespace {
// fitness_base 探测的底图 crop / KD 树在后台任务里按 job 构建 (2026-11-29),
// 不用文件级静态缓存 —— 多实例 (单测) 不会互相污染, 也不在跟踪线程上建树。


// 工作图栅格路径: 与点云同目录, <dir>/map.grid.pgm
std::string workingGridPath(const std::string& map_path) {
    std::string dir = ".";
    const size_t slash = map_path.find_last_of("/");
    if (slash != std::string::npos) dir = map_path.substr(0, slash);
    return dir + "/map.grid.pgm";
}

// 简单体素降采样 (底图-only 覆盖率用): 与 matcher 的口径一致即可, 不必完全相同
CloudType::Ptr voxelDownsample(const CloudType::Ptr& in, float voxel) {
    CloudType::Ptr out(new CloudType());
    std::unordered_map<uint64_t, int> seen;
    const float inv = 1.0f / std::max(0.05f, voxel);
    out->reserve(in->size() / 4 + 8);
    for (const auto& p : in->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const int32_t ix = static_cast<int32_t>(std::floor(p.x * inv));
        const int32_t iy = static_cast<int32_t>(std::floor(p.y * inv));
        const int32_t iz = static_cast<int32_t>(std::floor(p.z * inv));
        const uint64_t key = (static_cast<uint64_t>(static_cast<uint32_t>(ix)) * 73856093ull) ^
                             (static_cast<uint64_t>(static_cast<uint32_t>(iy)) * 19349663ull) ^
                             (static_cast<uint64_t>(static_cast<uint32_t>(iz)) * 83492791ull);
        if (seen.find(key) != seen.end()) continue;
        seen.emplace(key, 0);
        out->push_back(p);
    }
    out->width = static_cast<uint32_t>(out->size());
    out->height = 1;
    return out;
}

// 相对上一输出位姿的限速：10Hz 帧输出和 50Hz predictAt 共用同一套数学，
// 保证同一时刻两个接口给出同一位姿（修正量按连续预测限幅）。
// base_r = base<-lidar 安装旋转: yaw 用世界/车体系求差并绕世界 z 左乘，
// 避免对倾斜安装姿态做传感器 z 右乘破坏 roll/pitch。
bool limitPoseStep(const PoseStamped& prev, double v_max, double wz_max, PoseStamped& p,
                   const M3D* base_r = nullptr) {
    const double dt = p.time - prev.time;
    if (!(dt > 1e-3 && dt < 0.5)) return false;
    bool clamped = false;
    const V3D dp = p.trans - prev.trans;
    const double dpn = dp.norm();
    if (dpn > 1e-12) {
        const double v = dpn / dt;
        if (v > v_max) {
            p.trans = prev.trans + dp * ((v_max * dt) / dpn);
            clamped = true;
        }
    }
    const M3D R_prev_base = base_r ? prev.rot * base_r->transpose() : prev.rot;
    const M3D R_p_base = base_r ? p.rot * base_r->transpose() : p.rot;
    const double yaw_prev = std::atan2(R_prev_base(1, 0), R_prev_base(0, 0));
    const double yaw_p = std::atan2(R_p_base(1, 0), R_p_base(0, 0));
    double dyaw = yaw_p - yaw_prev;
    while (dyaw > M_PI) dyaw -= 2.0 * M_PI;
    while (dyaw < -M_PI) dyaw += 2.0 * M_PI;
    const double wz = dyaw / dt;
    if (std::fabs(wz) > wz_max) {
        const double dyc = std::copysign(wz_max * dt, dyaw);
        p.rot = Eigen::AngleAxisd(dyc - dyaw, V3D::UnitZ()).toRotationMatrix() * p.rot;
        clamped = true;
    }
    return clamped;
}
} // namespace

namespace {
#ifndef YAML_CPP_DISABLED
template <typename T>
T getv(const YAML::Node& n, const char* key, const T& def) {
    if (n && n[key]) { try { return n[key].as<T>(); } catch (...) {} }
    return def;
}
#endif

} // namespace

bool LocalizationPipeline::init(const std::string& config_path) {
#ifndef YAML_CPP_DISABLED
    YAML::Node root;
    try {
        root = YAML::LoadFile(config_path);
    } catch (const std::exception& e) {
        std::cerr << "[LocPipeline] config load failed: " << e.what() << std::endl;
        return false;
    }
    YAML::Node loc = root["localization"];

    // 雷达 -> IMU 外参: 只从 global.extrinsics 读 (2026-12-09; 与建图前端、livo 同一处配置,
    // 旧位置根节点 r_il/t_il 不再读)。外参一般从 TF 读取 (ROS1 层解析后运行时注入 setMountExtrinsic),
    // 这里的配置值是没有 TF 时用的: 定位匹配前把扫描转到 IMU 系 (与建图前端一致), 没有则保持原样。
    const YAML::Node gext = (root["global"] && root["global"]["extrinsics"])
                                ? root["global"]["extrinsics"] : YAML::Node();
    const YAML::Node ext_r = gext ? gext["imu_lidar_rotation"] : YAML::Node();
    const YAML::Node ext_t = gext ? gext["imu_lidar_translation"] : YAML::Node();
    if (ext_r && ext_r.IsSequence() && ext_r.size() == 9) {
        Eigen::Matrix3d R;
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                R(r, c) = ext_r[r * 3 + c].as<double>();
            }
        }
        Eigen::Vector3d t = Eigen::Vector3d::Zero();
        if (ext_t && ext_t.IsSequence() && ext_t.size() == 3) {
            t << ext_t[0].as<double>(), ext_t[1].as<double>(),
                 ext_t[2].as<double>();
        }
        m_lidar_to_imu.setIdentity();
        m_lidar_to_imu.block<3, 3>(0, 0) = R.cast<float>();
        m_lidar_to_imu.block<3, 1>(0, 3) = t.cast<float>();
        m_lidar_to_imu_valid = true;
        std::cout << "[LocPipeline] lidar->imu extrinsic t=[" << t.transpose()
                  << "], scan will be transformed to IMU frame" << std::endl;
    }

    // 自转中心 (转动瞬心) 在 base 系的 xy: 差速底盘的轮速模型假设 base 原点就是瞬心;
    // 若 base 原点不在轮轴中点上则会差一个固定偏移. 标定方法见 yaml 注释 (必须用自转数据).
    if (loc["rotation_center"] && loc["rotation_center"].IsSequence() &&
        loc["rotation_center"].size() >= 2) {
        m_rot_center.x() = loc["rotation_center"][0].as<double>(0.0);
        m_rot_center.y() = loc["rotation_center"][1].as<double>(0.0);
    }
    YAML::Node pipe = loc["pipeline"];
    m_relocalizer_name = getv<std::string>(pipe, "relocalizer", m_relocalizer_name);
    m_prior_name       = getv<std::string>(pipe, "motion_prior", m_prior_name);
    m_local_map_name   = getv<std::string>(pipe, "local_map", m_local_map_name);
    m_matcher_name     = getv<std::string>(pipe, "matcher", m_matcher_name);
    m_monitor_name     = getv<std::string>(pipe, "monitor", m_monitor_name);
    m_maintainer_name  = getv<std::string>(pipe, "map_maintainer", m_maintainer_name);
    // Read the old pipeline keys first, then the dedicated maintainer settings.
    for (const char* section : {"pipeline", "maintainer"}) {
        const auto save = loc[section];
        m_working_map_save_min = getv<double>(save, "working_map_save_min", m_working_map_save_min);
        m_working_grid = getv<bool>(save, "working_grid", m_working_grid);
        m_working_grid_gen = getv<std::string>(save, "working_grid_generator", m_working_grid_gen);
        m_working_grid_res = getv<double>(save, "working_grid_resolution", m_working_grid_res);
        m_working_grid_min_h = getv<double>(save, "working_grid_min_height", m_working_grid_min_h);
        m_working_grid_max_h = getv<double>(save, "working_grid_max_height", m_working_grid_max_h);
    }
    // 子图 → 底图 周期结算: 锚定持续 N 秒就把剩余关键帧并进账本 (0=关闭)
    m_session_flush_anchor_s = getv<double>(pipe, "session_flush_anchor_s", m_session_flush_anchor_s);
    // 输出位姿限速 (安全防护): 超物理上限的位姿跳变按上限滑移, 不直通导航
    m_out_v_max  = getv<double>(pipe, "output_v_max", m_out_v_max);
    m_out_wz_max = getv<double>(pipe, "output_wz_max", m_out_wz_max);
    m_fusion_name      = getv<std::string>(pipe, "pose_fusion", m_fusion_name);
    if (!pipe || !pipe["pose_fusion"]) {
        // 兼容旧配置: pose_fusion 直接写在 localization 下 (设备 compat_legacy.yaml 就是这种)
        m_fusion_name = getv<std::string>(loc, "pose_fusion", m_fusion_name);
    }
    std::cout << "[LocPipeline] pose_fusion=" << m_fusion_name
              << (m_fusion_name == "direct" ? " (LIO relative observations ignored)" : "")
              << std::endl;
    // Shared defaults. Old stage-specific settings below override only that stage.
    if (auto motion = loc["motion"]) {
        const auto apply = [&](auto& cfg) {
            cfg.gravity = getv<double>(motion, "gravity", cfg.gravity);
            cfg.odom_vel_min_span = getv<double>(motion, "odom_vel_min_span", cfg.odom_vel_min_span);
            cfg.odom_vel_max_span = getv<double>(motion, "odom_vel_max_span", cfg.odom_vel_max_span);
        };
        apply(m_motion_cfg);
        apply(m_fusion_cfg);
    }
    {
        // 融合层参数 (localization.fusion.*), 只在 pose_fusion=eskf 时生效
        auto fc = loc["fusion"];
        if (fc) {
            m_fusion_cfg.gain_trans              = getv<double>(fc, "gain_trans", m_fusion_cfg.gain_trans);
            m_fusion_cfg.gravity                 = getv<double>(fc, "gravity", m_fusion_cfg.gravity);
            m_fusion_cfg.gravity_tol             = getv<double>(fc, "gravity_tol", m_fusion_cfg.gravity_tol);
            m_fusion_cfg.gain_rot                = getv<double>(fc, "gain_rot", m_fusion_cfg.gain_rot);
            m_fusion_cfg.max_correction_trans    = getv<double>(fc, "max_correction_trans", m_fusion_cfg.max_correction_trans);
            m_fusion_cfg.max_correction_rot_deg  = getv<double>(fc, "max_correction_rot_deg", m_fusion_cfg.max_correction_rot_deg);
            m_fusion_cfg.trans_cov_floor         = getv<double>(fc, "trans_cov_floor", m_fusion_cfg.trans_cov_floor);
        m_fusion_cfg.trans_update_mode       = getv<int>(fc, "trans_update_mode", m_fusion_cfg.trans_update_mode);
            m_fusion_cfg.rot_cov_floor           = getv<double>(fc, "rot_cov_floor", m_fusion_cfg.rot_cov_floor);
            m_fusion_cfg.process_trans           = getv<double>(fc, "process_trans", m_fusion_cfg.process_trans);
            m_fusion_cfg.process_rot             = getv<double>(fc, "process_rot", m_fusion_cfg.process_rot);
            m_fusion_cfg.chi2_gate               = getv<double>(fc, "chi2_gate", m_fusion_cfg.chi2_gate);
            m_fusion_cfg.max_odom_speed          = getv<double>(fc, "max_odom_speed", m_fusion_cfg.max_odom_speed);
            m_fusion_cfg.odom_vel_min_span       = getv<double>(fc, "odom_vel_min_span", m_fusion_cfg.odom_vel_min_span);
            m_fusion_cfg.odom_vel_max_span       = getv<double>(fc, "odom_vel_max_span", m_fusion_cfg.odom_vel_max_span);
            m_fusion_cfg.reject_in_place_trans   = getv<bool>(fc, "reject_in_place_trans", m_fusion_cfg.reject_in_place_trans);
            m_fusion_cfg.in_place_yaw_step_deg   = getv<double>(fc, "in_place_yaw_step_deg", m_fusion_cfg.in_place_yaw_step_deg);
            m_fusion_cfg.slip_ratio_lo           = getv<double>(fc, "slip_ratio_lo", m_fusion_cfg.slip_ratio_lo);
            m_fusion_cfg.slip_ratio_hi           = getv<double>(fc, "slip_ratio_hi", m_fusion_cfg.slip_ratio_hi);
            m_fusion_cfg.slip_yaw_thresh_deg     = getv<double>(fc, "slip_yaw_thresh_deg", m_fusion_cfg.slip_yaw_thresh_deg);
            m_fusion_cfg.odom_weight_min         = getv<double>(fc, "odom_weight_min", m_fusion_cfg.odom_weight_min);
            m_fusion_cfg.rel_max_gap             = getv<double>(fc, "rel_max_gap", m_fusion_cfg.rel_max_gap);
            m_fusion_cfg.rel_max_step            = getv<double>(fc, "rel_max_step", m_fusion_cfg.rel_max_step);
            m_fusion_cfg.match_vel_r             = getv<double>(fc, "match_vel_r", m_fusion_cfg.match_vel_r);
        m_fusion_cfg.match_vel_min_ratio     = getv<double>(fc, "match_vel_min_ratio", m_fusion_cfg.match_vel_min_ratio);
        m_fusion_cfg.degenerate_trans_ratio  =
            getv<double>(fc, "degenerate_trans_ratio", m_fusion_cfg.degenerate_trans_ratio);
        }
    }

    auto mc = loc["matcher"];
    if (mc) {
        m_matcher_cfg.voxel_resolution        = getv<double>(mc, "voxel_resolution", m_matcher_cfg.voxel_resolution);
        m_matcher_cfg.scan_voxel              = getv<double>(mc, "scan_voxel", m_matcher_cfg.scan_voxel);
        m_matcher_cfg.target_voxel            = getv<double>(mc, "target_voxel", m_matcher_cfg.target_voxel);
        m_matcher_cfg.max_iterations          = getv<int>(mc, "max_iterations", m_matcher_cfg.max_iterations);
        m_matcher_cfg.min_match_points        = getv<int>(mc, "min_match_points", m_matcher_cfg.min_match_points);
        m_matcher_cfg.max_correspondence_dist = getv<double>(mc, "max_correspondence_dist", m_matcher_cfg.max_correspondence_dist);
        m_matcher_cfg.transformation_epsilon  = getv<double>(mc, "transformation_epsilon", m_matcher_cfg.transformation_epsilon);
        m_matcher_cfg.time_limit_ms            = getv<double>(mc, "time_limit_ms", m_matcher_cfg.time_limit_ms);
        m_matcher_cfg.num_threads             = getv<int>(mc, "num_threads", m_matcher_cfg.num_threads);
        m_matcher_cfg.target_cov_reuse = getv<bool>(mc, "target_cov_reuse", m_matcher_cfg.target_cov_reuse);
        m_matcher_cfg.correspondence_reuse = getv<bool>(mc, "correspondence_reuse", m_matcher_cfg.correspondence_reuse);
        m_matcher_cfg.inlier_dist             = getv<double>(mc, "inlier_dist", m_matcher_cfg.inlier_dist);
        m_matcher_cfg.use_corr_decay          = getv<bool>(mc, "use_corr_decay", m_matcher_cfg.use_corr_decay);
        m_matcher_cfg.corr_dist_init          = getv<double>(mc, "corr_dist_init", m_matcher_cfg.corr_dist_init);
        m_matcher_cfg.corr_dist_min           = getv<double>(mc, "corr_dist_min", m_matcher_cfg.corr_dist_min);
        m_matcher_cfg.use_huber               = getv<bool>(mc, "use_huber", m_matcher_cfg.use_huber);
        m_matcher_cfg.huber_delta             = getv<double>(mc, "huber_delta", m_matcher_cfg.huber_delta);
        {
            const std::string rk = getv<std::string>(mc, "robust_kernel", "");
            if      (rk == "none")   m_matcher_cfg.robust_kernel = RobustKernel::NONE;
            else if (rk == "huber")  m_matcher_cfg.robust_kernel = RobustKernel::HUBER;
            else if (rk == "cauchy") m_matcher_cfg.robust_kernel = RobustKernel::CAUCHY;
            else if (rk == "tukey")  m_matcher_cfg.robust_kernel = RobustKernel::TUKEY;
            else if (rk == "gnc")    m_matcher_cfg.robust_kernel = RobustKernel::GNC;
            else if (!m_matcher_cfg.use_huber) m_matcher_cfg.robust_kernel = RobustKernel::NONE;
        }
        m_matcher_cfg.gnc_mu0 = getv<double>(mc, "gnc_mu0", m_matcher_cfg.gnc_mu0);
        m_matcher_cfg.gnc_decay = getv<double>(mc, "gnc_decay", m_matcher_cfg.gnc_decay);
        m_matcher_cfg.use_edge_feature        = getv<bool>(mc, "use_edge_feature", m_matcher_cfg.use_edge_feature);
        m_matcher_cfg.edge_line_ratio         = getv<double>(mc, "edge_line_ratio", m_matcher_cfg.edge_line_ratio);
        m_matcher_cfg.edge_valid_thr          = getv<double>(mc, "edge_valid_thr", m_matcher_cfg.edge_valid_thr);
        m_matcher_cfg.edge_min_extent         = getv<double>(mc, "edge_min_extent", m_matcher_cfg.edge_min_extent);
        m_matcher_cfg.edge_vertical_cos       = getv<double>(mc, "edge_vertical_cos", m_matcher_cfg.edge_vertical_cos);
        m_matcher_cfg.degeneracy_gate         = getv<bool>(mc, "degeneracy_gate", m_matcher_cfg.degeneracy_gate);
        m_matcher_cfg.degeneracy_eig_ratio    = getv<double>(mc, "degeneracy_eig_ratio", m_matcher_cfg.degeneracy_eig_ratio);
        m_matcher_cfg.min_correspondences     = getv<int>(mc, "min_correspondences", m_matcher_cfg.min_correspondences);
        m_matcher_cfg.dynamic_filter          = getv<bool>(mc, "dynamic_filter", m_matcher_cfg.dynamic_filter);
        m_matcher_cfg.dynamic_dist            = getv<double>(mc, "dynamic_dist", m_matcher_cfg.dynamic_dist);
        m_matcher_cfg.match_z_filter          = getv<bool>(mc, "match_z_filter", m_matcher_cfg.match_z_filter);
        m_matcher_cfg.match_z_min             = getv<double>(mc, "match_z_min", m_matcher_cfg.match_z_min);
        m_matcher_cfg.match_z_max             = getv<double>(mc, "match_z_max", m_matcher_cfg.match_z_max);
        m_matcher_cfg.trans_cov_floor_ratio   = getv<double>(mc, "trans_cov_floor_ratio", m_matcher_cfg.trans_cov_floor_ratio);
        m_matcher_cfg.min_coverage_points     = getv<int>(mc, "min_coverage_points", m_matcher_cfg.min_coverage_points);
        m_matcher_cfg.min_inliers_full_score  = getv<int>(mc, "min_inliers_full_score", m_matcher_cfg.min_inliers_full_score);
        m_matcher_cfg.ndt2d_z_min             = getv<double>(mc, "ndt2d_z_min", m_matcher_cfg.ndt2d_z_min);
        m_matcher_cfg.ndt2d_z_max             = getv<double>(mc, "ndt2d_z_max", m_matcher_cfg.ndt2d_z_max);
        m_matcher_cfg.ndt2d_cell              = getv<double>(mc, "ndt2d_cell", m_matcher_cfg.ndt2d_cell);
    }
    auto lmc = loc["local_map"];
    if (lmc) {
        m_local_map_cfg.voxel_resolution = getv<double>(lmc, "voxel_resolution", m_local_map_cfg.voxel_resolution);
        m_local_map_cfg.radius           = getv<double>(lmc, "radius", m_local_map_cfg.radius);
        m_local_map_cfg.cell_size        = getv<double>(lmc, "cell_size", m_local_map_cfg.cell_size);
        m_local_map_cfg.max_keyframes    = getv<int>(lmc, "max_keyframes", m_local_map_cfg.max_keyframes);
        m_local_map_cfg.use_map_keyframes =
            getv<bool>(lmc, "use_map_keyframes", m_local_map_cfg.use_map_keyframes);
        m_local_map_cfg.cache_move       = getv<double>(lmc, "cache_move", m_local_map_cfg.cache_move);
        m_local_map_cfg.anchor_hold        = getv<bool>(lmc, "anchor_hold", m_local_map_cfg.anchor_hold);
        m_local_map_cfg.anchor_max_lag     = getv<double>(lmc, "anchor_max_lag", m_local_map_cfg.anchor_max_lag);
        m_local_map_cfg.anchor_min_fitness = getv<double>(lmc, "anchor_min_fitness", m_local_map_cfg.anchor_min_fitness);
        m_local_map_cfg.anchor_min_eig_ratio =
            getv<double>(lmc, "anchor_min_eig_ratio", m_local_map_cfg.anchor_min_eig_ratio);
    }
    auto dkc = loc["deskew"];
    if (dkc) {
        m_deskew_enabled       = getv<bool>(dkc, "enabled", m_deskew_enabled);
        m_deskew_max_gap       = getv<double>(dkc, "max_gap", m_deskew_max_gap);
        m_deskew_min_angle_deg = getv<double>(dkc, "min_angle_deg", m_deskew_min_angle_deg);
        m_deskew_min_translation_m = getv<double>(
            dkc, "min_translation_m", m_deskew_min_translation_m);
    }
    auto mpc = loc["motion_prior"];
    if (mpc) {
        m_motion_cfg.max_dt  = getv<double>(mpc, "max_dt", m_motion_cfg.max_dt);
        m_motion_cfg.max_vel = getv<double>(mpc, "max_vel", m_motion_cfg.max_vel);
        m_motion_cfg.use_odom = getv<bool>(mpc, "use_odom", m_motion_cfg.use_odom);
        m_motion_cfg.max_odom_speed =
            getv<double>(mpc, "max_odom_speed", m_motion_cfg.max_odom_speed);
        m_motion_cfg.odom_vel_min_span =
            getv<double>(mpc, "odom_vel_min_span", m_motion_cfg.odom_vel_min_span);
        m_motion_cfg.odom_vel_max_span =
            getv<double>(mpc, "odom_vel_max_span", m_motion_cfg.odom_vel_max_span);
        m_motion_cfg.ekf_q_v     = getv<double>(mpc, "ekf_q_v", m_motion_cfg.ekf_q_v);
        m_motion_cfg.ekf_r_odom  = getv<double>(mpc, "ekf_r_odom", m_motion_cfg.ekf_r_odom);
        m_motion_cfg.ekf_r_match = getv<double>(mpc, "ekf_r_match", m_motion_cfg.ekf_r_match);
        m_motion_cfg.ekf_chi2    = getv<double>(mpc, "ekf_chi2", m_motion_cfg.ekf_chi2);
        m_motion_cfg.slip_yaw_thresh = getv<double>(mpc, "slip_yaw_thresh", m_motion_cfg.slip_yaw_thresh);
        m_motion_cfg.imu_calib_samples = getv<int>(mpc, "imu_calib_samples", m_motion_cfg.imu_calib_samples);
        m_motion_cfg.static_gyro_std = getv<double>(mpc, "static_gyro_std", m_motion_cfg.static_gyro_std);
        m_motion_cfg.static_accel_std = getv<double>(mpc, "static_accel_std", m_motion_cfg.static_accel_std);
        m_motion_cfg.gyro_bias_gain = getv<double>(mpc, "gyro_bias_gain", m_motion_cfg.gyro_bias_gain);
        m_motion_cfg.gyro_bias_max = getv<double>(mpc, "gyro_bias_max", m_motion_cfg.gyro_bias_max);
        m_motion_cfg.acc_bias_gain = getv<double>(mpc, "acc_bias_gain", m_motion_cfg.acc_bias_gain);
        m_motion_cfg.acc_bias_max = getv<double>(mpc, "acc_bias_max", m_motion_cfg.acc_bias_max);
        m_motion_cfg.use_gravity = getv<bool>(mpc, "use_gravity", m_motion_cfg.use_gravity);
        m_motion_cfg.gravity = getv<double>(mpc, "gravity", m_motion_cfg.gravity);
        m_motion_cfg.gravity_gain = getv<double>(mpc, "gravity_gain", m_motion_cfg.gravity_gain);
    }
    // ---- IMU 安装姿态 → up_body (统一入口, 见 slam_types.h: imuYawRate) ----
    // 安装外参一般从 TF 读取 (ROS1 层解析后运行时注入 setMountExtrinsic); 没有时用配置值:
    // base_link <- lidar 的安装旋转在 global.extrinsics 下, 下列任一键。
    // 都没有时 fusion/motion_prior 用加速度自动估计 up_body, 不依赖写死的安装角。
    {
        const char* mount_keys[] = {"mount_r_base_lidar", "bbs_mount_r"};
        for (const char* key : mount_keys) {
            const YAML::Node n = gext ? gext[key] : YAML::Node();
            if (n && n.IsSequence() && n.size() == 9) {
                Eigen::Matrix3d R;
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c) R(r, c) = n[r * 3 + c].as<double>();
                // 匹配和状态均在 IMU 系。配置提供的是 base <- lidar。
                if (m_lidar_to_imu_valid)
                    R = (R * m_lidar_to_imu.block<3, 3>(0, 0).cast<double>().transpose()).eval();
                const V3D up = upBodyFromMount(R);
                m_fusion_cfg.up_body = up;
                m_fusion_cfg.up_body_valid = true;
                m_motion_cfg.up_body = up;
                m_motion_cfg.up_body_valid = true;
                m_matcher_cfg.crop_r = R;
                m_matcher_cfg.crop_r_valid = true;
                m_base_r = R;
                m_base_r_valid = true;
                std::cout << "[LocPipeline] imu up_body from yaml '" << key << "' = ["
                          << up.x() << ", " << up.y() << ", " << up.z() << "]" << std::endl;
                break;
            }
        }
    }
    // ---- 地面约束开关: localization.planar.mode = none | mount_lock ----
    // mount_lock: 位姿只解 x/y/yaw, roll/pitch 保持安装外参, z 锁安装高度.
    // (scan_plane/lock_zrp 仍由 ROS1 层 PlanarConstraint 处理; 本开关只控制核心侧)
    {
        const YAML::Node pl = loc["planar"];
        if (pl && pl["mode"]) {
            const std::string pm = pl["mode"].as<std::string>("none");
            // lock_zrp: 先扣安装角 -> 锁 body 的 z/roll/pitch -> 再贴回安装角.
            // (旧实现直接令 roll=pitch=0, 等于把雷达安装角抹掉, 对俯装/侧装 IMU 是错的)
            m_fix_planar = (pm == "lock_zrp" || pm == "mount_lock");
        }
        if (pl && pl["z"]) m_planar_z = pl["z"].as<double>(0.0);
        if (pl && pl["lock_roll_pitch"]) m_lock_roll_pitch = pl["lock_roll_pitch"].as<bool>(true);
        if (pl && pl["tilt_sigma_deg"]) m_tilt_sigma_deg = pl["tilt_sigma_deg"].as<double>(0.03);
        if (pl && pl["tilt_output"]) m_tilt_output = pl["tilt_output"].as<bool>(false);
    }
    // ---- 2D 辅助定位的两条独立线 + provider (2026-12-28) ----
    // localization.amcl.enabled / localization.ndt.enabled 分别控制 AMCL 线与 NDT 线;
    // localization.elevator.provider (兼容旧 elevator.mode) = none | amcl | amcl_primary | ndt,
    // 场景内二选一. ndt 线是否可用只看 ndt.enabled, 不被 amcl.enabled=false 一并关掉.
    // amcl/amcl_primary: 2D 位姿经绝对约束喂核心 (primary 在电梯期间主输出, 3D 只跑影子).
    // ndt: 同 amcl 的角色, 2D 位姿来自 NDT (source=2d_laser 或 3d_projection).
    // 开机读一次, 整轮跑同一种方案; 改完重启 slam 生效.
    {
        const YAML::Node el = loc["elevator"];
        std::string provider_raw;
        std::string legacy_mode;
        if (el && el["provider"] && el["provider"].IsScalar()) {
            provider_raw = el["provider"].as<std::string>();
        }
        if (el && el["mode"] && el["mode"].IsScalar()) {
            legacy_mode = el["mode"].as<std::string>();
        }
        const std::string ev = resolveElevatorProviderName(provider_raw, legacy_mode);
        const YAML::Node u2 = loc["use_2d_assist"];
        const bool legacy_u2 = (u2 && u2.IsScalar()) ? u2.as<bool>(true) : true;
        bool amcl_enabled = true;
        const YAML::Node am = loc["amcl"];
        if (am && am["enabled"] && am["enabled"].IsScalar()) {
            amcl_enabled = am["enabled"].as<bool>(true);
        } else if (u2 && u2.IsScalar()) {
            amcl_enabled = legacy_u2;
        }
        bool ndt_enabled = true;
        const YAML::Node nd = loc["ndt"];
        if (nd && nd["enabled"] && nd["enabled"].IsScalar()) {
            ndt_enabled = nd["enabled"].as<bool>(true);
        } else if (u2 && u2.IsScalar()) {
            ndt_enabled = legacy_u2;
        }
        // 旧总开关 localization.use_2d_assist=false 仍作为总关闭: 两条线都不生效.
        if (u2 && u2.IsScalar() && !legacy_u2) {
            amcl_enabled = false;
            ndt_enabled = false;
        }
        bool recognized = true;
        m_elevator_mode = effectiveElevator2dMode(amcl_enabled, ndt_enabled, ev, &recognized);
        // 出梯交接最多等多久 (与 ROS1 侧同一个键, 默认 3.0s): 超时是"显式降级", 不是"接管成功".
        if (el && el["handover_timeout"]) {
            m_elevator_handover_cfg.handover_timeout =
                el["handover_timeout"].as<double>(m_elevator_handover_cfg.handover_timeout);
        }
        if (!(m_elevator_handover_cfg.handover_timeout > 0.0)) {
            m_elevator_handover_cfg.handover_timeout = 1.0;
        }
        if (!recognized) {
            std::cerr << "[LocPipeline] unknown localization.elevator.provider '" << ev
                      << "' (none|amcl|amcl_primary|ndt); using amcl (previous behavior)" << std::endl;
        }
        std::cout << "[LocPipeline] amcl.enabled=" << (amcl_enabled ? "on" : "off")
                  << " ndt.enabled=" << (ndt_enabled ? "on" : "off")
                  << " provider=" << ev
                  << " effective_mode=" << elevator2dModeName(m_elevator_mode)
                  << " (2d_primary=" << (elevator2dIsPrimary(m_elevator_mode) ? 1 : 0)
                  << " handover_timeout=" << m_elevator_handover_cfg.handover_timeout << ")"
                  << std::endl;
    }
    // ---- 定位 odom: 单一开关 localization.odom_mode (none | fuse) ----
    // fuse 同时打开两处 odom 输入, 不再需要单独配 motion_prior.use_odom:
    //   1) motion_prior: 平移/朝向预测 (imu / imu_ekf)
    //   2) pose_fusion=eskf: odom 速度观测 (打滑门控后连续降权)
    // 没有 odom_mode 的旧配置仍按 motion_prior.use_odom 兼容.
    {
        const bool legacy_use_odom = m_motion_cfg.use_odom;
        const YAML::Node om_node = loc["odom_mode"];
        if (om_node) {
            const std::string om = om_node.as<std::string>("none");
            if (om == "fuse") {
                m_odom_fuse = true;
            } else if (om == "none" || om.empty()) {
                m_odom_fuse = false;
            } else {
                std::cerr << "[LocPipeline] unknown localization.odom_mode '" << om
                          << "' (none|fuse); using none" << std::endl;
                m_odom_fuse = false;
            }
        } else {
            m_odom_fuse = legacy_use_odom;
            if (legacy_use_odom) {
                std::cout << "[LocPipeline] DEPRECATED: localization.motion_prior.use_odom=true; "
                             "use localization.odom_mode: fuse" << std::endl;
            }
        }
        // 先验内部也走同一个开关, 避免"pipeline 关了、先验还在用"的双开关状态.
        m_motion_cfg.use_odom = m_odom_fuse;
        std::cout << "[LocPipeline] odom_mode=" << (m_odom_fuse ? "fuse" : "none")
                  << " (motion_prior.use_odom=" << m_motion_cfg.use_odom
                  << ", pose_fusion=" << m_fusion_name << ")";
        if (m_odom_fuse && m_fusion_name == "direct") {
            std::cout << " -> odom feeds motion_prior only "
                         "(pose_fusion=direct ignores it)";
        }
        std::cout << std::endl;
    }
    const YAML::Node common_sc =
        (root["global"] && root["global"]["scan_context"])
            ? root["global"]["scan_context"] : root["scan_context"];
    if (common_sc) {
        m_global_cfg.sc_num_rings = getv<int>(common_sc, "num_rings", m_global_cfg.sc_num_rings);
        m_global_cfg.sc_num_sectors = getv<int>(common_sc, "num_sectors", m_global_cfg.sc_num_sectors);
        m_global_cfg.sc_max_radius = getv<double>(common_sc, "max_radius", m_global_cfg.sc_max_radius);
        m_global_cfg.sc_dist_thresh = getv<double>(common_sc, "dist_thresh", m_global_cfg.sc_dist_thresh);
        m_global_cfg.sc_candidate_ratio = getv<double>(common_sc, "candidate_ratio", m_global_cfg.sc_candidate_ratio);
    }
    auto gc = loc["global"];
    if (gc) {
        m_global_cfg.min_score          = getv<double>(gc, "min_score", m_global_cfg.min_score);
        m_global_cfg.top_k              = getv<int>(gc, "top_k", m_global_cfg.top_k);
        m_global_cfg.reloc_submap_radius =
            getv<double>(gc, "reloc_submap_radius", m_global_cfg.reloc_submap_radius);
        m_global_cfg.relocation_fitness =
            getv<double>(gc, "relocation_fitness", m_global_cfg.relocation_fitness);
        m_global_cfg.seed_max_drift =
            getv<double>(gc, "seed_max_drift", m_global_cfg.seed_max_drift);
        m_global_cfg.seed_max_yaw_deg =
            getv<double>(gc, "seed_max_yaw_deg", m_global_cfg.seed_max_yaw_deg);
        m_global_cfg.seed_neighbor_check =
            getv<bool>(gc, "seed_neighbor_check", m_global_cfg.seed_neighbor_check);
        m_global_cfg.seed_check_trans_m =
            getv<double>(gc, "seed_check_trans_m", m_global_cfg.seed_check_trans_m);
        m_global_cfg.seed_check_yaw_deg =
            getv<double>(gc, "seed_check_yaw_deg", m_global_cfg.seed_check_yaw_deg);
        m_global_cfg.seed_check_margin =
            getv<double>(gc, "seed_check_margin", m_global_cfg.seed_check_margin);
        m_ambiguity_margin = getv<double>(gc, "ambiguity_margin", m_ambiguity_margin);
        m_reseed_radius    = getv<double>(gc, "reseed_radius", m_reseed_radius);
        m_global_cfg.retry_interval     = getv<int>(gc, "retry_interval", m_global_cfg.retry_interval);
        m_global_cfg.grid_radius        = getv<double>(gc, "grid_recovery_radius", m_global_cfg.grid_radius);
        m_global_cfg.grid_cell          = getv<double>(gc, "grid_recovery_cell", m_global_cfg.grid_cell);
        m_global_cfg.grid_step_xy       = getv<double>(gc, "grid_recovery_step_xy", m_global_cfg.grid_step_xy);
        m_global_cfg.grid_yaw_step_deg  = getv<double>(gc, "grid_recovery_yaw_step_deg", m_global_cfg.grid_yaw_step_deg);
        m_global_cfg.grid_candidates    = getv<int>(gc, "grid_recovery_candidates", m_global_cfg.grid_candidates);
        m_global_cfg.grid_min_score     = getv<double>(gc, "grid_recovery_min_score", m_global_cfg.grid_min_score);
        m_global_cfg.grid_solid_cells   = getv<int>(gc, "recovery_solid_cells", m_global_cfg.grid_solid_cells);
        m_global_cfg.grid_near_weight   = getv<double>(gc, "recovery_near_weight", m_global_cfg.grid_near_weight);
    }
    // Corridor and raw motion are siblings of global, also in local-only configs.
    {
        CorridorConfig ccfg;
        if (auto mq = loc["motion_quality"]) {
            m_quality_mode = slipMode(getv<std::string>(mq,"mode","off"));
            m_ground_mode = slipMode(getv<std::string>(mq,"ground_vo","off"));
            m_body_fixed_mode = slipMode(getv<std::string>(mq,"body_fixed_guard","off"));
            m_slip_limit = std::max(.05, getv<double>(mq,"max_axis_error_m",.5));
        }
        m_fp_mode = SlipMode::Off;
        m_fp.cfg = {};
        if (auto cc = loc["corridor"]) {
            const double verify = getv<double>(cc, "exit_verify_s", 0.);
            ccfg.exit_verify_s = std::isfinite(verify) ? std::clamp(verify, 0., 10.) : 0.;
            if (auto fp = cc["fingerprint"]) {
                m_fp_mode = slipMode(getv<std::string>(fp, "mode", "off"));
                auto& c = m_fp.cfg;
                c.bin_m = getv<double>(fp, "bin_m", c.bin_m);
                c.window_m = getv<double>(fp, "window_m", c.window_m);
                c.radius_m = getv<double>(fp, "radius_m", c.radius_m);
                c.low_z = getv<double>(fp, "low_z", c.low_z);
                c.high_z = getv<double>(fp, "high_z", c.high_z);
                c.min_score = getv<double>(fp, "min_score", c.min_score);
                c.min_overlap = getv<double>(fp, "min_overlap", c.min_overlap);
                c.min_margin = getv<double>(fp, "min_margin", c.min_margin);
                c.min_baseline_m = getv<double>(fp, "min_baseline_m", c.min_baseline_m);
                c.period_s = getv<double>(fp, "period_s", c.period_s);
                c.max_step_m = getv<double>(fp, "max_step_m", c.max_step_m);
                if (!c.valid()) {
                    diag::log('W', "LocPipeline", "invalid corridor.fingerprint settings, disabling");
                    m_fp_mode = SlipMode::Off;
                }
            }
            ccfg.enabled          = getv<bool>(cc, "enabled", ccfg.enabled);
            ccfg.ratio_enter      = getv<double>(cc, "ratio_enter", ccfg.ratio_enter);
            ccfg.suspect_frames   = getv<int>(cc, "suspect_frames", ccfg.suspect_frames);
            ccfg.enter_travel_m   = getv<double>(cc, "enter_travel_m", ccfg.enter_travel_m);
            ccfg.ratio_exit       = getv<double>(cc, "ratio_exit", ccfg.ratio_exit);
            ccfg.exit_frames      = getv<int>(cc, "exit_frames", ccfg.exit_frames);
            ccfg.max_step_m       = getv<double>(cc, "max_step_m", ccfg.max_step_m);
            ccfg.sigma_axis_enter = getv<double>(cc, "sigma_axis_enter", ccfg.sigma_axis_enter);
            m_corridor_lost_patience_scale =
                getv<double>(cc, "lost_patience_scale", m_corridor_lost_patience_scale);
            m_corridor_block_write = getv<bool>(cc, "block_map_write", m_corridor_block_write);
            m_corridor_base_only = getv<bool>(cc, "base_only_target", m_corridor_base_only);
            m_corridor_2d_enabled = getv<bool>(cc, "use_2d_assist", m_corridor_2d_enabled);
            m_guard_mode = slipMode(getv<std::string>(cc,"slip_write_guard","off"));
            m_slip_belief = slipMode(getv<std::string>(cc,"slip_belief","off"));
            m_corridor_relock_cfg.stall = slipMode(getv<std::string>(cc,"relock_stall_probe","off"));
            m_corridor_relock_cfg.axis = slipMode(getv<std::string>(cc,"relock_axis_evidence","off"));
            m_corridor_relock_cfg.enabled        = getv<bool>(cc, "relock_enabled", m_corridor_relock_cfg.enabled);
            m_corridor_relock_cfg.period_s       = getv<double>(cc, "relock_period_s", m_corridor_relock_cfg.period_s);
            m_corridor_relock_cfg.min_travel_m   = getv<double>(cc, "relock_min_travel_m", m_corridor_relock_cfg.min_travel_m);
            m_corridor_relock_cfg.radius_m       = getv<double>(cc, "relock_radius_m", m_corridor_relock_cfg.radius_m);
            m_corridor_relock_cfg.step_m         = getv<double>(cc, "relock_step_m", m_corridor_relock_cfg.step_m);
            m_corridor_relock_cfg.yaw_deg        = getv<double>(cc, "relock_yaw_deg", m_corridor_relock_cfg.yaw_deg);
            m_corridor_relock_cfg.candidates     = getv<int>(cc, "relock_candidates", m_corridor_relock_cfg.candidates);
            m_corridor_relock_cfg.gain           = getv<double>(cc, "relock_gain", m_corridor_relock_cfg.gain);
            m_corridor_relock_cfg.max_age_s      = getv<double>(cc, "relock_max_age_s", m_corridor_relock_cfg.max_age_s);
            const std::string cmode = getv<std::string>(cc, "mode", std::string("legacy"));
            m_corridor_estimator_mode = parseCorridorLongitudinalMode(cmode);
            if (cmode != "legacy" && cmode != "multi_hypothesis" && cmode != "mh") {
                std::cerr << "[LocPipeline] unknown localization.corridor.mode '" << cmode
                          << "' (legacy|multi_hypothesis); using legacy" << std::endl;
            }
            m_corridor_belief_cfg.range_m = getv<double>(cc, "belief_range_m", m_corridor_belief_cfg.range_m);
            m_corridor_belief_cfg.step_m = getv<double>(cc, "belief_step_m", m_corridor_belief_cfg.step_m);
            m_corridor_belief_cfg.init_sigma_m =
                getv<double>(cc, "belief_init_sigma_m", m_corridor_belief_cfg.init_sigma_m);
            m_corridor_belief_cfg.motion_sigma_m =
                getv<double>(cc, "belief_process_sigma_m", m_corridor_belief_cfg.motion_sigma_m);
            m_corridor_belief_cfg.motion_sigma_ratio =
                getv<double>(cc, "belief_process_ratio", m_corridor_belief_cfg.motion_sigma_ratio);
            m_corridor_belief_cfg.min_meas_sigma_m =
                getv<double>(cc, "belief_min_sigma_m", m_corridor_belief_cfg.min_meas_sigma_m);
            m_corridor_belief_cfg.student_nu =
                getv<double>(cc, "belief_student_nu", m_corridor_belief_cfg.student_nu);
            m_corridor_belief_cfg.outlier_prob =
                getv<double>(cc, "belief_outlier_prob", m_corridor_belief_cfg.outlier_prob);
            m_corridor_belief_cfg.birth_prob =
                getv<double>(cc, "belief_birth_prob", m_corridor_belief_cfg.birth_prob);
            m_corridor_belief_cfg.mode_radius_m =
                getv<double>(cc, "belief_mode_radius_m", m_corridor_belief_cfg.mode_radius_m);
            m_corridor_belief_cfg.min_mode_mass =
                getv<double>(cc, "belief_min_mode_mass", m_corridor_belief_cfg.min_mode_mass);
            m_corridor_belief_cfg.max_step_m =
                getv<double>(cc, "belief_max_step_m", m_corridor_belief_cfg.max_step_m);
            m_corridor_belief_cfg.max_predict_step_m =
                getv<double>(cc, "belief_max_predict_step_m", m_corridor_belief_cfg.max_predict_step_m);
            m_corridor_belief_cfg.consistency_m =
                getv<double>(cc, "belief_consistency_m", m_corridor_belief_cfg.consistency_m);
            m_corridor_belief_cfg.release_frames =
                getv<int>(cc, "belief_release_frames", m_corridor_belief_cfg.release_frames);
        }
        m_structure_ratio = ccfg.ratio_exit;
        m_quality_enabled = m_quality_mode != SlipMode::Off || m_ground_mode != SlipMode::Off ||
                            m_guard_mode != SlipMode::Off || m_slip_belief != SlipMode::Off;
        m_corridor.configure(ccfg);
        m_corridor_belief.configure(m_corridor_belief_cfg);
    }
    if (gc) {
        m_global_cfg.voxel_resolution   = getv<double>(gc, "voxel_resolution", m_global_cfg.voxel_resolution);
        m_global_cfg.icp_max_corr_dist  = getv<double>(gc, "icp_max_corr_dist", m_global_cfg.icp_max_corr_dist);
        m_global_cfg.icp_fitness_thresh = getv<double>(gc, "icp_fitness_thresh", m_global_cfg.icp_fitness_thresh);
        m_global_cfg.icp_max_iter       = getv<int>(gc, "icp_max_iter", m_global_cfg.icp_max_iter);
        m_global_cfg.sc_num_rings       = getv<int>(gc, "sc_num_rings", m_global_cfg.sc_num_rings);
        m_global_cfg.sc_num_sectors     = getv<int>(gc, "sc_num_sectors", m_global_cfg.sc_num_sectors);
        m_global_cfg.sc_max_radius      = getv<double>(gc, "sc_max_radius", m_global_cfg.sc_max_radius);
        m_global_cfg.sc_min_radius      = gc["min_radius"]
                                              ? getv<double>(gc, "min_radius", m_global_cfg.sc_min_radius)
                                              : getv<double>(gc, "sc_min_radius", m_global_cfg.sc_min_radius);
        m_global_cfg.sc_dist_thresh     = getv<double>(gc, "sc_dist_thresh", m_global_cfg.sc_dist_thresh);
        m_global_cfg.sc_candidate_ratio = getv<double>(gc, "sc_candidate_ratio", m_global_cfg.sc_candidate_ratio);
        m_global_cfg.sc_z_cap           = getv<double>(gc, "sc_z_cap", m_global_cfg.sc_z_cap);
        m_global_cfg.sc_min_overlap_cells = getv<int>(gc, "sc_min_overlap_cells", m_global_cfg.sc_min_overlap_cells);
        m_global_cfg.sc_use_coverage_score = getv<bool>(gc, "sc_use_coverage_score", m_global_cfg.sc_use_coverage_score);
        m_global_cfg.sc_db_radius       = getv<double>(gc, "sc_db_radius", m_global_cfg.sc_db_radius);
        m_global_cfg.sc_db_spacing      = getv<double>(gc, "sc_db_spacing", m_global_cfg.sc_db_spacing);
        m_global_cfg.sc_db_max_places   = getv<int>(gc, "sc_db_max_places", m_global_cfg.sc_db_max_places);
        m_global_cfg.sc_db_from_map     = getv<bool>(gc, "sc_db_from_map", m_global_cfg.sc_db_from_map);
        m_global_cfg.bbs_z_min          = getv<double>(gc, "bbs_z_min", m_global_cfg.bbs_z_min);
        // 安装矩阵 (base_link <- lidar 旋转) 只从 global.extrinsics.bbs_mount_r 读 (2026-12-09);
        // 旧位置 (localization.global.bbs_mount_r、根节点 bbs_mount_r) 不再读。
        YAML::Node mr_node = gext ? gext["bbs_mount_r"] : YAML::Node();
    if (mr_node && mr_node.size() == 9) {
            for (size_t bi = 0; bi < 9; ++bi)
                m_global_cfg.bbs_mount_r[bi] = mr_node[bi].as<double>();
        } else {
            m_global_cfg.bbs_mount_r = {{1,0,0,0,1,0,0,0,1}};
        }
m_global_cfg.bbs_mount_roll_deg = getv<double>(gc, "bbs_mount_roll_deg", m_global_cfg.bbs_mount_roll_deg);
        m_global_cfg.bbs_mount_pitch_deg = getv<double>(gc, "bbs_mount_pitch_deg", m_global_cfg.bbs_mount_pitch_deg);
        m_global_cfg.bbs_mount_yaw_deg = getv<double>(gc, "bbs_mount_yaw_deg", m_global_cfg.bbs_mount_yaw_deg);
        m_global_cfg.bbs_z_max          = getv<double>(gc, "bbs_z_max", m_global_cfg.bbs_z_max);
        m_global_cfg.bbs_theta_bins     = getv<int>(gc, "bbs_theta_bins", m_global_cfg.bbs_theta_bins);
        m_global_cfg.bbs_max_levels     = getv<int>(gc, "bbs_max_levels", m_global_cfg.bbs_max_levels);
        m_global_cfg.bbs_min_points_per_cell = getv<double>(gc, "bbs_min_points_per_cell", m_global_cfg.bbs_min_points_per_cell);
        m_global_cfg.fpfh_normal_radius  = getv<double>(gc, "fpfh_normal_radius", m_global_cfg.fpfh_normal_radius);
        m_global_cfg.fpfh_feature_radius = getv<double>(gc, "fpfh_feature_radius", m_global_cfg.fpfh_feature_radius);
        m_global_cfg.fpfh_voxel_resolution =
            getv<double>(gc, "fpfh_voxel_resolution", m_global_cfg.fpfh_voxel_resolution);
        m_global_cfg.fpfh_threads        = getv<int>(gc, "fpfh_threads", m_global_cfg.fpfh_threads);
        m_global_cfg.fpfh_max_iter       = getv<int>(gc, "fpfh_max_iter", m_global_cfg.fpfh_max_iter);
        m_global_cfg.fpfh_inlier_fraction = getv<double>(gc, "fpfh_inlier_fraction", m_global_cfg.fpfh_inlier_fraction);
        m_global_cfg.fpfh_similarity     = getv<double>(gc, "fpfh_similarity", m_global_cfg.fpfh_similarity);
        // ---- 三角形描述子地点识别 (triangle_desc, 纯内存) ----
        if (auto tc = gc["triangle"]) {
            auto& t = m_global_cfg.triangle;
            t.enabled          = getv<bool>(tc, "enabled", t.enabled);
            t.max_keypoints    = getv<int>(tc, "max_keypoints", t.max_keypoints);
            t.neighbors        = getv<int>(tc, "neighbors", t.neighbors);
            t.keypoint_voxel   = getv<double>(tc, "keypoint_voxel", t.keypoint_voxel);
            t.min_side         = getv<double>(tc, "min_side", t.min_side);
            t.max_side         = getv<double>(tc, "max_side", t.max_side);
            t.min_angle_deg    = getv<double>(tc, "min_angle_deg", t.min_angle_deg);
            t.min_side_diff    = getv<double>(tc, "min_side_diff", t.min_side_diff);
            t.max_triangles    = getv<int>(tc, "max_triangles", t.max_triangles);
            t.shape_bin        = getv<double>(tc, "shape_bin", t.shape_bin);
            t.vote_xy          = getv<double>(tc, "vote_xy", t.vote_xy);
            t.vote_yaw_deg     = getv<double>(tc, "vote_yaw_deg", t.vote_yaw_deg);
            t.min_votes        = getv<int>(tc, "min_votes", t.min_votes);
            t.max_matches      = getv<int>(tc, "max_matches", t.max_matches);
            t.db_radius        = getv<double>(tc, "db_radius", t.db_radius);
            t.db_spacing       = getv<double>(tc, "db_spacing", t.db_spacing);
            t.db_max_places    = getv<int>(tc, "db_max_places", t.db_max_places);
            t.temporal_enabled = getv<bool>(tc, "temporal_enabled", t.temporal_enabled);
            t.temporal_frames  = getv<int>(tc, "temporal_frames", t.temporal_frames);
            t.temporal_place_tol = getv<double>(tc, "temporal_place_tol", t.temporal_place_tol);
        }
    }
    auto moc = loc["monitor"];
    if (moc) {
        m_monitor_cfg.enabled            = getv<bool>(moc, "enabled", m_monitor_cfg.enabled);
        m_monitor_cfg.credible_fitness   = getv<double>(moc, "credible_fitness", m_monitor_cfg.credible_fitness);
        m_monitor_cfg.lost_fitness       = getv<double>(moc, "lost_fitness", m_monitor_cfg.lost_fitness);
        m_monitor_cfg.degraded_fitness   = getv<double>(moc, "degraded_fitness", m_monitor_cfg.degraded_fitness);
        m_monitor_cfg.localized_patience = getv<int>(moc, "localized_patience", m_monitor_cfg.localized_patience);
        m_monitor_cfg.scrutiny_frames    = getv<int>(moc, "scrutiny_frames", m_monitor_cfg.scrutiny_frames);
        m_monitor_cfg.weak_lock_frames    = getv<int>(moc, "weak_lock_frames", m_monitor_cfg.weak_lock_frames);
        m_monitor_cfg.lost_patience      = getv<int>(moc, "lost_patience", m_monitor_cfg.lost_patience);
        m_consensus_trans_m   = getv<double>(moc, "consensus_trans_m", m_consensus_trans_m);
        m_consensus_yaw_deg   = getv<double>(moc, "consensus_yaw_deg", m_consensus_yaw_deg);
        m_monitor_cfg.nees_threshold     = getv<double>(moc, "nees_threshold", m_monitor_cfg.nees_threshold);
        m_monitor_cfg.window_length      = getv<int>(moc, "window_length", m_monitor_cfg.window_length);
        m_monitor_cfg.window_std_k       = getv<double>(moc, "window_std_k", m_monitor_cfg.window_std_k);
        m_monitor_cfg.max_trans_step     = getv<double>(moc, "max_trans_step", m_monitor_cfg.max_trans_step);
        m_monitor_cfg.max_yaw_step_deg   = getv<double>(moc, "max_yaw_step_deg", m_monitor_cfg.max_yaw_step_deg);
    }
    auto ac = loc["accept"];
    if (ac) {
        m_accept_cfg.mode              = getv<int>(ac, "mode", m_accept_cfg.mode);
        m_accept_cfg.min_coverage      = getv<double>(ac, "min_coverage", m_accept_cfg.min_coverage);
        m_accept_cfg.residual_margin   = getv<double>(ac, "residual_margin", m_accept_cfg.residual_margin);
        m_accept_cfg.consistent_frames = getv<int>(ac, "consistent_frames", m_accept_cfg.consistent_frames);
        m_accept_cfg.mahalanobis_gate = getv<bool>(ac, "mahalanobis_gate", m_accept_cfg.mahalanobis_gate);
        m_accept_cfg.mahalanobis_chi2 = getv<double>(ac, "mahalanobis_chi2", m_accept_cfg.mahalanobis_chi2);
        m_accept_cfg.mahalanobis_trans_floor = getv<double>(ac, "mahalanobis_trans_floor", m_accept_cfg.mahalanobis_trans_floor);
        m_accept_cfg.mahalanobis_rot_floor = getv<double>(ac, "mahalanobis_rot_floor", m_accept_cfg.mahalanobis_rot_floor);
        m_accept_cfg.mahalanobis_ref_points = getv<int>(ac, "mahalanobis_ref_points", m_accept_cfg.mahalanobis_ref_points);
        m_accept_cfg.mahalanobis_coast_widen = getv<double>(ac, "mahalanobis_coast_widen", m_accept_cfg.mahalanobis_coast_widen);
        m_accept_cfg.max_trans_innov         = getv<double>(ac, "max_trans_innov", m_accept_cfg.max_trans_innov);
        m_accept_cfg.degenerate_trans_ratio  =
            getv<double>(ac, "degenerate_trans_ratio", m_accept_cfg.degenerate_trans_ratio);
        m_accept_cfg.anchor_innov_sigma      = getv<double>(ac, "anchor_innov_sigma", m_accept_cfg.anchor_innov_sigma);
        m_accept_cfg.max_rot_innov_deg       = getv<double>(ac, "max_rot_innov_deg", m_accept_cfg.max_rot_innov_deg);
        m_accept_cfg.degeneracy_partial_update = getv<bool>(ac, "degeneracy_partial_update", m_accept_cfg.degeneracy_partial_update);
        m_accept_cfg.degeneracy_ratio_soft = getv<double>(ac, "degeneracy_ratio_soft", m_accept_cfg.degeneracy_ratio_soft);
        m_accept_cfg.escape_enabled        = getv<bool>(ac, "escape_enabled", m_accept_cfg.escape_enabled);
        m_accept_cfg.escape_frames         = getv<int>(ac, "escape_frames", m_accept_cfg.escape_frames);
        m_accept_cfg.escape_min_coast      = getv<int>(ac, "escape_min_coast", m_accept_cfg.escape_min_coast);
        m_accept_cfg.escape_consist_trans  = getv<double>(ac, "escape_consist_trans", m_accept_cfg.escape_consist_trans);
        m_accept_cfg.escape_consist_rot_deg = getv<double>(ac, "escape_consist_rot_deg", m_accept_cfg.escape_consist_rot_deg);
        m_accept_cfg.escape_max_spread     = getv<double>(ac, "escape_max_spread", m_accept_cfg.escape_max_spread);
        m_accept_cfg.escape_max_jump       = getv<double>(ac, "escape_max_jump", m_accept_cfg.escape_max_jump);
        m_accept_cfg.escape_cooldown_s     = getv<double>(ac, "escape_cooldown_s", m_accept_cfg.escape_cooldown_s);
    }
    auto mtc_raw = loc["maintainer"];
    if (mtc_raw) {
        // W 的单位换算只在这里做一次 (任务书 2.3, map_weight_config): 这一层 YAML 按它自己的
        // weight_scale 换算成 0~1; 校验不过的键被移除, 下面读不到就落到代码默认值。
        // ROS1 把现场覆盖文件叠到出厂默认上之前, 对每一层调的是同一个函数。
        YAML::Node mtc = YAML::Clone(mtc_raw);
        const auto wres = map_weight_config::normalizeLayer(mtc);
        for (const auto& rej : wres.rejected)
            std::cerr << "[maintainer] 配置被拒绝, 使用默认值: " << rej << std::endl;
        for (const auto& note : wres.notices)
            std::cout << "[maintainer] 配置: " << note << std::endl;
        m_maintainer_cfg.fitness_trigger  = getv<double>(mtc, "fitness_trigger", m_maintainer_cfg.fitness_trigger);
        m_maintainer_cfg.min_keyframe_dist = getv<double>(mtc, "min_keyframe_dist", m_maintainer_cfg.min_keyframe_dist);
        m_maintainer_cfg.min_confirm      = getv<int>(mtc, "min_confirm", m_maintainer_cfg.min_confirm);
        m_maintainer_cfg.radius           = getv<double>(mtc, "radius", m_maintainer_cfg.radius);
        m_maintainer_cfg.voxel            = getv<double>(mtc, "voxel", m_maintainer_cfg.voxel);
        m_maintainer_cfg.cell             = getv<double>(mtc, "cell", m_maintainer_cfg.cell);
        m_maintainer_cfg.persist_hits     = getv<int>(mtc, "persist_hits", m_maintainer_cfg.persist_hits);
        m_maintainer_cfg.refresh_frames   = getv<int>(mtc, "refresh_frames", m_maintainer_cfg.refresh_frames);
        m_maintainer_cfg.decay_frames     = getv<int>(mtc, "decay_frames", m_maintainer_cfg.decay_frames);
        m_maintainer_cfg.delta_min        = getv<double>(mtc, "delta_min", m_maintainer_cfg.delta_min);
        m_maintainer_cfg.novel_min_cluster = getv<int>(mtc, "novel_min_cluster", m_maintainer_cfg.novel_min_cluster);
        m_maintainer_cfg.carve_stride     = getv<int>(mtc, "carve_stride", m_maintainer_cfg.carve_stride);
        m_maintainer_cfg.base_voxel_w     = getv<double>(mtc, "base_voxel_w", m_maintainer_cfg.base_voxel_w);
        m_maintainer_cfg.pose_graph       = getv<bool>(mtc, "pose_graph", m_maintainer_cfg.pose_graph);
        m_maintainer_cfg.pg_min_keyframes = getv<int>(mtc, "pg_min_keyframes", m_maintainer_cfg.pg_min_keyframes);
        m_maintainer_cfg.max_voxels       = getv<int>(mtc, "max_voxels", m_maintainer_cfg.max_voxels);
        m_maintainer_cfg.max_insert_divergence =
            getv<double>(mtc, "max_insert_divergence", m_maintainer_cfg.max_insert_divergence);
        // A 阶段: 体素可信度 w (影子: 只统计, 不参与决策)
        m_maintainer_cfg.persistency_anchor = getv<double>(mtc, "persistency_anchor", m_maintainer_cfg.persistency_anchor);
        m_maintainer_cfg.shadow   = getv<bool>(mtc, "shadow", m_maintainer_cfg.shadow);
        m_maintainer_cfg.match_w_min = getv<double>(mtc, "match_w_min", m_maintainer_cfg.match_w_min);
        // 旧即时升格的兼容开关 (2026-12-27): 默认关, 见 MaintainerConfig 的说明。
        m_maintainer_cfg.legacy_match_w_min_zero_immediate = getv<bool>(
            mtc, "legacy_match_w_min_zero_immediate", m_maintainer_cfg.legacy_match_w_min_zero_immediate);
        // view 计票单位 = 位姿位移/旋转超过这两个阈值才算新视角 (2026-12-02, 原硬编码 0.2m/2°)
        m_maintainer_cfg.view_min_trans =
            getv<double>(mtc, "view_min_trans", m_maintainer_cfg.view_min_trans);
        m_maintainer_cfg.view_min_rot_deg =
            getv<double>(mtc, "view_min_rot_deg", m_maintainer_cfg.view_min_rot_deg);
        m_maintainer_cfg.max_rmse = getv<double>(mtc, "max_rmse", m_maintainer_cfg.max_rmse);
        m_maintainer_cfg.write_min_fitness =
            getv<double>(mtc, "write_min_fitness", m_maintainer_cfg.write_min_fitness);
        // 计票单位的取值: frame / view / session / day (MaintainerConfig 里是 0..3)。数字写法也认 ——
        // 嵌入 YAML 的测试和旧配置里有写 0 的, 以前被静默忽略、落到类默认的 view (2026-12-27)。
        const std::string wu = getv<std::string>(mtc, "persistency_unit", "session");
        int unit = -1;
        if (wu == "frame") unit = 0;
        else if (wu == "view") unit = 1;
        else if (wu == "session") unit = 2;
        else if (wu == "day") unit = 3;
        else if (wu.size() == 1 && wu[0] >= '0' && wu[0] <= '3') unit = wu[0] - '0';
        if (unit >= 0) {
            m_maintainer_cfg.persistency_unit = unit;
        } else {
            static const char* kUnitNames[] = {"frame", "view", "session", "day"};
            const int d = m_maintainer_cfg.persistency_unit;
            std::cerr << "[maintainer] persistency_unit 未识别: " << wu << " (应是 frame / view / session / day), 回落到 "
                      << kUnitNames[(d >= 0 && d <= 3) ? d : 1] << std::endl;
        }
        m_maintainer_cfg.persistency_hit_gain      = getv<double>(mtc, "persistency_hit_gain", m_maintainer_cfg.persistency_hit_gain);
        m_maintainer_cfg.persistency_sigma_hit  = getv<double>(mtc, "persistency_sigma_hit", m_maintainer_cfg.persistency_sigma_hit);
        m_maintainer_cfg.persistency_sigma_free = getv<double>(mtc, "persistency_sigma_free", m_maintainer_cfg.persistency_sigma_free);
        m_maintainer_cfg.persistency_session_hours = getv<int>(mtc, "persistency_session_hours", m_maintainer_cfg.persistency_session_hours);
        m_maintainer_cfg.dynamic_ttl_frames = getv<int>(mtc, "dynamic_ttl_frames", m_maintainer_cfg.dynamic_ttl_frames);
        m_maintainer_cfg.dynamic_max_keys   = getv<int>(mtc, "dynamic_max_keys", m_maintainer_cfg.dynamic_max_keys);
        // 计票单位 (2026-12-27): 视角号在采集线程上按连续局部运动生成 (view_voting::ViewTracker);
        // session / day 两种兼容单位由 UnitClock 给出。阈值与维护器的载图/在线判据同源。
        {
            int k = m_maintainer_cfg.persistency_unit;
            if (k < 0) k = 0;
            if (k > 3) k = 3;
            m_vote_unit = static_cast<view_voting::VoteUnit>(k);
            m_view_tracker.configure(m_maintainer_cfg.view_min_trans, m_maintainer_cfg.view_min_rot_deg);
            m_unit_clock.configure(m_maintainer_cfg.persistency_session_hours);
        }
        // 变化学习 (2026-12-27, 任务书 5.1、5.2; P3): 每个键单独校验 —— 不合法的回落到代码默认并报错指出
        // 键名与取值, 其余键照常 (设计决议 5.3)。取值不是标量 (列表 / 映射) 也按不合法处理, 不让 yaml-cpp 的
        // 异常冒出 init。
        {
            const auto yamlText = [](const YAML::Node& n) {
                try {
                    return n.as<std::string>();
                } catch (...) {
                    return std::string("<非标量>");
                }
            };
            const auto reject = [&](const char* key, const std::string& val, const char* why) {
                std::cerr << "[maintainer] 配置被拒绝, 使用默认值: localization.maintainer." << key << "=" << val
                          << " (" << why << ")" << std::endl;
            };
            change_learning::Mode mode = static_cast<change_learning::Mode>(m_maintainer_cfg.volatility_mode);
            if (mtc["volatility_mode"]) {
                const std::string vm = yamlText(mtc["volatility_mode"]);
                if (change_learning::parseMode(vm, mode)) {
                    m_maintainer_cfg.volatility_mode = static_cast<int>(mode);
                } else {
                    reject("volatility_mode", vm, "应是 off / observe / apply");
                }
            }
            if (mtc["volatility_half_life"]) {
                double v = -1.0;
                try {
                    v = mtc["volatility_half_life"].as<double>();
                } catch (...) {
                }
                if (std::isfinite(v) && v > 0.0) m_maintainer_cfg.volatility_half_life = v;
                else reject("volatility_half_life", yamlText(mtc["volatility_half_life"]), "必须是大于 0 的数");
            }
            bool exit_given = false, enter_given = false;
            if (mtc["volatility_exit"]) {
                double v = -1.0;
                try {
                    v = mtc["volatility_exit"].as<double>();
                } catch (...) {
                }
                if (std::isfinite(v) && v >= 0.0 && v < 1.0) {
                    m_maintainer_cfg.volatility_exit = static_cast<float>(v);
                    exit_given = true;
                } else {
                    reject("volatility_exit", yamlText(mtc["volatility_exit"]), "必须在 [0, 1) 内, 且小于 volatility_enter");
                }
            }
            if (mtc["volatility_enter"]) {
                double v = -1.0;
                try {
                    v = mtc["volatility_enter"].as<double>();
                } catch (...) {
                }
                if (std::isfinite(v) && v > 0.0 && v <= 1.0) {
                    m_maintainer_cfg.volatility_enter = static_cast<float>(v);
                    enter_given = true;
                } else {
                    reject("volatility_enter", yamlText(mtc["volatility_enter"]), "必须在 (0, 1] 内, 且大于 volatility_exit");
                }
            }
            // 两键都读完再核对一次 exit < enter: 只写大 exit (enter 用默认) 也要报出来, 不让学习器静默整组回落。
            if (!(m_maintainer_cfg.volatility_exit < m_maintainer_cfg.volatility_enter)) {
                if (enter_given) {
                    m_maintainer_cfg.volatility_enter = map_evidence::kVolatilityEnter;
                    reject("volatility_enter", yamlText(mtc["volatility_enter"]), "必须大于 volatility_exit");
                } else {
                    m_maintainer_cfg.volatility_exit = map_evidence::kVolatilityExit;
                    reject("volatility_exit", yamlText(mtc["volatility_exit"]), "必须小于 volatility_enter");
                }
            }
            if (mtc["volatility_range"]) {
                double v = -1.0;
                try {
                    v = mtc["volatility_range"].as<double>();
                } catch (...) {
                }
                if (std::isfinite(v) && v > 0.0) m_maintainer_cfg.volatility_range = v;
                else reject("volatility_range", yamlText(mtc["volatility_range"]), "必须是大于 0 的数 (米)");
            }
            m_isolate_volatile = (static_cast<change_learning::Mode>(m_maintainer_cfg.volatility_mode) ==
                                  change_learning::Mode::Apply);
        }
    }
    // ---- 大变化区 (2026-12-27, P4; 任务书 5.2; 设计决议 5.2 / 5.3): 两个开关默认关 ----
    // enabled: 桥接决策流程 (逐帧准备联合目标、局部健康与全局不确定度分开计数、独立检查通过且误差在预算内时
    //          继续局部跟踪并报降级、矛盾或超预算时隔离)。关着时行为与以前完全相同, 只逐帧旁算候选决策并节流记录。
    // new_write_gate: 大变化分支的写图授权, 独立开关; 参数未标定时保持关闭。逐键校验, 不合法的回落到默认并报错。
    {
        YAML::Node br;     // localization.bridge 必须是映射: 写成标量 / 序列时整段忽略并报错 (不让异常冒出启动)
        const YAML::Node bnode = loc["bridge"];
        if (bnode) {
            if (bnode.IsMap()) {
                br = bnode;
            } else {
                std::cerr << "[bridge] 配置被拒绝: localization.bridge 必须是键值对 (映射), 现在不是, 整段按默认值"
                          << std::endl;
            }
        }
        m_bridge_cfg = bridge::Params{};
        m_bridge_cfg.weak_fitness = m_monitor_cfg.degraded_fitness;
        m_bridge_cfg.sharp_drop_fitness = m_accept_cfg.min_coverage;
        m_bridge_cfg.local_min_fitness = m_accept_cfg.min_coverage;
        m_bridge_cfg.lost_fitness = m_monitor_cfg.lost_fitness;
        const auto reject = [](const char* key, const std::string& val, const char* why) {
            std::cerr << "[bridge] 配置被拒绝, 使用默认值: localization.bridge." << key << "=" << val
                      << " (" << why << ")" << std::endl;
        };
        const auto yamlText = [](const YAML::Node& n) {
            try {
                return n.as<std::string>();
            } catch (...) {
                return std::string("<非标量>");
            }
        };
        const auto readBool = [&](const char* key, bool& into) {
            if (!br || !br[key]) return;
            bool v = false;
            bool ok = true;
            try {
                v = br[key].as<bool>();
            } catch (...) {
                ok = false;
            }
            if (ok) into = v;
            else reject(key, yamlText(br[key]), "必须是布尔值 (true / false); 回落到 false");
        };
        readBool("enabled", m_bridge_enabled);
        readBool("new_write_gate", m_new_write_gate_enabled);
        readBool("beam_visibility", m_beam_visibility);
        readBool("independent_motion", m_independent_motion);
        bool budget_rejected = false;
        const auto readPositive = [&](const char* key, double& into) {
            if (!br || !br[key]) return;
            double v = -1.0;
            try {
                v = br[key].as<double>();
            } catch (...) {
            }
            if (std::isfinite(v) && v > 0.0) into = v;
            else {
                budget_rejected = true;
                reject(key, yamlText(br[key]), "必须是大于 0 的数");
            }
        };
        readPositive("budget_tolerance_m", m_bridge_cfg.budget_tolerance_m);
        readPositive("max_unverified_m", m_bridge_cfg.max_unverified_m);
        readPositive("max_unverified_s", m_bridge_cfg.max_unverified_s);
        // 新写门开着、但现场给的预算参数里有被拒绝的键: 参数未标定, 门保持关闭 (设计决议 5.2)。
        // 桥接开关本身不受影响 (它只用默认值或合法值的预算做隔离判定)。
        if (m_new_write_gate_enabled && (budget_rejected || !m_bridge_cfg.valid())) {
            std::cerr << "[bridge] 配置被拒绝: localization.bridge.new_write_gate=true 但误差预算的参数"
                         "有被拒绝或不合法的键, 新写门保持关闭 (参数未标定时保持关闭)" << std::endl;
            m_new_write_gate_enabled = false;
        }
        if (!m_bridge_cfg.valid()) {
            // 从 monitor / accept 装配的门限不在 [0, 1] 等情况: 状态机整组回落到默认参数, 要说出来
            std::cerr << "[bridge] 配置被拒绝: 桥接状态机的参数不合法 (检查 monitor.degraded_fitness / lost_fitness、"
                         "accept.min_coverage 是否在 0~1), 状态机用默认参数" << std::endl;
        }
        m_bridge.configure(m_bridge_cfg);
    }
    // ---- 动态点剔除 (experimental.dynamic_removal, 默认关) ----
    if (auto exp = loc["experimental"]) {
        if (auto dr = exp["dynamic_removal"]) {
            m_dynamic_removal_cfg.enabled          = getv<bool>(dr, "enabled", m_dynamic_removal_cfg.enabled);
            m_dynamic_removal_cfg.shadow           = getv<bool>(dr, "shadow", m_dynamic_removal_cfg.shadow);
            m_dynamic_removal_cfg.apply_to_scan    = getv<bool>(dr, "apply_to_scan", m_dynamic_removal_cfg.apply_to_scan);
            m_dynamic_removal_cfg.voxel            = getv<double>(dr, "voxel", m_dynamic_removal_cfg.voxel);
            m_dynamic_removal_cfg.max_removed_ratio = getv<double>(dr, "max_removed_ratio", m_dynamic_removal_cfg.max_removed_ratio);
            m_dynamic_removal_cfg.log_interval_s   = getv<double>(dr, "log_interval_s", m_dynamic_removal_cfg.log_interval_s);
        }
    }
    // ---- 走廊反光贴地标 (缺省关闭，默认 YAML 开启观察) ----
    m_landmark_cfg = {};
    if (const auto cc = loc["corridor"]) {
        if (const auto lm = cc["reflector_landmark"]) {
            auto& l = m_landmark_cfg;
            l.relative_enabled = getv<bool>(lm,"relative_enabled",l.relative_enabled);
            l.slip_guard = getv<bool>(lm,"slip_guard",l.slip_guard);
            l.joint_geometry = getv<bool>(lm,"joint_geometry",l.joint_geometry);
            l.height_tol_m = getv<double>(lm,"height_tol_m",l.height_tol_m);
            l.view_baseline_m = getv<double>(lm,"view_baseline_m",l.view_baseline_m);
            l.relative_window_s = getv<double>(lm,"relative_window_s",l.relative_window_s);
            l.slip_threshold_m = getv<double>(lm,"slip_threshold_m",l.slip_threshold_m);
            l.multiscale_slip = getv<bool>(lm,"multiscale_slip",l.multiscale_slip);
            l.min_wall_span_m = getv<double>(lm,"min_wall_span_m",l.min_wall_span_m);
            l.evidence_memory_s = getv<double>(lm,"evidence_memory_s",l.evidence_memory_s);
            m_landmark_cfg.enabled        = getv<bool>(lm, "enabled", m_landmark_cfg.enabled);
            m_landmark_cfg.shadow         = getv<bool>(lm, "shadow", m_landmark_cfg.shadow);
            m_landmark_cfg.gain           = getv<double>(lm, "gain", m_landmark_cfg.gain);
            m_landmark_cfg.max_step_m     = getv<double>(lm, "max_step_m", m_landmark_cfg.max_step_m);
            m_landmark_cfg.max_offset_m   = getv<double>(lm, "max_offset_m", m_landmark_cfg.max_offset_m);
            m_landmark_cfg.sigma_scale    = getv<double>(lm, "sigma_scale", m_landmark_cfg.sigma_scale);
            auto& sc = m_landmark_cfg.signature;
            sc.bin_m             = getv<double>(lm, "bin_m", sc.bin_m);
            sc.window_m          = getv<double>(lm, "window_m", sc.window_m);
            sc.use_intensity     = getv<bool>(lm, "use_intensity", sc.use_intensity);
            sc.intensity_weight  = getv<double>(lm, "intensity_weight", sc.intensity_weight);
            sc.search_radius_m   = getv<double>(lm, "search_radius_m", sc.search_radius_m);
            sc.min_score         = getv<double>(lm, "min_score", sc.min_score);
            sc.min_margin        = getv<double>(lm, "min_margin", sc.min_margin);
            sc.min_overlap       = getv<double>(lm, "min_overlap", sc.min_overlap);
            m_landmark_cfg.min_input_points =
                getv<int>(lm, "min_input_points", m_landmark_cfg.min_input_points);
            m_landmark_cfg.min_sig_points =
                getv<int>(lm, "min_sig_points", m_landmark_cfg.min_sig_points);
            m_landmark_cfg.use_intensity_landmarks =
                getv<bool>(lm, "use_intensity_landmarks", m_landmark_cfg.use_intensity_landmarks);
            m_landmark_cfg.use_scan2d =
                getv<bool>(lm, "use_scan2d", m_landmark_cfg.use_scan2d);
            m_landmark_cfg.scan2d_intensity_min =
                getv<double>(lm, "scan2d_intensity_min", m_landmark_cfg.scan2d_intensity_min);
            m_landmark_cfg.use_scan3d =
                getv<bool>(lm, "use_scan3d", m_landmark_cfg.use_scan3d);
            m_landmark_cfg.scan3d_intensity_min =
                getv<double>(lm, "scan3d_intensity_min", m_landmark_cfg.scan3d_intensity_min);
            m_landmark_cfg.learn_min_fitness =
                getv<double>(lm, "learn_min_fitness", m_landmark_cfg.learn_min_fitness);
            m_landmark_cfg.learn_voxel_m =
                getv<double>(lm, "learn_voxel_m", m_landmark_cfg.learn_voxel_m);
            m_landmark_cfg.learn_min_hits =
                getv<int>(lm, "learn_min_hits", m_landmark_cfg.learn_min_hits);
            m_landmark_cfg.learn_conflict_m =
                getv<double>(lm, "learn_conflict_m", m_landmark_cfg.learn_conflict_m);
            m_landmark_cfg.learn_max_axis_sigma_m =
                getv<double>(lm, "learn_max_axis_sigma_m", m_landmark_cfg.learn_max_axis_sigma_m);
            m_landmark_cfg.max_landmark_points =
                getv<int>(lm, "max_landmark_points", m_landmark_cfg.max_landmark_points);
            m_landmark_cfg.min_landmark_points =
                getv<int>(lm, "min_landmark_points", m_landmark_cfg.min_landmark_points);
            m_landmark_cfg.confirm_frames =
                getv<int>(lm, "confirm_frames", m_landmark_cfg.confirm_frames);
            m_landmark_cfg.confirm_timeout_s =
                getv<double>(lm, "confirm_timeout_s", m_landmark_cfg.confirm_timeout_s);
            m_landmark_cfg.confirm_consistency_m =
                getv<double>(lm, "confirm_consistency_m", m_landmark_cfg.confirm_consistency_m);
            m_landmark_cfg.min_match_landmarks =
                getv<int>(lm, "min_match_landmarks", m_landmark_cfg.min_match_landmarks);
            m_landmark_cfg.match_lateral_tol_m =
                getv<double>(lm, "match_lateral_tol_m", m_landmark_cfg.match_lateral_tol_m);
            m_landmark_cfg.match_cluster_m =
                getv<double>(lm, "match_cluster_m", m_landmark_cfg.match_cluster_m);
            m_landmark_cfg.match_inlier_m =
                getv<double>(lm, "match_inlier_m", m_landmark_cfg.match_inlier_m);
            m_landmark_cfg.joint_vote_tol_m =
                getv<double>(lm, "joint_vote_tol_m", m_landmark_cfg.joint_vote_tol_m);
            m_landmark_cfg.joint_min_margin =
                getv<int>(lm, "joint_min_margin", m_landmark_cfg.joint_min_margin);
            if (!(l.min_wall_span_m>=.8 && l.min_wall_span_m<=10. &&
                  l.evidence_memory_s>=0. && l.evidence_memory_s<=3. &&
                  l.height_tol_m>=.05 && l.height_tol_m<=1. && l.view_baseline_m>=.1 &&
                  l.view_baseline_m<=1. && l.relative_window_s>=.20 && l.relative_window_s<=1. &&
                  l.slip_threshold_m>=.03 && l.slip_threshold_m<=.5 && l.max_step_m>0 &&
                  l.max_step_m<=.5 && l.max_offset_m>0 && l.max_offset_m<=10 &&
                  l.gain>0 && l.gain<=1 && l.confirm_consistency_m>0 && l.confirm_consistency_m<=.5 &&
                  l.confirm_timeout_s>0 && l.confirm_timeout_s<=5 && l.match_cluster_m>=.03 &&
                  l.match_cluster_m<=1. && l.joint_vote_tol_m>0 && l.joint_vote_tol_m<=.5 &&
                  l.learn_voxel_m>=.03 && l.learn_voxel_m<=1. && l.scan2d_intensity_min>0 &&
                  l.scan3d_intensity_min>0 && l.sigma_scale>0 && l.sigma_scale<=10)) {
                diag::log('W',"LocPipeline","invalid corridor.reflector_landmark settings, disabling");
                l.enabled=false;
            }
            l.min_match_landmarks = std::max(2,l.min_match_landmarks);
            l.learn_min_hits = std::max(2,l.learn_min_hits);
        }
    }
    // 快照只在 enabled 时构建 (shadow 也需要快照才能统计)。
    m_maintainer_cfg.dynamic_enabled = m_dynamic_removal_cfg.enabled;
    // Read legacy keys first. Only session_map is needed in new files.
    for (const char* section : {"submap", "session_map"}) {
        const auto subc = loc[section];
        if (!subc) continue;
        m_session_map_enabled = getv<bool>(subc, "enabled", m_session_map_enabled);
        m_anchor_min_inliers = getv<int>(subc, "anchor_min_inliers", m_anchor_min_inliers);
        m_anchor_min_eig_ratio = getv<double>(subc, "anchor_min_eig_ratio", m_anchor_min_eig_ratio);
        m_anchor_patience = getv<int>(subc, "anchor_patience", m_anchor_patience);
        m_anchor_w_support_min = getv<double>(subc, "anchor_w_support_min", m_anchor_w_support_min);
        m_submap_target_refresh_s =
            getv<double>(subc, "target_refresh_s", m_submap_target_refresh_s);
        m_session_map_radius = getv<double>(subc, "radius_m", m_session_map_radius);
        m_session_map_match_radius =
            getv<double>(subc, "match_radius_m", m_session_map_match_radius);
        m_session_map_voxel = getv<double>(subc, "voxel", m_session_map_voxel);
    }
    if (auto smc = loc["session_map"]) {
        m_session_flush_anchor_s = getv<double>(smc, "session_flush_anchor_s", m_session_flush_anchor_s);
        m_session_map_max_kfs =
            getv<int>(smc, "max_keyframes", static_cast<int>(m_session_map_max_kfs));
        m_sm_write_fitness = getv<double>(smc, "write_fitness_bridging", m_sm_write_fitness);
        m_sm_write_corr_m = getv<double>(smc, "write_max_corr_m", m_sm_write_corr_m);
        m_sm_write_corr_deg = getv<double>(smc, "write_max_corr_deg", m_sm_write_corr_deg);
        m_session_map_min_kf_hits =
            getv<int>(smc, "min_kf_hits", m_session_map_min_kf_hits);
        // 锚回底图周期结算保留的最近关键帧数: 旧行为(=1)会把子图清到一帧,
        // 下次桥接为空/太薄; 留一个滚动窗口供子图桥接使用。
        m_settle_keep_kfs = std::max(
            1, getv<int>(smc, "settle_keep_kfs", m_settle_keep_kfs));
        m_consistency_period = std::max(1, getv<int>(smc, "consistency_period_s", m_consistency_period));
    }
    // 大变化区 (2026-12-27, P4): 桥接靠联合目标 (底图 ∪ 子图)。子图关着时没有可切的目标, 进入准备后只会有界等待
    // 然后隔离 —— 等于白开。与“参数未标定时保持关闭”同一口径: 拒绝打开并报错, 行为回到与开关关着时完全相同。
    if (m_bridge_enabled && m_sm_write_fitness > m_accept_cfg.min_coverage) {
        // 状态机认的“有效帧” (联合分数 >= min_coverage) 比健康判定认的“底图证据不足豁免” (>= write_fitness_bridging)
        // 还严: 分数落在两者之间的帧对状态机有效、对健康判定却是硬不健康, 局部桥接期会走原判丢路径。只提醒, 不替现场改。
        std::cerr << "[bridge] 提示: session_map.write_fitness_bridging (" << m_sm_write_fitness
                  << ") 大于 accept.min_coverage (" << m_accept_cfg.min_coverage
                  << "): 局部桥接期间分数落在两者之间的帧会被原判丢路径计为不健康" << std::endl;
    }
    if (m_bridge_enabled && !m_session_map_enabled) {
        std::cerr << "[bridge] 配置被拒绝: localization.bridge.enabled=true 但子图 (session_map.enabled) 关着, "
                     "没有联合目标可切; 桥接开关保持关闭" << std::endl;
        m_bridge_enabled = false;
        m_new_write_gate_enabled = false;
    }
    // ---- 指定体素的逐项追踪 (任务书 7.3; 2026-12-27): localization.maintainer.trace_voxel ----
    // 回放工具: 对这几个体素 (世界坐标 [x, y, z]) 打印每次证据事件的全部字段。默认空 = 关, 不打任何行。
    {
        m_trace_voxels.clear();
        const YAML::Node mc = loc["maintainer"];
        const YAML::Node tv = mc ? mc["trace_voxel"] : YAML::Node();
        if (tv && tv.IsSequence()) {
            const auto readOne = [&](const YAML::Node& n) {
                if (!n || !n.IsSequence() || n.size() < 3) return false;
                double x = 0.0, y = 0.0, z = 0.0;
                try {
                    x = n[0].as<double>();
                    y = n[1].as<double>();
                    z = n[2].as<double>();
                } catch (...) {
                    return false;
                }
                if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return false;
                m_trace_voxels.emplace_back(x, y, z);
                return true;
            };
            size_t n_ok = 0, n_bad = 0;
            bool nested = false;
            for (const YAML::Node& n : tv)
                if (n && n.IsSequence()) { nested = true; break; }
            if (nested) {
                for (const YAML::Node& n : tv) (readOne(n) ? n_ok : n_bad)++;
            } else {
                (readOne(tv) ? n_ok : n_bad)++;      // 也接受单个 [x, y, z]
            }
            if (n_bad > 0)
                std::cerr << "[trace] 配置被拒绝: localization.maintainer.trace_voxel 里有 " << n_bad
                          << " 项不是 [x, y, z], 已忽略" << std::endl;
        } else if (tv) {
            std::cerr << "[trace] 配置被拒绝: localization.maintainer.trace_voxel 必须是 [[x, y, z], ...], 已忽略"
                      << std::endl;
        }
    }
    // ---- 写图判据集中装配 (2026-12-01) ----
    // 阈值只从这里来; onLidar 里不再出现裸数字。
    {
        m_policy.c.credible_fitness      = m_monitor_cfg.credible_fitness;
        m_policy.c.degraded_fitness      = m_monitor_cfg.degraded_fitness;
        m_policy.c.lost_fitness          = m_monitor_cfg.lost_fitness;
        m_policy.c.write_bar_bridging    = m_sm_write_fitness;
        m_policy.c.write_min_fitness     = m_maintainer_cfg.write_min_fitness;
        m_policy.c.max_rmse              = m_maintainer_cfg.max_rmse;
        m_policy.c.pose_corr_m           = 0.10;
        m_policy.c.pose_corr_deg         = 1.0;
        m_policy.c.monitor_enabled       = m_monitor_cfg.enabled;
        m_policy.c.maintainer_shadow     = m_maintainer_cfg.shadow;
        m_policy.c.corridor_block_write  = m_corridor_block_write;
        m_policy.c.session_map_enabled   = m_session_map_enabled;
        m_policy.c.settle_anchor_s       = m_session_flush_anchor_s;
        // 2026-12-02: provider 兜底虚拟关键帧的 w 门 = maintainer.match_w_min —— 未确认的新结构
        // 重启后也不能凭"重启"进匹配目标 (与运行期"w 达到 match_w_min 才升格"是同一个门)。
        if (m_maintainer_name != "none" && m_maintainer_cfg.match_w_min > 0)
            m_local_map_cfg.w_min = m_maintainer_cfg.match_w_min;
        // apply 下兜底分块与载图门隔离带 kVolatile 的点 (2026-12-27, P3): 与维护器同一个开关。
        m_local_map_cfg.isolate_volatile = m_isolate_volatile;
        for (const auto& bad : m_policy.validate()) {
            std::cerr << "[map_policy] 配置自相矛盾: " << bad << std::endl;
        }
    }
    SessionMap::Config smc_cfg;
    smc_cfg.radius = m_session_map_radius;
    smc_cfg.voxel = m_session_map_voxel;
    smc_cfg.max_points = m_session_map_max_points;
    smc_cfg.min_kf_hits = m_session_map_min_kf_hits;
    smc_cfg.max_keyframes = m_session_map_max_kfs;
    m_session_map.configure(smc_cfg);
    auto plc = loc["planar"];
    if (plc) {
        m_planar_cfg.mode          = getv<std::string>(plc, "mode", m_planar_cfg.mode);
        m_planar_cfg.z             = getv<double>(plc, "z", m_planar_cfg.z);
        m_planar_cfg.sensor_height = getv<double>(plc, "sensor_height", m_planar_cfg.sensor_height);
        m_planar_cfg.cell          = getv<double>(plc, "cell", m_planar_cfg.cell);
        m_planar_cfg.ground_band   = getv<double>(plc, "ground_band", m_planar_cfg.ground_band);
        m_planar_cfg.max_tilt_deg  = getv<double>(plc, "max_tilt_deg", m_planar_cfg.max_tilt_deg);
        m_planar_cfg.max_correction_deg = getv<double>(plc, "max_correction_deg", m_planar_cfg.max_correction_deg);
        m_planar_cfg.floor_min_points = getv<int>(plc, "floor_min_points", m_planar_cfg.floor_min_points);
        m_planar_cfg.max_z_step    = getv<double>(plc, "max_z_step", m_planar_cfg.max_z_step);
        m_planar_cfg.ground_spread = getv<double>(plc, "ground_spread", m_planar_cfg.ground_spread);
    }
    auto hpc = loc["hypothesis"];
    if (hpc) {
        m_max_hypotheses = getv<int>(hpc, "max", m_max_hypotheses);
        m_hyp_margin     = getv<double>(hpc, "margin", m_hyp_margin);
        m_hyp_stale      = getv<int>(hpc, "stale", m_hyp_stale);
        m_hyp_reseed_frames = getv<int>(hpc, "reseed_frames", m_hyp_reseed_frames);
    }
    m_hyp.setMax(m_max_hypotheses);
    auto abc = loc["absolute"];
    if (abc) {
        m_abs_cfg.enabled   = getv<bool>(abc, "enabled", m_abs_cfg.enabled);
        m_abs_cfg.window    = getv<double>(abc, "window", m_abs_cfg.window);
        m_abs_cfg.alpha     = getv<double>(abc, "alpha", m_abs_cfg.alpha);
        m_abs_cfg.max_yaw_deg = getv<double>(abc, "max_yaw_deg", m_abs_cfg.max_yaw_deg);
        m_abs_cfg.sigma_max = getv<double>(abc, "sigma_max", m_abs_cfg.sigma_max);
        m_abs_cfg.yaw_sigma_max = getv<double>(abc, "yaw_sigma_max", m_abs_cfg.yaw_sigma_max);
        m_abs_cfg.reset_trans = getv<double>(abc, "reset_trans", m_abs_cfg.reset_trans);
        m_abs_cfg.strong_sigma = getv<double>(abc, "strong_sigma", m_abs_cfg.strong_sigma);
        m_abs_cfg.strong_yaw_sigma = getv<double>(abc, "strong_yaw_sigma", m_abs_cfg.strong_yaw_sigma);
        m_abs_cfg.trusted_max_step = getv<double>(abc, "trusted_max_step", m_abs_cfg.trusted_max_step);
        m_abs_cfg.trusted_max_yaw_deg = getv<double>(abc, "trusted_max_yaw_deg", m_abs_cfg.trusted_max_yaw_deg);
        m_abs_cfg.corridor_weak_confirm_frames =
            getv<int>(abc, "corridor_weak_confirm_frames", m_abs_cfg.corridor_weak_confirm_frames);
        m_abs_cfg.corridor_weak_timeout_s =
            getv<double>(abc, "corridor_weak_timeout_s", m_abs_cfg.corridor_weak_timeout_s);
        m_abs_cfg.corridor_weak_consistency_m =
            getv<double>(abc, "corridor_weak_consistency_m", m_abs_cfg.corridor_weak_consistency_m);
        m_abs_cfg.corridor_weak_gain_max =
            getv<double>(abc, "corridor_weak_gain_max", m_abs_cfg.corridor_weak_gain_max);
        m_abs_cfg.corridor_weak_max_offset_m =
            getv<double>(abc, "corridor_weak_max_offset_m", m_abs_cfg.corridor_weak_max_offset_m);
        m_abs_cfg.corridor_weak_min_sigma_m =
            getv<double>(abc, "corridor_weak_min_sigma_m", m_abs_cfg.corridor_weak_min_sigma_m);
        m_abs_cfg.corridor_weak_max_step_m =
            getv<double>(abc, "corridor_weak_max_step_m", m_abs_cfg.corridor_weak_max_step_m);
    }
    m_store_name = getv<std::string>(loc, "map_store", m_store_name);
    m_store_leaf = getv<double>(loc, "map_store_leaf", m_store_leaf);
    auto smc = loc["smoother"];
    if (smc) {
        m_smoother_cfg.enabled      = getv<bool>(smc, "enabled", m_smoother_cfg.enabled);
        m_smoother_cfg.lag_sec      = getv<double>(smc, "lag_sec", m_smoother_cfg.lag_sec);
        m_smoother_cfg.motion_trans_sigma = getv<double>(smc, "motion_trans_sigma", m_smoother_cfg.motion_trans_sigma);
        m_smoother_cfg.motion_rot_sigma   = getv<double>(smc, "motion_rot_sigma", m_smoother_cfg.motion_rot_sigma);
    }
#else
    (void)config_path;
#endif

    // 创建并配置各阶段
    m_relocalizer = LocalizationFactory::createGlobalLocalizer(m_relocalizer_name);
    m_prior       = LocalizationFactory::createMotionPrior(m_prior_name);
    m_local_map   = LocalizationFactory::createLocalMapProvider(m_local_map_name);
    m_matcher     = LocalizationFactory::createMatcher(m_matcher_name);
    m_monitor     = LocalizationFactory::createMonitor(m_monitor_name);
    m_fusion      = LocalizationFactory::createPoseFusion(m_fusion_name);

    // 飞行记录仪配置 (diagnostics: 分区; 2026-10-18 日志重构)
#ifndef YAML_CPP_DISABLED
    {
        const auto dg = root["diagnostics"];
        if (dg) {
            FlightRecorder::instance().configure(
                dg["flight_max_frames"].as<size_t>(3600),
                dg["flight_auto_dump_dir"].as<std::string>("/tmp/slam_flight"));
        } else {
            FlightRecorder::instance().configure(3600, "/tmp/slam_flight");
        }
    }
#endif
    diag::log('I', "LocPipeline", describe());

    if (!m_matcher) { std::cerr << "[LocPipeline] unknown matcher: " << m_matcher_name << std::endl; return false; }
    if (!m_prior)   { std::cerr << "[LocPipeline] unknown motion_prior: " << m_prior_name << std::endl; return false; }
    if (!m_local_map) { std::cerr << "[LocPipeline] unknown local_map: " << m_local_map_name << std::endl; return false; }
    if (!m_monitor) { std::cerr << "[LocPipeline] unknown monitor: " << m_monitor_name << std::endl; return false; }
    if (!m_relocalizer) { std::cerr << "[LocPipeline] unknown relocalizer: " << m_relocalizer_name << std::endl; return false; }
    if (!m_fusion) { std::cerr << "[LocPipeline] unknown pose_fusion: " << m_fusion_name << std::endl; return false; }

    m_matcher->configure(m_matcher_cfg);
    // 目标双缓冲: aux 匹配器 (恢复/假设种子专用) + 后台建目标线程
    m_matcher_aux = LocalizationFactory::createMatcher(m_matcher_name);
    m_matcher_aux->configure(m_matcher_cfg);
    // fitness_base 后台探测专用 (2026-11-29): 不与跟踪线程/aux 共享, 后台线程独占。
    m_probe_matcher = LocalizationFactory::createMatcher(m_matcher_name);
    if (m_probe_matcher) m_probe_matcher->configure(m_matcher_cfg);
    if (!m_matcher->usesStore()) {
        m_target_stop = false;
        m_target_thread = std::thread(&LocalizationPipeline::targetBuildWorker, this);
    }
    m_global_matcher = LocalizationFactory::createMatcher(m_matcher_name);
    if (m_global_matcher) m_global_matcher->configure(m_matcher_cfg);
    if (m_matcher_aux) m_matcher_aux->configure(m_matcher_cfg);
    {
        std::lock_guard<std::mutex> lk(m_target_mu);
        m_matcher_spare.reset();   // 配置变了, 在建的/建好的 spare 作废
        m_spare_target.reset();
        m_target_ready = false;
    }
    m_prior->configure(m_motion_cfg);
    // 沿轴重锁 worker (Step 3): 独立 matcher, 只在走廊模式里收任务。
    if (m_corridor_relock_cfg.enabled) {
        m_corridor_worker = std::make_unique<CorridorRelockWorker>(
            LocalizationFactory::createMatcher(m_matcher_name), m_matcher_cfg,
            m_corridor_relock_cfg);
        m_corridor_worker->start();
        diag::log('I', "LocPipeline", "corridor relock worker started");
    }
    m_local_map->configure(m_local_map_cfg);
    m_monitor->configure(m_monitor_cfg);
    m_relocalizer->configure(m_global_cfg);
    m_fusion->configure(m_fusion_cfg);

    // 配置不变量校验 (配置治理, 2026-10-18): 阈值联动关系被打破时立刻报警,
    // 而不是等到现场出现"僵尸带/弱接受循环"再反推 (2026-10-17 事故链的教训)。
    {
        auto warn = [](const std::string& msg) {
            diag::log('W', "LocPipeline", "config invariant: " + msg);
        };
        if (!(m_global_cfg.relocation_fitness >= m_monitor_cfg.credible_fitness))
            warn("relocation_fitness(" + std::to_string(m_global_cfg.relocation_fitness) +
                 ") < credible_fitness(" + std::to_string(m_monitor_cfg.credible_fitness) +
                 ") -> 弱重定位会被接受后立即进入僵尸带");
        if (!(m_monitor_cfg.credible_fitness > m_accept_cfg.min_coverage))
            warn("credible_fitness(" + std::to_string(m_monitor_cfg.credible_fitness) +
                 ") <= accept.min_coverage(" + std::to_string(m_accept_cfg.min_coverage) +
                 ") -> 匹配被接受但健康计数永不增长");
        // 2026-12-02: 关键帧局部地图 —— provider 的目标分辨率必须与配准器的**目标**
        // 分辨率一致, 否则配准器会把细目标再降回粗的 (并且丢掉并行 w)。
        if (m_local_map_name == "keyframe_submap" &&
            std::fabs(m_local_map_cfg.voxel_resolution - m_matcher_cfg.targetVoxel()) > 1e-9) {
            warn("local_map.voxel_resolution(" +
                 std::to_string(m_local_map_cfg.voxel_resolution) +
                 ") != matcher.target_voxel(" + std::to_string(m_matcher_cfg.targetVoxel()) +
                 ") -> 目标会被二次降采样, w 也会丢 (w_support=-1)");
        }
        if (!(m_monitor_cfg.lost_fitness < m_monitor_cfg.credible_fitness))
            warn("lost_fitness >= credible_fitness -> 状态机区间为空");
        if (!(m_monitor_cfg.lost_fitness < m_monitor_cfg.degraded_fitness &&
              m_monitor_cfg.degraded_fitness < m_monitor_cfg.credible_fitness))
            warn("阈值链乱序: 必须 lost_fitness < degraded_fitness < credible_fitness");
        if (m_matcher_cfg.max_correspondence_dist < m_matcher_cfg.dynamic_dist * 2.0)
            warn("max_correspondence_dist < 2*dynamic_dist -> 动态滤波剪切大于匹配捕获范围");
        // 生效值 (一次性日志, 任务书 2.3): W 的公开刻度是 0~1; 满票同时给出换算后的格数。
        // 越界的值已在解析时被拒绝并回落到默认值, 这里不再有 "门比上限高" 的情形。
        std::cout << "[maintainer] w unit=1 (0~1): base_voxel_w=" << m_maintainer_cfg.base_voxel_w
                  << " persistency_anchor=" << m_maintainer_cfg.persistency_anchor
                  << " match_w_min=" << m_maintainer_cfg.match_w_min
                  << " persistency_hit_gain=" << m_maintainer_cfg.persistency_hit_gain
                  << " (" << map_evidence::gainTicks(m_maintainer_cfg.persistency_hit_gain)
                  << "/255 格)" << std::endl;
    }
    m_planar.configure(m_planar_cfg);
    if (m_base_r_valid) m_planar.setMountExtrinsic(m_base_r);
    m_smoother.configure(m_smoother_cfg);
    if (m_store_name != "none") {
        m_store = MapStoreFactory::create(m_store_name, m_store_leaf);
        if (!m_store) std::cerr << "[LocPipeline] unknown map_store: " << m_store_name << std::endl;
    }

    if (m_maintainer_name != "none") {
        m_maintainer = LocalizationFactory::createMapMaintainer(m_maintainer_name);
        if (!m_maintainer) {
            std::cerr << "[LocPipeline] unknown map_maintainer: " << m_maintainer_name << std::endl;
            return false;
        }
        m_maintainer->configure(m_maintainer_cfg);
        m_local_map->setWorkingVoxel(m_maintainer_cfg.voxel);
        if (!m_trace_voxels.empty()) m_maintainer->setTraceVoxels(m_trace_voxels);
    }
    // 大变化区 (2026-12-27, P4): 桥接状态机靠维护器取稳定点集 (学习锚、W 通道), 没有维护器时它根本不运行,
    // 开关“打开”只是个假象。与子图关着同一口径: 拒绝打开并报错。
    if (m_bridge_enabled && !m_maintainer) {
        std::cerr << "[bridge] 配置被拒绝: localization.bridge.enabled=true 但 map_maintainer=" << m_maintainer_name
                  << " (没有维护器, 取不到稳定点集); 两个开关保持关闭" << std::endl;
        m_bridge_enabled = false;
        m_new_write_gate_enabled = false;
    }
    // 动态点剔除 (默认关): 只读维护器的 free 证据快照; 维护器不存在时不可用。
    if (m_dynamic_removal_cfg.enabled) {
        if (m_maintainer) {
            m_dynamic_filter = std::make_unique<VoxelVisibilityFilter>(
                m_maintainer.get(), m_dynamic_removal_cfg);
            diag::log('I', "LocPipeline",
                      std::string("dynamic removal enabled (shadow=") +
                          (m_dynamic_removal_cfg.shadow ? "1" : "0") + ")");
        } else {
            diag::log('W', "LocPipeline",
                      "dynamic removal requested but map_maintainer=none -> disabled");
        }
    }
    // 长走廊强度 landmark 沿轴跟踪 (默认关): 无状态、纯内存, 不写任何缓存文件。
    m_landmark_tracker.reset();
    m_intensity_landmarks.reset();
    if (m_landmark_cfg.enabled) {
        m_landmark_tracker = std::make_unique<LandmarkAxisTracker>(m_landmark_cfg);
        if (m_landmark_cfg.use_intensity_landmarks) {
            m_intensity_landmarks = std::make_unique<IntensityLandmarkMap>(
                m_landmark_cfg.learn_voxel_m,
                static_cast<size_t>(std::max(1, m_landmark_cfg.max_landmark_points)), m_landmark_cfg.height_tol_m);
        }
        diag::log('I', "LocPipeline",
                  std::string("corridor landmark tracker enabled (shadow=") +
                      (m_landmark_cfg.shadow ? "1" : "0") +
                      (m_intensity_landmarks ? ", intensity_landmarks=1" : "") +
                      std::string(", 2d=") + (m_landmark_cfg.use_scan2d ? "1" : "0") +
                      "@" + std::to_string(m_landmark_cfg.scan2d_intensity_min) +
                      ", 3d=" + (m_landmark_cfg.use_scan3d ? "1" : "0") +
                      "@" + std::to_string(m_landmark_cfg.scan3d_intensity_min) + ")");
    }
    diag::log('I', "LocPipeline",
              std::string("corridor mode=") +
                  corridorLongitudinalModeName(m_corridor_estimator_mode) +
                  ", 2d_assist=" + (m_corridor_2d_enabled ? "on" : "off") +
                  ", weak_max_offset=" +
                  std::to_string(m_abs_cfg.corridor_weak_max_offset_m) +
                  ", weak_min_sigma=" +
                  std::to_string(m_abs_cfg.corridor_weak_min_sigma_m) +
                  ", weak_max_step=" +
                  std::to_string(m_abs_cfg.corridor_weak_max_step_m) +
                  (m_corridor_estimator_mode == CorridorLongitudinalMode::MultiHypothesis
                       ? ", belief_range=" + std::to_string(m_corridor_belief_cfg.range_m) +
                             ", belief_step=" + std::to_string(m_corridor_belief_cfg.step_m) +
                             ", belief_max_step=" + std::to_string(m_corridor_belief_cfg.max_step_m)
                       : std::string()));
    // 地图更新线程 (见头文件 m_map_update): 在初始化线程上创建; 线程入口自己再显式降回普通调度,
    // 不依赖创建者是什么调度策略。
    if (m_maintainer && !m_map_update) {
        m_map_update.reset(new MapUpdateWorker(
            [this](MapUpdateWorker::Job& job) { onMapUpdateJob(job); },
            nullptr));
        // 队列丢弃的回执 (2026-12-27): 观测台账记下"已作废-被丢弃", 它所在的计票单位证据不完整。
        // 回调在入队/flush 的调用线程上执行, 维护器的台账自己带锁。
        m_map_update->set_drop_hook([this](const MapUpdateWorker::Job& job) {
            if (m_maintainer && job.obs.id.scan_seq != 0) m_maintainer->noteDropped(job.obs);
        });
    }
    // 观测身份里的会话号 (2026-12-27): 本流水线实例的标识, 进程内递增。
    {
        static std::atomic<uint32_t> s_obs_session{0};
        m_obs_session = ++s_obs_session;
    }
    // 工作图落盘线程 (见头文件 m_save_thread 注释)。可 join 的成员线程, 析构时先停再收。
    if (!m_save_thread.joinable()) {
        m_save_stop = false;
        m_save_thread = std::thread(&LocalizationPipeline::mapSaveWorker, this);
    }
    // fitness_base 探测兼容后台线程 (没有注入执行器时用它; 有执行器时线程空闲等任务)
    if (!m_probe_thread.joinable()) {
        m_probe_stop = false;
        m_probe_thread = std::thread(&LocalizationPipeline::baseProbeWorker, this);
    }

    {
        std::lock_guard<std::mutex> lk(m_global_mu);
        m_global_stop = false;
        m_global_request = false;
        m_global_scan_valid = false;
    }
    if (!m_executor && !m_global_thread.joinable())
        m_global_thread = std::thread([this] { globalRelocWorker(); });
    if (!m_executor && !m_consistency_thread.joinable())
        m_consistency_thread = std::thread([this] { consistencyWorker(); });
    std::cout << "[LocPipeline] " << describe() << std::endl;
    return true;
}

LocalizationPipeline::~LocalizationPipeline() {
    // 退出前把尚未落盘的 corridor landmark 缓存写入磁盘 (静态 .landmarks 只读不动)。
    flushIntensityLandmarks(true);
    // 走廊重锁 worker 只用自己的 matcher + 共享点云快照, 最先停。
    if (m_corridor_worker) {
        m_corridor_worker->stop();
        m_corridor_worker.reset();
    }
    // fitness_base 后台探测: 先停兼容线程, 再等执行器里的在途任务 (任务体捕获 this,
    // 会读 m_local_map 的 crop; 必须在本对象成员析构前收干净)。
    {
        std::lock_guard<std::mutex> lk(m_probe_mu);
        m_probe_stop = true;
        m_probe_req = false;
    }
    m_probe_cv.notify_all();
    if (m_probe_thread.joinable()) m_probe_thread.join();
    {
        std::unique_lock<std::mutex> lk(m_probe_done_mu);
        if (!m_probe_done_cv.wait_for(lk, std::chrono::seconds(5),
                                      [this] { return !m_probe_busy.load(); })) {
            std::cerr << "[LocPipeline] fitness_base probe still in flight at shutdown (5s)"
                      << std::endl;
        }
    }
    // 地图更新线程最先停 (丢掉排队任务, 等手里的任务 / 分片标注做完): 它们会访问维护器、
    // 工作图 provider、重定位器与落盘状态 —— 都是下面才停的线程 / 才析构的成员。
    m_map_update.reset();
    // 后台构建线程: 先停再收 (worker 可能正持有 45s 的构建)
    {
        std::lock_guard<std::mutex> lk(m_reloc_mu);
        m_reloc_stop = true;
    }
    m_reloc_cv.notify_all();
    if (m_reloc_thread.joinable()) m_reloc_thread.join();
    {
        std::lock_guard<std::mutex> lk(m_global_mu);
        m_global_stop = true;
        m_global_request = false;
        m_global_scan_valid = false;
    }
    m_global_cv.notify_all();
    if (m_global_thread.joinable()) m_global_thread.join();
    {
        std::lock_guard<std::mutex> lk(m_consistency_mu);
        m_consistency_stop = true;
        m_consistency_pending = false;
    }
    m_consistency_cv.notify_all();
    if (m_consistency_thread.joinable()) m_consistency_thread.join();
    {
        std::lock_guard<std::mutex> lk(m_target_mu);
        m_target_stop = true;
    }
    m_target_cv.notify_all();
    if (m_target_thread.joinable()) m_target_thread.join();
    // 工作图落盘线程: 在维护器/地图 (下面成员析构) 之前退出。在途落盘在下一个
    // 阶段边界放弃 (m_save_abort), 不带着半截状态写盘。
    {
        std::lock_guard<std::mutex> lk(m_save_mu);
        m_save_stop = true;
        m_save_abort = true;
        m_save_req = false;
    }
    m_save_cv.notify_all();
    if (m_save_thread.joinable()) m_save_thread.join();
    // 工作图 (map.overlay.pcd) 由 1 小时定时器全量落盘, 析构时不再单独写 overlay
    // (只剩一个工作文件, 没有增量日志)。
}

// ============================================================================
// fitness_base 后台探测 (2026-11-29, 原 cov_base)
//   fitness_base = 扫描对**底图(工作图)**的支撑, 与 fitness 同口径 (0.3 体素/0.3m 内点/全量)。
//   比旧的"只算覆盖率"多一步: 每 1s 从当前位姿出发, 对底图目标做一次完整 GICP,
//   报告的是**优化后位姿**对底图的支撑 —— 桥接中位姿漂了也能被拉回来再评分;
//   旧的被动覆盖率在漂移位姿下永远低, 退不出桥接。
//   达到 relocation_fitness 的结果作为"重锚提案"发布, 跟踪线程帧边界采纳:
//     fitness_base >= credible_fitness(0.85) -> 段级修正 + 退出桥接
//     relocation <= fitness_base < credible  -> 只做一次段级漂移修正, 保持桥接
//   整块 (crop/KD/GICP/评估) 在后台执行器 ("pool" lane) 或兼容线程, 跟踪线程零开销。
//   底图 crop 仍剔除判死体素 (用跟踪线程捕获的写时复制快照)。
// ============================================================================
namespace {
CloudType::Ptr filterBaseProbeDead(const std::shared_ptr<const IMapMaintainer::DeadSet>& dead,
                                   const CloudType::Ptr& cloud, double voxel) {
    if (!cloud || !dead || dead->empty() || voxel <= 0.0) return cloud;
    CloudType::Ptr out(new CloudType());
    out->reserve(cloud->size());
    for (const auto& p : cloud->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const int64_t ix = static_cast<int64_t>(std::floor(p.x / voxel)) & 0x1FFFFF;
        const int64_t iy = static_cast<int64_t>(std::floor(p.y / voxel)) & 0x1FFFFF;
        const int64_t iz = static_cast<int64_t>(std::floor(p.z / voxel)) & 0x1FFFFF;
        if (dead->count((ix << 42) | (iy << 21) | iz)) continue;
        out->push_back(p);
    }
    out->width = static_cast<uint32_t>(out->size());
    out->height = 1;
    return out;
}
}  // namespace

LocalizationPipeline::BaseSupport LocalizationPipeline::freshBaseSupport() {
    BaseSupport sample;
    {
        std::lock_guard<std::mutex> lk(m_reanchor_mu);
        sample = m_base_support;
    }
    if (sample.captured <= 0 || !std::isfinite(sample.before) || sample.before < 0. ||
        (m_maintainer && sample.target_rev != m_maintainer->targetRevision())) return {};
    using Clock = std::chrono::steady_clock;
    sample.age_s = std::chrono::duration<double>(
        Clock::now().time_since_epoch() - Clock::duration(sample.captured)).count();
    if (sample.age_s < 0. || sample.age_s > m_bridge.params().probe_stale_s) return {};
    return sample;
}

void LocalizationPipeline::advanceProbeSegment() {
    // 与 worker 的 current() + 发布互斥。上一段的可信连击也不能跨打滑/遮挡累计。
    std::lock_guard<std::mutex> lk(m_reanchor_mu);
    ++m_probe_segment;
    m_base_support = {};
    m_reanchor_valid = false;
    m_base_credible_streak = 0;
    m_reanchor_arbiter.reset();
}

bool LocalizationPipeline::baseCanCarry(const BaseSupport& support) const {
    // after 可能只是尚未确认的另一处局部最优，不能据此放弃现有子图。
    return support.before >= m_monitor_cfg.degraded_fitness && support.captured > 0;
}

void LocalizationPipeline::submitBaseProbe(const CloudType::Ptr& scan, const PoseStamped& pose) {
    if (!scan || scan->empty() || !m_probe_matcher) return;
    bool expected = false;
    if (!m_probe_busy.compare_exchange_strong(expected, true)) return;   // 上一份还在算
    BaseProbeJob job;
    job.scan = scan;
    job.pose = pose;
    job.generation = m_global_generation.load();
    job.captured = std::chrono::steady_clock::now().time_since_epoch().count();
    job.segment = m_probe_segment.load();
    job.target_rev = m_maintainer ? m_maintainer->targetRevision() : 0;
    job.voxel = m_maintainer_cfg.voxel > 0.0 ? m_maintainer_cfg.voxel : 0.3;
    job.solve = wantsJointTarget();   // 纯底图走廊只探测覆盖率，不另跑一次无纵向约束的 GICP
    if (m_maintainer) job.dead = m_maintainer->unmatchableSnapshot();   // 判死 ∪ 退出匹配 (2026-12-27)
    if (m_executor) {
        rosiwit_common::JobOptions opt;
        opt.name = "fitness_base";
        const auto id = m_executor->submit(
            "pool", opt,
            [this, job](rosiwit_common::CancelToken) { runBaseProbeJob(job); },
            [this](rosiwit_common::JobId, bool) {
                // 在锁内清 busy + notify: 析构的 wait 看到 busy=false 后就会继续销毁
                // 成员, 回调不能在那之后再碰 this (2026-11-28 收尾竞态)。
                std::lock_guard<std::mutex> lk(m_probe_done_mu);
                m_probe_busy.store(false);
                m_probe_done_cv.notify_all();
            });
        if (id == rosiwit_common::kInvalidJobId) {
            std::lock_guard<std::mutex> lk(m_probe_done_mu);
            m_probe_busy.store(false);
            m_probe_done_cv.notify_all();
        }
    } else {
        {
            std::lock_guard<std::mutex> lk(m_probe_mu);
            m_probe_job = job;
            m_probe_req = true;
        }
        m_probe_cv.notify_one();
    }
}

void LocalizationPipeline::runBaseProbeJob(const BaseProbeJob& job) {
    if (!job.scan || job.scan->empty()) return;
    const auto current = [&]() {
        return job.generation == m_global_generation.load() && job.segment == m_probe_segment.load() &&
               (!m_maintainer || job.target_rev == m_maintainer->targetRevision()) &&
               std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch() -
                   std::chrono::steady_clock::duration(job.captured)).count() <= m_bridge.params().probe_stale_s;
    };
    if (!current()) return;

    // ---- OPEN: 只算覆盖率 (与 fitness 同口径 0.3/0.3m/全量) ----
    // 不调 setTarget/GICP: 那条路要建底图 KD + GICP 目标协方差, 一次 300~400ms;
    // 每秒跑一次等于常驻一个核。OPEN 的决策本来就用 res.fitness, fitness_base 只是
    // 诚实指标 + 健康检查, 覆盖率足够。成本 ~100ms/秒 (2026-11-28 cov_base 实测)。
    if (!job.solve) {
        CloudType::Ptr base_crop;
        {
            std::lock_guard<std::mutex> lk(m_local_map_mu);
            if (!m_local_map) return;
            base_crop = m_local_map->getLocalMap(job.pose);
        }
        base_crop = filterBaseProbeDead(job.dead, base_crop, job.voxel);
        if (!base_crop || base_crop->size() < 100) {
            std::lock_guard<std::mutex> publish(m_reanchor_mu);
            if (current()) { m_base_support = {}; m_reanchor_valid = false; }
            return;
        }
        pcl::KdTreeFLANN<PointType> kdtree;
        kdtree.setInputCloud(base_crop);
        // 与 matcher 的 fitness 同口径: 源点降采样体素 / 内点距离都跟配置走。
        const double src_voxel =
            m_matcher_cfg.voxel_resolution > 0.0 ? m_matcher_cfg.voxel_resolution : 0.3;
        CloudType::Ptr ds = voxelDownsample(job.scan, static_cast<float>(src_voxel));
        if (!ds || ds->size() < 50) return;
        Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
        T.block<3, 3>(0, 0) = job.pose.rot;
        T.block<3, 1>(0, 3) = job.pose.trans;
        const double inlier = m_matcher_cfg.inlier_dist > 0.0 ? m_matcher_cfg.inlier_dist : 0.3;
        const CoverageStats cs = evaluateCoverage(kdtree, *ds, T, inlier, 1 << 30);
        std::lock_guard<std::mutex> publish(m_reanchor_mu);
        if (!current()) return;
        const double cov = cs.total > 0 ? cs.coverage : -1.0;
        m_base_support = {cov, -1., job.captured, job.target_rev};
        // 已退出桥接但仍在重锚回滚观察窗内: 发布当前位姿的纯底图覆盖率,
        // 让下一轮确认及时发现"修正后其实更差"并回滚 (不跑 GICP, 不触发新修正).
        if (m_reanchor_rollback_active.load()) {
            m_reanchor_result = MatchResult();
            m_reanchor_result.converged = true;
            m_reanchor_result.pose = job.pose;
            m_reanchor_input = job.pose;
            m_reanchor_base_before = cov;
            m_reanchor_base_after = cov;
            m_reanchor_exit = false;
            m_reanchor_gen = job.generation;
            m_reanchor_segment = job.segment;
            m_reanchor_target_rev = job.target_rev;
            m_reanchor_captured = job.captured;
            m_reanchor_valid = true;
        }
        return;
    }

    // ---- BRIDGING: 对底图做 GICP (可发重锚提案) ----
    // 目标缓存: 底图 KD + GICP 协方差重建一次 300~400ms, 1Hz 重建会把一个核实打满。
    // 底图变化慢 (判死点剔除/偶发提交), 按 代数/位移/时间 复用, 最多 3s。
    if (!m_probe_matcher) return;
    const double now_s = std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    const bool reuse = m_probe_target_valid &&
                       m_probe_target_gen == job.generation && m_probe_target_rev == job.target_rev &&
                       (job.pose.trans - m_probe_target_center).norm() <= 3.0 &&
                       m_probe_target_built_s > 0.0 &&
                       (now_s - m_probe_target_built_s) <= 3.0;
    if (!reuse) {
        CloudType::Ptr base_crop;
        {
            std::lock_guard<std::mutex> lk(m_local_map_mu);
            if (!m_local_map) return;
            base_crop = m_local_map->getLocalMap(job.pose);
        }
        base_crop = filterBaseProbeDead(job.dead, base_crop, job.voxel);
        if (!base_crop || base_crop->size() < 100) {
            m_probe_target_valid = false;
            std::lock_guard<std::mutex> publish(m_reanchor_mu);
            if (!current()) return;
            m_base_support = {};
            m_reanchor_valid = false;
            return;
        }
        m_probe_matcher->setTarget(base_crop);
        m_probe_target_cloud = base_crop;
        m_probe_target_valid = true;
        m_probe_target_gen = job.generation;
        m_probe_target_rev = job.target_rev;
        m_probe_target_center = job.pose.trans;
        m_probe_target_built_s = now_s;
    }
    // ★同口径基线 (2026-12-24): 在跑 GICP 之前, 用**同一目标/同一扫描/同一评分口径**
    //   评估当前联合位姿在纯底图上的得分 base_before; GICP 优化后的得分是 base_after.
    //   只有 base_after 相对 base_before 有明确收益才值得重锚; 不能拿 base_after 直接
    //   对相对固定阈值, 也不能拿桥接态联合 fitness 当底图支撑.
    double base_before_meas = m_probe_matcher->evaluatePoseCoverage(job.scan, job.pose);
    if (base_before_meas < 0. && m_probe_target_cloud) {
        // A solver that only reports the optimized score cannot prove the input pose.
        pcl::KdTreeFLANN<PointType> tree;
        tree.setInputCloud(m_probe_target_cloud);
        auto ds = voxelDownsample(job.scan, static_cast<float>(m_matcher_cfg.voxel_resolution > 0. ?
                                                              m_matcher_cfg.voxel_resolution : .3));
        if (ds && ds->size() >= 50) {
            Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
            T.block<3,3>(0,0) = job.pose.rot;
            T.block<3,1>(0,3) = job.pose.trans;
            const auto cs = evaluateCoverage(tree, *ds, T, m_matcher_cfg.inlier_dist > 0. ?
                                             m_matcher_cfg.inlier_dist : .3, 1 << 30);
            if (cs.total > 0) base_before_meas = cs.coverage;
        }
    }
    MatchResult pr;
    if (!m_probe_matcher->match(job.scan, job.pose, pr)) {
        std::lock_guard<std::mutex> publish(m_reanchor_mu);
        if (!current()) return;
        m_base_support = {base_before_meas, -1., job.captured, job.target_rev};
        // 发布无效观测: 跟踪线程据此清掉未确认的多帧累计 (不确定时保持不动).
        m_reanchor_result = MatchResult();
        m_reanchor_result.converged = false;
        m_reanchor_input = job.pose;
        m_reanchor_base_before = base_before_meas;
        m_reanchor_base_after = -1.0;
        m_reanchor_exit = false;
        m_reanchor_gen = job.generation;
        m_reanchor_segment = job.segment;
        m_reanchor_target_rev = job.target_rev;
        m_reanchor_captured = job.captured;
        m_reanchor_valid = true;
        return;
    }
    std::lock_guard<std::mutex> publish(m_reanchor_mu);
    if (!current()) return;
    const double base_before = base_before_meas;
    // 诚实指标: 永远只对底图评分 (工作图, 不含子图 / 不自证). fitness_base 表示
    // 当前位姿的支撑与优化后的候选得分分开，按同一次扫描发布。
    m_base_support = {base_before, pr.fitness, job.captured, job.target_rev};
    // 无论得分是否达到旧绝对线, 都把观测交给跟踪线程的多帧仲裁:
    //   - 收益不足/退化/异常 -> Hold (并清空未确认状态)
    //   - 连续确认有小修正 -> 对齐子图; 大修正 -> 丢弃重建
    //   - base_after 仍低于 credible 时保留桥接, 不强行退出.
    {
        m_reanchor_result = pr;
        m_reanchor_input = job.pose;
        m_reanchor_base_before = base_before;
        m_reanchor_base_after = pr.fitness;
        m_reanchor_exit = (pr.fitness >= m_monitor_cfg.credible_fitness);
        m_reanchor_gen = job.generation;
        m_reanchor_segment = job.segment;
        m_reanchor_target_rev = job.target_rev;
        m_reanchor_captured = job.captured;
        m_reanchor_valid = true;
    }
}

void LocalizationPipeline::baseProbeWorker() {
    for (;;) {
        BaseProbeJob job;
        {
            std::unique_lock<std::mutex> lk(m_probe_mu);
            m_probe_cv.wait(lk, [this] { return m_probe_stop || m_probe_req; });
            if (m_probe_stop) break;
            job = m_probe_job;
            m_probe_req = false;
        }
        runBaseProbeJob(job);
        {
            std::lock_guard<std::mutex> lk(m_probe_done_mu);
            m_probe_busy.store(false);
            m_probe_done_cv.notify_all();
        }
    }
}

bool LocalizationPipeline::requestWorkingMapSave(std::chrono::steady_clock::time_point now) {
    if (!m_maintainer || m_maintainer_cfg.shadow || m_working_map_save_min <= 0.0 ||
        m_map_path.empty() || m_working_map_rejected.load()) return false;   // 认不出的工作图永远不覆盖
    const MapVersion ver = m_maintainer->version();
    // 读入的是旧格式: 即使没有新票, 也要在下一个允许保存的时间点升级成 U2 (任务书 3.1)
    const bool rewrite = m_working_map_needs_rewrite.load();
    {
        std::lock_guard<std::mutex> lk(m_save_mu);
        if (now < m_next_save || m_save_busy || m_save_req || m_save_stop ||
            !m_save_thread.joinable() ||
            (!rewrite && !ver.anyChanged(m_saved_version))) return false;
        m_save_req_gen = m_map_gen.load();
        m_save_req_path = workingMapPath(m_map_path);
        m_save_req = true;
        ++m_save_req_n;
    }
    m_save_cv.notify_one();
    return true;
}

void LocalizationPipeline::mapSaveWorker() {
    // 降优先级 (nice +10, 放宽无需特权): 多秒的 CPU 活不与跟踪线程抢核。
    nice(10);
    for (;;) {
        // ★锁的规矩 (2026-11-27 06:47 实机崩溃的教训): 每个等待点都用一个**新的**作用域锁, 出作用域
        //   即释放; 绝不把一个 unique_lock 跨 unlock() / 重新 lock() 复用。
        //   旧实现: 循环顶部 wait(lk) -> 中途 lk.unlock() 做降采样/写盘 -> 回到循环顶部又直接
        //   wait(lk), 此时锁并不在手里 (POSIX 未定义, glibc 恰好容忍)。第一次落盘因此侥幸成功;
        //   第二次请求把它唤醒, 走到 lk.unlock() 时 unique_lock 发现自己不持有锁 -> 抛
        //   system_error(operation_not_permitted), 那一行在 try 外面 -> std::terminate -> 节点 abort。
        //   (journal 06:47:52: "terminate called after throwing an instance of 'std::system_error'
        //    what(): Operation not permitted"; 回归测试: test_working_map_save 连续三次落盘)
        MapVersion frozen{};
        std::string working_map;
        {
            std::unique_lock<std::mutex> lk(m_save_mu);
            m_save_cv.wait(lk, [this] { return m_save_stop || m_save_req; });
            if (m_save_stop) break;
            m_save_req = false;
            m_save_busy = true;
            working_map = m_save_req_path;
        }
        using clk = std::chrono::steady_clock;
        auto ms_between = [](clk::time_point a, clk::time_point b) {
            return std::chrono::duration<double, std::milli>(b - a).count();
        };
        const auto t_start = clk::now();
        double ms_snap = 0.0, ms_io = 0.0;
        size_t n_total = 0;
        bool ok = false;
        std::string err;
        const char* stage = "snapshot";
        // ★线程里绝不能让异常逃逸 (= std::terminate = 整个进程 abort; 2026-11-25 实机:
        //   工作图属主 root, open 失败 -> pcl::IOException -> 节点自杀; 2026-11-27 06:47 见上)。
        //   两层: 内层把落盘各阶段的异常转成日志; 外层兜住内层之后 (日志/收尾) 的任何意外。
        try {
            try {
                auto base_snap = m_maintainer->snapshotForSave(frozen);
                if (!base_snap || base_snap->empty()) throw std::runtime_error("no live representatives");
                n_total = base_snap->size();
                const auto t_io = clk::now();
                ms_snap = ms_between(t_start, t_io);
                stage = "write";
                // 临时文件 + rename: 工作图文件要么是旧的完整版, 要么是新的完整版
                const std::string tmp = working_map + ".tmp";
                try {
                    if (!base_snap->save(tmp)) throw std::runtime_error("write failed");
                    // Generation changes take this same lock. Never wait for the tracker
                    // or do point-cloud IO inside this final publication boundary.
                    std::lock_guard<std::mutex> lk(m_save_mu);
                    if (m_save_abort || m_save_stop || m_map_gen.load() != m_save_req_gen ||
                        working_map != m_save_req_path) throw std::runtime_error("aborted");
                    if (std::rename(tmp.c_str(), working_map.c_str()) != 0)
                        throw std::runtime_error(std::string("rename: ") + std::strerror(errno));
                } catch (...) {
                    std::remove(tmp.c_str());
                    throw;
                }
                ms_io = ms_between(t_io, clk::now());
                ok = true;

                // ---- 栅格 = 同一张地图的另一种格式 ----
                // 与点云同一次落盘: 同一个快照、同一个目录、同一个时刻。
                // 只取 w>0 的点 (判死/未确认的不进栅格) —— 这就是"统一模型"
                // 带来的直接好处: 栅格不再需要自己一套叠加层/磁盘证据。
                if (m_working_grid) {
                    const auto t_grid = clk::now();
                    try {
                        GridMapConfig gc;
                        gc.resolution = m_working_grid_res;
                        gc.min_height = m_working_grid_min_h;
                        gc.max_height = m_working_grid_max_h;
                        auto gen = GridMapFactory::create(m_working_grid_gen);
                        if (!gen) throw std::runtime_error("unknown grid generator: " + m_working_grid_gen);
                        CloudType::Ptr gcloud(new CloudType());
                        gcloud->reserve(base_snap->size());
                        for (size_t i = 0; i < base_snap->size(); ++i) {
                            const auto& meta = base_snap->meta[i];
                            if (!(meta.w > 0.0f) || ((meta.flags & VoxelMeta::kNovel) &&
                                !mapPointMatchable(meta, m_maintainer_cfg.match_w_min, m_isolate_volatile))) continue;
                            gcloud->push_back(base_snap->points->points[i]);
                        }
                        gcloud->width = static_cast<uint32_t>(gcloud->size());
                        gcloud->height = 1;
                        GridInfo grid;
                        if (!gen->build(gcloud, Eigen::Vector3d::Zero(), gc, grid))
                            throw std::runtime_error("generator returned false");
                        if (!GridMapIo::save(grid, workingGridPath(working_map)))
                            throw std::runtime_error("write failed");
                        ++m_grid_ok_n;
                        std::cout << "[working_grid] saved: " << workingGridPath(working_map)
                                  << " (" << grid.width << "x" << grid.height << " @"
                                  << grid.resolution << "m; pts=" << gcloud->size()
                                  << "; " << ms_between(t_grid, clk::now()) << " ms)" << std::endl;
                    } catch (const std::exception& e) {
                        ++m_grid_fail_n;
                        { std::lock_guard<std::mutex> g(m_save_evt_mu); m_grid_last_err = e.what(); }
                        std::cerr << "[working_grid] FAILED: " << e.what()
                                  << " (点云已写成, 栅格留旧)" << std::endl;
                    }
                }
            } catch (const std::exception& e) {
                err = e.what();
            } catch (...) {
                err = "unknown exception";
            }
            if (ok) {
                ++m_save_ok_n;
                std::cout << "[working_map] saved: " << working_map << " (" << n_total
                          << " pts; snapshot_ms=" << ms_snap << " io_ms=" << ms_io
                          << " geo=" << frozen.geo << " save_rev=" << frozen.weight << " bg=1)" << std::endl;
            } else if (err == "aborted") {
                std::cout << "[working_map] save aborted at " << stage
                          << " (map switched / shutting down)" << std::endl;
            } else {
                ++m_save_fail_n;
                { std::lock_guard<std::mutex> g(m_save_evt_mu); m_save_last_err = std::string(stage) + ": " + err; }
                std::cerr << "[working_map] save FAILED at " << stage << ": " << err
                          << " (检查目录属主/磁盘空间)" << std::endl;
            }
        } catch (...) {
            std::cerr << "[working_map] save worker: unexpected exception after stage " << stage << std::endl;
        }
        {
            std::lock_guard<std::mutex> g(m_save_mu);
            if (!m_save_abort) {
                const double seconds = m_working_map_save_min * 60.0;
                if (ok) m_saved_version = frozen;
                // 旧格式已在这次写成 U2。换图后 (代号不同) 不动新图的标记。
                if (ok && m_map_gen.load() == m_save_req_gen) m_working_map_needs_rewrite.store(false);
                m_next_save = clk::now() + std::chrono::duration_cast<clk::duration>(
                    std::chrono::duration<double>(ok ? seconds : std::min(seconds, 30.0)));
            }
            m_save_abort = false;
            m_save_busy = false;
        }
        m_save_cv.notify_all();   // abortMapSaveAndWait / 析构在等这一刻
    }
}

void LocalizationPipeline::abortMapSaveAndWait() {
    // 设置中止标记后释放保存锁，再排空旧地图任务。
    {
        std::lock_guard<std::mutex> lk(m_save_mu);
        m_save_req = false;
        m_save_abort = true;
    }
    m_save_cv.notify_all();
    if (m_map_update) m_map_update->flush();
    std::unique_lock<std::mutex> lk(m_save_mu);
    // 有界等待: 这一步在 setMap/setMapData 里是持 m_state_mu 的 (跟踪线程会一起停),
    // 无限等 = 落盘线程一旦卡住, 换图/装载地图永久挂死 (表现"切图后没反应").
    // 超时仍由旧任务持有 busy 和 abort，防止旧任务完成时清掉新请求。
    if (!m_save_cv.wait_for(lk, std::chrono::seconds(10), [this] { return !m_save_busy; })) {
        std::cerr << "[LocPipeline] old save still stopping; defer new saves" << std::endl;
    } else {
        m_save_abort = false;
    }
    m_saved_version = {};
    m_next_save = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(m_working_map_save_min * 60.0));
}

// ---- 地图更新线程 (见头文件 m_map_update) ----
// 载图时重建 map store (radius_submap / 平面约束 / p2p 匹配器读它): 与匹配目标**同一个门** ——
// 有维护器时只收 mapPointMatchable 的点 (上次会话没确认完的提交点 / 侵蚀到 64 以下的点不进;
// 它们之后升格时经 store 增量插入)。调用前 meta.w 必须已播种 (原图路径在 annotateBaseWeights
// 之后), 否则全部点会被当成 w=0 丢掉。
void LocalizationPipeline::buildStoreFromWorkingMap() {
    if (!m_store) return;
    if (!m_maintainer || !m_model || !m_model->aligned()) {
        m_store->buildFromCloud(m_map);
        return;
    }
    const float commit_min_w =
        m_maintainer_cfg.match_w_min > 0 ? static_cast<float>(m_maintainer_cfg.match_w_min) : 0.0f;
    CloudType::Ptr keep(new CloudType());
    const size_t n = m_model->size();
    keep->reserve(n);
    const auto& pts = m_model->points->points;
    size_t dropped = 0;
    for (size_t i = 0; i < n; ++i) {
        if (!mapPointMatchable(m_model->meta[i], commit_min_w, m_isolate_volatile)) {
            ++dropped;
            continue;
        }
        keep->push_back(pts[i]);
    }
    keep->width = static_cast<uint32_t>(keep->size());
    keep->height = 1;
    m_store->buildFromCloud(keep);
    std::cout << "[LocPipeline] store: " << keep->size() << " pts (" << dropped
              << " unconfirmed/eroded excluded, commit gate w>=" << commit_min_w << ")" << std::endl;
}

// use_map_keyframes=true: 注入的关键帧是原图的, 之前会话确认过的提交点 (kNovel 且已过门) 只在
// 工作图里 —— 补交进 provider。运行期它们不再走 commit sink (账本载入即 promoted), 不补就
// 永远不在目标里。
void LocalizationPipeline::replayConfirmedCommits() {
    if (!m_local_map || !m_maintainer || !m_model || !m_model->aligned()) return;
    const float commit_min_w =
        m_maintainer_cfg.match_w_min > 0 ? static_cast<float>(m_maintainer_cfg.match_w_min) : 0.0f;
    size_t n = 0;
    {
        std::lock_guard<std::mutex> lk(m_local_map_mu);
        const auto& pts = m_model->points->points;
        for (size_t i = 0; i < m_model->size(); ++i) {
            const VoxelMeta& m = m_model->meta[i];
            if ((m.flags & VoxelMeta::kNovel) == 0 || !mapPointMatchable(m, commit_min_w, m_isolate_volatile)) continue;
            m_local_map->upsertWorldPoint(pts[i], m.w, m_maintainer->voxelSize());
            ++n;
        }
    }
    if (n > 0)
        std::cout << "[LocPipeline] keyframe local map: " << n
                  << " confirmed commits from the working map replayed" << std::endl;
}

void LocalizationPipeline::submitMapUpdate(MapUpdateWorker::Job job) {
    // 跟踪线程调用: 只入队, 永不阻塞 (观测任务满了丢最旧, 结算任务不丢 —— 见 MapUpdateWorker)
    // S1b: 打上当前图代号。换图不进队列 (换图是一次性护栏: 清空队列 +
    // 等在途任务 + 原子换 model/store/provider), 但必须保证旧图代的任务
    // 不会在新图上执行。
    job.gen = m_map_gen.load();
    if (m_map_update) m_map_update->submit(std::move(job));
}

// 采集时给这一帧分配观测身份与计票单位 (2026-12-27, 任务书 4.1、4.2)。跟踪线程上按采集顺序调用,
// 每一帧都调用 —— 不管过没过写图门: 视角跟踪要按采集顺序看到每一个位姿。
obs_ledger::ObservationRef LocalizationPipeline::makeFrameObservation(const PoseStamped& pose, double stamp,
                                                                      bool trusted) {
    obs_ledger::ObservationRef o;
    o.id.map_generation = m_map_gen.load();
    o.id.session_id = m_obs_session;
    o.id.sensor_id = 0;
    o.id.scan_seq = ++m_scan_seq;
    o.stamp = stamp;
    // 视角号按连续局部运动生成; 重锚修正不算运动 (rebase 在修正生效处调用)。
    const uint32_t view = m_view_tracker.onScan(pose.rot, pose.trans);
    const std::pair<uint32_t, uint32_t> sd = m_unit_clock.onScan(stamp);
    o.unit = view_voting::unitFor(m_vote_unit, view, o.id.scan_seq, sd.first, stamp);
    o.trusted = trusted;
    return o;
}

// 世界系点云 -> 任务位姿的车体系 (关键帧结算用: 关键帧存的是世界系点云, 维护器的唯一入口要车体系)。
static CloudType::Ptr worldToBody(const PoseStamped& pose, const CloudType::Ptr& world) {
    if (!world || world->empty()) return world;
    if (!pose.trans.allFinite() || !pose.rot.allFinite()) return world;
    Eigen::Matrix4d ti = Eigen::Matrix4d::Identity();
    ti.block<3, 3>(0, 0) = pose.rot.transpose();
    ti.block<3, 1>(0, 3) = -pose.rot.transpose() * pose.trans;
    CloudType::Ptr body(new CloudType());
    pcl::transformPointCloud(*world, *body, ti);
    return body;
}

// 重锚观察窗内不提交长期修改 (任务书 4.2): 修正后的位姿还没被确认, 这段时间的受信观测不投递。
void LocalizationPipeline::submitObservationJob(MapUpdateWorker::Job job) {
    if (m_reanchor_rollback.valid) {
        ++m_window_dropped;
        return;
    }
    submitMapUpdate(std::move(job));
}

// 只在地图更新线程上执行 (MapUpdateWorker::run): 账本 (维护器) 的全部读写在这里串行。
void LocalizationPipeline::noteSubmitResult(obs_ledger::SubmitResult r, bool settled) {
    const int i = static_cast<int>(r);
    if (i >= 0 && i < 6) ++m_submit_cnt[i];
    if (settled && r == obs_ledger::SubmitResult::Accepted) ++m_settle_accepted;
}

void LocalizationPipeline::applyEligibilityChanges() {
    // 帧边界 (跟踪线程, 2026-12-27, P3; 任务书第 6 节: 升降级必须双向传播): 取走维护器在提交之后发布的
    // 资格变化 —— 升格的点进 provider, 降格的点从 provider 里删。建目标时的有效性过滤不等这里 (立即生效);
    // 写线程每次提交后交接同一批次的存储变化。
    if (!m_maintainer || !m_local_map) return;
    std::vector<EligibilityChange> changes;
    if (!m_maintainer->popEligibilityChanges(changes)) return;
    const uint64_t gen = m_map_gen.load();
    const double vox = m_maintainer->voxelSize();
    std::lock_guard<std::mutex> lk(m_local_map_mu);
    for (const EligibilityChange& c : changes) {
        if (c.map_generation != gen) continue;      // 旧图的通知: 不跨图发布
        if (c.matchable) {
            PointType p{};
            p.getVector3fMap() = c.point.cast<float>();
            p.getNormalVector3fMap() = c.normal;
            m_local_map->upsertWorldPoint(p, c.w, vox);
        } else
            m_local_map->removeWorldPoint(static_cast<float>(c.point.x()), static_cast<float>(c.point.y()),
                                          static_cast<float>(c.point.z()), vox);
    }
}

namespace {
constexpr double kBridgePi = 3.14159265358979323846;
constexpr double kBridgeFrozenRangeM = 30.0;    // 冻结稳定点集的范围 (传感器量程内)
constexpr double kBridgeWriteRadiusM = 10.0;    // 新写门: 机器人离冻结点集中心不超过它才授权 (位姿由它附近的稳定结构验证)
constexpr double kBridgeMotionFloorM = 0.3;     // 短窗运动一致: |匹配位移 − 预测位移| <= max(下限, 比例 × 预测位移)
constexpr double kBridgeMotionRel = 0.2;
constexpr double kBridgeMotionYawDeg = 5.0;
constexpr double kBridgeLogS = 5.0;             // [bridge] 日志节流 (阶段变化即时)
constexpr int kBridgeShadowVerifyEvery = 5;     // 旁算 (开关关) 时独立验证的频率: 每 5 帧一次, 其余帧沿用上次结论
constexpr int kBridgeShadowMaxFrozen = 5000;    // 旁算时冻结点集超过这个数就不验证 (只是诊断, 不值得在跟踪线程上建大树)
double bridgeYaw(const M3D& R) { return std::atan2(R(1, 0), R(0, 0)); }
double bridgeWrap(double a) {
    while (a > kBridgePi) a -= 2.0 * kBridgePi;
    while (a < -kBridgePi) a += 2.0 * kBridgePi;
    return a;
}
}  // namespace

void LocalizationPipeline::dropCachedTarget() {
    // 作废手里的匹配目标与在途 / 建好未交接的构建结果 (大变化区隔离时用, 2026-12-27, P4)。联合目标含按当前位姿注册的
    // 子图, 是自证的: 隔离 (清子图) 之后还用它, 下一帧的恢复匹配会直接对上它、原地重锁。下一帧按当前模式同步建一次
    // 纯底图目标 (逸出保护那条路径)。与 resetMapTrackingState 里对目标做的事相同, 不碰换图的那些状态。
    {
        std::lock_guard<std::mutex> lk(m_target_mu);
        m_target_ready = false;
        m_target_retry = false;
        if (m_target_req) m_target_building = false;
        m_target_req = false;
    }
    m_has_cached_target = false;
    m_cached_target_joint = false;
}

void LocalizationPipeline::resetBridgeState() {
    m_bridge.reset();
    m_raw_motion.reset();
    m_hidden_points.store(0);
    m_frozen_stable = stable_verify::FrozenStable{};
    advanceProbeSegment();
    {
        std::lock_guard<std::mutex> lk(m_bridge_diag_mu);
        m_bridge_last = bridge::Decision{};
        m_motion_result = {};
        m_bridge_stable = stable_verify::Result{};
    }
    m_bridge_last_write = false;
    m_bridge_motion_ok = true;
    m_bridge_forced_kf = false;
    m_bridge_probe_floor_ns.store(0);
    m_bridge_frozen_points.store(0);
    m_have_prev_out = false;
}

bool LocalizationPipeline::newWriteGateOk(const PoseStamped& out_pose) const {
    // 大变化区的新写门 (2026-12-27, P4; 任务书 5.2): 两个开关都开、机器人还在冻结点集的邻域 (位姿由它附近的
    // 稳定结构验证)、状态机给出候选授权 (独立验证通过 + 预算内 + 无禁写条件) 时为真。只开新写门不开桥接开关
    // 永远为假: 状态机在旁算, 它的决策不能改行为。
    return m_bridge_enabled && m_new_write_gate_enabled && m_bridge_last.candidate_write && !m_frozen_stable.empty() &&
           (out_pose.trans - m_frozen_stable.center).head<3>().norm() <= kBridgeWriteRadiusM;
}

double LocalizationPipeline::bridgeCredibleBar() const {
    // 大变化区 (2026-12-27, P4): 桥接开关打开时, base_credible_streak 退出仍是局部桥接回到可信跟踪的出口
    // (纯底图连续支撑 = 独立的全局支持确认), 但下限不低于进入准备的弱线: 否则 credible_fitness 配得比
    // degraded_fitness 低时, 底图分数落在两者之间, 状态机会被反复拉回。开关关着时与以前相同。
    return m_bridge_enabled ? std::max(m_monitor_cfg.credible_fitness, m_bridge.params().weak_fitness)
                            : m_monitor_cfg.credible_fitness;
}

bridge::Forbidden LocalizationPipeline::bridgeForbidden(bool corridor_weak_hold) const {
    // 原有禁写条件的唯一出处 (2026-12-27, P4): 状态机的事实与新写门的调用都用这一份, 不在两处各写一遍。
    bridge::Forbidden f;
    f.shadow = m_maintainer_cfg.shadow;
    f.rollback_window = m_reanchor_rollback.valid;
    f.elevator = m_elevator_2d_primary.load() || m_elevator_lock.load() ||
                 m_elevator_phase.load() != static_cast<int>(ElevatorHandoverPhase::Off);
    f.corridor_degenerate = corridor_weak_hold || m_slip_block.load() || m_body_fixed_block.load();
    f.lost = (m_status.load() == LOST);
    f.false_lock = m_hyp.ambiguous();
    return f;
}

void LocalizationPipeline::runBridge(const MatchResult& res, bool accepted, const CloudType::Ptr& scan_body,
                                     const PoseStamped& out_pose, double stamp, bool corridor_weak_hold) {
    // 每帧一次 (写图门之前, 跟踪线程; 2026-12-27, P4)。开关关着时只旁算: 除诊断成员外什么都不改, 也不做重活 ——
    // 冻结点集直接取手里的匹配目标 (不另建目标: 那要拿维护器的锁), 独立验证每 kBridgeShadowVerifyEvery 帧做一次。
    bridge::Facts fa;
    fa.stamp = stamp;
    fa.localized = (m_status.load() == LOCALIZED);
    fa.accepted = accepted;
    fa.on_joint_target = m_cached_target_joint;
    fa.fitness_joint = res.fitness;
    const auto probe = freshBaseSupport();
    if (probe.captured > 0 && probe.captured >= m_bridge_probe_floor_ns.load()) {
        fa.fitness_base = probe.before;
        fa.probe_id = static_cast<uint64_t>(probe.captured);
        fa.fitness_base_age_s = probe.age_s;
    }
    // 短窗运动一致性与来自可信锚点的累计复核分别计算。
    fa.motion_consistent = true;
    if (m_have_prev_out) {
        const Eigen::Vector2d actual = out_pose.trans.head<2>() - m_prev_out_pose.trans.head<2>();
        fa.step_m = actual.norm();
        const Eigen::Vector2d diff = actual - m_bridge_pred_step;
        const double tol = std::max(kBridgeMotionFloorM, kBridgeMotionRel * m_bridge_pred_step.norm());
        const double dyaw = bridgeWrap(bridgeWrap(bridgeYaw(out_pose.rot) - bridgeYaw(m_prev_out_pose.rot)) -
                                       m_bridge_pred_dyaw);
        fa.motion_consistent = diff.norm() <= tol && std::fabs(dyaw) <= kBridgeMotionYawDeg * kBridgePi / 180.0;
    }
    fa.forbidden = bridgeForbidden(corridor_weak_hold);
    const bridge::Stage before = m_bridge.stage();
    bridge::MotionCheck::Result raw;
    if (m_independent_motion) {
        const bool trusted = before == bridge::Stage::Trusted && !fa.on_joint_target &&
            !m_on_submap && accepted && fa.localized && !fa.forbidden.any() &&
            fa.motion_consistent && res.fitness >= m_bridge.params().weak_fitness;
        V3D bias = V3D::Zero();
        {
            std::lock_guard<std::mutex> lk(m_prior_mu);
            if (m_prior) bias = m_prior->gyroBias();
        }
        if (m_motion_cfg.up_body_valid)
            raw = m_raw_motion.evaluate(stamp, out_pose, m_motion_cfg.up_body, bias, trusted);
        if (!trusted) fa.motion_consistent = fa.motion_consistent && raw.consistent;
    }
    m_bridge_motion_ok = fa.motion_consistent;
    const bridge::Stage stage = m_bridge.beginFrame(fa);
    const bool entered = (before != stage);
    bool checked = false, verified = false;
    if (stage == bridge::Stage::Prepare || stage == bridge::Stage::LocalBridging) {
        if (before == bridge::Stage::Trusted) {
            // 刚进入准备 (隔离态只能经 onReanchored 回到可信跟踪, 所以进入准备之前一定是可信跟踪): 冻结进入变化区前
            // 的稳定点集 —— 直接用手里的匹配目标: 可信跟踪时它是纯底图目标, 带权重与学习锚通道, 与匹配用的同一份。
            // 只冻这一次: 空就是空 (验证不通过, 不授权), 不在变化区里重冻。
            m_bridge_forced_kf = false;
            m_bridge_probe_floor_ns.store(std::chrono::steady_clock::now().time_since_epoch().count());
            const std::vector<uint8_t>& anchor = m_cached_target_qual.anchor;
            const size_t n_anchor = m_cached_target && anchor.size() == m_cached_target->size()
                                        ? static_cast<size_t>(std::count(anchor.begin(), anchor.end(), 1u))
                                        : 0;
            if (!m_cached_target_joint) {
                auto points = m_cached_target;
                auto weights = m_cached_target_w;
                auto eligible = anchor;
                if (m_maintainer && points && m_cached_target_rev != m_maintainer->targetRevision()) {
                    // Recheck the snapshot against the live ledger before freezing. Never mutate matcher storage.
                    points.reset(new CloudType(*points));
                    std::vector<float> q;
                    if (!m_maintainer->keepMatchable(points, weights, q, eligible)) points.reset();
                }
                m_frozen_stable = stable_verify::freezeStablePoints(
                    points, &weights, &eligible, static_cast<float>(m_maintainer_cfg.persistency_anchor),
                    out_pose.trans, kBridgeFrozenRangeM);
            } else {
                // 手里的还是联合目标 (刚从准备回到可信跟踪、纯底图目标还没换回来): 它含子图, 不是“变化区前”的点集。
                // 不冻 —— 验证不通过、不授权, 桥接由两个计数器和预算兜底。
                m_frozen_stable = stable_verify::FrozenStable{};
            }
            m_bridge_frozen_points.store(static_cast<int>(m_frozen_stable.size()));
            std::cout << "[bridge] " << (m_bridge_enabled ? "" : "shadow ") << "frozen stable points: "
                      << m_frozen_stable.size() << " (target " << (m_cached_target ? m_cached_target->size() : 0)
                      << ", learning anchors " << n_anchor << ", source="
                      << (m_frozen_stable.empty() ? "none"
                                                  : (m_frozen_stable.from_learning_anchors ? "anchors" : "w>=anchor"))
                      << ") center=(" << out_pose.trans.x() << ", " << out_pose.trans.y() << ")" << std::endl;
        }
        // 独立验证: 开关打开时每帧做 (完整参数); 旁算每 kBridgeShadowVerifyEvery 帧 (阶段变化的那一帧也做) 做一次,
        // 用缩小的样本、不找周期 (只是诊断, 允许落后几帧), 冻结点集太大时干脆不做 —— 旁算不能在跟踪线程上付重活。
        ++m_bridge_verify_count;
        bool do_verify = entered || (m_bridge_verify_count % kBridgeShadowVerifyEvery == 0);
        if (m_bridge_enabled) do_verify = true;
        else if (do_verify && m_frozen_stable.size() > static_cast<size_t>(kBridgeShadowMaxFrozen)) do_verify = false;
        if (do_verify) {
            stable_verify::Result st;
            if (!m_frozen_stable.empty() && scan_body && !scan_body->empty()) {
                Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
                T.block<3, 3>(0, 0) = out_pose.rot;
                T.block<3, 1>(0, 3) = out_pose.trans;
                stable_verify::Params vp;     // 内点距离跟随匹配器的 inlier_dist (算“配上”的口径一致), 其余用模块默认
                vp.inlier_dist = m_matcher_cfg.inlier_dist > 0.0 ? m_matcher_cfg.inlier_dist : 0.3;
                if (!m_bridge_enabled) {      // 旁算: 固定小样本 (每帧最多 1 + 22 趟 × 300 点, 不找周期)
                    vp.max_points = 600;
                    vp.max_offset_points = 300;
                    vp.max_offset_points_cap = 300;
                    vp.max_alias_offsets = 0;
                }
                st = stable_verify::verifyStableStructure(m_frozen_stable, *scan_body, T, vp);
                ++m_bridge_verify_runs;
            }
            std::lock_guard<std::mutex> lk(m_bridge_diag_mu);
            m_bridge_stable = st;
        }
        checked = do_verify && m_bridge_stable.valid;
        verified = checked && m_bridge_stable.constrained;
    } else if (!m_frozen_stable.empty()) {
        m_frozen_stable = stable_verify::FrozenStable{};   // 回到可信跟踪 / 隔离: 点集清空
        m_bridge_frozen_points.store(0);
    }
    // 点集有来源证明 (学习锚) 时验证才能授权新写门 (任务书 5.2: 缺乏来源证明时禁止据此开新写门); 刷新预算不需要。
    const bridge::Decision& d = m_bridge.finishFrame(checked, verified, m_frozen_stable.from_learning_anchors);
    {
        std::lock_guard<std::mutex> lk(m_bridge_diag_mu);
        m_motion_result = raw;
        m_bridge_last = d;                     // 诊断线程读它, 加锁; 跟踪线程自己继续用 d
    }
    m_prev_out_pose = out_pose;
    m_have_prev_out = true;

    if (d.stage != before || stamp - m_bridge_last_log >= kBridgeLogS) {
        m_bridge_last_log = stamp;
        std::cout << "[bridge] " << (m_bridge_enabled ? "" : "shadow ")
                  << "stage=" << bridge::stageName(d.stage) << " reason=" << d.reason
                  << " fit=" << res.fitness << " base=" << fa.fitness_base
                  << " stable=" << (checked ? (verified ? 1 : 0) : -1)
                  << " eff=" << m_bridge_stable.effective << " cov=" << m_bridge_stable.coverage
                  << " sectors=" << m_bridge_stable.sectors << " nres=" << m_bridge_stable.normal_resultant
                  << " margin=" << m_bridge_stable.margin << " alias=" << m_bridge_stable.alias_count
                  << "/" << m_bridge_stable.alt_count
                  << " err=" << d.err_est_m << " unv=" << d.unverified_m << "m/" << d.unverified_s << "s"
                  << " local_bad=" << d.local_bad_s << " global_bad=" << d.global_bad_s
                  << " cand=" << (d.candidate_write ? 1 : 0)   // 状态机的候选授权, 不等于放行: 新写门开关、机器人位置、位姿稳定在写图门里再判
                  << " on_submap=" << m_on_submap << std::endl;
    }
    if (!m_bridge_enabled) return;     // 旁算: 以下什么都不改

    // 进入准备或局部桥接: 切到联合目标 (工作图 ∪ 子图)。准备阶段就切 —— 新货物不在底图目标里, 不切的话
    // “有效帧”永远凑不够; 准备阶段不写长期图 (写图门的 mode_ok 要求 !m_on_submap), 新点只进子图的临时层。
    if (d.prepare_joint && !m_on_submap &&
        m_session_map_enabled && m_status.load() != LOST) {
        m_on_submap = true;
        advanceProbeSegment();
        m_last_joint_target_req = -1.0e9;
        m_have_submap_anchor = false;
        std::cout << "[submap_state] OPEN->BRIDGING cause=bridge_controller(" << bridge::stageName(stage)
                  << ") pts=" << m_session_map.sizeCached() << std::endl;
    } else if (stage == bridge::Stage::Trusted && m_on_submap) {
        advanceProbeSegment();
        m_on_submap = false;
        m_have_submap_anchor = false;
        requestTargetBuild(out_pose, false);
        std::cout << "[submap_state] BRIDGING->OPEN cause=bridge_controller" << std::endl;
    }
    // 隔离 (d.isolate) 由下面的健康判定走既有的判丢路径 (清子图、LOST、重定位)。
}

void LocalizationPipeline::applyStoreBatches() {
    std::deque<StoreBatch> batches;
    {
        std::lock_guard<std::mutex> lk(m_store_delta_mu);
        batches.swap(m_store_batches);
    }
    if (!m_store) return;
    for (auto& b : batches) {
        if (b.erase && !b.erase->empty()) m_store->erase(b.erase);
        if (b.insert && !b.insert->empty()) m_store->insert(b.insert);
        if (m_matcher && m_matcher->usesStore()) m_cached_target_rev = b.target_rev;
    }
}

void LocalizationPipeline::onMapUpdateJob(MapUpdateWorker::Job& job) {
    if (!m_maintainer || m_maintainer_cfg.shadow) return;
    // S1b: 换图前投递的任务绝不能落到新图上 (两张图的体素格式/坐标系可能不同。
    // 实机症状: 切图后新图里混着上一张图的点)。
    if (job.gen != m_map_gen.load()) {
        ++m_stale_jobs;
        return;
    }
    switch (job.kind) {
        case MapUpdateWorker::Kind::Localized:
            if (job.obs.id.scan_seq != 0) {
                // 带观测身份 (流水线): 唯一入口, 台账保证同一扫描只记一次; 可信与否是采集时的结论。
                noteSubmitResult(m_maintainer->submitObservation(job.pose, job.obs, job.cloud, job.rays, &job.match),
                                 false);
            } else {
                noteSubmitResult(obs_ledger::SubmitResult::VoidUntrusted, false);
            }
            break;
        case MapUpdateWorker::Kind::Merge:
            if (job.obs.id.scan_seq != 0) {
                // 结算: 带着关键帧采集时的身份、单位与准入结论。实时写入已经记过的是重复;
                // 被队列丢弃过、采集时受信的才补交一次; 采集时没过写图门的不入账 (任务书 4.2)。
                // 关键帧的点云是世界系的, 唯一入口要的是任务位姿的车体系 (与实时任务一致)。
                noteSubmitResult(m_maintainer->submitObservation(job.pose, job.obs, worldToBody(job.pose, job.cloud),
                                                                job.rays, nullptr),
                                 true);
            } else {
                noteSubmitResult(obs_ledger::SubmitResult::VoidUntrusted, true);
            }
            break;
        case MapUpdateWorker::Kind::Lifelong: {
            // lifelong: 用叠加层 (环境变化) 刷新全局重定位器, 避免重定位失效。
            // 重定位器实现如果覆盖了 updateEnvironment, 须自己保证与 localizeTopK (跟踪线程) 的
            // 并发安全 (现用的 fpfh_ransac 没有实现它, 是空操作)。
            // 不能只比较点数: 等量替换或清空时点数不变, 但几何已经变了 (2026-12-25 问题 15)。
            // 2026-12-27: 升过又退出匹配资格的点不交给重定位器 (任务书第 6 节: 尚未更新的重定位库不得继续作为
            // 独立证据); 降格不改变点集版本, 所以匹配目标版本变了也要刷新。
            const CloudType::Ptr ov = m_maintainer->snapshotRelocEnvironment();
            const uint64_t overlay_rev = m_maintainer->revision();
            const uint64_t tgt_rev = m_maintainer->targetRevision();
            if (overlay_rev != m_last_overlay_rev || tgt_rev != m_last_target_rev) {
                m_last_overlay_rev = overlay_rev;
                m_last_target_rev = tgt_rev;
                if (m_relocalizer) {
                    // 清空也要通知: 传空云让支持环境更新的实现丢弃旧几何。
                    m_relocalizer->updateEnvironment(ov ? ov : CloudType::Ptr(new CloudType()));
                }
            }
            break;
        }
    }
    // Keep each erase/insert pair in submission order, including frames between Lifelong jobs.
    StoreBatch batch;
    m_maintainer->popOverlayDelta(batch.insert);
    m_maintainer->popOverlayErase(batch.erase);
    batch.target_rev = m_maintainer->targetRevision();
    {
        std::lock_guard<std::mutex> lk(m_store_delta_mu);
        if (job.gen != m_map_gen.load()) return;
        // 仅元数据改变时也要推进消费水位，不能让空批次盖住待处理的增删。
        if (!batch.insert && !batch.erase && !m_store_batches.empty())
            m_store_batches.back().target_rev = batch.target_rev;
        else
            m_store_batches.push_back(std::move(batch));
    }
}
// ★后台建目标: 裁剪工作图 (provider 只读; 账本有锁) + 建新匹配器实例。
// 跟踪线程继续用旧目标 (裁剪半径 60m, 重建半径 15m, 余量充足), 建好后帧边界切换。
void LocalizationPipeline::targetBuildWorker() {
#if defined(__linux__)
    // 建目标是维护任务, 跟踪线程是实时路径。降优先级 (nice +10, CFS 权重约 1/10): 两者抢 CPU 时让路,
    // 机器空闲时全速。它起的 OpenMP 工作线程继承这个 nice。实测实车行驶中 CPU 空闲只有 ~18%,
    // 后台重建 (9 万点协方差, 4 线程约 0.8s CPU) 不该和求解器平分核。
    setpriority(PRIO_PROCESS, 0, 10);
#endif
    std::unique_lock<std::mutex> lk(m_target_mu);
    for (;;) {
        m_target_cv.wait(lk, [this] { return m_target_stop || m_target_req; });
        if (m_target_stop) break;
        m_target_req = false;
        const PoseStamped center = m_target_req_center;
        const uint64_t gen = m_map_gen.load();
        const uint64_t rev = m_target_req_rev;
        const uint64_t req_epoch = m_target_req_epoch;
        const bool joint = m_target_req_joint;
        lk.unlock();

        const auto t0 = std::chrono::steady_clock::now();
        auto el = [&t0]() { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(); };
        double t_crop = 0.0, t_new = 0.0, t_set = 0.0;
        // 桥接联合目标 (底图∪子图) 也在这里建, 跟踪线程只做帧边界切换 (2026-11-29)。
        std::vector<float> target_w;
        TargetQual target_qual;
        uint64_t joint_epoch = req_epoch;
        CloudType::Ptr target = joint ? buildJointTarget(center, &joint_epoch)
                                      : buildAnchoredTarget(center, &target_w, &target_qual);
        t_crop = el();
        std::unique_ptr<IScanMatcher> fresh;
        const bool valid = target && !target->empty();
        if (valid) {
            fresh = LocalizationFactory::createMatcher(m_matcher_name);
            fresh->configure(m_matcher_cfg);
            t_new = el();
            // buildAnchoredTarget 的返回值 = 局部地图提供者按 local_map.voxel_resolution 降采样过的裁剪, 再经
            // 维护器的有效性过滤 (只剔除)。只有 keyframe_submap 的 getLocalMap 保证降采样 (其它提供者不保证),
            // 且分辨率与配准器一致时, 才告诉配准器别再降采样一遍。
            applyTargetToMatcher(*fresh, target, target_w, target_qual);   // 点 + w + 旁算通道一起交 (可空)
            t_set = el();
        }
        const double ms = el();
        static double acc_crop = 0, acc_new = 0, acc_set = 0, acc_ms = 0;   // 日志节流: 对已打印的构建取平均
        static int acc_n = 0;
        acc_crop += t_crop; acc_new += t_new - t_crop; acc_set += t_set - t_new; acc_ms += ms; ++acc_n;

        lk.lock();
        if (gen != m_map_gen.load()) {
            m_target_building = m_target_retry;
            m_target_req = m_target_retry;
            m_target_retry = false;
            continue;
        }
        m_matcher_spare = std::move(fresh);
        m_spare_target = target;
        m_spare_target_w = std::move(target_w);   // 与 target 同 index (可空)
        m_spare_target_qual = std::move(target_qual);
        m_spare_center = center;
        // 裁剪之后发生的提交尚未进入这份目标，不能用建成时的版本冒充。
        m_spare_rev = rev;
        m_spare_valid = valid;
        m_spare_joint = joint;
        m_spare_epoch = joint ? joint_epoch : req_epoch;
        // 空裁剪没有匹配器。沿用同图的有效目标，不能用空 spare 替换它。
        m_target_ready = valid;
        m_target_building = m_target_retry;
        lk.unlock();
        static int log_n = 0;
        if (++log_n % 5 == 1) {
            size_t cov_hits = 0, cov_miss = 0, cov_redo = 0, cov_entries = 0;
            GicpMatcher::targetCovReuseStats(cov_hits, cov_miss, cov_redo, cov_entries);
            std::ostringstream os;
            os << "[target] background build: pts=" << (target ? target->size() : 0) << " ms=" << ms
               << " joint=" << (joint ? 1 : 0)
               << " valid=" << (valid ? 1 : 0)
               << " cov_reuse=" << (cov_hits + cov_miss > 0 ? 100.0 * (cov_hits - cov_redo) / (cov_hits + cov_miss) : 0.0)
               << "% (redo=" << cov_redo << " new=" << cov_miss << " cache=" << cov_entries << ")"
               << " | 分步均值(裁剪/建实例/setTarget): " << acc_crop / acc_n << "/" << acc_new / acc_n << "/" << acc_set / acc_n
               << " of " << acc_ms / acc_n << " ms over " << acc_n << " builds";   // 整行一次输出: 多线程下逐段 << 会和别的线程交错
            std::cout << os.str() << std::endl;
            acc_crop = acc_new = acc_set = acc_ms = 0.0;
            acc_n = 0;
        }
        lk.lock();
        if (m_target_retry) {
            m_target_retry = false;
            m_target_building = true;
            m_target_req = true;   // 建完立刻按最新请求再建一次
        }
    }
}

// 请求后台建一帧目标 (joint=true -> 底图∪子图, 否则底图)。已有请求/已建好在等切换时
// 直接跳过; 绝不在调用线程上建 (跟踪线程只做帧边界 swap)。
void LocalizationPipeline::requestTargetBuild(const PoseStamped& center, bool joint) {
    std::lock_guard<std::mutex> lk(m_target_mu);
    if (m_target_building) {
        // 正在建: 记下最新请求, worker 完成当前这份后立刻再建,
        // 不让旧联合目标在修正后继续拖位姿/子图.
        m_target_retry = true;
        m_target_req_center = center;
        m_target_req_joint = joint;
        m_target_req_epoch = m_submap_epoch.load();
        m_target_req_rev = m_maintainer ? m_maintainer->targetRevision() : 0;
        return;
    }
    if (m_target_ready) m_target_ready = false;   // 旧 spare 作废, 直接按最新请求重建
    m_target_req_center = center;
    m_target_req_rev = m_maintainer ? m_maintainer->targetRevision() : 0;
    m_target_req_joint = joint;
    m_target_req_epoch = m_submap_epoch.load();
    m_target_req = true;
    m_target_building = true;
    m_target_cv.notify_all();
}

void LocalizationPipeline::bumpSubmapEpoch() {
    ++m_submap_epoch;
    m_last_joint_target_req = -1.0e9;   // 下一帧尽快请求新联合目标
}

std::string LocalizationPipeline::describe() const {
    return "relocalizer=" + m_relocalizer_name +
           " motion_prior=" + m_prior_name +
           " local_map=" + m_local_map_name +
           " matcher=" + m_matcher_name +
           " monitor=" + m_monitor_name +
           " map_maintainer=" + m_maintainer_name +
           " pose_fusion=" + m_fusion_name +
           " odom_mode=" + (m_odom_fuse ? std::string("fuse") : std::string("none")) +
           " accept_mode=" + std::to_string(m_accept_cfg.mode);
}

namespace {
double scanWallNow() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
constexpr double kScanTimeout = 1.0;  // 与 ROS 高频位姿的新鲜度上限一致
}

bool LocalizationPipeline::scanTimedOutLocked() const {
    if (m_scan_stamp < 0.) return false;
    const double latest = std::max(m_imu_stamp.load(), m_wheel_stamp.load());
    return latest - m_scan_stamp > kScanTimeout || scanWallNow() - m_scan_wall > kScanTimeout;
}

bool LocalizationPipeline::scanExpiredLocked() const {
    return m_recovery_needed > 0 || scanTimedOutLocked();
}

void LocalizationPipeline::updateSnapshotLocked(double stamp, double wall, bool confirmed) {
    std::lock_guard<std::mutex> lk(m_snapshot_mu);
    if (stamp >= 0.) {
        // 仅有效扫描续期。断流后要求连续两次有效定位，避免单帧误匹配解除告警。
        if (scanTimedOutLocked() || (m_scan_stamp >= 0. && stamp - m_scan_stamp > kScanTimeout))
            m_recovery_needed = 2;
        m_scan_stamp = stamp;
        m_scan_wall = wall;
        if (m_recovery_needed > 0)
            m_recovery_needed = confirmed && !scanTimedOutLocked() ? m_recovery_needed - 1 : 2;
    } else if (m_recovery_needed > 0) {
        m_recovery_needed = 2;
    }
    m_snapshot_pose = m_pose;
    m_snapshot_from_2d = m_snapshot_2d_fresh;
    m_snapshot_abs_time = m_abs_time;
    m_snapshot_match = m_last_match;
    m_snapshot_cov = m_last_match.cov;
    // ★桥接态显示对工作图本体的支撑 (2026-11-26 实机: 桥接后联合目标 fitness 0.93
    //   而只对底图的评分只有 0.156 —— 位姿相对真实地图已错, 界面却显示"定位正常")。
    //   子图只补目标, 不参与判据: 对外报的匹配度 = 对真实地图的匹配度。
    const auto support = freshBaseSupport();
    m_snapshot_joint = m_cached_target_joint;
    m_snapshot_bridge = m_on_submap;
    m_snapshot_target_points = m_has_cached_target && m_cached_target ? m_cached_target->size() : 0;
    m_snapshot_confidence =
        m_elevator_2d_primary.load()
            ? (m_snapshot_2d_fresh ? 0.95 : 0.0)
            : ((m_on_submap || m_cached_target_joint)
                ? (std::max(0., support.before))
                : m_last_match.fitness);
    m_snapshot_valid = m_initialized.load() && (!m_elevator_2d_primary.load() || m_snapshot_2d_fresh);
}

void LocalizationPipeline::planarizePose(PoseStamped& p) const {
    // 2D 主模式: 位姿由 2D 位姿 + 地图地面给, 3D 只做影子; 不在这里锁 3D 姿态/高度.
    if (m_elevator_2d_primary.load(std::memory_order_relaxed)) return;
    // 地面机器人: body(雷达)->map 只允许 yaw 变化, roll/pitch 固定为安装姿态, z 固定为安装高度.
    // 竖直墙 + 无地面点地图 => z/roll/pitch 弱观测; 漂 5deg 就足以让 10m 外墙面点错开 ~0.9m.
    const bool elev_lock = m_elevator_lock.load(std::memory_order_relaxed) &&
                            !m_elevator_2d_primary.load(std::memory_order_relaxed);
    if ((!m_fix_planar && !elev_lock) || !m_base_r_valid) return;
    // 电梯里 2D 位姿只解 x/y/yaw: 保持进梯瞬间的 roll/pitch (含安装角/匹配残差) 和 z.
    // 不把姿态强行锁到标称安装角 —— 现场安装角可能有误差.
    if (elev_lock) {
        M3D hold_rot;
        {
            std::lock_guard<std::mutex> lk(m_elevator_mu);
            hold_rot = m_elevator_rot;
        }
        lockPoseToAttitude(p, hold_rot, m_elevator_z.load(std::memory_order_relaxed));
        return;
    }
    const M3D R_base = p.rot * m_base_r.transpose();      // base_footprint -> map
    const double yaw = std::atan2(R_base(1, 0), R_base(0, 0));
    // roll/pitch: 水平 + 安装角; 只有"不锁 且 倾斜带进输出"时才加上 (慢估计的) 地图倾斜 (见 updateMapTilt)。
    // 只改猜测的模式 (m_tilt_output=false) 下这里始终是水平 —— 输出与原来完全相同。
    const M3D R_level = Eigen::AngleAxisd(yaw, V3D::UnitZ()).toRotationMatrix() * m_base_r;
    p.rot = (m_lock_roll_pitch || !m_tilt_output) ? R_level : m_map_tilt * R_level;
    if (m_fixed_z > 0.0) p.trans.z() = m_fixed_z;
}

void LocalizationPipeline::setElevatorActive(bool on) {
    // 方案开关 (localization.elevator.mode, 开机读一次):
    //   amcl / none  -> 之前的行为: 3D 主导, 进梯锁 z/roll/pitch, AMCL 只作为绝对约束.
    //   amcl_primary -> 2D 主模式 (方案 B): 电梯期间 2D 主输出, 3D 只跑影子; 不锁 z.
    // 2D 位姿来源是 AMCL 经 /absolute_pose 进来; absolute.enabled=false 时没有源,
    // 退回之前的行为 (否则会一直停在 INIT).
    if (on && elevator2dIsPrimary(m_elevator_mode) && !m_abs_cfg.enabled) {
        std::cerr << "[LocPipeline] elevator.mode=amcl_primary but localization.absolute.enabled=false:"
                     " no 2D poses; falling back to amcl (previous behavior)" << std::endl;
    }
    // 这个函数跑在 ROS 回调线程, 不持 m_state_mu. 2026-12-26 (评审 I-1/I-2): 它只登记"最近一次
    // 请求", 相位 / 计时起点 / 大修正确认器全部由 worker 在帧边界推进 (单写者).
    // 以前在这里直接写 ExitPending: 关闭落在一帧中间 (匹配进行到一半) 时, worker 读到 ExitPending
    // 却还拿着上一次的计时起点 (或初值 -1), 立刻判"超时降级"并释放电梯锁 —— 假的交接超时,
    // 出舱门那一截 z/roll/pitch 失去保护, 正是 E01 要防的; 确认器也在这个线程 reset(), 与 worker
    // 的 update() 数据竞争. 请求最多晚一帧 (<=100ms) 生效, ROS 侧这段时间仍按 Active 提供 2D.
    m_elevator_req_open.store(on);
    m_elevator_req_pending.store(true);
    m_elevator_active.store(on);   // 诊断: 应用层最新状态
}

int LocalizationPipeline::elevatorPhase() const {
    return m_elevator_phase.load();
}

ElevatorDiag LocalizationPipeline::elevatorDiag() const {
    ElevatorDiag d;
    d.phase = m_elevator_phase.load();
    d.handover_good = m_handover_good.load();
    d.handover_result = m_handover_result.load();
    d.primary = m_elevator_2d_primary.load();
    d.abs_recv = m_abs_recv_n.load();
    d.abs_gate = m_abs_gate_n.load();
    d.abs_applied = m_abs_apply_n.load();
    d.abs_stale_dropped = m_abs_stale_n.load();
    return d;
}

void LocalizationPipeline::applyElevatorRequestOnFrame(double frame_time) {
    if (!m_elevator_req_pending.exchange(false)) return;
    const int phase = m_elevator_phase.load();
    if (m_elevator_req_open.load()) {
        const bool fresh_session = phase == static_cast<int>(ElevatorHandoverPhase::Off);
        if (fresh_session) {
            // 新的一轮乘梯: 2D 主输出要等 2D 就绪 (E10 启动等待环: 旧实现一打开就切主输出并回
            // INIT, 而 ROS 播种又要等开门后发布的位姿, 双方互相等). 交接中重新发 1 则不中断.
            m_elevator_2d_primary.store(false);
            m_elevator_2d_last_t = -1.0;
        }
        std::cout << "[elevator] set active=1 mode="
                  << elevator2dModeName(elevatorPrimaryCfg() ? Elevator2dMode::AmclPrimary
                                                             : m_elevator_mode)
                  << (fresh_session ? "" : " (resume)") << std::endl;
        m_handover_good = 0;
        m_handover_result = 0;
        m_abs_big_tracker.reset();   // 只在 worker 线程复位 (与 update() 同线程)
        m_elevator_phase.store(static_cast<int>(ElevatorHandoverPhase::Active));
        return;
    }
    std::cout << "[elevator] set active=0" << std::endl;
    if (phase != static_cast<int>(ElevatorHandoverPhase::Active)) {
        return;   // 没有进行中的电梯流程 (或已在交接): 无事可做
    }
    if (elevatorPrimaryCfg() && !m_elevator_2d_primary.load()) {
        // 2D 从未就绪就收到关闭: 没有主输出可以交接, 直接结束电梯流程.
        m_elevator_phase.store(static_cast<int>(ElevatorHandoverPhase::Off));
        m_handover_good = 0;
        m_handover_result = 0;
        std::cout << "[elevator] close before 2D ready -> off" << std::endl;
        return;
    }
    // 请求退出 (2026-12-25 E01): 不结束电梯流程, 进入 ExitPending 等核心确认 3D 接管; 计时起点
    // 就是这一帧 (帧时间域, 与墙钟无关), 接管确认 / 超时由后续帧推进 (见 evaluateHandover*).
    m_elevator_phase.store(static_cast<int>(ElevatorHandoverPhase::ExitPending));
    m_elevator_exit_t = frame_time;
    m_handover_good = 0;
    m_handover_result = 0;
    std::cout << "[elevator] exit requested -> wait 3D handover (timeout "
              << m_elevator_handover_cfg.handover_timeout << "s"
              << (m_elevator_2d_primary.load() ? ", 2D primary" : "") << ")" << std::endl;
}

void LocalizationPipeline::updateElevatorPhaseOnFrame(double frame_time) {
    applyElevatorRequestOnFrame(frame_time);
    const int phase = m_elevator_phase.load();
    const bool in_flow = phase == static_cast<int>(ElevatorHandoverPhase::Active) ||
                         phase == static_cast<int>(ElevatorHandoverPhase::ExitPending);
    // 电梯锁 (2026-12-09): 应用层 lift_type=1 的上升沿记下当前雷达 z; 下降沿解除.
    // 已初始化才记, 避免用默认 0 当保持值.
    // 2026-12-25 (E01): 应用层报关闭后锁保持到交接结束 (ExitPending 期间 3D 可能还弱),
    // 原来下一帧就释放, 出舱门那一段 z/roll/pitch 又开始漂.
    if (in_flow && m_status == LOCALIZED &&
        !m_elevator_2d_primary.load(std::memory_order_relaxed) &&
        !m_elevator_lock.load(std::memory_order_relaxed)) {
        m_elevator_z.store(m_pose.trans.z(), std::memory_order_relaxed);
        {
            std::lock_guard<std::mutex> lk(m_elevator_mu);
            m_elevator_rot = m_pose.rot;
        }
        m_elevator_lock.store(true, std::memory_order_relaxed);
        std::cout << "[elevator] lock captured z=" << m_pose.trans.z()
                  << " roll=" << std::atan2(m_pose.rot(2, 1), m_pose.rot(2, 2)) * 57.2957795
                  << " pitch=" << std::asin(std::max(-1.0, std::min(1.0, -m_pose.rot(2, 0)))) * 57.2957795
                  << std::endl;
    } else if (!in_flow && m_elevator_lock.load(std::memory_order_relaxed)) {
        m_elevator_lock.store(false, std::memory_order_relaxed);
        std::cout << "[elevator] lock released" << std::endl;
    }
}

void LocalizationPipeline::evaluateHandoverNonPrimary(const MatchResult& res, bool accepted,
                                                      const PoseStamped& two_d, bool have_2d,
                                                      double frame_time) {
    ElevatorHandoverInput in;
    in.threed_good = res.converged && accepted && res.fitness >= m_global_cfg.relocation_fitness;
    in.have_2d = have_2d;
    if (have_2d) {
        in.dxy = (res.pose.trans - two_d.trans).head<2>().norm();
        const M3D dR = res.pose.rot * two_d.rot.transpose();
        const double c = std::max(-1.0, std::min(1.0, (dR.trace() - 1.0) * 0.5));
        in.dyaw_deg = std::acos(c) * 57.2957795;
    }
    int good = m_handover_good.load();
    const ElevatorHandoverOutcome out =
        elevatorHandoverStep(good, frame_time - m_elevator_exit_t, in, m_elevator_handover_cfg);
    m_handover_good.store(good);
    if (out == ElevatorHandoverOutcome::kNone) return;
    m_elevator_phase.store(static_cast<int>(ElevatorHandoverPhase::Off));
    m_handover_result.store(static_cast<int>(out));
    const bool was_lock = m_elevator_lock.exchange(false);
    if (out == ElevatorHandoverOutcome::kTakenOver) {
        std::cout << "[elevator] 3D handover ok fitness=" << res.fitness
                  << " inl=" << res.inliers << (was_lock ? " (lock released)" : "") << std::endl;
    } else {
        // 超时: 不是接管成功. 电梯窗口结束 -> 2D 观测按常规门控 (普通区域忽略), 3D 仍弱就由
        // 健康判定如实降级 (LOST -> 重定位).
        std::cout << "[elevator] handover timeout (" << m_elevator_handover_cfg.handover_timeout
                  << "s, 3D not stable): 2D elevator window closed, degrade by 3D health"
                  << (was_lock ? " (lock released)" : "") << std::endl;
        diag::log('W', "LocPipeline", "elevator handover timeout: 3D not stable, 2D window closed");
    }
}

void LocalizationPipeline::exitElevatorPrimary(const char* reason, double frame_time) {
    m_elevator_2d_primary.store(false);
    m_elevator_phase.store(static_cast<int>(ElevatorHandoverPhase::Off));
    m_handover_good = 0;
    m_elevator_lock.store(false, std::memory_order_relaxed);
    // 先验/融合从最后输出位姿重新起算; 之后走常规 3D 捕获 (INIT -> LOCALIZED) 或 LOST -> 重定位.
    adoptPoseRelock(m_pose, reason);
    m_status = INIT;
    std::cout << "[elevator] 2D primary exit (" << reason << ") at t=" << frame_time
              << " -> 3D recapture" << std::endl;
    diag::log('I', "LocPipeline", std::string("elevator 2d primary exit: ") + reason);
}

bool LocalizationPipeline::elevator2dLidarPose(double frame_time, PoseStamped& out) const {
    if (!m_2d_valid.load() || !m_base_r_valid) return false;
    PoseStamped b;
    std::uint64_t pose_gen = 0;
    {
        std::lock_guard<std::mutex> lk(m_2d_mu);
        b = m_2d_pose;
        pose_gen = m_2d_map_gen;
    }
    if (pose_gen != m_map_gen.load()) return false;   // 旧地图代次的 2D 缓存不得使用
    if (!(b.time > 0.0 && std::fabs(frame_time - b.time) < m_abs_cfg.window)) return false;
    if (!std::isfinite(b.trans.x()) || !std::isfinite(b.trans.y()) ||
        !std::isfinite(b.rot(1, 0))) {
        return false;
    }
    // onAbsolute 收到的是已经换算到核心体系 (map<-lidar/imu) 的位姿，不是 base 位姿。
    // 先还原 base 足迹，再用平面化的 base->lidar 变换重建输出，绝不二次叠加安装外参。
    const M3D R_obs_base = b.rot * m_base_r.transpose();
    const double yaw = std::atan2(R_obs_base(1, 0), R_obs_base(0, 0));
    const M3D R_base = Eigen::AngleAxisd(yaw, V3D::UnitZ()).toRotationMatrix();
    const V3D base_pos = b.trans - R_obs_base * m_mount_t;
    double gz = 0.0;
    if (!m_planar.groundZAt(base_pos.x(), base_pos.y(), gz)) {
        // 没有地面模型: 用当前位姿反推 base 高度, 至少不产生跳变
        gz = m_pose.trans.z() - (R_base * m_mount_t).z();
    }
    out = b;
    out.rot = R_base * m_base_r;
    out.trans = V3D(base_pos.x(), base_pos.y(), gz) + R_base * m_mount_t;
    out.time = frame_time;
    return true;
}

void LocalizationPipeline::updateMapTilt(const PoseStamped& match, const Eigen::Matrix2d& tilt_cov) {
    if (m_lock_roll_pitch || !m_fix_planar || !m_base_r_valid) return;
    // 本帧匹配姿态相对"水平 + 安装角"姿态的旋转 (地图系旋转向量): 绕水平轴的两个分量是倾斜,
    // 绕 z 的分量是偏航修正 (走原有的偏航路径, 不进这里)。
    const M3D R_base = match.rot * m_base_r.transpose();
    const double yaw = std::atan2(R_base(1, 0), R_base(0, 0));
    const M3D level = Eigen::AngleAxisd(yaw, V3D::UnitZ()).toRotationMatrix() * m_base_r;
    const Eigen::AngleAxisd aa(match.rot * level.transpose());
    const V3D v = aa.axis() * aa.angle();
    const double lim = 15.0 * M_PI / 180.0;               // 合理性上限: 倾斜 > 15° 只可能是匹配错了
    const double vx = std::max(-lim, std::min(lim, v.x()));
    const double vy = std::max(-lim, std::min(lim, v.y()));
    // 每帧测量按它自己的信息量定权 (精度加权融合): K = I (I0 + I)⁻¹。
    // I = tilt_cov⁻¹ (求解器 Hessian 给的, 这帧几何决定); I0 = 当前估计的等效精度 1/σ0²。
    // 实测 (真实数据回放): 行驶帧 σ 0.07~0.13° -> K 0.06~0.3; 停靠帧 σ 1.9~2.1° -> K < 0.002。引擎没给协方差 -> 不学。
    Eigen::Matrix2d K = Eigen::Matrix2d::Zero();
    m_tilt_frame_sigma = -1.0;
    if (tilt_cov(0, 0) > 0.0) {
        // 2x2 对称正定阵求逆 (伴随矩阵 / 行列式), 不依赖分解头文件
        const double det = tilt_cov(0, 0) * tilt_cov(1, 1) - tilt_cov(0, 1) * tilt_cov(1, 0);
        if (det > 0.0) {
            Eigen::Matrix2d I;
            I << tilt_cov(1, 1), -tilt_cov(0, 1), -tilt_cov(1, 0), tilt_cov(0, 0);
            I /= det;
            const double s0 = std::max(1e-6, m_tilt_sigma_deg) * M_PI / 180.0;
            const Eigen::Matrix2d I0 = Eigen::Matrix2d::Identity() / (s0 * s0);
            K = I * (I0 + I).inverse();
            m_tilt_frame_sigma = std::sqrt(tilt_cov(0, 0) + tilt_cov(1, 1));
        }
    }
    if (!K.allFinite()) K.setZero();
    const Eigen::Vector2d z(vx, vy);
    const Eigen::Vector2d x0(m_tilt_vec.x(), m_tilt_vec.y());
    const Eigen::Vector2d x1 = x0 + K * (z - x0);
    m_tilt_vec.x() = x1.x();
    m_tilt_vec.y() = x1.y();
    const double ang = std::hypot(m_tilt_vec.x(), m_tilt_vec.y());
    m_map_tilt = (ang > 1e-9)
        ? Eigen::AngleAxisd(ang, V3D(m_tilt_vec.x(), m_tilt_vec.y(), 0.0) / ang).toRotationMatrix()
        : M3D::Identity();
}

void LocalizationPipeline::setMountExtrinsic(const Eigen::Matrix3d& r_base_lidar,
                                             const Eigen::Matrix3d& r_il,
                                             const Eigen::Vector3d& t_il,
                                             const Eigen::Vector3d& t_base_lidar) {
    // 安装外参只有一个来源 (URDF/TF/启动参数, 由 ROS 层解析). 这里统一落到:
    //   1) 扫描 lidar->imu 变换
    //   2) 偏航轴 up_body (slam_types.h: upBodyFromMount) —— fusion 与 motion_prior 共用
    //   3) 杆臂 lever_arm (slam_types.h: leverArmSensorFrame) —— 原地自转轨道项
    // 任何一处都不允许假设"雷达正装"。
    // T_base_imu = T_base_lidar * inverse(T_imu_lidar)。点云转到 IMU 系后，
    // 传播、裁剪、配准和姿态锁定必须全部使用这一原点和轴向。
    const M3D r_base_imu = r_base_lidar * r_il.transpose();
    const V3D t_base_imu = t_base_lidar - r_base_imu * t_il;
    const V3D up = upBodyFromMount(r_base_imu);
    // 杆臂从**自转中心**量起 (2026-11-23), 默认即 base 原点. 若底盘实际绕轮轴中点自转而
    // base 原点不在其上, 从原点量起会让轨道项每帧差 |偏移| × 帧内转角 (二阶量).
    // 偏移是标定值 (localization.rotation_center), 必须用机器人自转的数据标: 手动推的
    // 轨迹瞬心随手法漂移 (手动 bag 拟合出"后方 0.13m", 未采信, 见 yaml 注释).
    const V3D lever = leverArmSensorFrame(
        r_base_imu, t_base_imu - V3D(m_rot_center.x(), m_rot_center.y(), 0.0));
    m_quality.setMount(lever, r_base_imu, up);
    {
        std::lock_guard<std::mutex> lk(m_prior_mu);
        m_motion_cfg.up_body = up;
        m_motion_cfg.up_body_valid = true;
        m_motion_cfg.lever_arm = lever;
        m_motion_cfg.lever_valid = true;
        m_motion_cfg.r_base_lidar = r_base_imu;
        if (m_prior) m_prior->configure(m_motion_cfg);
    }
    {
        std::lock_guard<std::mutex> lk(m_fusion_mu);
        m_fusion_cfg.up_body = up;
        m_fusion_cfg.up_body_valid = true;
        m_fusion_cfg.lever_arm = lever;
        m_fusion_cfg.lever_valid = true;
        m_fusion_cfg.r_base_lidar = r_base_imu;
        if (m_fusion) m_fusion->configure(m_fusion_cfg);
    }
    m_lidar_to_imu.setIdentity();
    m_lidar_to_imu.block<3, 3>(0, 0) = r_il.cast<float>();
    m_lidar_to_imu.block<3, 1>(0, 3) = t_il.cast<float>();
    m_lidar_to_imu_valid = true;
    // 高度带裁剪的坐标系同样来自安装外参 (imu->base_footprint, 旋转+平移), 与位姿 z 解耦.
    // 平移项 = IMU 安装高度, 裁剪面才落在真实的离地 0.15m 而不是 0.99m.
    m_matcher_cfg.crop_r = r_base_imu;
    m_matcher_cfg.crop_t = t_base_imu;
    m_matcher_cfg.crop_r_valid = true;
    if (m_matcher) m_matcher->configure(m_matcher_cfg);
    if (m_global_matcher) m_global_matcher->configure(m_matcher_cfg);
    if (m_matcher_aux) m_matcher_aux->configure(m_matcher_cfg);
    {
        std::lock_guard<std::mutex> lk(m_target_mu);
        m_matcher_spare.reset();   // 配置变了, 在建的/建好的 spare 作废
        m_spare_target.reset();
        m_target_ready = false;
    }
    // 全局重定位描述子也要用同一个"水平系": 本机内部系是俯装的, ScanContext 只对
    // 绕 z 的旋转不变, 不转平的话同地点描述子也对不上(实测 best_d 0.77 > 阈值 0.4).
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            m_global_cfg.sc_level_r[r * 3 + c] = r_base_imu(r, c);
    if (m_relocalizer) m_relocalizer->configure(m_global_cfg);
    m_base_r = r_base_imu;
    m_base_r_valid = true;
    m_mount_t = t_base_imu;
    // ground_plane 的输入是 toBodyFrame 之后的点云 (IMU 系), 用 base<-IMU.
    m_planar.setMountExtrinsic(r_base_imu);
    diag::log('I', "LocPipeline", "mount injected: up_body=(" + std::to_string(up.x()) + ", " +
                                      std::to_string(up.y()) + ", " + std::to_string(up.z()) +
                                      ") lever=(" + std::to_string(lever.x()) + ", " +
                                      std::to_string(lever.y()) + ", " + std::to_string(lever.z()) +
                                      ") rot_center=(" + std::to_string(m_rot_center.x()) + ", " +
                                      std::to_string(m_rot_center.y()) + ")");
}

// 两种地图入口均持有 m_state_mu。换层保留 2D 主模式，但观测、锁和候选都属于旧地图。
void LocalizationPipeline::resetMapTrackingState() {
    resetBridgeState();   // 大变化区: 换图后桥接状态机回到可信跟踪
    {
        std::lock_guard<std::mutex> lk(m_target_mu);
        {
            std::lock_guard<std::mutex> publish(m_save_mu);
            ++m_map_gen;
            m_save_abort = true;
        }
        m_target_ready = false;
        m_target_retry = false;
        if (m_target_req) m_target_building = false;
        m_target_req = false;
    }
    abortMapSaveAndWait();
    {
        std::lock_guard<std::mutex> lk(m_store_delta_mu);
        m_store_batches.clear();
    }
    m_last_overlay_rev = 0;
    m_last_target_rev = 0;
    resetMapTilt();
    m_out_lim_bypass = true;
    m_elevator_lock.store(false);
    m_handover_good = 0;
    m_scan_watermark = -1.;
    m_imu_stamp = m_wheel_stamp = -1.;
    m_abs_map_t0 = -1.0;      // 换图后第一帧重新记时间基准 (E03: 早于它的观测属于旧图)
    m_abs_big_tracker.reset();
    m_2d_valid.store(false);
    {
        std::lock_guard<std::mutex> lk(m_2d_mu);
        m_2d_map_gen = 0;
    }
    m_has_abs = false;
    m_abs_time = -1.0;
    m_fixed_z = -1.0;
    m_ever_localized = false;
    m_have_last_accepted = false;
    m_deskew_prev_valid = false;
    m_last_accepted = PoseStamped{};
    m_pose = PoseStamped{};
    m_last_match = MatchResult{};
    m_status = INIT;
    m_seed_pending = false;
    m_acq = AcquisitionState();
    m_scrutiny_frames = 0;
    m_unhealthy_streak = 0;
    m_inconsistent_streak = 0;
    m_initialized = false;
    {
        std::lock_guard<std::mutex> lk(m_global_mu);
        ++m_global_generation;
        ++m_reloc_epoch;
        m_pending_init_valid = false;
        m_pending_reloc = false;
        m_global_request = false;
        m_global_scan_valid = false;
        m_global_cooldown = 0;
    }
    {
        std::lock_guard<std::mutex> lk(m_snapshot_mu);
        m_scan_stamp = m_scan_wall = -1.;
        m_recovery_needed = 0;
        m_snapshot_valid = false;
        m_snapshot_confidence = 0.0;
        m_snapshot_pose = PoseStamped{};
        m_snapshot_match = MatchResult{};
        m_snapshot_joint = m_snapshot_bridge = false;
        m_snapshot_target_points = 0;
    }
    m_has_cached_target = false;
    resetSessionMap();
    resetCorridorState();
    // 视角号与 session / day 时钟按图算 (2026-12-27); 扫描序号不归零 (观测身份要跨图唯一)。
    m_view_tracker.reset();
    m_unit_clock.reset();
}

// 原始点云没有持久化权重。当前维护器仍持有上一张地图，不能向它查询同坐标旧票。
// W 的刻度是 0~1; configured_weight <= 0 时用类默认 (128/255)。
static void seedFreshMap(MapModel& model, double configured_weight) {
    const float w = static_cast<float>(configured_weight > 0 ? configured_weight
                                                             : map_evidence::kDefaultBaseW);
    model.syncMeta();
    for (auto& m : model.meta) {
        m.w = w;
        m.flags = w >= map_evidence::kStaticMarkW ? VoxelMeta::kStatic : 0;
    }
}

// 工作图读入结果归类 (任务书 3.1), 两条加载路径共用:
//   文件不存在      = 首次生成, 照旧;
//   读入成功        = 按格式决定是否待重写 (L0 / L1 在下一个允许保存的时间点升级成 U2);
//   其余 (认不出、损坏、W 非法、没有有效的点) = 拒绝: 不覆盖、不重生成, 用原图在内存里播种做
//   只读定位, 也不保存。返回是否被拒绝。
static bool classifyWorkingMapLoad(const WorkingMapLoadResult& wr, const std::string& path,
                                   std::atomic<bool>& rejected, std::atomic<bool>& needs_rewrite) {
    const bool ok = (wr.status == WorkingMapStatus::Ok);
    const bool missing = (wr.status == WorkingMapStatus::NotFound);
    rejected.store(!ok && !missing);
    needs_rewrite.store(ok && wr.needs_rewrite);
    if (ok || missing) return false;
    std::cerr << "[LocPipeline] 工作图被拒绝, 不会覆盖也不会重生成 (本图只读定位, 不保存工作图): "
              << path << "  原因: " << wr.detail
              << (wr.format == WorkingMapFormat::Unsupported ? " (格式: 认不出)" : "")
              << std::endl;
    return true;
}

bool LocalizationPipeline::setMap(const std::string& map_name) {
    std::lock_guard<std::mutex> state_lk(m_state_mu);
    m_cancel_set_map.store(false);
    // 旧图的 reject/rewrite 标志保持到新图真正提交时再写，失败/取消不能清掉保护。
    const auto t_total0 = std::chrono::steady_clock::now();
    auto stage_ms = [](const std::chrono::steady_clock::time_point& t) {
        return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count();
    };
    std::string timing;
    auto mark = [&timing, &t_total0, &stage_ms](const char* name) {
        timing += std::string(" ") + name + "=" + std::to_string(stage_ms(t_total0));
    };
    // 先在局部对象完成全部加载/校验，成功后才 resetMapTrackingState 并原子替换；
    // 失败/取消时保持旧地图、旧跟踪状态和旧保护标志不变。
    const std::string working_map = workingMapPath(map_name);
    std::atomic<bool> load_rejected{false};
    std::atomic<bool> load_needs_rewrite{false};
    MapModelPtr model;
    bool loaded_working = false;
    {
        const bool work_fresh = workingMapIsFresh(map_name);
        struct stat sb_work{};
        const bool has_work = (stat(working_map.c_str(), &sb_work) == 0);
        if (work_fresh) {
            model = std::make_shared<MapModel>();
            WorkingMapLoadResult wr;
            if (model->load(working_map, &wr) && !model->empty()) {
                loaded_working = true;
                std::cout << "[LocPipeline] loaded WORKING map: " << working_map << " ("
                          << model->size() << " pts, w in meta"
                          << (wr.needs_rewrite ? ", LEGACY format -> rewritten on next save" : "")
                          << ")" << std::endl;
            } else {
                model.reset();
            }
            classifyWorkingMapLoad(wr, working_map, load_rejected, load_needs_rewrite);
        } else if (has_work) {
            std::cout << "[LocPipeline] working map older than original map -> regenerate"
                      << std::endl;
        }
    }
    if (!loaded_working) {
        CloudType::Ptr raw(new CloudType());
        if (pcl::io::loadPCDFile(map_name, *raw) == -1 || raw->empty()) {
            std::cerr << "[LocPipeline] failed to load PCD map: " << map_name << std::endl;
            return false;   // 旧地图/跟踪状态保持不动
        }
        model = std::make_shared<MapModel>(raw);   // 原图: 没有 w, meta 全 0
    }
    if (m_cancel_set_map.load()) {
        std::cout << "[LocPipeline] setMap canceled before commit" << std::endl;
        return false;
    }
    // ---- 提交点：新地图已完整加载并通过校验，此后不再有失败返回 ----
    flushIntensityLandmarks(true);   // 旧图的自学习 landmark 在切图前落盘
    m_map_path = map_name;
    m_working_map_rejected.store(load_rejected.load());
    m_working_map_needs_rewrite.store(load_needs_rewrite.load());
    resetMapTrackingState();
    resetIntensityLandmarks();
    // 清理旧版本残留
    {
        std::string legacy_map = working_map;
        if (legacy_map.size() > 4) {
            legacy_map = legacy_map.substr(0, legacy_map.size() - 4) + ".map";
            std::remove(legacy_map.c_str());
        }
        std::remove((map_name + ".overlay.pcd").c_str());
    }
    m_model = model;
    m_map = m_model->points;      // 别名: 运行期消费者仍按点云用
    mark("parse");
    // 后台重锚探测与建目标也会读取 provider 和 store。
    std::unique_lock<std::mutex> local_lock(m_local_map_mu);
    if (m_local_map) m_local_map->setModel(map_name, m_model);
    m_planar.setMap(m_map);
    mark("locmap_planar");
    if (m_store) {
        // 载入的是工作图 (自带 w): store 与匹配目标同一个门; 原图 (还没播种 w) 先整图建,
        // 下面生成 0.3 工作图后按门重建。
        if (loaded_working) buildStoreFromWorkingMap();
        else m_store->buildFromCloud(m_map);
        if (m_matcher) m_matcher->setStore(m_store.get());
        m_planar.setStore(m_store.get());
        if (m_local_map) m_local_map->setStore(m_store.get());
    }
    mark("store");
    if (m_maintainer) {
        m_maintainer->setBaseEmbeddedWeights(loaded_working);
        if (!loaded_working) {
            // 2026-12-02 审计 A-7: 先把 0.3 工作图建好再交给维护器。
            //   原来先 setBaseMap(稠密模型) 再把管道的 m_model 换成 wm -> 两份 meta.w:
            //   维护器的是真源 (会衰减/升格), 管道的是载入时的副本永不过期;
            //   addPoint 的升格点只进稠密模型, m_map 看不到。
            const double vox = m_maintainer_cfg.voxel > 0 ? m_maintainer_cfg.voxel : 0.3;
            MapModelPtr wm = m_model->downsampleVoxel(static_cast<float>(vox));
            seedFreshMap(*wm, m_maintainer_cfg.base_voxel_w);
            // 首次生成 (2026-12-26): 临时文件 + 改名, 工作图文件要么不存在、要么是完整的一份。
            // 写不了 (目录不存在、没有权限) 只影响落盘, 本次会话照常用内存里的这一份。
            // 工作图被拒绝时不写: 不能用重新生成的图覆盖一份认不出的文件。
            if (!m_working_map_rejected.load()) {
                const std::string tmp = working_map + ".tmp";
                std::string err;
                if (wm->save(tmp, &err) && std::rename(tmp.c_str(), working_map.c_str()) == 0) {
                    std::cout << "[LocPipeline] working map generated: " << working_map << " ("
                              << wm->size() << " pts @ " << vox << "m, w in meta)" << std::endl;
                } else {
                    if (err.empty()) err = std::string("rename: ") + std::strerror(errno);
                    std::remove(tmp.c_str());
                    std::cerr << "[LocPipeline] working map generated in memory only, cannot write "
                              << working_map << ": " << err << std::endl;
                }
            }
            m_model = wm;             // 本次会话也用 0.3, 与下次加载的完全一致
            m_map = m_model->points;
            if (m_local_map) m_local_map->setModel(map_name, m_model);
            if (m_store) buildStoreFromWorkingMap();   // store 也按 0.3 重建 (原来建的是稠密图)
        }
        local_lock.unlock();
        m_maintainer->setBaseMap(map_name, m_model);   // 维护器与管道共享同一个模型
        m_maintainer->setObservationScope(m_map_gen.load(), m_obs_session);   // 观测身份的前两项
        if (m_matcher && m_matcher->usesStore()) m_cached_target_rev = m_maintainer->targetRevision();
        GicpMatcher::clearTargetCovarianceCache();     // 换图: 目标协方差缓存按点位置索引, 位置相同不代表几何相同
        // 升格 / 降格的点由 applyEligibilityChanges 在帧边界转交 provider (2026-12-27; 以前是持有模型锁时
        // 调用的 commit hook, 只有升格)。
    }
    if (local_lock.owns_lock()) local_lock.unlock();
    mark("maintainer");

    mark("kfs");
    if (!m_map || m_map->empty()) return false;   // 提交后理论上不可达；保持防御
    // 全局重定位库**后台**预建: FPFH 对全图算特征+建树实测 ~45s(aarch64)。
    // 演进史: ①最初 setMap 里同步建(切图 48.5s) ②改懒建(切图 3.2s, 但构建被推迟到
    // 首次冷启动的 onLidar 回调里 —— 2026-10-17 推行丢失事故: 判丢后回调内构建
    // 44.6s, 单线程 spinner 冻结, 雷达停处理+界面冻住) ③现在: setMap 后立即后台
    // 线程构建, 切图依旧 3s, 回调永不阻塞, 构建完成前冷启动按节流自动重试。
    {
        std::lock_guard<std::mutex> lk(m_reloc_mu);
        m_reloc_request = true;
        m_reloc_ready = false;
        m_reloc_map_snap = m_map;
        m_reloc_path_snap = m_map_path;
        // 关键帧还没转换完 (mark("kfs") 之前): 先清空旧图的关键帧, 避免拿旧位姿建库.
        // 末尾还会再 kick 一次, 那时带上真正的关键帧.
        m_reloc_kfs_snap.clear();
    }
    if (m_executor) {
        kickRelocBuild();
    } else {
        if (!m_reloc_thread.joinable()) m_reloc_thread = std::thread([this] { relocBuildWorker(); });
        m_reloc_cv.notify_all();
    }
    mark("relocalizer_bg");
    std::cout << "[LocPipeline] setMap profile(ms, 累计):" << timing
              << " total=" << std::to_string(stage_ms(t_total0)) << std::endl;
    return true;
}


bool LocalizationPipeline::setMapData(const MapData& data) {
    std::lock_guard<std::mutex> state_lk(m_state_mu);
    m_cancel_set_map.store(false);
    // 旧图的 reject/rewrite 标志保持到新图真正提交时再写，失败/取消不能清掉保护。
    const std::string map_path = data.meta.map_id;
    std::atomic<bool> load_rejected{false};
    std::atomic<bool> load_needs_rewrite{false};
    bool using_working_map = false;
    MapModelPtr model;
    CloudType::Ptr cloud;
    {
        const std::string working_map = workingMapPath(map_path);
        const bool work_fresh = workingMapIsFresh(map_path);
        if (work_fresh) {
            MapModelPtr wm = std::make_shared<MapModel>();
            WorkingMapLoadResult wr;
            if (wm->load(working_map, &wr) && !wm->empty()) {
                model = wm;
                cloud = model->points;
                using_working_map = true;
                std::cout << "[LocPipeline] setMapData: using WORKING map " << working_map
                          << " (" << cloud->size() << " pts, w in meta"
                          << (wr.needs_rewrite ? ", LEGACY format -> rewritten on next save" : "")
                          << ")" << std::endl;
            }
            classifyWorkingMapLoad(wr, working_map, load_rejected, load_needs_rewrite);
        }
    }
    if (!cloud) {
        if (data.points) cloud = data.points->exportCloud();
        if (!cloud) cloud.reset(new CloudType());
        model = std::make_shared<MapModel>(cloud);
    }

    std::vector<LocalKeyframe> lkfs;
    lkfs.reserve(data.keyframes.size());
    size_t kf_i = 0;
    for (const auto& kf : data.keyframes) {
        if ((kf_i++ & 0x1f) == 0 && m_cancel_set_map.load()) {
            std::cout << "[LocPipeline] setMapData canceled during keyframes" << std::endl;
            return false;
        }
        if (!kf.cloud || kf.cloud->empty()) {
            LocalKeyframe lk;
            lk.pose = kf.pose;
            lkfs.push_back(std::move(lk));
            continue;
        }
        LocalKeyframe lk;
        lk.pose = kf.pose;
        lk.cloud = kf.cloud;
        lkfs.push_back(std::move(lk));

        if (!data.points && !using_working_map) {
            CloudType::Ptr world(new CloudType());
            Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
            T.block<3,3>(0,0) = kf.pose.rot.cast<float>();
            T.block<3,1>(0,3) = kf.pose.trans.cast<float>();
            pcl::transformPointCloud(*kf.cloud, *world, T);
            *cloud += *world;
        }
    }
    if (cloud->empty()) {
        std::cerr << "[LocPipeline] setMapData: empty map" << std::endl;
        return false;
    }
    model->syncMeta();
    if (!using_working_map) {
        const double vox = m_maintainer_cfg.voxel > 0 ? m_maintainer_cfg.voxel : 0.3;
        MapModelPtr gen = model->downsampleVoxel(static_cast<float>(vox));
        if (!gen || gen->empty()) {
            std::cerr << "[LocPipeline] setMapData: working map generation failed" << std::endl;
            return false;
        }
        seedFreshMap(*gen, m_maintainer_cfg.base_voxel_w);
        model = gen;
        cloud = model->points;
        using_working_map = true;
        std::cout << "[LocPipeline] setMapData: working map generated in memory ("
                  << cloud->size() << " pts @ " << vox << "m, "
                  << (m_maintainer ? "w in meta" : "no maintainer")
                  << "), saved later by mapSaveWorker" << std::endl;
    }
    if (m_cancel_set_map.load()) {
        std::cout << "[LocPipeline] setMapData canceled before commit" << std::endl;
        return false;
    }
    // ---- 提交点：新地图已完整加载并通过校验，此后不再有失败返回 ----
    flushIntensityLandmarks(true);   // 旧图的自学习 landmark 在切图前落盘
    m_map_path = map_path;
    m_working_map_rejected.store(load_rejected.load());
    m_working_map_needs_rewrite.store(load_needs_rewrite.load());
    resetMapTrackingState();
    resetIntensityLandmarks();
    m_model = model;
    m_map = cloud;
    std::cout << "[LocPipeline] setMapData: " << m_map->size() << " pts, "
              << lkfs.size() << " keyframes" << std::endl;
    std::unique_lock<std::mutex> local_lock(m_local_map_mu);
    if (m_local_map) m_local_map->setModel(m_map_path, m_model);
    m_planar.setMap(m_map);
    if (m_store) {
        buildStoreFromWorkingMap();   // 有维护器: 与匹配目标同一个门 (meta.w 此时已播种)
        if (m_matcher) m_matcher->setStore(m_store.get());
        m_planar.setStore(m_store.get());
        // 半径子图直接从存储查询 (零拷贝全图); 见 RadiusSubmapProvider::getLocalMap
        if (m_local_map) m_local_map->setStore(m_store.get());
    }
    local_lock.unlock();
    if (m_maintainer) {
        m_maintainer->setBaseEmbeddedWeights(using_working_map);
        m_maintainer->setBaseMap(m_map_path, m_model);
        m_maintainer->setObservationScope(m_map_gen.load(), m_obs_session);   // 观测身份的前两项
        if (m_matcher && m_matcher->usesStore()) m_cached_target_rev = m_maintainer->targetRevision();
        GicpMatcher::clearTargetCovarianceCache();     // 换图: 同上
        // ★w-map: 已确认的点 (达到匹配资格) 进 provider 的分块缓存 —— 由 applyEligibilityChanges 在帧边界
        // 转交 (2026-12-27)。未确认的提交点不进 (2026-12-02; 原来提交即进 -> 下一帧对上自己刚写的点)。
    }
    if (using_working_map) {
        // ★w-map (2026-11-25): 工作图就是图, 匹配目标直接从它分块生成
        // (provider 的无关键帧兜底: 全局图按 10m 分块成虚拟关键帧)。
        // 2026-12-02: 但虚拟分块 = 工作图的 0.3m 体素产物, 走廊沿轴细节被磨平。
        //   use_map_keyframes=true 时改用 xzmap 的**真实关键帧**组局部地图;
        //   运行期变化按工作图体素覆盖所有关键帧中的旧代表点。
        if (m_local_map && !lkfs.empty() && m_local_map_cfg.use_map_keyframes) {
            {
                std::lock_guard<std::mutex> lk(m_local_map_mu);
                m_local_map->setKeyframes(lkfs);
            }
            // 注入的是原图关键帧: 之前会话确认过的提交点只存在于工作图里, 不在这些关键帧中,
            // 也不会再走 commit sink (账本里它们载入即 promoted) —— 这里补交, 与兜底分块
            // "载入即收" 等价。
            replayConfirmedCommits();
            std::cout << "[LocPipeline] keyframe local map: " << lkfs.size()
                      << " map keyframes injected (voxel="
                      << m_local_map_cfg.voxel_resolution << ")" << std::endl;
        } else {
            std::cout << "[LocPipeline] w-map: local_map from WORKING map ("
                      << m_map->size() << " pts), xzmap keyframes skipped" << std::endl;
        }
    } else if (m_local_map && !lkfs.empty()) {
        std::lock_guard<std::mutex> lk(m_local_map_mu);
        m_local_map->setKeyframes(lkfs);
        std::cout << "[LocPipeline] setMapData keyframes=" << lkfs.size() << std::endl;
    }

    {
        std::lock_guard<std::mutex> lk(m_reloc_mu);
        m_reloc_request = true;
        m_reloc_ready = false;
        m_reloc_map_snap = m_map;
        m_reloc_path_snap = m_map_path;
        m_reloc_kfs_snap = lkfs;   // 只拷 shared_ptr, 点云不复制
    }
    if (m_executor) {
        kickRelocBuild();
    } else {
        if (!m_reloc_thread.joinable()) m_reloc_thread = std::thread([this] { relocBuildWorker(); });
        m_reloc_cv.notify_all();
    }
    return true;
}

bool LocalizationPipeline::getMapCloud(PointVec& out) {
    std::lock_guard<std::mutex> lk(m_state_mu);
    // 2026-12-01 诊断: 调试发布一直走 fallback (getGlobalMap, intensity 不是 w),
    // 这里把“为什么拿不到 w 云”打出来 (限频 10s, 不刷日志)。
    static auto xi_last_log = std::chrono::steady_clock::time_point{};
    auto xi_log = [&](const char* why) {
        const auto now = std::chrono::steady_clock::now();
        if (xi_last_log.time_since_epoch().count() != 0 &&
            std::chrono::duration_cast<std::chrono::seconds>(now - xi_last_log).count() < 10)
            return;
        xi_last_log = now;
        std::cout << "[working_map_xi] fail: " << why
                  << " (map_pts=" << (m_map ? m_map->size() : 0)
                  << " model_pts=" << (m_model ? m_model->size() : 0)
                  << " maintainer=" << (m_maintainer ? 1 : 0) << ")" << std::endl;
    };
    if (!m_map || m_map->empty()) { xi_log("m_map empty"); return false; }
    out.clear();
    out.reserve(m_map->size());
    for (const auto& p : *m_map) out.push_back(p);
    return true;
}

bool LocalizationPipeline::getMapCloud(CloudType& out) {
    std::lock_guard<std::mutex> lk(m_state_mu);
    if (!m_map || m_map->empty()) return false;
    out = *m_map;                    // 一次整图拷贝, 不再经 PointVec 中转
    return !out.empty();
}

bool LocalizationPipeline::getOverlayCloud(PointVec& out) {
    if (!m_maintainer) return false;
    const CloudType::Ptr c = m_maintainer->snapshotOverlay();
    if (!c || c->empty()) return false;
    out.assign(c->begin(), c->end());
    return true;
}

bool LocalizationPipeline::getWorkingMapCloud(PointVec& out) {
    CloudType c;
    if (!getWorkingMapCloud(c)) return false;
    out.assign(c.begin(), c.end());
    return true;
}

bool LocalizationPipeline::getWorkingMapCloud(CloudType& out) {
    // setMapData 在 m_state_mu 下替换 m_model/m_map: 发布线程读 shared_ptr 必须快照,
    // 否则与装图提交并发 (共享指针读-写竞态)。
    CloudType::Ptr map;
    {
        std::lock_guard<std::mutex> lk(m_state_mu);
        map = m_map;
    }
    if (!map || map->empty()) return false;
    // 兼容路径: 整图快照 (点 + meta), 供需要完整字段的调用方 (导出/离线工具)。
    // 调试话题走 getWorkingMapCloudXI —— 只出 x/y/z/intensity, 省 3/4 内存。
    MapModelPtr base = m_maintainer ? m_maintainer->snapshotBaseModel() : MapModelPtr();
    MapModel model;
    if (base && !base->empty()) {
        model.points = std::move(base->points);
        model.meta = std::move(base->meta);
    } else {
        model.points.reset(new CloudType(*map));
        model.syncMeta();
    }
    if (m_maintainer) m_maintainer->annotateBaseWeights(model);   // 刷新成**当前** w (压掉死点)
    const size_t n = model.size();
    if (n == 0) return false;
    if (model.meta.size() < n) model.meta.resize(n);
    for (size_t i = 0; i < n; ++i) {
        model.points->points[i].intensity = model.meta[i].w * map_evidence::kLegacyScale;   // 调试话题按 w 上色 (0~255)
    }
    out = std::move(*model.points);
    return !out.empty();
}

bool LocalizationPipeline::getWorkingMapCloudXI(pcl::PointCloud<pcl::PointXYZI>& out,
                                                float leaf) {
    // 2026-12-01 诊断: 调试发布一直静默走 fallback (getGlobalMap, intensity≠w),
    // 下面每个失败出口都要说出原因 (限频 10s)。
    // 先在 m_state_mu 下快照 m_map/m_model: setMapData 可能在并发提交新图.
    CloudType::Ptr map;
    MapModelPtr model;
    {
        std::lock_guard<std::mutex> lk(m_state_mu);
        map = m_map;
        model = m_model;
    }
    static auto xi_last = std::chrono::steady_clock::time_point{};
    auto xi_fail = [&](const char* why, size_t extra) {
        const auto now = std::chrono::steady_clock::now();
        if (xi_last.time_since_epoch().count() != 0 &&
            std::chrono::duration_cast<std::chrono::seconds>(now - xi_last).count() < 10)
            return;
        xi_last = now;
        std::cerr << "[working_map_xi] fail: " << why
                  << " (model_pts=" << (model ? model->size() : 0)
                  << " map_pts=" << (map ? map->size() : 0)
                  << " maintainer=" << (m_maintainer ? 1 : 0)
                  << " extra=" << extra << ")" << std::endl;
    };
    if (!map || map->empty()) { xi_fail("m_map empty", 0); return false; }
    // 2026-11-30: 发布路径直出轻量云。维护器在账本锁内一趟遍历 model,
    //   只写 x/y/z/intensity(=当前 w) —— 不拷整图、不改 model、不产生中间 CloudType。
    if (m_maintainer && m_maintainer->buildWeightedXI(out, leaf)) {
        static bool xi_ok_logged = false;
        if (!xi_ok_logged) {
            xi_ok_logged = true;
            std::cout << "[working_map_xi] ok: " << out.size() << " pts, leaf=" << leaf << std::endl;
        }
        return true;
    }
    xi_fail("buildWeightedXI=false", out.size());
    // 兜底 (没有维护器): 同样按 leaf 体素去重。
    // 2026-12-02 审计 A-6: 没有维护器 (map_maintainer: none) 时的兜底也必须发 **w**。
    //   原来发 p.intensity (反射率) -> 这个话题存在的唯一目的就是看 w, 现场"强度一直没变"被它掩盖。
    //   按 meta[i].w 与点同下标去重: 直接遍历模型, 体素去重, intensity=w。
    if (!model || model->empty()) return false;
    const float v = leaf > 0.0f ? leaf : 0.3f;
    const double inv = 1.0 / std::max(0.05f, v);
    std::unordered_set<uint64_t> seen;
    seen.reserve(model->size() / 2 + 8);
    out.clear();
    out.reserve(model->size());
    const auto& pts = model->points->points;
    const auto& meta = model->meta;
    for (size_t i = 0; i < pts.size(); ++i) {
        const auto& p = pts[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const uint64_t key = (static_cast<uint64_t>(static_cast<uint32_t>(static_cast<int32_t>(std::floor(p.x * inv)))) * 73856093ull) ^
                             (static_cast<uint64_t>(static_cast<uint32_t>(static_cast<int32_t>(std::floor(p.y * inv)))) * 19349663ull) ^
                             (static_cast<uint64_t>(static_cast<uint32_t>(static_cast<int32_t>(std::floor(p.z * inv)))) * 83492791ull);
        if (!seen.insert(key).second) continue;
        pcl::PointXYZI q;
        q.x = p.x; q.y = p.y; q.z = p.z;
        q.intensity = (i < meta.size()) ? meta[i].w * map_evidence::kLegacyScale : 0.0f;
        out.push_back(q);
    }
    out.width = static_cast<uint32_t>(out.size());
    out.height = 1;
    return !out.empty();
}

uint64_t LocalizationPipeline::workingMapRevision() const {
    return m_maintainer ? m_maintainer->revision() : 0;
}

bool LocalizationPipeline::getSessionMapCloud(PointVec& out) {
    std::lock_guard<std::mutex> lk(m_session_map_mu);
    if (!m_session_map.active()) return false;
    const CloudType::Ptr c = m_session_map.pointsWorld();
    if (!c || c->empty()) return false;
    out.assign(c->begin(), c->end());
    return true;
}

void LocalizationPipeline::relocBuildWorker() {
    // 兼容路径 (未注入执行器): 常驻等待请求。注入执行器时走 kickRelocBuild()。
    while (true) {
        if (!runRelocBuildOnce()) {
            std::unique_lock<std::mutex> lk(m_reloc_mu);
            m_reloc_cv.wait(lk, [this] { return m_reloc_stop || m_reloc_request; });
            if (m_reloc_stop) break;
        }
    }
}

bool LocalizationPipeline::runRelocBuildOnce() {
    std::unique_lock<std::mutex> lk(m_reloc_mu);
    if (m_reloc_stop || !m_reloc_request) return false;
    const CloudType::Ptr map = m_reloc_map_snap;
    const std::string path = m_reloc_path_snap;
    auto kfs = m_reloc_kfs_snap;
    m_reloc_request = false;
    lk.unlock();
    m_reloc_building.store(true);
    const auto t0 = std::chrono::steady_clock::now();
    bool ok = false;
    if (m_relocalizer && m_relocalizer_name != "none" && map) {
        // m_map aliases a growing PCL vector. Never hand that vector to the descriptor builder.
        auto target = m_maintainer ? m_maintainer->snapshotMatchable() : CloudType::Ptr{};
        if (!target) target = map;
        if (m_maintainer) {
            const auto excluded = m_maintainer->unmatchableSnapshot();
            const double voxel = m_maintainer->voxelSize();
            if (voxel > 0 && excluded && !excluded->empty()) {
                for (auto& k : kfs) {
                    if (!k.cloud) continue;
                    CloudType::Ptr retained(new CloudType);
                    retained->reserve(k.cloud->size());
                    for (const auto& pt : k.cloud->points) {
                        const V3D p = k.pose.rot * pt.getVector3fMap().cast<double>() + k.pose.trans;
                        if (p.allFinite() && !excluded->count(IMapMaintainer::voxelKeyOf(
                            int(std::floor(p.x()/voxel)), int(std::floor(p.y()/voxel)),
                            int(std::floor(p.z()/voxel))))) retained->push_back(pt);
                    }
                    k.cloud = retained;
                }
            }
        }
        if (!target->empty()) ok = m_relocalizer->setMapWithKeyframes(path, target, kfs);
    }
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0).count();
    lk.lock();
    m_reloc_building.store(false);
    m_reloc_ready = ok && m_reloc_map_snap == map;
    {
        std::ostringstream os;
        os << "global reloc map built in background, " << ms << "ms ok=" << ok;
        diag::log('I', "LocPipeline", os.str());
        FlightRecorder::instance().event("BG_BUILD", os.str());
    }
    return true;
}

void LocalizationPipeline::kickRelocBuild() {
    if (!m_executor) {
        // 没注入执行器: 叫醒兼容线程
        std::lock_guard<std::mutex> lk(m_reloc_mu);
        m_reloc_cv.notify_all();
        return;
    }
    bool expected = false;
    if (!m_reloc_job.compare_exchange_strong(expected, true)) return;   // 已有在途
    rosiwit_common::JobOptions opt;
    opt.name = "reloc_build";
    const auto id = m_executor->submit(
        "pool", opt,
        [this](rosiwit_common::CancelToken) { runRelocBuildOnce(); },
        [this](rosiwit_common::JobId, bool) {
            m_reloc_job.store(false);
            // 构建期间又切图: 快照已更新, 再投一次
            bool again = false;
            {
                std::lock_guard<std::mutex> lk(m_reloc_mu);
                again = m_reloc_request && !m_reloc_stop;
            }
            if (again) kickRelocBuild();
        });
    if (id == rosiwit_common::kInvalidJobId) m_reloc_job.store(false);
}

bool LocalizationPipeline::ensureRelocalizerMap() {
    if (!m_relocalizer || m_relocalizer_name == "none" || !m_map) return false;
    if (m_reloc_building.load()) return false;   // 构建中: 本帧跳过(回调绝不阻塞)
    std::unique_lock<std::mutex> lk(m_reloc_mu);
    if (m_reloc_ready && m_reloc_map_snap == m_map) return true;
    // 未建或地图已换: 置请求让 worker 建, 立刻返回 false
    m_reloc_request = true;
    m_reloc_map_snap = m_map;
    m_reloc_path_snap = m_map_path;
    lk.unlock();
    kickRelocBuild();
    return false;
}

void LocalizationPipeline::setInitPose(const PoseStamped& pose) {
    // 服务线程只入命令队列；onLidar worker 消费，避免全局重定位持锁时
    // /relocation 等待 m_state_mu 而卡住 ROS spinner。
    {
        std::lock_guard<std::mutex> lk(m_global_mu);
        ++m_reloc_epoch;
        m_global_request = false;
        m_global_scan_valid = false;
        m_global_cooldown = 0;
        m_pending_init = pose;
        m_pending_init_valid = true;
        m_pending_init_manual = true;
        m_pending_reloc = false;
    }
    m_status = INIT;
}

void LocalizationPipeline::onImu(const IMUSample& s) {
    if (!std::isfinite(s.time) || !s.acc.allFinite() || !s.gyro.allFinite()) return;
    m_imu_stamp.store(s.time);
    if (m_quality_enabled) m_quality.onImu(s);
    if (m_independent_motion) m_raw_motion.onImu(s);
    {
        std::lock_guard<std::mutex> lk(m_imu_ring_mu);
        m_imu_ring.push_back(s);
        while (m_imu_ring.size() > 600) m_imu_ring.pop_front();
    }
    {
        std::lock_guard<std::mutex> prior_lk(m_prior_mu);
        if (m_prior) m_prior->onImu(s);
    }
    {
        std::lock_guard<std::mutex> fk(m_fusion_mu);
        if (m_fusion) {
            // ★融合器与运动先验必须用同一个去零偏口径。融合器做的是 (gyro-b)·up,
            //   所以这里同步 **传感器系 3D 零偏** (不再是 z 分量): 俯装 IMU 下
            //   gyro·up - b_z 是坐标系错配, 差值 = 静止时的 yaw 幻影
            //   (2026-11-26 根因: 融合层 5.9°/s, 发布航向与匹配解恒差 11.3°)。
            V3D bias = V3D::Zero();
            {
                std::lock_guard<std::mutex> pk(m_prior_mu);
                if (m_prior) bias = m_prior->gyroBias();
            }
            m_fusion->setGyroBias(bias);
            m_fusion->onImu(s);
        }
    }
}

void LocalizationPipeline::requestRelocalization() {
    // 上层 /global_localization 触发: 强制回到未定位状态, 下一次 onLidar 走冷启动分支
    // (relocalizer=bbs 时即全局检索; =none 时退化为 tryBoundedRecovery 的有界局部重锁)
    {
        std::lock_guard<std::mutex> lk(m_global_mu);
        ++m_reloc_epoch;
        m_global_scan_valid = false;
        m_pending_reloc = true;
        m_pending_init_valid = false;
        m_global_request = true;
        m_global_cooldown = 0;
    }
    // 重定位属于 INIT：等待健康帧累计到 localized_patience 才进入 LOCALIZED。
    m_status = INIT;
    std::cout << "[LocPipeline] relocalization requested by service" << std::endl;
}

void LocalizationPipeline::onOdom(const PoseStamped& odom) {
    if (!std::isfinite(odom.time) || !odom.rot.allFinite() || !odom.trans.allFinite()) return;
    m_wheel_stamp.store(odom.time);
    if (m_independent_motion) m_raw_motion.onOdom(odom);
    // 单一开关: localization.odom_mode: fuse. none 时既不给运动先验, 也不给融合层.
    if (m_quality_enabled || (m_landmark_cfg.enabled && m_landmark_cfg.relative_enabled))
        m_quality.onWheel(odom);
    if (!m_odom_fuse) return;
    if (m_body_fixed_mode != SlipMode::Off) m_body_fixed.onOdom(odom);
    WheelAid aid;
    if (m_quality_mode == SlipMode::Apply) {
        const bool ground = m_ground_mode == SlipMode::Apply;
        aid = m_quality.at(odom.time, ground).aid(ground);
    }
    const double slip_age = odom.time - m_reflector_slip_stamp.load();
    if (slip_age >= 0 && slip_age <= .45) {
        aid.enabled = true;
        aid.weight = std::min(aid.weight, .20);
    }
    {
        std::lock_guard<std::mutex> prior_lk(m_prior_mu);
        auto* ekf = aid.enabled ? dynamic_cast<EkfMotionPrior*>(m_prior.get()) : nullptr;
        if (ekf) ekf->onWheel(odom, aid);
        else if (m_prior) m_prior->onOdom(odom);
    }
    {
        std::lock_guard<std::mutex> fk(m_fusion_mu);
        auto* ekf = aid.enabled ? dynamic_cast<EkfPoseFusion*>(m_fusion.get()) : nullptr;
        if (ekf) ekf->onWheel(odom, aid);
        else if (m_fusion) m_fusion->onOdom(odom);
    }
}

bool LocalizationPipeline::consumeGroundVo(const PoseStamped& pose,
                                            const Eigen::Matrix<double,6,6>& cov) {
    if (m_ground_mode == SlipMode::Off) return false;
    // vo_ground_node publishes base_footprint in a separate odometry frame.
    PoseStamped axle = pose;
    axle.trans += pose.rot * V3D(m_rot_center.x(),m_rot_center.y(),0);
    m_quality.onGround(axle,cov);
    return true;
}

void LocalizationPipeline::onRelative(const PoseStamped& pose,
                                      const Eigen::Matrix<double, 6, 6>& cov) {
    std::lock_guard<std::mutex> fk(m_fusion_mu);
    if (m_fusion) m_fusion->onRelative(pose, cov);
}

void LocalizationPipeline::resetRelativeAnchor() {
    std::lock_guard<std::mutex> fk(m_fusion_mu);
    if (m_fusion) m_fusion->resetRelative();
}

CloudType::Ptr LocalizationPipeline::toBodyFrame(const CloudType::Ptr& cloud) const {
    if (!m_lidar_to_imu_valid || !cloud || cloud->empty() || m_lidar_to_imu.isIdentity(0.f))
        return cloud;
    CloudType::Ptr body(new CloudType);
    pcl::transformPointCloudWithNormals(*cloud, *body, m_lidar_to_imu);
    body->header = cloud->header;
    return body;
}

CloudType::Ptr LocalizationPipeline::prepareScan(const LidarFrame& f,
                                                 const PoseStamped& end_pose,
                                                 CloudType::Ptr* uncropped,
                                                 const DeskewModel* model) {
    // 逐点相对运动表达在 IMU 系，先换系，再把采样时刻补偿至帧末。
    const auto body = toBodyFrame(f.cloud);
    DeskewModel local;
    if (!model) {
        buildDeskewModel(f, end_pose, local);
        model = &local;
    }
    auto scan = model->valid ? deskewWithModel(*model, body) : body;
    // 地面约束用裁剪前的云 (裁剪把 z<=match_z_min 的地板点去掉了)
    if (uncropped) *uncropped = scan;
    // 高度带裁剪: 与 matcher 用同一 z 带和同一套安装外参 (地面/贴地点不参与,
    // 也不写进 overlay/子图 —— 否则地面会被当成"新结构")。
    if (m_matcher_cfg.match_z_filter &&
        m_matcher_cfg.match_z_max > m_matcher_cfg.match_z_min &&
        m_matcher_cfg.crop_r_valid && scan && !scan->empty()) {
        CloudType::Ptr kept(new CloudType());
        kept->reserve(scan->size());
        const Eigen::Matrix3d& R = m_matcher_cfg.crop_r;
        const double z_off = m_matcher_cfg.crop_t.z();
        for (const auto& p : scan->points) {
            const double zf = R(2, 0) * p.x + R(2, 1) * p.y + R(2, 2) * p.z + z_off;
            if (zf > m_matcher_cfg.match_z_min && zf < m_matcher_cfg.match_z_max)
                kept->push_back(p);
        }
        // 全部越界时也保留空结果，只有地面约束和完整帧输出使用裁剪前的点。
        kept->header = scan->header;
        scan = kept;
    }
    return scan;
}

bool LocalizationPipeline::buildDeskewModel(const LidarFrame& f, const PoseStamped& end_pose,
                                            DeskewModel& m) const {
    m = DeskewModel{};
    if (!m_deskew_enabled || !f.cloud || f.cloud->empty()) return false;
    if (!m_have_last_accepted && m_pose.time < 0.0) return false;

    // 起点: 必须是严格早于 end_pose 的位姿。m_pose 在本帧匹配后已是 f.end_time
    // (写图路径 end=res.pose 时 time 相同), 旧逻辑取 m_pose 会让 end<=start
    // 直接跳过 —— 写子图的扫描从未去畸变, 旋转时整片糊 (2026-11-26 根因)。
    // 候选按"最新且严格早于 end"选: 上一帧输出位姿 > 最后接受位姿 > m_pose。
    const PoseStamped* start = nullptr;
    if (m_deskew_prev_valid && m_deskew_prev_pose.time < end_pose.time - 1e-6)
        start = &m_deskew_prev_pose;
    if (m_last_accepted.time >= 0.0 && m_last_accepted.time < end_pose.time - 1e-6 &&
        (!start || m_last_accepted.time > start->time))
        start = &m_last_accepted;
    if (m_pose.time >= 0.0 && m_pose.time < end_pose.time - 1e-6 &&
        (!start || m_pose.time > start->time))
        start = &m_pose;
    if (!start) return false;   // 无可用起点 (首帧/注入后): 不补偿, 保底
    const PoseStamped& start_pose = *start;
    const double span = f.end_time - f.start_time;
    const double gap = f.start_time - start_pose.time;
    static int dsn = 0;
    const bool dg = kLocProbe && (++dsn % 20 == 0);
    if (span <= 1e-3 || start_pose.time < 0.0 ||
        gap < -0.05 || gap > m_deskew_max_gap ||
        end_pose.time <= start_pose.time) {
        if (dg) std::cout << "[DeskewDiag] skip=validity span=" << span << " gap=" << gap
                          << " max_gap=" << m_deskew_max_gap << std::endl;
        return false;
    }

    // 检查逐点时间是否真的可用; 全 0 说明驱动/ROS 层没填时间, 不能盲目补偿.
    double max_curv = 0.0;
    for (const auto& p : f.cloud->points) {
        if (std::isfinite(p.curvature) && p.curvature > max_curv)
            max_curv = p.curvature;
    }
    if (max_curv <= 1e-3) {
        if (dg) std::cout << "[DeskewDiag] skip=no_per_point_time" << std::endl;
        static bool warned = false;
        if (!warned) {
            warned = true;
            std::cout << "[LocPipeline] no per-point time (curvature==0): "
                         "deskew disabled automatically" << std::endl;
        }
        return false;
    }

    // **姿态约定必须统一**: guess(帧末) 已被 lock_zrp 平面化, 而 start(上一帧输出/融合)
    // 可能还是 rpyToRot 的混合姿态。混用会让 qrel 混进 roll/pitch, deskew 把点云拧斜 ——
    // 静止时看不出来, 一转弯覆盖率就从 0.95 掉到 0.4 (2026-11-23 根因)。
    PoseStamped s_pose = start_pose;
    PoseStamped e_pose = end_pose;
    planarizePose(s_pose);
    planarizePose(e_pose);
    Eigen::Quaterniond q0(s_pose.rot);
    Eigen::Quaterniond q1(e_pose.rot);
    q0.normalize();
    q1.normalize();
    // **帧内相对旋转优先用陀螺自由积分**: 位姿链上的锚定/拒绝会让姿态滞后
    // (实测转弯中先验落后真值 20°), 拿位姿差做帧内插值 => 去畸变欠补偿
    // (真实 5° 只补 1°) => 扫描被抹开 => 覆盖率天花板 0.65 < 接受线 0.7
    // => 拒帧 => 更滞后 (2026-11-23 死亡螺旋根因).
    // 陀螺 0.1s 帧内相对误差 ~0.2°, 与绝对滞后无关.
    Eigen::Quaterniond dq_gyro;
    const bool gyro_ok = [this, &f, &dq_gyro] {
        std::lock_guard<std::mutex> lk(m_prior_mu);
        return m_prior && m_prior->gyroDelta(f.start_time, f.end_time, dq_gyro);
    }();
    const double total = e_pose.time - s_pose.time;
    double a0 = (total > 1e-6) ? (f.start_time - s_pose.time) / total : 0.0;
    a0 = std::max(0.0, std::min(1.0, a0));
    Eigen::Quaterniond qf;
    if (gyro_ok) {
        // start = end·Δ⁻¹: 帧内几何严格等于陀螺增量, 绝对误差只表现为整体旋转
        qf = (q1 * dq_gyro.conjugate()).normalized();
    } else {
        qf = q0.slerp(a0, q1);
    }
    Eigen::Quaterniond qrel = qf.conjugate() * q1;
    qrel.normalize();
    const double angle = 2.0 * std::acos(std::min(1.0, std::fabs(qrel.w())));
    // 只看帧内运动。直行时陀螺几乎为零，100 ms 的扫描仍可横跨数厘米。
    const V3D frame_start = (1.0 - a0) * s_pose.trans + a0 * e_pose.trans;
    const double travel = (e_pose.trans - frame_start).norm();   // 含 z：电梯/坡道垂直运动同样需要去畸变
    if (!std::isfinite(angle) || !std::isfinite(travel) ||
        (m_motion_cfg.max_odom_speed > 0.0 && travel > span * m_motion_cfg.max_odom_speed))
        return false;
    if (angle * 57.2957795 < m_deskew_min_angle_deg && travel < m_deskew_min_translation_m) {
        if (dg) std::cout << "[DeskewDiag] skip=small_motion travel=" << travel << std::endl;
        return false;
    }
    // 单帧内实际旋转过大 -> 先验跳变, 宁可不去畸变, 也不要主动把点云转坏.
    if (angle > 0.8) {
        if (dg) std::cout << "[DeskewDiag] skip=big_angle angle=" << angle * 57.2957795 << std::endl;
        return false;
    }

    m.valid = true;
    m.span_ms = span * 1000.0;
    m.a0 = a0;
    m.angle_deg = angle * 57.2957795;
    m.gap = gap;
    m.max_curv = max_curv;
    m.gyro_ok = gyro_ok;
    m.qf = qf;
    m.q1 = q1;
    m.tf = frame_start;
    m.te = e_pose.trans;
    if (dg) std::cout << "[DeskewDiag] run span=" << span << " gap=" << gap << " a0=" << a0
                      << " gyro=" << (gyro_ok ? 1 : 0)
                      << " angle=" << angle * 57.2957795 << " maxcurv=" << max_curv << std::endl;
    return true;
}

void LocalizationPipeline::deskewPoint(const DeskewModel& m, const PointType& in, PointType& out) {
    double alpha = (std::isfinite(in.curvature) ? in.curvature : 0.0) / m.span_ms;
    alpha = std::max(0.0, std::min(1.0, alpha));
    const Eigen::Quaterniond qt = m.qf.slerp(alpha, m.q1);
    const M3D rt = qt.toRotationMatrix();
    const V3D tt = (1.0 - alpha) * m.tf + alpha * m.te;
    const V3D pw = rt * V3D(in.x, in.y, in.z) + tt;
    const V3D pe = m.q1.conjugate() * (pw - m.te);
    out = in;
    out.x = static_cast<float>(pe.x());
    out.y = static_cast<float>(pe.y());
    out.z = static_cast<float>(pe.z());
    const V3D n(in.normal_x, in.normal_y, in.normal_z);
    if (n.norm() > 1e-6) {
        const V3D ne = m.q1.conjugate() * (rt * n);
        out.normal_x = static_cast<float>(ne.x());
        out.normal_y = static_cast<float>(ne.y());
        out.normal_z = static_cast<float>(ne.z());
    }
}

CloudType::Ptr LocalizationPipeline::deskewWithModel(const DeskewModel& m, const CloudType::Ptr& cloud) const {
    if (!m.valid || !cloud || cloud->empty()) return cloud;
    CloudType::Ptr out(new CloudType());
    out->header = cloud->header;
    out->reserve(cloud->size());
    for (const auto& p : cloud->points) {
        if (!pcl::isFinite(p)) continue;
        PointType q;
        deskewPoint(m, p, q);
        out->push_back(q);
    }
    if (out->empty()) return cloud;
    out->width = static_cast<uint32_t>(out->size());
    out->height = 1;
    out->is_dense = cloud->is_dense;
    return out;
}

CloudType::Ptr LocalizationPipeline::deskewScan(const LidarFrame& f, const PoseStamped& end_pose) {
    DeskewModel m;
    const auto body = toBodyFrame(f.cloud);
    if (!buildDeskewModel(f, end_pose, m)) return body;
    return deskewWithModel(m, body);
}

std::shared_ptr<const BeamRays> LocalizationPipeline::prepareBeams(const LidarFrame& f,
                                                                   const DeskewModel& dm) const {
    if (!f.beams || f.beams->beams.empty()) return nullptr;
    Eigen::Isometry3d t_bl = Eigen::Isometry3d::Identity();   // 雷达系 -> 车体系
    if (m_lidar_to_imu_valid) t_bl.matrix() = m_lidar_to_imu.cast<double>();
    const DeskewModel& mm = dm;
    const BeamPoseAt at = [&mm, &t_bl](double alpha) -> Eigen::Isometry3d {
        Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
        if (mm.valid) {
            // 与 deskewPoint 同一公式: pe = q1⁻¹ (qt·p + tt − te); p = 0 时得到的就是这一刻的光心
            const Eigen::Quaterniond qt = mm.qf.slerp(alpha, mm.q1);
            const Eigen::Vector3d tt = (1.0 - alpha) * mm.tf + alpha * mm.te;
            t.linear() = mm.q1.conjugate() * qt.toRotationMatrix();
            t.translation() = mm.q1.conjugate() * (tt - mm.te);
        }
        // T_imu(end)_imu(t) * T_imu(t)_lidar(t)，光心与扫描端点必须同向复合。
        return t * t_bl;
    };
    BeamRays rays = transformBeams(*f.beams, mm.valid ? mm.span_ms : 0.0, at);
    // 高度带: 与 prepareScan 同一套外参和 z 带。最近回波落在带外的束 (地面、天花板) 整束作废,
    // 不让带外的远点顶替成首回波。
    if (m_matcher_cfg.match_z_filter &&
        m_matcher_cfg.match_z_max > m_matcher_cfg.match_z_min &&
        m_matcher_cfg.crop_r_valid) {
        const Eigen::Matrix3d& R = m_matcher_cfg.crop_r;
        const double z_off = m_matcher_cfg.crop_t.z();
        rays.carveable = 0;
        for (auto& r : rays.rays) {
            if (beamHasEndpoint(r.flags)) {
                const Eigen::Vector3f e = r.origin + r.range * r.dir;
                const double zf = R(2, 0) * e.x() + R(2, 1) * e.y() + R(2, 2) * e.z() + z_off;
                if (!(zf > m_matcher_cfg.match_z_min && zf < m_matcher_cfg.match_z_max)) {
                    r.flags = static_cast<uint8_t>((r.flags & static_cast<uint8_t>(~(kBeamValid | kBeamCarve))) |
                                                   kBeamFiltered);
                }
            }
            if (beamCanCarve(r.flags)) ++rays.carveable;
        }
    }
    return std::make_shared<const BeamRays>(std::move(rays));
}

// "子图 vs 先验图 的一致性观测 (只测不改)": 把子图刚性地对齐到先验图,
// 输出残余刚体变换 (Δt, Δyaw)。Δt≈0 => 两者一致; 明显非零 => 子图已经偏了。
// 先验图 = 底图 + overlay(工作站架构里的 buildAnchoredTarget, 与匹配锚定目标同源)。
void LocalizationPipeline::kickConsistencyCheck(const PoseStamped& pose) {
    bool expected = false;
    if (!m_consistency_job.compare_exchange_strong(expected, true)) return;   // 在途: 丢弃本轮
    if (m_executor) {
        rosiwit_common::JobOptions opt;
        opt.name = "submap_prior_check";
        const auto id = m_executor->submit(
            "pool", opt,
            [this, pose](rosiwit_common::CancelToken) {
                const auto t0 = std::chrono::steady_clock::now();
                checkSubmapPriorConsistency(pose);
                std::cout << "[submap-prior] check " << std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count()
                          << " ms (background)" << std::endl;
            },
            [this](rosiwit_common::JobId, bool) { m_consistency_job.store(false); });
        if (id == rosiwit_common::kInvalidJobId) m_consistency_job.store(false);
        return;
    }
    {
        std::lock_guard<std::mutex> lk(m_consistency_mu);
        m_consistency_pose = pose;
        m_consistency_pending = true;
    }
    m_consistency_cv.notify_all();
}

void LocalizationPipeline::consistencyWorker() {
#if defined(__linux__)
    setpriority(PRIO_PROCESS, 0, 10);     // 诊断任务: 与跟踪线程抢 CPU 时让路
#endif
    std::unique_lock<std::mutex> lk(m_consistency_mu);
    for (;;) {
        m_consistency_cv.wait(lk, [this] { return m_consistency_stop || m_consistency_pending; });
        if (m_consistency_stop) break;
        m_consistency_pending = false;
        const PoseStamped pose = m_consistency_pose;
        lk.unlock();
        const auto t0 = std::chrono::steady_clock::now();
        checkSubmapPriorConsistency(pose);
        std::cout << "[submap-prior] check " << std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count()
                  << " ms (background)" << std::endl;
        lk.lock();
        m_consistency_job.store(false);
    }
}

// 只在后台线程执行 (kickConsistencyCheck); pose 是投递时的位姿快照。
void LocalizationPipeline::checkSubmapPriorConsistency(const PoseStamped& pose) {
    if (!m_session_map_enabled) return;
    CloudType::Ptr sub;
    {
        std::lock_guard<std::mutex> lk(m_session_map_mu);
        if (!m_session_map.active()) return;
        sub = m_session_map.pointsWorld(pose.trans, m_session_map_match_radius);
    }
    if (!sub || sub->size() < 3000) return;
    CloudType::Ptr prior = buildAnchoredTarget(pose);
    if (!prior || prior->size() < 3000) return;
    CloudType::Ptr A = downsampleCloud(sub, 0.4);
    CloudType::Ptr B = downsampleCloud(prior, 0.4);
    if (!A || !B || A->size() < 1500 || B->size() < 1500) return;

    // 第一步: 恒等位姿下的平均最近邻距离 (0.3m 封顶)。
    // 两云一致时 ~0.05~0.15 (体素错位量级); 明显偏移时 >0.2。先量这个, 大多数帧
    // 不需要 GICP —— 2026-11-25 实测教训: 对应距离放到 1.0m 的 GICP 会沿走廊状
    // 结构"滑"出 0.5~2.0m 的假残余 (读数在 0.05 和 1.1m 之间每 3s 来回跳, 物理上
    // 不可能, 纯属局部最优), 恒等评分才是稳定可信的基准。
    pcl::KdTreeFLANN<PointType> kdt;
    kdt.setInputCloud(B);
    double sum = 0.0;
    int cnt = 0;
    std::vector<int> nn_idx(1);
    std::vector<float> nn_d2(1);
    for (const auto& p : A->points) {
        if (kdt.nearestKSearch(p, 1, nn_idx, nn_d2) > 0) {
            const double d = std::sqrt(static_cast<double>(nn_d2[0]));
            if (d <= 0.3) { sum += d; ++cnt; }
        }
    }
    if (cnt < static_cast<int>(A->size() / 4)) {
        // 3/4 的点在 0.3m 内找不到对应 -> 结构性不同 (场景真变了), 不是偏移
        std::cout << "[submap-prior] n=" << A->size() << "/" << B->size()
                  << " fit_id=n/a -> UNDECIDABLE(true-change?)" << std::endl;
        return;
    }
    const double fit_id = sum / cnt;
    if (fit_id < 0.12) {
        std::cout << "[submap-prior] n=" << A->size() << "/" << B->size()
                  << " fit_id=" << fit_id << " -> CONSISTENT" << std::endl;
        return;
    }
    // 第二步: 恒等分数差 -> 用**小对应距离**(0.35m) 的 GICP 找局部残余。
    // 对应距离小, GICP 最多滑 0.35m, 量出的 Delta 才是真实局部偏移。
    pcl::GeneralizedIterativeClosestPoint<PointType, PointType> gicp;
    gicp.setInputSource(A);
    gicp.setInputTarget(B);
    gicp.setMaximumIterations(30);
    gicp.setMaxCorrespondenceDistance(0.35);
    gicp.setTransformationEpsilon(1e-6);
    CloudType aligned;
    gicp.align(aligned);
    if (!gicp.hasConverged()) {
        std::cout << "[submap-prior] n=" << A->size() << "/" << B->size()
                  << " fit_id=" << fit_id << " -> UNDECIDABLE(no-converge)" << std::endl;
        return;
    }
    const Eigen::Matrix4f T = gicp.getFinalTransformation();
    const double dx = T(0, 3), dy = T(1, 3), dz = T(2, 3);
    const double dxy = std::sqrt(dx * dx + dy * dy);
    const double dyaw = std::atan2(T(1, 0), T(0, 0)) * 57.2957795;
    const double fit_al = gicp.getFitnessScore(0.3);
    // 分类 (2026-11-25 v2): 残差含 z —— 子图与先验的差异可能主要在垂直轴
    // (z 基准/安装高差), 只看 xy 会把「对齐良好」误标成 struct-diff。
    //   CONSISTENT : 对齐后残差已经很小 (fit_al<0.12 且 xy/z/yaw 都小)
    //   OFFSET     : 对齐显著改善 (fit_al < 0.7*fit_id) 且 xy 或 z 或 yaw 超阈
    //   UNDECIDABLE: 对齐也无改善 (两朵云结构确实不同, 真变化)
    const bool improved = (fit_al < 0.7 * fit_id);
    const bool small = (dxy < 0.10 && std::fabs(dz) < 0.10 && std::fabs(dyaw) < 1.5);
    const bool offset = improved && !small;
    const char* cls = small ? "CONSISTENT"
                    : (offset ? "OFFSET" : "UNDECIDABLE(struct-diff)");
    std::cout << "[submap-prior] n=" << A->size() << "/" << B->size()
              << " fit_id=" << fit_id << " fit_al=" << fit_al
              << " dxy=" << dxy << "m dz=" << dz << "m/" << dyaw << "deg -> "
              << cls << std::endl;
}

CloudType::Ptr LocalizationPipeline::buildJointTarget(const PoseStamped& pose) {
    return buildJointTarget(pose, nullptr);
}

CloudType::Ptr LocalizationPipeline::buildJointTarget(const PoseStamped& pose,
                                                      uint64_t* submap_epoch) {
    // ---- 子图桥接模式: 目标 = 工作图 crop + 子图【联合】 (ROLL 式联合匹配) ----
    // ★2026-11-26: 旧实现桥接时目标切成纯子图 —— 子图只含"走过的地方"(写入还
    // 停在 fitness 门后, 滞后于机器人), 行驶进入薄弱区时纯子图撑不住, fitness
    // 0.86 -> 0.33 -> LOST (实机 00:02 完整复现)。ROLL 的做法是全局图与临时图
    // 【联合】匹配: 变化区域由子图覆盖, 其余由工作图锚定, 不存在"失去约束"的
    // 空窗。桥接/锚定的差别只剩 overlay 权重, 模式切换的复杂度大幅下降。
    // ★LOST/INIT 时一律只锚工作图 (2026-11-26 现场): 子图是"本会话自己写出来的
    //   补丁", 坐标来自漂移中的位姿 —— 丢定位后还拿它当匹配目标 = 自我证实,
    //   系统可以永远锁在错误位姿里 (实机: LOST 后子图 16.8 万点, 联合目标
    //   fitness 0.19, 永远回不来)。重定位只能靠有绝对参照的工作图。
    CloudType::Ptr out(new CloudType());
    CloudType::Ptr base_crop;
    if (m_local_map) {
        {
            std::lock_guard<std::mutex> lk(m_local_map_mu);
            base_crop = m_local_map->getLocalMap(pose);
        }
        // ★2026-11-29: 与 OPEN 同口径, 底图 crop 也实时剔除判死点。
        //   (历史实现漏了这一步, 死点会一直留在桥接目标里。)
        const size_t pre = base_crop ? base_crop->size() : 0;
        if (m_maintainer) base_crop = m_maintainer->filterUnmatchable(base_crop);
        if (m_maintainer) {
            std::ostringstream tb;
            tb << "[TargetBuild] pre=" << pre
               << " removed=" << (pre - (base_crop ? base_crop->size() : 0))
               << " pose=(" << pose.trans.x() << ", " << pose.trans.y() << ") joint=1";
            std::cout << tb.str() << std::endl;
        }
        if (base_crop && !base_crop->empty()) *out += *base_crop;
    }
    const uint64_t epoch_before = m_submap_epoch.load();
    {
        std::lock_guard<std::mutex> lk(m_session_map_mu);   // 与 reset/update 互斥
        CloudType::Ptr sub = m_session_map.pointsWorld();
        if (sub && !sub->empty()) *out += *sub;
    }
    // 子图在构建期间被修正: 记录旧代, 帧边界会拒绝这份目标并立即重建.
    if (submap_epoch) *submap_epoch = epoch_before;
    if (!out->empty()) out = downsampleCloud(out, 0.3);   // 并集去重
    return out;
}

CloudType::Ptr LocalizationPipeline::buildTarget(const PoseStamped& pose) {
    return buildTarget(pose, nullptr, nullptr);
}

CloudType::Ptr LocalizationPipeline::buildTarget(const PoseStamped& pose, std::vector<float>* w) {
    return buildTarget(pose, w, nullptr);
}

CloudType::Ptr LocalizationPipeline::buildTarget(const PoseStamped& pose,
                                                 std::vector<float>* w, TargetQual* qual) {
    // 走廊退化帧: 只用工作图 (底图 + 已提交的静态结构), **不把会话子图放进目标**。
    // 子图是"自己刚走过时写进去的点": 沿廊不可观测时, 它会把位姿往回对齐 (自证),
    // 表现为一直回撤。禁写 (block_map_write) 只挡了写, 挡不住读。
    if (wantsJointTarget()) {
        if (w) w->clear();          // 联合目标 (底图∪子图) 没有 w 通道, 也没有旁算通道: 诊断量报未知
        if (qual) *qual = TargetQual{};
        return buildJointTarget(pose);
    }
    return buildAnchoredTarget(pose, w, qual);
}

void LocalizationPipeline::applyTargetToMatcher(IScanMatcher& m, const CloudType::Ptr& target,
                                                const std::vector<float>& w) {
    applyTargetToMatcher(m, target, w, TargetQual{});
}

void LocalizationPipeline::applyTargetToMatcher(IScanMatcher& m, const CloudType::Ptr& target,
                                                const std::vector<float>& w, const TargetQual& qual) {
    // buildAnchoredTarget 的返回值 = 局部地图提供者按 local_map.voxel_resolution 降采样过的裁剪,
    // 再经维护器的有效性过滤 (只剔除)。只有 keyframe_submap 的 getLocalMap 保证降采样
    // (其它提供者不保证), 且分辨率与配准器的**目标**分辨率一致时, 才告诉配准器别再降采样
    // (也只有这时 w / 旁算通道与点同 index, 才能一起交给配准器)。0 = 原始点云, 也算一致。
    const bool voxelized = (m_local_map_name == "keyframe_submap" &&
                            std::fabs(m_local_map_cfg.voxel_resolution -
                                      m_matcher_cfg.targetVoxel()) < 1e-9);
    if (voxelized && target && w.size() == target->size())
        m.setTargetVoxelized(target, w, qual);
    else if (voxelized)
        m.setTargetVoxelized(target);
    else
        m.setTarget(target);
}

CloudType::Ptr LocalizationPipeline::buildAnchoredTarget(const PoseStamped& pose) {
    return buildAnchoredTarget(pose, nullptr, nullptr);
}

CloudType::Ptr LocalizationPipeline::buildAnchoredTarget(const PoseStamped& pose, std::vector<float>* w) {
    return buildAnchoredTarget(pose, w, nullptr);
}

CloudType::Ptr LocalizationPipeline::buildAnchoredTarget(const PoseStamped& pose,
                                                         std::vector<float>* w, TargetQual* qual) {
    CloudType::Ptr target;
    {
        std::lock_guard<std::mutex> lk(m_local_map_mu);
        target = m_local_map->getLocalMap(pose);
    }
    // [LocProbe] 诊断: 局部地图到底取到多少点 (NO Effective Points 排查)
    {
        static std::atomic<int> probe_n{0};   // 后台建目标线程也会调, 计数原子化
        if ((probe_n.fetch_add(1) + 1) % 50 == 0) {   // 5s 一条: 100Hz 输出下 1Hz 仍然太吵
            std::cout << "[LocProbe] local_map_points=" << (target ? target->size() : 0)
                      << " pose=(" << pose.trans.x() << ", " << pose.trans.y() << ")"
                      << " local_map_name=" << m_local_map_name << std::endl;
        }
    }
    if (w) w->clear();
    if (qual) *qual = TargetQual{};
    if (!m_maintainer) return target;
    // 有效性过滤 (2026-12-27, 任务书第 6 节: 升降级必须双向传播): 每一条建目标的路径都在这里剔掉
    // 不可匹配的点 —— 判死、跌破门限、apply 下被隔离的易变点 —— 不等 provider 更新 (W08: 退出匹配立即生效)。
    // keepMatchable 顺带按账本写 w 与旁算通道 (observe 下用旁算的 V); 它返回 false (没有通道) 时按体素快照剔。
    const size_t pre = target ? target->size() : 0;
    std::vector<float> target_w;
    TargetQual target_qual;
    bool kept = false;
    if (w && target && !target->empty())
        kept = m_maintainer->keepMatchable(target, target_w, target_qual.q, target_qual.anchor);
    if (!kept) target = m_maintainer->filterUnmatchable(target);
    // [TargetBuild] 每次建目标都打 (目标按 cache_move 重建半径滚动, 行驶中约 20s 一次):
    //   这份裁剪里有多少点因账本判死 / 退出匹配而被剔除 —— "账本是否在侵蚀底图"在匹配目标上的直接度量
    //   (tools/drive_report.py)。上面的 [LocProbe] 是每 50 次采样一条的裁剪点数, 不能和之后
    //   某帧的 target_points 配对: 两个数常常来自不同位置的两份裁剪。
    std::ostringstream tb;
    tb << "[TargetBuild] pre=" << pre << " removed=" << (pre - (target ? target->size() : 0))
       << " pose=(" << pose.trans.x() << ", " << pose.trans.y() << ")";
    std::cout << tb.str() << std::endl;
    // ★w-map (2026-11-26): 匹配目标 = 工作图本体, 不再有独立的 overlay 增量层。
    // 提交的新结构只记账; 达到匹配资格才进 provider (维护器的资格通知), 载图时的门同一个 (mapPointMatchable)。
    // 配准锚定按 w 加权 (anchorOk 的 static_support 判据 + [quality] sup= 字段)。
    // w 走并行数组 (与点同 index), 不占用 intensity。
    if (w && kept && target && target_w.size() == target->size()) {
        *w = std::move(target_w);
        if (qual) *qual = std::move(target_qual);
    }
    return target;
}

bool LocalizationPipeline::tryBoundedRecovery(const CloudType::Ptr& scan) {
    // 出口重锁: 在推算位姿附近做有界局部多起点配准(优于全局检索; 叠加层帮助在新货环境重锁)
    if (!m_local_map || !m_matcher) return false;
    CloudType::Ptr target;
    {
        std::lock_guard<std::mutex> lk(m_local_map_mu);
        target = m_local_map->getLocalMap(m_pose);
    }
    if (m_maintainer) target = m_maintainer->filterUnmatchable(target);
    // w-map 模式: overlay 点已经通过资格通知并进工作图 (getLocalMap 里就有),
    // 不能再单独取一遍 —— getOverlay() 会拿维护器主锁, 而写账本实测 30~550ms;
    // 跟踪线程 (本函数) 在"判丢恢复"时最不能等这把锁.
    if (m_maintainer && !m_maintainer->baseEmbedded()) {
        CloudType::Ptr ov = m_maintainer->getOverlay(m_pose);
        if (ov && !ov->empty()) *target += *ov;
    }
    if (!target || target->empty()) return false;
    m_matcher_aux->setTarget(target);   // aux: 不碰跟踪目标 (双缓冲)

    // ★网格搜索恢复 (2026-11-26): 以当前位姿为中心, 扫描对工作图 2D 栅格做
    //   暴力平移×旋转搜索 (稠密栅格打分, 不用 GICP), 取前 K 个候选做 GICP 精配。
    //   旧实现 27 起点 (±1.5m/±10°) 每点一次完整 GICP (170ms~1.8s), 3s 预算内
    //   跑不完, 且搜不到 2~3m 级的位姿误差 —— 实机"判丢后永远恢复不了"的根因。
    //   接受线 = global.relocation_fitness (与二阶段全局重定位同一条线)。
    const auto t0 = std::chrono::steady_clock::now();
    const double bar = m_global_cfg.relocation_fitness;
    PoseStamped best;
    double best_fit = -1.0;
    bool found = false;

    const double R = std::max(1.0, m_global_cfg.grid_radius);
    const double cell = std::max(0.1, m_global_cfg.grid_cell);
    const double step_xy = std::max(0.1, m_global_cfg.grid_step_xy);
    const double yaw_step = std::max(1.0, m_global_cfg.grid_yaw_step_deg);
    const int K = std::max(1, m_global_cfg.grid_candidates);
    const double min_score = m_global_cfg.grid_min_score;

    // 1) 工作图 2D 稠密栅格 (以位姿为中心; 只取扫描高度带, 去地面/天花板)
    const double half = R + 60.0;
    const int GW = static_cast<int>(2.0 * half / cell) + 1;
    const double ox = m_pose.trans.x() - half, oy = m_pose.trans.y() - half;
    std::vector<uint8_t> grid(static_cast<size_t>(GW) * static_cast<size_t>(GW), 0);
    // 候选合理性 (2026-12-03): 同一遍建"机器人高度带"的占用栅格, 剔除落在
    // 货架/实心结构里的候选 (实机 13:16 假锁进货架内部)。
    RecoverySanity sanity;
    {
        RecoverySanityConfig sc;
        sc.solid_cells = m_global_cfg.grid_solid_cells;
        sc.near_weight = m_global_cfg.grid_near_weight;
        sanity.configure(sc);
        sanity.resize(GW, GW, ox, oy, cell);
    }
    const double zlo = m_pose.trans.z() - 0.85, zhi = m_pose.trans.z() + 0.55;
    size_t occupied = 0;
    for (const auto& p : target->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        if (p.z < zlo || p.z > zhi) continue;
        const int ix = static_cast<int>(std::floor((p.x - ox) / cell));
        const int iy = static_cast<int>(std::floor((p.y - oy) / cell));
        if (ix < 0 || iy < 0 || ix >= GW || iy >= GW) continue;
        sanity.addPoint(p.x, p.y);
        uint8_t& c =
            grid[static_cast<size_t>(iy) * static_cast<size_t>(GW) + static_cast<size_t>(ix)];
        if (!c) {
            c = 1;
            ++occupied;
        }
    }
    if (occupied < 100) {
        diag::log('W', "LocPipeline", "grid recovery: working map empty near pose -> skip");
        return false;
    }
    // 2) 扫描 -> 水平系 (用预测姿态的倾斜), 取 xy (yaw 由搜索覆盖)
    std::vector<float> px, py;
    {
        const size_t stride = std::max<size_t>(1, scan->size() / 2000);
        px.reserve(2200);
        py.reserve(2200);
        for (size_t i = 0; i < scan->size(); i += stride) {
            const auto& p = scan->points[i];
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            const V3D q = m_pose.rot * V3D(p.x, p.y, p.z);
            if (q.head<2>().squaredNorm() < 0.25) continue;   // 机身自身
            px.push_back(static_cast<float>(q.x()));
            py.push_back(static_cast<float>(q.y()));
        }
    }
    if (px.size() < 100) return false;
    const int npts = static_cast<int>(px.size());
    const int cstride = std::max(1, npts / 400);
    const double gx = m_pose.trans.x(), gy = m_pose.trans.y();
    auto scoreAt = [&](double dx, double dy, double ca, double sa, int stride) {
        int hit = 0, tot = 0;
        for (int i = 0; i < npts; i += stride) {
            const double rx = ca * px[i] - sa * py[i] + gx + dx;
            const double ry = sa * px[i] + ca * py[i] + gy + dy;
            const int ix = static_cast<int>(std::floor((rx - ox) / cell));
            const int iy = static_cast<int>(std::floor((ry - oy) / cell));
            ++tot;
            if (ix >= 0 && iy >= 0 && ix < GW && iy < GW &&
                grid[static_cast<size_t>(iy) * static_cast<size_t>(GW) +
                     static_cast<size_t>(ix)])
                ++hit;
        }
        return tot ? static_cast<double>(hit) / tot : 0.0;
    };
    // 3) 粗搜索: ±R 平移 × 当前航向邻域 yaw (先用子集打分)
    //    有界局部恢复不是全局重定位: 姿态由 IMU/里程计连续跟踪, 不应在长走廊/对称场景里
    //    翻到 ±180° 的几何别名 (实机 17:28 机器人静止时被判到 18m/180° 外的对称解).
    //    大角度航向恢复交给二阶段全局重定位; 这里复用 seed_max_yaw_deg (默认 15°) 作范围.
    struct Cand {
        double score;
        double dx, dy, dyaw;
    };
    std::vector<Cand> cands;
    const int nxy = static_cast<int>(std::ceil(R / step_xy));
    const double yaw_limit = std::max(0.0, m_global_cfg.seed_max_yaw_deg);
    const int nyaw = static_cast<int>(std::ceil(yaw_limit / yaw_step));
    for (int ky = -nyaw; ky <= nyaw; ++ky) {
        const double dyaw = ky * yaw_step;
        if (std::fabs(dyaw) > yaw_limit + 1e-9) continue;
        const double a = dyaw * M_PI / 180.0;
        const double ca = std::cos(a), sa = std::sin(a);
        for (int ix = -nxy; ix <= nxy; ++ix) {
            for (int iy = -nxy; iy <= nxy; ++iy) {
                const double sc = scoreAt(ix * step_xy, iy * step_xy, ca, sa, cstride);
                if (sc >= min_score) cands.push_back({sc, ix * step_xy, iy * step_xy, dyaw});
            }
        }
    }
    if (cands.empty()) {
        diag::log('I', "LocPipeline", "grid recovery: no candidate -> global relocalization");
        return false;
    }
    // 4) 前 300 个用全点重评, 非极大值抑制取前 K
    std::sort(cands.begin(), cands.end(),
              [](const Cand& a, const Cand& b) { return a.score > b.score; });
    if (cands.size() > 300) cands.resize(300);
    for (auto& c : cands) {
        const double a = c.dyaw * M_PI / 180.0;
        c.score = scoreAt(c.dx, c.dy, std::cos(a), std::sin(a), 1);
    }
    std::sort(cands.begin(), cands.end(),
              [](const Cand& a, const Cand& b) { return a.score > b.score; });
    std::vector<Cand> picked;
    for (const auto& c : cands) {
        bool dup = false;
        for (const auto& k : picked) {
            const double dxy = std::hypot(c.dx - k.dx, c.dy - k.dy);
            const double dyw = std::fabs(c.dyaw - k.dyaw);
            if (dxy < 0.8 && dyw < 20.0) {
                dup = true;
                break;
            }
        }
        if (!dup) {
            picked.push_back(c);
            if (static_cast<int>(picked.size()) >= K) break;
        }
    }
    const double ms_grid =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    // 5) GICP 精配
    double best_score = -1e9;
    int solid_skipped = 0;
    for (const auto& c : picked) {
        PoseStamped g = m_pose;
        g.trans.x() += c.dx;
        g.trans.y() += c.dy;
        g.rot = Eigen::AngleAxisd(c.dyaw * M_PI / 180.0, V3D::UnitZ()).toRotationMatrix() *
                m_pose.rot;
        planarizePose(g);
        // 候选中心落进货架/实心区 -> 物理上不可能, 不浪费一次 GICP
        if (sanity.isSolid(g.trans.x(), g.trans.y())) {
            ++solid_skipped;
            continue;
        }
        MatchResult r;
        if (m_matcher_aux->match(scan, g, r) && r.converged) {
            planarizePose(r.pose);
            // 精配后也可能被拉进实心区: 同样剔除
            if (sanity.isSolid(r.pose.trans.x(), r.pose.trans.y())) {
                ++solid_skipped;
            } else {
                // fitness 相近时优先离预测近的候选 (score = fitness - w·dist/R)
                const double sc = sanity.score(r.fitness, std::hypot(c.dx, c.dy), R);
                if (sc > best_score) {
                    best_score = sc;
                    best_fit = r.fitness;
                    best = r.pose;
                    found = true;
                }
            }
        }
        const double ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        if (best_fit >= 0.97 || ms > 3000.0) break;
    }
    {
        std::ostringstream os;
        os << "grid recovery: grid_ms=" << ms_grid << " cands=" << cands.size()
           << " picked=" << picked.size() << " solid_skipped=" << solid_skipped
           << " best=" << best_fit << " bar=" << bar;
        diag::log(found ? 'I' : 'W', "LocPipeline", os.str());
    }
    if (!found || best_fit < bar) {
        // 失败可见: 恢复试过但没到接受线 -> 放行给二阶段全局重定位
        diag::log('I', "LocPipeline", "bounded recovery failed (best=" +
                  std::to_string(best_fit) + " bar=" + std::to_string(bar) +
                  ") -> global relocalization");
        return false;
    }
    m_out_lim_bypass = true;
    m_pose = best;
    m_pose.time = best.time;
    resetIntensityLandmarks();
    {
        std::lock_guard<std::mutex> prior_lk(m_prior_mu);
        m_prior->resetPose(m_pose);   // 保留零偏: 重定位不应清零传感器标定
    }
    {
        std::lock_guard<std::mutex> fk(m_fusion_mu);
        if (m_fusion) m_fusion->reset(m_pose);
    }
    m_monitor->reset();
    m_acq = AcquisitionState();
    m_unhealthy_streak = 0;
    m_has_cached_target = false;
    resetSessionMap();
    m_coast_count = 0;
    diag::log('I', "LocPipeline", "bounded recovery, fitness=" + std::to_string(best_fit));
    FlightRecorder::instance().event("RECOVERY", "bounded recovery fitness=" +
                                      std::to_string(best_fit));
    return true;
}

void LocalizationPipeline::tryApplyCorridorRelock(double now) {
    if (m_corridor_estimator_mode == CorridorLongitudinalMode::MultiHypothesis) return;
    if (!m_corridor_worker) return;
    if (!m_initialized.load() || m_status.load() != LOCALIZED) return;
    CorridorRelockResult r;
    if (!m_corridor_worker->take(r)) return;
    if (!corridorRelockResultCurrent(r, m_corridor_epoch, m_corridor_pose_version,
                                     m_global_generation.load(), now,
                                     m_corridor_relock_cfg.max_age_s,
                                     m_maintainer ? m_maintainer->targetRevision() : 0)) {
        return;   // 旧图/旧走廊段/旧位姿参考/超时: 不改位姿
    }
    const auto& cfg = m_corridor_relock_cfg;
    const bool shadow = r.probe && cfg.stall != SlipMode::Apply;
    const bool confirmed = r.axis_candidate && !shadow &&
        r.fitness_refined >= std::max(m_global_cfg.relocation_fitness,r.fitness_now-.01) &&
        m_axis_confirmation.add(r, std::max(12., 4*cfg.period_s));
    if (r.probe || r.axis_candidate) {
        diag::log('I', "LocPipeline", "corridor probe=" + std::to_string(r.probe) +
                  " axis_gain=" + std::to_string(r.axis_gain) + " confirmed=" + std::to_string(confirmed));
    }
    if (shadow || (r.axis_candidate && (cfg.axis != SlipMode::Apply || !confirmed))) return;
    const double bar = std::max(m_global_cfg.relocation_fitness,
                                r.axis_candidate ? r.fitness_now - .01 : r.fitness_now + cfg.gain);
    if (r.fitness_refined < bar) {
        diag::log('I', "LocPipeline",
                  "corridor relock rejected: fit=" + std::to_string(r.fitness_refined) +
                      " < bar=" + std::to_string(bar));
        return;
    }
    // 合理性: 用机器人自身位移分解 (纵向/横向/高度/倾斜), 不用含地图原点杠杆臂的 t_corr.
    CorridorRelockGeometry g;
    g.valid = true;
    g.along = r.offset_along;
    g.lateral = r.offset_lateral;
    g.vertical = r.offset_vertical;
    g.yaw_deg = r.yaw_deg;
    g.tilt_deg = r.tilt_deg;
    if (!corridorRelockGeometryOk(g, m_corridor_relock_cfg)) {
        diag::log('I', "LocPipeline",
                  "corridor relock rejected: along=" + std::to_string(g.along) +
                      " lat=" + std::to_string(g.lateral) +
                      " vert=" + std::to_string(g.vertical) +
                      " yaw=" + std::to_string(g.yaw_deg) +
                      " tilt=" + std::to_string(g.tilt_deg));
        return;
    }
    if (!applyCorridorOffset(now, r)) return;
    // 重锁算一次锚, 但机器大概率仍在走廊里: 保留 Corridor 状态, 只清累计量。
    // 若像绝对重锚那样整体 reset 成 Normal, 随后 ~10 帧 + 2m 的退化段会重新
    // 打开写图/联合目标, 自证问题又回来 (2026-11-30 复核)。
    m_corridor.onAnchor();
    m_suspect_since = now;
    m_last_probe = now;
    m_last_corridor_submit_t = now;
    m_last_corridor_submit_travel = 0.0;
    diag::log('I', "LocPipeline",
              "corridor relock applied: along=" + std::to_string(r.offset_along) +
                  " yaw=" + std::to_string(r.yaw_deg) +
                  " fit=" + std::to_string(r.fitness_refined));
}

bool LocalizationPipeline::applyCorridorOffset(double now, const CorridorRelockResult& r) {
    // 后台解是沿走廊的增量。上一帧输出还没包含 (last, now] 的运动。
    if (!m_prior || m_reanchor_rollback.valid || m_elevator_active.load() ||
        m_elevator_lock.load() || m_elevator_2d_primary.load() ||
        m_elevator_phase.load() != static_cast<int>(ElevatorHandoverPhase::Off) ||
        !std::isfinite(now) || !r.weak_dir.allFinite() || r.weak_dir.head<2>().norm() < 1e-6 ||
        !std::isfinite(r.offset_along) || !std::isfinite(r.yaw_deg)) return false;
    PoseStamped np;
    {
        std::lock_guard<std::mutex> lk(m_prior_mu);
        np = m_prior->predict(now);
    }
    if (!np.trans.allFinite() || !np.rot.allFinite()) return false;
    np.time = now;
    planarizePose(np);
    np.trans.head<2>() += r.weak_dir.head<2>().normalized() * r.offset_along;
    const M3D Rz = Eigen::AngleAxisd(r.yaw_deg * M_PI / 180., V3D::UnitZ()).toRotationMatrix();
    np.rot = Rz * np.rot;
    if (m_maintainer && m_maintainer->targetRevision() != r.target_rev) return false;
    adoptPoseRelock(np, "corridor-relock", true);
    return true;
}

void LocalizationPipeline::resetCorridorBelief() {
    m_corridor_belief.reset();
    m_corridor_belief_have_guess = false;
    m_corridor_belief_last_guess_s = 0.0;
    m_corridor_belief_origin_x = 0.0;
    m_corridor_belief_origin_y = 0.0;
    m_corridor_belief_release_streak = 0;
}

bool LocalizationPipeline::corridorBaseOnlyActive() const {
    return m_corridor_base_only &&
           (m_corridor.state() == CorridorState::Corridor ||
            (m_corridor_relock_cfg.enabled && m_corridor_estimator_mode == CorridorLongitudinalMode::Legacy &&
             m_corridor_relock_cfg.stall == SlipMode::Apply &&
             m_corridor.state() == CorridorState::Suspect) ||
            (m_corridor_estimator_mode == CorridorLongitudinalMode::MultiHypothesis &&
             m_corridor_belief.active()));
}

bool LocalizationPipeline::wantsJointTarget() const {
    return m_on_submap && m_status.load() == LOCALIZED && !corridorBaseOnlyActive();
}

bool LocalizationPipeline::sessionTargetCurrent() const {
    // 从联合切回纯底图的异步过渡期，旧目标既不能写子图，也不能给自己作证。
    return !m_cached_target_joint ||
        (wantsJointTarget() && m_cached_epoch == m_submap_epoch.load());
}

void LocalizationPipeline::updateTargetAnchor(const PoseStamped& guess, const MatchResult& res,
                                               bool accepted, double innovation, double lag) {
    if (!m_local_map_cfg.anchor_hold) return;
    const bool eig_ok = !res.has_hessian ||
        res.smallest_eig_ratio >= m_local_map_cfg.anchor_min_eig_ratio;
    const bool verified = accepted && res.converged && eig_ok && std::isfinite(innovation) &&
        res.pose.rot.allFinite() && res.fitness >= m_local_map_cfg.anchor_min_fitness &&
        (m_accept_cfg.max_trans_innov <= 0.0 || innovation <= m_accept_cfg.max_trans_innov);
    if (verified) {
        m_submap_anchor = res.pose;
        m_have_submap_anchor = true;
    } else if (m_have_submap_anchor && lag > m_local_map_cfg.anchor_max_lag) {
        m_submap_anchor = guess;
    }
    // 首帧未通过时保持无锚，窗口直接跟随预测，不能把空目标的默认原点当作锚。
}

void LocalizationPipeline::resetCorridorState() {
    m_body_fixed.reset();
    m_body_fixed_block.store(false);
    m_body_candidates = m_body_background = m_body_removed = 0;
    if (m_corridor_worker) m_corridor_worker->cancel();   // 换图/绝对重锚: 在途旧结果作废
    ++m_corridor_epoch;
    ++m_corridor_pose_version;
    m_suspect_since = -1;
    m_last_probe = -1e9;
    m_axis_confirmation = {};
    m_fp.reset();
    m_fp_target.reset();
    m_quality.reset();
    m_budget = m_shadow_budget = {};
    m_slip_block.store(m_guard_mode == SlipMode::Apply);
    m_corridor.reset();
    m_corridor_out = CorridorOutput{};
    m_unhealthy_corridor_coast = false;
    m_last_corridor_submit_t = -1.0e9;
    m_last_corridor_submit_travel = 0.0;
    m_match_consensus.reset();
    m_weak_abs_filter.reset();
    resetCorridorBelief();
    resetReflectorTracking();
    m_strong_anchor_frames = 0;
}

void LocalizationPipeline::predictCorridorBelief(const PoseStamped& guess, double now) {
    (void)now;
    if (m_corridor_estimator_mode != CorridorLongitudinalMode::MultiHypothesis) return;
    if (!guess.trans.allFinite() || !std::isfinite(guess.time)) return;
    if (!m_corridor_belief.active()) {
        if (m_corridor_out.state == CorridorState::Normal) return;
        double ax = m_last_match.trans_weak_dir.x();
        double ay = m_last_match.trans_weak_dir.y();
        double n = std::hypot(ax, ay);
        if (!(n > 0.2)) {
            ax = m_corridor_out.dir_x;
            ay = m_corridor_out.dir_y;
            n = std::hypot(ax, ay);
        }
        if (!(n > 0.2) || !std::isfinite(n)) return;
        ax /= n;
        ay /= n;
        // 局部坐标: origin = 激活时位姿, s=0; 之后 s 只表示相对激活点的沿廊位移.
        m_corridor_belief_origin_x = guess.trans.x();
        m_corridor_belief_origin_y = guess.trans.y();
        const double s_guess = 0.0;
        m_belief_time = now;
        m_corridor_belief.activate(s_guess, ax, ay);
        m_corridor_belief_have_guess = true;
        m_corridor_belief_last_guess_s = s_guess;
        m_corridor_belief_release_streak = 0;
        diag::log('I', "LocPipeline",
                  "corridor belief activate: axis=(" + std::to_string(ax) + "," +
                      std::to_string(ay) + ") s=" + std::to_string(s_guess) +
                      " sigma=" + std::to_string(m_corridor_belief_cfg.init_sigma_m));
        return;
    }
    const double ax = m_corridor_belief.axisX();
    const double ay = m_corridor_belief.axisY();
    const double s_guess = corridorLocalProjection(
        guess.trans.x(), guess.trans.y(),
        m_corridor_belief_origin_x, m_corridor_belief_origin_y, ax, ay);
    if (!m_corridor_belief_have_guess) {
        m_corridor_belief_have_guess = true;
        m_corridor_belief_last_guess_s = s_guess;
        return;
    }
    const double ds = s_guess - m_corridor_belief_last_guess_s;
    const double dt = now - m_belief_time;
    if (m_slip_belief != SlipMode::Off && !(dt > 0)) return;
    m_belief_time = now;
    if (m_slip_belief != SlipMode::Off) {
        const bool use_vo = m_ground_mode == SlipMode::Apply ||
            (m_ground_mode == SlipMode::Observe && m_slip_belief == SlipMode::Observe);
        const auto e = m_quality.at(now,use_vo);
        const M3D body = guess.rot * m_fusion_cfg.r_base_lidar.transpose();
        const double proj = ax*body(0,0) + ay*body(1,0);
        const double ground_ds = e.vo_ok ? proj*e.ground*dt/(e.end-e.start) : 0;
        const bool jump = !std::isfinite(ds) || (m_corridor_belief_cfg.max_predict_step_m>0 &&
                         std::abs(ds)>m_corridor_belief_cfg.max_predict_step_m);
        auto trial = m_corridor_belief;
        trial.predictSlip(ds,ground_ds,e.vo_ok && dt<=.5, e.longitudinal_slip || !e.gyro_ok ? 1. : .25);
        if (m_slip_belief == SlipMode::Apply) {
            m_corridor_belief = std::move(trial);
            if (jump) m_corridor_belief_release_streak = 0;
            m_corridor_belief_last_guess_s = s_guess;
            return;
        }
        if (now - m_corridor_belief_log_s >= 1.) {
            m_corridor_belief_log_s = now;
            diag::log('I',"LocPipeline","slip belief trial sigma=" + std::to_string(trial.sigma()));
        }
    }
    if (!std::isfinite(ds) ||
        (m_corridor_belief_cfg.max_predict_step_m > 0.0 &&
         std::fabs(ds) > m_corridor_belief_cfg.max_predict_step_m)) {
        // 先验跳变/重锚: 旧后验不再适用, 以当前预测重新起算 (保留轴与局部原点).
        m_corridor_belief.activate(s_guess, ax, ay);
        m_corridor_belief_release_streak = 0;
        diag::log('I', "LocPipeline",
                  "corridor belief reset (prior jump ds=" + std::to_string(ds) +
                      "): s=" + std::to_string(s_guess));
    } else {
        m_corridor_belief.predict(ds);
    }
    m_corridor_belief_last_guess_s = s_guess;
}

void LocalizationPipeline::updateCorridorBeliefAfterMatch(const MatchResult& res,
                                                           const PoseStamped& guess,
                                                           const CloudType::Ptr& scan,
                                                           bool accepted, double now) {
    if (m_corridor_estimator_mode != CorridorLongitudinalMode::MultiHypothesis) return;
    // 3D 主路径拒绝/未收敛/未测得可观测性的解不能推动后验或解除纵向保护 (M03/L04).
    if (!m_corridor_belief.active()) return;
    if (!accepted || !res.converged || !res.trans_observability_valid) {
        m_corridor_belief_release_streak = 0;
        return;
    }
    // 走廊坐标系在本次走廊 episode 内固定 (轴 + 局部原点): Hessian 弱方向逐帧抖动
    // 只反映局部配准噪声, 不是走廊几何变化。坐标用局部投影 (p-origin)·axis,
    // 与地图绝对坐标无关; 新走廊/新分支在 belief release 后重新激活新的局部坐标系。
    if (!std::isfinite(res.trans_ratio) ||
        res.trans_ratio < m_corridor_belief_cfg.observable_trans_ratio) {
        m_corridor_belief_release_streak = 0;
        return;
    }
    const double ax = m_corridor_belief.axisX();
    const double ay = m_corridor_belief.axisY();
    const double s3 = corridorLocalProjection(
        res.pose.trans.x(), res.pose.trans.y(),
        m_corridor_belief_origin_x, m_corridor_belief_origin_y, ax, ay);
    const double s_guess = corridorLocalProjection(
        guess.trans.x(), guess.trans.y(),
        m_corridor_belief_origin_x, m_corridor_belief_origin_y, ax, ay);
    if (!std::isfinite(s3) || !std::isfinite(s_guess)) return;

    // 大纵向修正必须有"显著优于先验"的残差证据; 否则只是另一个稳定局部解,
    // 不进入 belief (也不允许它把后验拽过去).
    bool discriminating = true;
    const double corr = std::fabs(s3 - s_guess);
    if (m_corridor_belief_cfg.discrim_trans_m > 0.0 &&
        corr > m_corridor_belief_cfg.discrim_trans_m) {
        const double r_guess = (m_matcher && scan && !scan->empty())
                                   ? m_matcher->evaluateResidual(scan, guess) : -1.0;
        discriminating = corridorBeliefResidualEvidenceOk(corr, r_guess, res.residual,
                                                           m_corridor_belief_cfg);
    }
    if (!discriminating) {
        m_corridor_belief_release_streak = 0;
        if (now - m_corridor_belief_3d_log_s >= 1.0) {
            m_corridor_belief_3d_log_s = now;
            diag::log('I', "LocPipeline",
                      "corridor belief 3D reject (ambiguous): s3=" + std::to_string(s3) +
                          " mean=" + std::to_string(m_corridor_belief.mean()) +
                          " corr=" + std::to_string(corr));
        }
        return;
    }
    Eigen::Matrix2d C2;
    C2 << res.cov(3, 3), res.cov(3, 4), res.cov(4, 3), res.cov(4, 4);
    double var_axis = ax * ax * C2(0, 0) + 2.0 * ax * ay * C2(0, 1) + ay * ay * C2(1, 1);
    if (!corridorBeliefAxisVarianceValid(var_axis)) {
        // 轴向方差非法: 跳过本次观测并断开释放计数 (M02).
        m_corridor_belief_release_streak = 0;
        return;
    }
    const double sigma_3d = std::max(m_corridor_belief_cfg.min_meas_sigma_m,
                                     std::sqrt(var_axis));
    const double prior_mean = beliefEstimate();
    m_corridor_belief.updateGaussian(s3, sigma_3d);
    const double post_mean = m_corridor_belief.mean();
    // 一致性用更新前的预测均值判断, 不能让本次观测先把后验拉过去再自证一致 (M03).
    const bool consistent =
        std::fabs(s3 - prior_mean) <= m_corridor_belief_cfg.consistency_m;
    if (consistent && m_corridor_belief.confident()) {
        ++m_corridor_belief_release_streak;
    } else {
        m_corridor_belief_release_streak = 0;
    }
    if (now - m_corridor_belief_3d_log_s >= 1.0) {
        m_corridor_belief_3d_log_s = now;
        diag::log('I', "LocPipeline",
                  "corridor belief 3D update: s3=" + std::to_string(s3) +
                      " mean=" + std::to_string(post_mean) +
                      " sigma=" + std::to_string(m_corridor_belief.sigma()) +
                      " peak=" + std::to_string(m_corridor_belief.peakMass()) +
                      " conf=" + std::to_string(m_corridor_belief.confident() ? 1 : 0) +
                      " release=" + std::to_string(m_corridor_belief_release_streak));
    }
    if (corridorBeliefReleaseReady(accepted, res.converged, consistent,
                                   m_corridor_belief.confident(),
                                   m_corridor_out.state == CorridorState::Normal,
                                   m_corridor_belief_release_streak,
                                   m_corridor_belief_cfg.release_frames)) {
        diag::log('I', "LocPipeline",
                  "corridor belief release (3D observable & consistent)");
        resetCorridorBelief();
    }
}

void LocalizationPipeline::resetReflectorTracking() {
    m_landmark_consistency.reset();
    m_reflector_motion.reset();
    m_reflector_axis.setZero();
    m_corridor_evidence.reset();
    m_reflector_slip_stamp.store(-1e9);
}

void LocalizationPipeline::resetIntensityLandmarks() {
    // 判丢/重定位/重锚前先保存当前会话学到的 landmark; 否则 LOST 会把
    // 走廊反光贴地图清空, 重锁后永远停在 no_landmark_map, 错锁拉不回来。
    if (m_landmarks_dirty) flushIntensityLandmarks(true);
    m_last_landmark_learning = {};
    m_landmark_static_loaded = false;
    m_landmarks_dirty = false;
    m_last_landmark_save_attempt_s = -1e9;
    if (m_intensity_landmarks) {
        m_intensity_landmarks->clear();
        if (!m_map_path.empty()) {
            const std::string lm_path = landmarkMapPath(m_map_path);
            if (m_intensity_landmarks->loadFile(lm_path)) {
                m_landmark_static_loaded = true;
                diag::log('I', "LocPipeline",
                          std::string("loaded static landmark map ") + lm_path +
                              " (pts=" + std::to_string(m_intensity_landmarks->size()) +
                              ", confirmed=" +
                              std::to_string(m_intensity_landmarks->confirmedCount(
                                  std::max(1, m_landmark_cfg.learn_min_hits))) +
                              ")");
            } else {
                const std::string cache_path = landmarkCachePath(m_map_path);
                if (m_intensity_landmarks->loadFile(cache_path)) {
                    diag::log('I', "LocPipeline",
                              std::string("loaded cached landmark map ") + cache_path +
                                  " (pts=" + std::to_string(m_intensity_landmarks->size()) +
                                  ", confirmed=" +
                                  std::to_string(m_intensity_landmarks->confirmedCount(
                                      std::max(1, m_landmark_cfg.learn_min_hits))) +
                                  ", continue learning)");
                }
            }
        }
    }
    resetReflectorTracking();
    std::lock_guard<std::mutex> lk(m_ext_landmark_mu);
    m_ext_landmark_scans.clear();
}

void LocalizationPipeline::flushIntensityLandmarks(bool force) {
    if (!m_intensity_landmarks || m_landmark_static_loaded || !m_landmarks_dirty ||
        m_map_path.empty())
        return;
    const double now = std::chrono::duration<double>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    if (!force && now - m_last_landmark_save_attempt_s < 5.0) return;
    m_last_landmark_save_attempt_s = now;
    const std::string cache_path = landmarkCachePath(m_map_path);
    const std::string tmp_path = cache_path + ".tmp";
    if (!m_intensity_landmarks->saveFile(tmp_path)) {
        std::remove(tmp_path.c_str());
        if (now - m_landmark_last_cache_log_s >= 30.0) {
            m_landmark_last_cache_log_s = now;
            diag::log('W', "LocPipeline",
                      std::string("failed to save landmark cache ") + cache_path);
        }
        return;
    }
    if (std::rename(tmp_path.c_str(), cache_path.c_str()) != 0) {
        std::remove(tmp_path.c_str());
        if (now - m_landmark_last_cache_log_s >= 30.0) {
            m_landmark_last_cache_log_s = now;
            diag::log('W', "LocPipeline",
                      std::string("failed to replace landmark cache ") + cache_path);
        }
        return;
    }
    m_landmarks_dirty = false;
    if (now - m_landmark_last_cache_log_s >= 30.0) {
        m_landmark_last_cache_log_s = now;
        diag::log('I', "LocPipeline",
                  std::string("saved landmark cache ") + cache_path +
                      " (pts=" + std::to_string(m_intensity_landmarks->size()) +
                      ", confirmed=" +
                      std::to_string(m_intensity_landmarks->confirmedCount(
                          std::max(1, m_landmark_cfg.learn_min_hits))) +
                      ")");
    }
}

void LocalizationPipeline::anchorEstimators(const PoseStamped& pose, bool preserve_motion) {
    {
        std::lock_guard<std::mutex> lk(m_prior_mu);
        if (m_prior) {
            if (preserve_motion && dynamic_cast<EkfMotionPrior*>(m_prior.get()))
                m_prior->onAnchor(pose);
            else
                m_prior->resetPose(pose);
        }
    }
    {
        std::lock_guard<std::mutex> lk(m_fusion_mu);
        if (m_fusion) {
            auto* ekf = dynamic_cast<EkfPoseFusion*>(m_fusion.get());
            if (preserve_motion && ekf) ekf->reanchorPose(pose);
            else m_fusion->reset(pose);
            m_fusion->setChi2Bypass(m_maha_bypass_frames);
        }
    }
}

void LocalizationPipeline::syncProbeAnchor(const PoseStamped& pose) {
    // 子图已在新坐标中，回滚快照和桥接状态仍须保留。禁止再用旧参考做差分或沿轴重锁。
    ++m_corridor_pose_version;
    if (m_corridor_worker) m_corridor_worker->cancel();
    m_axis_confirmation = {};
    m_corridor.onAnchor();
    resetCorridorBelief();
    m_weak_abs_filter.reset();
    m_fp.reset();
    m_fp_target.reset();
    resetReflectorTracking();
    m_match_consensus.reset();
    m_smoother.reset(pose);
    m_have_submap_anchor = false;
    m_last_accepted = pose;
    m_have_last_accepted = true;
    m_coast_count = 0;
    m_corr_prev_valid = m_escape_prev_valid = false;
    m_consistent_cnt = m_escape_cnt = 0;
    m_maha_bypass_frames = 5;
    anchorEstimators(pose, true);
}

void LocalizationPipeline::adoptPoseRelock(const PoseStamped& pose, const char* tag, bool preserve_motion) {
    // 重锚公共路径 (走廊沿轴重锁 / 大绝对修正): 位姿与它依赖的所有状态一起换掉。
    ++m_corridor_pose_version;   // 旧重锁任务的结果不能再作用于新位姿参考
    if (m_maintainer) m_maintainer->noteTrackingInterrupted();
    m_quality.reset();
    m_budget = m_shadow_budget = {};
    m_slip_block.store(m_guard_mode == SlipMode::Apply);
    m_axis_confirmation = {};
    m_fp.reset();
    m_fp_target.reset();
    if (m_corridor_worker) m_corridor_worker->cancel();
    m_out_lim_bypass = !preserve_motion;  // 走廊增量修正仍受对外输出限速约束
    m_match_consensus.reset();
    // 重锚改变了位姿参考; 旧的自学习 landmark 是基于旧位姿投出来的, 继续用会把错位
    // 地图当成锚, 立即拉回重锚前的位置. 清空后按新位姿重新确认/学习.
    resetIntensityLandmarks();
    m_pose = pose;
    m_last_accepted = pose;
    m_have_last_accepted = true;
    m_coast_count = 0;
    resetBridgeState();   // 大变化区: 位姿参考换了, 桥接状态机回到可信跟踪
    m_escape_cnt = 0;
    m_escape_prev_valid = false;
    m_has_cached_target = false;
    m_deskew_prev_valid = false;
    m_maha_bypass_frames = 5;
    m_strong_anchor_frames = 0;
    m_corr_prev_valid = false;
    m_consistent_cnt = 0;
    anchorEstimators(m_pose, preserve_motion);
    {
        std::lock_guard<std::mutex> lk(m_session_map_mu);
        if (m_session_map.active()) settleSubmap(SettleReason::Untrusted, m_pose);
    }
    // 关闭旧子图也要退出桥接，清除窗口锚和在途联合目标的代次。
    resetSessionMap();
    m_smoother.reset(m_pose);
    m_hyp.reset(m_pose);
    m_hyp_ambiguous_prev = false;
    resetCorridorBelief();
    // 这里不动走廊状态: 调用方决定是"保留走廊只清累计" (沿轴重锁, onAnchor)
    // 还是"完整重置" (绝对重锚/换图, resetCorridorState)。
    m_acq = AcquisitionState();
    m_unhealthy_streak = 0;
    diag::log('I', "LocPipeline",
              std::string("adopt relock (") + tag + ") pos=(" +
                  std::to_string(m_pose.trans.x()) + "," + std::to_string(m_pose.trans.y()) +
                  ")");
}

void LocalizationPipeline::maybeSubmitCorridorRelock(const CloudType::Ptr& scan, double now) {
    if (m_corridor_estimator_mode == CorridorLongitudinalMode::MultiHypothesis) return;
    if (!m_corridor_worker || !m_corridor_relock_cfg.enabled) return;
    if (!m_initialized.load() || m_status.load() != LOCALIZED) return;
    if (m_corridor_out.state == CorridorState::Normal) return;
    if (!m_corridor_out.degenerate || !m_last_match.converged) return;
    if (!scan || scan->empty()) return;
    // 目标必须是当前有效缓存, 且走廊里只能是底图目标 (base_only)。
    // 进入走廊那一帧 m_has_cached_target 刚被置 false, 但 m_cached_target 指针仍是
    // 旧的 joint 目标 —— 不挡的话第一次重锁会拿"自己刚写过的子图"打分 (自证)。
    if (!m_has_cached_target || m_cached_target_joint) return;
    if (!m_cached_target || m_cached_target->empty()) return;
    // 未测得平移可观测性时不能用占位弱轴发起重锁 (L04).
    if (!m_last_match.trans_observability_valid) return;
    if (m_last_match.trans_weak_dir.head<2>().norm() < 0.2) return;
    if (m_corridor_worker->busy()) return;
    const bool normal = m_corridor_out.state == CorridorState::Corridor &&
        corridorRelockSubmitDue(now, m_corridor_out.axis_travel, m_last_corridor_submit_t,
                                m_last_corridor_submit_travel, m_corridor_relock_cfg);
    const bool verify_conflict =
        m_corridor_evidence.needsRelock() &&
        now - std::max(m_last_probe, m_last_corridor_submit_t) >= m_corridor_relock_cfg.period_s;
    if (!normal && !verify_conflict &&
        !stallProbeDue(now, m_suspect_since, std::max(m_last_probe, m_last_corridor_submit_t),
                       m_corridor_relock_cfg))
        return;
    if (m_maintainer && m_cached_target_rev != m_maintainer->targetRevision()) return;
    CorridorRelockJob job;
    job.scan = scan;
    job.target = m_cached_target;   // tracking 线程持有, worker 只读快照
    job.guess = m_pose;
    job.guess.time = now;
    job.weak_dir = m_last_match.trans_weak_dir;
    job.fitness_now = m_last_match.fitness;
    job.stamp = now;
    job.generation = m_global_generation.load();   // 换图后旧结果作废 (2026-12-02 C-M2)
    job.corridor_epoch = m_corridor_epoch;
    job.pose_version = m_corridor_pose_version;
    job.probe = !normal;
    job.target_rev = m_cached_target_rev;
    if (m_corridor_worker->submit(std::move(job))) {
        if (!normal) { m_last_probe = now; return; }
        m_last_corridor_submit_t = now;
        m_last_corridor_submit_travel = m_corridor_out.axis_travel;
    }
}

bool LocalizationPipeline::acceptMatch(const MatchResult& res, const CloudType::Ptr& scan,
                                       const PoseStamped& guess, const char** reject_reason,
                                       bool* keep_prior) {
    auto reject = [&](const char* reason) {
        if (reject_reason) *reject_reason = reason;
        return false;
    };
    if (!res.converged) return reject("not_converged");
    // 走廊弱轴不可观判定: 后面的大修正证据门、平移新息门、Escape 都要用同一口径。
    const bool dir_update_active =
        m_fusion_name == "eskf" && m_fusion_cfg.trans_update_mode == 1;
    const bool belief_managed =
        m_corridor_estimator_mode == CorridorLongitudinalMode::MultiHypothesis &&
        m_corridor_belief.active();
    Eigen::Vector3d weak = Eigen::Vector3d::Zero();
    bool have_weak = false;
    if (belief_managed) {
        // 纵向多假设滤波激活时: 沿廊方向由 belief 管理, 3D 匹配只提供可观测(横向/航向)分量.
        // 沿廊的错位解不再导致整帧被拒/判 LOST, 也不能靠证据门/Escape 重置纵向.
        weak = Eigen::Vector3d(m_corridor_belief.axisX(), m_corridor_belief.axisY(), 0.0);
        if (weak.norm() > 1e-6) { weak.normalize(); have_weak = true; }
    } else if (dir_update_active) {
        weak = Eigen::Vector3d(res.trans_weak_dir.x(), res.trans_weak_dir.y(), 0.0);
        if (weak.norm() > 1e-6) { weak.normalize(); have_weak = true; }
    }
    const bool weak_unobservable =
        have_weak &&
        (belief_managed ||
         (dir_update_active &&
          (m_corridor_out.state != CorridorState::Normal ||
           (m_accept_cfg.degenerate_trans_ratio > 0.0 &&
            res.trans_ratio >= 0.0 &&
            res.trans_ratio < m_accept_cfg.degenerate_trans_ratio))));
    bool strong_anchor_bypass = false;
    if (m_strong_anchor_frames > 0) {
        --m_strong_anchor_frames;
        strong_anchor_bypass = true;
    }
    // Mahalanobis 门控: 修正量相对匹配协方差异常大 -> 判离群, 不采信
    // (协方差加下限: 匹配协方差是估计自身不确定度, 极小时会误拒正常修正)
    if (strong_anchor_bypass || m_maha_bypass_frames > 0) {
        // 注入位姿 (重定位 / 2D 约束) 后放行几帧. 理由: reset 运动先验会丢掉
        // "3D 匹配 vs IMU 先验" 的固有 roll/pitch 偏置 (~12°), 创新门限会因此
        // 每帧都拒; 而拒绝的帧不会进入 onMatch, 偏置永远学不回来 -> 死锁在 INIT.
        if (m_maha_bypass_frames > 0) --m_maha_bypass_frames;
        if (reject_reason) *reject_reason =
            strong_anchor_bypass ? "bypass_after_escape" : "bypass_after_reseed";
    } else if (m_accept_cfg.mahalanobis_gate) {
        Eigen::Matrix<double, 6, 1> e;
        poseInnovation(res.pose, guess, e);
        Eigen::Matrix<double, 6, 6> C = res.cov;
        // 新息协方差 = P_prior + R (NEES 的标准口径)。只用 R 会把"走廊里已经涨大的
        // 先验不确定度"忽略掉: 出走廊/特征处的锚回新息就是累计漂移, 会被当成离群拒掉。
        Eigen::Matrix<double, 6, 6> P_prior;
        {
            std::lock_guard<std::mutex> fk(m_fusion_mu);
            if (m_fusion && m_fusion->getCov(P_prior)) C += P_prior;
        }
        // 对应点少时 GICP 的协方差被低估 (残差平方口径), 常数 floor 会把
        // 0.04m 的正常修正判成离群 (实测旋转时连续 coast 28 帧). 这里按
        // 对应点数放大 floor: n=ref 时系数 1, n 越小越宽松 (上限 6 倍方差).
        double floor_scale = 1.0;
        if (m_accept_cfg.mahalanobis_ref_points > 0 && res.correspondences > 0) {
            floor_scale = std::min(6.0, std::max(1.0,
                static_cast<double>(m_accept_cfg.mahalanobis_ref_points) /
                static_cast<double>(res.correspondences)));
        }
        const double rf = m_accept_cfg.mahalanobis_rot_floor *
                          m_accept_cfg.mahalanobis_rot_floor * floor_scale;
        const double tf = m_accept_cfg.mahalanobis_trans_floor *
                          m_accept_cfg.mahalanobis_trans_floor * floor_scale;
        for (int k = 0; k < 3; ++k) C(k, k) += rf;
        for (int k = 3; k < 6; ++k) C(k, k) += tf;
        Eigen::LDLT<Eigen::Matrix<double, 6, 6>> ldlt(C);
        // 连续拒绝 (coast) 后门限按 ×(1 + k·coast) 放宽 (2026-11-23): 预测一旦偏出门限,
        // 即使匹配一直正确也永远被拒 -> 死锁 (实车: 1.9m 创新量 d²=17.5 对门限 16.81,
        // 卡死到人工重锁). 跟踪正常时 coast=0, 门限不变.
        const double widen = 1.0 + m_accept_cfg.mahalanobis_coast_widen * m_coast_count;
        const double d2 = e.dot(ldlt.solve(e));
        if (std::isfinite(d2) && d2 > m_accept_cfg.mahalanobis_chi2 * widen) {
            // [MahalanobisProbe] 定位"点数少时好修正被误杀": 打印创新量与协方差
            static int probe_n = 0;
            if (++probe_n % 10 == 0) {
                const double myaw = std::atan2(res.pose.rot(1, 0), res.pose.rot(0, 0));
                const double gyaw = std::atan2(guess.rot(1, 0), guess.rot(0, 0));
                std::cout << "[MahalanobisProbe] d2=" << d2
                          << " match_yaw=" << myaw * 57.2957795
                          << " guess_yaw=" << gyaw * 57.2957795
                          << " match_xy=[" << res.pose.trans.x() << "," << res.pose.trans.y() << "]"
                          << " guess_xy=[" << guess.trans.x() << "," << guess.trans.y() << "]"
                          << " rot_innov_deg=[" << e(0) * 57.2957795 << ","
                          << e(1) * 57.2957795 << "," << e(2) * 57.2957795 << "]"
                          << " trans_innov_m=[" << e(3) << "," << e(4) << "," << e(5) << "]"
                          << std::endl;
            }
            return reject("mahalanobis");
        }
        // 2026-12-03: yaw 创新门. max_rot_innov_deg 原来只解析没使用. 电梯这类退化
        // 场景里匹配器 (fitness 0.06) 单帧给出 27~32deg 的 yaw 修正却被接受,
        // 50s 内把 yaw 拉偏 34deg (remap_20261203 实测); 陀螺/轮速/AHRS 三者一致,
        // 说明匹配器的 yaw 不可信 -> 直接拒绝整帧, 让 IMU+轮速 coast, 状态按监控报 LOST.
        // 旁路帧 (reseed 后) 与 Mahalanobis 关闭时不卡.
        if (m_accept_cfg.max_rot_innov_deg > 0.0 &&
            std::fabs(e(2)) * 57.2957795 > m_accept_cfg.max_rot_innov_deg) {
            return reject("innov_yaw");
        }
        // 位置创新量绝对上限 (2026-11-23): 协方差门限在点云充分时允许 ~1.9m, 挡不住两个
        // 相似结构之间 0.5~0.9m 的"中间解" (实车推车: 输出位姿被拽歪、来回跳).
        // 同样随 coast 放宽: 真实的大偏差连续被拒几帧后仍能被接受, 不会死锁.
        // 2026-12-02: 平移退化帧只卡**可观测方向** —— 沿弱轴的位移本来就没有信息,
        // 用绝对上限卡它 = 每帧拒绝 → 位姿冻结 → 判丢 (18:15 实机)。
        // 2026-12-03: 可观帧沿弱轴的允许新息按**预测沿轴不确定度**放宽 (k·σ_pred):
        // 走廊里 P 随过程噪声增长, 出走廊/特征处沿轴新息就是累计漂移, 固定 0.6m
        // 会把锚回拒掉。可观测方向仍用 max_trans_innov。
        const Eigen::Vector3d d = e.tail<3>();
        double perp = d.norm();
        double along = 0.0;
        if (have_weak) {
            along = d.dot(weak);
            perp = (d - along * weak).norm();
        }
        double along_cap = m_accept_cfg.max_trans_innov;
        if (weak_unobservable) {
            along_cap = std::numeric_limits<double>::infinity();
        } else if (have_weak && m_accept_cfg.anchor_innov_sigma > 0.0) {
            Eigen::Matrix<double, 6, 6> P;
            bool got_p = false;
            {
                std::lock_guard<std::mutex> fk(m_fusion_mu);
                if (m_fusion && m_fusion->getCov(P)) got_p = true;
            }
            if (got_p) {
                const double var = (weak.transpose() * P.block<3, 3>(3, 3) * weak)(0, 0);
                along_cap = std::max(along_cap,
                                     m_accept_cfg.anchor_innov_sigma *
                                         std::sqrt(std::max(0.0, var)));
            }
        }
        if (!strong_anchor_bypass && m_accept_cfg.max_trans_innov > 0.0 &&
            (perp > m_accept_cfg.max_trans_innov * std::sqrt(widen) ||
             along > along_cap * std::sqrt(widen))) {
            return reject("innov_trans");
        }

    }
    // ★大修正的证据检验 (2026-11-26 实车丢定位根因, 不是门控):
    //   匹配相对预测的大跳变必须由"证据显著更优"支撑。在**预测位姿**处重新评估
    //   同一片扫描的残差: 若匹配残差没有明显低于预测残差, 说明该处环境中两个解
    //   不可区分 (底图弱覆盖区的混叠), 这帧匹配不构成跳变证据 —— 拒绝,
    //   位姿继续由运动先验推进, 等真正有区分度的视角再修正。
    //   实机: 72°/1.66m 的错解在错误位置拿到 0.80 覆盖率并被接受, 位姿被打飞。
    {
        const Eigen::Matrix3d dR_ev = res.pose.rot * guess.rot.transpose();
        const double corr_rot =
            std::acos(std::max(-1.0, std::min(1.0, (dR_ev.trace() - 1.0) * 0.5))) *
            57.2957795;
        // 走廊 mode1: 弱轴位移由 directional hold 故意不跟, 原始 3D 匹配与先验沿弱轴
        // 差 >0.8m 是预期状态, 不能当"大修正无证据"拒绝 —— 否则 coast 累积后会触发
        // Escape 把位姿瞬移到不可观的原始匹配上 (实机 0.8~0.9m 跳变)。
        const Eigen::Vector3d corr_vec = res.pose.trans - guess.trans;
        const double corr_t =
            (weak_unobservable && have_weak)
                ? consensusTranslationInnovation(corr_vec.x(), corr_vec.y(),
                                                 weak.x(), weak.y(), true)
                : corr_vec.norm();
        // 触发门槛 = 真正的"大跳变"量级 (15°/0.8m)。实测 0.4m/2° 属于正常修正,
        // 用 0.4m 做门槛会把正常修正全部拒掉 -> 位姿无法校正 -> 先验漂移自转 ->
        // 匹配更差 (2026-11-26 16:52 现场第二次丢定位就是这个原因)。
        if (!strong_anchor_bypass && (corr_rot > 15.0 || corr_t > 0.8) && m_matcher) {
            const double r_guess = m_matcher->evaluateResidual(scan, guess);
            if (r_guess > 1e-9 && res.residual > r_guess * 0.8) {
                return reject("ambiguous_no_evidence");
            }
        }
    }
    if (m_accept_cfg.mode == 0) {
        if (res.fitness >= m_accept_cfg.min_coverage) {
            if (reject_reason) *reject_reason = "accepted";
            return true;
        }
        return reject("coverage");
    }

    // mode 1: 覆盖率达标直接接受; 否则用残差 + 多帧一致性仲裁 (localization_accept.h)
    if (res.fitness >= m_accept_cfg.min_coverage) {
        m_corr_prev_valid = false;
        m_consistent_cnt = 0;
        if (reject_reason) *reject_reason = "accepted";
        return true;
    }
    const double res_icp = res.residual;
    const double res_prior = m_matcher->evaluateResidual(scan, guess);
    LowScoreEvidence ev;
    if (!residualImprovement(res_prior, res_icp, ev.improve)) return reject("residual");

    const V3D corr = res.pose.trans - guess.trans;
    bool consistent = false;
    if (m_corr_prev_valid && corr.norm() > 1e-6 &&
        (corr.dot(m_corr_prev) > 0.0 || corr.norm() < 0.02))
        consistent = true;
    m_consistent_cnt = consistent ? m_consistent_cnt + 1 : 0;
    m_corr_prev = corr;
    m_corr_prev_valid = true;

    ev.consistent_cnt = m_consistent_cnt;
    // 不打折的覆盖率 (fitness_all): 整帧扫描 (动态滤波前) 被地图解释的比例. 低分帧的匹配与打分
    // 都发生在动态滤波之后, 离地图远的点已被删掉 —— 只看剩下的点等于把反对的证据滤掉了
    // (实测位姿偏 5 m 时走廊里 89~98% 的帧照样 "被接收"). 所以它是任何低分接收的前提.
    // 不填 fitness_all 的匹配器退回用它自己的 fitness.
    ev.coverage = (res.fitness_all >= 0.0) ? res.fitness_all : res.fitness;
    const LowScoreVerdict verdict = arbitrateLowScore(
        ev, m_accept_cfg.residual_margin, m_accept_cfg.consistent_frames,
        m_accept_cfg.min_coverage);
    if (verdict == LowScoreVerdict::kUseMatch) {
        if (reject_reason) *reject_reason = "accepted";
        return true;
    }
    if (verdict == LowScoreVerdict::kKeepPrior) {
        // 预测位姿本身就是证据 (2026-12-04): 本帧算被接收, 但不采纳 ICP 的修正 ——
        // 调用方让 out_pose 取 guess. 新息门已在前面检查过 ICP 位姿, 走到这里说明它离
        // 预测位姿不远; "改善不足" 不再等于 "没有证据". 没有采纳修正, 一致性链作废.
        m_corr_prev_valid = false;
        m_consistent_cnt = 0;
        if (keep_prior) *keep_prior = true;
        if (reject_reason) *reject_reason = "accepted_at_prior";
        return true;
    }
    // [RejectProbe] 拒绝原因 (帧时间): 定位"匹配成功但不输出"时是哪道门限.
    // ROSIWIT_LOC_PROBE=1 逐帧, 否则 50 帧一条.
    static int probe_n = 0;
    if (kLocProbe || ++probe_n % 50 == 0) {
        std::ostringstream os;
        os << std::fixed << std::setprecision(3) << "[RejectProbe] t=" << res.pose.time
           << " fitness=" << std::setprecision(4) << res.fitness
           << " min_coverage=" << m_accept_cfg.min_coverage
           << " residual_improvement=" << ev.improve
           << " residual_margin=" << m_accept_cfg.residual_margin
           << " coverage=" << ev.coverage
           << " consistent_frames=" << m_consistent_cnt << "/"
           << m_accept_cfg.consistent_frames;
        std::cout << os.str() << std::endl;
    }
    return reject("consistent_frames");
}

void LocalizationPipeline::globalRelocWorker() {
    // 兼容路径 (未注入执行器): 常驻等待请求。
    while (true) {
        {
            std::unique_lock<std::mutex> lk(m_global_mu);
            m_global_cv.wait(lk, [this] {
                return m_global_stop || (m_global_request && m_global_scan_valid);
            });
            if (m_global_stop) break;
        }
        runGlobalRelocOnce();
    }
}

bool LocalizationPipeline::runGlobalRelocOnce() {
        CloudType::Ptr scan;
        uint64_t generation = 0, epoch = 0;
        {
            std::lock_guard<std::mutex> lk(m_global_mu);
            if (m_global_stop || !m_global_request || !m_global_scan_valid) return false;
            scan = m_global_scan;
            generation = m_global_scan_generation;
            epoch = m_global_scan_epoch;
            m_global_scan_valid = false;
        }
        // 仅在 m_global_mu 内调用；过期任务也不能重置新请求的重试计时。
        const auto current = [&] {
            return generation == m_global_generation.load() && epoch == m_reloc_epoch &&
                   m_global_request && !m_global_stop && !m_pending_init_valid;
        };
        if (!scan || !m_relocalizer || m_relocalizer_name == "none") {
            std::lock_guard<std::mutex> lk(m_global_mu);
            if (!current()) return true;
            m_global_request = false;
            return true;
        }
        bool ready;
        {
            std::lock_guard<std::mutex> state_lk(m_state_mu);
            if (generation != m_global_generation.load()) return true;
            ready = ensureRelocalizerMap();
        }
        if (!ready) {
            // FPFH 地图还在后台构建；保留请求，等下一帧/构建完成后重试。
            std::lock_guard<std::mutex> lk(m_global_mu);
            if (!current()) return true;
            m_global_cooldown = std::max(1, m_global_cfg.retry_interval);
            return true;
        }
        std::vector<GlobalCandidate> cands;
        const int nk = m_relocalizer->localizeTopK(
            scan, std::max(1, m_global_cfg.top_k), cands);
        if (nk <= 0) {
            std::lock_guard<std::mutex> lk(m_global_mu);
            if (!current()) return true;
            m_global_cooldown = std::max(1, m_global_cfg.retry_interval);
            // 以前这里静默返回: 现场只看得到"一直 LOST", 分不清是描述子召回失败
            // 还是候选被覆盖率/精配淘汰. 打一条便于定位 (每帧最多一条, 已节流).
            diag::log('W', "LocPipeline", "global reloc: no candidate from " +
                      m_relocalizer_name + " -> retry");
            return true;
        }
        std::sort(cands.begin(), cands.end(),
                  [](const GlobalCandidate& a, const GlobalCandidate& b) {
                      return a.score > b.score;
                  });
        // 全局粗候选不能直接当 seed：用独立 matcher 在全图目标上做精配，
        // 并检查最优/次优差异，避免在重复结构里把 top1 的错误候选锁进来。
        CloudType::Ptr global_map;
        {
            std::lock_guard<std::mutex> lk(m_state_mu);
            if (generation != m_global_generation.load()) return true;
            global_map = m_map;
        }
        // The coarse index only proposes poses. Refine against a detached, current live set.
        const auto refine_rev = m_maintainer ? m_maintainer->targetRevision() : 0;
        if (m_maintainer) {
            auto live = m_maintainer->snapshotMatchable();
            if (live) global_map = live;
        }
        PoseStamped best_pose;
        double best_fit = -1.0;
        double second_fit = -1.0;
        if (m_global_matcher && global_map && !global_map->empty()) {
            // 二级精配: 按候选裁局部子图 (整图 GICP x N 候选 = 重定位的主要耗时)
            pcl::KdTreeFLANN<PointType> gt_kdtree;
            const bool crop_target = m_global_cfg.reloc_submap_radius > 0.0;
            if (crop_target) gt_kdtree.setInputCloud(global_map);
            int refined = 0;
            for (const auto& cand : cands) {
                CloudType::Ptr target = global_map;
                if (crop_target) {
                    CloudType::Ptr sub = cropRadius(
                        gt_kdtree, global_map, cand.pose.trans, m_global_cfg.reloc_submap_radius);
                    if (sub && sub->size() >= 100) target = sub;
                }
                m_global_matcher->setTarget(target);
                MatchResult r;
                if (!m_global_matcher->match(scan, cand.pose, r) || !r.converged)
                    continue;
                ++refined;
                if (r.fitness > best_fit) {
                    second_fit = best_fit;
                    best_fit = r.fitness;
                    best_pose = r.pose;
                } else if (r.fitness > second_fit) {
                    second_fit = r.fitness;
                }
                // 提前收敛: 已经拿到"够好且和次优分得开"的候选时不再继续精配.
                // 至少精配 3 个: 候选是按**粗分**降序的, 粗分噪声大, 第 3 名精配后
                // 可能反超 (重复货架环境里这正是锁错通道的来源).
                if (refined >= 3 && best_fit >= m_global_cfg.relocation_fitness &&
                    (second_fit < m_global_cfg.relocation_fitness ||
                     best_fit - second_fit >= m_ambiguity_margin)) {
                    break;
                }
            }
        }
        if (best_fit < m_global_cfg.relocation_fitness) {
            std::lock_guard<std::mutex> lk(m_global_mu);
            if (!current()) return true;
            m_global_cooldown = std::max(1, m_global_cfg.retry_interval);
            std::ostringstream os;
            os << "global refine weak: best=" << best_fit
               << " second=" << second_fit << " -> retry";
            diag::log('W', "LocPipeline", os.str());
            return true;
        }
        const double gap = (second_fit >= 0.0) ? (best_fit - second_fit) : 1.0;
        if (second_fit >= m_global_cfg.relocation_fitness &&
            gap < m_ambiguity_margin) {
            std::lock_guard<std::mutex> lk(m_global_mu);
            if (!current()) return true;
            m_global_cooldown = std::max(1, m_global_cfg.retry_interval);
            std::ostringstream os;
            os << "global refine ambiguous: best=" << best_fit
               << " second=" << second_fit << " gap=" << gap << " -> retry";
            diag::log('W', "LocPipeline", os.str());
            return true;
        }
        {
            std::lock_guard<std::mutex> lk(m_global_mu);
            if (!current()) return true;
            if (m_maintainer && refine_rev != m_maintainer->targetRevision()) return true;
            m_pending_init = best_pose;
            m_pending_init_valid = true;
            m_pending_init_manual = false;   // 自动候选: 走输出限速, 不瞬移
            m_pending_reloc = false;
            m_global_scan_valid = false;
            m_global_request = false;
            m_global_cooldown = 0;
        }
        std::ostringstream os;
        os << "global candidate injected: best_fit=" << best_fit
           << " second=" << second_fit << " gap=" << gap;
        diag::log('I', "LocPipeline", os.str());
        FlightRecorder::instance().event("GLOBAL_SEED", os.str());
    return true;
}

void LocalizationPipeline::kickGlobalReloc() {
    if (!m_executor) {
        std::lock_guard<std::mutex> lk(m_global_mu);
        m_global_cv.notify_all();
        return;
    }
    bool expected = false;
    if (!m_global_job.compare_exchange_strong(expected, true)) return;
    rosiwit_common::JobOptions opt;
    opt.name = "global_reloc";
    const auto id = m_executor->submit(
        "pool", opt,
        [this](rosiwit_common::CancelToken) { runGlobalRelocOnce(); },
        [this](rosiwit_common::JobId, bool) {
            m_global_job.store(false);
            bool again = false;
            {
                std::lock_guard<std::mutex> lk(m_global_mu);
                again = m_global_request && m_global_scan_valid && !m_global_stop;
            }
            if (again) kickGlobalReloc();
        });
    if (id == rosiwit_common::kInvalidJobId) m_global_job.store(false);
}

// ---- 子图结算 (2026-12-01): 唯一入口 ----
// 为什么需要统一: AO7 实测跑 21 小时, 子图攒了 3.6 万点, 但底图一个体素没动
// (cells=0 / dead_base=0 / model.pts==base_pts)。原因是"结算"只存在于
// "关键帧走出覆盖区"这一条路上, 而车在原地/小范围活动时永远走不到;
// 同时"回桩/切图"这种最该结算的时刻根本没人管。
// 现在四类理由都进同一个函数, 各自计数, 现场用 loc_stats 就能看出谁在触发。
size_t LocalizationPipeline::settleSubmap(SettleReason why, const PoseStamped& at) {
    if ((m_slip_block.load() || m_body_fixed_block.load()) &&
        why != SettleReason::Untrusted && why != SettleReason::MapSwitch)
        return 0;
    const int idx = static_cast<int>(why);
    ++m_settle_calls[idx];
    if (!m_session_map.active() || m_session_map.keyframes() == 0) return 0;
    // 回滚观察窗内不结算 (2026-12-27, 任务书 4.2): 修正后的位姿还没被确认, 这段时间不把子图证据
    // 并回长期账本; 窗口结束 (确认或回滚) 之后再结算。换图/不可信的丢弃照旧。
    if (m_reanchor_rollback.valid && why != SettleReason::MapSwitch && why != SettleReason::Untrusted) {
        ++m_settle_deferred;
        return 0;
    }

    std::vector<SessionMap::EpKf> kfs;
    switch (why) {
        case SettleReason::LeavingCoverage:
            kfs = m_session_map.popLeavingKfs(at.trans);
            break;
        case SettleReason::AnchoredIdle:
            // 保留最近 settle_keep_kfs 帧作为桥接窗口, 只把更老的并回账本。
            // 原实现只留 1 帧 -> 重锚后周期结算把子图清到 ~3k 点, 下次进桥接
            // 子图为空/太薄, 必须重建 (AO7 2026-12-09 东侧主通道现场)。
            kfs = m_session_map.popAllKfs(
                /*keep_newest=*/true,
                static_cast<size_t>(std::max(1, m_settle_keep_kfs)));
            break;
        case SettleReason::Manual:
            // 手动结算保持原语义: 只留最新一帧, 把子图证据全部并回账本
            kfs = m_session_map.popAllKfs(/*keep_newest=*/true);
            break;
        case SettleReason::SessionEnd:
            kfs = m_session_map.popAllKfs(/*keep_newest=*/false);
            break;
        case SettleReason::MapSwitch:
        case SettleReason::Untrusted:
            // 2026-12-02 审计: 换图时旧图证据不跨图合并; LOST/INIT 注入与绝对重锚时帧在漂移系。
            //   两者都丢弃 (只计数不进账本), 避免 ghost 墙。
            m_session_map.popAllKfs(/*keep_newest=*/false);
            return 0;
        default:
            return 0;
    }
    size_t n = 0;
    for (auto& kf : kfs) {
        if (!m_map_update || m_maintainer_cfg.shadow) break;
        if (!kf.world || kf.world->empty()) continue;
        // 带着关键帧采集时的身份与射线 (2026-12-27): 不带当前时间, 也不重新生成单位。
        MapUpdateWorker::Job job{MapUpdateWorker::Kind::Merge, kf.pose, std::move(kf.world), {}};
        job.obs = kf.obs;
        job.rays = kf.rays;
        submitObservationJob(std::move(job));
        ++n;
    }
    m_settle_kfs[idx] += n;
    m_flush_kfs_n += n;
    if (!kfs.empty()) {
        // 结算不再清掉重锚回滚快照 (2026-12-27): 观察窗内根本不结算 (见函数开头), 走到这里说明
        // 快照已经不存在, 或者是换图/不可信的丢弃。
        bumpSubmapEpoch();
        if (!n) return 0;
        static const char* kNames[] = {"leaving", "anchored", "session_end", "map_switch", "manual"};
        // 这里数的是投递数; 真正入账的要等地图更新线程过完唯一入口 (重复的、采集时不可信的不入账),
        // 见 [maint] submit 行里的 settled_ok。
        std::cout << "[session_map] settle(" << kNames[idx] << ") " << n
                  << " kfs queued -> w ledger (total=" << m_flush_kfs_n.load()
                  << ", settled_ok=" << m_settle_accepted.load() << ")" << std::endl;
    }
    return n;
}

bool LocalizationPipeline::processLidar(const LidarFrame& f, CloudType::Ptr* body_scan) {
    if (body_scan) body_scan->reset();
    const double wall = scanWallNow();
    if (!std::isfinite(f.start_time) || !std::isfinite(f.end_time) ||
        f.end_time < 0. || f.start_time > f.end_time) return false;
    // 帧耗时分解 (frame_perf.h): 入口 -> 拿到状态锁 -> 匹配前 / 后 -> 出口 (含所有提前 return)。
    if (!m_frame_perf) m_frame_perf.reset(new FramePerf());
    struct PerfGuard {
        FramePerf* p;
        ~PerfGuard() { if (p) p->end(); }
    } perf_guard{m_frame_perf.get()};
    m_frame_perf->begin();
    // 唯一的"大状态"写入者: 整个匹配/重定位期间持 m_state_mu.
    // 高频输出 predictAt 只走 m_prior_mu, 因此不会被这里的长耗时阻塞.
    std::lock_guard<std::mutex> state_lk(m_state_mu);
    m_frame_perf->locked();
    if (f.end_time <= m_scan_watermark + 1e-6) {
        // 单个旧包不能触发时钟复位。回放重启需另一传感器也已切换到新时间轴。
        const auto aligned = [&](double t) { return t >= 0. && std::abs(t - f.end_time) < 0.25; };
        if (m_scan_watermark - f.end_time <= kScanTimeout ||
            !(aligned(m_imu_stamp.load()) || aligned(m_wheel_stamp.load()) ||
              (m_has_abs && aligned(m_abs_time)))) return false;
        advanceProbeSegment();   // 单调钟仍连续，但回放已经切到另一段扫描
        m_out_lim_valid = m_have_prev_out = m_deskew_prev_valid = false;
        m_match_consensus.reset();
        m_pose.time = f.end_time;
        {
            std::lock_guard<std::mutex> lk(m_prior_mu);
            if (m_prior) m_prior->resetPose(m_pose);
        }
        // 清除尚未进入新时间轴的辅助时钟，防止旧戳持续触发断流。
        if (!aligned(m_imu_stamp.load())) m_imu_stamp.store(-1.);
        if (!aligned(m_wheel_stamp.load())) m_wheel_stamp.store(-1.);
        {
            std::lock_guard<std::mutex> lk(m_fusion_mu);
            if (m_fusion) m_fusion->reset(m_pose);
        }
        {
            std::lock_guard<std::mutex> lk(m_snapshot_mu);
            m_scan_stamp = m_scan_wall = -1.;
            m_recovery_needed = 0;
        }
    }
    m_scan_watermark = f.end_time;
    bool confirmed = false;
    processOrderedLidar(f, confirmed, body_scan);
    const bool valid = m_map && f.cloud && !f.cloud->empty();
    updateSnapshotLocked(valid ? f.end_time : -1., wall, confirmed);
    return true;
}

void LocalizationPipeline::processOrderedLidar(const LidarFrame& f, bool& confirmed,
                                               CloudType::Ptr* output_scan) {
    // 电梯相位与姿态锁 (2026-12-09 / 2026-12-25 E01): 每帧推进"请求退出 -> ExitPending",
    // 进梯捕获 z/roll/pitch 锁, 交接结束 (确认接管 / 超时) 才释放.
    updateElevatorPhaseOnFrame(f.end_time);
    // 换图后的第一帧: 记下时间基准 (帧起始), 早于它的绝对观测属于旧图 (E03).
    // 传感器时间倒退 (use_sim_time 时钟重置 / 回放循环) 时基准跟着重置: 否则之后所有观测的时间戳
    // 都小于旧基准, 全被当成"换图前的旧观测"丢弃.
    if (m_abs_map_t0 < 0.0 || f.end_time < m_abs_map_t0) {
        if (m_abs_map_t0 >= 0.0 && f.end_time < m_abs_map_t0 && m_has_abs) {
            // 时间轴倒退：只清属于旧轴的待消费观测；新轴先于首帧 onLidar 到达的
            // onAbsolute (m_abs_time 已接近新轴时间) 不能误删。
            if (m_abs_time >= m_abs_map_t0 && m_abs_time > f.end_time) {
                m_has_abs = false;
                m_abs_time = -1.0;
            }
        }
        m_abs_map_t0 = (f.start_time >= 0.0 && f.start_time <= f.end_time) ? f.start_time : f.end_time;
    }
    m_snapshot_2d_fresh = false;
    {
        bool pending_init = false;
        bool pending_reloc = false;
        bool pending_manual = true;
        PoseStamped pending_pose;
        {
            std::lock_guard<std::mutex> lk(m_global_mu);
            pending_init = m_pending_init_valid;
            pending_reloc = m_pending_reloc;
            pending_manual = m_pending_init_manual;
            if (pending_init) pending_pose = m_pending_init;
            m_pending_init_valid = false;
            m_pending_reloc = false;
        }
        if (pending_reloc) {
            // 正常 tracking 不停：当前若已有位姿，继续用本地 GICP/运动先验；
            // 全局线程只负责在后台找候选。没有位姿时才等待全局 seed。
            m_seed_pending = false;
            m_acq = AcquisitionState();
            m_unhealthy_streak = 0;
            m_status = INIT;
        }
        if (pending_init) {
            // 手动重定位 (App/服务) 可以立刻跳到目标位姿; 全局重定位线程自己找到的
            // 候选只是**假设** —— 在重复货架环境里可能是隔壁通道 (差十几米).
            // 那种注入必须走输出限速, 不能瞬移给导航 (否则导航看到位姿瞬移会急停/窜车).
            if (pending_manual && m_fix_planar && pending_pose.trans.z() > 0.0)
                m_fixed_z = m_planar_z + pending_pose.trans.z();
            m_out_lim_bypass = pending_manual;
            // ★时间戳修复 (2026-11-26 根因): App/服务的 initial_pose 不带 stamp
            //   (t=0)。以 t=0 重锚先验/融合后, 它们的预测/历史插值从 0 基准外推,
            //   在"注入 -> 第一帧"之间凭空产生 0.5~4.5° 的 yaw 偏差 (随停留时间变化),
            //   随后系统靠收敛慢慢修正 —— 收敛期间写进子图的几度就是实机看到的
            //   "激光 vs 子图小角度 + 远处偏差 + fitness 缓慢衰减"。
            if (!(pending_pose.time > 0.0) || pending_pose.time > f.end_time + 0.5)
                pending_pose.time = f.end_time;
            m_pose = pending_pose;
            resetIntensityLandmarks();
            // 关键: 外部注入新位姿 (重定位 / 2D 约束) 后, 旧的"最近被接受位姿"
            // 锚点已经无效. 不清掉它会导致位姿被硬拉回去:
            //   1) 逸出保护在局部目标为空时 m_pose = m_last_accepted;
            //   2) coast 重锚 (m_coast_count >= N) 把 guess 拉回 m_last_accepted.
            // 实机复现: 拉偏 1m 后注入正确位姿, 下一帧又被推回旧锚点, 状态停在 INIT.
            m_last_accepted = pending_pose;
            m_have_last_accepted = false;
            m_coast_count = 0;
            m_escape_cnt = 0;               // 逃逸候选作废
            m_escape_prev_valid = false;
            m_have_submap_anchor = false;   // 子图窗口锚一起失效
            m_has_cached_target = false;   // 旧缓存目标建在旧位姿附近
            // 注入是"换了个位置"的锚: 走廊状态/累计量/重锁节流必须一起清,
            // 否则新位置还在 Corridor 里, base_only + 禁写要等 10 帧才退。
            resetCorridorState();
            m_deskew_prev_valid = false;   // 旧解的位姿不能当新解的去畸变起点
            m_yaw_trace_n = 0;             // 诊断: 逐帧 yaw 轨迹 250 帧
            if (kYawInjectDiag) {
                auto yw = [](const PoseStamped& q) {
                    return std::atan2(q.rot(1, 0), q.rot(0, 0)) * 57.2957795;
                };
                std::cout << std::fixed << std::setprecision(3)
                          << "[InjectDiag] pending_pose yaw=" << yw(pending_pose)
                          << " x=" << pending_pose.trans.x() << " y=" << pending_pose.trans.y()
                          << " t=" << pending_pose.time
                          << " | m_pose yaw=" << yw(m_pose) << " t=" << m_pose.time
                          << std::endl;
            }
            // ★重定位/位姿注入: 子图关键帧按旧解注册, 新解下不清理就是"叠图"——
            //   同一面墙在子图里两份 (相差 Δ), 联合目标两层互相打架, 且
            //   popLeavingKfs 会把两层都 mergeChunk 进 w 账本, ghost 墙永久固化。
            //   注入解也可能是错的 (混叠场景实测), 刚性搬移 (applyWorldCorrection)
            //   会把整个补丁钉到错误解上 —— 直接废弃重建最稳:
            //   注入通常发生在 LOST/INIT, 旧子图本来就不可信; 新解被接受后
            //   几帧内重积累 (open 门: LOCALIZED + accepted + fitness>=write_bar)。
            {
                std::lock_guard<std::mutex> lk(m_session_map_mu);
                if (m_session_map.active()) {
                    settleSubmap(SettleReason::Untrusted, m_pose);   // 重定位/重置前先结算
                    m_session_map.deactivate();
                }
            }
            m_reanchor_arbiter.reset();
            m_base_credible_streak = 0;
            clearReanchorRollback();
            resetBridgeState();   // 大变化区: 位姿注入后桥接状态机回到可信跟踪
            // 注入位姿后的门限放行 (见 acceptMatch): 让被 reset 掉的先验偏置重新学回来.
            m_maha_bypass_frames = 5;
            m_strong_anchor_frames = 0;
            {
                std::lock_guard<std::mutex> prior_lk(m_prior_mu);
                if (m_prior) m_prior->resetPose(pending_pose);   // 保留零偏 (重定位自转根因)
            }
            {
                std::lock_guard<std::mutex> fk(m_fusion_mu);
                if (m_fusion) {
                    m_fusion->reset(pending_pose);
                    m_fusion->setChi2Bypass(m_maha_bypass_frames);
                }
            }
            // 不 reset 创新监视器: 它统计的是"传感器 vs 地图"的固有创新特性
            // (含 3D 匹配与 IMU 在 roll/pitch 上约 12° 的固有偏差), 与位姿无关.
            // 清空后窗口内样本不足 -> d2 超过卡方门限 -> acceptMatch 每帧都拒
            // -> 无法累积 -> 状态永远停在 INIT (实测拉偏 1m 后 accepted=0 死锁).
            // 只有在换图 (setMapData) 时才需要重置.
            m_acq = AcquisitionState();
            m_unhealthy_streak = 0;
            m_inconsistent_streak = 0;
            m_scrutiny_frames = 0;
            m_corr_prev_valid = false;
            m_consistent_cnt = 0;
            m_initialized = true;
            m_status = INIT;
            m_seed_pending = true;
            m_smoother.reset(m_pose);
            m_hyp.reset(m_pose);
            m_hyp_ambiguous_prev = false;
        }
    }
    // 空帧 (自滤波剪掉全部点 / 驱动丢一帧 / 地图正在重建) **不能立刻判丢**:
    // 那会绕过 lost_patience 直接触发全局重定位, 在重复货架环境里很容易锁到
    // 错误假设 (实车 2026-11-04 15:06 位姿在 11.6m 外来回跳 -> 判丢).
    // 连续 lost_patience 帧拿不到有效数据才降级.
    // ★onLidar 开头已经持 m_state_mu (state_lk), 这里**不能**再锁一次:
    //   std::mutex 不可重入, 同一线程再 lock 一次 = 永久自锁, 整个定位管线停摆
    //   (2026-11-29 实机: slam_loc 卡在 onLidar, 帧队列积压, /lio_odom 无输出)。
    {
        CloudType::Ptr map_snap = m_map;   // state_lk 已持有
        if (!map_snap || !f.cloud || f.cloud->empty()) {
            ++m_unhealthy_streak;
            if (m_unhealthy_streak >= std::max(1, m_monitor_cfg.lost_patience) &&
                !m_elevator_2d_primary.load()) {
                if (m_status != LOST) {
                    diag::log('W', "LocPipeline",
                              "no valid scan/map for " + std::to_string(m_unhealthy_streak) +
                              " frames -> LOST");
                }
                m_status = LOST;
            }
            return;
        }
    }

    // 全局重定位不再在本地 tracking 路径里执行：由 globalRelocWorker 后台搜索，
    // 命中后通过 m_pending_init 注入；本帧继续做局部 GICP/状态机。
    // 三角描述子 (triangle_desc) 的时序确认需要**连续帧**, 而 global_scan 被
    // cooldown 节流; 所以未定位时每帧喂一次轻量 tick (其它 localizer 默认 no-op)。
    const bool reloc_tick_now = m_relocalizer && m_relocalizer_name != "none" &&
                                !m_elevator_2d_primary.load() &&
                                (!m_initialized.load() || m_status.load() != LOCALIZED);
    CloudType::Ptr body_scan;
    if (reloc_tick_now) {
        body_scan = toBodyFrame(f.cloud);
        if (body_scan && !body_scan->empty()) m_relocalizer->tick(body_scan, f.end_time);
    }
    {
        bool push_global = false;
        {
            std::lock_guard<std::mutex> lk(m_global_mu);
            if (m_global_cooldown > 0) {
                --m_global_cooldown;
            } else if (!m_pending_init_valid &&
                       (!m_initialized.load() || m_status.load() == LOST || m_global_request)) {
                // 查询点云必须与地图关键帧同系(车体系): 局部跟踪用的是 prepareScan 之后的
                // 点云, 这里不能再用原始雷达系点云 (俯装雷达差 41.67°, 描述子对不上).
                m_global_scan = body_scan ? body_scan : toBodyFrame(f.cloud);
                m_global_scan_generation = m_global_generation;
                m_global_scan_epoch = m_reloc_epoch;
                m_global_scan_valid = true;
                m_global_request = true;
                push_global = true;
            }
        }
        if (push_global) {
            // ★必须走 kickGlobalReloc(): 注入了 executor 时 (ROS1 节点就会注入) 全局重定位
            //   是提交到线程池跑的, 后台没有线程在 m_global_cv 上等; 只 notify 的话
            //   冷启动重定位永远不会执行 —— 表现为一直 relocating=1 / matching=0 /
            //   /lio_odom 无输出, 且日志里连 "global reloc: ..." 都没有 (2026-11-29 实机)。
            kickGlobalReloc();
        }
    }
    // 2D 主输出是否就绪 (2026-12-25 E10): 电梯流程内、配置要求主输出时, **首个新鲜 2D 位姿到达**才切
    // 主输出; 就绪前核心照常跑 3D (非主模式的快照/预测逻辑), ROS 侧播种要用的"发布位姿"不会断.
    // 旧实现一打开就切主输出并回 INIT, 而 ROS 播种又要等开门后发布的位姿, 双方互相等.
    PoseStamped elevator_pose;
    bool have_elevator_pose = false;
    if (m_elevator_phase.load() != static_cast<int>(ElevatorHandoverPhase::Off) &&
        elevatorPrimaryCfg()) {
        have_elevator_pose = elevator2dLidarPose(f.end_time, elevator_pose);
        if (have_elevator_pose) {
            m_elevator_2d_last_t = f.end_time;
            if (!m_elevator_2d_primary.load()) {
                m_elevator_2d_primary.store(true);
                m_handover_good = 0;
                std::cout << "[elevator] 2D ready -> primary output" << std::endl;
            }
        }
    }
    if (!m_initialized.load() && !m_elevator_2d_primary.load()) return;

    // 走廊模式: 先看后台沿轴搜索有没有新结果 (修正量作用到当前位姿, 再算 guess)。
    tryApplyCorridorRelock(f.end_time);

    PoseStamped guess;
    {
        std::lock_guard<std::mutex> prior_lk(m_prior_mu);
        guess = m_prior->predict(f.end_time);
        planarizePose(guess);   // 先验也只保留 yaw, 不回传 z/roll/pitch 漂移
        // planarizePose 已按 tilt_output 施加倾角，不能再次左乘。
    }
    // 大变化区 (2026-12-27, P4): 记下运动先验在匹配前给出的这一帧位移, 写图门前与匹配位移比较 (短窗运动一致)。
    // 此时 m_pose 还是上一帧的输出位姿。
    if (m_have_prev_out) {
        m_bridge_pred_step = guess.trans.head<2>() - m_prev_out_pose.trans.head<2>();
        m_bridge_pred_dyaw = bridgeWrap(bridgeYaw(guess.rot) - bridgeYaw(m_prev_out_pose.rot));
    }
    // 2D 主模式 (电梯/换层): 让 3D 影子从 2D 位姿出发; 输出和健康判定不跟 3D.
    if (have_elevator_pose) guess = elevator_pose;
    // coast 重锚: matcher 连续失败后先验(尤其 IMU-only)每帧漂 0.1~0.3m,
    // 漂出对应距离(2m)后 correspondences=0, 从此永久失配。连续失败超过
    // m_coast_reanchor_frames 帧时, 匹配初值改用最后被接受的位姿, 给 ICP
    // 一个未被漂移污染的起点; 匹配成功后 onMatch 会把先验拉回来。
    if (m_have_last_accepted && m_coast_count >= m_coast_reanchor_frames) {
        // 只重锚 **base 的位置**: IMU 投影积分的姿态可靠, 拉回旧姿态会让转弯永久冻住.
        // 雷达位置 = base 位置 + R·ρ (杆臂): 原地转弯时雷达绕 base 划弧, 直接把雷达
        // 平移拉回锚点会造出"位置在转前、姿态在转后"的矛盾位姿, 永远匹配不上
        // (2026-11-23 回放复现: 转到 120° 后 fitness 卡 0.47, 输出冻结).
        if (m_motion_cfg.lever_valid) {
            const V3D base_la =
                m_last_accepted.trans - m_last_accepted.rot * m_motion_cfg.lever_arm;
            guess.trans = base_la + guess.rot * m_motion_cfg.lever_arm;
        } else {
            guess.trans = m_last_accepted.trans;
        }
        guess.time = f.end_time;
    }
    // 长走廊 multi_hypothesis: 先按运动先验推进纵向 belief (本帧匹配/2D 观测稍后更新).
    predictCorridorBelief(guess, f.end_time);
    // 定位路径原来直接用原始点云做 GICP；建图前端有 IMU 去畸变, 定位路径没有,
    // 转圈时一帧 100ms 内的旋转会让扫描在时间上被拉斜, 表现为 fitness 从 0.9
    // 掉到 0.4~0.7、inlier 比例骤降, 但 accepted 仍为 1. 这里按逐点时间戳和
    // 帧首/帧末位姿先补偿到帧末坐标系.
    CloudType::Ptr ground_scan;   // 裁剪前 (含地面)，供地面约束和输出共用
    // 帧内相对运动由配准前的预测决定。配准修正只改变整帧的地图坐标。
    DeskewModel deskew_model;
    buildDeskewModel(f, guess, deskew_model);
    CloudType::Ptr scan = prepareScan(f, guess, &ground_scan, &deskew_model);
    if (output_scan) *output_scan = ground_scan;
    // Compare in the same body frame as onOdom(), before any map-based
    // filtering. A suspect raw frame must not re-enter via re-deskew or rays.
    BodyFixedGuard::Result body;
    if (m_body_fixed_mode != SlipMode::Off && m_odom_fuse && !have_elevator_pose) {
        body = m_body_fixed.inspect(scan, f.end_time, std::max(50, m_matcher_cfg.min_match_points),
                                   m_body_fixed_mode == SlipMode::Apply, m_matcher_cfg.scanVoxel());
        scan = body.scan;
    }
    m_body_candidates = body.candidates;
    m_body_background = body.background;
    m_body_removed = body.removed;
    if (m_body_fixed_block.exchange(body.block_write) != body.block_write) {
        advanceProbeSegment();
        if (m_maintainer) m_maintainer->noteTrackingInterrupted();
        diag::log('I',"LocPipeline","body_fixed block_write="+std::to_string(body.block_write)+
                  " cells="+std::to_string(body.candidates)+" background="+std::to_string(body.background)+
                  " removed="+std::to_string(body.removed));
    }
    // 动态点剔除只作用于**匹配用**扫描; 写图/子图仍用原始 scan。
    // (否则新静态结构会被自己的过滤挡住, 永远确认不了 -> 动态区无法清除。)
    CloudType::Ptr match_scan = scan;
    if (m_dynamic_filter && m_dynamic_removal_cfg.apply_to_scan) {
        match_scan = m_dynamic_filter->filterScan(scan, guess);
    }

    // [DumpTurn] (ROSIWIT_DUMP_TURN=N 时) 转弯帧 (角速度 > 0.15rad/s, 每 3 帧) 转储到
    // /tmp/slamdump_turn/f_%03d/: raw.pcd (原始扫描, curvature=逐点 ms) + scan_online.pcd
    // (在线去畸变结果) + meta.txt (帧时间/位姿/外参/裁剪/零偏) + imu.txt (±0.5s 原始 IMU)
    // + target_<k>.pcd。用途: 离线扫"点时间 vs 陀螺时间线"的偏移 τ (tools/deskew_probe),
    // 定位转弯后 yaw 误差的来源。
    static const int kDumpTurnMax = [] {
        const char* e = std::getenv("ROSIWIT_DUMP_TURN");
        return e ? std::atoi(e) : 0;
    }();
    if (kDumpTurnMax > 0 && f.cloud && !f.cloud->empty()) {
        static int turn_n = 0, turn_frame = 0, turn_tgt = 0;
        static CloudType::Ptr turn_last_target;
        static const bool turn_dir_ok = [] {
            (void)system("mkdir -p /tmp/slamdump_turn");
            return true;
        }();
        (void)turn_dir_ok;
        double rate = 0.0;
        Eigen::Vector3d bias = Eigen::Vector3d::Zero();
        {
            std::lock_guard<std::mutex> pk(m_prior_mu);
            if (m_prior) bias = m_prior->gyroBias();
        }
        {
            std::lock_guard<std::mutex> lk(m_imu_ring_mu);
            if (!m_imu_ring.empty()) rate = (m_imu_ring.back().gyro - bias).norm();
        }
        if (rate > 0.15 && ++turn_frame % 3 == 0 && turn_n < kDumpTurnMax) {
            const std::string dir = "/tmp/slamdump_turn/f_" + std::to_string(turn_n);
            (void)system(("mkdir -p " + dir).c_str());
            try {
                pcl::io::savePCDFileBinary(dir + "/raw.pcd", *f.cloud);
                pcl::io::savePCDFileBinary(dir + "/scan_online.pcd", *scan);
                std::string tgt_name = "none";
                if (m_cached_target) {
                    if (m_cached_target != turn_last_target) {
                        tgt_name = "/tmp/slamdump_turn/target_" + std::to_string(turn_tgt++) + ".pcd";
                        pcl::io::savePCDFileBinary(tgt_name, *m_cached_target);
                        turn_last_target = m_cached_target;
                    } else {
                        tgt_name = "/tmp/slamdump_turn/target_" + std::to_string(turn_tgt - 1) + ".pcd";
                    }
                }
                std::ofstream mf(dir + "/meta.txt");
                mf << std::fixed << std::setprecision(9);
                mf << "start_time " << f.start_time << "\n";
                mf << "end_time " << f.end_time << "\n";
                mf << "guess_trans " << guess.trans.transpose() << "\n";
                mf << "guess_quat " << Eigen::Quaterniond(guess.rot).coeffs().transpose() << "\n";
                mf << "prev_time " << m_deskew_prev_pose.time << "\n";
                mf << "prev_trans " << m_deskew_prev_pose.trans.transpose() << "\n";
                mf << "prev_quat " << Eigen::Quaterniond(m_deskew_prev_pose.rot).coeffs().transpose() << "\n";
                mf << "bias " << bias.transpose() << "\n";
                mf << "rate " << rate << "\n";
                mf << "matcher " << (m_matcher ? m_matcher->name() : "?") << "\n";
                mf << "target " << tgt_name << "\n";
                mf << "l2i_valid " << (m_lidar_to_imu_valid ? 1 : 0) << "\n";
                if (m_lidar_to_imu_valid)
                    for (int r = 0; r < 3; ++r)
                        for (int c = 0; c < 4; ++c) mf << m_lidar_to_imu(r, c) << (c == 3 ? '\n' : ' ');
                mf << "crop_valid " << ((m_matcher_cfg.crop_r_valid) ? 1 : 0) << "\n";
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c) mf << m_matcher_cfg.crop_r(r, c) << (c == 2 ? '\n' : ' ');
                mf << "crop_t " << m_matcher_cfg.crop_t.transpose() << "\n";
                mf << "zfilter " << (m_matcher_cfg.match_z_filter ? 1 : 0) << " "
                   << m_matcher_cfg.match_z_min << " " << m_matcher_cfg.match_z_max << "\n";
                std::ofstream ih(dir + "/imu.txt");
                ih << std::fixed << std::setprecision(9);
                ih << "bias " << bias.transpose() << "\n";
                std::lock_guard<std::mutex> lk(m_imu_ring_mu);
                for (const auto& im : m_imu_ring)
                    if (im.time >= f.start_time - 0.5 && im.time <= f.end_time + 0.5)
                        ih << im.time << " " << im.gyro.transpose() << " " << im.acc.transpose() << "\n";
            } catch (const std::exception&) {}
            std::cout << "[DumpTurn] " << (turn_n + 1) << "/" << kDumpTurnMax
                      << " rate=" << rate << " rad/s span=" << (f.end_time - f.start_time) << std::endl;
            ++turn_n;
        }
    }

    // 长走廊: 观察性判定与"禁止退化帧写图"在走廊模式里做 (见 post 阶段 m_corridor.update);
    // 沿轴搜索 (Step 3) 移到后台 worker, 不在跟踪线程里跑 —— 这里不再有窄窗网格补丁。

    // ★一阶段恢复 (2026-11-26): LOST 后先在 tracking 线程里跑网格搜索恢复
    // (以当前位姿为中心 ±radius × ±180°, 粗栅格打分 + 前K个GICP精配; 与 tracking
    // 同线程故 matcher 使用安全), 不再限定 relocalizer=none —— 之前开了 FPFH
    // 这段就被跳过, 判丢后只剩召回≈0 的全局检索, 永远恢复不了。
    // 失败后按 retry_interval 冷却, 放行给二阶段全局重定位 (globalRelocWorker)。
    if (m_initialized.load() && m_status.load() == LOST &&
        !m_elevator_2d_primary.load()) {
        bool try_now = false;
        {
            std::lock_guard<std::mutex> lk(m_global_mu);
            try_now = (m_global_cooldown == 0);
        }
        if (try_now && scan && !scan->empty()) {
            const bool recovered = tryBoundedRecovery(scan);
            {
                std::lock_guard<std::mutex> lk(m_global_mu);
                if (recovered && !m_pending_reloc) {
                    ++m_reloc_epoch;
                    m_global_request = false;
                    m_global_scan_valid = false;
                    if (!m_pending_init_manual) m_pending_init_valid = false;
                }
                if (!m_pending_reloc) m_global_cooldown = std::max(1, m_global_cfg.retry_interval);
            }
            if (!recovered) {
                // 恢复失败后主动 trim: glibc 会把临时点云留在 arena 里
                // (实机 LOST 时 RSS 涨到 2GB).
                malloc_trim(0);
            }
            if (recovered) {
                m_status = INIT;
                m_acq = AcquisitionState();
                m_unhealthy_streak = 0;
                m_initialized = true;
                m_seed_pending = false;
                m_hyp.reset(m_pose);
                m_hyp_ambiguous_prev = false;
                // 本帧后续配准必须从刚恢复的位姿出发; 继续用恢复前算好的 stale guess
                // 会把 bounded recovery 刚锁定的位姿在同帧又覆盖掉.
                guess = m_pose;
            }
        }
    }

    MatchResult res;
    // Prepare deskewed first returns at most once per scan, on demand.
    std::shared_ptr<const BeamRays> frame_beams;
    const auto beams_for_frame = [&]() {
        if (!frame_beams && f.beams) frame_beams = prepareBeams(f, deskew_model);
        return frame_beams;
    };
    PoseStamped raw_structure;
    bool use_raw_tilt = false;
    bool raw_pure = false;
    bool accepted = false;
    const char* reject_reason = "not_run";
    PoseStamped out_pose = guess;
    // 融合层 chi2/stale 拒收发生在 consensus/belief/landmark 学习更新之后：
    // 保存前态，若融合拒收则回滚这些已提交的副作用。
    PlanarMatchConsensus consensus_snapshot;
    CorridorLongitudinalBelief belief_snapshot;
    bool belief_have_guess_snapshot = false;
    double belief_last_guess_s_snapshot = 0.0;
    double belief_origin_x_snapshot = 0.0, belief_origin_y_snapshot = 0.0;
    int belief_release_snapshot = 0;
    double belief_3d_log_s_snapshot = 0.0;

    if (m_hyp.ambiguous()) {
        // 进入多假设的那一帧清一次会话图/子图锚 (位姿可能属于错误假设, 不能写图).
        // 以前**每帧**都清: 每帧拿 m_reanchor_mu + m_session_map_mu, 还会把
        // 桥接目标每帧打回 base, 和写图线程抢锁.
        if (!m_hyp_ambiguous_prev) {
            resetSessionMap();
            m_hyp_ambiguous_prev = true;
        }
        // L6 多假设: 逐假设局部配准并评分, 取最优, 淘汰落后
        const int nh = m_hyp.size();
        for (int i = 0; i < nh; ++i) {
            const PoseStamped g = m_hyp.all()[i].pose;
            if (!m_matcher_aux->usesStore()) m_matcher_aux->setTarget(buildTarget(g));
            MatchResult r;
            if (m_matcher_aux->match(scan, g, r)) m_hyp.update(i, r);   // aux: 不碰跟踪目标
        }
        const int bi = m_hyp.best();
        // prune() 会删除"落在最优后面"的假设并重建 vector —— 先按值保存最优,
        // 否则 prune 之后 m_hyp.all()[bi] 可能指向**另一个**假设, 甚至越界
        // (越界时 res.converged 保持 false, 这一帧被当成"匹配失败"计入丢失计数).
        PoseHypothesis best_h;
        const bool have_best = (bi >= 0 && bi < static_cast<int>(m_hyp.size()));
        if (have_best) best_h = m_hyp.all()[bi];
        m_hyp.prune(m_hyp_margin, m_hyp_stale);
        if (have_best) {
            res.converged = true;
            res.fitness = best_h.fitness;
            res.pose = best_h.pose;
            out_pose = best_h.pose;
            accepted = best_h.fitness >= m_accept_cfg.min_coverage;
            reject_reason = accepted ? "accepted" : "coverage";
        }
        m_has_cached_target = false;
        m_cached_target_joint = false;
    } else {
        m_hyp_ambiguous_prev = false;
        // 局部地图缓存: 位姿小幅移动(或全图)且**叠加层未变**时复用, 避免每帧重建
        // 降采样+KD-tree。之前配了维护层(m_maintainer)就直接放弃缓存 —— 但 overlay
        // 只在真正写入新点时变(revision 自增), 静态环境基本不增长; 而每帧重建 10k 目标
        // 的降采样+建树是把位姿输出拖到 10Hz 的主因之一(雷达 15.8Hz, 2026-10-17 实测)。
        // ★目标双缓冲 (2026-11-26 架构修复): 建目标 (裁剪+KD树+GICP 协方差估计,
        //   110ms~1.8s) 放后台线程, 跟踪线程只做对齐; 后台建好在**帧边界原子切换**。
        //   旧实现每移动 cache_move(0.5m) 同步重建 -> 跟踪线程周期性卡死 (预测过期/
        //   大新息), 被迫抽稀目标压延迟, 又把覆盖率评分从 0.93 拉到 0.84。
        //   重建触发 = 距当前目标中心 >= cache_move (现在是"重建半径", 15m) 或地图版本变。
        //   目标 = 工作图完整裁剪 (不抽稀)。首次/失效时同步建一次 (目标为空 = 本帧无 3D 证据, 见下 E07)。
        bool rebuild_target = false;
        // 3D 局部目标为空 (2026-12-25 E07): 本帧按"无 3D 证据"处理, 跳过匹配.
        bool target_empty = false;
        if (!m_has_cached_target) m_cached_target_joint = false;
        const PoseStamped& target_center =
            (m_local_map_cfg.anchor_hold && m_have_submap_anchor) ? m_submap_anchor : guess;
        // 帧边界: 先把维护器发布的资格变化落到 provider (升格进、降格出), 再读目标版本判失效。
        const uint64_t maint_rev = m_maintainer ? m_maintainer->targetRevision() : 0;
        applyStoreBatches();
        applyEligibilityChanges();

        // 接收后台结果、同步兜底与请求重建必须使用同一目标模式。
        const bool base_only = corridorBaseOnlyActive();
        const bool want_joint = wantsJointTarget();
        if (m_target_ready) {
            std::lock_guard<std::mutex> lk(m_target_mu);
            const bool epoch_ok = !m_spare_joint || m_spare_epoch == m_submap_epoch.load();
            const bool rev_ok = m_spare_rev == maint_rev &&
                spareShouldReplace(m_has_cached_target, m_spare_rev, m_cached_target_rev);
            if (m_spare_valid && m_matcher_spare && m_spare_joint == want_joint && epoch_ok && rev_ok) {
                m_matcher.swap(m_matcher_spare);
                m_cached_target = m_spare_target;
                m_cached_target_w = std::move(m_spare_target_w);
                m_cached_target_qual = std::move(m_spare_target_qual);
                m_cached_target_pose = m_spare_center;
                m_cached_target_rev = m_spare_rev;
                m_has_cached_target = m_spare_valid;
                m_cached_target_joint = m_spare_joint;
                m_cached_epoch = m_spare_epoch;
                if (!m_trace_voxels.empty())      // 任务书 7.3 “目标应用时刻”: 追踪的体素所在的匹配目标何时换到这个版本
                    std::cout << "[trace] target_applied rev=" << m_cached_target_rev << " joint=" << (m_spare_joint ? 1 : 0)
                              << " t=" << f.end_time << std::endl;
            }
            m_target_ready = false;
        }

        // 退化或未定位时立即停止读联合目标。正常桥接滚动淘汰关键帧只需后台刷新；
        // 重锚、回滚或丢弃子图则在变更处直接作废旧缓存。
        if (m_cached_target_joint && (base_only || m_status.load() != LOCALIZED ||
            (!want_joint && m_cached_epoch != m_submap_epoch.load()))) {
            m_has_cached_target = false;
            m_cached_target_joint = false;
        }
        if (want_joint) {
            // 桥接: 仅在目标完全失效时同步兜底 (2026-11-29 实车:
            //   每 5 帧同步重建 400~800ms -> 丢帧率 15~50%)。子图是局部补丁,
            //   目标滞后 1~2s 完全够用, 后台按 m_submap_target_refresh_s 周期重建。
            if (!m_has_cached_target) {
                rebuild_target = true;   // 换图/目标全部失效: 同步建一次兜底 (逸出保护)
            } else if (f.end_time - m_last_joint_target_req >= m_submap_target_refresh_s) {
                m_last_joint_target_req = f.end_time;
                requestTargetBuild(target_center, true);
            }
        } else {
            // OPEN 与走廊共用纯底图滚动缓存。只在目标失效时同步，移动/版本更新走后台。
            if (m_local_map_name == "global") {
                rebuild_target = false;             // matcher 自带全图 (usesStore)
            } else if (!m_has_cached_target) {
                rebuild_target = true;              // 首次 / 目标失效: 同步建一次
            } else if (m_has_cached_target) {
                const bool far = (target_center.trans - m_cached_target_pose.trans).norm() >=
                                 m_local_map_cfg.cache_move;
                const bool stale = (maint_rev != m_cached_target_rev);
                // 还在用桥接联合目标 (刚退出桥接): 尽快换回纯底图目标, 否则 fitness
                // 是自证的 (写图门由 m_cached_target_joint 互锁, 这里只负责换目标)。
                const bool wrong_mode = m_cached_target_joint;
                if (far || stale || wrong_mode) requestTargetBuild(target_center, false);
            }
        }
        if (!m_matcher->usesStore() && rebuild_target) {
            std::vector<float> target_w;
            TargetQual target_qual;
            CloudType::Ptr target = buildTarget(target_center, &target_w, &target_qual);
            // **逸出保护 (fail fast)**: 局部地图为空 => 猜测位姿已经在图外(或该处无关键帧)。
            // 以前会拿空目标去匹配: 空 KD-tree 报错、ok=0、然后运动先验继续积分 ->
            // 位姿越漂越远(实机漂到 -96m), 从此永远匹配不上, 界面上角标彻底冻结。
            // 这里回退到最近一次被接受的位姿并复位运动先验, 让下一次仍有匹配机会。
            if (!target || target->empty()) {
                // 局部地图为空 => 猜测位姿在图外 (或该处没有关键帧).
                // 旧实现 ("逸出保护") 在这里回退到最近一次被接受的位姿、复位先验/融合器并提前 return:
                // 位姿冻在旧位姿上、状态不变; 更糟的是 2D 主输出和 NDT 绝对观测都没机会执行 ——
                // 轿厢在楼层图里缺关键帧时, 即使 2D 定位有效也被一起截断, 永远停在 INIT (E07).
                // 现在当作"本帧无 3D 证据": 沿用运动预测, 继续执行 2D / 绝对观测和健康判定;
                // 没有任何证据时由健康判定如实降级 (连续 lost_patience 帧不健康 -> LOST -> 重定位).
                target_empty = true;
                m_has_cached_target = false;
            } else {
                m_cached_target = target;
                m_cached_target_w = std::move(target_w);
                m_cached_target_qual = std::move(target_qual);
                m_cached_target_pose = target_center;
                m_cached_target_rev = maint_rev;  // 构建期间的资格变化必须留给下一帧刷新
                m_has_cached_target = true;
                m_cached_target_joint = want_joint;
                if (want_joint) m_last_joint_target_req = f.end_time;
                m_cached_epoch = m_submap_epoch.load();
                applyTargetToMatcher(*m_matcher, target, m_cached_target_w, m_cached_target_qual);
            }
        }
        if (target_empty) {
            res = MatchResult{};            // 未收敛: 不参与接受判定 / 不写图
            accepted = false;
            reject_reason = "empty_target";
            out_pose = guess;
        } else {
        {
            bool bg_build = false;
            {
                std::lock_guard<std::mutex> lk(m_target_mu);
                bg_build = m_target_building;
            }
            m_frame_perf->setFlag(bg_build);     // 诊断: 这帧是否与后台建目标重叠
        }
        m_frame_perf->matchBegin();
        // 交给匹配器的猜测带上倾斜量 (planar.lock_roll_pitch=false): 求解器每帧少转这几度, 是轮数从 12 降到
        // 5~6 的主要原因。只在这里加 —— 上面的 guess 保持水平, 与输出同基准 (2026-11-27 实机回放: 把倾斜加在
        // guess 本身上时, 写图稳定性门每帧看到 2~5° 的"姿态修正"而全程关闭, 账本在行驶时一次都没被调用)。
        PoseStamped guess_m = guess;
        if (!m_lock_roll_pitch && !m_tilt_output) guess_m.rot = m_map_tilt * guess_m.rot;
        if (auto* gicp = dynamic_cast<GicpMatcher*>(m_matcher.get())) {
            BeamRays world;
            if (m_beam_visibility && f.beams) {
                const auto beams = beams_for_frame();
                if (beams) world = toWorld(*beams, guess_m.rot, guess_m.trans);
            }
            const bool stale = m_maintainer && m_cached_target_rev != m_maintainer->targetRevision();
            m_hidden_points.store(gicp->setFrameVisibility(world.rays.empty() ? nullptr : &world,
                stale ? m_maintainer->unmatchableSnapshot() : nullptr, stale ? m_maintainer->voxelSize() : 0.));
        }
        const bool ok = m_matcher->match(match_scan, guess_m, res);
        // 平面化会丢掉横滚/俯仰。原始姿态仅在最终采纳对应 3D 观测时用于学习。
        if (ok) raw_structure = res.pose;
        raw_pure = m_quality_enabled && ok && !m_cached_target_joint && !m_on_submap;
        m_frame_perf->matchEnd(res);
        if (kDumpTurnMax > 0) {
            static int turn_res_n = 0;
            if (turn_res_n < kDumpTurnMax) {
                const std::string dir = "/tmp/slamdump_turn/f_" + std::to_string(turn_res_n);
                std::ofstream mf(dir + "/meta.txt", std::ios::app);
                mf << std::fixed << std::setprecision(9);
                mf << "result_trans " << res.pose.trans.transpose() << "\n";
                mf << "result_quat " << Eigen::Quaterniond(res.pose.rot).coeffs().transpose() << "\n";
                mf << "fitness " << res.fitness << "\n";
                mf << "residual " << res.residual << "\n";
                mf << "ok " << (ok ? 1 : 0) << "\n";
                ++turn_res_n;
            }
        }
        // 2026-11-26: 4DOF 全程投影已撤销 —— 现场"运行中激光歪了修不回来"证实
        //   它会丢掉匹配的 roll/pitch 修正 (本图姿态基准 39°, 转弯后需要姿态修正)。
        //   慢漂的真正根因是账本侵蚀 (已由 view 计票修复), 无需此投影。
        // 软着陆: 目标组成刚变(锚定<->桥接)时, 匹配解可能相对预测跳 3~5°.
        // 直接把跳变写进位姿, 会让"跳变前/跳变后"写进地图的点岔开几度(实车叠图).
        // 这里把单帧修正限到 1°/5cm, 用 10 帧爬到新解; 位姿连续 -> 地图不再分两层.
        if (m_soft_land_frames > 0 && res.converged) {
            V3D dt_sl;
            double da_sl = 0.0;
            poseDelta(res.pose, guess, dt_sl, da_sl);
            const double max_t = 0.05;                       // m/frame
            const double max_a = 1.0 * M_PI / 180.0;          // rad/frame
            const double nt = dt_sl.norm();
            const bool over = (nt > max_t) || (std::fabs(da_sl) > max_a);
            if (over) {
                const double kt = (nt > 1e-9) ? std::min(1.0, max_t / nt) : 1.0;
                const double ka = (std::fabs(da_sl) > 1e-9) ? std::min(1.0, max_a / std::fabs(da_sl)) : 1.0;
                const double k = std::min(kt, ka);
                res.pose.trans = guess.trans + k * dt_sl;
                res.pose.rot =
                    guess.rot * Eigen::AngleAxisd(k * da_sl, V3D::UnitZ()).toRotationMatrix();
                planarizePose(res.pose);
            }
            --m_soft_land_frames;
        }
        // [DumpFrame] (ROSIWIT_DUMP_FRAME=1 时) 转储好帧(first fitness>=0.9 ->
        // /tmp/slamdump_good) 与坏帧 (first fitness<0.6 -> /tmp/slamdump), 离线对比
        // z 分布/覆盖率/位姿 (2026-11-23 地面裁剪与 guess 滞后对账). 默认不写盘.
        auto dump_frame = [&](const char* tag, const char* subdir) {
            const std::string dir = std::string("/tmp/") + subdir;
            (void)system(("mkdir -p " + dir).c_str());
            try {
                pcl::io::savePCDFileBinary(dir + "/scan.pcd", *scan);
                if (m_cached_target) pcl::io::savePCDFileBinary(dir + "/target.pcd", *m_cached_target);
                std::ofstream df(dir + "/poses.txt");
                df << "fitness " << res.fitness << "\n";
                df << "guess_time " << std::fixed << std::setprecision(6) << guess.time << "\n";
                df << "guess_trans " << guess.trans.transpose() << "\n";
                df << "guess_rot " << Eigen::Quaterniond(guess.rot).coeffs().transpose() << "\n";
                df << "res_trans " << res.pose.trans.transpose() << "\n";
                df << "res_rot " << Eigen::Quaterniond(res.pose.rot).coeffs().transpose() << "\n";
                df << "frame_start " << std::fixed << std::setprecision(6) << f.start_time << "\n";
                df << "frame_end " << f.end_time << "\n";
            } catch (const std::exception&) {}
            std::cout << "[DumpFrame] " << tag << " fitness=" << res.fitness
                      << " scan=" << scan->size() << std::endl;
        };
        if (kDumpFrame) {
            static bool dumped_good = false;
            static bool dumped_bad = false;
            if (scan && !scan->empty()) {
                if (!dumped_good && res.fitness >= 0.9) {
                    dumped_good = true;
                    dump_frame("good", "slamdump_good");
                }
                if (!dumped_bad && res.fitness > 0.0 && res.fitness < 0.6) {
                    dumped_bad = true;
                    dump_frame("bad", "slamdump");
                }
            }
        }
        // [DumpSeq] (ROSIWIT_DUMP_SEQ=N 时) 每 30 帧转储一帧到 /tmp/slamdump_seq/f_%03d/,
        // 最多 N 帧: scan.pcd (prepareScan 后, 与匹配器输入完全一致) + poses.txt
        // (guess/result 位姿, target 文件)。目标只在换目标时存一份 target_<k>.pcd。
        // 用途: 离线基准 —— 各 matcher (gicp/pp_icp/vgicp/fast_gicp/lio) 在同一输入上
        // 比耗时/位姿 (tools/bench_matcher)。
        static const int kDumpSeqMax = [] {
            const char* e = std::getenv("ROSIWIT_DUMP_SEQ");
            return e ? std::atoi(e) : 0;
        }();
        if (kDumpSeqMax > 0 && ok && res.converged && scan && !scan->empty()) {
            static int seq_n = 0, seq_frame = 0, seq_tgt = 0;
            static CloudType::Ptr seq_last_target;
            if (++seq_frame % 30 == 0 && seq_n < kDumpSeqMax) {
                const std::string dir = "/tmp/slamdump_seq/f_" + std::to_string(seq_n);
                (void)system(("mkdir -p /tmp/slamdump_seq " + dir).c_str());
                try {
                    pcl::io::savePCDFileBinary(dir + "/scan.pcd", *scan);
                    std::string tgt_name = "none";
                    if (m_cached_target) {
                        if (m_cached_target != seq_last_target) {
                            tgt_name = "/tmp/slamdump_seq/target_" + std::to_string(seq_tgt++) +
                                       ".pcd";
                            pcl::io::savePCDFileBinary(tgt_name, *m_cached_target);
                            seq_last_target = m_cached_target;
                        } else {
                            tgt_name = "/tmp/slamdump_seq/target_" + std::to_string(seq_tgt - 1) +
                                       ".pcd";
                        }
                    }
                    std::ofstream df(dir + "/poses.txt");
                    df << std::fixed << std::setprecision(9);
                    df << "fitness " << res.fitness << "\n";
                    df << "target " << tgt_name << "\n";
                    df << "matcher " << (m_matcher ? m_matcher->name() : "?") << "\n";
                    df << "guess_trans " << guess.trans.transpose() << "\n";
                    df << "guess_rot " << Eigen::Quaterniond(guess.rot).coeffs().transpose() << "\n";
                    df << "res_trans " << res.pose.trans.transpose() << "\n";
                    df << "res_rot " << Eigen::Quaterniond(res.pose.rot).coeffs().transpose() << "\n";
                } catch (const std::exception&) {}
                if (seq_n == 0 || (seq_n + 1) % 10 == 0)
                    std::cout << "[DumpSeq] " << (seq_n + 1) << "/" << kDumpSeqMax
                              << " fitness=" << res.fitness << std::endl;
                ++seq_n;
            }
        }
        // 匹配结果同样锁成 x/y/yaw + 固定安装姿态 (z/roll/pitch 弱观测, 不允许漂)。
        // 先按旧倾斜估计平面化，供接受判定使用；地图倾斜学习放到最终 accepted 之后，
        // 避免被拒帧/融合拒收帧污染地图倾斜状态。
        if (ok && res.converged) {
            planarizePose(res.pose);
        }
        // [LocProbe] 逐帧诊断: 帧时间 + 可见点/参与点/内点 + fitness + guess/res 完整位姿;
        // 离线对 odom 真值算每帧滞后 (/tmp/frame_lag.py). ROSIWIT_LOC_PROBE=1 逐帧,
        // 否则 50 帧一条.
        static int probe_n = 0;
        if (kLocProbe || ++probe_n % 50 == 0) {
            std::ostringstream os;
            os << std::fixed << std::setprecision(3)
               << "[LocProbe] t=" << f.end_time
               << " vis=" << res.visible << " used=" << res.correspondences
               << " inl=" << res.inliers
               << " ok=" << (ok ? 1 : 0) << " conv=" << (res.converged ? 1 : 0)
               << " fit=" << std::setprecision(4) << res.fitness
               << " fitall=" << res.fitness_all
               << " gx=" << guess.trans.x() << " gy=" << guess.trans.y()
               << " gz=" << guess.trans.z()
               << " gyaw=" << std::atan2(guess.rot(1, 0), guess.rot(0, 0)) * 57.2957795
               << " rx=" << res.pose.trans.x() << " ry=" << res.pose.trans.y()
               << " rz=" << res.pose.trans.z()
               << " ryaw=" << std::atan2(res.pose.rot(1, 0), res.pose.rot(0, 0)) * 57.2957795;
            std::cout << os.str() << std::endl;
        }
        reject_reason = ok ? "accepted" : "matcher_failed";
        // keep_prior: "预测位姿本身就是证据" 的被接收帧 —— 位姿按预测走, 不采纳 ICP 修正
        // (localization_accept.h). 融合层把它当零新息的观测: 位姿不动, 协方差按可观测方向收缩.
        bool keep_prior = false;
        accepted = ok && acceptMatch(res, match_scan, guess, &reject_reason, &keep_prior);
        const bool belief_managed_consensus =
            m_corridor_estimator_mode == CorridorLongitudinalMode::MultiHypothesis &&
            m_corridor_belief.active();
        consensus_snapshot = m_match_consensus;
        bool consensus_pending = false;
        if (accepted && !keep_prior && res.converged &&
            m_corridor_out.state != CorridorState::Normal && m_strong_anchor_frames <= 0 &&
            !belief_managed_consensus) {
            // 预测已经包含此前融合的修正。候选等待期间走拒帧预测路径，
            // 不把旧残差或预测自身当成新的独立观测。
            if (!m_match_consensus.confirm(f.end_time, guess.trans.x(), guess.trans.y(),
                                           res.pose.trans.x(), res.pose.trans.y())) {
                consensus_pending = true;
                accepted = false;
                reject_reason = "consensus_pending";
            }
        } else if (accepted && !keep_prior) {
            m_match_consensus.reset();   // Normal 区保持原行为, 进走廊后重新起算
        } else {
            m_match_consensus.cancelPending();  // 缺少独立观测时打断连续计数
        }
        use_raw_tilt = accepted && !keep_prior && res.converged;
        out_pose = (accepted && !keep_prior) ? res.pose : guess;

        // ---- 冻结逃逸 (2026-11-25) ----
        // 只在"连续 N 帧匹配结果彼此一致、且匹配质量本来就够 min_coverage"时放行一次.
        // 典型场景: 位姿偏出 max_trans_innov 后被永久拒收, 匹配却每帧稳定指向真值.
        // 错误匹配(相似结构)通常帧间乱跳, 过不了这里的"彼此一致"检查.
        if (m_accept_cfg.escape_enabled) {
            const Eigen::Vector3d esc_delta = res.pose.trans - guess.trans;
            Eigen::Vector3d esc_weak = Eigen::Vector3d::Zero();
            bool esc_have_weak = false;
            bool esc_weak_unobs = false;
            const bool belief_managed_escape =
                m_corridor_estimator_mode == CorridorLongitudinalMode::MultiHypothesis &&
                m_corridor_belief.active();
            if (belief_managed_escape) {
                // 纵向已由 belief 管理: 沿该轴的大跳变不是可观测证据, 不能触发 Escape;
                // 只有横向/航向的可观测分歧才允许逃逸.
                esc_weak = Eigen::Vector3d(m_corridor_belief.axisX(),
                                           m_corridor_belief.axisY(), 0.0);
                if (esc_weak.norm() > 1e-6) {
                    esc_weak.normalize();
                    esc_have_weak = true;
                    esc_weak_unobs = true;
                }
            } else if (m_fusion_name == "eskf" && m_fusion_cfg.trans_update_mode == 1) {
                esc_weak = Eigen::Vector3d(res.trans_weak_dir.x(), res.trans_weak_dir.y(), 0.0);
                if (esc_weak.norm() > 1e-6) {
                    esc_weak.normalize();
                    esc_have_weak = true;
                    esc_weak_unobs =
                        m_corridor_out.state != CorridorState::Normal ||
                        (m_accept_cfg.degenerate_trans_ratio > 0.0 &&
                         res.trans_ratio >= 0.0 &&
                         res.trans_ratio < m_accept_cfg.degenerate_trans_ratio);
                }
            }
            const double esc_obs_jump = consensusTranslationInnovation(
                esc_delta.x(), esc_delta.y(), esc_weak.x(), esc_weak.y(),
                esc_weak_unobs && esc_have_weak);
            // 走廊弱轴差异不可观: 只有存在可观测方向分歧时才允许 Escape;
            // 纯沿弱轴的 3D 匹配漂移不能靠 Escape 重置位姿 (会瞬移)。
            const bool esc_observable =
                !esc_weak_unobs || esc_obs_jump > m_accept_cfg.escape_consist_trans;
            const bool candidate = !accepted && !consensus_pending && ok && res.converged && !m_seed_pending &&
                res.fitness >= m_accept_cfg.min_coverage && esc_observable &&
                esc_delta.norm() <= m_accept_cfg.escape_max_jump;
            bool consistent = false;
            if (candidate) {
                if (!m_escape_prev_valid) {
                    m_escape_first = res.pose;
                    m_escape_cnt = 1;
                    consistent = true;
                } else {
                    const double dt = (res.pose.trans - m_escape_prev.trans).norm();
                    const M3D dR = res.pose.rot * m_escape_prev.rot.transpose();
                    const double dang = std::fabs(Eigen::AngleAxisd(dR).angle());   // rad
                    const double spread = (res.pose.trans - m_escape_first.trans).norm();
                    consistent = dt <= m_accept_cfg.escape_consist_trans &&
                                 dang <= m_accept_cfg.escape_consist_rot_deg / 57.2957795 &&
                                 spread <= m_accept_cfg.escape_max_spread;
                    m_escape_cnt = consistent ? m_escape_cnt + 1 : 1;
                    if (!consistent) m_escape_first = res.pose;
                }
                m_escape_prev = res.pose;
                m_escape_prev_valid = true;
            } else {
                m_escape_cnt = 0;
                m_escape_prev_valid = false;
            }
            if (m_escape_cnt >= m_accept_cfg.escape_frames &&
                m_coast_count >= m_accept_cfg.escape_min_coast &&
                f.end_time - m_escape_last_fire_t >= m_accept_cfg.escape_cooldown_s) {
                // 放行: 位姿直接放到匹配结果上, 并把先验/融合一起重置到该位姿
                // (与外部注入位姿同一条路径), 之后靠 bypass 让偏置重新学回来.
                const double jump = esc_delta.norm();
                accepted = true;
                out_pose = res.pose;
                m_match_consensus.reset();
                reject_reason = "escape";
                m_escape_last_fire_t = f.end_time;
                m_escape_cnt = 0;
                m_escape_prev_valid = false;
                m_coast_count = 0;
                // 不再直接 reset 先验/融合 (那会让 1~2m 位移一帧瞬移, 实机导致导航
                // "离跟踪路径点过远"). 改为接下来若干帧放行同一强匹配, 由 ESKF 的
                // max_correction_trans 单帧上限连续渐进收敛。
                m_strong_anchor_frames = std::max(m_strong_anchor_frames, 30);
                m_maha_bypass_frames = std::max(m_maha_bypass_frames, 5);
                m_consistent_cnt = 0;
                m_corr_prev_valid = false;
                {
                    std::lock_guard<std::mutex> fk(m_fusion_mu);
                    if (m_fusion) m_fusion->setChi2Bypass(m_strong_anchor_frames);
                }
                std::cout << "[Escape] jump=" << jump
                          << " fit=" << res.fitness
                          << " inl=" << res.inliers
                          << " t=" << f.end_time
                          << " gradual=" << m_strong_anchor_frames << std::endl;
            }
        }

        // 退化方向部分更新 (B): 在 JtJ 特征基下按可观测度缩放修正量.
        // 旋转时对应点集中在单面长墙, 沿墙平移方向几乎不可观测, ICP 仍会给出
        // 一个高分的"沿墙滑动"解 (实测 0.5rad/s 转 20s 滑走 3m, fitness 0.9).
        // 弱观测方向增益趋 0 => 保留先验; 良态方向增益≈1 => 正常采纳.
        if (accepted && !keep_prior && m_accept_cfg.degeneracy_partial_update && res.has_hessian) {
            const Eigen::Matrix<double, 6, 1> lam = res.hess_eigvals;
            const double lmax = lam.maxCoeff();
            if (lmax > 1e-12) {
                Eigen::Matrix<double, 6, 1> e;
                const M3D dR = res.pose.rot * guess.rot.transpose();
                Eigen::AngleAxisd aa(dR);
                V3D axis = aa.axis();
                if (!axis.allFinite()) axis = V3D::Zero();
                e.head<3>() = axis * aa.angle();
                e.tail<3>() = res.pose.trans - guess.trans;
                const Eigen::Matrix<double, 6, 1> coeff = res.hess_eigvecs.transpose() * e;
                Eigen::Matrix<double, 6, 1> gain;
                for (int k = 0; k < 6; ++k) {
                    const double r = std::max(0.0, lam(k)) / lmax;
                    gain(k) = r / (r + m_accept_cfg.degeneracy_ratio_soft);
                }
                const Eigen::Matrix<double, 6, 1> e2 =
                    res.hess_eigvecs * (gain.array() * coeff.array()).matrix();
                Eigen::Matrix3d Rn = Eigen::Matrix3d::Identity();
                const double ang = e2.head<3>().norm();
                if (ang > 1e-12) {
                    Rn = Eigen::AngleAxisd(ang, e2.head<3>() / ang).toRotationMatrix();
                }
                PoseStamped proj = res.pose;
                proj.rot = Rn * guess.rot;
                proj.trans = guess.trans + e2.tail<3>();
                // 六维退化投影可能混入旋转/平移，覆盖 planarizePose 已锁定的高度/倾斜；
                // 统一在投影后再次按平面约定约束，避免 lock_zrp 被绕过。
                planarizePose(proj);
                res.pose = proj;
                out_pose = proj;
                static int dprobe = 0;
                if (++dprobe % 50 == 0) {
                    std::cout << "[DegeneracyProbe] gain=[" << gain(0) << "," << gain(1) << ","
                              << gain(2) << "," << gain(3) << "," << gain(4) << "," << gain(5)
                              << "] eig_ratio_min=" << (lam.minCoeff() / lmax)
                              << " corr_before=" << e.tail<3>().norm()
                              << " corr_after=" << e2.tail<3>().norm() << std::endl;
                }
            }
        }
    }
    }

    // 初始位姿(seed)首帧校验：seed 错误时局部 GICP 可能在相似结构上得到
    // 0.8 左右的“看起来不错”分数并被接受；这里用独立、可配置的门限阻断。
    // 失败仍保持 INIT，交给统一的 lost_patience 连续帧计数判丢。
    bool seed_failed = false;
    if (m_seed_pending && res.correspondences > 0 &&
        res.correspondences < m_matcher_cfg.min_coverage_points) {
        // 退化帧 (参与配准的点太少) 不裁决种子 (2026-11-23): 这种帧的分数与位姿都没有
        // 统计意义 —— 实车重锁时雷达正被近处物体包围, 238 点的"满分"匹配把正确的种子
        // 判成 "漂离 1.7m" 而拒掉, 节点停在 INIT. 保持 pending, 等一帧点数足够的扫描.
    } else if (m_seed_pending) {
        m_seed_pending = false;
        m_soft_land_frames = 20;   // 种子刚生效: 前 20 帧限幅, 别让首帧跳变写进地图
        if (!res.converged || res.fitness < m_global_cfg.relocation_fitness) {
            seed_failed = true;
            m_status = INIT;
            std::ostringstream os;
            os << "initial seed rejected: fitness=" << res.fitness
               << " < " << m_global_cfg.relocation_fitness << " -> INIT";
            diag::log('W', "LocPipeline", os.str());
            FlightRecorder::instance().event("SEED_REJECT", os.str());
            m_last_match = res;
            m_last_match.pose = guess;
        } else {
            // 2026-10-24: 距离门限 —— 种子帧一帧漂 3m 也能拿 0.87 分被接受,
            // 然后锁死在图外(实测约 30% 启动概率)。距种子超 1m/15° 按
            // seed 失败处理, 不让 ICP 在种子帧"漂移过去"。
            V3D dseed; double dyaw_seed = 0.0;
            poseDelta(res.pose, guess, dseed, dyaw_seed);
            const double seed_trans = dseed.norm();
            const double seed_yaw_deg = std::fabs(dyaw_seed) * 57.2957795;
            if (seed_trans > m_global_cfg.seed_max_drift ||
                seed_yaw_deg > m_global_cfg.seed_max_yaw_deg) {
                seed_failed = true;
                accepted = false;
                out_pose = guess;
                m_status = INIT;
                std::ostringstream os;
                os << "initial seed rejected: drifted " << seed_trans
                   << "m/" << seed_yaw_deg << "deg from seed (fitness="
                   << res.fitness << ") -> INIT";
                diag::log('W', "LocPipeline", os.str());
                FlightRecorder::instance().event("SEED_REJECT", os.str());
                m_last_match = res;
                m_last_match.pose = guess;
            } else if (m_global_cfg.seed_neighbor_check && m_matcher && scan && !scan->empty() &&
                       res.fitness < 0.95) {
            // 邻域最优性校验: 在种子解附近做 ±trans/±yaw 的候选匹配。
            // 只要有一个候选明显更优(> margin), 说明种子落在局部最优的"错误一侧",
            // 拒绝并保持 INIT —— 宁可让现场重新给位姿, 也不锁死在一张偏了的地图上。
            const double dtc = m_global_cfg.seed_check_trans_m;
            const double dac = m_global_cfg.seed_check_yaw_deg * M_PI / 180.0;
            double best_fit = res.fitness;
            PoseStamped best_pose = res.pose;
            const double offs[4][2] = {{dtc, 0}, {-dtc, 0}, {0, dtc}, {0, -dtc}};
            for (const auto& off : offs) {
                PoseStamped g = res.pose;
                g.trans += V3D(off[0], off[1], 0.0);
                planarizePose(g);
                MatchResult r2;
                if (m_matcher->match(match_scan, g, r2) && r2.converged && r2.fitness > best_fit) {
                    best_fit = r2.fitness;
                    best_pose = r2.pose;
                }
            }
            for (double dy : {dac, -dac}) {
                PoseStamped g = res.pose;
                g.rot = res.pose.rot * Eigen::AngleAxisd(dy, V3D::UnitZ()).toRotationMatrix();
                planarizePose(g);
                MatchResult r2;
                if (m_matcher->match(match_scan, g, r2) && r2.converged && r2.fitness > best_fit) {
                    best_fit = r2.fitness;
                    best_pose = r2.pose;
                }
            }
            if (best_fit > res.fitness + m_global_cfg.seed_check_margin) {
                seed_failed = true;
                accepted = false;
                out_pose = guess;
                m_status = INIT;
                std::ostringstream os;
                os << "initial seed rejected: neighbor better fitness=" << best_fit
                   << " vs seed " << res.fitness << " (offset "
                   << (best_pose.trans - res.pose.trans).norm() << "m) -> INIT";
                diag::log('W', "LocPipeline", os.str());
                FlightRecorder::instance().event("SEED_REJECT", os.str());
                m_last_match = res;
                m_last_match.pose = guess;
            }
        }
    }
    }

    // ---- 2D 主模式 (方案 B): 电梯/换层期间输出 2D, 3D 只做影子; 3D 稳定后接管 ----
    // 交接由核心确认 (2026-12-25 E10): ExitPending 等 3D 连续 15 帧稳定且与 2D 一致; 超时进入
    // ExitTimedOut (仍输出 2D, 状态 INIT —— 不是"接管成功"); 2D 断流超过 handover_timeout 则退出
    // 主模式走 3D 重新捕获. 旧实现 ROS 停发 2D 后这里每帧清计数并回 INIT, 永远等不到接管.
    if (m_elevator_2d_primary.load()) {
        const PoseStamped& ep = elevator_pose;
        const bool have_2d = have_elevator_pose;
        const int phase = m_elevator_phase.load();
        const bool wait3d = phase == static_cast<int>(ElevatorHandoverPhase::ExitPending) ||
                            phase == static_cast<int>(ElevatorHandoverPhase::ExitTimedOut);
        if (!have_2d) {
            // 不给过期观测盖新时间戳，也不拿它当 3D 接管的连续证据。
            m_handover_good = 0;
            m_status = INIT;
            m_snapshot_2d_fresh = false;
            // 2D 主模式没有 2D 就没有定位依据: 断流超过 handover_timeout -> 退出主模式.
            if (elevator2dExpired(f.end_time, m_elevator_2d_last_t,
                                  m_elevator_handover_cfg.handover_timeout)) {
                exitElevatorPrimary("2d-expired", f.end_time);
            }
            return;
        }
        m_snapshot_2d_fresh = true;
        bool handover = false;
        bool timed_out = false;
        // 与接管时使用同一份锁定后位姿做一致性判定：主模式期间 res.pose 的 z/roll/pitch
        // 弱观测漂移不应阻塞水平已稳定的 3D 接管（接管时本来就会锁回 2D 高度/姿态）。
        PoseStamped locked_res = res.pose;
        lockPoseToAttitude(locked_res, ep.rot, ep.trans.z());
        locked_res.time = f.end_time;
        if (wait3d) {
            ElevatorHandoverInput in;
            in.have_2d = true;
            const bool res_ok = accepted && res.converged && res.fitness >= 0.80 &&
                                res.inliers >= 300;
            if (res_ok) {
                in.threed_good = true;
                in.dxy = (locked_res.trans.head<2>() - ep.trans.head<2>()).norm();
                const M3D dR = locked_res.rot * ep.rot.transpose();
                const double c = std::max(-1.0, std::min(1.0, (dR.trace() - 1.0) * 0.5));
                in.dyaw_deg = std::acos(c) * 57.2957795;
            }
            int good = m_handover_good.load();
            const ElevatorHandoverOutcome out =
                elevatorHandoverStep(good, f.end_time - m_elevator_exit_t, in, m_elevator_handover_cfg);
            m_handover_good.store(good);
            handover = out == ElevatorHandoverOutcome::kTakenOver;
            timed_out = out == ElevatorHandoverOutcome::kTimedOut;
        }
        if (handover) {
            // 3D 连续稳定: 一次性接管 (不是用 2D 持续压 3D)
            const PoseStamped& ho = locked_res;
            adoptPoseRelock(ho, "elevator-3d");
            m_elevator_2d_primary.store(false);
            m_elevator_phase.store(static_cast<int>(ElevatorHandoverPhase::Off));
            m_handover_result.store(static_cast<int>(ElevatorHandoverOutcome::kTakenOver));
            m_handover_good = 0;
            m_elevator_lock.store(false, std::memory_order_relaxed);
            if (m_maintainer && m_status != LOCALIZED) m_maintainer->noteTrackingInterrupted();   // 变化学习: 访问按重启处理
            m_status = LOCALIZED;
            out_pose = ho;
            std::cout << "[elevator] 3D handover ok fitness=" << res.fitness
                      << " inl=" << res.inliers << std::endl;
        } else {
            if (timed_out && phase == static_cast<int>(ElevatorHandoverPhase::ExitPending)) {
                // 超时: 不是接管成功. 2D 仍是唯一依据, 继续输出 (显式降级), 等待 3D 接管.
                m_elevator_phase.store(static_cast<int>(ElevatorHandoverPhase::ExitTimedOut));
                m_handover_result.store(static_cast<int>(ElevatorHandoverOutcome::kTimedOut));
                std::cout << "[elevator] handover timeout (" << m_elevator_handover_cfg.handover_timeout
                          << "s, 3D not stable): keep 2D primary output, status INIT" << std::endl;
                diag::log('W', "LocPipeline",
                          "elevator handover timeout: 3D not stable, keep 2D primary output");
            }
            out_pose = ep;
            m_status = wait3d ? INIT : LOCALIZED;
        }
        m_pose = out_pose;
        m_last_accepted = out_pose;
        m_have_last_accepted = true;
        m_initialized = true;
        confirmed = true;
        m_last_match = res;
        m_last_match.pose = out_pose;
        return;
    }

    // 出梯交接 (2026-12-25 E01, 非主模式): 应用层报退出后, 3D 连续稳定且与 2D 一致才确认接管;
    // 等待超时则显式降级. 期间 2D 观测仍按电梯窗口完整采纳 (见下方 elevator_mode).
    if (m_elevator_phase.load() == static_cast<int>(ElevatorHandoverPhase::ExitPending)) {
        PoseStamped two_d;
        const bool have_two_d = elevator2dLidarPose(f.end_time, two_d);
        evaluateHandoverNonPrimary(res, accepted, two_d, have_two_d, f.end_time);
    }

    out_pose.time = f.end_time;
    m_abs_strong = false;
    m_abs_tracking = false;
    bool abs_weak_conflict = false;
    bool abs_used_this_frame = false;
    // 长走廊 multi_hypothesis: 在 2D/融合之前，把 3D 匹配的纵向分量按"可观+有区分度"证据
    // 更新进 belief (不直接改位姿; 位置修正在融合块用 onAxisObservation 有界注入).
    belief_snapshot = m_corridor_belief;
    belief_have_guess_snapshot = m_corridor_belief_have_guess;
    belief_last_guess_s_snapshot = m_corridor_belief_last_guess_s;
    belief_origin_x_snapshot = m_corridor_belief_origin_x;
    belief_origin_y_snapshot = m_corridor_belief_origin_y;
    belief_release_snapshot = m_corridor_belief_release_streak;
    belief_3d_log_s_snapshot = m_corridor_belief_3d_log_s;
    updateCorridorBeliefAfterMatch(res, guess, match_scan, accepted, f.end_time);
    // L19 绝对约束 (2026-11-30): 按协方差的主方向采纳 —— 只跟随可信方向。
    // 反光板/2D 约束常各向异性 (同一横截面的反光板: 横向准、沿视线方向弱),
    // 各向同性混合会把沿廊位置一起拽偏; 修正量大时直接重锚, 而不是"慢慢混"。
    // 换图前采样的观测属于旧图 (E03 消费校验, 2026-12-25): ROS 层晚返回的 2D 任务可能带着换图前的
    // 时间戳送到. 新图第一帧之后才允许消费; 早于它的直接丢弃并计数.
    if (m_abs_cfg.enabled && m_has_abs) {
        const bool older_than_map = m_abs_map_t0 >= 0.0 && m_abs_time < m_abs_map_t0 - 1e-6;
        const bool expired = f.end_time - m_abs_time > m_abs_cfg.window;
        const bool future_out_of_window = m_abs_time - f.end_time > m_abs_cfg.window;
        if (older_than_map || expired || future_out_of_window) {
            ++m_abs_stale_n;
            if (older_than_map) {
                diag::log('W', "LocPipeline",
                          "absolute observation older than map load dropped: t=" +
                              std::to_string(m_abs_time) + " < " + std::to_string(m_abs_map_t0));
            }
            // 过期/超窗观测必须无条件消费掉，不能留着等时间轴回绕后再次生效。
            m_has_abs = false;
        }
    }
    if (m_abs_cfg.enabled && m_has_abs &&
        std::fabs(f.end_time - m_abs_time) < m_abs_cfg.window) {
        // 2D 观测 (2026-12-05): 反光板 / 2D 激光这类绝对观测只约束平面位置 (map 系 x/y) 和
        // 绕重力轴的航向. z / roll / pitch 没被观测 —— 无论提供方把它们的方差填成 0 (反光板
        // 节点) 还是大数, 都不采纳, 沿用当前位姿. (旧实现按 3D 处理: 重锚时 z 被拉到 0、
        // 横滚被拉平; 小修正路径每帧拉一半.)
        //
        // 残差相对**观测时刻**的估计 (E06, 2026-12-25): 观测时间戳是扫描时刻, 早于当前帧末;
        // 旧实现拿它和当前帧位姿相减, 新息里混进 v·(帧末-观测时刻) 的虚假项 (车在动时每份观测
        // 都往回拉), 再打上旧时间戳交给融合器. 融合器自己会回到观测时刻算新息并向前传播,
        // 所以交给它的合成观测 = 观测时刻的估计 + 方向门控后的残差, 时间仍是观测时刻.
        // direct 融合没有历史可查, 沿用当前位姿.
        PoseStamped est_at_obs = out_pose;
        if (m_fusion && m_fusion->name() != "direct" && m_abs_time > 0.0 &&
            std::fabs(f.end_time - m_abs_time) > 1e-6) {
            std::lock_guard<std::mutex> fk(m_fusion_mu);
            const PoseStamped pp = m_fusion->predict(m_abs_time);
            if (pp.time > 0.0 && pp.trans.allFinite()) est_at_obs = pp;
        }
        const Eigen::Vector2d e2 = (m_abs_pose.trans - est_at_obs.trans).head<2>();
        Eigen::Matrix2d C2 = m_abs_cov.block<2, 2>(3, 3);
        if (!C2.allFinite() || C2.cwiseAbs().maxCoeff() < 1e-12) {
            C2 = Eigen::Matrix2d::Identity() * 0.01;
        }
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> es(0.5 * (C2 + C2.transpose()));
        // d2: 按 alpha 衰减的小修正 (逐帧渐进); d2_full: 只做方向筛选、不衰减的残差 (大修正重锚用).
        Eigen::Vector2d d2 = Eigen::Vector2d::Zero();
        Eigen::Vector2d d2_full = Eigen::Vector2d::Zero();
        if (es.info() == Eigen::Success) {
            const Eigen::Vector2d e_hat = es.eigenvectors().transpose() * e2;
            Eigen::Vector2d g = Eigen::Vector2d::Zero();
            Eigen::Vector2d mask = Eigen::Vector2d::Zero();
            for (int i = 0; i < 2; ++i) {
                const double sigma = std::sqrt(std::max(0.0, es.eigenvalues()(i)));
                if (sigma <= m_abs_cfg.sigma_max) {
                    mask(i) = 1.0;
                    g(i) = m_abs_cfg.alpha *
                           std::max(0.5, 1.0 - 0.5 * sigma /
                                              std::max(1e-6, m_abs_cfg.sigma_max));
                }
            }
            d2 = es.eigenvectors() * (g.asDiagonal() * e_hat);
            d2_full = es.eigenvectors() * (mask.asDiagonal() * e_hat);
        }
        // 航向不确定度 = 旋转协方差在**重力轴**上的分量 (up_body: 体系内的"上", 来自安装外参).
        // 不能直接取 cov(2,2): 核心体系 = 雷达系, 雷达斜装时体系 z 轴不是重力轴 —— 绝对观测在 base 系里
        // "绕水平轴不可信"的大方差转到体系后会混进 z 分量 (本机俯装 43deg: 0.25 -> z 分量 0.117,
        // sigma 0.34rad). 与 EKF 先验学零偏时只取重力轴分量是同一个道理.
        V3D up_abs = V3D::UnitZ();
        {
            std::lock_guard<std::mutex> prior_lk(m_prior_mu);
            if (m_motion_cfg.up_body_valid) up_abs = m_motion_cfg.up_body;
        }
        const M3D Crot_abs = m_abs_cov.block<3, 3>(0, 0);
        const double yaw_sigma = std::sqrt(std::max(0.0, up_abs.dot(Crot_abs * up_abs)));
        // 航向新息 = 相对转动 (body 系) 在重力轴上的分量, 带符号. 不用总转角: 观测是水平的,
        // 车在坡上时总转角里混着没被观测的 roll/pitch.
        double dyaw = 0.0;
        {
            const Eigen::AngleAxisd aa(est_at_obs.rot.transpose() * m_abs_pose.rot);
            Eigen::Vector3d axis = aa.axis();
            if (axis.allFinite()) dyaw = aa.angle() * axis.dot(up_abs);
        }
        const double dyaw_deg = std::fabs(dyaw) * 57.2957795;
        // 2D 绝对观测参与 3D 的门控 (2026-12-17 实车 + 录包回放: 普通区域被 2D 沿廊偏移解拉进
        // 禁行区/虚拟墙; 回放 458s 处 AMCL 粒子塌缩成 1.8m 偏的"强锚"仍触发 1.84m 跳变):
        //   - 电梯 2D 主模式: 保持完整观测;
        //   - 3D 长走廊退化模式: 只允许沿 3D 弱轴的平移修正, 不修横向/航向;
        //   - 普通区域: 忽略所有 2D 绝对观测(含协方差很小的强锚), 3D 不再被 2D 拉偏.
        const double a_c2 = C2(0, 0), b_c2 = C2(0, 1), c_c2 = C2(1, 1);
        const double lam_max_c2 = 0.5 * (a_c2 + c_c2) +
                                  std::sqrt(std::max(0.0, 0.25 * (a_c2 - c_c2) * (a_c2 - c_c2) + b_c2 * b_c2));
        const bool abs_strong = absoluteIsStrongAnchor(std::sqrt(std::max(0.0, lam_max_c2)), yaw_sigma,
                                                       m_abs_cfg.strong_sigma, m_abs_cfg.strong_yaw_sigma);
        // 电梯窗口 (2026-12-25 E01 改): 应用层在电梯内 (Active) 或已报退出但核心还没确认 3D 接管
        // (ExitPending) 都算 —— 交接完成前 2D 观测继续完整采纳.
        const bool elevator_mode =
            m_elevator_phase.load() != static_cast<int>(ElevatorHandoverPhase::Off) ||
            m_elevator_lock.load();
        const bool belief_active_abs =
            m_corridor_estimator_mode == CorridorLongitudinalMode::MultiHypothesis &&
            m_corridor_belief.active();
        const bool corridor_weak_mode =
            (m_corridor_out.state != CorridorState::Normal) || belief_active_abs;
        const AbsoluteGateMode abs_gate =
            absoluteObservationGate(abs_strong, elevator_mode, corridor_weak_mode,
                                    m_abs_trusted, m_corridor_2d_enabled);
        if (abs_gate != AbsoluteGateMode::kIgnore && dyaw_deg <= m_abs_cfg.max_yaw_deg) {
            ++m_abs_gate_n;
            const bool weak_only = (abs_gate == AbsoluteGateMode::kWeakAxisOnly);
            bool apply_abs = true;
            Eigen::Vector2d d2_use = d2;
            Eigen::Matrix<double, 6, 6> abs_cov_use = m_abs_cov;
            double weak_along = 0.0;
            double weak_sigma = 0.0;
            double weak_max_step = 0.0;
            double weak_wx = 0.0;
            double weak_wy = 0.0;
            if (weak_only) {
                if (m_corridor_estimator_mode == CorridorLongitudinalMode::MultiHypothesis) {
                    // 纵向多假设模式: 2D 沿轴观测按鲁棒似然更新 belief; 位姿注入在融合块
                    // (onMatch 之后) 统一做, 避免在匹配前把错误纵向灌进 out_pose.
                    if (!m_corridor_belief.active()) {
                        double ax = m_last_match.trans_weak_dir.x();
                        double ay = m_last_match.trans_weak_dir.y();
                        double n = std::hypot(ax, ay);
                        if (!(n > 0.2)) {
                            ax = res.trans_weak_dir.x();
                            ay = res.trans_weak_dir.y();
                            n = std::hypot(ax, ay);
                        }
                        if (!(n > 0.2)) {
                            ax = m_corridor_out.dir_x;
                            ay = m_corridor_out.dir_y;
                            n = std::hypot(ax, ay);
                        }
                        if (n > 0.2 && std::isfinite(n)) {
                            ax /= n;
                            ay /= n;
                            m_corridor_belief_origin_x = out_pose.trans.x();
                            m_corridor_belief_origin_y = out_pose.trans.y();
                            const double s0 = 0.0;
                            m_corridor_belief.activate(s0, ax, ay);
                            m_corridor_belief_have_guess = true;
                            m_corridor_belief_last_guess_s = s0;
                            m_corridor_belief_release_streak = 0;
                            diag::log('I', "LocPipeline",
                                      "corridor belief activate (2d): axis=(" +
                                          std::to_string(ax) + "," + std::to_string(ay) +
                                          ") s=" + std::to_string(s0));
                        }
                    }
                    if (m_corridor_belief.active()) {
                        const double ax = m_corridor_belief.axisX();
                        const double ay = m_corridor_belief.axisY();
                        double var_axis = ax * ax * C2(0, 0) +
                                          2.0 * ax * ay * C2(0, 1) +
                                          ay * ay * C2(1, 1);
                        if (!std::isfinite(var_axis) || var_axis < 0.0) var_axis = 0.0;
                        // 观测自身的协方差直接作为似然尺度 (不额外猜测时间滞后).
                        const double sigma = std::max(m_corridor_belief_cfg.min_meas_sigma_m,
                                                      std::sqrt(var_axis));
                        // 局部投影: 2D 测量与局部原点之差, 与地图绝对坐标无关.
                        double s_obs = corridorLocalProjection(
                            m_abs_pose.trans.x(), m_abs_pose.trans.y(),
                            m_corridor_belief_origin_x, m_corridor_belief_origin_y, ax, ay);
                        // 2D 观测时间 m_abs_time 与当前帧对齐: 加两时刻间融合预测的沿轴位移.
                        if (m_fusion && m_fusion->name() != "direct" &&
                            m_abs_time > 0.0 && f.end_time > m_abs_time) {
                            PoseStamped p_now, p_abs;
                            {
                                std::lock_guard<std::mutex> fk(m_fusion_mu);
                                p_now = m_fusion->predict(f.end_time);
                                p_abs = m_fusion->predict(m_abs_time);
                            }
                            if (p_now.trans.allFinite() && p_abs.trans.allFinite()) {
                                const double ds = (p_now.trans.x() - p_abs.trans.x()) * ax +
                                                  (p_now.trans.y() - p_abs.trans.y()) * ay;
                                if (std::isfinite(ds) &&
                                    (m_corridor_belief_cfg.max_predict_step_m <= 0.0 ||
                                     std::fabs(ds) <= m_corridor_belief_cfg.max_predict_step_m * 2.0)) {
                                    s_obs += ds;
                                }
                            }
                        }
                        if (std::isfinite(s_obs)) {
                            m_corridor_belief.updateGaussian(s_obs, sigma);
                        }
                        if (f.end_time - m_corridor_belief_log_s >= 1.0) {
                            m_corridor_belief_log_s = f.end_time;
                            diag::log('I', "LocPipeline",
                                      "corridor belief 2D update: s_obs=" +
                                          std::to_string(s_obs) + " mean=" +
                                          std::to_string(m_corridor_belief.mean()) +
                                          " sigma=" + std::to_string(m_corridor_belief.sigma()) +
                                          " peak=" + std::to_string(m_corridor_belief.peakMass()) +
                                          " conf=" +
                                          std::to_string(m_corridor_belief.confident() ? 1 : 0));
                        }
                    }
                    apply_abs = false;
                } else {
                // 走廊弱轴纵向融合 (2026-12-23 重做):
                //   1) 残差按观测时间 (m_abs_time) 的 3D 估计计算, 消除运动中的时间错位;
                //   2) 检查 2D 与 3D 的同期沿轴位移是否一致, 拒收冻结/滞后的 2D 源;
                //   3) 时序一致性 + 超大残差拒收门;
                //   4) 确认后交给 ESKF onAxisObservation: 协方差更新 + 单拍 max_step 限幅,
                //      取代旧的无上限 Cauchy 方差放大 (确认了也修不动).
                const double wx = m_last_match.trans_weak_dir.x();
                const double wy = m_last_match.trans_weak_dir.y();
                const double wn = std::hypot(wx, wy);
                if (wn > 1e-6) {
                    const double ux = wx / wn, uy = wy / wn;
                    const double var_w = std::max(0.0, ux * ux * C2(0, 0) +
                                                        2.0 * ux * uy * C2(0, 1) +
                                                        uy * uy * C2(1, 1));
                    PoseStamped est_at_obs = out_pose;
                    if (m_fusion && m_fusion->name() != "direct" && m_abs_time > 0.0) {
                        std::lock_guard<std::mutex> fk(m_fusion_mu);
                        const PoseStamped pp = m_fusion->predict(m_abs_time);
                        if (pp.time > 0.0 && pp.trans.allFinite()) est_at_obs = pp;
                    }
                    if (!std::isfinite(var_w) || !est_at_obs.trans.allFinite()) {
                        apply_abs = false;
                    } else {
                        WeakAxisLongitudinalConfig ccfg;
                        ccfg.confirm_frames = m_abs_cfg.corridor_weak_confirm_frames;
                        ccfg.confirm_timeout_s = m_abs_cfg.corridor_weak_timeout_s;
                        ccfg.consistency_m = m_abs_cfg.corridor_weak_consistency_m;
                        ccfg.max_offset_m = m_abs_cfg.corridor_weak_max_offset_m;
                        ccfg.min_sigma_m = m_abs_cfg.corridor_weak_min_sigma_m;
                        ccfg.max_step_m = m_abs_cfg.corridor_weak_max_step_m;
                        const WeakAxisLongitudinalResult wres = m_weak_abs_filter.update(
                            m_abs_time, m_abs_pose.trans.x(), m_abs_pose.trans.y(),
                            est_at_obs.trans.x(), est_at_obs.trans.y(),
                            wx, wy, var_w, ccfg);
                        if (!wres.update) {
                            apply_abs = false;
                            if (wres.offset_reject || wres.motion_reject) abs_weak_conflict = true;
                            if (out_pose.time - m_weak_abs_log_s >= 1.0) {
                                m_weak_abs_log_s = out_pose.time;
                                const char* why = wres.motion_reject ? "motion_mismatch"
                                                  : (wres.offset_reject ? "offset_outlier"
                                                                        : "pending");
                                diag::log('I', "LocPipeline",
                                          std::string("absolute weak-axis ") + why +
                                              ": along=" + std::to_string(wres.along) +
                                              " streak=" + std::to_string(wres.streak) + "/" +
                                              std::to_string(std::max(1, ccfg.confirm_frames)));
                            }
                        } else {
                            weak_along = wres.along;
                            weak_sigma = wres.sigma;
                            weak_max_step = wres.max_step;
                            weak_wx = wres.axis_x;
                            weak_wy = wres.axis_y;
                            if (out_pose.time - m_weak_abs_log_s >= 1.0) {
                                m_weak_abs_log_s = out_pose.time;
                                diag::log('I', "LocPipeline",
                                          "absolute weak-axis inject: along=" +
                                              std::to_string(weak_along) + " var_in=" +
                                              std::to_string(var_w) + " sigma=" +
                                              std::to_string(weak_sigma) + " max_step=" +
                                              std::to_string(weak_max_step) + " streak=" +
                                              std::to_string(wres.streak));
                            }
                        }
                    }
                } else {
                    apply_abs = false;       // 没有有效弱轴 -> 不采纳 2D
                }
                }   // end legacy weak-axis path
            }
            if (apply_abs) {
                // 只有完整观测的强锚才豁免整帧判丢; 弱轴注入只约束纵向.
                m_abs_strong = absoluteStrongAnchorApplies(abs_strong, abs_gate);
                bool abs_applied = false;
                if (weak_only) {
                    // 弱轴纵向观测: 走 ESKF 标量轴观测 (协方差更新 + 单拍 max_step 限幅).
                    if (m_fusion && m_fusion->name() != "direct") {
                        {
                            std::lock_guard<std::mutex> fk(m_fusion_mu);
                            const double wn = std::hypot(weak_wx, weak_wy);
                            if (wn > 1e-6) {
                                const Eigen::Vector3d axis(weak_wx / wn, weak_wy / wn, 0.0);
                                m_fusion->onAxisObservation(axis, weak_along,
                                                            weak_sigma, weak_max_step);
                            }
                            if (!accepted) out_pose = m_fusion->predict(out_pose.time);
                        }
                        if (!accepted) {
                            std::lock_guard<std::mutex> prior_lk(m_prior_mu);
                            if (m_prior) m_prior->onAnchor(out_pose);
                        }
                    } else {
                        const double wn = std::hypot(weak_wx, weak_wy);
                        const double weak_gain = std::max(
                            0.0, std::min(1.0, m_abs_cfg.corridor_weak_gain_max));
                        double step = weak_along * weak_gain;
                        if (weak_max_step > 0.0) {
                            step = std::max(-weak_max_step, std::min(weak_max_step, step));
                        }
                        if (wn > 1e-6) {
                            out_pose.trans += Eigen::Vector3d(weak_wx / wn * step,
                                                              weak_wy / wn * step, 0.0);
                        }
                        if (!accepted) {
                            std::lock_guard<std::mutex> prior_lk(m_prior_mu);
                            if (m_prior) m_prior->onAnchor(out_pose);
                        }
                    }
                    abs_applied = true;
                } else {
                    // 可信反光贴 (非电梯) 的大修正不能硬重锚: 首次看到贴纸时 1~2m 误差按每帧
                    // trusted_max_step / trusted_max_yaw_deg 渐进拉回.
                    const bool smooth_trusted = m_abs_trusted && !elevator_mode &&
                                                m_abs_cfg.trusted_max_step > 0.0;
                    if (smooth_trusted) {
                        const double n = d2_use.norm();
                        if (n > m_abs_cfg.trusted_max_step) {
                            d2_use *= (m_abs_cfg.trusted_max_step / n);
                        }
                    }
                    auto limitedYawStep = [&](double raw_step) {
                        double yaw_step = raw_step;
                        if (smooth_trusted && m_abs_cfg.trusted_max_yaw_deg > 0.0) {
                            const double lim = m_abs_cfg.trusted_max_yaw_deg * M_PI / 180.0;
                            yaw_step = std::max(-lim, std::min(lim, yaw_step));
                        }
                        return yaw_step;
                    };
                    // 大修正 (2026-12-25 E05): 重锚也只注入**通过方向门控的分量** (不衰减), 航向仅当可信才改.
                    // 旧实现把原始 XY 和完整航向差写回: X/Y sigma 0.05/0.8m、残差 (1.2, 2.0) 时方向
                    // 门控只留 X, 重锚却把 Y 也拉走 2m, 不可信航向也被整份采纳.
                    //
                    // 小修正的单帧步长受输出限速预算约束 (output_v_max × 帧间隔): 帧末的输出限速只裁输出位姿,
                    // 而先验/融合已锚在未裁的位姿上, 两者从此打架 (实测: 修正 0.4~0.5m/帧、输出被裁到 0.2m
                    // 之后位姿卡住不动). 在源头限到预算内, 输出限速就不会再裁绝对修正.
                    double d2_budget = -1.0;
                    if (m_out_v_max > 0.0) {
                        const double dt_lim = m_out_lim_valid ? (f.end_time - m_out_lim_prev.time)
                                                              : (f.end_time - f.start_time);
                        if (dt_lim > 1e-3 && dt_lim < 0.5) d2_budget = m_out_v_max * dt_lim;
                    }
                    const bool big = !smooth_trusted && d2_use.norm() > m_abs_cfg.reset_trans;
                    if (!big && d2_budget > 0.0 && d2_use.norm() > d2_budget) {
                        d2_use *= d2_budget / d2_use.norm();
                    }
                    auto reanchorGated = [&](const char* tag) {
                        PoseStamped np = out_pose;
                        np.time = f.end_time;
                        np.trans.head<2>() += d2_full;
                        if (yaw_sigma <= m_abs_cfg.yaw_sigma_max) {
                            np.rot = out_pose.rot * Eigen::AngleAxisd(dyaw, up_abs).toRotationMatrix();
                        }
                        adoptPoseRelock(np, tag);
                        out_pose = m_pose;
                    };
                    if (big && !m_abs_trusted) {
                        // 不可信 2D 辅助源 (NDT/AMCL) 的大创新: 协方差再小也要连续独立观测 + 运动一致
                        // 确认 (E05/E09: 近方形轿厢里旋转别名同样解释扫描, 禁止仅凭小协方差放行大跳).
                        // 跟踪级观测 (strong=false) 永不确认: 只能用于局部跟踪.
                        AbsBigCorrectionInput bi;
                        bi.valid = true;
                        bi.strong = abs_strong;
                        bi.x = m_abs_pose.trans.x();
                        bi.y = m_abs_pose.trans.y();
                        bi.est_x = est_at_obs.trans.x();
                        bi.est_y = est_at_obs.trans.y();
                        bi.t = m_abs_time;
                        WeakAxisLongitudinalConfig ccfg;
                        ccfg.confirm_frames = m_abs_cfg.corridor_weak_confirm_frames;
                        ccfg.confirm_timeout_s = m_abs_cfg.corridor_weak_timeout_s;
                        ccfg.consistency_m = m_abs_cfg.corridor_weak_consistency_m;
                        if (m_abs_big_tracker.update(bi, ccfg)) {
                            reanchorGated("absolute-2d-confirmed");
                            // 辅助观测触发的重锚不能让输出限速失效 (导航看到的就是瞬移).
                            m_out_lim_bypass = false;
                            abs_applied = true;
                        } else if (out_pose.time - m_weak_abs_log_s >= 1.0) {
                            m_weak_abs_log_s = out_pose.time;
                            diag::log('I', "LocPipeline",
                                      std::string("absolute big correction ") +
                                          (abs_strong ? "pending" : "tracking-grade (not anchor)") +
                                          ": streak=" + std::to_string(m_abs_big_tracker.streak()) +
                                          "/" + std::to_string(ccfg.confirm_frames));
                        }
                    } else if (big) {
                        // 可信源的大修正: 重锚 (只含通过方向/航向检查的分量).
                        reanchorGated("absolute");
                        abs_applied = true;
                    } else {
                        // 小修正: 交给**同一个**估计器 (2026-12-25 E04). 旧实现 3D 被拒时直接改 out_pose 并
                        // 锚定运动先验, 不写 ESKF; 而高频输出读 ESKF —— 帧输出与高频输出相差一个修正量,
                        // 静止时每帧交替跳回. 合成观测 = 观测时刻的估计 + 方向门控后的残差 (E06),
                        // 时间 = 观测时刻 (融合器自己向前传播).
                        PoseStamped abs_use = m_abs_pose;
                        abs_use.trans = est_at_obs.trans;
                        abs_use.trans.head<2>() += d2_use;
                        if (smooth_trusted) {
                            // 给融合器一个"朝观测走一步"的目标, 避免 ESKF 按原始观测一次拉满.
                            if (yaw_sigma <= m_abs_cfg.yaw_sigma_max) {
                                const double yaw_step = limitedYawStep(m_abs_cfg.alpha * dyaw);
                                abs_use.rot = (Eigen::Quaterniond(out_pose.rot) *
                                               Eigen::Quaterniond(Eigen::AngleAxisd(yaw_step, up_abs)))
                                                  .normalized()
                                                  .toRotationMatrix();
                            } else {
                                abs_use.rot = out_pose.rot;
                            }
                        }
                        if (m_fusion && m_fusion->name() != "direct") {
                            {
                                std::lock_guard<std::mutex> fk(m_fusion_mu);
                                m_fusion->onAbsolute(abs_use, abs_cov_use);
                                // 被拒的帧没有后面的 onMatch/predict: 输出取融合器, 与高频输出同源.
                                if (!accepted) out_pose = m_fusion->predict(out_pose.time);
                            }
                            if (!accepted) {
                                std::lock_guard<std::mutex> prior_lk(m_prior_mu);
                                if (m_prior) m_prior->onAnchor(out_pose);
                            }
                        } else {
                            // direct/无融合回退: 残差当作 map 系常值偏移加到当前位姿.
                            out_pose.trans.head<2>() += d2_use;
                            if (yaw_sigma <= m_abs_cfg.yaw_sigma_max) {
                                const double yaw_step = limitedYawStep(m_abs_cfg.alpha * dyaw);
                                out_pose.rot = (Eigen::Quaterniond(out_pose.rot) *
                                                Eigen::Quaterniond(Eigen::AngleAxisd(yaw_step, up_abs)))
                                                   .normalized()
                                                   .toRotationMatrix();
                            }
                            if (!accepted) {
                                std::lock_guard<std::mutex> prior_lk(m_prior_mu);
                                if (m_prior) m_prior->onAnchor(out_pose);
                            }
                        }
                        abs_applied = true;
                    }
                }
                if (abs_applied) {
                    abs_used_this_frame = true;
                    ++m_abs_apply_n;
                    // 电梯窗口内实际作用的 2D 辅助观测: 跟踪级也算"本帧有证据", 已锁定时不因 3D 弱判丢
                    // (E09: 低解释度时保留相对传播并带不确定度); 但它不是强锚, 不能当锁定证据.
                    if (!m_abs_trusted &&
                        m_elevator_phase.load() != static_cast<int>(ElevatorHandoverPhase::Off)) {
                        m_abs_tracking = true;
                    }
                }
            }
        }
        m_has_abs = false;    // 一次性消费
        // 长走廊弱轴跟踪中不要因为 2D 小修正反复清走廊状态; 忽略的观测也不清.
        if (abs_gate == AbsoluteGateMode::kFull) resetCorridorState();
    }
    // ★YawTransProbe (2026-11-26 现场): 静止时 yaw 自转的链路定位 —— 分辨
    //   "匹配解在转" 还是 "后处理把输出拉走"。 1.5Hz, 仅 LocProbe。
    {
        static int ytp_n = 0;
        static double ytp_last_yaw = 1e9;
        if ((++ytp_n % 10) == 0) {
            auto yawOfPose = [](const PoseStamped& p) {
                return std::atan2(p.rot(1, 0), p.rot(0, 0)) * 57.2957795;
            };
            double pb = 0.0;
            V3D pb3 = V3D::Zero();   // 传感器系 3D 零偏: 静止时三个分量都应≈实测陀螺均值
            {
                std::lock_guard<std::mutex> pk(m_prior_mu);
                if (m_prior) {
                    pb = m_prior->gyroBiasZ();
                    pb3 = m_prior->gyroBias();
                }
            }
            auto rpyOfPose = [](const PoseStamped& p) {
                const Eigen::Matrix3d R = p.rot;
                const double pitch = std::asin(std::max(-1.0, std::min(1.0, -R(2, 0)))) * 57.2957795;
                const double roll = std::atan2(R(2, 1), R(2, 2)) * 57.2957795;
                return std::make_pair(roll, pitch);
            };
            const auto rp_o = rpyOfPose(out_pose);
            const auto rp_g = rpyOfPose(guess);
            const double ytp_yaw = yawOfPose(out_pose);
            const bool ytp_show = (ytp_n <= 300) || (std::fabs(ytp_yaw - ytp_last_yaw) > 0.15);
            if (ytp_show) {
            ytp_last_yaw = ytp_yaw;
            std::cout << "[YawTrans] acc=" << (accepted ? 1 : 0)
                      << std::fixed << std::setprecision(3)
                      << " fit=" << res.fitness
                      << " yaw_guess=" << yawOfPose(guess)
                      << " yaw_match=" << yawOfPose(res.pose)
                      << " yaw_out=" << yawOfPose(out_pose)
                      << " yaw_mpose=" << yawOfPose(m_pose)
                      << " roll_o=" << rp_o.first << " pitch_o=" << rp_o.second
                      << " roll_g=" << rp_g.first << " pitch_g=" << rp_g.second
                      << " bias_z=" << pb
                      << " bias3=(" << pb3.x() << "," << pb3.y() << "," << pb3.z() << ")"
                      << " abs=" << (m_has_abs ? 1 : 0) << std::endl;
            }
        }
    }
    // L4 固定滞后平滑: 融合运动先验(between) + 扫描匹配(unary, 带协方差)
    if (m_smoother.enabled()) {
        m_smoother.addFrame(f.end_time, guess, accepted, out_pose, res.cov);
        PoseStamped sp;
        if (m_smoother.getPose(sp)) out_pose = sp;
    }
    m_frame_perf->mark(0);     // post 子阶段: 接受判定 / 逸出 / 种子 / 固定滞后平滑 之后
    // ---- 桥接: 纯底图周期 GICP 重锚 (2026-12-24 改为 base_before/base_after 仲裁) ----
    // 后台每 1s 对纯底图做一次 GICP:
    //   base_before = 当前联合位姿在纯底图上的得分
    //   base_after  = 优化后位姿在纯底图上的得分
    // 只有收益明确、多帧一致、非退化/roll-pitch 合理时才真正改位姿/子图:
    //   - 小修正: 修正位姿 + applyExitCorrection 对齐整段子图;
    //   - 大修正/异常但已确认: 丢弃子图, 重锚底图并重建;
    //   - 不确定: Hold, 不拉偏子图; 取消一次性限制, 后续再漂可再次纠正.
    // 修正前保存位姿+子图快照, 下一轮探测证明更差则回滚.
    bool reanchor_applied_this_frame = false;
    bool correction_failed = m_reanchor_rollback.valid &&
        (f.end_time < m_reanchor_rollback.time || f.end_time - m_reanchor_rollback.time > 15.);
    const auto pending_motion = m_guard_mode == SlipMode::Apply ?
        m_quality.at(f.end_time,m_ground_mode == SlipMode::Apply) : MotionEvidence{};
    // 走廊纯底图与普通桥接使用不同探测方式，旧段的修正不能越界。
    const bool probe_base_only = corridorBaseOnlyActive();
    if (m_probe_base_only != probe_base_only) {
        m_probe_base_only = probe_base_only;
        if (m_on_submap || m_reanchor_rollback.valid) advanceProbeSegment();
    }
    const bool unsafe_probe = body.block_write || (m_guard_mode == SlipMode::Apply &&
        (m_slip_block.load() || !pending_motion.wheel_ok || !pending_motion.gyro_ok ||
         pending_motion.yaw_slip || pending_motion.structure_slip ||
         pending_motion.longitudinal_slip || pending_motion.lateral_slip));
    if (!correction_failed && (m_on_submap || m_reanchor_rollback.valid)) {
        MatchResult prop;
        PoseStamped in_pose;
        int64_t prop_captured = 0;
        uint64_t prop_rev = 0;
        double prop_before = -1.0;
        double prop_after = -1.0;
        bool have = false;
        {
            std::lock_guard<std::mutex> lk(m_reanchor_mu);
            if (!unsafe_probe && m_reanchor_valid &&
                m_reanchor_gen == m_global_generation.load() && m_reanchor_segment == m_probe_segment.load() &&
                (!m_maintainer || m_reanchor_target_rev == m_maintainer->targetRevision()) &&
                std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch() -
                    std::chrono::steady_clock::duration(m_reanchor_captured)).count() <= m_bridge.params().probe_stale_s) {
                prop_captured = m_reanchor_captured;
                prop_rev = m_reanchor_target_rev;
                prop = m_reanchor_result;
                in_pose = m_reanchor_input;
                prop_before = m_reanchor_base_before;
                prop_after = m_reanchor_base_after;
                have = true;
                m_reanchor_valid = false;
            }
        }
        if (have) {
            ReanchorGateCfg gate;
            gate.gain_margin = std::max(0.02, m_accept_cfg.residual_margin);
            gate.min_base_after = std::max(0.0, m_accept_cfg.min_coverage);
            gate.confirm_frames = std::max(1, m_accept_cfg.consistent_frames);
            gate.consist_trans_m = m_accept_cfg.escape_consist_trans;
            gate.consist_rot_deg = m_accept_cfg.escape_consist_rot_deg;
            gate.small_trans_m = m_sm_write_corr_m;
            gate.small_rot_deg = m_sm_write_corr_deg;
            gate.max_trans_m = m_accept_cfg.escape_max_jump > 0.0 ? m_accept_cfg.escape_max_jump : 8.0;
            gate.max_rot_deg = 180.0;
            gate.min_trans_ratio = m_accept_cfg.degenerate_trans_ratio;
            gate.drop_min_after = m_global_cfg.relocation_fitness;

            ReanchorObservation ob;
            ob.valid = true;
            ob.converged = prop.converged;
            ob.degenerate = prop.degenerate;
            ob.time_limited = prop.time_limited;
            ob.base_before = prop_before;
            ob.base_after = prop_after;
            ob.trans_ratio = prop.trans_ratio;
            ob.inliers = prop.inliers;
            if (prop.converged) {
                const Eigen::Matrix3d R_raw = prop.pose.rot * in_pose.rot.transpose();
                ob.robot_disp =
                    (prop.pose.trans.head<2>() - in_pose.trans.head<2>()).norm();
                ob.robot_dxy = prop.pose.trans.head<2>() - in_pose.trans.head<2>();
                ob.has_robot_dxy = true;
                ob.yaw_deg = detail::reanchorYawDeg(R_raw);
                ob.tilt_deg = detail::reanchorTiltAngleDeg(R_raw);
                // 只保留 yaw + 平移: solver tilt 不能进入子图 (否则 applyExitCorrection
                // 会把整段子图转斜). 目标位置仍精确落在纯底图探测解上.
                ob.correction = planarReanchorCorrection(in_pose, prop.pose);
                // 地面机器人 z 由平面约束/电梯锁决定, 不让纯底图 GICP 的 z 修正
                // 在 planar.apply 之前进入子图, 否则旧关键帧会留下竖直偏移.
                if (m_elevator_lock.load(std::memory_order_relaxed) ||
                    m_elevator_2d_primary.load(std::memory_order_relaxed) ||
                    m_fix_planar) {
                    ob.correction(2, 3) = 0.0;
                }
            }

            // 旧联合目标仍在缓存时, 位姿可能被它拉回修正前; 这段时间不做回滚/新纠正,
            // 等与当前子图代一致的目标切换后再判断.
            const bool target_fresh =
                !m_cached_target_joint || m_cached_epoch == m_submap_epoch.load();

            bool rolled_back = false;
            bool rollback_pending = false;
            if (m_reanchor_rollback.valid && target_fresh) {
                if (prop.converged && !prop.degenerate && !prop.time_limited && ob.base_before >= 0.0) {
                    const bool worse_than_before =
                        ob.base_before < m_reanchor_rollback.base_before &&
                        ob.base_before + gate.gain_margin < m_reanchor_rollback.base_after;
                    if (worse_than_before) {
                        m_reanchor_rollback.good_probes = 0;
                        ++m_reanchor_rollback.bad_probes;
                        if (m_reanchor_rollback.bad_probes < gate.confirm_frames) {
                            rollback_pending = true;   // 单次覆盖率先不回滚, 等多帧矛盾
                        } else if (m_reanchor_rollback.was_drop) {
                            // No pre-correction geometry to restore. Force recovery, never commit it.
                            correction_failed = true;
                            rolled_back = true;
                        } else {
                            Eigen::Matrix4d Tcur = Eigen::Matrix4d::Identity();
                            Tcur.block<3, 3>(0, 0) = out_pose.rot;
                            Tcur.block<3, 1>(0, 3) = out_pose.trans;
                            const Eigen::Matrix4d Tundo =
                                m_reanchor_rollback.applied_correction.inverse() * Tcur;
                            out_pose.rot = Tundo.block<3, 3>(0, 0);
                            out_pose.trans = Tundo.block<3, 1>(0, 3);
                            // 回滚也是世界系的一次整体修正: 视角跟踪的参照位姿一起搬回去, 不算运动。
                            m_view_tracker.rebase(m_reanchor_rollback.applied_correction.inverse());
                            const double pre_b = m_reanchor_rollback.base_before;
                            const double exp_a = m_reanchor_rollback.base_after;
                            {
                                std::lock_guard<std::mutex> lk(m_session_map_mu);
                                m_session_map.restore(m_reanchor_rollback.submap);
                            }
                            if (m_maintainer) m_maintainer->noteTrackingInterrupted();   // 回滚: 位姿跳回去, 访问按重启处理
                            m_on_submap = m_reanchor_rollback.was_on_submap;
                            m_have_submap_anchor = false;
                            m_last_joint_target_req = -1.0e9;
                            ++m_submap_epoch;
                            if (m_cached_target_joint) m_has_cached_target = false;
                            advanceProbeSegment();
                            m_have_prev_out = false;
                            clearReanchorRollback();
                            reanchor_applied_this_frame = true;
                            rolled_back = true;
                            std::cout << "[submap_state] BRIDGING rollback cause=probe_contradict base_before="
                                      << ob.base_before << " pre=" << pre_b << " expected_after=" << exp_a
                                      << std::endl;
                        }
                    } else if (ob.base_before + gate.gain_margin >= m_reanchor_rollback.base_after) {
                        m_reanchor_rollback.bad_probes = 0;
                        if (++m_reanchor_rollback.good_probes >= gate.confirm_frames) {
                            if (m_on_submap) m_bridge.noteGlobalSupport();
                            else m_bridge.onReanchored();
                            clearReanchorRollback();   // 连续探测确认修正有效: 提交, 释放旧快照
                        }
                    } else {
                        m_reanchor_rollback.good_probes = 0;
                        m_reanchor_rollback.bad_probes = 0;
                    }
                } else {
                    m_reanchor_rollback.good_probes = m_reanchor_rollback.bad_probes = 0;
                }
            }
            // Silence or an inconclusive probe is not a positive rollback confirmation.
            rollback_pending = rollback_pending || m_reanchor_rollback.valid;

            // ★无修正退出 (2026-12-24): 当前位姿本身已被纯底图连续支撑时, 不需要
            //   先制造一次"修正"才能退出桥接. 否则位姿已经正确但收益不足的机器人
            //   会永远留在 BRIDGING, 写图门一直关闭.
            const bool credible_now = baseSupportCredible(ob, bridgeCredibleBar());
            if (credible_now && !rolled_back) {
                ++m_base_credible_streak;
            } else {
                m_base_credible_streak = 0;
            }
            if (!rolled_back && !rollback_pending && m_on_submap &&
                m_base_credible_streak >= gate.confirm_frames) {
                m_on_submap = false;
                m_have_submap_anchor = false;
                m_bridge.onReanchored();   // 大变化区: 纯底图连续支撑 = 独立的全局支持确认
                advanceProbeSegment();
                { std::lock_guard<std::mutex> lock(m_bridge_diag_mu); m_bridge_last = m_bridge.last(); }
                requestTargetBuild(out_pose, false);
                std::cout << "[submap_state] BRIDGING->OPEN cause=base_credible_streak base_before="
                          << ob.base_before << " base_after=" << ob.base_after << std::endl;
            } else if (!rolled_back && !rollback_pending && m_on_submap && target_fresh) {
                const ReanchorDecision dec = m_reanchor_arbiter.observe(ob, gate);
                if (dec.confirmed()) {
                    // 修正前保留位姿+子图回退能力.
                    ReanchorRollback rb;
                    rb.valid = true;
                    rb.pose_before = out_pose;
                    rb.applied_correction = dec.correction;
                    rb.base_before = ob.base_before;
                    rb.base_after = ob.base_after;
                    rb.time = f.end_time;
                    rb.was_on_submap = true;
                    rb.was_drop = (dec.action == ReanchorAction::kDropSubmap);
                    {
                        std::lock_guard<std::mutex> lk(m_session_map_mu);
                        rb.submap = m_session_map.snapshot();
                    }
                    m_reanchor_rollback = rb;
                    m_reanchor_rollback_active.store(true);

                    Eigen::Matrix4d Tcur = Eigen::Matrix4d::Identity();
                    Tcur.block<3, 3>(0, 0) = out_pose.rot;
                    Tcur.block<3, 1>(0, 3) = out_pose.trans;
                    const Eigen::Matrix4d Tnew = dec.correction * Tcur;
                    out_pose.rot = Tnew.block<3, 3>(0, 0);
                    out_pose.trans = Tnew.block<3, 1>(0, 3);
                    // 重锚是世界系的一次整体修正 (2026-12-27): 视角跟踪的参照位姿一起搬过去,
                    // 不能被解释成走了 2 m。
                    m_view_tracker.rebase(dec.correction);
                    prop.pose = out_pose;   // 结果位姿同步成当前时刻 (下游写图/健康判定用)
                    res = prop;
                    accepted = true;
                    const double now_s = (res.pose.time > 0.0) ? res.pose.time : f.end_time;
                    if (dec.action == ReanchorAction::kAlignSubmap) {
                        // 小修正: 段级出口修正把整段关键帧漂移按序号线性摊平.
                        // ★末端约束必须落在**最后一个关键帧时刻**: 直接用当前 out_pose
                        //   会把关键帧之后的运动 (最多 1m/15°) 也当成漂移摊进子图,
                        //   每次重复纠正都会叠加. 这里把 C 作用到末关键帧位姿作为末端.
                        std::lock_guard<std::mutex> lk(m_session_map_mu);
                        PoseStamped last_kf;
                        if (m_session_map.lastKeyframePose(last_kf)) {
                            Eigen::Matrix4d Tlast = Eigen::Matrix4d::Identity();
                            Tlast.block<3, 3>(0, 0) = last_kf.rot;
                            Tlast.block<3, 1>(0, 3) = last_kf.trans;
                            const Eigen::Matrix4d Tend = dec.correction * Tlast;
                            PoseStamped end = last_kf;
                            end.rot = Tend.block<3, 3>(0, 0);
                            end.trans = Tend.block<3, 1>(0, 3);
                            m_session_map.applyExitCorrection(end);
                        } else {
                            m_session_map.applyExitCorrection(out_pose);
                        }
                    } else {
                        // 大修正/异常但确认充分: 旧子图不可信, 丢弃后在新位姿重建.
                        std::lock_guard<std::mutex> lk(m_session_map_mu);
                        m_session_map.reset(out_pose, now_s);
                    }
                    reanchor_applied_this_frame = true;
                    bumpSubmapEpoch();
                    if (m_cached_target_joint) m_has_cached_target = false;   // 不能把位姿拉回修正前

                    const bool exit_now = (ob.base_after >= m_monitor_cfg.credible_fitness);
                    // 已落地才允许使用 after；保持原扫描时间，不能把修正伪装成一次新观测。
                    advanceProbeSegment();
                    {
                        std::lock_guard<std::mutex> lk(m_reanchor_mu);
                        m_base_support = {ob.base_after, ob.base_after, prop_captured, prop_rev};
                    }
                    { std::lock_guard<std::mutex> lock(m_bridge_diag_mu); m_bridge_last = m_bridge.last(); }
                    m_have_prev_out = false;
                    if (exit_now) {
                        m_on_submap = false;
                        m_have_submap_anchor = false;
                        requestTargetBuild(out_pose, false);
                        std::cout << "[submap_state] BRIDGING->OPEN cause=probe_reanchor base_before="
                                  << ob.base_before << " base_after=" << ob.base_after
                                  << " action="
                                  << (dec.action == ReanchorAction::kAlignSubmap ? "align" : "drop_rebuild")
                                  << std::endl;
                        diag::log('I', "LocPipeline",
                                  "re-anchored to base (base-before/after arbiter)");
                    } else {
                        // 底图支撑仍低: 桥接态先保留 (状态机已在上面回到可信跟踪, 下一帧仍弱会再进准备), 使用已对齐/
                        // 重建后的子图.
                        m_last_joint_target_req = -1.0e9;
                        std::cout << "[submap_state] BRIDGING hold cause="
                                  << (dec.action == ReanchorAction::kAlignSubmap
                                          ? "probe_correction" : "probe_drop_rebuild")
                                  << " base_before=" << ob.base_before
                                  << " base_after=" << ob.base_after << " (< credible)"
                                  << std::endl;
                    }
                } else if (ob.converged) {
                    static double last_log = -1.0e9;
                    static std::string last_reason;
                    const std::string rs = dec.reason ? dec.reason : "";
                    if (rs != last_reason || f.end_time - last_log >= 5.0) {
                        last_log = f.end_time;
                        last_reason = rs;
                        std::cout << "[reanchor_probe] hold reason=" << rs
                                  << " base_before=" << ob.base_before
                                  << " base_after=" << ob.base_after
                                  << " streak=" << dec.confirm_streak << std::endl;
                    }
                }
            }
        }
    }
    // 地面/平面约束 (锁 z/roll/pitch; 坡道跟随地形)
    {
        // [pose_cmp] 追踪 33deg 倾角在哪一步出现/消失 (每 20 帧一条, 纯打印)
        static int cmp_n = 0;
        if (++cmp_n % 20 == 0) {
            auto rpy = [](const M3D& R) {
                Eigen::Vector3d v;
                v.x() = std::atan2(R(2, 1), R(2, 2)) * 57.2957795;
                v.y() = std::asin(std::max(-1.0, std::min(1.0, -R(2, 0)))) * 57.2957795;
                v.z() = std::atan2(R(1, 0), R(0, 0)) * 57.2957795;
                return v;
            };
            const Eigen::Vector3d rm = rpy(res.pose.rot);
            const Eigen::Vector3d rg = rpy(guess.rot);
            const Eigen::Vector3d ro = rpy(out_pose.rot);
            std::cout.setf(std::ios::fixed);
            std::cout.precision(2);
            std::cout << "[pose_cmp] accepted=" << accepted
                      << " match=(" << rm.x() << "," << rm.y() << "," << rm.z() << ")"
                      << " guess=(" << rg.x() << "," << rg.y() << "," << rg.z() << ")"
                      << " out=(" << ro.x() << "," << ro.y() << "," << ro.z() << ")"
                      << " z=" << out_pose.trans.z() << std::endl;
            std::cout.unsetf(std::ios::fixed);
        }
    }
    // 非 ground_plane 的平面约束仍在这里做 (scan_plane 等需要融合前的观测);
    // ground_plane 在融合后对最终输出做 (见下方输出限速之前).
    if (m_planar_cfg.mode != "ground_plane") m_planar.apply(out_pose, scan, ground_scan);
    // Local XYZ only. No session target, prior-only pose or simultaneous absolute update.
    corridor_fp::Observation fingerprint;
    const bool corridor_match = accepted && use_raw_tilt && res.converged &&
        res.trans_observability_valid && !reanchor_applied_this_frame && !correction_failed &&
        !body.block_write && !m_elevator_active.load() && !m_elevator_lock.load() &&
        m_has_cached_target && m_cached_target &&
        (!m_maintainer || m_cached_target_rev == m_maintainer->targetRevision());
    if (m_fp_mode != SlipMode::Off && m_corridor_out.state != CorridorState::Normal) {
        if (corridor_match && !m_cached_target_joint && m_corridor_out.axis_valid && match_scan &&
            m_status == LOCALIZED &&
            !m_abs_strong && !m_abs_tracking && !abs_used_this_frame && !abs_weak_conflict) {
            if (m_fp_target != m_cached_target) {
                m_fp.reset();
                m_fp_target = m_cached_target;
            }
            if (m_fp.due(f.end_time)) {
                const auto rays = beams_for_frame();
                fingerprint = m_fp.observe(m_cached_target->points, match_scan->points,
                    out_pose.trans, raw_structure.rot, {m_corridor_out.dir_x, m_corridor_out.dir_y, 0.},
                    f.end_time, rays.get());
            }
        } else {
            m_fp.discardViews();
        }
    }
    AxisObservation landmark_obs;
    ReflectorDelta relative;
    bool have_landmark = false;
    std::vector<IntensityLandmarkPoint> landmark_learn_pts;
    const bool weak_mode = m_corridor_out.state != CorridorState::Normal;
    const bool legacy = m_corridor_estimator_mode == CorridorLongitudinalMode::Legacy;
    const bool safe_view = m_status == LOCALIZED && m_has_cached_target && !m_cached_target_joint &&
                           !m_on_submap && !m_reanchor_rollback.valid && !reanchor_applied_this_frame &&
                           !correction_failed &&
                           (!m_maintainer || m_cached_target_rev == m_maintainer->targetRevision()) &&
                           !body.block_write && !m_elevator_active.load() && !m_elevator_lock.load() &&
                           !m_elevator_2d_primary.load() && !m_hyp.ambiguous() && !abs_weak_conflict;
    const bool independent = !m_abs_tracking && !m_abs_strong && !abs_used_this_frame;
    const bool track = weak_mode && m_corridor_out.axis_valid && safe_view && independent;
    // Use the IMU-propagated frame end for relative tracking. A bad or
    // rejected registration may neither supply rotation nor reset a good track.
    PoseStamped motion_pose = guess;
    if (track && m_landmark_tracker) {
        std::lock_guard<std::mutex> fk(m_fusion_mu);
        auto* ekf = dynamic_cast<EkfPoseFusion*>(m_fusion.get());
        if (ekf && ekf->covers(f.end_time)) motion_pose = ekf->predict(f.end_time);
        motion_pose.time = f.end_time;
    }
    const auto& lc = m_landmark_cfg;
    const bool separated =
        m_last_landmark_learning.time < 0 ||
        (out_pose.time > m_last_landmark_learning.time &&
         (out_pose.trans - m_last_landmark_learning.trans).head<2>().norm() >= lc.view_baseline_m);
    const bool learn_preconditions =
        m_intensity_landmarks && !m_landmark_static_loaded && separated && safe_view && accepted &&
        use_raw_tilt && res.converged && !m_inconsistent_streak && !m_unhealthy_streak &&
        !m_slip_block.load() && res.fitness >= lc.learn_min_fitness;
    if (m_landmark_tracker && !track) resetReflectorTracking();
    if (m_landmark_tracker && (track || learn_preconditions)) {
        std::vector<IntensityLandmarkPoint> body_pts;
        const float ith3 = static_cast<float>(m_landmark_cfg.scan3d_intensity_min);
        if (lc.use_scan3d && scan) {
            for (const auto& p : scan->points) {
                if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
                    !std::isfinite(p.intensity) || p.intensity < ith3) {
                    continue;
                }
                IntensityLandmarkPoint lp;
                lp.x = p.x;
                lp.y = p.y;
                lp.z = p.z;
                lp.intensity = p.intensity;
                lp.stamp = f.end_time;
                body_pts.push_back(lp);
                if (body_pts.size() > 4096) break;
            }
        }
        // 2D 高强点: 取最近一帧不晚于 3D 帧末的扫描; 每条光束按自己的测量时间戳
        // (header.stamp + i*time_increment) 找对应时刻位姿, 先投到 map 系再换到本帧
        // 帧末体坐标系, 与去畸变后的 3D 点在同一时间基准下聚类/匹配/学习.
        std::vector<IntensityLandmarkPoint> scan2d_pts;
        double scan2d_stamp = -1.0;
        {
            std::lock_guard<std::mutex> lk(m_ext_landmark_mu);
            for (auto it = m_ext_landmark_scans.begin(); it != m_ext_landmark_scans.end();) {
                if (it->stamp < f.end_time - 0.35) {
                    it = m_ext_landmark_scans.erase(it);
                } else {
                    ++it;
                }
            }
            int best_idx = -1;
            double best_stamp = -1.0;
            for (size_t i = 0; i < m_ext_landmark_scans.size(); ++i) {
                const auto& s = m_ext_landmark_scans[i];
                if (s.stamp > f.end_time + 1e-6 ||
                    std::any_of(s.pts.begin(), s.pts.end(),
                                [&](const auto& p) { return p.stamp > f.end_time + 1e-6; }))
                    continue;  // 未来帧留给下一帧
                if (best_stamp < 0.0 || s.stamp > best_stamp) {
                    best_stamp = s.stamp;
                    best_idx = static_cast<int>(i);
                }
            }
            if (best_idx >= 0) {
                scan2d_stamp = m_ext_landmark_scans[static_cast<size_t>(best_idx)].stamp;
                scan2d_pts = m_ext_landmark_scans[static_cast<size_t>(best_idx)].pts;
                m_ext_landmark_scans.erase(m_ext_landmark_scans.begin(),
                                           m_ext_landmark_scans.begin() + best_idx + 1);
            }
        }
        if (lc.use_scan2d && !scan2d_pts.empty() && scan2d_pts.size() <= 4096 && scan2d_stamp > 0.) {
            // ROS passes lidar-frame points. Use one trajectory for both endpoints:
            // the GICP innovation is not part of the intra-scan motion.
            std::lock_guard<std::mutex> fk(m_fusion_mu);
            auto* ekf = dynamic_cast<EkfPoseFusion*>(m_fusion.get());
            const bool covered = ekf && ekf->covers(f.end_time);
            const PoseStamped end = covered ? ekf->predict(f.end_time) : out_pose;
            for (const auto& p : scan2d_pts) {
                if (!std::isfinite(p.intensity) || p.intensity < lc.scan2d_intensity_min) continue;
                const double tp = p.stamp > 0 ? p.stamp : scan2d_stamp;
                if (!std::isfinite(tp) || tp > f.end_time + 1e-6 || f.end_time - tp > .35) continue;
                auto q = lidarReflectorInBody(p, m_lidar_to_imu);
                if (covered && ekf->covers(tp)) {
                    q = reprojectLandmarkPoint(q, ekf->predict(tp), end);
                } else if (deskew_model.valid && deskew_model.span_ms > 0. &&
                           (f.end_time - tp) * 1000. <= deskew_model.span_ms) {
                    PointType u{}, v{};
                    u.x = q.x;
                    u.y = q.y;
                    u.z = q.z;
                    u.curvature = static_cast<float>(deskew_model.span_ms - (f.end_time - tp) * 1000.);
                    deskewPoint(deskew_model, u, v);
                    q.x = v.x;
                    q.y = v.y;
                    q.z = v.z;
                } else if (f.end_time - tp > .02)
                    continue;
                q.stamp = f.end_time;
                body_pts.push_back(q);
            }
        }
        if (track) {
            V3D axis(m_corridor_out.dir_x, m_corridor_out.dir_y, 0.);
            if (axis.dot(m_reflector_axis) < 0.) axis = -axis;
            // Keep one projection basis for the entire matching window.
            if (axis.dot(m_reflector_axis) > .995)
                axis = m_reflector_axis;
            else {
                resetReflectorTracking();
                m_reflector_axis = axis;
            }
            if (lc.relative_enabled) {
                ReflectorWalls walls(axis);
                if (!body_pts.empty() && body_pts.size() <= 4096 && scan && m_cached_target)
                    walls.build(m_cached_target->points, scan->points, motion_pose,
                                lc.scan3d_intensity_min);
                relative = m_reflector_motion.update(body_pts, motion_pose, axis, lc, m_quality, &walls);
                if (relative.valid) {
                    // Express the motion target at the registration pose used by
                    // the common selector. The endpoint stays prediction-independent.
                    relative.offset += axis.dot(motion_pose.trans - out_pose.trans);
                }
            }
            if (body_pts.size() > 4096) {
                landmark_obs.reason = "clutter";
            } else if (lc.use_intensity_landmarks && m_intensity_landmarks && !body_pts.empty()) {
                const auto targets = m_intensity_landmarks->confirmedNear(
                    lc.learn_min_hits, out_pose.trans,
                    lc.signature.window_m + lc.signature.search_radius_m);
                if (int(targets.size()) >= lc.min_landmark_points) {
                    landmark_obs = m_landmark_tracker->observeSparse(body_pts, out_pose, targets, axis);
                } else {
                    landmark_obs.reason = "no_landmark_map";
                    landmark_obs.map_points = static_cast<int>(targets.size());
                }
            } else if (!lc.use_intensity_landmarks && m_cached_target && match_scan) {
                landmark_obs = m_landmark_tracker->observe(match_scan, out_pose, m_cached_target, axis);
            } else {
                landmark_obs.reason = "no_input";
            }
            // Shadow data must never change an active source's decisions.
            const bool joint = lc.joint_geometry && (m_fp_mode == SlipMode::Apply ||
                                                     (lc.shadow && m_fp_mode == SlipMode::Observe));
            if (!body_pts.empty() || !lc.use_intensity_landmarks)
                have_landmark = m_landmark_consistency.confirm(landmark_obs, out_pose, axis, lc,
                                                               joint ? &fingerprint : nullptr);
        }
        // 走廊弱轴没有静态反光贴地图时必须能自举, 否则升级/重启后永远停在
        // no_landmark_map; 有地图后由下方 landmarkLearningGate 的冲突门保护.
        const size_t lm_confirmed =
            m_intensity_landmarks ? m_intensity_landmarks->confirmedCount(
                                        std::max(1, lc.learn_min_hits)) : 0;
        const bool lm_bootstrap =
            lm_confirmed < static_cast<size_t>(std::max(1, lc.min_landmark_points));
        const bool pose_along_confident =
            lm_bootstrap ||
            landmarkLearningPoseConfident(weak_mode, m_abs_strong, have_landmark,
                                          res.trans_sigma_axis, lc.learn_max_axis_sigma_m);
        const bool geometry_ok =
            m_abs_strong ||
            (!weak_mode && corridor_match && res.trans_ratio >= m_structure_ratio) ||
            (weak_mode && (lm_bootstrap || have_landmark || pose_along_confident));
        const bool can_learn =
            learn_preconditions && geometry_ok && pose_along_confident;
        if (can_learn && !body_pts.empty() && body_pts.size() <= 4096)
            landmark_learn_pts = std::move(body_pts);
    }
    auto correction = legacy ? selectCorridorCorrection(
                                   fingerprint, m_fp.cfg, m_fp_mode == SlipMode::Apply, landmark_obs,
                                   have_landmark, relative, lc, m_reflector_axis,
                                   m_corridor_out.degenerate && !m_corridor_out.verifying_exit &&
                                       res.trans_observability_valid && res.trans_ratio < m_structure_ratio)
                             : CorridorCorrection{};
    if (track && legacy && m_fp_mode == SlipMode::Apply) {
        m_corridor_evidence.check(correction, fingerprint, landmark_obs, have_landmark, out_pose,
                                  motion_pose.trans, lc);
    } else
        m_corridor_evidence.reset();
    const bool replace_axis = correction.active();
    const double axis_position = correction.axis.dot(out_pose.trans) + correction.offset;
    bool axis_used = false;
    const bool rejected_before_fusion = !accepted;
    auto apply_axis = [&]() {
        const double cap = correction.cap;
        if (!m_fusion || m_fusion->name() == "direct") {
            out_pose.trans += correction.axis * std::clamp(correction.gain * correction.offset, -cap, cap);
            axis_used = true;
        } else {
            const double residual =
                axis_position - correction.axis.dot(m_fusion->predict(out_pose.time).trans);
            if (std::isfinite(residual) && std::abs(residual) <= correction.limit) {
                if (correction.source == CorridorCorrection::Source::Relative) {
                    auto* ekf = dynamic_cast<EkfPoseFusion*>(m_fusion.get());
                    axis_used =
                        ekf && ekf->onAxisDisplacement(relative.from, out_pose.time, correction.axis,
                                                       residual, correction.gain, cap,
                                                       lc.slip_guard && relative.slipping && m_odom_fuse);
                } else {
                    m_fusion->onAxisObservation(correction.axis, residual, correction.sigma, cap);
                    axis_used = true;
                }
            }
        }
    };
    if (reanchor_applied_this_frame) {
        // 已确认修正/回滚是参考系切换。不能用普通匹配增益再缩小一次，
        // 也不能让本帧的拒配兜底从旧滤波状态覆盖回滚结果。
        out_pose.time = f.end_time;
        syncProbeAnchor(out_pose);
    } else if (accepted) {
        const bool belief_active_fusion =
            m_corridor_estimator_mode == CorridorLongitudinalMode::MultiHypothesis &&
            m_corridor_belief.active();
        // ★顺序 (2026-11-26 根因): 先融合, 再让先验锚定**融合输出** (见下方)。
        //   旧顺序先锚定原始匹配 —— 匹配在长墙/对称区是"谷底自由"量 (GICP 每帧
        //   返回输入+0.3°), 锚定它等于把棘轮直接灌进 guess (yaw 4~6°/s 自转),
        //   子图按 res.pose 写入被抹成扇形。融合输出按协方差增益过滤 (yaw 同 roll/pitch),
        //   并在线吸收陀螺残余零偏 (2026-12-02, 替代原固定 yaw_gain 互补滤波)。
        // 位姿融合层: 把匹配结果作为"带协方差的观测"喂给估计器 (direct 模式下等价于直通)
        {
            std::lock_guard<std::mutex> fk(m_fusion_mu);
            const double yaw_pf = std::atan2(out_pose.rot(1, 0), out_pose.rot(0, 0)) * 57.2957795;
            double yaw_pf_2 = yaw_pf;
            if (m_fusion) {
                // legacy: 沿轴是否保持交给融合层按当前帧协方差/退化比自适应判定
                // (res.trans_ratio < fusion.degenerate_trans_ratio 才全 hold). 不能把
                // "走廊态" 整个当成不可观: 现场 ratio_enter=0.25/ratio_exit=0.40 比融合
                // 退化门 0.06 宽得多, 整段走廊长期 hold 会让里程计速度尺度偏差无处修正,
                // 沿廊静默漂移直到低覆盖率/LOST.
                // multi_hypothesis: belief 激活时显式沿走廊轴保持 (即使 trans_ratio 恢复),
                // 3D 只更新横向/航向, 纵向由 belief 后验注入.
                const bool multihyp_axis_hold =
                    m_corridor_estimator_mode == CorridorLongitudinalMode::MultiHypothesis &&
                    (m_corridor_out.state != CorridorState::Normal || belief_active_fusion);
                m_fusion->setAlongAxisHold(multihyp_axis_hold || replace_axis);
                if (replace_axis) {
                    m_fusion->setAlongAxisHoldAxis(correction.axis);
                } else if (belief_active_fusion) {
                    m_fusion->setAlongAxisHoldAxis(
                        Eigen::Vector3d(m_corridor_belief.axisX(), m_corridor_belief.axisY(), 0.0));
                } else {
                    m_fusion->setAlongAxisHoldAxis(Eigen::Vector3d::Zero());
                }
                const FusionDiag diag_before = m_fusion->diag();
                m_fusion->onMatch(out_pose, res.cov, res);
                const FusionDiag diag_after = m_fusion->diag();
                if (m_fusion->name() != "direct" &&
                    (diag_after.rejected_chi2 > diag_before.rejected_chi2 ||
                     diag_after.rejected_stale > diag_before.rejected_stale)) {
                    accepted = false;
                    reject_reason = (diag_after.rejected_stale > diag_before.rejected_stale)
                                        ? "fusion_stale" : "fusion_chi2";
                    m_match_consensus = consensus_snapshot;
                    m_corridor_belief = belief_snapshot;
                    m_corridor_belief_have_guess = belief_have_guess_snapshot;
                    m_corridor_belief_last_guess_s = belief_last_guess_s_snapshot;
                    m_corridor_belief_origin_x = belief_origin_x_snapshot;
                    m_corridor_belief_origin_y = belief_origin_y_snapshot;
                    m_corridor_belief_release_streak = belief_release_snapshot;
                    m_corridor_belief_3d_log_s = belief_3d_log_s_snapshot;
                }
                if (accepted && belief_active_fusion && m_corridor_belief.confident() &&
                    m_fusion->name() != "direct") {
                    const double ax = m_corridor_belief.axisX();
                    const double ay = m_corridor_belief.axisY();
                    const PoseStamped fp = m_fusion->predict(out_pose.time);
                    if (fp.trans.allFinite()) {
                        const double est_s = corridorLocalProjection(
                            fp.trans.x(), fp.trans.y(),
                            m_corridor_belief_origin_x, m_corridor_belief_origin_y, ax, ay);
                        const double off = beliefEstimate() - est_s;
                        const double sig = std::max(m_corridor_belief_cfg.min_meas_sigma_m,
                                                    m_corridor_belief.sigma());
                        if (std::isfinite(off)) {
                            m_fusion->onAxisObservation(Eigen::Vector3d(ax, ay, 0.0), off,
                                                        sig, m_corridor_belief_cfg.max_step_m);
                        }
                    }
                }
            }
            const FusionDiag fdg = m_fusion ? m_fusion->diag() : FusionDiag{};
            if (accepted && replace_axis &&
                (!m_fusion || m_fusion->name()=="direct" || fdg.dir_gain_weak>=0.))
                apply_axis();
            // eskf: 下游看到的位姿改用融合输出 (单帧修正有界)
            if (m_fusion && m_fusion->name() != "direct") {
                out_pose = m_fusion->predict(out_pose.time);
                yaw_pf_2 = std::atan2(out_pose.rot(1, 0), out_pose.rot(0, 0)) * 57.2957795;
                if (m_yaw_trace_n >= 0 && m_yaw_trace_n < 250) {
                    ++m_yaw_trace_n;
                    std::cout << "[YawTrace] n=" << m_yaw_trace_n
                              << std::fixed << std::setprecision(3)
                              << " acc=" << (accepted ? 1 : 0)
                              << " fit=" << res.fitness
                              << " yaw_guess=" << std::atan2(guess.rot(1,0), guess.rot(0,0)) * 57.2957795
                              << " yaw_res=" << std::atan2(res.pose.rot(1,0), res.pose.rot(0,0)) * 57.2957795
                              << " yaw_pf=" << yaw_pf << " yaw_pf2=" << yaw_pf_2
                              << " yaw_share=" << [&] {
                                     double num = 0.0, den = 0.0;
                                     for (int i = 0; i < 6; ++i) {
                                         const double l = res.hess_eigvals(i);
                                         den += l;
                                         num += l * res.hess_eigvecs(2, i) *
                                                res.hess_eigvecs(2, i);
                                     }
                                     return den > 1e-12 ? num / den : -1.0;
                                 }()
                              << " small_ratio=" << res.smallest_eig_ratio
                              << " k_yaw=" << fdg.last_gain_yaw
                              << " b_yaw=" << fdg.yaw_bias
                              << " bias_clamp=" << fdg.bias_clamped
                              << std::endl;
                }
                // [FusProbe] (ROSIWIT_LOC_PROBE=1) 融合层内部状态: 平面锁之前的姿态
                // (roll/pitch 是否被匹配修正带歪)、位置 vs 匹配、修正量与门控诊断
                if (kLocProbe) {
                    const FusionDiag fd = m_fusion->diag();
                    const M3D& Rf = out_pose.rot;
                    std::ostringstream os;
                    os << std::fixed << std::setprecision(3) << "[FusProbe] t=" << out_pose.time
                       << " fx=" << out_pose.trans.x() << " fy=" << out_pose.trans.y()
                       << " fz=" << out_pose.trans.z()
                       << " mx=" << res.pose.trans.x() << " my=" << res.pose.trans.y()
                       << " roll=" << std::setprecision(2)
                       << std::atan2(Rf(2, 1), Rf(2, 2)) * 57.2957795
                       << " pitch=" << std::asin(std::max(-1.0, std::min(1.0, -Rf(2, 0)))) * 57.2957795
                       << " yaw=" << std::atan2(Rf(1, 0), Rf(0, 0)) * 57.2957795
                       << " applied_t=" << fd.applied_trans << " gain_t=" << fd.last_gain_trans
                       << " chi2=" << fd.last_chi2 << " odom_w=" << fd.odom_weight
                       << " acc=" << fd.accepted << " rej_chi2=" << fd.rejected_chi2
                       << " rej_inplace=" << fd.rejected_in_place;
                    std::cout << os.str() << std::endl;
                }
            }
        }
        if (m_fusion && m_fusion->name() == "direct" && belief_active_fusion &&
            m_corridor_belief.confident()) {
            const double ax = m_corridor_belief.axisX();
            const double ay = m_corridor_belief.axisY();
            const double est_s = corridorLocalProjection(
                out_pose.trans.x(), out_pose.trans.y(),
                m_corridor_belief_origin_x, m_corridor_belief_origin_y, ax, ay);
            double step = beliefEstimate() - est_s;
            if (m_corridor_belief_cfg.max_step_m > 0.0) {
                step = std::max(-m_corridor_belief_cfg.max_step_m,
                                std::min(m_corridor_belief_cfg.max_step_m, step));
            }
            if (std::isfinite(step)) {
                out_pose.trans.x() += ax * step;
                out_pose.trans.y() += ay * step;
            }
        }
        // ★写图一致性: 融合位姿与本次匹配的差。收敛窗口内 (重定位后融合按协方差增益
        //   逼近地图值时) 这个差是 1° 以内; 以未收敛位姿写图会把收敛
        //   过程的偏差烙进子图 (实机测: 激光 vs 子图恒差 1.25°, 2026-11-26)。
        {
            const M3D Rg = out_pose.rot * res.pose.rot.transpose();
            m_sm_match_gap_deg =
                std::acos(std::max(-1.0, std::min(1.0, (Rg.trace() - 1.0) * 0.5))) *
                57.2957795;
            m_sm_match_gap_m = (out_pose.trans - res.pose.trans).norm();
        }
        if (accepted) {
            // 先验锚定融合输出 (yaw 已被互补增益过滤, 原始匹配不再驱动闭环)
            {
                std::lock_guard<std::mutex> prior_lk(m_prior_mu);
                auto* ekf = dynamic_cast<EkfMotionPrior*>(m_prior.get());
                if (ekf && (belief_active_fusion || (res.trans_observability_valid &&
                           res.trans_ratio < m_fusion_cfg.degenerate_trans_ratio)))
                    ekf->onWeakMatch(out_pose);
                else m_prior->onMatch(out_pose);
            }
            if (use_raw_tilt && !reanchor_applied_this_frame && !m_abs_strong &&
                !m_elevator_lock.load() && res.fitness >= 0.6 && res.tilt_cov.allFinite())
                updateMapTilt(raw_structure, res.tilt_cov);
            m_last_accepted = out_pose;      // 逸出保护用的回退锚点
            m_have_last_accepted = true;
        }
    }
    // An independently confirmed absolute strip sequence can bridge a missed
    // registration. Never override a stale/chi-square rejection by the filter.
    if (!reanchor_applied_this_frame && rejected_before_fusion && correction.source == CorridorCorrection::Source::Reflector) {
        std::lock_guard<std::mutex> fk(m_fusion_mu);
        if (auto* ekf = dynamic_cast<EkfPoseFusion*>(m_fusion.get()); ekf && ekf->covers(out_pose.time))
            apply_axis();
    }
    // multi_hypothesis: 匹配被拒帧也要把 belief 纵向后验经融合限幅体现在输出上,
    // 否则姿态/横向还在但沿轴预测会自由漂移.
    if (!accepted && m_corridor_estimator_mode == CorridorLongitudinalMode::MultiHypothesis &&
        m_corridor_belief.active() && m_corridor_belief.confident()) {
        const double ax = m_corridor_belief.axisX();
        const double ay = m_corridor_belief.axisY();
        if (!m_fusion || m_fusion->name() == "direct") {
            const double est_s = corridorLocalProjection(
                out_pose.trans.x(), out_pose.trans.y(),
                m_corridor_belief_origin_x, m_corridor_belief_origin_y, ax, ay);
            double step = beliefEstimate() - est_s;
            if (m_corridor_belief_cfg.max_step_m > 0.0) {
                step = std::max(-m_corridor_belief_cfg.max_step_m,
                                std::min(m_corridor_belief_cfg.max_step_m, step));
            }
            if (std::isfinite(step)) {
                out_pose.trans.x() += ax * step;
                out_pose.trans.y() += ay * step;
            }
            std::lock_guard<std::mutex> prior_lk(m_prior_mu);
            if (m_prior) m_prior->onAnchor(out_pose);
        } else {
            {
                std::lock_guard<std::mutex> fk(m_fusion_mu);
                const PoseStamped fp = m_fusion->predict(out_pose.time);
                if (fp.trans.allFinite()) {
                    const double est_s = corridorLocalProjection(
                        fp.trans.x(), fp.trans.y(),
                        m_corridor_belief_origin_x, m_corridor_belief_origin_y, ax, ay);
                    const double off = beliefEstimate() - est_s;
                    const double sig = std::max(m_corridor_belief_cfg.min_meas_sigma_m,
                                                m_corridor_belief.sigma());
                    if (std::isfinite(off)) {
                        m_fusion->onAxisObservation(Eigen::Vector3d(ax, ay, 0.0), off, sig,
                                                    m_corridor_belief_cfg.max_step_m);
                    }
                }
                out_pose = m_fusion->predict(out_pose.time);
            }
            std::lock_guard<std::mutex> prior_lk(m_prior_mu);
            if (m_prior) m_prior->onAnchor(out_pose);
        }
    }
    // 被拒帧的对外位姿必须和高频预测同源. coast 重锚只改匹配初值 guess, 不能把
    // 帧输出冻结在最后一次接受位姿上: 否则 10Hz 帧输出与 20Hz ESKF 预测在连续拒帧时
    // 分叉, /curr_localization_pose 与 /slam/info 会在旧位姿和预测位姿之间来回跳.
    if (!accepted && !reanchor_applied_this_frame) {
        if (m_fusion && m_fusion->name() != "direct") {
            PoseStamped fp;
            {
                std::lock_guard<std::mutex> fk(m_fusion_mu);
                fp = m_fusion->predict(f.end_time);
            }
            if (fp.trans.allFinite() && fp.rot.allFinite()) {
                fp.time = f.end_time;
                out_pose = fp;
                std::lock_guard<std::mutex> prior_lk(m_prior_mu);
                if (m_prior) m_prior->onAnchor(out_pose);
            }
        } else if (m_prior) {
            std::lock_guard<std::mutex> prior_lk(m_prior_mu);
            out_pose = m_prior->predict(f.end_time);
            out_pose.time = f.end_time;
        }
    }
    // 学习用最终融合/锚定后的位姿写入 map（不再用融合前原始匹配位姿），
    // 避免弱轴方向上的漂移被烘进自学习 landmark 地图.
    m_corridor_evidence.commit(out_pose.trans);
    if (track && lc.relative_enabled) {
        if (!correction.conflict && !(axis_used && correction.absolute()))
            m_reflector_motion.commitStart(out_pose);
        else
            m_reflector_motion.reset();
    }
    if (accepted && !landmark_learn_pts.empty() && !correction.conflict && !relative.slipping &&
        (m_last_landmark_learning.time < 0 ||
         (out_pose.trans - m_last_landmark_learning.trans).head<2>().norm() >= lc.view_baseline_m)) {
        // Compare against previously confirmed anchors before merging a
        // newly trusted view. Do not drag an established group along with a pose jump.
        const auto local = m_intensity_landmarks->confirmedNear(
            lc.learn_min_hits, out_pose.trans, lc.signature.window_m + lc.signature.search_radius_m);
        bool consistent = true;
        V3D u(res.trans_weak_dir.x(), res.trans_weak_dir.y(), 0.);
        if (int(local.size()) >= lc.min_landmark_points && u.allFinite() && u.norm() > .2) {
            const auto check = m_landmark_tracker->observeSparse(landmark_learn_pts, out_pose, local, u);
            consistent = landmarkLearningGate(true, true, check.valid, check.offset, lc.learn_conflict_m,
                                              check.reason) &&
                         std::string(check.reason) != "clutter";
        }
        if (consistent) {
            m_intensity_landmarks->addBodyScan(landmark_learn_pts, out_pose);
            m_last_landmark_learning = out_pose;
            m_landmarks_dirty = true;
            flushIntensityLandmarks();
        }
    }
    if (legacy && track && !lc.shadow && lc.slip_guard && relative.slipping && m_corridor_out.degenerate &&
        !correction.conflict && accepted && m_odom_fuse && res.trans_observability_valid &&
        res.trans_ratio < m_structure_ratio)
        m_reflector_slip_stamp.store(f.end_time);
    if (m_landmark_tracker && track &&
        (relative.pairs || have_landmark || correction.conflict ||
         f.end_time - m_landmark_last_log_s >= 1.)) {
        m_landmark_last_log_s = f.end_time;
        std::ostringstream os;
        os << "[landmark] " << landmark_obs.reason << " offset=" << landmark_obs.offset
           << " votes=" << landmark_obs.score << " second=" << landmark_obs.second
           << " confirmed=" << have_landmark << " shadow=" << lc.shadow << " tracks=" << relative.pairs
           << " measured=" << relative.distance << " wheel_ok=" << relative.wheel_ok
           << " wheel=" << relative.wheel << " stationary=" << relative.stationary
           << " slip=" << relative.slipping << " scale=" << relative.slip_scale
           << " suspect_group=" << relative.suspect_group << " conflict=" << correction.conflict
           << " relock=" << m_corridor_evidence.needsRelock()
           << " absolute_used=" << (axis_used && correction.source == CorridorCorrection::Source::Reflector)
           << " relative_used=" << (axis_used && correction.source == CorridorCorrection::Source::Relative);
        diag::log('I', "LocPipeline", os.str());
    }
    m_frame_perf->mark(1);     // post 子阶段: 子图探测 / 位姿融合 / 先验更新 之后
    // ground_plane 作用在**最终输出**位姿上 (融合/绝对观测之后), 保证发布出去的就是
    // 被约束过的姿态/高度. ground_scan 是裁剪前的点云 (含地面).
    if (m_planar_cfg.mode == "ground_plane") m_planar.apply(out_pose, scan, ground_scan);
    // 电梯锁优先于 ground_plane: 进梯期间保持进梯瞬间的 roll/pitch 和 z.
    // 放在诊断打印之前, 让 [pose_cmp] after_planar 看到的就是最终发布位姿.
    if (m_elevator_lock.load(std::memory_order_relaxed)) planarizePose(out_pose);
    {
        static int cmp_n = 0;
        if (++cmp_n % 20 == 0) {
            const double r = std::atan2(out_pose.rot(2, 1), out_pose.rot(2, 2)) * 57.2957795;
            const double pi_ = std::asin(std::max(-1.0, std::min(1.0, -out_pose.rot(2, 0)))) * 57.2957795;
            std::cout.setf(std::ios::fixed);
            std::cout.precision(2);
            std::cout << "[pose_cmp] after_planar rpy=(" << r << "," << pi_
                      << ") z=" << out_pose.trans.z() << std::endl;
            std::cout.unsetf(std::ios::fixed);
        }
    }
    // ---- 输出位姿限速 (安全防护, 2026-11-26) ----
    // 匹配在两个对齐之间振荡时, 单帧位姿跳变可达 ±15m —— 直通导航会让导航
    // 看到"瞬移"而急停/窜车 (实机: 机器人被吓跑)。这里把超物理上限的位姿变化
    // 按上限速度滑移输出; 合法跳变 (种子/有界恢复/换图) 走 m_out_lim_bypass 旁路。
    // 限速只服务对外输出。过渡位姿不对应扫描采集位置，不得用于写图或重锚。
    const PoseStamped tracking_pose = out_pose;
    bool output_limited = false;
    if (m_out_lim_bypass) {
        m_out_lim_bypass = false;
        m_out_lim_valid = false;
    }
    if (m_out_lim_valid) {
        const double dtl = out_pose.time - m_out_lim_prev.time;
        if (dtl > 1e-3 && dtl < 0.5) {
            const double v = (out_pose.trans - m_out_lim_prev.trans).norm() / dtl;
            output_limited = limitPoseStep(m_out_lim_prev, m_out_v_max, m_out_wz_max, out_pose,
                                           m_base_r_valid ? &m_base_r : nullptr);
            if (output_limited && v > m_out_v_max) {
                static double s_lv = 0.0;
                if (out_pose.time - s_lv > 2.0) {
                    s_lv = out_pose.time;
                    std::cout << "[OutLim] 位姿跳变限速: " << v << " m/s -> "
                              << m_out_v_max << " m/s" << std::endl;
                }
            }
        }
    }
    confirmed = accepted || m_abs_strong || m_abs_tracking;
    m_out_lim_prev = out_pose;
    m_out_lim_valid = true;
    m_pose = out_pose;
    m_last_match = res;
    m_last_match.pose = out_pose;
    // ---- 长走廊模式 (2026-11-30): 方向性退化 + 沿弱轴累计 ----
    // 只观察并禁写图; 沿轴搜索在后台 worker (Step 3)。fit 高不代表纵向可信,
    // 所以判据用 trans_ratio/累计位移, 不用 fitness。
    {
        CorridorInput ci;
        ci.converged = res.converged;
        ci.trans_ratio = res.trans_ratio;
        ci.trans_valid = res.trans_observability_valid;
        ci.weak_dir = res.trans_weak_dir;
        ci.time = f.end_time;
        ci.pos = tracking_pose.trans;
        if (m_fusion_cfg.lever_valid) ci.pos -= tracking_pose.rot * m_fusion_cfg.lever_arm;
        ci.sigma_axis = res.trans_sigma_axis;
        // 绝对锚 (反光板/大修正) 在上面的 absolute 块里已经 resetCorridorState(),
        // 走到这里状态必然是 Normal, 不需要再标记 abs_anchor。
        ci.abs_anchor = false;
        ci.exit_observation_ok = !output_limited && accepted && corridor_match &&
            (!m_cached_target_joint || !m_corridor_base_only) && res.fitness >= m_monitor_cfg.degraded_fitness;
        const double remaining = std::abs(axis_position - correction.axis.dot(out_pose.trans));
        ci.axis_verified = !output_limited && axis_used && correction.absolute() && remaining <= .15;
        ci.axis_conflict = correction.fresh_conflict || (axis_used && correction.absolute() && remaining > .35);
        if (!accepted) m_fp.discardViews();
        const bool was_verifying = m_corridor_out.verifying_exit;
        m_corridor_out = m_corridor.update(ci);
        if ((axis_used && correction.absolute()) || (!was_verifying && m_corridor_out.verifying_exit)) {
            ++m_corridor_pose_version;
            m_axis_confirmation = {};
            if (m_corridor_worker) m_corridor_worker->cancel();
        }
        if (fingerprint.sampled) {
            const auto& r = fingerprint.result;
            std::ostringstream os;
            os << "[corridor_fp] " << r.reason << " offset=" << r.offset
               << " score=" << r.score << " second=" << r.second << " overlap=" << r.overlap
               << " support=" << r.support << " confirmed=" << fingerprint.confirmed
               << " used=" << (axis_used && correction.source==CorridorCorrection::Source::Geometry) << " exit_verify=" << m_corridor_out.verifying_exit;
            diag::log('I', "LocPipeline", os.str());
        }
        if (m_corridor_out.exited) {
            resetReflectorTracking();
            m_fp.reset();
            m_fp_target.reset();
        }
        if (m_corridor_out.state == CorridorState::Normal) m_suspect_since = -1;
        else if (m_suspect_since < 0) m_suspect_since = f.end_time;
        if (m_corridor_out.entered || m_corridor_out.exited) {
            // 新走廊段 / 离开走廊: 旧段在途重锁结果作废 (L03).
            ++m_corridor_epoch;
            if (m_corridor_worker) m_corridor_worker->cancel();
            if (m_corridor_out.exited) {
                // 普通退出后进入下一段: 提交时间/里程重新计, 不能被上一段的 28m 阻塞 (L02).
                m_last_corridor_submit_t = -1.0e9;
                m_last_corridor_submit_travel = 0.0;
            }
            // 纯底图缓存跨出入口仍可复用，联合目标由下一帧按实际模式拦截。
            m_weak_abs_filter.reset();
        }
        // 单帧跳变/锚把 axis_travel 清零时, 旧提交里程基准也必须清 (L02).
        if (m_corridor_out.axis_travel < m_last_corridor_submit_travel) {
            m_last_corridor_submit_travel = 0.0;
        }
        // multi_hypothesis: 走廊模式退出不复位 belief —— 纵向后验继续持有, 直到 3D
        // 纵向观测既可观又通过证据门并与后验一致时由 updateCorridorBeliefAfterMatch 释放.
        if (m_corridor_out.entered) {
            diag::log('I', "LocPipeline",
                      "corridor mode ON tratio=" + std::to_string(res.trans_ratio) +
                          " dir=(" + std::to_string(m_corridor_out.dir_x) + "," +
                          std::to_string(m_corridor_out.dir_y) + ") travel=" +
                          std::to_string(m_corridor_out.axis_travel));
        } else if (m_corridor_out.exited) {
            diag::log('I', "LocPipeline", "corridor mode OFF (observability recovered / anchor)");
        }
        // 走廊里每 period / 每 min_travel 提交一次后台沿轴搜索 (只做一维)
        if (!output_limited && !reanchor_applied_this_frame && !m_reanchor_rollback.valid)
            maybeSubmitCorridorRelock(match_scan, f.end_time);
    }
    // 退化帧禁止自更新写图: 错位姿的扫描会把"错走廊"固化成自洽错图, 比漂移更危险。
    if (m_quality_enabled) {
        const bool structure = raw_pure && !reanchor_applied_this_frame && accepted && res.converged &&
            res.trans_observability_valid && res.trans_ratio >= m_structure_ratio && !m_cached_target_joint && !m_on_submap &&
            !m_hyp.ambiguous() && anchorOk(res,accepted) &&
            (!m_maintainer || m_cached_target_rev == m_maintainer->targetRevision());
        const auto live = m_quality.at(f.end_time, m_ground_mode == SlipMode::Apply);
        V3D center = raw_structure.trans;
        if (m_fusion_cfg.lever_valid) center -= raw_structure.rot*m_fusion_cfg.lever_arm;
        const auto s = m_budget.update(f.end_time, live, structure, m_slip_limit, center);
        const auto report = m_ground_mode == SlipMode::Observe ?
            m_shadow_budget.update(f.end_time,m_quality.at(f.end_time,true),structure,m_slip_limit,center) : s;
        raw_structure.time = f.end_time;
        m_quality.onStructure(raw_structure,structure);
        m_quality.publish(report,s);
        const bool block = m_guard_mode == SlipMode::Apply && s.blocked;
        if (m_slip_block.exchange(block) != block) {
            advanceProbeSegment();
            if (m_maintainer) m_maintainer->noteTrackingInterrupted();
            if (block) {
                std::lock_guard<std::mutex> lk(m_session_map_mu);
                settleSubmap(SettleReason::Untrusted, out_pose);
            }
        }
        if (f.end_time - m_last_status_log >= 1.)
            diag::log('I',"LocPipeline",std::string("motion_quality reason=")+report.reason+
                " uncertainty="+std::to_string(report.uncertainty)+" blocked="+std::to_string(block));
    }
    const bool corridor_weak_hold =
        m_corridor_out.state != CorridorState::Normal ||
        (m_corridor_estimator_mode == CorridorLongitudinalMode::MultiHypothesis &&
         m_corridor_belief.active());
    const bool corridor_write_ok =
        !output_limited && !reanchor_applied_this_frame && !body.block_write && !m_slip_block.load() &&
        !(m_corridor_block_write && corridor_weak_hold);
    m_frame_perf->mark(2);     // post 子阶段: 输出限速 之后
    // ---- 子图窗口锚 (2026-11-25) ----
    // 判据都不看点数(对接工位只有 ~200 点但位姿是对的):
    //   1) 本帧被接受且收敛;
    //   2) 可观测性够 == 不是"沿墙/沿走廊"退化(③-1 给 gicp 补的 eig; 无 Hessian 时跳过);
    //   3) fitness 达到 anchor_min_fitness (默认 0 = 不看 fitness: 本环境正常帧只有 0.6~0.88);
    //   4) 与预测的创新量不超限(不是被硬拉过去的)  <-- 真正起作用的判据.
    // 其余帧保持旧锚点; 滞后超过 anchor_max_lag(默认 1m) 必须跟随, 否则窗口会跑空.
    // **默认关闭**: 同包回归里开它反而更容易丢(窗口滞后会把匹配往后拽), 详见 default.yaml.
    const double innov_t = (res.pose.trans - guess.trans).norm();
    const double anchor_lag = m_have_submap_anchor
        ? (guess.trans - m_submap_anchor.trans).norm() : -1.0;
    if (!reanchor_applied_this_frame && !output_limited)
        updateTargetAnchor(guess, res, accepted, innov_t, anchor_lag);
    // [ObsProbe] 方向可观测性 (2026-11-25): gicp 首次真正算出 λmin/λmax 与退化方向数.
    // 与 anchor_hold 无关, 只要 ROSIWIT_LOC_PROBE=1 就每 20 帧打一条, 用于现场标定
    // degeneracy_ratio_soft / anchor eig 门限 (以前 gicp 不填, 日志里恒为 1.000/0).
    {
        static int obs_probe_n = 0;
        if (kLocProbe && (++obs_probe_n % 20 == 0)) {
            std::cout << "[ObsProbe] t=" << f.end_time
                      << " eig=" << res.smallest_eig_ratio
                   << " sup=" << (res.w_support >= 0.0 ? res.w_support : -1.0)
                      << " dirs=" << res.degenerate_dirs
                      << " hess=" << (res.has_hessian ? 1 : 0)
                      << " fit=" << res.fitness
                      << " innov=" << innov_t
                      << " anchor_lag=" << anchor_lag
                      << " anchor_hold=" << (m_local_map_cfg.anchor_hold ? 1 : 0)
                      << std::endl;
        }
    }
    // [DropProbe] 低 fitness 或被拒绝帧逐帧打印（正常帧仍走 10 帧一条的 LocProbe）。
    //   correction_m = |匹配位姿 - 先验猜测|：持续增大说明预测跟不上；
    //   correspondences 骤降说明动态滤波把真实位置证据删掉；
    //   target_points 变化说明目标子图换源/关键帧覆盖缺口。
    if (res.fitness < 0.90 || !accepted) {
        const double lag = (out_pose.trans - guess.trans).norm();
        std::cout << "[DropProbe] t=" << std::fixed << std::setprecision(3) << f.end_time
                  << " fitness=" << std::setprecision(4) << res.fitness
                  << " correction_m=" << lag
                  << " correction_deg="
                  << std::acos(std::max(-1.0, std::min(1.0,
                         (out_pose.rot.transpose() * guess.rot).trace() * 0.5 - 0.5))) * 57.2957795
                  << " correspondences=" << res.correspondences
                  << " inliers=" << res.inliers
                  << " target_points=" << (m_has_cached_target && m_cached_target ? m_cached_target->size() : 0)
                  << " accepted=" << (accepted ? 1 : 0)
                  << " coast_frames=" << m_coast_count
                  << " rejection=" << reject_reason << std::endl;
    }
    // 飞行记录仪: 每帧一条(与 DropProbe 同字段), LOST 翻转自动落盘
    {
        diag::FrameRecord fr;
        fr.t = f.end_time;
        fr.status = (m_status == LOST) ? 2 : (m_status == LOCALIZED ? 1 : 0);
        fr.fitness = res.fitness;
        fr.lag = (out_pose.trans - guess.trans).norm();
        fr.corr = res.correspondences;
        fr.tgt = static_cast<int>(m_has_cached_target && m_cached_target
                                      ? m_cached_target->size() : 0);
        fr.accepted = accepted ? 1 : 0;
        fr.coast = m_coast_count;
        fr.hyp = m_hyp.size();
        FlightRecorder::instance().record(fr);
    }
    // 单假设模式下同步假设容器
    if (!m_hyp.ambiguous()) { m_hyp.reset(m_pose); m_hyp_ambiguous_prev = false; }

    // 地图维护: 只在"位姿可信 + 本帧被接受 + 两路来源不矛盾"时写入/雕刻叠加层。
    // 插入比定位更严格: 错误位姿写进先验地图后会变成"地图的一部分", 更难恢复。
    // - LOCALIZED 会跨过 lost_patience 保持, 所以再要求本帧 fitness 达到可信阈值
    // - LIO 残差只在新鲜时参与 (LIO 停掉/只重锚时不拿旧值一直拦住插入)
    // 写图一致性观测: 点云按 guess(帧末预测)去畸变后已经落在"帧末 body 系", 写入时用的是
    // out_pose/m_pose. 两者之差 = 本帧的预测误差; 但真正会被烙进图里的是"最终位姿 vs 匹配
    // 位姿(res.pose)"的差: 匹配位姿才是让这片点云对上先验地图的那个位姿.
    const M3D R_corr = out_pose.rot * guess.rot.transpose();
    const double corr_deg =
        std::acos(std::max(-1.0, std::min(1.0, (R_corr.trace() - 1.0) * 0.5))) * 57.2957795;
    const double corr_m = (out_pose.trans - guess.trans).norm();
    const M3D R_mm = out_pose.rot * res.pose.rot.transpose();
    const double match_deg =
        std::acos(std::max(-1.0, std::min(1.0, (R_mm.trace() - 1.0) * 0.5))) * 57.2957795;
    const double match_m = (out_pose.trans - res.pose.trans).norm();
    static int insert_probe_n = 0;
    static PoseStamped prev_insert;
    static bool have_prev_insert = false;
    double yaw_rate = 0.0;
    if (have_prev_insert && out_pose.time > prev_insert.time + 1e-6) {
        const double dy = std::atan2(
            (out_pose.rot * prev_insert.rot.transpose())(1, 0),
            (out_pose.rot * prev_insert.rot.transpose())(0, 0));
        yaw_rate = dy / (out_pose.time - prev_insert.time);
    }
    prev_insert = out_pose;
    have_prev_insert = true;
    // 桥接态单帧修正对子图的处理 (2026-12-24 修复大角度坏子图根因):
    //   旧实现用**原始匹配解** res.pose/guess 做刚性搬移 —— 匹配解里 solver 的
    //   roll/pitch 可能很大 (之后才被平面约束投影掉), 单帧错误大角度就会把整张
    //   子图旋转成飞点 (现场 Z 范围暴涨). 而且未接受/未收敛的帧也会搬移.
    //   现在:
    //     - 只用最终输出位姿 out_pose (已过平面约束) vs guess 的修正;
    //     - 未接受/未收敛不碰子图;
    //     - 正常小修正 + 姿态合理 -> 刚性对齐;
    //     - 大修正/倾斜异常 -> 丢弃子图重建, 不把错图拖偏;
    //     - 本帧刚做过 base probe 重锚/回滚的不再重复搬移.
    // 禁写也包括搬移/丢弃已有几何。走廊状态在本帧匹配后可能已切换。
    if (corridor_write_ok && !m_reanchor_rollback.valid && m_session_map.active() &&
        !reanchor_applied_this_frame && m_cached_target_joint && sessionTargetCurrent()) {
        // 只用最终平面化输出位姿的 yaw+平移修正子图: solver 的 roll/pitch 不进入
        // 子图 (这是大角度坏子图的根因), 所以不需要再按倾斜角卡帧.
        Eigen::Matrix4d Cstep = planarReanchorCorrection(guess, out_pose);
        if (m_elevator_lock.load(std::memory_order_relaxed) ||
            m_elevator_2d_primary.load(std::memory_order_relaxed) || m_fix_planar) {
            Cstep(2, 3) = 0.0;
        }
        const double step_yaw_deg =
            detail::reanchorRotAngleDeg(Cstep.block<3, 3>(0, 0));
        SubmapStepCfg scfg;
        scfg.trigger_m = 0.15;
        scfg.trigger_deg = 1.5;
        scfg.small_m = m_sm_write_corr_m;
        scfg.small_deg = m_sm_write_corr_deg;
        const SubmapStepAction step = classifySubmapStep(
            accepted, res.converged, corr_m, step_yaw_deg, scfg);
        if (step == SubmapStepAction::kRigidSmall) {
            {
                std::lock_guard<std::mutex> lk(m_session_map_mu);
                m_session_map.applyCorrection(Cstep);
            }
            // 子图已被本帧修正, 之前的重锚回滚快照不再对应同一子图状态.
            clearReanchorRollback();
            bumpSubmapEpoch();
            static int reanchor_log = 0;
            if (++reanchor_log % 20 == 1) {
                std::cout << "[session_map] re-anchor by correction corr_m=" << corr_m
                          << " corr_deg=" << corr_deg << " pts=" << m_session_map.size()
                          << std::endl;
            }
        } else if (step == SubmapStepAction::kDropRebuild) {
            // 丢弃子图是破坏性操作: 纯底图必须能撑住跟踪 (至少达到降级线),
            // 否则在弱底图区会把唯一的跟踪源丢掉.
            const auto support = freshBaseSupport();
            if (baseCanCarry(support)) {
                {
                    std::lock_guard<std::mutex> lk(m_session_map_mu);
                    m_session_map.reset(out_pose, f.end_time);
                }
                m_have_submap_anchor = false;
                m_last_joint_target_req = -1.0e9;
                // 子图已被丢弃重建, 旧快照/未确认提案全部作废.
                advanceProbeSegment();
                clearReanchorRollback();
                bumpSubmapEpoch();
                m_has_cached_target = false;
                std::cout << "[submap_state] BRIDGING drop_submap cause=large_correction"
                          << " corr_m=" << corr_m << " corr_deg=" << corr_deg
                          << " accepted=" << (accepted ? 1 : 0)
                          << std::endl;
            } else {
                std::cout << "[submap_state] BRIDGING hold_drop cause=weak_base"
                          << " base=" << support.before
                          << " base_after=" << support.after << std::endl;
            }
        }
    }
    if (kLocProbe && (++insert_probe_n % 10 == 0) && (corr_deg > 1.0 || match_deg > 0.5)) {
        std::cout << "[InsertProbe] corr_deg=" << corr_deg << " corr_m=" << corr_m
                  << " match_deg=" << match_deg << " match_m=" << match_m
                  << " yawrate=" << yaw_rate
                  << " fitness=" << res.fitness << " accepted=" << (accepted ? 1 : 0)
                  << std::endl;
    }

    // ★写图专用点云: 用匹配解 res.pose 重新去畸变。
    // deskew 是按预测位姿 guess 做的, 与匹配解差 corr_deg(常态 0.1~3°) 时, 整片点云
    // 会被转差那几度 —— 匹配用的是"转过的点云 vs 地图", 还能对上; 但写进世界系时
    // 同一面墙就分成了两层(建图模式不会, 因为它用同一套位姿做去畸变和写图)。
    m_frame_perf->mark(3);     // post 子阶段: 子图窗口锚 / 飞行记录 / 状态打印 之后
    CloudType::Ptr scan_write;
    // 这一帧的观测身份 (2026-12-27): 采集时分配 —— 扫描序号、计票单位 (视角号按连续局部运动在这里
    // 生成, 不在地图更新线程上按任务位姿重新生成)。每一帧都分配, 不管过没过写图门。
    obs_ledger::ObservationRef frame_obs = makeFrameObservation(tracking_pose, f.end_time, false);
    std::shared_ptr<const BeamRays> rays_write;     // 写图门放行时才计算
    if (!output_limited && !body.block_write && (m_maintainer || m_session_map_enabled) && res.converged) {
        // ★写图用融合输出位姿 (与发布/闭环一致): res.pose 在弱观测区是谷底自由量,
        //   按它写入会把棘轮/侧偏烙进子图与 w 账本 (2026-11-26 扇形根因)。
        // 写图点云和光束表复用同一预测，防止把地图校正误当成帧内平移。
        scan_write = prepareScan(f, out_pose, nullptr, &deskew_model);
    }
    const CloudType::Ptr& scan_map =
        (scan_write && !scan_write->empty()) ? scan_write : scan;

    // 大变化区 (2026-12-27, P4): 桥接状态机 (开关关着时只旁算)。要在写图门之前: 新写门与判丢都读它的决策。
    m_bridge_last_write = false;
    if (output_limited || m_reanchor_rollback.valid || reanchor_applied_this_frame) {
        m_have_prev_out = false;
        m_bridge_motion_ok = false;
    } else if (m_maintainer) {
        runBridge(res, accepted, scan_map, out_pose, f.end_time, corridor_weak_hold);
    }
    bool write_pending = false;
    // 帧尾的 Store 交接不能把本次匹配使用的旧目标标成最新。
    const uint64_t matched_rev = m_cached_target_rev;

    m_frame_perf->mark(4);     // post 子阶段: 写图点云二次去畸变 之后
    if (m_maintainer) {
        const FusionDiag fd = fusionDiag();
        double divergence = 0.0;
        if (fd.last_rel_time >= 0.0 && f.end_time - fd.last_rel_time <= 0.5) {
            divergence = fd.last_rel_residual;
        }
        // ---- 写图门 (2026-12-02 精简: 7 个布尔 -> 4 组) ----
        // 原来 anchored / tracking / anchor_min_ratio 是同一个"覆盖率"判了三遍
        // (0.85 / 0.85 / 0.5), 现场表现为: 覆盖率 0.42~0.8 的帧明明 accepted、
        // 位姿稳定, 却一帧都写不进去 -> 地图永远补不上 -> 覆盖率更低 (闭环)。
        //
        // 1) mode_ok: 状态与目标合法性 (T4: 不能拿含子图的自证目标判胜)
        const bool mode_ok =
            m_status.load() == LOCALIZED && !m_on_submap && !m_cached_target_joint &&
            matched_rev == m_maintainer->targetRevision() &&
            !bridgeForbidden(corridor_weak_hold).any() && corridor_write_ok;
        // 2) quality_ok: 本帧被接受 (accepted 内含 Mahalanobis 新息检验 + 新息上限),
        //    非 coast (上一帧也有证据), 位姿没被大修正 (corr/rmse: 写入的扫描与地图
        //    几何一致, 否则会岔成两层). LIO/S2M 不矛盾.
        const bool rmse_ok = (res.rmse < 0.0 || m_maintainer_cfg.max_rmse <= 0.0 ||
                              res.rmse <= m_maintainer_cfg.max_rmse);
        const M3D R_om = out_pose.rot * res.pose.rot.transpose();
        const double out_match_deg =
            std::acos(std::max(-1.0, std::min(1.0, (R_om.trace() - 1.0) * 0.5))) * 57.2957795;
        const double out_match_m = (out_pose.trans - res.pose.trans).norm();
        const bool pose_stable = (corr_m <= 0.10 && corr_deg <= 1.0 &&
                                  out_match_m <= 0.10 && out_match_deg <= 1.0 && rmse_ok);
        const bool quality_ok =
            allowMapInsert(mode_ok, accepted, divergence, m_maintainer_cfg) &&
            m_coast_count == 0 && pose_stable;
        // 3) evidence_ok: 绝对证据量 (内点数) + 位姿被已确认结构支撑的比例 (w_support)
        const bool evidence_ok = anchorOk(res, accepted);
        // 4) 覆盖率: 唯一一个下限, 用**诚实覆盖率** (动态滤除前的可见点做分母),
        //    原来 anchor_min_ratio 的防"动态剔除选择偏差"作用由它承担。
        const double cov_honest = (res.fitness_all >= 0.0) ? res.fitness_all : res.fitness;
        // 5) 大变化区的新写门 (2026-12-27, P4; 任务书 5.2): 独立开关、独立分支, 原写门保持原义。
        //    桥接期间的帧只有在原有禁写条件均未触发、独立稳定结构验证通过、误差预算未超限、位姿稳定时才放行;
        //    证据来自冻结的稳定点集, 不用联合目标的分数 (它是自证的)。回滚窗口的约束在下面放行处不变。
        const bridge::Decision& bd = m_bridge_last;
        const bool new_gate_ok = newWriteGateOk(out_pose);
        const bool origin_pass = m_policy.canWriteFrame(mode_ok, quality_ok, evidence_ok, cov_honest);   // 原写门, 保持原义
        bool verified_pass = false;                        // 新写门这一帧有没有真的放行
        if (new_gate_ok && m_bridge_stable.area && !m_bridge_stable.area->empty()) {
            const bool quality_verified =
                allowMapInsert(true, accepted, divergence, m_maintainer_cfg) && m_coast_count == 0 && pose_stable;
            // 第一项 = 原有禁写条件都没触发, 与状态机的事实同一份出处 (corridor_write_ok 也含在其中)。
            const bool forbidden_clear = !bridgeForbidden(corridor_weak_hold).any();
            verified_pass = m_policy.canWriteVerifiedFrame(forbidden_clear, true, !bd.over_budget, quality_verified);
        }
        const bool wg_pass = corridor_write_ok && (origin_pass || verified_pass);
        write_pending = wg_pass;
        if (verified_pass && !origin_pass) frame_obs.area = m_bridge_stable.area;
        // [write_gate] 诊断 (5s 限频): 直接看是哪一组卡住
        static int ins_n = 0;
        if (++ins_n % 100 == 0) {
            std::cout << "[InsProbe] fit=" << res.fitness << " fit_all=" << cov_honest
                      << " mode=" << mode_ok << " quality=" << quality_ok
                      << " evidence=" << evidence_ok
                      << " bar=" << m_policy.c.write_min_fitness
                      << " corr=" << corr_m << "m/" << corr_deg << "deg rmse=" << res.rmse
                      << " acc=" << accepted << " coast=" << m_coast_count
                      << " inl=" << res.inliers << " sup=" << res.w_support
                      << " div=" << divergence << std::endl;
        }
        {
            static auto wg_last = std::chrono::steady_clock::time_point{};
            const auto wg_now = std::chrono::steady_clock::now();
            if (!wg_pass && (wg_last.time_since_epoch().count() == 0 ||
                             std::chrono::duration_cast<std::chrono::seconds>(wg_now - wg_last).count() >= 5)) {
                wg_last = wg_now;
                std::cout << "[write_gate] BLOCKED mode=" << mode_ok
                          << " quality=" << quality_ok
                          << " evidence=" << evidence_ok
                          << " | fit_all=" << cov_honest
                          << " bar=" << m_policy.c.write_min_fitness
                          << " fit=" << res.fitness
                          << " base_fit=" << freshBaseSupport().before
                          << " corr_m=" << corr_m << " corr_deg=" << corr_deg
                          << " rmse=" << res.rmse
                          << " inl=" << res.inliers << " sup=" << res.w_support
                          << " accepted=" << accepted << " on_submap=" << m_on_submap
                          << " shadow=" << m_maintainer_cfg.shadow
                          << " corridor_ok=" << corridor_write_ok
                          << std::endl;
            }
        }
    }
    m_frame_perf->mark(5);     // post 子阶段: 写入门槛判定 + 投递 之后 (之后 = 假设重播 / 状态机 / 下一帧请求)

    // 过桥计数: 连续未采纳帧数
    m_coast_count = accepted ? 0 : (m_coast_count + 1);

    // 跟踪期歧义: 连续未采纳 N 帧后, 用重定位多候选重播假设 (aliasing 纠错)
    m_low_fit_frames = accepted ? 0 : (m_low_fit_frames + 1);
    if (m_hyp_reseed_frames > 0 && !m_hyp.ambiguous() &&
        m_low_fit_frames >= m_hyp_reseed_frames &&
        ensureRelocalizerMap()) {
        std::vector<GlobalCandidate> cands;
        const int nk = m_relocalizer->localizeTopK(scan, std::max(1, m_global_cfg.top_k), cands);
        if (nk > 1) {
            std::vector<PoseStamped> hp;
            std::vector<double> hs;
            for (const auto& c : cands) {
                // 可达性门控: 只有当前位姿附近 reseed_radius 米内的候选才有资格进
                // 假设池。2026-10-17 教训: 无距离约束的全局候选 = 0.3s 内"瞬移"31m。
                if (m_reseed_radius > 0 &&
                    (c.pose.trans - m_pose.trans).norm() > m_reseed_radius)
                    continue;
                hp.push_back(c.pose); hs.push_back(c.score);
            }
            if (hp.size() > 1) {
                m_hyp.seed(hp, hs);
                m_low_fit_frames = 0;
            }
        }
    }

    // lifelong: 周期性用叠加层(环境变化)刷新全局重定位器, 避免重定位失效
    // (要拿账本快照 -> 在地图更新线程上做; 这里只计数和投递)
    if (m_map_update && m_relocalizer && m_relocalizer_name != "none" &&
        m_maintainer_cfg.refresh_frames > 0) {
        if (++m_refresh_counter >= m_maintainer_cfg.refresh_frames) {
            m_refresh_counter = 0;
            submitMapUpdate(MapUpdateWorker::Job{MapUpdateWorker::Kind::Lifelong, {}, {}, {}});
        }
    }
    // 地图更新线程交来的存储底座增量 (见 onMapUpdateJob 的 Lifelong 分支): 地图存储没有内部锁,
    // 只能由本线程 (唯一读它的人) 插入或删除 —— 与旧实现同一个插入点。
    applyStoreBatches();

    MonitorInput mi;
    mi.match = res;
    mi.pose = m_pose;
    mi.time = f.end_time;
    // NEES: 归一化估计误差平方 (一致性检验)
    if (res.converged) {
        Eigen::Matrix<double, 6, 1> e;
        poseInnovation(res.pose, guess, e);
        Eigen::Matrix<double, 6, 6> C = res.cov;
        const double rf = m_accept_cfg.mahalanobis_rot_floor * m_accept_cfg.mahalanobis_rot_floor;
        const double tf = m_accept_cfg.mahalanobis_trans_floor * m_accept_cfg.mahalanobis_trans_floor;
        for (int k = 0; k < 3; ++k) C(k, k) += rf;
        for (int k = 3; k < 6; ++k) C(k, k) += tf;
        Eigen::LDLT<Eigen::Matrix<double, 6, 6>> ldlt(C);
        const double d2 = e.dot(ldlt.solve(e));
        if (std::isfinite(d2)) mi.nees = d2;
    }
    (void)m_monitor->update(mi);   // 更新滑窗，只用于诊断/其它策略
    // 统一状态机：INIT/LOCALIZED 共用同一个连续帧计数器。
    //   INIT  -> LOCALIZED：连续 localized_patience 帧高置信健康
    //   LOCALIZED -> LOST：连续 lost_patience 帧"没有可用证据" (fitness 低 **且** 该帧
    //   未被接收判据认可; 低覆盖率但被认可的帧算弱观测, 见下方 weakButUsable())
    // credible_fitness 是高置信/恢复线；lost_fitness 才是丢失线。
    // 位于 lost_fitness 与 credible_fitness 之间只是 degraded/coast，不能判丢。
    // ---- 种子观察窗: 刚进入 LOCALIZED 后前 N 帧仍按 relocation_fitness 复核 ----
    // 弱种子 (0.80~0.84 的局部自洽) 能过 first-frame 校验, 但撑不过几百帧;
    // 这里在锁定初期就要求同样的高置信, 失败直接退回 INIT 等下一次真种子.
    if (m_status == LOCALIZED && m_scrutiny_frames > 0) {
        const bool scrutiny_ok =
            (res.converged && accepted &&
             res.fitness >= m_global_cfg.relocation_fitness) || m_abs_strong;
        if (!scrutiny_ok) {
            m_status = INIT;
            m_scrutiny_frames = 0;
            m_acq = AcquisitionState();
            std::ostringstream os;
            os << "seed scrutiny failed: fitness=" << res.fitness
               << " < " << m_global_cfg.relocation_fitness
               << " (converged=" << (res.converged ? 1 : 0)
               << " accepted=" << (accepted ? 1 : 0) << ") -> INIT";
            diag::log('W', "LocPipeline", os.str());
            FlightRecorder::instance().event("SEED_SCRUTINY_FAIL", os.str());
        } else {
            --m_scrutiny_frames;
        }
    }

    // ---- 匹配↔融合长期分歧: 定位错了但界面仍显示成功的兜底 ----
    // 现场典型: 位姿被拉到错误位置 (甚至 z 掉到地下几米), GICP 每帧都给出 ~10m 外
    // 的匹配, 但 ESKF 卡方门控一直拒收, 发布位姿靠 IMU 推算不动; 上层只看到
    // fitness 0.8+, 于是永远 LOCALIZED. 用"匹配位姿 vs 融合输出"的持续分歧判丢.
    double innov_trans = 0.0;
    double innov_yaw_deg = 0.0;
    if (res.converged) {
        V3D dt;
        double da = 0.0;
        poseDelta(res.pose, m_pose, dt, da);
        // 走廊退化且融合按方向更新时, 沿弱轴的新息本来就是不可观测的 (融合故意不修它);
        // consensus 分歧判丢只看可观测的垂直分量, 否则走廊转弯处 3D 匹配沿廊滑 1.5m 会必丢.
        bool ignore_weak_axis = false;
        if (m_fusion_name == "eskf" && m_fusion_cfg.trans_update_mode == 1) {
            ignore_weak_axis =
                (m_corridor_out.state != CorridorState::Normal ||
                 (m_accept_cfg.degenerate_trans_ratio > 0.0 &&
                  res.trans_ratio >= 0.0 &&
                  res.trans_ratio < m_accept_cfg.degenerate_trans_ratio));
        }
        innov_trans = consensusTranslationInnovation(dt.x(), dt.y(),
                                                     res.trans_weak_dir.x(),
                                                     res.trans_weak_dir.y(),
                                                     ignore_weak_axis);
        innov_yaw_deg = std::fabs(da) * 57.2957795;
    }
    const bool inconsistent =
        res.converged &&
        (innov_trans > m_consensus_trans_m ||
         innov_yaw_deg > m_consensus_yaw_deg);
    m_inconsistent_streak = inconsistent ? (m_inconsistent_streak + 1) : 0;
    const bool consensus_unhealthy =
        m_inconsistent_streak >= std::max(1, m_monitor_cfg.lost_patience);

    // ★弱观测 ≠ 丢定位 (2026-12-02 15:45 实机; 2026-12-04 去掉点数条件): 覆盖率是**地图属性**
    //   (这片底图点稀), 内点数同样是地图/场景属性, 都不是位姿可信度. 低覆盖率帧只要被接收
    //   判据认可就是"弱但可用"的观测, 不计入丢失计数 (判据与单测见 localization_health.h).
    //   接收判据回答的正是可信与否: ICP 明显更优, 或预测位姿本身已被地图解释并通过新息检验
    //   (localization_accept.h). 实测 (remap_20261203 轿厢): 内点 83~147, 位姿稳在 6cm,
    //   旧规则 (内点 >= 150 才算可用) 一次都不会触发, 中性窗口过后判丢.
    //   2026-12-02 实机: fitness_base=0.42 inl=812/1923 innov=0.15m/0.64deg 的帧 accepted=1,
    //   却被 fitness<lost_fitness 连续计 30 帧.
    FrameHealthInput fh;
    fh.seed_failed = seed_failed;
    fh.converged = res.converged;
    fh.fitness = res.fitness;
    fh.accepted = accepted;
    fh.inliers = res.inliers;
    const bool hard_unhealthy = frameHardUnhealthy(fh, m_monitor_cfg.lost_fitness);
    // ★桥接态位姿可信度由工作图裁决 (2026-11-26): 子图只补目标, 不参与判据。
    //   桥接中对工作图本体的覆盖率低于 lost_fitness 同样算不健康 ->
    //   lost_patience 帧后 LOST -> 退出桥接 -> 网格恢复 (只对工作图)。
    const auto health_probe = freshBaseSupport();
    const double fitness_base_now = health_probe.before;
    const double fitness_base_after = health_probe.after;
    // 当前位姿支撑低, 但纯底图优化后能恢复 (base_after >= lost) 时不算不健康:
    // 多帧确认/修正需要时间, 不能在修正落地前就按 LOST 处理.
    // 大变化区 (2026-12-27, P4): 桥接开关打开、状态机处在准备或局部桥接且本帧不隔离时, 底图低分累计的是全局不确定度
    // (状态机自己的计数器, 超限才隔离), 不再在这里计判丢; 真实匹配失败与持续分歧的保护照旧。
    const bool bridge_keep = m_bridge_enabled &&
                             (m_bridge_last.stage == bridge::Stage::LocalBridging ||
                              m_bridge_last.stage == bridge::Stage::Prepare) &&
                             !m_bridge_last.isolate;
    const bool base_probe_fresh = fitness_base_now >= 0.0;
    // 底图支撑不足不能只在桥接态(m_on_submap)才生效: 子图/会话地图一旦
    // 以错误位姿开图并持续写入, 会抬高 joint fitness 自我确认，掩盖底图
    // 已经锚不住的事实，导致永远不进入 LOST / 全局重定位。这里对
    // “底图低于丢失线”以及“已有会话子图但底图低于降级线”都计入不健康。
    const bool session_map_built = m_session_map_enabled && m_session_map.sizeCached() > 0;
    const bool base_unhealthy =
        !bridge_keep && base_probe_fresh &&
        ((fitness_base_now < m_monitor_cfg.lost_fitness &&
          (fitness_base_after < 0.0 || fitness_base_after < m_monitor_cfg.lost_fitness)) ||
         (session_map_built && fitness_base_now < m_monitor_cfg.degraded_fitness));
    // 状态机判定隔离 (预算耗尽 / 计数超限): 走既有的判丢路径 (清子图、INIT、重定位)。
    const bool bridge_isolate = correction_failed || (m_bridge_enabled && m_bridge_last.isolate);
    // 桥接期间 (准备或局部桥接、本帧不隔离) “底图证据不足”这一项不计硬不健康：帧收敛、运动一致、分数过桥接写入下限时，
    // 局部健康由状态机自己的计数器判 (准备最长 3 s, 局部桥接 3 s)；真实匹配失败 (不收敛)、持续分歧、种子失败照旧计。
    // 注意这里压掉的门槛是 write_bar_bridging, 不是状态机的 local_min_fitness。
    const bool bridge_local_ok = bridge_keep && res.converged && m_bridge_motion_ok && !seed_failed &&
                                res.fitness >= m_policy.c.write_bar_bridging;
    const bool hard_unhealthy_eff = hard_unhealthy && !bridge_local_ok;

    if (m_status == LOCALIZED) {
        // 跟踪阶段：覆盖率低但被接收判据认可 (weakButUsable) 也继续运行, 不要求
        // 达到 credible_fitness。只有"没有可用证据"或"匹配↔融合输出持续分歧"才累计丢失帧。
        // (2026-12-04) 不再按可见点数设"中性帧"窗口: 点少不等于证据不足 —— 靠站/贴墙时
        // 扫描在预测位姿上与墙吻合, 会被接收判据按 "预测位姿本身就是证据" 接收; 真正对不上
        // 的帧计入丢失计数, lost_patience 帧后照常判丢 (不会无限 coast)。
        // (2026-12-05) 绝对强锚帧 (位姿由各方向可信的绝对观测支撑) 不计丢失: 轿厢里 3D 匹配
        // fitness ~0.13, 但 2D 激光 AMCL 的绝对位姿是准的, 这类帧不能被 3D 匹配判丢。
        // 长走廊退化段: 匹配仍收敛且没有持续分歧时, 底图低覆盖率不应在 3s 内直接判丢;
        // 放慢 LOST 耐心 (默认 3x), 让短时稀疏段靠 odom/预测 coast 通过, 避免误触发
        // 有界恢复在自相似走廊里跳到错误别名.
        const bool corridor_coasting_now =
            (m_corridor_out.state != CorridorState::Normal || m_corridor_out.exited) &&
            res.converged && !inconsistent;
        if (!m_abs_strong && !m_abs_tracking && (hard_unhealthy_eff || base_unhealthy || consensus_unhealthy)) {
            ++m_unhealthy_streak;
            if (corridor_coasting_now) m_unhealthy_corridor_coast = true;
        } else {
            m_unhealthy_streak = 0;
            m_unhealthy_corridor_coast = false;
        }
        const bool corridor_coasting = m_unhealthy_corridor_coast &&
                                       res.converged && !inconsistent;
        const int lost_patience = effectiveLostPatience(
            m_monitor_cfg.lost_patience, corridor_coasting, m_corridor_lost_patience_scale);
        if (m_corridor_out.exit_failed)
            diag::log('W', "LocPipeline", "corridor exit: repeated longitudinal conflict, requesting recovery");
        if (bridge_isolate || m_corridor_out.exit_failed)
            m_unhealthy_streak = std::max(m_unhealthy_streak, lost_patience);
        if (m_unhealthy_streak >= lost_patience) {
            const bool was_lost = (m_status == LOST);
            m_status = LOST;
            m_scrutiny_frames = 0;
            {
                std::lock_guard<std::mutex> lk(m_global_mu);
                m_global_request = true;
                m_global_cooldown = 0;
            }
            // 只在真正进入 LOST 的那一帧记录/落盘; 之前这里每帧调用，
            // 一次丢定位会在 /tmp/slam_flight 生成上千个 100KB+ 文件并拖慢系统.
            if (!was_lost) {
                if (bridge_isolate) {
                    std::cout << "[bridge] isolate reason=" << (correction_failed ? "correction_unconfirmed" : m_bridge_last.reason)
                              << " err=" << m_bridge_last.err_est_m << " unv=" << m_bridge_last.unverified_m << "m/"
                              << m_bridge_last.unverified_s << "s -> LOST" << std::endl;
                    clearReanchorRollback();
                    advanceProbeSegment();
                    m_on_submap = false;
                    dropCachedTarget();   // 作废旧联合目标: 恢复只能对可信地图重新捕获, 不能对着自证的子图原地重锁
                } else if (m_bridge_enabled && m_bridge.stage() != bridge::Stage::Trusted) {
                    // 原判丢路径先一步置 LOST、状态机还在准备 / 局部桥接: 同样作废旧联合目标、退出子图 (隔离的保证不留缝)。
                    m_on_submap = false;
                    dropCachedTarget();
                }
                resetSessionMap();   // 判丢后清掉临时子图, 避免下次桥接直接锁死
                resetIntensityLandmarks();   // 判丢后旧位姿学的 landmark 不可信
                std::ostringstream os;
                os << "unhealthy frames=" << m_unhealthy_streak
                   << " >= " << lost_patience
                   << " (consensus=" << (consensus_unhealthy ? 1 : 0)
                   << " innov_t=" << innov_trans << "m innov_yaw="
                   << innov_yaw_deg << "deg fitness=" << res.fitness << ") -> LOST";
                diag::log('W', "LocPipeline", os.str());
                FlightRecorder::instance().event("LOST", os.str());
                FlightRecorder::instance().onStatusChange(true);
            }
        }
    } else {
        // INIT / 重定位后：假设位姿 (种子 + 跟踪) 要被持续验证才恢复 LOCALIZED
        // (判据与单测见 localization_health.h).
        //   强证据: 得分达到恢复线, 连续 localized_patience 帧 (原有行为).
        //   弱证据: 得分被点数打折, 但被接收且地图解释了扫描的 >= 恢复线;
        //          验证收支 (验证帧 +1, 无证据帧 -1) 累计到 weak_lock_frames.
        // 舱内切图 (2026-12-04 实测): 扫描被地图解释 98% 以上, 位姿跟住了, 但点数少, 得分
        // 0.11~0.17 到不了恢复线 —— 原来整个乘梯过程 (40 s) 锁不上, 直到出舱才恢复.
        // 恢复/重定位接受线保持独立参数 global.relocation_fitness，不要用 credible_fitness 下盖。
        const double cov_honest_acq = (res.fitness_all >= 0.0) ? res.fitness_all : res.fitness;
        const AcqEvidence acq = classifyAcquisitionFrame(
            seed_failed, res.converged, accepted, res.fitness, cov_honest_acq,
            m_global_cfg.relocation_fitness, m_abs_strong);
        bool locked_weak = false;
        const bool init_healthy = updateAcquisition(
            m_acq, acq, m_monitor_cfg.localized_patience, m_monitor_cfg.weak_lock_frames, locked_weak);
        if (init_healthy) {
            m_unhealthy_streak = 0;
            if (m_status != LOCALIZED) {
                m_status = LOCALIZED;
                if (m_maintainer) m_maintainer->noteTrackingInterrupted();   // 进入定位态 (启动 / 重定位 / 失锁恢复): 变化学习的访问按重启处理
                m_bridge.onReanchored();   // 大变化区: 重新独立定位 = 可信跟踪
                advanceProbeSegment();
                { std::lock_guard<std::mutex> lock(m_bridge_diag_mu); m_bridge_last = m_bridge.last(); }
                m_have_prev_out = false;   // 位姿参考换了: 下一帧的运动对照重新起算
                m_ever_localized = true;   // 只有真正定位成功过, 才允许开会话地图
                // 观察期要求每帧 fitness >= relocation_fitness, 弱证据锁定进不去; 弱证据的
                // 持续性 (验证收支攒满 weak_lock_frames) 已经起了同样的复核作用.
                m_scrutiny_frames = locked_weak ? 0 : std::max(0, m_monitor_cfg.scrutiny_frames);
                {
                    std::lock_guard<std::mutex> lk(m_global_mu);
                    if (!m_pending_reloc) {
                        ++m_reloc_epoch;
                        m_global_request = false;
                        m_global_scan_valid = false;
                        if (!m_pending_init_manual) m_pending_init_valid = false;
                    }
                }
                std::ostringstream os;
                os << "localized after " << (locked_weak ? m_acq.weak_streak : m_acq.strong_streak)
                   << (locked_weak ? " weak-evidence balance (scan explained by map)" : " healthy frames");
                diag::log('I', "LocPipeline", os.str());
                FlightRecorder::instance().event("LOCALIZED", os.str());
            }
        } else {
            // 关键: 本帧不硬坏 (fitness >= lost_fitness) 时必须归零, 否则在 INIT 里
            // 间歇性坏帧会一直累计, 几十秒后"凭空"判 LOST (实机 13:48 就是这样丢的).
            // 底图支撑不足同样算不健康, 否则 INIT 里弱匹配会被永远接受、不触发全局重定位。
            if ((hard_unhealthy || base_unhealthy) && !m_abs_strong) {
                ++m_unhealthy_streak;
            } else {
                m_unhealthy_streak = 0;
                m_unhealthy_corridor_coast = false;
            }
            if (m_unhealthy_streak >= std::max(1, m_monitor_cfg.lost_patience)) {
                const bool was_lost = (m_status == LOST);
                m_status = LOST;
                m_scrutiny_frames = 0;
                {
                    std::lock_guard<std::mutex> lk(m_global_mu);
                    m_global_request = true;
                    m_global_cooldown = 0;
                }
                if (!was_lost) {
                    resetSessionMap();   // INIT 判丢也要清掉可能被弱位姿污染的会话子图
                    std::ostringstream os;
                    os << "unhealthy frames=" << m_unhealthy_streak
                       << " >= " << m_monitor_cfg.lost_patience << " -> LOST";
                    diag::log('W', "LocPipeline", os.str());
                    FlightRecorder::instance().event("LOST", os.str());
                    FlightRecorder::instance().onStatusChange(true);
                }
            }
        }
    }
    // Only the final health decision may authorize this capture. A failed seed,
    // lost frame or uncertain correction must not be replayed by settlement.
    if (write_pending && m_status.load() == LOCALIZED && !reanchor_applied_this_frame &&
        (frame_obs.area || (m_maintainer && matched_rev == m_maintainer->targetRevision())) &&
        !inconsistent && !seed_failed && !bridgeForbidden(corridor_weak_hold).any()) {
        frame_obs.trusted = true;
        m_bridge_last_write = static_cast<bool>(frame_obs.area);
        rays_write = beams_for_frame();
        MapUpdateWorker::Job job{MapUpdateWorker::Kind::Localized, out_pose, scan_map, m_last_match};
        job.obs = frame_obs;
        job.rays = rays_write;
        submitObservationJob(std::move(job));
    }


    // 状态机诊断 (1Hz): 定位状态卡在 INIT 时, 看这几个量就能定位是 seed 被拒、
    // 匹配未接受、还是 fitness 不够.
    {
        if (f.end_time - m_last_status_log >= 1.0) {
            m_last_status_log = f.end_time;
            std::cout << "[StatusProbe] st=" << static_cast<int>(m_status.load())
                      << " seed_failed=" << (seed_failed ? 1 : 0)
                      << " accepted=" << (accepted ? 1 : 0)
                      << " converged=" << (res.converged ? 1 : 0)
                      << " fitness=" << res.fitness
                      << " innov_t=" << innov_trans
                      << " innov_yaw=" << innov_yaw_deg
                      << " inconsistent=" << m_inconsistent_streak
                      << " scrutiny=" << m_scrutiny_frames
                      << " healthy=" << m_acq.strong_streak << " weak=" << m_acq.weak_streak
                      << " unhealthy=" << m_unhealthy_streak
                      << " abs_strong=" << (m_abs_strong ? 1 : 0)
                   << " elev_phase=" << m_elevator_phase.load()
                   << " handover=" << m_handover_good.load() << "/" << m_handover_result.load()
                   << " abs(r/g/a/s)=" << m_abs_recv_n.load() << "/" << m_abs_gate_n.load()
                   << "/" << m_abs_apply_n.load() << "/" << m_abs_stale_n.load()
                      << " coast=" << m_coast_count
                      << " have_last=" << (m_have_last_accepted ? 1 : 0)
                      << " rejection=" << reject_reason << std::endl;
            // A 阶段(影子): 体素可信度统计, 只观测不决策. 每天按 w>=persistency_anchor 导出点云,
            // 看是否只剩立柱/墙体, 并对比正常段 / 假锁段 / 堆货区 的 persistency_cov 分布.
            // ---- fitness_base: 对底图(工作图)的支撑 (2026-11-29 统一) ----
            // 会话子图参与匹配后, 总 fitness 会自我确认(本会话自己写的点配自己);
            // 判"底图锚不锚得住"必须看只对底图的评分 (不含子图 / 不自证)。
            //   每 1s 投递一次后台探测 (crop + KD + GICP, 跟踪线程零开销);
            //   OPEN 态它就是"当前扫描对底图的覆盖率", BRIDGING 态是"优化后位姿对底图"
            //   (位姿漂了也能被拉回来再评分 -> 能退出桥接, 这是旧被动 cov_base 做不到的)。
            //   桥接健康检查 (低于 lost_fitness 判 LOST) 和 UI 诚实置信度依赖它。
            m_frame_perf->mark(6);     // post 子阶段: 状态机 / 重播种 / lifelong 刷新 之后
            if (m_ever_localized && scan && !scan->empty() && m_local_map) {
                // 只在 LOCALIZED 时探测: 桥接必须 LOCALIZED; LOST 时 CPU 要留给全局重定位,
                // 且目标此时只剩工作图, 本帧 fitness 本身就能说明问题。
                if (m_status.load() == LOCALIZED && !output_limited && !body.block_write && !m_slip_block.load()) {
                    submitBaseProbe(scan, out_pose);   // 1Hz; 上一份还在算时自动跳过
                }

                // ★LOST 退出桥接: 桥接的目标含本会话子图, 而全局重定位只能靠
                //   工作图。丢定位后必须回到"只锚工作图", 否则自我证实永远回不来。
                if (m_status.load() == LOST && m_on_submap) {
                    m_on_submap = false;
                    m_have_submap_anchor = false;
                    m_reanchor_arbiter.reset();
                    m_base_credible_streak = 0;
                    clearReanchorRollback();
                    // 后台切回纯底图目标 (LOST 时 buildTarget 本来就只给底图)。
                    requestTargetBuild(out_pose, false);
                    {
                        std::lock_guard<std::mutex> lk(m_reanchor_mu);
                        m_reanchor_valid = false;
                    }
                    std::cout << "[submap_state] BRIDGING->OPEN cause=lost" << std::endl;
                    std::cout << "[anchor] LOST -> leave bridging (target = working map only)"
                              << std::endl;
                }
            }
            // ★机器人侧新增: 子图↔先验一致性观测 (只测不改)。必须在 m_session_map_mu
            // 作用域之外调用(函数内部自己加锁, 非递归 mutex 二次加锁 = 死锁; 实机踩过)。
            // 注意: 本块是 1Hz (按帧时间每秒进一次), 所以 m_consistency_tick 数的是秒。
            if (m_session_map_enabled && (++m_consistency_tick % m_consistency_period == 0)) {
                kickConsistencyCheck(m_pose);     // 后台跑, 不占跟踪线程 (见头文件说明)
            }
            }

            // ---- 锚质量 / 会话子图 / 诊断输出 ----
            // ★与 overlay maintainer 解耦 (2026-11-25): 会话子图是独立机制, 由
            // session_map.enabled 单独控制, 不依赖是否配置了 map_maintainer ——
            // 现场曾因 map_maintainer:none 时 maintainer 为空, 整段子图逻辑不执行,
            // 表现为"开了子图却没有 [session_map] open / 话题无数据"。
            m_frame_perf->mark(7);     // post 子阶段: 先验图(底图+overlay)覆盖率 之后
            int anchor_age = 0;
            size_t persistency_pts = 0;
            // persistency_cov 是 overlay 的诊断量: 没开 overlay 时输出 n/a。
            // 读缓存 (账本在最近一次写入后算好的): 不拿账本的锁 —— 账本写在地图更新线程上, 持锁可达几百 ms。
            const double ss = m_maintainer
                ? m_maintainer->cachedPersistencyCoverage(&anchor_age, &persistency_pts)
                : -1.0;

                // ---- B 阶段: 突变场景"会话地图"(session map) ----
                // 进入/退出桥接统一成"对底图的支撑" (2026-11-29):
                //   进入: OPEN 态目标就是底图 crop, res.fitness 就是底图支撑,
                //         < monitor.degraded_fitness(0.70) 连续 anchor_patience 个 1Hz tick;
                //   退出: 后台探测重锚 fitness_base >= monitor.credible_fitness(0.85)
                //         (见上面"采纳后台探测重锚提案"块)。
                //   anchorOk(accepted/inliers/eig/w_support) 只留给写图门槛, 不再参与
                //   桥接决策 —— 那套混合了接受门/EKF 内部判定, 是之前逻辑不清的原因。
                const bool can_assess_base = m_status.load() == LOCALIZED && !m_cached_target_joint &&
                    corridor_write_ok && !corridorBaseOnlyActive();
                if (!can_assess_base) {
                    m_anchor_ok_streak = m_anchor_weak_streak = 0;
                } else if (res.fitness >= m_monitor_cfg.degraded_fitness) {
                    ++m_anchor_ok_streak;
                    m_anchor_weak_streak = 0;
                } else {
                    ++m_anchor_weak_streak;
                    m_anchor_ok_streak = 0;
                    // 底图支撑不足 -> 切换目标到底图+子图联合。
                    // **只切换, 不重建**: 子图从定位成功起就一直在建, 内容可信;
                    // 此刻 reset 会让子图变薄, 临时建图必然出错。
                    // ★必须确认子图机制已启用: session_map.enabled=false 时没有子图,
                    //   切桥接 = 目标变成空云, 匹配直接失效 (overlay-only 模式的灾难)。
                    // 大变化区 (2026-12-27, P4): 桥接开关打开时由状态机逐帧决定进入与退出, 这里的 1 Hz 判定不再用。
                    if (m_session_map_enabled && !m_reanchor_rollback.valid && !m_bridge_enabled && !m_on_submap &&
                        m_ever_localized &&
                        m_anchor_weak_streak >= m_anchor_patience &&
                        m_session_map.sizeCached() > 3000) {   // 空子图不接管
                        m_on_submap = true;
                        advanceProbeSegment();
                        clearReanchorRollback();
                        m_last_joint_target_req = -1.0e9;
                        // 不丢旧目标: 继续用底图目标, 后台建好联合目标后帧边界切换
                        // (同步重建一次 400~800ms, 正是 2026-11-29 丢帧的根因)。
                        m_have_submap_anchor = false;  // 子图窗口锚按联合目标重来
                        std::cout << "[submap_state] OPEN->BRIDGING cause=low_base_support fit="
                                  << res.fitness << " streak=" << m_anchor_weak_streak
                                  << " pts=" << m_session_map.sizeCached() << std::endl;
                        std::cout << "[anchor] switch to submap (bridging, pts="
                                  << m_session_map.sizeCached() << ")" << std::endl;
                    }
                }

                const double sm_fb = freshBaseSupport().before;   // 在子图锁外取同一次探测
                int  session_map_active = 0;
                size_t session_map_size = 0;
                int  session_map_age = 0;
                if (m_session_map_enabled) {
                    std::lock_guard<std::mutex> lk(m_session_map_mu);
                    const double now_s = (res.pose.time > 0.0) ? res.pose.time : f.end_time;
                    // 会话地图: 真正定位过才开; 开了之后**常驻自更新**, 不关闭。
                    // "锚定在哪"由 fitness_base 决定(见上), 只影响 buildTarget 的目标组成:
                    //   底图匹配度高 -> 位姿锚在底图上;  底图匹配度低 -> 子图桥接并自更新。
                    if (!m_ever_localized) {
                        if (m_session_map.active()) {
                            m_session_map.deactivate();
                            m_reanchor_arbiter.reset();
                            m_base_credible_streak = 0;
                            clearReanchorRollback();
                            std::cout << "[submap_state] ->CLOSED cause=never_localized"
                                      << std::endl;
                        }
                    } else {
                        // 只要定位成功且覆盖率高, 就立刻开子图并**一直在建**:
                        // 底图某天完全变化锚不住时, 已建好的子图立即顶上 (边建图边定位),
                        // 而不是临时去建 (临时建的子图自身就是错的, 顶不住)。
                        // ★开图 (2026-11-29 统一): 只在"可信定位"时开 ——
                        //   status==LOCALIZED && fitness >= credible_fitness(0.85)。
                        //   不再要求本帧 accepted (那是接受/EKF 内部判定, 与"能不能开始
                        //   累积子图"无关); 开图后常驻自更新。第一帧关键帧由下面的写入门槛
                        //   (accepted+位姿稳+fitness>=write_bar) 决定, 不会写入脏帧。
                        //   牺牲的场景: 开机就在剧变区 (fitness<0.85) 时不开图 -> 没有子图可
                        //   桥接, 只能靠底图/重定位。这是 2026-11-29 讨论后的取舍。
                        // 门槛唯一出处: 开图态用 lost_fitness, 桥接态用 write_fitness_bridging
                         // 大变化区 (2026-12-27, P4): 桥接开关打开、状态机在准备或局部桥接时, 同样用桥接态的门槛 ——
                         // 新货物只有按这个门槛进了子图的临时层, 联合目标才解释得了扫描。
                         const bool bridge_active = m_bridge_enabled &&
                                                    (m_bridge.stage() == bridge::Stage::Prepare ||
                                                     m_bridge.stage() == bridge::Stage::LocalBridging);
                         const double write_bar = m_policy.writeBar(m_on_submap || bridge_active);
                        // 诚实覆盖率（动态滤除前全帧）与新鲜底图探测值：
                        // 开子图和开图态写子图不能只看 joint fitness，否则弱位姿一旦
                        // 跨过 0.85 单帧就会持续写入错误子图并自我确认。
                        const double sm_cov_honest =
                            (res.fitness_all >= 0.0) ? res.fitness_all : res.fitness;
                        const bool sm_base_credible =
                            sm_fb >= m_monitor_cfg.credible_fitness;
                        if (!m_session_map.active() && !m_on_submap && !m_cached_target_joint &&
                            m_status.load() == LOCALIZED &&
                            res.fitness >= m_monitor_cfg.credible_fitness &&
                            sm_cov_honest >= m_monitor_cfg.credible_fitness &&
                            sm_base_credible && corridor_write_ok) {
                            m_session_map.reset(m_pose, now_s);
                            std::cout << "[submap_state] CLOSED->OPEN fitness=" << res.fitness
                                      << " cov=" << sm_cov_honest
                                      << " base=" << sm_fb
                                      << " (credible, building ahead)" << std::endl;
                            std::cout << "[session_map] open (base anchored, building ahead) fitness="
                                      << res.fitness << " cov=" << sm_cov_honest
                                      << " base=" << sm_fb << std::endl;
                        }
                        // 自更新: 匹配被接受且置信度达标就写 (锚定态也写, 供"底图低"时桥接)
                        // 与 overlay 同理: 用匹配位姿 res.pose 落点, 保证会话地图与先验
                        // 地图几何一致 (融合位姿在转弯时有滤波滞后, 会把整片点云转一个角).
                        // 子图只要求"位姿没跳"即可, 不套 overlay 的 rmse 门控:
                        // 变化区里残差本来就大, 套上就永远写不进去。
                        const bool pose_stable_sm =
                            (corr_m <= m_sm_write_corr_m && corr_deg <= m_sm_write_corr_deg);
                        // 旧联合目标还含修正前子图时, 位姿可能被它拉回; 这段时间
                        // 不能把扫描写进刚对齐/重建的子图, 否则会重新锚回旧坐标.
                        const bool submap_write_fresh = sessionTargetCurrent();
                        // 2026-11-26: 回退异常学习模式 —— 桥接时无条件注册会让
                        // 错位姿的扫描污染子图, 联合目标随即自证错位姿 (高 fitness
                        // 锁死在错误位置)。恢复 accepted+fitness 门; 重新引入需
                        // 改用 LIO 位姿注册 + 可靠性判据 (ROLL 原设计)。
                        if (!output_limited && !reanchor_applied_this_frame)
                            settleSubmap(SettleReason::LeavingCoverage, out_pose);
                         // 大变化区 (2026-12-27, P4): 桥接开关打开、状态机在准备或局部桥接时, 全局没被接受但运动一致、
                         // 位姿稳、分数过桥接门槛的帧也进子图的临时层 (桥接设计 6.1: 允许新点进入受限的临时层)。
                         // 这些关键帧采集时没过写图门 (trusted = false), 日后结算也不入长期工作图。
                         const bool accepted_local = bridge_active && m_bridge_motion_ok && res.converged &&
                                                     res.fitness >= m_policy.c.write_bar_bridging;
                         // 机器人静止时子图不建新关键帧 (2026-12-02 防膨胀): 进入准备后第一个“分数不够但过桥接下限”的
                         // 局部有效帧强制存一帧 (临时层的进入帧, 最新关键帧免过滤), 否则联合目标解释不了新结构, 准备阶段
                         // 永远凑不出有效帧。每次进入准备最多一帧。
                         const bool force_kf = accepted_local && !m_bridge_forced_kf &&
                                               res.fitness < m_bridge.params().local_min_fitness;
                         const bool sm_base_write_ok =
                             m_on_submap || bridge_active || sm_base_credible;
                         const bool sm_honest_write_ok =
                             m_on_submap || bridge_active ||
                             sm_cov_honest >= m_policy.c.write_min_fitness;
                         if ((bridge_active ? accepted_local : accepted) && res.converged && pose_stable_sm && corridor_write_ok &&
                             submap_write_fresh && sm_base_write_ok && sm_honest_write_ok &&
                             res.fitness >= write_bar && scan_map && !scan_map->empty()) {
                            // 关键帧记下这一帧的观测身份 (2026-12-27): 结算时原样带回, 同一扫描只记一次。
                            // 重锚观察窗内登记的关键帧不可信: 修正后的位姿还没被确认。
                            m_session_map.update(*scan_map, out_pose, frame_obs, rays_write, force_kf);
                            if (force_kf) {
                                m_bridge_forced_kf = true;
                                std::cout << "[bridge] submap temp-layer keyframe forced fit=" << res.fitness
                                          << " pts=" << scan_map->size() << std::endl;
                            }
                        }
                        // ★走出子图覆盖的旧关键帧: 段级一次性「融合+雕刻」进 w 账本。
                        // 子图覆盖内纯几何跟踪 (零账本交互); 只有整段退出时才与
                        // w 账本结算一次 —— 用户口径: 走出子图 = 融合 + 雕刻一次。
                        // 结算是整段证据的一次性记账, 不能丢: 地图更新线程对这类任务不设丢弃
                        // (MapUpdateWorker, 2026-11-27); 这里只投递。
                        m_frame_perf->mark(8);     // post 子阶段: 会话地图写入 之后
                        // ★2026-12-01: 锚回底图后**周期性**把子图证据并进账本。
                        //   原逻辑只有"关键帧走出覆盖区"才 mergeChunk —— 桩上/小范围活动
                        //   永远不触发: AO7 实测跑 21h、session_map 攒了 3.6 万点、
                        //   cells/dead_base/model.pts 全没变, 失电即丢。
                        //   判据复用"开图"那条 (LOCALIZED + fitness>=credible + 走廊可写),
                        //   持续 session_flush_anchor_s 秒结算一次; 0 = 关闭 (旧行为)。
                        // ★"锚回底图"的准确判据: 桥接态 (m_on_submap) 下 res.fitness 是
                        //   **联合目标**的支撑度, 不代表底图锚定, 不能拿它结算。优先用
                        //   后台底图探测 fitness_base; 没有探测值时退回"非桥接 + 联合即底图"。
                        // 退出桥接时可能还在等纯底图目标，旧联合分数不可作为结算兜底。
                        const double fb = sm_fb;
                        // 结算用判据: 优先后台底图探测 (桥接态下联合 fitness 是自证)
                        const bool anchor_settle = m_policy.baseAnchored(
                            m_status.load() == LOCALIZED, corridor_write_ok, m_on_submap || m_cached_target_joint,
                            fb, res.fitness);
                        const size_t n_kf = m_session_map.keyframes();
                        if (m_session_flush_anchor_s > 0.0 && anchor_settle && n_kf > 1) {
                            if (m_anchor_since_s < 0.0) m_anchor_since_s = now_s;
                            if (m_policy.shouldSettleAnchored(anchor_settle,
                                                              now_s - m_anchor_since_s, n_kf)) {
                                settleSubmap(SettleReason::AnchoredIdle, out_pose);
                                m_anchor_since_s = now_s;   // 防抖: 下个周期再结算
                            }
                        } else if (!anchor_settle) {
                            m_anchor_since_s = -1.0;
                        }
                                m_frame_perf->mark(9);     // post 子阶段: 走出子图的关键帧段级结算 (popLeavingKfs + 投递 mergeChunk) 之后
                    }
                    session_map_active = m_session_map.active() ? 1 : 0;
                    session_map_size = m_session_map.sizeCached();
                    session_map_age = static_cast<int>(m_session_map.ageS(now_s));
                }

                // ---- 工作图定期落盘 (后台线程): working_map_save_min 周期, 没变化不写盘 ----
                // 只有一张全量工作图: 底图(0.3) + overlay → map.overlay.pcd,
                // 每点带 meta[w] (w==0 的点不写), intensity 只存反射率。没有增量日志。
                // map.pcd 只做原图备份, 永不修改。
                // 变化判据 = maintainer version() (geo: 点增删 / weight: w 变化, 见 map_version.h)。
                    m_frame_perf->mark(10);     // post 子阶段: 段级结算 之后 (之后 = 落盘请求 / 状态日志)
                if (m_maintainer && m_ever_localized && m_map &&
                    !m_map->empty() && m_initialized && accepted) {
                    requestWorkingMapSave(std::chrono::steady_clock::now());
                // 唯一入口的结论 (2026-12-27 评审): 近 1 s 里有被拒的观测才打, 按类计数。
                if (m_maintainer) {
                    static const char* kRes[] = {"accepted", "duplicate", "untrusted", "beyond_watermark",
                                                 "stale_generation", "sealed_unit"};
                    bool any = false;
                    std::ostringstream rs;
                    for (int i = 0; i < 6; ++i) {
                        const size_t now = m_submit_cnt[i].load();
                        const size_t delta = now - m_submit_last[i].exchange(now);
                        if (i > 0 && delta > 0) any = true;
                        if (i == 0 || delta > 0) rs << " " << kRes[i] << "=" << delta;
                    }
                    if (any) std::cout << "[maint] submit(近 1 s):" << rs.str()
                                       << " settled_ok=" << m_settle_accepted.load() << std::endl;
                }
                std::ostringstream qs;
                qs.setf(std::ios::fixed);
                qs.precision(3);
                qs << "[quality] persistency_cov=";
                if (ss < 0.0) qs << "n/a"; else qs << ss;
                qs << " anchor_age=" << anchor_age
                   << " persistency_pts=" << persistency_pts
                   << " fitness_base=" << sm_fb
                   << " novel_votes=" << (m_maintainer ? m_maintainer->lastNovelVotes() : 0)
                   << " novel_commits=" << (m_maintainer ? m_maintainer->lastNovelCommitted() : 0)
                   << " state="
                   << (m_status.load() == LOST ? "LOST"
                       : (m_status.load() == LOCALIZED ? "LOCALIZED" : "INIT"))
                  
                   << " persistency_anchor=" << m_maintainer_cfg.persistency_anchor
                   << " fitness=" << res.fitness
                   // anchorOk 只用于展示/写图判据; 桥接决策用的是底图支撑 (fitness/fitness_base)
                   << " anchor=" << (anchorOk(res, accepted) ? "OK" : "WEAK")
                   << " inl=" << res.inliers
                   << " vis=" << res.visible
                    << " fitness_all=" << (res.fitness_all >= 0.0 ? res.fitness_all : -1.0)
                   << " eig=" << res.smallest_eig_ratio
                   << " session_map=" << session_map_active
                   << " session_map_size=" << session_map_size
                   << " session_map_age=" << session_map_age
                   << " map_tilt=" << (m_tilt_vec.norm() * 57.2957795)
                   << " tilt_sig=" << (m_tilt_frame_sigma > 0.0 ? m_tilt_frame_sigma * 57.2957795 : -1.0)
                   // 求解器逐帧: 迭代轮数 (上限 = matcher.max_iterations 时是没收敛) 与求解 / 评估耗时。
                   // 帧耗时的长尾来自"跑到上限"的帧 (2026-11-27 回放: 每个百帧窗口都有打满 12 轮的帧, 求解 80~170ms)。
                   << " iter=" << res.iterations
                   << " solver_ms=" << res.ms_solver
                   << " eval_ms=" << res.ms_eval
                   << " tlim=" << (res.time_limited ? 1 : 0);
                // 地图更新线程 (账本写入不在跟踪线程上了): 它自己的耗时 / 丢弃 / 积压
                if (m_map_update) {
                    const MapUpdateWorker::Stats ms = m_map_update->stats();
                    qs << " mapupd_ms=" << ms.last_ms << " mapupd_ema=" << ms.ema_ms
                       << " mapupd_max=" << ms.max_ms << " mapupd_drop=" << ms.dropped
                       << " mapupd_fail=" << ms.failed << " mapupd_q=" << ms.queued;
                }
                // 变化学习 (2026-12-27, P3): 模式、已学习 / 易变 / 冲突的表面数、打开 / 已关闭的访问数、已删位置的记录数,
                // 以及两个旁算诊断 (没有已学习的点或没有权重通道时 n/a)。observe 下前三个数是旁算的。
                if (m_maintainer) {
                    const auto vs = m_maintainer->volatilityStats();
                    uint32_t v_open = 0, v_closed = 0, v_dropped = 0;
                    m_maintainer->visitCounts(&v_open, &v_closed, &v_dropped);
                    qs << " vol=" << change_learning::modeName(vs.mode)
                       << " learned=" << vs.learned << " volatile=" << vs.volatile_n << " conflict=" << vs.conflicts;
                    if (vs.tentative) qs << " (旁算)";
                    qs << " visits=" << v_open << "/" << v_closed << " tomb=" << vs.tombstones;
                    if (res.q_support >= 0.0) qs << " q_sup=" << res.q_support; else qs << " q_sup=n/a";
                    if (res.stable_coverage >= 0.0) qs << " stab_cov=" << res.stable_coverage; else qs << " stab_cov=n/a";
                }
                // 大变化区 (2026-12-27, P4): 桥接阶段、误差预算、两个计数器、独立验证结论。开关关着时是旁算 (shadow)。
                {
                    const bridge::Decision& bd = m_bridge_last;
                    qs << " bridge=" << bridge::stageName(bd.stage) << (m_bridge_enabled ? "" : "(shadow)")
                       << " err=" << bd.err_est_m << " unv=" << bd.unverified_m << "/" << bd.unverified_s
                       << " local_bad=" << bd.local_bad_s << " global_bad=" << bd.global_bad_s;
                    if (m_bridge_stable.valid)
                        qs << " stable=" << (m_bridge_stable.constrained ? 1 : 0) << "/" << m_bridge_stable.effective
                           << "/" << m_bridge_stable.sectors;
                    else
                        qs << " stable=n/a";
                }
                std::cout << qs.str() << std::endl;
        }
    }
    // 去畸变起点: 帧末才更新 (写图路径的 prepareScan 还在上面用本帧的起点)。
    m_deskew_prev_pose = tracking_pose;
    m_deskew_prev_valid = true;
}

std::string LocalizationPipeline::motionQualityJson() const {
    if (m_quality_mode != SlipMode::Apply) return {};
    const auto s = m_quality.current();
    if (s.time < 0) return {};
    JsonWriter w;
    w.beginObject();
    w.num("stamp",s.time,6);
    w.num("last_anchor",s.last_anchor,6);
    w.str("reason",s.reason);
    w.num("axis_error_budget_m",s.uncertainty,4);
    w.boolean("blocked",s.blocked);
    w.integer("recovery_frames",s.recovery);
    w.endObject();
    return w.str();
}

std::string LocalizationPipeline::debugStatsJson() {
    // 2026-12-06 重写 (/slam/debug/state): 带格式、键名全称、状态用单词、布尔 true/false、
    // "没有的值"输出 null。字段说明见 docs/superpowers/specs/2026-12-06-slam-debug-state-design.md。
    // 以前是手拼的一行压缩 JSON (fit / tratio / canchor ...), 现场没法直接看, NaN 还会写出非法 JSON。
    // 匹配结果、位姿和目标来源取自同一帧快照。底图探测独立发布，断流时也必须过期。
    size_t sm_size = 0;
    {
        std::lock_guard<std::mutex> lk(m_session_map_mu);
        sm_size = m_session_map.size();
    }
    size_t tgt_pts;
    bool joint, bridging;
    MatchResult lm;
    PoseStamped pose;
    {
        std::lock_guard<std::mutex> lk(m_snapshot_mu);
        lm = m_snapshot_match;
        pose = m_snapshot_pose;
        tgt_pts = m_snapshot_target_points;
        joint = m_snapshot_joint;
        bridging = m_snapshot_bridge;
    }
    const double base = freshBaseSupport().before;
    const FusionDiag fd = fusionDiag();
    bool reanchor_valid = false;
    {
        std::lock_guard<std::mutex> lk(m_reanchor_mu);
        reanchor_valid = m_reanchor_valid;
    }
    std::string last_save_error;
    {
        std::lock_guard<std::mutex> g(m_save_evt_mu);
        last_save_error = m_save_last_err;
    }
    const Status status = m_status.load();
    const CorridorState corridor = m_corridor_out.state;
    const double axis_travel = m_corridor_out.axis_travel;
    const double since_anchor = m_corridor_out.since_anchor_m;
    const bool verifying_exit = m_corridor_out.verifying_exit;
    const bool exit_failed = m_corridor_out.exit_failed;
    const bool have_maintainer = static_cast<bool>(m_maintainer);

    auto statusName = [](Status s) {
        switch (s) {
            case LOCALIZED: return "LOCALIZED";
            case LOST: return "LOST";
            default: return "INIT";
        }
    };
    auto corridorName = [](CorridorState s) {
        switch (s) {
            case CorridorState::Corridor: return "Corridor";
            case CorridorState::Suspect: return "Suspect";
            default: return "Normal";
        }
    };

    JsonWriter w;
    // "<0 = 没有" 的量: 没有时输出 null
    auto numOrNull = [&w](const char* key, double v) {
        if (std::isfinite(v) && v >= 0.0) w.num(key, v);
        else w.field(key, "null");
    };
    // 子系统自己给的压缩 JSON (memStatsJson): 校验并按当前深度重新缩进后并进来
    auto embed = [&w](const char* key, const std::string& compact) {
        w.beginObject(key);
        std::string frag;
        if (!compact.empty() && reindentJson(compact, w.memberLevel() - 1, true, frag)) {
            w.rawMembers(frag);
        } else if (!compact.empty() && compact != "{}") {
            w.str("error", "unparseable stats from module");
        }
        w.endObject();
    };

    w.beginObject();
    w.str("status", statusName(status));

    w.beginObject("pose");
    w.num("x_m", pose.trans.x());
    w.num("y_m", pose.trans.y());
    w.num("z_m", pose.trans.z());
    w.num("yaw_deg", std::atan2(pose.rot(1, 0), pose.rot(0, 0)) * 57.29577951308232);
    w.endObject();

    // 开关: 报**实际生效**的值 (不是照抄配置文件)。例: maintainer.enabled 这个配置键核心并不读,
    // "自更新"是否真的在跑取决于有没有维护器、是不是影子模式。
    if (m_quality_enabled) {
        const auto s = m_quality.latest();
        w.beginObject("motion_quality");
        w.str("reason", s.reason);
        w.num("stamp", s.time, 3);
        w.num("window_start", s.evidence.start, 3);
        w.num("window_end", s.evidence.end, 3);
        w.num("wheel_m", s.evidence.wheel);
        w.num("ground_m", s.evidence.ground);
        w.num("yaw_error_rad", s.evidence.yaw_error);
        w.boolean("vo_valid", s.evidence.vo_ok);
        w.boolean("gyro_valid", s.evidence.gyro_ok);
        w.boolean("structure_valid",s.evidence.structure_ok);
        w.num("structure_dx",s.evidence.structure_dx);
        w.num("axis_error_budget_m", s.uncertainty);
        w.num("last_anchor", s.last_anchor, 3);
        w.integer("recovery_frames", s.recovery);
        w.boolean("would_block", s.blocked);
        w.boolean("write_blocked", m_slip_block.load() || m_body_fixed_block.load());
        w.endObject();
    }
    w.beginObject("switches");
    w.boolean("session_submap", m_session_map_enabled);
    w.boolean("submap_bridge_active", bridging);                 // 桥接请求，与本帧实际目标分别报告
    w.boolean("self_update", have_maintainer && !m_maintainer_cfg.shadow);
    w.boolean("self_update_shadow", have_maintainer && m_maintainer_cfg.shadow);
    w.str("map_maintainer", m_maintainer_name);
    w.boolean("corridor_relock", m_corridor_relock_cfg.enabled);
    w.boolean("corridor_blocks_map_write", m_corridor_block_write);
    w.boolean("corridor_base_only", m_corridor_base_only);
    w.boolean("dynamic_removal", m_dynamic_removal_cfg.enabled);
    w.str("body_fixed_guard", m_body_fixed_mode == SlipMode::Apply ? "apply" :
          (m_body_fixed_mode == SlipMode::Observe ? "observe" : "off"));
    w.boolean("body_fixed_block_write", m_body_fixed_block.load());
    w.integer("body_fixed_cells", m_body_candidates.load());
    w.integer("body_fixed_background", m_body_background.load());
    w.integer("body_fixed_removed", m_body_removed.load());
    w.boolean("elevator_active", m_elevator_active.load());
    w.boolean("elevator_lock", m_elevator_lock.load());
    w.num("elevator_z", m_elevator_z.load(), 3);
    w.integer("elevator_phase", m_elevator_phase.load());          // ElevatorHandoverPhase
    w.integer("elevator_handover_good", m_handover_good.load());
    w.integer("elevator_handover_result", m_handover_result.load());
    w.integer("abs_recv", m_abs_recv_n.load());
    w.integer("abs_gate", m_abs_gate_n.load());
    w.integer("abs_applied", m_abs_apply_n.load());
    w.integer("abs_stale_dropped", m_abs_stale_n.load());
    w.str("pose_fusion", m_fusion_name);
    w.str("relocalizer", m_relocalizer_name);
    w.boolean("absolute", m_abs_cfg.enabled);
    w.endObject();

    w.beginObject("match");
    w.num("fitness", lm.fitness);                                // 当前帧匹配度
    numOrNull("fitness_base", base);                             // 最新有效的纯底图支撑
    w.integer("visible_points", lm.visible);
    w.integer("correspondences", lm.correspondences);
    w.integer("inliers", lm.inliers);
    numOrNull("static_support", lm.w_support);                   // 位姿被已确认结构支撑的比例
    numOrNull("q_support", lm.q_support);                         // 变化学习旁算 (2026-12-27): ΣQ(内点)/ΣQ; 没有已学习的点或没有通道时 null
    numOrNull("stable_coverage", lm.stable_coverage);             // 落在学习锚上的内点 / 参与评估的扫描点; 同上
    w.boolean("degenerate", lm.degenerate);
    w.num("trans_ratio", lm.trans_ratio);                        // 平移可观测性, 越小越退化
    w.beginArray("trans_weak_dir");                              // 弱方向 (世界系 xy)
    w.value(lm.trans_weak_dir.x());
    w.value(lm.trans_weak_dir.y());
    w.endArray();
    numOrNull("trans_sigma_axis_m", lm.trans_sigma_axis);        // 沿弱方向的不确定度
    w.str("target_source", joint ? "joint" : "working_map");
    w.integer("target_points", static_cast<long long>(tgt_pts));
    w.integer("session_map_points", static_cast<long long>(sm_size));
    w.num("residual", lm.residual);
    w.num("rmse", lm.rmse);
    w.integer("iterations", lm.iterations);
    w.num("solver_ms", lm.ms_solver);
    w.num("eval_ms", lm.ms_eval);
    w.boolean("time_limited", lm.time_limited);
    w.num("smallest_eig_ratio", lm.smallest_eig_ratio);
    w.beginObject("covariance");                             // 6x6, order [rot(3), trans(3)]
    w.beginArray("matrix");
    for (int r = 0; r < 6; ++r)
        for (int c = 0; c < 6; ++c) w.value(lm.cov(r, c), 6);
    w.endArray();
    w.beginArray("diag");
    for (int i = 0; i < 6; ++i) w.value(lm.cov(i, i), 6);
    w.endArray();
    w.beginArray("sigma");
    for (int i = 0; i < 6; ++i) w.value(std::sqrt(std::max(0.0, lm.cov(i, i))), 6);
    w.endArray();
    w.endObject();
    w.endObject();

    // 大变化区 (2026-12-27, P4): 桥接状态机的阶段与预算。enabled / new_write_gate 是两个默认关的开关;
    // 关着时 stage 等字段是旁算 (shadow), 不影响行为。
    {
        bridge::Decision bd;
        stable_verify::Result bs;
        bridge::MotionCheck::Result motion;
        {
            std::lock_guard<std::mutex> lk(m_bridge_diag_mu);   // 跟踪线程在写, 这里是诊断线程
            bd = m_bridge_last;
            bs = m_bridge_stable;
            motion = m_motion_result;
        }
        w.beginObject("bridge");
        w.str("stage", bridge::stageName(bd.stage));
        w.str("reason", bd.reason);
        w.boolean("enabled", m_bridge_enabled);
        w.boolean("new_write_gate", m_new_write_gate_enabled);
        w.num("err_est_m", bd.err_est_m);
        w.num("unverified_m", bd.unverified_m);
        w.num("unverified_s", bd.unverified_s);
        w.num("local_bad_s", bd.local_bad_s);
        w.num("global_bad_s", bd.global_bad_s);
        w.boolean("over_budget", bd.over_budget);
        w.boolean("candidate_write", bd.candidate_write);
        w.integer("frozen_points", m_bridge_frozen_points.load());
        w.integer("hidden_points", m_hidden_points.load());
        w.boolean("independent_motion", m_independent_motion);
        w.boolean("raw_motion_available", motion.available);
        w.boolean("raw_motion_consistent", motion.consistent);
        w.num("raw_motion_position_m", motion.position_m);
        w.num("raw_motion_yaw_rad", motion.yaw_rad);
        if (bs.valid) {
            w.boolean("stable_verified", bs.constrained);
            w.integer("stable_effective", bs.effective);
            w.integer("stable_sectors", bs.sectors);
            w.num("stable_coverage", bs.coverage);
            w.num("stable_coverage_ref", bs.coverage_ref);   // 次峰差用的子样本上的覆盖 (与 stable_coverage 抽样数不同)
            w.num("stable_margin", bs.margin);
        } else {
            w.field("stable_verified", "null");   // 与 match.q_support 同一约定: 没做验证时 null
        }
        w.endObject();
    }

    w.beginObject("corridor");
    w.str("state", corridorName(corridor));                      // Normal | Suspect | Corridor
    w.str("mode", corridorLongitudinalModeName(m_corridor_estimator_mode));
    w.str("reflector_mode", !m_landmark_cfg.enabled ? "off" : m_landmark_cfg.shadow ? "observe" : "apply");
    w.boolean("reflector_relative", m_landmark_cfg.enabled && m_landmark_cfg.relative_enabled);
    const double slip_age = pose.time - m_reflector_slip_stamp.load();
    w.boolean("reflector_wheel_downweight", slip_age >= 0 && slip_age <= .45);
    w.boolean("verifying_exit", verifying_exit);
    w.boolean("exit_failed", exit_failed);
    w.boolean("in_long_corridor", corridor == CorridorState::Corridor);
    w.boolean("base_only_target", corridorBaseOnlyActive());
    w.num("axis_travel_m", axis_travel);
    w.num("since_anchor_m", since_anchor);
    if (m_corridor_estimator_mode == CorridorLongitudinalMode::MultiHypothesis) {
        w.boolean("belief_active", m_corridor_belief.active());
        w.boolean("belief_confident", m_corridor_belief.confident());
        w.num("belief_mean", m_corridor_belief.mean());
        w.num("belief_sigma", m_corridor_belief.sigma());
        w.num("belief_peak_mass", m_corridor_belief.peakMass());
    }
    w.endObject();

    w.beginObject("anchor");
    w.boolean("reanchor_valid", reanchor_valid);
    w.integer("weak_streak", m_anchor_weak_streak);
    w.integer("ok_streak", m_anchor_ok_streak);
    w.endObject();

    w.beginObject("fusion");                                     // 位姿融合诊断
    w.integer("accepted", fd.accepted);
    w.integer("rejected_chi2", fd.rejected_chi2);
    w.integer("rejected_in_place", fd.rejected_in_place);
    w.integer("relative_accepted", fd.relative_accepted);
    w.integer("relative_reanchored", fd.relative_reanchored);
    w.integer("relative_rejected", fd.relative_rejected);
    w.integer("absolute_updates", fd.absolute_updates);
    w.integer("axis_updates", fd.axis_updates);
    w.integer("bias_clamped", fd.bias_clamped);
    numOrNull("last_chi2", fd.last_chi2);
    numOrNull("last_rel_chi2", fd.last_rel_chi2);
    numOrNull("last_abs_gain", fd.last_abs_gain);
    w.num("gain_trans", fd.last_gain_trans);
    w.num("gain_rot", fd.last_gain_rot);
    w.num("gain_yaw", fd.last_gain_yaw);
    w.num("applied_trans_m", fd.applied_trans);
    w.num("applied_rot_deg", fd.applied_rot_deg);
    w.num("last_rel_residual_m", fd.last_rel_residual);
    w.num("odom_weight", fd.odom_weight);
    w.num("yaw_bias_deg_per_s", fd.yaw_bias * 57.29577951308232);
    numOrNull("dir_gain_weak", fd.dir_gain_weak);               // ≈0 = 沿廊方向不跟
    numOrNull("dir_gain_strong", fd.dir_gain_strong);
    numOrNull("dir_chi2_trans", fd.dir_chi2_trans);
    numOrNull("shadow_trans_diff_m", fd.shadow_trans_diff);
    w.num("last_axis_offset_m", fd.last_axis_offset);
    w.num("last_axis_applied_m", fd.last_axis_applied);
    w.num("last_abs_applied_m", fd.last_abs_applied);
    w.endObject();

    w.beginObject("map_update");
    w.beginObject("events");
    w.integer("save_requested", static_cast<long long>(m_save_req_n.load()));
    w.integer("save_ok", static_cast<long long>(m_save_ok_n.load()));
    w.integer("save_failed", static_cast<long long>(m_save_fail_n.load()));
    w.str("last_save_error", last_save_error);
    w.integer("flushed_keyframes", static_cast<long long>(m_flush_kfs_n.load()));
    w.integer("settled_on_leaving", static_cast<long long>(m_settle_kfs[0].load()));
    w.integer("settled_on_anchor", static_cast<long long>(m_settle_kfs[1].load()));
    w.integer("settled_on_session_end", static_cast<long long>(m_settle_kfs[2].load()));
    w.integer("settled_on_map_switch", static_cast<long long>(m_settle_kfs[3].load()));
    w.integer("grid_ok", static_cast<long long>(m_grid_ok_n.load()));
    w.integer("grid_failed", static_cast<long long>(m_grid_fail_n.load()));
    w.integer("stale_jobs", static_cast<long long>(m_stale_jobs.load()));
    w.integer("map_generations", static_cast<long long>(m_map_gen.load()));
    w.endObject();
    w.beginObject("map_version");
    w.integer("geometry", m_maintainer ? static_cast<long long>(m_maintainer->version().geo) : 0);
    w.integer("weight", m_maintainer ? static_cast<long long>(m_maintainer->version().weight) : 0);
    w.integer("evidence", m_maintainer ? static_cast<long long>(m_maintainer->version().evidence) : 0);
    w.endObject();
    w.endObject();

    // ★内存归因 (2026-11-30): 每个子系统的实际条目数/估算占用, 用于回答"内存到底在哪"。
    //   数值只求量级正确, 变化趋势比绝对值更有用。
    const double kMb = 1024.0 * 1024.0;
    const size_t model_pts = m_model ? m_model->size() : 0;
    const size_t store_pts = m_store ? m_store->size() : 0;
    w.beginObject("memory");
    w.beginObject("model");
    w.integer("points", static_cast<long long>(model_pts));
    w.num("meta_mb", static_cast<double>(m_model ? m_model->meta.size() : 0) * sizeof(VoxelMeta) / kMb);
    w.num("points_mb", static_cast<double>(model_pts) * sizeof(PointType) / kMb);
    w.endObject();
    w.beginObject("store");
    w.integer("points", static_cast<long long>(store_pts));
    w.num("points_mb", static_cast<double>(store_pts) * sizeof(PointType) / kMb);
    w.endObject();
    embed("maintainer", m_maintainer ? m_maintainer->memStatsJson() : std::string());
    embed("local_map", m_local_map ? m_local_map->memStatsJson() : std::string());
    embed("relocalizer", m_relocalizer ? m_relocalizer->memStatsJson() : std::string());
    w.endObject();

    w.endObject();
    return w.str();
}

ILocalization::Status LocalizationPipeline::getStatus() {
    std::lock_guard<std::mutex> lk(m_snapshot_mu);
    return scanExpiredLocked() ? LOST : m_status.load();
}

bool LocalizationPipeline::priorUncertainty(double& xy_sigma, double& yaw_sigma) const {
    std::lock_guard<std::mutex> lk(m_prior_mu);
    if (!m_prior) return false;
    const double ts = m_prior->priorTransSigma();
    const double ys = m_prior->priorYawSigma();
    if (!(ts > 0.0) || !(ys > 0.0)) return false;   // 实现未提供
    xy_sigma = ts;
    yaw_sigma = ys;
    return true;
}

bool LocalizationPipeline::getPose(PoseStamped& out) {
    std::lock_guard<std::mutex> lk(m_snapshot_mu);
    // 从未初始化/从未匹配则返回 false. 否则 ROS 层会把 setMapData 后残留的
    // 上一张图位姿(或默认 identity)当成"当前位姿"发出去 —— 切图瞬间表现为
    // 初始位姿相对地图零点偏 90°(IMU body 默认 identity 再被 -90° 输出).
    // 定位成功过之后 LOST 仍返回最后有效位姿，供界面保持位置.
    if (!m_snapshot_valid) return false;
    out = m_snapshot_pose;
    return true;
}

bool LocalizationPipeline::getPoseWithCov(PoseStamped& out, Eigen::Matrix<double, 6, 6>& cov) {
    std::lock_guard<std::mutex> lk(m_snapshot_mu);
    // LOST/未初始化必须返回 false：ROS 层的 LostMonitor 用它判断“当前是否可信”。
    // getPose() 在定位成功后 LOST 仍可返回最后有效位姿，供界面保持最后位置显示。
    if (!m_snapshot_valid || m_status.load() == LOST || scanExpiredLocked()) return false;
    out = m_snapshot_pose;
    cov = m_snapshot_cov;
    return true;
}

bool LocalizationPipeline::predictAt(double t, PoseStamped& out) {
    if (!m_initialized || !m_prior || !std::isfinite(t)) return false;
    {
        std::lock_guard<std::mutex> lk(m_snapshot_mu);
        if (scanExpiredLocked()) return false;
        if (!m_elevator_2d_primary.load() && m_snapshot_valid && !m_snapshot_from_2d &&
            std::abs(m_snapshot_pose.time - t) <= 1e-6) {
            out = m_snapshot_pose;
            return true;
        }
    }
    if (m_elevator_2d_primary.load()) {
        // 2D 主模式下禁止 3D 影子预测覆盖主位姿。
        std::lock_guard<std::mutex> lk(m_snapshot_mu);
        if (!m_snapshot_valid || !m_snapshot_from_2d ||
            !(std::fabs(t - m_snapshot_abs_time) < m_abs_cfg.window)) return false;
        out = m_snapshot_pose;
        return true;
    }
    // eskf: 位姿由融合层输出 (IMU/odom 推进 + 匹配观测限幅修正);
    // direct: 沿用运动先验预测 (与改造前一致)。
    if (m_fusion && m_fusion->name() != "direct") {
        std::lock_guard<std::mutex> fk(m_fusion_mu);
        const auto* ekf = dynamic_cast<const EkfPoseFusion*>(m_fusion.get());
        if (ekf && !ekf->covers(t)) return false;
        out = m_fusion->predict(t);
    } else {
        std::lock_guard<std::mutex> prior_lk(m_prior_mu);
        out = m_prior->predict(t);
        if (std::abs(out.time - t) > 1e-6) return false;
    }
    // 电梯姿态锁 (2026-12-25 E04): 帧输出端 planarizePose 把 z/roll/pitch 锁在进梯值, 高频预测
    // 执行同一条约束 —— 否则两路输出的 z/姿态可以各走各的.
    if (m_elevator_lock.load(std::memory_order_relaxed)) planarizePose(out);
    // 高频线程仅读取已发布的快照，不与 onLidar 并发读写帧内限速器。
    // 同帧末直接使用融合、平面约束和限幅之后的结果。历史查询仍走估计器。
    PoseStamped published;
    {
        std::lock_guard<std::mutex> lk(m_snapshot_mu);
        if (!m_snapshot_valid || m_snapshot_from_2d) return true;
        published = m_snapshot_pose;
    }
    const double dt = t - published.time;
    if (published.time >= 0.0 && dt >= -1e-6 && dt <= 1e-3) {
        out = published;
        out.time = t;
    } else if (published.time >= 0.0 && dt > 1e-3 && dt < 0.5) {
        limitPoseStep(published, m_out_v_max, m_out_wz_max, out,
                      m_base_r_valid ? &m_base_r : nullptr);
    }
    return true;
}

bool LocalizationPipeline::anchorOk(const MatchResult& res, bool accepted) const {
    AnchorQuality q;
    q.converged = res.converged;
    q.accepted = accepted;
    q.inliers = res.inliers;
    q.visible = res.visible;
    q.correspondences = res.correspondences;
    q.has_hessian = res.has_hessian;
    q.smallest_eig_ratio = res.smallest_eig_ratio;
    q.static_support = res.w_support;   // P4: 加权锚定 (已确认结构支撑比例)
    AnchorCriteria c;
    c.min_inliers = m_anchor_min_inliers;
    c.min_eig_ratio = m_anchor_min_eig_ratio;
    c.min_static_support = m_anchor_w_support_min;
    return anchorQualityOk(q, c);
}

FusionDiag LocalizationPipeline::fusionDiag() const {
    std::lock_guard<std::mutex> fk(m_fusion_mu);
    return m_fusion ? m_fusion->diag() : FusionDiag{};
}

std::string LocalizationPipeline::poseFusionDiagnostics() const {
    const FusionDiag d = fusionDiag();
    std::ostringstream os;
    os << "{\"mode\":\"" << m_fusion_name << "\""
       << ",\"accepted\":" << d.accepted
       << ",\"relative_accepted\":" << d.relative_accepted
       << ",\"relative_reanchored\":" << d.relative_reanchored
       << ",\"relative_rejected\":" << d.relative_rejected
       << ",\"last_rel_residual\":" << d.last_rel_residual
       << ",\"last_rel_chi2\":" << d.last_rel_chi2
       << ",\"odom_weight\":" << d.odom_weight
       << ",\"rejected_chi2\":" << d.rejected_chi2
       << ",\"rejected_in_place\":" << d.rejected_in_place
       << ",\"last_chi2\":" << d.last_chi2
       << ",\"gain_trans\":" << d.last_gain_trans
       << ",\"gain_rot\":" << d.last_gain_rot
       << ",\"applied_trans\":" << d.applied_trans
       << ",\"applied_rot_deg\":" << d.applied_rot_deg
       << ",\"dir_gain_weak\":" << d.dir_gain_weak
       << ",\"dir_gain_strong\":" << d.dir_gain_strong
       << ",\"dir_chi2_trans\":" << d.dir_chi2_trans
       << ",\"shadow_trans_diff\":" << d.shadow_trans_diff
        << "}";
    return os.str();
}

void LocalizationPipeline::onIntensityLandmarks(
        const std::vector<IntensityLandmarkPoint>& pts, double stamp) {
    if (!m_landmark_cfg.enabled) return;
    if (!m_landmark_cfg.use_scan2d || pts.empty() || pts.size()>4096 || !std::isfinite(stamp)) return;
    std::lock_guard<std::mutex> lk(m_ext_landmark_mu);
    ExtIntensityScan scan;
    scan.stamp = stamp;
    scan.pts = pts;
    m_ext_landmark_scans.push_back(std::move(scan));
    while (m_ext_landmark_scans.size() > 16) m_ext_landmark_scans.pop_front();
}

void LocalizationPipeline::onAbsolute(const PoseStamped& pose,
                                      const Eigen::Matrix<double, 6, 6>& cov,
                                      bool trusted) {
    std::lock_guard<std::mutex> lk(m_state_mu);
    if (!m_abs_cfg.enabled) return;
    ++m_abs_recv_n;
    m_abs_pose = pose;
    m_abs_cov = cov;
    m_abs_time = pose.time;
    m_abs_trusted = trusted;
    m_has_abs = true;
    // 2D 主模式 (电梯/换层) 用的主位姿: 保留最近一次绝对观测 (base 系, z 由地图地面给).
    {
        std::lock_guard<std::mutex> lk2(m_2d_mu);
        m_2d_pose = pose;
        m_2d_map_gen = m_map_gen.load();
    }
    m_2d_valid.store(true);
}

} // namespace rosiwit_slam
