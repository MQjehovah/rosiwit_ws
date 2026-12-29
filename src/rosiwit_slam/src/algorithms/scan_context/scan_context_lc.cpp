#include "slam_core/keyframe_corrections.h"
// src/algorithms/scan_context/scan_context_lc.cpp
#include "algorithms/scan_context/scan_context_lc.h"
#include <iostream>
#include <fstream>
#include <algorithm>
#include <limits>
#include <numeric>
#include <cstdlib>
#include <chrono>
#include <stdexcept>
#include <pcl/common/transforms.h>

#ifndef YAML_CPP_DISABLED
#include <yaml-cpp/yaml.h>
#endif

namespace rosiwit_slam {

namespace {
double wrapPi(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}
Eigen::Matrix3d Rz(double a) {
    const double c = std::cos(a), s = std::sin(a);
    Eigen::Matrix3d R;
    R << c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0;
    return R;
}
}  // namespace

bool ScanContextLoopClosure::init(const std::string& config_path) {
    std::ifstream fin(config_path);
    if (!fin.good()) {
        std::cerr << "[ScanContextLC] Config not found, using defaults" << std::endl;
    } else {
#ifndef YAML_CPP_DISABLED
        try {
            YAML::Node config = YAML::LoadFile(config_path);
            // 标准层级 mapping.loop_closure；旧配置回退根节点 loop_closure。
            auto lc = (config["mapping"] && config["mapping"]["loop_closure"])
                          ? config["mapping"]["loop_closure"]
                          : config["loop_closure"];
            const YAML::Node common =
                (config["global"] && config["global"]["scan_context"])
                    ? config["global"]["scan_context"] : config["scan_context"];
            if (lc) {
                m_min_keyframe_gap = lc["min_keyframe_gap"]
                                         ? lc["min_keyframe_gap"].as<int>(m_min_keyframe_gap)
                                         : lc["sc_min_keyframe_gap"].as<int>(m_min_keyframe_gap);
                m_dist_thresh     = common && common["dist_thresh"]
                                        ? common["dist_thresh"].as<double>(m_dist_thresh)
                                        : lc["sc_dist_thresh"].as<double>(m_dist_thresh);
                m_candidate_ratio = common && common["candidate_ratio"]
                                        ? common["candidate_ratio"].as<double>(m_candidate_ratio)
                                        : lc["sc_candidate_ratio"].as<double>(m_candidate_ratio);
                m_max_candidates  = lc["max_candidates"]
                                        ? lc["max_candidates"].as<int>(m_max_candidates)
                                        : m_max_candidates;
                if (lc["spatial_loop_radius_m"])
                    m_spatial_loop_radius_m = lc["spatial_loop_radius_m"].as<double>();
                if (lc["max_spatial_candidates"])
                    m_max_spatial_candidates = lc["max_spatial_candidates"].as<int>();
                if (lc["max_loops_per_detect"])
                    m_max_loops_per_detect = lc["max_loops_per_detect"].as<int>();
                if (lc["loop_min_index_gap"])
                    m_loop_min_index_gap = lc["loop_min_index_gap"].as<int>();
                m_max_relative_trans_m = lc["max_relative_trans_m"].as<double>(m_max_relative_trans_m);
                m_max_consistency_trans_m = lc["max_consistency_trans_m"].as<double>(m_max_consistency_trans_m);
                m_max_consistency_rot_deg = lc["max_consistency_rot_deg"].as<double>(m_max_consistency_rot_deg);
                m_submap_half_window = lc["submap_half_window"].as<int>(m_submap_half_window);
                m_odom_gate_m = lc["odom_gate_m"].as<double>(m_odom_gate_m);

                // ---- 2D 近距匹配 (几何量参数) ----
                if (lc["match_range"]) m_match_range = lc["match_range"].as<double>();
                if (lc["match_zmin"]) m_match_zmin = lc["match_zmin"].as<double>();
                if (lc["match_zmax"]) m_match_zmax = lc["match_zmax"].as<double>();
                if (lc["match_inlier_min"]) m_match_inlier_min = lc["match_inlier_min"].as<double>();
                if (lc["match_inlier_rev_min"]) m_match_inlier_rev_min = lc["match_inlier_rev_min"].as<double>();
                if (lc["match_obs_min_drop"]) m_match_obs_min_drop = lc["match_obs_min_drop"].as<double>();
                if (lc["match_obs_strong_drop"]) m_match_obs_strong_drop = lc["match_obs_strong_drop"].as<double>();
                if (lc["match_yaw_strong_drop"]) m_match_yaw_strong_drop = lc["match_yaw_strong_drop"].as<double>();
                if (lc["match_sigma_yaw_soft_deg"]) m_match_sigma_yaw_soft_deg = lc["match_sigma_yaw_soft_deg"].as<double>();
                if (lc["match_yaw_free_cap_deg"]) m_match_yaw_free_cap_deg = lc["match_yaw_free_cap_deg"].as<double>();
                if (lc["match_seq_consist_m"]) m_match_seq_consist_m = lc["match_seq_consist_m"].as<double>();
                if (lc["match_seq_consist_deg"]) m_match_seq_consist_deg = lc["match_seq_consist_deg"].as<double>();
                if (lc["match_large_trans_m"]) m_match_large_trans_m = lc["match_large_trans_m"].as<double>();
                if (lc["match_large_yaw_deg"]) m_match_large_yaw_deg = lc["match_large_yaw_deg"].as<double>();
                if (lc["match_large_min_consist"]) m_match_large_min_consist = lc["match_large_min_consist"].as<int>();
                if (lc["match_min_consist"]) m_match_min_consist = lc["match_min_consist"].as<int>();
                if (lc["match_sigma_tight_m"]) m_match_sigma_tight_m = lc["match_sigma_tight_m"].as<double>();
                if (lc["match_sigma_loose_m"]) m_match_sigma_loose_m = lc["match_sigma_loose_m"].as<double>();
                if (lc["match_sigma_weak_tight_m"]) m_match_sigma_weak_tight_m = lc["match_sigma_weak_tight_m"].as<double>();
                if (lc["match_sigma_yaw_weak_tight_deg"]) m_match_sigma_yaw_weak_tight_deg = lc["match_sigma_yaw_weak_tight_deg"].as<double>();
                if (lc["match_sigma_loose_soft_m"]) m_match_sigma_loose_soft_m = lc["match_sigma_loose_soft_m"].as<double>();
                if (lc["match_loose_far_max"]) m_match_loose_far_max = lc["match_loose_far_max"].as<double>();
                if (lc["match_loose_gain_min"]) m_match_loose_gain_min = lc["match_loose_gain_min"].as<double>();
                if (lc["match_loose_amb_check"]) m_match_loose_amb_check = lc["match_loose_amb_check"].as<bool>();
                if (lc["match_sigma_yaw_deg"]) m_match_sigma_yaw_deg = lc["match_sigma_yaw_deg"].as<double>();
                if (lc["match_sigma_yaw_loose_deg"]) m_match_sigma_yaw_loose_deg = lc["match_sigma_yaw_loose_deg"].as<double>();

                ScanContext::Config sc_cfg;
                sc_cfg.num_rings   = common && common["num_rings"]
                                         ? common["num_rings"].as<int>(sc_cfg.num_rings)
                                         : lc["sc_num_rings"].as<int>(sc_cfg.num_rings);
                sc_cfg.num_sectors = common && common["num_sectors"]
                                         ? common["num_sectors"].as<int>(sc_cfg.num_sectors)
                                         : lc["sc_num_sectors"].as<int>(sc_cfg.num_sectors);
                sc_cfg.max_radius  = common && common["max_radius"]
                                         ? common["max_radius"].as<double>(sc_cfg.max_radius)
                                         : lc["sc_max_radius"].as<double>(sc_cfg.max_radius);
                // 描述子点云已转到水平重力系; z_cap 截断高天花板/远点高度, 避免高度项淹没墙面结构.
                sc_cfg.z_cap = lc["sc_z_cap"] ? lc["sc_z_cap"].as<double>(4.0) : 4.0;
                m_sc = ScanContext(sc_cfg);
                m_cfg_num_rings = sc_cfg.num_rings;
                m_cfg_num_sectors = sc_cfg.num_sectors;
                m_cfg_max_radius = sc_cfg.max_radius;

                MatcherConfig2D mc;
                if (lc["match_t_max"]) mc.t_max = lc["match_t_max"].as<double>();
                if (lc["match_yaw_max_deg"]) mc.yaw_max_deg = lc["match_yaw_max_deg"].as<double>();
                mc.obs_min_drop = m_match_obs_min_drop;
                m_match_t_max = mc.t_max;
                m_match_yaw_max_deg = mc.yaw_max_deg;
                m_matcher = ScanMatcher2D(mc);

                // ---- 建图结束时的批量回环精化: 门限默认沿用在线 match_*, batch 子树可覆盖 ----
                if (lc["batch"]) {
                    m_batch.inlier_min = m_match_inlier_min;
                    m_batch.inlier_rev_min = m_match_inlier_rev_min;
                    m_batch.obs_min = m_match_obs_min_drop;
                    m_batch.obs_strong = m_match_obs_strong_drop;
                    m_batch.loose_far_max = m_match_loose_far_max;
                    m_batch.loose_gain_min = m_match_loose_gain_min;
                    m_batch.loose_amb_check = m_match_loose_amb_check;
                    m_batch.sigma_tight = m_match_sigma_tight_m;
                    m_batch.sigma_weak = m_match_sigma_loose_soft_m;
                    m_batch.sigma_free = m_match_sigma_loose_m;
                    m_batch.sigma_yaw_deg = m_match_sigma_yaw_deg;
                    m_batch.sigma_yaw_weak_deg = m_match_sigma_yaw_soft_deg;
                    m_batch.sigma_yaw_free_deg = m_match_sigma_yaw_loose_deg;
                    m_batch.yaw_free_cap_deg = m_match_yaw_free_cap_deg;
                    m_batch.t_max = lc["batch"]["t_max"] ? lc["batch"]["t_max"].as<double>() : std::max(4.0, mc.t_max);
                    m_batch.yaw_max_deg = lc["batch"]["yaw_max_deg"] ? lc["batch"]["yaw_max_deg"].as<double>() : mc.yaw_max_deg;
                    m_batch.submap_half = lc["batch"]["submap_half"] ? lc["batch"]["submap_half"].as<int>() : m_submap_half_window;
                    BatchLoopRefine::loadParams(lc["batch"], m_batch);
                    m_batch_enabled = lc["batch"]["enabled"] ? lc["batch"]["enabled"].as<bool>() : true;
                }
            }
        } catch (const std::exception& e) {
            std::cerr << "[ScanContextLC] Config parse error: " << e.what() << std::endl;
            return false;
        }
#endif
    }

    std::cout << "[ScanContextLC] Initialized (rings=" << m_cfg_num_rings
              << ", sectors=" << m_cfg_num_sectors
              << ", max_r=" << m_cfg_max_radius
              << ", dist_thresh=" << m_dist_thresh
              << ", odom_gate=" << m_odom_gate_m << "m; 2D match: range=" << m_match_range
              << "m z=[" << m_match_zmin << "," << m_match_zmax << "] inlier>=" << m_match_inlier_min
              << " obs>=" << m_match_obs_min_drop << " search +-" << m_match_t_max << "m/"
              << m_match_yaw_max_deg << "deg, consist " << m_match_seq_consist_m << "m/"
              << m_match_seq_consist_deg << "deg, spatial r=" << m_spatial_loop_radius_m
              << "m n<=" << m_max_spatial_candidates << "; batch refine "
              << (m_batch_enabled ? "on" : "off") << ")" << std::endl;
    if (m_batch_enabled) {
        std::cout << "[ScanContextLC] batch refine: radius " << m_batch.radius << "m gap " << m_batch.gap
                  << " search +-" << m_batch.t_max << "m/" << m_batch.yaw_max_deg << "deg, resid < "
                  << m_batch.resid_thr << "sigma, odom sigma " << m_batch.odom_sigma << "m/"
                  << m_batch.odom_yaw_deg << "deg" << std::endl;
    }
    return true;
}

void ScanContextLoopClosure::addKeyFrame(const KeyFrame& kf) {
    std::lock_guard<std::mutex> lock(m_mutex);
    addKeyFrameLocked(kf, false);
}

void ScanContextLoopClosure::addPriorKeyFrames(const std::vector<KeyFrame>& kfs) {
    std::lock_guard<std::mutex> lock(m_mutex);
    for (const auto& kf : kfs) addKeyFrameLocked(kf, true);
}

void ScanContextLoopClosure::addKeyFrameLocked(const KeyFrame& kf, bool is_prior) {
    if (!kf.cloud || kf.cloud->empty()) return;

    KeyFrameRecord rec;
    rec.id = kf.id;
    rec.pose = kf.pose;
    rec.cloud = kf.cloud;
    rec.is_prior = is_prior;
    // ScanContext 的极坐标和列偏移旋转搜索都假设点云在水平/重力对齐系里.
    // 本车雷达俯装 ~42°, 原始 kf.cloud 在倾斜机体系中: 直接做描述子会把地面
    // 高度混进 z、把绕竖直轴的 yaw 当成绕倾斜 body z 轴旋转, 导致长走廊描述子失真.
    // 描述子单独用姿态旋转到世界水平朝向(仅旋转不平移), 保留原始 body cloud 给导出.
    CloudType::Ptr leveled(new CloudType());
    Eigen::Matrix4f R_level = Eigen::Matrix4f::Identity();
    R_level.block<3, 3>(0, 0) = kf.pose.rot.cast<float>();
    pcl::transformPointCloud(*kf.cloud, *leveled, R_level);
    rec.desc = m_sc.makeDescriptor(leveled);
    rec.has_descriptor = true;

    // 近距 2D 点: 去掉世界 yaw -> 水平机体系 (x 向前, y 向左, z 为高度).
    // 回环验证只用这些点 (scan_matcher_2d.h).
    rec.yaw = planarYaw(kf.pose.rot);
    const double cy = std::cos(-rec.yaw), sy = std::sin(-rec.yaw);
    const double rmax = m_match_range;
    for (const auto& p : leveled->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const double r = std::hypot(static_cast<double>(p.x), static_cast<double>(p.y));
        if (r > rmax || p.z < m_match_zmin || p.z > m_match_zmax) continue;
        rec.pts_fine.x.push_back(static_cast<float>(cy * p.x - sy * p.y));
        rec.pts_fine.y.push_back(static_cast<float>(sy * p.x + cy * p.y));
    }
    ScanMatcher2D::decimate(rec.pts_fine.x, rec.pts_fine.y, 0.05);
    rec.pts_coarse = rec.pts_fine;
    ScanMatcher2D::decimate(rec.pts_coarse.x, rec.pts_coarse.y, 0.20);
    // 远距点 (批量精化用): 同一水平化点云, 去掉地面附近, 0.3 m 抽稀
    if (m_batch_enabled && m_batch.far_radius > m_batch.radius && !is_prior) {
        const double rmin = m_batch.far_range_min, rmax = m_batch.far_range_max;
        for (const auto& p : leveled->points) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            const double r = std::hypot(static_cast<double>(p.x), static_cast<double>(p.y));
            if (r <= rmin || r > rmax || p.z < m_batch.far_zmin || p.z > m_batch.far_zmax) continue;
            // 与近距子图一致，先移除世界 yaw，拼接时才不会再转一次。
            rec.pts_far.x.push_back(static_cast<float>(cy * p.x - sy * p.y));
            rec.pts_far.y.push_back(static_cast<float>(sy * p.x + cy * p.y));
        }
        ScanMatcher2D::decimate(rec.pts_far.x, rec.pts_far.y, 0.30);
    }

    m_kf_index[kf.id] = m_keyframes.size();
    m_keyframes.push_back(std::move(rec));
}

void ScanContextLoopClosure::buildSubmap2D(size_t center_idx, int half_window,
                                           ScanMatcher2D::Points& fine,
                                           ScanMatcher2D::Points& coarse) const {
    fine.x.clear(); fine.y.clear(); coarse.x.clear(); coarse.y.clear();
    if (center_idx >= m_keyframes.size()) return;
    const auto& c = m_keyframes[center_idx];
    const size_t lo = center_idx > static_cast<size_t>(half_window)
                          ? center_idx - static_cast<size_t>(half_window) : 0;
    const size_t hi = std::min(m_keyframes.size() - 1, center_idx + static_cast<size_t>(half_window));
    const double cc = std::cos(c.yaw), sc = std::sin(c.yaw);
    for (size_t i = lo; i <= hi; ++i) {
        const auto& r = m_keyframes[i];
        // 扩展建图的旧图先验帧与本会话帧只在同一类内部拼子图; 跨会话候选靠 2D 匹配对齐,
        // 不能把两套坐标系的扫描混进同一个子图.
        if (r.is_prior != c.is_prior) continue;
        if (r.pts_fine.x.empty()) continue;
        const double dx = r.pose.trans.x() - c.pose.trans.x();
        const double dy = r.pose.trans.y() - c.pose.trans.y();
        // p_center = Rz(yaw_r - yaw_c) p_r + Rz(-yaw_c)(t_r - t_c)
        const double dth = r.yaw - c.yaw;
        const double ox = cc * dx + sc * dy;
        const double oy = -sc * dx + cc * dy;
        ScanMatcher2D::appendTransformed(fine.x, fine.y, r.pts_fine.x, r.pts_fine.y, dth, ox, oy);
        ScanMatcher2D::appendTransformed(coarse.x, coarse.y, r.pts_coarse.x, r.pts_coarse.y, dth, ox, oy);
    }
    ScanMatcher2D::decimate(fine.x, fine.y, 0.05);
    ScanMatcher2D::decimate(coarse.x, coarse.y, 0.20);
}

Constraint ScanContextLoopClosure::makeConstraint(const KeyFrameRecord& cand, const KeyFrameRecord& latest,
                                                   const CandidateMatch& cm, double consist_ratio,
                                                   int ev_tight, int ev_loose, bool agree_yaw) const {
    const MatchResult2D& m = cm.m;
    // 里程计相对位姿 (2D, 候选水平机体系)
    const double dx = latest.pose.trans.x() - cand.pose.trans.x();
    const double dy = latest.pose.trans.y() - cand.pose.trans.y();
    const double cc = std::cos(cand.yaw), sc = std::sin(cand.yaw);
    const double ox = cc * dx + sc * dy, oy = -sc * dx + cc * dy;
    const double oth = wrapPi(latest.yaw - cand.yaw);

    // 每个方向的权重由两部分决定:
    //  1) 可观测性 drop: 偏 0.3m 时内点率的相对下降, 约等于"约束该方向的点所占比例"
    //  2) 独立证据数 (ev_tight / ev_loose): 同一次检测里子图不重叠 (下标间隔 >= loop_min_index_gap)、
    //     且在该方向上修正量一致的候选个数 (加上之前检测积累的证据)
    //   drop >= strong            强可观测: sigma_tight, 完全采信测量
    //   drop <  min               不可观测: 该方向修正量置 0 (用里程计), 近似不约束
    //   loose 轴还要求米级尺度上有结构 (loose_far <= match_loose_far_max): 0.3m 内的下降可能只是
    //   子图边缘效应 (子图只有 6m 长, 沿平走廊平移 0.3m 也会丢边缘点), 这时纵向位置在网格搜索
    //   里是任意的 (平顶上取到哪个算哪个), 不能当测量用.
    const double utx = std::cos(m.tight_axis), uty = std::sin(m.tight_axis);   // tight 轴
    const double ulx = -uty, uly = utx;                                          // loose 轴 (正交)
    double c_t = (m.tx - ox) * utx + (m.ty - oy) * uty;
    double c_l = (m.tx - ox) * ulx + (m.ty - oy) * uly;
    double sig_t = m_match_sigma_tight_m, sig_l = m_match_sigma_tight_m;
    auto axis_weight = [&](double drop, bool observable, int ev, double& comp, double& sig) {
        if (!observable || drop < m_match_obs_min_drop || ev < 2) {
            sig = m_match_sigma_loose_m;
            comp = 0.0;          // 用里程计
            return;
        }
        sig = (drop >= m_match_obs_strong_drop) ? m_match_sigma_tight_m
              : ((ev >= 3) ? m_match_sigma_weak_tight_m : m_match_sigma_loose_soft_m);
    };
    axis_weight(m.tight_drop, true, ev_tight, c_t, sig_t);
    axis_weight(m.loose_drop, looseObservable(m), ev_loose, c_l, sig_l);
    // yaw 同一策略 (强 >= match_yaw_strong_drop), 证据与 tight 轴共用
    double dth = wrapPi(m.yaw - oth);
    double sig_yaw = m_match_sigma_yaw_loose_deg;
    if (!agree_yaw) {
        dth = 0.0;               // 与同组其它候选不一致: 用里程计
    } else if (m.yaw_sharp >= m_match_yaw_strong_drop) {
        sig_yaw = m_match_sigma_yaw_deg;
    } else if (m.yaw_sharp >= m_match_obs_min_drop && ev_tight >= 2) {
        sig_yaw = (ev_tight >= 3) ? m_match_sigma_yaw_weak_tight_deg : m_match_sigma_yaw_soft_deg;
    } else {
        // 2026-12-18: 不可观测 (yaw_sharp < min) 或只有 1 个证据的弱 yaw 一律用里程计.
        // 旧逻辑只丢弃 > yaw_free_cap_deg (5deg) 的测量, 留下的 <=5deg 噪声仍会以 20deg sigma
        // 入图; 实测 loop23 (obs yaw=0.023, evidence=1) 带入 -5deg 修正, 一次 optimize 把末端
        // 扭了 4.26deg / 1.35m.
        dth = 0.0;
    }
    // 测量 (候选水平机体系)
    const double mx = ox + c_t * utx + c_l * ulx;
    const double my = oy + c_t * uty + c_l * uly;
    const double myaw = wrapPi(oth + dth);
    const double w_t = 1.0 / sig_t, w_l = 1.0 / sig_l;
    return assembleConstraint(cand, latest, mx, my, myaw,
                              w_t * utx * utx + w_l * ulx * ulx,
                              w_t * utx * uty + w_l * ulx * uly,
                              w_t * uty * uty + w_l * uly * uly,
                              1.0 / (sig_yaw * M_PI / 180.0), m);
}

Constraint ScanContextLoopClosure::assembleConstraint(
    const KeyFrameRecord& cand, const KeyFrameRecord& latest, double mx, double my, double myaw,
    double w_xx, double w_xy, double w_yy, double w_yaw, const MatchResult2D& m) const {
    // 水平机体系 <- 雷达机体系: p_level = Rz(-yaw) * R * p_body
    const Eigen::Matrix3d Tc = Rz(-cand.yaw) * cand.pose.rot;
    const Eigen::Matrix3d Tl = Rz(-latest.yaw) * latest.pose.rot;
    Constraint c;
    c.from_kf = cand.id;
    c.to_kf = latest.id;
    c.relative_pose.time = latest.pose.time;
    // p_c = Tc^T Rz(yaw) Tl p_l + Tc^T d  (与后端 RelativePoseError 的 T_from_to 约定一致)
    c.relative_pose.rot = Tc.transpose() * Rz(myaw) * Tl;
    c.relative_pose.trans = Tc.transpose() * Eigen::Vector3d(mx, my, 0.0);
    c.m2d_x = mx; c.m2d_y = my; c.m2d_yaw = myaw;
    // 等效各向同性协方差 (只用于日志/残留检查的量级参考)
    const double inl = std::max(0.1, std::min(m.inlier_fwd, m.inlier_rev));
    c.cov = std::max(0.05, m.rmse / inl);
    // 信息矩阵 W = (1/sig_t) u u^T + (1/sig_l) u_perp u_perp^T
    c.w_xx = w_xx; c.w_xy = w_xy; c.w_yy = w_yy; c.w_yaw = w_yaw;
    return c;
}

std::vector<Constraint> ScanContextLoopClosure::detectConstraintsBatch() {
    std::lock_guard<std::mutex> lock(m_mutex);
    std::vector<Constraint> out;
    if (!m_batch_enabled || m_keyframes.size() < static_cast<size_t>(m_batch.gap) + 1) return out;
    const auto t0 = std::chrono::steady_clock::now();
    // 批量精化只处理本会话关键帧: 旧图先验是固定锚点, 不能让位姿图把它一起拉动,
    // 输出约束时再用 idx_map 映射回回环库的全局下标.
    std::vector<BatchLoopKeyframe> kfs;
    std::vector<size_t> idx_map;
    kfs.reserve(m_keyframes.size());
    idx_map.reserve(m_keyframes.size());
    for (size_t k = 0; k < m_keyframes.size(); ++k) {
        const KeyFrameRecord& r = m_keyframes[k];
        if (r.is_prior) continue;
        BatchLoopKeyframe b;
        b.x = r.pose.trans.x();
        b.y = r.pose.trans.y();
        b.yaw = r.yaw;
        b.fine = r.pts_fine;
        b.coarse = r.pts_coarse;
        b.far = r.pts_far;
        kfs.push_back(std::move(b));
        idx_map.push_back(k);
    }
    if (kfs.size() < static_cast<size_t>(m_batch.gap) + 1) return out;
    std::vector<BatchMatchRecord> recs;
    BatchLoopRefine::match(kfs, m_batch, recs);
    const double t_match = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    size_t n_done = 0;
    for (const BatchMatchRecord& r : recs) {
        if (r.i >= 0 && (r.near_done || r.has_far)) ++n_done;
    }
    const bool budget_hit = m_batch.time_budget_s > 0.0 && t_match >= m_batch.time_budget_s;
    if (!m_batch.dump_dir.empty()) {
        // 精化前的关键帧 (位姿 + 近距 2D 点), 供离线评估/复算; 写失败只记日志
        try {
            const std::string path = m_batch.dump_dir + "/batch_keyframes.bin";
            std::ofstream f(path, std::ios::binary);
            if (!f) throw std::runtime_error("cannot open " + path);
            int32_t n = static_cast<int32_t>(kfs.size());
            f.write(reinterpret_cast<char*>(&n), 4);
            for (size_t q = 0; q < kfs.size(); ++q) {
                int32_t id = static_cast<int32_t>(q + 1), m = static_cast<int32_t>(kfs[q].fine.x.size());
                double p[3] = {kfs[q].x, kfs[q].y, kfs[q].yaw};
                f.write(reinterpret_cast<char*>(&id), 4); f.write(reinterpret_cast<char*>(p), 24); f.write(reinterpret_cast<char*>(&m), 4);
                for (int j = 0; j < m; ++j) { float v[3] = {kfs[q].fine.x[j], kfs[q].fine.y[j], 0.0f}; f.write(reinterpret_cast<char*>(v), 12); }
            }
            std::cout << "[ScanContextLC] batch refine: dumped pre-refine keyframes to " << path << std::endl;
        } catch (const std::exception& e) {
            std::cout << "[ScanContextLC] batch refine: keyframe dump failed: " << e.what() << std::endl;
        }
    }
    std::vector<BatchLoop> loops;
    size_t stats[4], demoted = 0, n_far = 0;
    BatchLoopRefine::buildLoops(kfs, m_batch, recs, loops, stats, &demoted, &n_far);
    std::cout << "[ScanContextLC] batch refine: " << kfs.size() << " keyframes, " << n_done << "/"
              << recs.size() << " pairs matched in " << t_match << " s"
              << (budget_hit ? " (time budget hit)" : "") << "; loops " << loops.size() << " (near "
              << loops.size() - n_far << ": match failed " << stats[0] << ", inlier " << stats[1]
              << ", ambiguous " << stats[2] << ", unobservable " << stats[3]
              << "; longitudinal demoted " << demoted << "; far " << n_far << ")" << std::endl;
    if (loops.empty()) return out;
    std::vector<double> poses;
    bool sane = true;
    const std::string log = BatchLoopRefine::solve(kfs, m_batch, loops, poses, &sane);
    std::cout << "[ScanContextLC] batch solve:\n" << log << std::flush;
    if (!sane) {
        std::cout << "[ScanContextLC] batch refine REJECTED: refined trajectory strains the odometry "
                     "(divergent keyframes or inconsistent loops); keep the online result" << std::endl;
        return out;
    }
    // 安全网: 同一批回访对, 精化后对齐的对数不能比精化前少 (精化的全部意义就是让回访对对齐;
    // 位姿图自洽不等于地图正确, 这里直接用点云复核一遍).
    {
        std::vector<double> pre_poses(3 * kfs.size());
        for (size_t q = 0; q < kfs.size(); ++q) { pre_poses[3 * q] = kfs[q].x; pre_poses[3 * q + 1] = kfs[q].y; pre_poses[3 * q + 2] = kfs[q].yaw; }
        const size_t n_pre = BatchLoopRefine::alignedPairCount(kfs, m_batch, recs, pre_poses);
        const size_t n_post = BatchLoopRefine::alignedPairCount(kfs, m_batch, recs, poses);
        const size_t tol = std::max<size_t>(2, n_pre / 100);
        std::cout << "[ScanContextLC] batch refine: aligned revisit pairs " << n_pre << " -> " << n_post
                  << " (of " << recs.size() << " pairs)" << std::endl;
        if (n_post + tol < n_pre) {
            std::cout << "[ScanContextLC] batch refine REJECTED: fewer aligned revisit pairs after refinement; "
                         "keep the online result" << std::endl;
            return out;
        }
    }
    for (const BatchLoop& l : loops) {
        if (!l.active) continue;
        // 与在线 makeConstraint 相同的协方差口径 (日志/残留检查的量级参考)
        out.push_back(assembleConstraint(m_keyframes[idx_map[l.j]], m_keyframes[idx_map[l.i]],
                                         l.tx, l.ty, l.tyaw,
                                         l.w_xx, l.w_xy, l.w_yy, l.w_yaw, l.m));
    }
    std::cout << "[ScanContextLC] batch refine: " << out.size() << " consistent loops (of "
              << loops.size() << "), elapsed "
              << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s"
              << std::endl;
    return out;
}

std::vector<Constraint> ScanContextLoopClosure::detectConstraints(bool& any) {
    std::lock_guard<std::mutex> lock(m_mutex);
    any = false;
    std::vector<Constraint> out;
    if (m_keyframes.size() < 2 || m_keyframes.back().is_prior) return out;

    const size_t latest_idx = m_keyframes.size() - 1;
    const auto& latest = m_keyframes[latest_idx];
    if (!latest.has_descriptor || latest.pts_fine.x.size() < 30) return out;
    const size_t gap = static_cast<size_t>(std::max(1, m_min_keyframe_gap));

    // === 1. 候选: 位姿附近全部历史帧 (空间) + RingKey 外观 top-N
    struct Candidate { size_t idx; double rk_dist; double pose_dist; bool spatial; };
    std::vector<Candidate> cands;
    cands.reserve(latest_idx);
    for (size_t i = 0; i < latest_idx; ++i) {
        // 旧图与当前会话没有时间邻接关系。会话内包含恰好达到最小间隔的帧。
        if (!m_keyframes[i].is_prior && latest_idx - i < gap) continue;
        if (!m_keyframes[i].has_descriptor || m_keyframes[i].pts_fine.x.size() < 30) continue;
        // 2026-12-18: 回环匹配只在水平面 (x/y/yaw) 上做, 距离门也必须只看 XY.
        // 原来用 3D norm 把 z 漂移算进去: 手持长包前端 z 漂了 -10m 后,
        // 终点回访起点时空间候选和 odom 门 (10m) 会把起点帧全部过滤掉,
        // 导致同一段底部走廊/弯道两次经过始终无法闭合 (双层墙).
        const double pd = std::hypot(m_keyframes[i].pose.trans.x() - latest.pose.trans.x(),
                                     m_keyframes[i].pose.trans.y() - latest.pose.trans.y());
        // 不让已知越界的外观候选挤占有限的匹配名额。
        if (!std::isfinite(pd) || (m_odom_gate_m > 0.0 && pd > m_odom_gate_m)) {
            ++m_gate_skipped;
            continue;
        }
        cands.push_back({i, 0.0, pd, m_spatial_loop_radius_m > 0.0 && pd <= m_spatial_loop_radius_m});
    }
    if (cands.empty()) {
        std::cout << "[ScanContextLC] No candidates" << std::endl;
        return out;
    }

    std::vector<Candidate> selected;
    {
        std::vector<Candidate> near;
        for (const auto& c : cands) if (c.spatial) near.push_back(c);
        const size_t n_near = std::min(near.size(), static_cast<size_t>(std::max(0, m_max_spatial_candidates)));
        std::partial_sort(near.begin(), near.begin() + n_near, near.end(),
                          [](const Candidate& a, const Candidate& b) {
            return a.pose_dist != b.pose_dist ? a.pose_dist < b.pose_dist : a.idx < b.idx;
        });
        selected.assign(near.begin(), near.begin() + n_near);
    }
    {
        for (auto& c : cands) c.rk_dist = ScanContext::ringKeyDistance(m_keyframes[c.idx].desc.ring_key, latest.desc.ring_key);
        size_t num = std::max(1, static_cast<int>(cands.size() * m_candidate_ratio));
        num = std::min(num, cands.size());
        if (m_max_candidates > 0) num = std::min(num, static_cast<size_t>(m_max_candidates));
        std::partial_sort(cands.begin(), cands.begin() + num, cands.end(), [](const Candidate& a, const Candidate& b) {
            if (a.rk_dist != b.rk_dist) return a.rk_dist < b.rk_dist;
            return a.idx < b.idx;
        });
        for (size_t i = 0; i < num; ++i) {
            bool present = false;
            for (const auto& s : selected) if (s.idx == cands[i].idx) { present = true; break; }
            if (!present) selected.push_back(cands[i]);
        }
    }

    // === 2. 逐候选 2D 近距匹配 (以里程计先验为中心做全局搜索)
    ScanMatcher2D::Points lf, lc;
    buildSubmap2D(latest_idx, m_submap_half_window, lf, lc);
    if (lf.x.size() < 30 || lc.x.size() < 10) return out;

    std::vector<CandidateMatch> results;
    results.reserve(selected.size());
    int n_spatial = 0;
    for (const auto& s : selected) if (s.spatial) ++n_spatial;
    std::cout << "[ScanContextLC] " << cands.size() << " candidates, check " << selected.size()
              << " (spatial=" << n_spatial << ", appearance=" << (selected.size() - n_spatial) << ")" << std::endl;

    const auto& L = m_keyframes[latest_idx];
    auto loop_key = [](size_t cand, size_t latest) -> uint64_t {
        return (static_cast<uint64_t>(cand) << 32) | static_cast<uint32_t>(latest);
    };
    for (const auto& s : selected) {
        if (m_detected_loop_keys.count(loop_key(s.idx, latest_idx))) continue;
        const auto& C = m_keyframes[s.idx];
        double desc_d = 0.0;
        if (!s.spatial) {
            desc_d = ScanContext::distance(C.desc, L.desc, nullptr);
            if (desc_d >= m_dist_thresh) continue;
        }

        ScanMatcher2D::Points cf, cc;
        buildSubmap2D(s.idx, m_submap_half_window, cf, cc);
        if (cf.x.size() < 30) continue;
        // 里程计给出的相对位姿 (2D, 候选水平机体系): 全局搜索以它为中心
        const double dx = L.pose.trans.x() - C.pose.trans.x();
        const double dy = L.pose.trans.y() - C.pose.trans.y();
        const double cc_ = std::cos(C.yaw), sc_ = std::sin(C.yaw);
        const double ox = cc_ * dx + sc_ * dy, oy = -sc_ * dx + cc_ * dy;
        const double oth = wrapPi(L.yaw - C.yaw);

        CandidateMatch cm;
        cm.idx = s.idx;
        cm.m = m_matcher.match(lf, lc, cf, ox, oy, oth);
        if (!cm.m.ok) continue;
        cm.corr_t = std::hypot(cm.m.tx - ox, cm.m.ty - oy);
        cm.corr_yaw = wrapPi(cm.m.yaw - oth);
        cm.score = std::min(cm.m.inlier_fwd, cm.m.inlier_rev);
        // 可观测性 (tgt 系): 匹配器已给出 tight 轴 (平移最可观测方向) 与各方向下降量
        cm.yaw_obs = cm.m.yaw_sharp >= m_match_obs_min_drop;
        cm.tight_axis = cm.m.tight_axis;
        cm.tr_tight_obs = cm.m.tight_drop >= m_match_obs_min_drop;
        // loose 轴可观测还要求米级尺度上有结构 (见 makeConstraint)
        cm.tr_loose_obs = looseObservable(cm.m);
        cm.loose_soft = !cm.tr_loose_obs && cm.m.loose_far <= m_match_loose_far_max;
        // 按该候选修正后的最新帧位姿 (世界系): 用于候选间一致性
        cm.cx = C.pose.trans.x() + std::cos(C.yaw) * cm.m.tx - std::sin(C.yaw) * cm.m.ty;
        cm.cy = C.pose.trans.y() + std::sin(C.yaw) * cm.m.tx + std::cos(C.yaw) * cm.m.ty;
        cm.cyaw = C.yaw + cm.m.yaw;
        // 接受: 双向内点率 + 至少一个方向可观测 + 在可观测方向上没有多解
        cm.passed = cm.m.inlier_fwd >= m_match_inlier_min && cm.m.inlier_rev >= m_match_inlier_rev_min &&
                    (cm.yaw_obs || cm.tr_tight_obs) && !cm.m.ambiguous;
        std::cout << "[ScanContextLC]   match kf_" << s.idx << " <-> kf_" << latest_idx
                  << (s.spatial ? " [spatial]" : " [appearance]") << " gap=" << s.pose_dist
                  << "m inlier=" << cm.m.inlier_fwd << "/" << cm.m.inlier_rev
                  << " rmse=" << cm.m.rmse << " obs(yaw/t/l)=" << cm.m.yaw_sharp << "/"
                  << cm.m.tight_drop << "/" << cm.m.loose_drop << " loose_far=" << cm.m.loose_far
                  << " corr=" << cm.corr_t << "m/" << cm.corr_yaw * 180.0 / M_PI << "deg"
                  << " implied=(" << cm.cx << "," << cm.cy << "," << cm.cyaw * 180.0 / M_PI << ") axes=("
                  << cm.tight_axis * 180.0 / M_PI << "deg," << (cm.tr_tight_obs ? 'T' : 't') << (cm.tr_loose_obs ? 'L' : 'l')
                  << (cm.yaw_obs ? 'Y' : 'y') << ")"
                  << (cm.m.ambiguous ? " AMBIGUOUS" : "") << (cm.passed ? " PASS" : " reject") << std::endl;
        results.push_back(cm);
    }

    // === 3. 候选间一致性: 同一回访的相邻候选必须在**可观测方向**上给出同一个修正量
    //   (不可观测方向, 如沿走廊滑动, 各候选可以不同 —— 约束里本来就不约束它)
    std::vector<size_t> passed;
    for (size_t i = 0; i < results.size(); ++i) if (results[i].passed) passed.push_back(i);
    if (passed.empty()) return out;

    const double tol_m = m_match_seq_consist_m;
    const double tol_deg = m_match_seq_consist_deg;

    // 互相隔开的候选数: 相邻候选的子图大部分重合, 不算独立证据
    auto spaced_count = [&](std::vector<size_t> set, int cap) {
        std::sort(set.begin(), set.end(), [&](size_t a, size_t b) { return results[a].score > results[b].score; });
        std::vector<size_t> chosen;
        for (const size_t j : set) {
            if (cap > 0 && static_cast<int>(chosen.size()) >= cap) break;
            bool far_enough = true;
            for (const size_t c : chosen)
                if (std::max(results[c].idx, results[j].idx) - std::min(results[c].idx, results[j].idx) <
                    static_cast<size_t>(m_loop_min_index_gap)) { far_enough = false; break; }
            if (!far_enough) continue;
            chosen.push_back(j);
        }
        return chosen;
    };
    auto world_axis = [&](const CandidateMatch& r, double& ux, double& uy) {
        const double phi = m_keyframes[r.idx].yaw + r.tight_axis;
        ux = std::cos(phi); uy = std::sin(phi);
    };
    // 与 r 在指定轴上一致的候选集合 (axis 0 = tight 轴, 1 = loose 轴).
    // 两个候选在"双方都可观测"的方向上都必须一致; 统计 loose 轴的证据时, 只计入 loose 轴
    // 自己也可观测的候选 —— 不可观测的候选在这个方向上"一致"只是因为没有信息, 不算证据.
    // (实测: 走廊里 loose 轴不可观测的那个候选与所有候选都"一致", 把一组纵向修正量各差 1m 的
    //   错误解算成了 3 个独立证据.)
    auto consistent_set = [&](size_t r_i, int axis) {
        const CandidateMatch& r = results[r_i];
        std::vector<size_t> set;
        double ux, uy; world_axis(r, ux, uy);
        for (const size_t j : passed) {
            const CandidateMatch& b = results[j];
            const double ex = b.cx - r.cx, ey = b.cy - r.cy;
            const double d_t = std::fabs(ex * ux + ey * uy);
            const double d_l = std::fabs(-ex * uy + ey * ux);
            bool ok = true;
            if (axis == 1 && !(r.tr_loose_obs && b.tr_loose_obs) && j != r_i) ok = false;
            if (ok && r.tr_tight_obs && d_t > tol_m) ok = false;
            if (ok && axis == 1 && d_l > tol_m) ok = false;
            if (ok && b.tr_tight_obs) {
                double vx, vy; world_axis(b, vx, vy);
                if (std::fabs(ex * vx + ey * vy) > tol_m) ok = false;
            }
            if (ok && r.yaw_obs && b.yaw_obs &&
                std::fabs(wrapPi(b.cyaw - r.cyaw)) * 180.0 / M_PI > tol_deg) ok = false;
            if (ok) set.push_back(j);
        }
        return set;
    };
    std::vector<int> n_tight(results.size(), 0), n_loose(results.size(), 0);
    size_t best_i = 0; int best_n = -1;
    for (const size_t i : passed) {
        n_tight[i] = static_cast<int>(spaced_count(consistent_set(i, 0), 0).size());
        n_loose[i] = static_cast<int>(spaced_count(consistent_set(i, 1), 0).size());
        if (n_tight[i] > best_n || (n_tight[i] == best_n && results[i].score > results[best_i].score)) {
            best_n = n_tight[i]; best_i = i;
        }
    }
    std::vector<size_t> best_cluster = consistent_set(best_i, 0);   // 横向一致的一组 (按分数排序)

    // 该回访的修正量 (取簇内中位数)
    std::vector<double> cxs, cys, cys2, cts, cys3;
    for (const size_t j : best_cluster) {
        cxs.push_back(results[j].cx); cys.push_back(results[j].cy);
        cys2.push_back(results[j].cyaw); cts.push_back(results[j].corr_t);
        cys3.push_back(std::fabs(results[j].corr_yaw));
    }
    std::sort(cts.begin(), cts.end()); std::sort(cys3.begin(), cys3.end());
    const double corr_t = cts[cts.size() / 2];
    const double corr_yaw_deg = cys3[cys3.size() / 2] * 180.0 / M_PI;
    (void)cxs; (void)cys; (void)cys2;
    // 代表候选 (簇内分数最高): 修正变换 (世界系) x -> Rz(dth)(x - c) + c + d, c = 最新帧位置
    const CandidateMatch& r0 = results[best_i];
    const double Lx = L.pose.trans.x(), Ly = L.pose.trans.y();
    PendingCorr cur;
    cur.cx = Lx; cur.cy = Ly;
    cur.dx = r0.cx - Lx; cur.dy = r0.cy - Ly;
    cur.dth = wrapPi(r0.cyaw - L.yaw);
    cur.latest_idx = latest_idx;
    cur.ref_idx = latest_idx;
    cur.cand_idx = r0.idx;

    // 之前检测积累的证据 (窗口不重叠的检测才算独立): 同一修正变换 => 独立证据 +1
    int pending_ev = 0;
    std::vector<size_t> matched_pending;
    for (size_t p = 0; p < m_pending.size(); ++p) {
        PendingCorr& pe = m_pending[p];
        if (latest_idx < pe.latest_idx + static_cast<size_t>(m_loop_min_index_gap) ||
            latest_idx > pe.latest_idx + static_cast<size_t>(m_pending_max_age)) continue;
        // 把之前检测的修正变换外推到当前位置
        const double ex = cur.cx - pe.cx, ey = cur.cy - pe.cy;
        const double cp = std::cos(pe.dth), sp = std::sin(pe.dth);
        const double pred_x = pe.dx + (cp * ex - sp * ey - ex);
        const double pred_y = pe.dy + (sp * ex + cp * ey - ey);
        if (std::hypot(cur.dx - pred_x, cur.dy - pred_y) <= 1.5 * tol_m &&
            std::fabs(wrapPi(cur.dth - pe.dth)) * 180.0 / M_PI <= 1.5 * tol_deg) {
            matched_pending.push_back(p);
            pending_ev = std::max(pending_ev, pe.evidence);
        }
    }
    const int ev_t = n_tight[best_i] + pending_ev;
    const int ev_l = n_loose[best_i] + pending_ev;
    // 代表候选在两轴上的修正量 (候选水平机体系)
    double ux0, uy0; world_axis(r0, ux0, uy0);
    {
        const auto& C0 = m_keyframes[r0.idx];
        const double ddx = L.pose.trans.x() - C0.pose.trans.x();
        const double ddy = L.pose.trans.y() - C0.pose.trans.y();
        const double cc0 = std::cos(C0.yaw), sc0 = std::sin(C0.yaw);
        const double ox = cc0 * ddx + sc0 * ddy, oy = -sc0 * ddx + cc0 * ddy;
        const double mx = r0.cx - C0.pose.trans.x(), my = r0.cy - C0.pose.trans.y();   // 最新帧修正后在候选世界系
        const double wx = cc0 * mx + sc0 * my, wy = -sc0 * mx + cc0 * my;               // 转回候选水平系
        const double c_t = (wx - ox) * std::cos(r0.tight_axis) + (wy - oy) * std::sin(r0.tight_axis);
        const double c_l = -(wx - ox) * std::sin(r0.tight_axis) + (wy - oy) * std::cos(r0.tight_axis);
        const bool large = corr_t >= m_match_large_trans_m || corr_yaw_deg >= m_match_large_yaw_deg;
        const int need = large ? m_match_large_min_consist : m_match_min_consist;
        // 每个可观测方向各自要求足够证据 (修正量 < 0.3m 的方向不需要)
        auto axis_ok = [&](double drop, double comp, int ev) {
            if (drop < m_match_obs_min_drop) return true;
            if (std::fabs(comp) <= 0.3) return true;
            return ev >= need;
        };
        // loose 轴在米级尺度上没有结构 (loose_far 大) 时视为不可观测: 修正量会被置 0, 不需要证据
        const double loose_drop_eff = looseObservable(r0.m) ? r0.m.loose_drop : 0.0;
        bool accept = axis_ok(r0.m.tight_drop, c_t, ev_t) && axis_ok(loose_drop_eff, c_l, ev_l);
        if (accept && r0.yaw_obs && corr_yaw_deg >= 1.0 && ev_t < need) accept = false;
        if (!accept && ev_t <= 1 && ev_l <= 1) {
            // 只有一个独立证据: 只接受"小修正 + 强匹配"; 更大的修正等后续检测佐证
            accept = corr_t <= 0.5 && corr_yaw_deg <= 2.0 && r0.score >= 0.70;
        }
        if (!accept) {
            for (const size_t p : matched_pending) m_pending[p].evidence = 0;   // 已并入新条目
            cur.evidence = std::max(ev_t, 1);
            m_pending.push_back(cur);
            std::vector<PendingCorr> keep;
            for (const auto& pe : m_pending)
                if (pe.evidence > 0 && pe.latest_idx + static_cast<size_t>(m_pending_max_age) > latest_idx) keep.push_back(pe);
            m_pending.swap(keep);
            std::cout << "[ScanContextLC] defer loop: corr=" << corr_t << "m/" << corr_yaw_deg
                      << "deg (tight/loose " << c_t << "/" << c_l << "m) evidence t/l=" << ev_t << "/" << ev_l
                      << " (+" << pending_ev << " earlier, need " << need << ")" << std::endl;
            return out;
        }
    }
    for (const size_t p : matched_pending) m_pending[p].evidence = 0;
    {
        std::vector<PendingCorr> keep;
        for (const auto& pe : m_pending)
            if (pe.evidence > 0 && pe.latest_idx + static_cast<size_t>(m_pending_max_age) > latest_idx) keep.push_back(pe);
        m_pending.swap(keep);
    }
    // === 4. 在一致簇里挑若干个互相隔开的候选建约束
    std::vector<size_t> chosen = spaced_count(best_cluster, m_max_loops_per_detect);

    const auto& Lr = m_keyframes[latest_idx];
    for (const size_t j : chosen) {
        const auto& r = results[j];
        if (m_used_loop_candidates.count(r.idx)) continue;   // 同一旧帧只建一次回环, 避免重复约束
        const auto& C = m_keyframes[r.idx];
        const double consist_ratio = std::max(
            r.corr_t / std::max(1e-6, m_max_consistency_trans_m),
            std::fabs(r.corr_yaw) * 180.0 / M_PI / std::max(1e-6, m_max_consistency_rot_deg));
        if (consist_ratio > 2.5) {
            std::cout << "[ScanContextLC] reject gross inconsistent loop: kf_" << r.idx << " <-> kf_"
                      << latest_idx << " odom_delta=" << r.corr_t << "m/" << r.corr_yaw * 180.0 / M_PI
                      << "deg ratio=" << consist_ratio << std::endl;
            continue;
        }
        // 相对位姿平移的幅度门控 (几十米不可能是同一地点). 注意不能限制相对 yaw:
        // 两趟航向可以差 180° (掉头重走), 这是正常回环; 真正该限的是上面的修正量.
        if (std::hypot(r.m.tx, r.m.ty) > m_max_relative_trans_m) {
            std::cout << "[ScanContextLC] reject relative loop: kf_" << r.idx << " <-> kf_" << latest_idx
                      << " d_trans=" << std::hypot(r.m.tx, r.m.ty) << "m" << std::endl;
            continue;
        }
        // 与代表候选逐轴比对: 不一致的轴上不采信该候选 (用里程计), 也不计证据.
        // 同一次检测里横向一致的一组候选, 纵向修正量仍可能各差 1~2m; 之前把代表候选的证据
        // 记到了每个成员头上, 把互相矛盾的解一起送进后端, 触发几十米的事务回滚.
        const double exj = r.cx - r0.cx, eyj = r.cy - r0.cy;
        const bool agree_t = std::fabs(exj * ux0 + eyj * uy0) <= m_match_seq_consist_m;
        const bool agree_l = std::fabs(-exj * uy0 + eyj * ux0) <= m_match_seq_consist_m;
        const bool agree_yaw =
            std::fabs(wrapPi(r.cyaw - r0.cyaw)) * 180.0 / M_PI <= m_match_seq_consist_deg;
        const int ev_t = agree_t ? n_tight[best_i] + pending_ev : 0;
        const int ev_l = agree_l ? n_loose[best_i] + pending_ev : 0;
        Constraint c = makeConstraint(C, Lr, r, consist_ratio, ev_t, ev_l, agree_yaw);
        out.push_back(c);
        m_detected_loop_keys.insert(loop_key(r.idx, latest_idx));
        m_used_loop_candidates.insert(r.idx);
        std::cout << "[ScanContextLC] Loop detected: kf_" << r.idx << " <-> kf_" << latest_idx
                  << " (inlier=" << r.m.inlier_fwd << "/" << r.m.inlier_rev
                  << ", rmse=" << r.m.rmse << ", obs=" << r.m.yaw_sharp << "/"
                  << r.m.tight_drop << "/" << r.m.loose_drop << " loose_far=" << r.m.loose_far
                  << ", corr=" << r.corr_t << "m/" << r.corr_yaw * 180.0 / M_PI << "deg"
                  << ", evidence t/l=" << ev_t << "/" << ev_l
                  << " (+" << pending_ev << " earlier)"
                  << ", agree t/l/yaw=" << agree_t << agree_l << agree_yaw
                  << ", cov=" << c.cov << ")" << std::endl;
    }
    any = !out.empty();
    return out;
}

bool ScanContextLoopClosure::detect(PoseStamped& relative_pose, double& cov,
                                     std::string& matched_kf_id) {
    bool any = false;
    std::vector<Constraint> cs = detectConstraints(any);
    if (!any || cs.empty()) return false;
    relative_pose = cs.front().relative_pose;
    cov = cs.front().cov;
    matched_kf_id = cs.front().from_kf;
    return true;
}

bool ScanContextLoopClosure::saveDatabase(const std::string& path) {
    std::lock_guard<std::mutex> lock(m_mutex);
    std::vector<ScanContextDatabaseEntry> db;
    db.reserve(m_keyframes.size());
    for (const auto& rec : m_keyframes) {
        if (!rec.has_descriptor || rec.is_prior) continue;
        ScanContextDatabaseEntry e;
        e.id = rec.id;
        e.rot = rec.pose.rot;
        e.trans = rec.pose.trans;
        e.desc = rec.desc;
        db.push_back(std::move(e));
    }
    bool ok = saveScanContextDatabase(path, db);
    if (ok) {
        std::cout << "[ScanContextLC] Saved database: " << db.size()
                  << " keyframes -> " << path << std::endl;
    }
    return ok;
}

void ScanContextLoopClosure::updatePoses(const std::vector<PoseStamped>& corrected)
{
    if (corrected.empty()) return;
    std::lock_guard<std::mutex> lk(m_mutex);
    // 跨检测证据里存的是世界系修正变换: 先记下锚定参考帧回写前的位姿, 回写后重新锚定
    std::vector<PoseStamped> old_l, old_c;
    for (const auto& pe : m_pending) {
        old_l.push_back(pe.ref_idx < m_keyframes.size() ? m_keyframes[pe.ref_idx].pose : PoseStamped());
        old_c.push_back(pe.cand_idx < m_keyframes.size() ? m_keyframes[pe.cand_idx].pose : PoseStamped());
    }
    // 按时间戳逐帧回填, 不能因为 corrected 里有当前回环库还没有的帧就整批放弃:
    // 后端队列和回环队列是异步的, optimize 时回环库可能落后/领先若干帧;
    // 以前一旦遇到未命中就 return, 会导致旧帧位姿不更新, 与已重建的地图/anchor 不同系.
    KeyframeCorrections index(corrected);
    size_t matched = 0;
    for (auto& rec : m_keyframes) {
        if (rec.is_prior) continue;
        if (const auto* pose = index.take(rec.pose.time)) {
            if (!pose->trans.allFinite() || !pose->rot.allFinite()) continue;
            const double stamp = rec.pose.time;
            rec.pose = *pose;
            rec.pose.time = stamp;
            rec.yaw = planarYaw(rec.pose.rot);
            ++matched;
        }
    }
    if (matched == 0) return;

    // 重新锚定: 优化把最新帧一侧 (B) 移了 M_B, 候选一侧 (A) 移了 M_A, 剩余修正 G_new = M_A ∘ G ∘ M_B^-1
    for (size_t p = 0; p < m_pending.size(); ++p) {
        PendingCorr& pe = m_pending[p];
        if (pe.evidence <= 0) continue;
        if (pe.ref_idx >= m_keyframes.size() || pe.cand_idx >= m_keyframes.size()) { pe.evidence = 0; continue; }
        const PoseStamped& nl = m_keyframes[pe.ref_idx].pose;
        const PoseStamped& nc = m_keyframes[pe.cand_idx].pose;
        const PoseStamped& ol = old_l[p];
        const PoseStamped& oc = old_c[p];
        const double psi_b = wrapPi(planarYaw(nl.rot) - planarYaw(ol.rot));
        const double psi_a = wrapPi(planarYaw(nc.rot) - planarYaw(oc.rot));
        if (std::fabs(psi_b) < 1e-9 && std::fabs(psi_a) < 1e-9 &&
            (nl.trans - ol.trans).head<2>().norm() < 1e-9 && (nc.trans - oc.trans).head<2>().norm() < 1e-9) continue;
        auto apply = [](double psi, const Eigen::Vector3d& t_old, const Eigen::Vector3d& t_new, double x, double y,
                        double& ox, double& oy) {
            const double c = std::cos(psi), s = std::sin(psi);
            const double rx = x - t_old.x(), ry = y - t_old.y();
            ox = c * rx - s * ry + t_new.x();
            oy = s * rx + c * ry + t_new.y();
        };
        double cnx, cny, gnx, gny;
        apply(psi_b, ol.trans, nl.trans, pe.cx, pe.cy, cnx, cny);                       // c_new = M_B(c)
        apply(psi_a, oc.trans, nc.trans, pe.cx + pe.dx, pe.cy + pe.dy, gnx, gny);       // g_new = M_A(G(c))
        pe.dx = gnx - cnx; pe.dy = gny - cny;
        pe.cx = cnx; pe.cy = cny;
        pe.dth = wrapPi(pe.dth + psi_a - psi_b);
    }
}

bool ScanContextLoopClosure::getKeyframes(std::vector<KeyFrame>& out) {
    std::lock_guard<std::mutex> lock(m_mutex);
    out.clear();
    out.reserve(m_keyframes.size());
    for (const auto& rec : m_keyframes) {
        if (rec.is_prior) continue;   // 旧图先验只用于回环, 不作为本会话关键帧导出
        KeyFrame kf;
        kf.id = rec.id;
        kf.pose = rec.pose;
        kf.cloud = rec.cloud;
        kf.timestamp = rec.pose.time > 0
            ? static_cast<int64_t>(rec.pose.time * 1e6) : 0;
        out.push_back(std::move(kf));
    }
    return !out.empty();
}

} // namespace rosiwit_slam
