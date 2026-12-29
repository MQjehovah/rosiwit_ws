#include "algorithms/ceres_backend/ceres_backend.h"
#include <iostream>
#include <fstream>
#include <array>

#ifndef YAML_CPP_DISABLED
#include <yaml-cpp/yaml.h>
#endif

namespace rosiwit_slam {

/// 轮速相对位姿因子: 只约束 Δx, Δy, Δyaw (轮速里程计无 z/roll/pitch 信息).
// 绝对 x/y(/yaw) 先验: sigma_yaw<=0 时退化为纯 x/y, 与 z/roll/pitch 完全解耦.
struct AbsoluteXYError {
    AbsoluteXYError(double x, double y, double sigma_xy, double yaw, double sigma_yaw)
        : x_(x), y_(y), s_(1.0 / std::max(1e-6, sigma_xy)),
          yaw_(yaw), sy_(sigma_yaw > 0.0 ? 1.0 / sigma_yaw : 0.0) {}
    template <typename T>
    bool operator()(const T* const t, const T* const q, T* residual) const {
        residual[0] = (t[0] - T(x_)) * T(s_);
        residual[1] = (t[1] - T(y_)) * T(s_);
        // 本工程四元数块顺序为 (w,x,y,z)
        const T psi = ceres::atan2(T(2.0) * (q[0] * q[3] + q[1] * q[2]),
                                   T(1.0) - T(2.0) * (q[2] * q[2] + q[3] * q[3]));
        T d = psi - T(yaw_);
        while (d > T(M_PI)) d -= T(2.0 * M_PI);
        while (d < -T(M_PI)) d += T(2.0 * M_PI);
        residual[2] = d * T(sy_);
        return true;
    }
    double x_, y_, s_, yaw_, sy_;
};

struct RelativePose2DError {
    RelativePose2DError(double dx, double dy, double dyaw,
                        double sigma_xy, double sigma_yaw)
        : dx_(dx), dy_(dy), dyaw_(dyaw),
          inv_xy_(1.0 / std::max(sigma_xy, 0.05)),
          inv_yaw_(1.0 / std::max(sigma_yaw, 0.02)) {}

    template<typename T>
    bool operator()(const T* const from_t, const T* const from_r,
                    const T* const to_t, const T* const to_r,
                    T* residuals) const {
        T diff_t[3] = { to_t[0] - from_t[0], to_t[1] - from_t[1], to_t[2] - from_t[2] };
        T from_r_inv[4] = { from_r[0], -from_r[1], -from_r[2], -from_r[3] };
        T rotated_t[3];
        ceres::UnitQuaternionRotatePoint(from_r_inv, diff_t, rotated_t);

        // yaw 差: q_rel = from_r^-1 * to_r, 取其绕 z 的分量
        T rel_R[4];
        ceres::QuaternionProduct(from_r_inv, to_r, rel_R);
        T dyaw = T(2.0) * ceres::atan2(rel_R[3], rel_R[0]);   // z 分量角度
        // 归一化到 (-pi, pi]
        T two_pi = T(2.0 * M_PI);
        T d = dyaw - T(dyaw_);
        d = d - two_pi * ceres::floor((d + T(M_PI)) / two_pi);

        residuals[0] = (rotated_t[0] - T(dx_)) * T(inv_xy_);
        residuals[1] = (rotated_t[1] - T(dy_)) * T(inv_xy_);
        residuals[2] = d * T(inv_yaw_);
        return true;
    }

    double dx_, dy_, dyaw_, inv_xy_, inv_yaw_;
};


struct RelativePoseError {
    RelativePoseError(const Eigen::Vector3d& t_rel, const Eigen::Quaterniond& q_rel,
                      double rot_scale = 1.0, double trans_scale = 1.0)
        : t_rel_(t_rel), q_rel_(q_rel), rot_scale_(rot_scale), trans_scale_(trans_scale) {}

    template<typename T>
    bool operator()(const T* const from_t, const T* const from_r,
                    const T* const to_t, const T* const to_r,
                    T* residuals) const {
        // 约定: relative_pose = T_from_to, 即"to 在 from 系里的位姿"
        //   t_rel = R_from^{-1} (t_to - t_from)
        //   q_rel = R_from^{-1} * R_to
        // (与 VisualConstraintSource / ScanContextLoopClosure 的构造保持一致)
        //
        // ⚠ 历史 bug: 这里原本写成 R_from*(t_to-t_from) 与 R_to*R_from^{-1},
        //   即平移用了正向旋转、旋转用了世界系顺序 —— 与测量值约定不一致, 残差永远消不掉,
        //   优化器只能给出几十米/上百度级的解。实机表现: 后端每次"修正"都是
        //   d_trans=40m d_rot=150deg (被薄层的兜底逻辑全部拒绝), 地图实际拿不到任何回环修正。
        T diff_t[3] = { to_t[0] - from_t[0], to_t[1] - from_t[1], to_t[2] - from_t[2] };
        T from_r_inv[4] = { from_r[0], -from_r[1], -from_r[2], -from_r[3] };
        T rotated_t[3];
        ceres::UnitQuaternionRotatePoint(from_r_inv, diff_t, rotated_t);

        T rel_R[4];
        ceres::QuaternionProduct(from_r_inv, to_r, rel_R);

        T measured_R[4] = {T(q_rel_.w()), T(q_rel_.x()), T(q_rel_.y()), T(q_rel_.z())};
        T measured_inv[4] = {measured_R[0], -measured_R[1], -measured_R[2], -measured_R[3]};
        T error_R[4];
        ceres::QuaternionProduct(rel_R, measured_inv, error_R);

        T q_delta[3];
        ceres::QuaternionToAngleAxis(error_R, q_delta);

        residuals[0] = (rotated_t[0] - T(t_rel_[0])) * T(trans_scale_);
        residuals[1] = (rotated_t[1] - T(t_rel_[1])) * T(trans_scale_);
        residuals[2] = (rotated_t[2] - T(t_rel_[2])) * T(trans_scale_);
        residuals[3] = q_delta[0] * T(rot_scale_);
        residuals[4] = q_delta[1] * T(rot_scale_);
        residuals[5] = q_delta[2] * T(rot_scale_);

        return true;
    }

    Eigen::Vector3d t_rel_;
    Eigen::Quaterniond q_rel_;
    double rot_scale_ = 1.0;
    double trans_scale_ = 1.0;
};

// 2D 加权相对位姿因子 (水平 from 系): 只约束 (x, y) + yaw, 按信息矩阵加权.
// 用于"只有部分方向可观测"的回环: 长走廊里沿走廊方向不可观测, 给它一个各向同性的
// 约束等于凭空捏造沿走廊的位置, 会把整条走廊拉错; 这里不可观测方向的权重接近 0.
struct RelativePose2DWeightedError {
    RelativePose2DWeightedError(double mx, double my, double myaw,
                                double wxx, double wxy, double wyy, double wyaw)
        : mx_(mx), my_(my), myaw_(myaw),
          wxx_(wxx), wxy_(wxy), wyy_(wyy), wyaw_(wyaw) {}

    // 本工程四元数块顺序为 (w,x,y,z); yaw 用 ZYX 欧拉角
    template <typename T>
    static T yawOf(const T* const q) {
        return ceres::atan2(T(2.0) * (q[0] * q[3] + q[1] * q[2]),
                            T(1.0) - T(2.0) * (q[2] * q[2] + q[3] * q[3]));
    }

    template <typename T>
    bool operator()(const T* const from_t, const T* const from_r,
                    const T* const to_t, const T* const to_r,
                    T* residuals) const {
        const T psi = yawOf(from_r);
        const T d0 = to_t[0] - from_t[0];
        const T d1 = to_t[1] - from_t[1];
        const T c = ceres::cos(psi), s = ceres::sin(psi);
        // 水平 from 系里的相对平移
        const T ex = c * d0 + s * d1 - T(mx_);
        const T ey = -s * d0 + c * d1 - T(my_);
        residuals[0] = T(wxx_) * ex + T(wxy_) * ey;
        residuals[1] = T(wxy_) * ex + T(wyy_) * ey;
        T d = yawOf(to_r) - psi - T(myaw_);
        const T two_pi = T(2.0 * M_PI);
        d = d - two_pi * ceres::floor((d + T(M_PI)) / two_pi);
        residuals[2] = d * T(wyaw_);
        return true;
    }

    double mx_, my_, myaw_, wxx_, wxy_, wyy_, wyaw_;
};

CeresBackend::CeresBackend() {}

bool CeresBackend::init(const std::string& config_path) {
    std::ifstream fin(config_path);
    if (!fin.good()) {
        std::cerr << "[CeresBackend] Config file not found: " << config_path
                  << ", using defaults" << std::endl;
        return true;
    }

#ifndef YAML_CPP_DISABLED
    try {
        YAML::Node config = YAML::LoadFile(config_path);
        if (config["optimize_period"])
            optimize_period_ = config["optimize_period"].as<int>();
        if (config["huber_loss"])
            huber_loss_ = config["huber_loss"].as<double>();
        if (config["max_iterations"])
            max_iterations_ = config["max_iterations"].as<int>();
        const YAML::Node backend =
            (config["mapping"] && config["mapping"]["backend"])
                ? config["mapping"]["backend"] : YAML::Node();
        if (backend) {
            loop_loss_scale_ = backend["loop_loss_scale"].as<double>(loop_loss_scale_);
            rotation_residual_scale_ =
                backend["rotation_residual_scale"].as<double>(rotation_residual_scale_);
            odom_sigma_m_ = backend["odom_sigma_m"].as<double>(odom_sigma_m_);
            max_optimization_trans_m_ =
                backend["max_optimization_trans_m"].as<double>(max_optimization_trans_m_);
            max_optimization_rot_deg_ =
                backend["max_optimization_rot_deg"].as<double>(max_optimization_rot_deg_);
            loop_residual_trans_m_ =
                backend["loop_residual_trans_m"].as<double>(loop_residual_trans_m_);
            loop_residual_rot_deg_ =
                backend["loop_residual_rot_deg"].as<double>(loop_residual_rot_deg_);
            use_wheel_factor_ = backend["use_wheel_factor"].as<bool>(use_wheel_factor_);
            wheel_sigma_xy_ = backend["wheel_sigma_xy"].as<double>(wheel_sigma_xy_);
            wheel_sigma_yaw_ = backend["wheel_sigma_yaw"].as<double>(wheel_sigma_yaw_);
            use_odom2d_prior_ = backend["use_odom2d_prior"].as<bool>(use_odom2d_prior_);
            // odom_mode: factor = 松耦合后端约束 (与 fuse 的紧耦合对偶)
            try {
                YAML::Node cfg = YAML::LoadFile(config_path);
                const YAML::Node mapn = cfg["mapping"];
                if (mapn && mapn["odom_mode"] &&
                    mapn["odom_mode"].as<std::string>() == "factor") {
                    use_odom2d_prior_ = true;
                }
            } catch (...) {
            }
            odom2d_sigma_xy_ = backend["odom2d_sigma_xy"].as<double>(odom2d_sigma_xy_);
            odom2d_align_num_ = backend["odom2d_align_num"].as<int>(odom2d_align_num_);
            odom2d_sigma_yaw_ = backend["odom2d_sigma_yaw"].as<double>(odom2d_sigma_yaw_);
        }
    } catch (const std::exception& e) {
        std::cerr << "[CeresBackend] Failed to parse config: " << e.what() << std::endl;
        return false;
    }
    if (!(loop_loss_scale_ > 0.) || !std::isfinite(loop_loss_scale_) ||
        !(odom_sigma_m_ > 0.) || !std::isfinite(odom_sigma_m_)) {
        std::cerr << "[CeresBackend] invalid loop loss scale or odometry sigma" << std::endl;
        return false;
    }
    std::cout << "[CeresBackend] rotation_residual_scale=" << rotation_residual_scale_
              << " m/rad, odom_sigma=" << odom_sigma_m_
              << " m, loop_loss_scale=" << loop_loss_scale_
              << " m, max_optimization=" << max_optimization_trans_m_ << " m/"
              << max_optimization_rot_deg_ << " deg" << std::endl;
#else
    (void)config_path;
#endif

    return true;
}

void CeresBackend::addKeyFrame(const KeyFrame& kf) {
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    if (kf_index_.count(kf.id)) {
        KeyFrameNode& node = keyframes_[kf_index_[kf.id]];
        node.pose = kf.pose;
        node.init_pose = kf.pose;
        return;
    }

    KeyFrameNode node;
    node.id = kf.id;
    node.pose = kf.pose;
    node.init_pose = kf.pose;
    node.timestamp = kf.timestamp;
    node.wheel_pose = kf.wheel_pose;
    node.has_wheel_pose = kf.has_wheel_pose;
    if (!keyframes_.empty()) {
        const PoseStamped& prev = keyframes_.back().pose;
        node.odom_relative.time = kf.pose.time;
        node.odom_relative.rot = prev.rot.transpose() * kf.pose.rot;
        node.odom_relative.trans = prev.rot.transpose() * (kf.pose.trans - prev.trans);
        node.has_odom_relative = true;
    }
    kf_index_[kf.id] = keyframes_.size();
    keyframes_.push_back(node);
}

void CeresBackend::addPriorPose(const std::string& id, const PoseStamped& pose) {
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    prior_poses_[id] = pose;
}

void CeresBackend::addConstraints(const std::vector<Constraint>& constraints) {
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    for (const auto& c : constraints) {
        // 非法权重会让整个问题的代价变成 NaN，且下一次求解会重复吃到同一坏边。
        if (c.from_kf.empty() || c.to_kf.empty() || c.from_kf == c.to_kf ||
            !std::isfinite(c.w_xx)) continue;
        if (c.w_xx > 0.) {
            if (!std::isfinite(c.m2d_x) || !std::isfinite(c.m2d_y) ||
                !std::isfinite(c.m2d_yaw) || !std::isfinite(c.w_xy) ||
                !std::isfinite(c.w_yy) || !std::isfinite(c.w_yaw) ||
                c.w_yy < 0. || c.w_yaw < 0. ||
                c.w_xy * c.w_xy > c.w_xx * c.w_yy + 1e-9) continue;
        } else if (!(c.cov > 0.) || !std::isfinite(1. / c.cov) || !std::isfinite(c.cov) ||
                   !c.relative_pose.rot.allFinite() || !c.relative_pose.trans.allFinite()) {
            continue;
        }
        RelPoseConstraint rel;
        rel.from_kf = c.from_kf;
        rel.to_kf = c.to_kf;
        rel.relative_pose = c.relative_pose;
        rel.cov = c.cov;
        rel.w_xx = c.w_xx; rel.w_xy = c.w_xy; rel.w_yy = c.w_yy; rel.w_yaw = c.w_yaw;
        rel.m2d_x = c.m2d_x; rel.m2d_y = c.m2d_y; rel.m2d_yaw = c.m2d_yaw;
        constraints_.push_back(rel);
    }
}

bool CeresBackend::optimize() {
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    if (keyframes_.size() < 2) {
        std::cerr << "[CeresBackend] Not enough keyframes to optimize (< 2)" << std::endl;
        return false;
    }

    size_t N = keyframes_.size();
    // RAII: 使用 stack 分配的数组, 自动析构, 无需手动 delete[]
    std::vector<std::array<double, 3>> trans_blocks(N);
    std::vector<std::array<double, 4>> rot_blocks(N);
    std::vector<double*> param_blocks;
    param_blocks.reserve(N * 2);

    for (size_t i = 0; i < N; ++i) {
        auto& kf = keyframes_[i];
        trans_blocks[i][0] = kf.pose.trans.x();
        trans_blocks[i][1] = kf.pose.trans.y();
        trans_blocks[i][2] = kf.pose.trans.z();
        Eigen::Quaterniond q(kf.pose.rot);
        rot_blocks[i][0] = q.w();
        rot_blocks[i][1] = q.x();
        rot_blocks[i][2] = q.y();
        rot_blocks[i][3] = q.z();
        if (rot_blocks[i][0] < 0.0) {   // w>0, 避免参数化奇异
            for (int j = 0; j < 4; ++j) rot_blocks[i][j] = -rot_blocks[i][j];
        }
        param_blocks.push_back(trans_blocks[i].data());
        param_blocks.push_back(rot_blocks[i].data());
    }

    // 扩展建图固定锚点: 旧图关键帧作为常量参数块参与跨会话回环约束.
    std::vector<std::string> prior_ids;
    prior_ids.reserve(prior_poses_.size());
    for (const auto& kv : prior_poses_) prior_ids.push_back(kv.first);
    std::vector<std::array<double, 3>> prior_trans_blocks(prior_ids.size());
    std::vector<std::array<double, 4>> prior_rot_blocks(prior_ids.size());
    std::unordered_map<std::string, std::pair<double*, double*>> prior_blocks;
    prior_blocks.reserve(prior_ids.size());
    for (size_t i = 0; i < prior_ids.size(); ++i) {
        const PoseStamped& p = prior_poses_[prior_ids[i]];
        prior_trans_blocks[i][0] = p.trans.x();
        prior_trans_blocks[i][1] = p.trans.y();
        prior_trans_blocks[i][2] = p.trans.z();
        Eigen::Quaterniond q(p.rot);
        q.normalize();
        prior_rot_blocks[i][0] = q.w();
        prior_rot_blocks[i][1] = q.x();
        prior_rot_blocks[i][2] = q.y();
        prior_rot_blocks[i][3] = q.z();
        if (prior_rot_blocks[i][0] < 0.0) {
            for (int j = 0; j < 4; ++j) prior_rot_blocks[i][j] = -prior_rot_blocks[i][j];
        }
        prior_blocks[prior_ids[i]] = {prior_trans_blocks[i].data(), prior_rot_blocks[i].data()};
    }

    // Ceres 1.x 没有 RemoveResidualBlock, 所以"剔除坏回环后重解"要靠重建 Problem
    auto build_and_solve = [&](ceres::Solver::Summary& summary) -> bool {
        ceres::Problem problem;
        for (size_t i = 0; i < N; ++i) {
            problem.AddParameterBlock(trans_blocks[i].data(), 3);
#if CERES_VERSION_MAJOR >= 2 && CERES_VERSION_MINOR >= 2
            problem.AddParameterBlock(rot_blocks[i].data(), 4, new ceres::QuaternionManifold());
#else
            problem.AddParameterBlock(rot_blocks[i].data(), 4,
                                      new ceres::QuaternionParameterization());
#endif
        }
        if (param_blocks.size() > 2) {
            problem.SetParameterBlockConstant(param_blocks[0]);
            problem.SetParameterBlockConstant(param_blocks[1]);
        }
        for (size_t i = 0; i < prior_ids.size(); ++i) {
            double* tp = prior_trans_blocks[i].data();
            double* rp = prior_rot_blocks[i].data();
            problem.AddParameterBlock(tp, 3);
#if CERES_VERSION_MAJOR >= 2 && CERES_VERSION_MINOR >= 2
            problem.AddParameterBlock(rp, 4, new ceres::QuaternionManifold());
#else
            problem.AddParameterBlock(rp, 4, new ceres::QuaternionParameterization());
#endif
            problem.SetParameterBlockConstant(tp);
            problem.SetParameterBlockConstant(rp);
        }
        addOdometryConstraints(problem, param_blocks);
        addWheelConstraints(problem, param_blocks);
        addOdom2dConstraints(problem, param_blocks);
        addLoopConstraints(problem, param_blocks, prior_blocks);
        ceres::Solver::Options options;
        options.max_num_iterations = final_pass_ ? 200 : max_iterations_;
        options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
        options.minimizer_progress_to_stdout = false;
        ceres::Solve(options, &problem, &summary);
        return summary.IsSolutionUsable();
    };

    const size_t last_success_before = last_success_constraints_;
    const size_t new_constraints =
        constraints_.size() > last_success_before
            ? constraints_.size() - last_success_before : 0;
    // 本次优化的回滚点: 事务失败/地图管理器拒绝时, 位姿和约束集都回到这里.
    // 快照只保存上次已提交的约束。任何一次失败都不能留下未提交的边。
    has_snapshot_ = false;
    std::vector<RelPoseConstraint> constraints_before(
        constraints_.begin(), constraints_.begin() + last_success_before);

    std::vector<PoseStamped> before;
    before.reserve(N);
    for (const auto& kf : keyframes_) before.push_back(kf.pose);

    ceres::Solver::Summary summary;
    if (!build_and_solve(summary)) {
        constraints_.resize(last_success_before);
        std::cerr << "[CeresBackend] Optimization failed: " << summary.message << std::endl;
        return false;
    }
    // 不自洽的回环会在解里留下大残差: 它没被满足, 却已经通过里程计边把轨迹拉歪了。
    // 先只剔本次新增的 (未经验证), 重解; 仍有老约束不自洽再剔老的, 再重解.
    // (只剔约束, 不动已解出的位姿 —— 位姿还没写回)
    size_t dropped = 0;
    if (!constraints_.empty()) {
        dropped = dropInconsistentLoops(trans_blocks, rot_blocks, last_success_before, true);
        // 新约束都在尾部; 第一轮只删除新约束, 旧约束数量不变, 第二轮检查旧约束的
        // 起点仍是 last_success_before（不能减去 dropped, 否则跳过尾部旧约束并可能下溢）。
        const size_t first_new = last_success_before;
        if (dropped > 0) {
            if (!build_and_solve(summary)) {
                constraints_ = constraints_before;
                last_success_constraints_ = last_success_before;
                std::cerr << "[CeresBackend] Optimization failed after dropping new loops: "
                          << summary.message << std::endl;
                return false;
            }
        }
        if (first_new > 0) {
            const size_t dropped_old = dropInconsistentLoops(trans_blocks, rot_blocks, first_new, false);
            dropped += dropped_old;
            if (dropped_old > 0) {
                if (!build_and_solve(summary)) {
                    constraints_ = constraints_before;
                    last_success_constraints_ = last_success_before;
                    std::cerr << "[CeresBackend] Optimization failed after dropping old loops: "
                              << summary.message << std::endl;
                    return false;
                }
            }
        }
    }

    updatePoses(param_blocks);

    // 平面化: mapping 约定 z/roll/pitch 不参与优化 (fix_z/fix_rotation).
    // 3D 相对位姿优化在回环约束下可能产生小的 roll/pitch 误差; 若原样通过
    // frontier anchor 传播给后续关键帧, 会沿长走廊逐渐变成米级 z/俯仰漂移,
    // 让地图 z 高度带和地面过滤全部失真. 这里保留每帧入图时的原始 roll/pitch/z,
    // 只把优化得到的世界 yaw 增量绕竖直轴叠加回去.
    for (size_t i = 0; i < N; ++i) {
        auto& kf = keyframes_[i];
        const Eigen::Matrix3d R_init = kf.init_pose.rot;
        const double yaw_opt = std::atan2(kf.pose.rot(1, 0), kf.pose.rot(0, 0));
        const double yaw_init = std::atan2(R_init(1, 0), R_init(0, 0));
        double dyaw = yaw_opt - yaw_init;
        while (dyaw > M_PI) dyaw -= 2.0 * M_PI;
        while (dyaw < -M_PI) dyaw += 2.0 * M_PI;
        kf.pose.rot =
            (Eigen::AngleAxisd(dyaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() * R_init)
                .eval();
        kf.pose.trans.z() = kf.init_pose.trans.z();
    }

    // 诊断: 证明 optimize 是否真的改变了位姿, 以及回环约束是否进入问题.
    double max_dt = 0.0, max_dr = 0.0;
    for (size_t i = 0; i < N; ++i) {
        max_dt = std::max(max_dt, (before[i].trans - keyframes_[i].pose.trans).norm());
        const Eigen::AngleAxisd aa(before[i].rot.transpose() * keyframes_[i].pose.rot);
        max_dr = std::max(max_dr, std::abs(aa.angle()) * 180.0 / M_PI);
    }
    // 有新增约束时做一次事务检查: 假回环可能让匹配自洽, 但会把整条轨迹拉走.
    // 这里不盲目接受大修正, 而是回滚位姿并丢弃本次新增约束 (本次剔掉的老约束也恢复).
    // final_pass (批量精化) 同样受单次修正幅度约束: 去掉该检查曾让 27m 的
    // 轨迹调整直接落盘. 超限时回滚并拒绝本次新增约束, 地图保持优化前.
    if (new_constraints > 0 &&
        (max_dt > max_optimization_trans_m_ ||
         max_dr > max_optimization_rot_deg_)) {
        for (size_t i = 0; i < N; ++i) keyframes_[i].pose = before[i];
        constraints_ = constraints_before;
        constraints_.resize(last_success_before);
        last_success_constraints_ = last_success_before;
        std::cout << "[CeresBackend] REJECT new constraints: max_dt=" << max_dt
                  << "m max_dr=" << max_dr << "deg (limits "
                  << max_optimization_trans_m_ << "m/"
                  << max_optimization_rot_deg_ << "deg); rolled back "
                  << new_constraints << " constraint(s)" << std::endl;
        return false;
    }

    std::cout << "[CeresBackend] optimize N=" << N
              << " loop=" << constraints_.size()
              << " new=" << new_constraints
              << " dropped=" << dropped
              << " cost=" << summary.initial_cost << "->" << summary.final_cost
              << " iter=" << summary.iterations.size()
              << " max_dt=" << max_dt << "m"
              << " max_dr=" << max_dr << "deg" << std::endl;

    last_success_constraints_ = constraints_.size();
    // 留回滚点: 地图管理器可能拒绝这次修正 (锚点跳变超限/匹配失败), 届时整体回到优化前
    snapshot_poses_ = std::move(before);
    snapshot_constraints_ = std::move(constraints_before);
    snapshot_last_success_ = last_success_before;
    has_snapshot_ = true;
    num_optimizations_++;
    return true;
}

bool CeresBackend::optimizeFinal() {
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    if (final_pass_) return optimize();
    final_pass_ = true;
    const bool ok = optimize();
    final_pass_ = false;
    return ok;
}

bool CeresBackend::rollbackLastOptimize() {
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    if (!has_snapshot_) return false;
    const size_t n = snapshot_poses_.size();
    if (n == 0 || keyframes_.size() < n) { has_snapshot_ = false; return false; }
    // 优化之后才入图的关键帧: 跟随最后一帧的回滚量做同一刚体变换, 保持轨迹连续
    if (keyframes_.size() > n) {
        const PoseStamped& cur = keyframes_[n - 1].pose;
        PoseStamped d;
        d.rot = snapshot_poses_[n - 1].rot * cur.rot.transpose();
        d.trans = snapshot_poses_[n - 1].trans - d.rot * cur.trans;
        for (size_t i = n; i < keyframes_.size(); ++i) {
            keyframes_[i].pose.trans = d.rot * keyframes_[i].pose.trans + d.trans;
            keyframes_[i].pose.rot = d.rot * keyframes_[i].pose.rot;
        }
    }
    for (size_t i = 0; i < n; ++i) keyframes_[i].pose = snapshot_poses_[i];
    constraints_ = snapshot_constraints_;
    constraints_.resize(snapshot_last_success_);
    last_success_constraints_ = snapshot_last_success_;
    has_snapshot_ = false;
    std::cout << "[CeresBackend] rollback last optimization: " << n
              << " keyframes restored, constraints=" << constraints_.size() << std::endl;
    return true;
}

size_t CeresBackend::dropInconsistentLoops(
    const std::vector<std::array<double, 3>> & trans,
    const std::vector<std::array<double, 4>> & rot,
    size_t first_new, bool only_new) {
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    if (constraints_.empty()) return 0;

    std::vector<RelPoseConstraint> kept;
    kept.reserve(constraints_.size());
    size_t dropped = 0;
    for (size_t ci = 0; ci < constraints_.size(); ++ci) {
        const auto& c = constraints_[ci];
        const bool is_new = ci >= first_new;
        if (is_new != only_new) { kept.push_back(c); continue; }   // 不在本次判定范围内的原样保留
        // 会话关键帧或扩展建图的旧图固定锚点都能定位到当前位姿
        auto pose_of = [&](const std::string& id, Eigen::Vector3d& t,
                           Eigen::Quaterniond& q) -> bool {
            const auto it = kf_index_.find(id);
            if (it != kf_index_.end() && it->second < trans.size()) {
                const size_t i = it->second;
                q = Eigen::Quaterniond(rot[i][0], rot[i][1], rot[i][2], rot[i][3]);
                t = Eigen::Vector3d(trans[i][0], trans[i][1], trans[i][2]);
                return true;
            }
            const auto pit = prior_poses_.find(id);
            if (pit != prior_poses_.end()) {
                q = Eigen::Quaterniond(pit->second.rot);
                t = pit->second.trans;
                return true;
            }
            return false;
        };
        Eigen::Quaterniond q_f, q_t;
        Eigen::Vector3d t_f, t_t;
        if (!pose_of(c.from_kf, t_f, q_f) || !pose_of(c.to_kf, t_t, q_t)) {
            kept.push_back(c);   // 缺帧的约束不在这里判断
            continue;
        }
        q_f.normalize();
        q_t.normalize();

        if (c.w_xx > 0.0) {
            // 部分可观测回环: 在所有被约束的方向 (W 的两个特征轴) 上检查残差,
            // 不能只看主特征轴 —— 两轴都强可观测时 W 接近各向同性, 主方向任意,
            // 正交方向的大误差会被漏掉.
            const Eigen::Matrix3d R_f = q_f.toRotationMatrix();
            const Eigen::Matrix3d R_t = q_t.toRotationMatrix();
            const double psi_f = std::atan2(R_f(1, 0), R_f(0, 0));
            const double psi_t = std::atan2(R_t(1, 0), R_t(0, 0));
            const Eigen::Vector2d d = (t_t - t_f).head<2>();
            const double cpsi = std::cos(psi_f), spsi = std::sin(psi_f);
            const Eigen::Vector2d e(cpsi * d.x() + spsi * d.y() - c.m2d_x,
                                    -spsi * d.x() + cpsi * d.y() - c.m2d_y);
            const double tr = c.w_xx + c.w_yy;
            const double det = c.w_xx * c.w_yy - c.w_xy * c.w_xy;
            const double disc = std::sqrt(std::max(0.0, tr * tr - 4.0 * det));
            const double lam1 = 0.5 * (tr + disc);
            const double lam2 = 0.5 * (tr - disc);
            const double theta = 0.5 * std::atan2(2.0 * c.w_xy, c.w_xx - c.w_yy);
            const double u1x = std::cos(theta), u1y = std::sin(theta);
            const double u2x = -u1y, u2y = u1x;
            const double e1 = e.x() * u1x + e.y() * u1y;
            const double e2 = e.x() * u2x + e.y() * u2y;
            // lambda = 1/sigma: 约束轴上限取 max(绝对门限, 5 sigma), 符合 Cauchy 5 sigma 尺度
            auto axis_exceeds = [&](double proj, double lam) {
                if (lam <= 1e-9) return false;
                const double limit = std::max(loop_residual_trans_m_, 5.0 / lam);
                return std::fabs(proj) > limit;
            };
            const bool trans_bad = axis_exceeds(e1, lam1) || axis_exceeds(e2, lam2);
            double dyaw = psi_t - psi_f - c.m2d_yaw;
            while (dyaw > M_PI) dyaw -= 2.0 * M_PI;
            while (dyaw < -M_PI) dyaw += 2.0 * M_PI;
            const double dyaw_deg = std::fabs(dyaw) * 180.0 / M_PI;
            const bool yaw_constrained = c.w_yaw > 1.0 / (10.0 * M_PI / 180.0);
            const double yaw_limit = yaw_constrained
                ? std::max(loop_residual_rot_deg_, 5.0 / c.w_yaw * 180.0 / M_PI)
                : 0.0;
            if (trans_bad || (yaw_constrained && dyaw_deg > yaw_limit)) {
                ++dropped;
                std::cout << "[CeresBackend] drop inconsistent 2D loop " << c.from_kf << " -> " << c.to_kf
                          << " (weighted residual e=" << std::sqrt(e.x() * e.x() + e.y() * e.y())
                          << "m, axes=" << e1 << "/" << e2
                          << "m yaw=" << dyaw_deg << "deg, limits "
                          << loop_residual_trans_m_ << "m/" << loop_residual_rot_deg_ << "deg)" << std::endl;
                continue;
            }
            kept.push_back(c);
            continue;
        }

        // 与 RelativePoseError 同一约定: relative = T_from_to
        const Eigen::Vector3d pred_t = q_f.conjugate() * (t_t - t_f);
        const Eigen::Quaterniond pred_q = q_f.conjugate() * q_t;

        const double d_trans = (pred_t - c.relative_pose.trans).norm();
        const Eigen::Quaterniond meas_q(c.relative_pose.rot);
        const Eigen::Quaterniond err_q = pred_q.conjugate() * meas_q;
        const double d_rot_deg = 2.0 * std::acos(std::min(1.0, std::fabs(err_q.w())))
                                 * 180.0 / M_PI;

        if (d_trans > loop_residual_trans_m_ || d_rot_deg > loop_residual_rot_deg_) {
            ++dropped;
            std::cout << "[CeresBackend] drop inconsistent loop " << c.from_kf
                      << " -> " << c.to_kf << " (residual " << d_trans << "m / "
                      << d_rot_deg << "deg, limits " << loop_residual_trans_m_ << "m/"
                      << loop_residual_rot_deg_ << "deg)" << std::endl;
            continue;
        }
        kept.push_back(c);
    }
    if (dropped > 0) {
        constraints_.swap(kept);
    }
    return dropped;
}

bool CeresBackend::getUpdatedPoses(std::vector<PoseStamped>& poses) {
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    poses.clear();
    for (const auto& kf : keyframes_) {
        poses.push_back(kf.pose);
    }
    return !poses.empty();
}

bool CeresBackend::getPoseById(const std::string& id, PoseStamped& pose) {
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    const auto it = kf_index_.find(id);
    if (it == kf_index_.end()) return false;
    pose = keyframes_[it->second].pose;
    return true;
}

void CeresBackend::addOdometryConstraints(ceres::Problem& problem, std::vector<double*>& param_blocks) {
    for (size_t i = 1; i < keyframes_.size(); ++i) {
        const auto& to_kf = keyframes_[i];
        if (!to_kf.has_odom_relative) continue;

        Eigen::Matrix3d rel_R = to_kf.odom_relative.rot;
        Eigen::Vector3d rel_t = to_kf.odom_relative.trans;
        Eigen::Quaterniond rel_q(rel_R);

        size_t from_i = (i - 1) * 2;
        size_t to_i = i * 2;
        // 里程计边按真实噪声加权: 相邻关键帧 (~1m) 的相对位移噪声 odom_sigma_m_,
        // 旋转残差用同一杠杆换算 (rotation_residual_scale_ m/rad).
        // 以前是单位权重 (sigma≈1m/关键帧): 几条互相矛盾的回环能把一段轨迹在十几帧内
        // 拉扯/伸缩 1~2m, 单趟墙线被抹糊. 噪声加权后, 这种矛盾只会让回环残差变大 (被剔除),
        // 不会变形轨迹; 真正的累计漂移 (几米/几百帧, 每帧 1~3cm) 仍然吸收得掉.
        const double inv_sigma = 1.0 / std::max(1e-3, odom_sigma_m_);
        auto* cost_fn = new ceres::AutoDiffCostFunction<RelativePoseError, 6, 3, 4, 3, 4>(
            new RelativePoseError(rel_t, rel_q, rotation_residual_scale_ * inv_sigma, inv_sigma));
        // final_pass 也保留 Huber: 去掉鲁棒核会让个别异常里程计边在最后一次优化里
        // 把整条轨迹拉歪 (2026-12-18 批量精化实测 final pass 无鲁棒核时 cost 卡在 3791,
        // max_dt 27m).
        problem.AddResidualBlock(cost_fn, new ceres::HuberLoss(3.0),
                                  param_blocks[from_i], param_blocks[from_i + 1],
                                  param_blocks[to_i], param_blocks[to_i + 1]);
    }
}

void CeresBackend::addWheelConstraints(ceres::Problem& problem, std::vector<double*>& param_blocks) {
    if (!use_wheel_factor_) return;
    int added = 0;
    for (size_t i = 1; i < keyframes_.size(); ++i) {
        const auto& from = keyframes_[i - 1];
        const auto& to = keyframes_[i];
        if (!from.has_wheel_pose || !to.has_wheel_pose) continue;
        // 时间差过大 (关键帧稀疏段) 或轮速位移离谱 -> 不加边
        const double dt = to.wheel_pose.time - from.wheel_pose.time;
        if (dt <= 0.0 || dt > 5.0) continue;
        const Eigen::Vector3d d_odom = to.wheel_pose.trans - from.wheel_pose.trans;
        if (d_odom.norm() > 10.0) continue;

        const Eigen::Matrix3d Rf = from.wheel_pose.rot;
        const Eigen::Vector3d rel_t = Rf.transpose() * d_odom;
        const double yaw_f = std::atan2(Rf(1, 0), Rf(0, 0));
        const double yaw_t = std::atan2(to.wheel_pose.rot(1, 0), to.wheel_pose.rot(0, 0));
        double dyaw = yaw_t - yaw_f;
        while (dyaw > M_PI) dyaw -= 2.0 * M_PI;
        while (dyaw < -M_PI) dyaw += 2.0 * M_PI;

        auto* cost = new ceres::AutoDiffCostFunction<
            RelativePose2DError, 3, 3, 4, 3, 4>(
            new RelativePose2DError(rel_t.x(), rel_t.y(), dyaw,
                                     wheel_sigma_xy_, wheel_sigma_yaw_));
        problem.AddResidualBlock(cost, new ceres::HuberLoss(1.0),
                                 param_blocks[(i - 1) * 2], param_blocks[(i - 1) * 2 + 1],
                                 param_blocks[i * 2], param_blocks[i * 2 + 1]);
        ++added;
    }
    if (added > 0) {
        static int w_log = 0;
        if (++w_log % 20 == 0)
            std::cout << "[CeresBackend] wheel factor edges=" << added << std::endl;
    }
}

void CeresBackend::ensureOdom2dAlign() {
    // 用前 N 个"有位姿对"的关键帧, 求 2D 系 -> 世界系 的刚体变换 (无尺度).
    if (odom2d_align_ok_) return;
    std::vector<Eigen::Vector2d> a, b;
    for (const auto& kf : keyframes_) {
        if (!kf.has_wheel_pose) continue;
        a.emplace_back(kf.wheel_pose.trans.x(), kf.wheel_pose.trans.y());
        b.emplace_back(kf.pose.trans.x(), kf.pose.trans.y());
        if (static_cast<int>(a.size()) >= std::max(5, odom2d_align_num_)) break;
    }
    if (a.size() < 5) return;
    Eigen::Vector2d ma = Eigen::Vector2d::Zero(), mb = Eigen::Vector2d::Zero();
    for (size_t i = 0; i < a.size(); ++i) { ma += a[i]; mb += b[i]; }
    ma /= static_cast<double>(a.size());
    mb /= static_cast<double>(a.size());
    double sxx = 0.0, sxy = 0.0;
    for (size_t i = 0; i < a.size(); ++i) {
        const Eigen::Vector2d da = a[i] - ma, db = b[i] - mb;
        sxx += da.x() * db.y() - da.y() * db.x();   // cross
        sxy += da.x() * db.x() + da.y() * db.y();   // dot
    }
    odom2d_yaw_ = std::atan2(sxx, sxy);
    const double c = std::cos(odom2d_yaw_), s2 = std::sin(odom2d_yaw_);
    odom2d_tx_ = mb.x() - (c * ma.x() - s2 * ma.y());
    odom2d_ty_ = mb.y() - (s2 * ma.x() + c * ma.y());
    odom2d_align_ok_ = true;
    // 对齐残差: 前 N 帧在原位姿下离 2D 位姿有多远 (越小说明初始对齐越可信)
    double rms = 0.0, worst = 0.0;
    {
        const double c0 = std::cos(odom2d_yaw_), s0 = std::sin(odom2d_yaw_);
        for (size_t i = 0; i < a.size(); ++i) {
            const double px = c0 * a[i].x() - s0 * a[i].y() + odom2d_tx_;
            const double py = s0 * a[i].x() + c0 * a[i].y() + odom2d_ty_;
            const double e = std::hypot(px - b[i].x(), py - b[i].y());
            rms += e * e;
            worst = std::max(worst, e);
        }
        rms = std::sqrt(rms / static_cast<double>(a.size()));
    }
    std::cout << "[CeresBackend] odom2d align: yaw=" << odom2d_yaw_ * 180.0 / M_PI
              << "deg t=(" << odom2d_tx_ << "," << odom2d_ty_ << ") n=" << a.size()
              << " rms=" << rms << "m worst=" << worst << "m" << std::endl;
}

void CeresBackend::addOdom2dConstraints(ceres::Problem& problem, std::vector<double*>& param_blocks) {
    if (!use_odom2d_prior_) return;
    ensureOdom2dAlign();
    if (!odom2d_align_ok_) return;
    const double c = std::cos(odom2d_yaw_), s2 = std::sin(odom2d_yaw_);
    int added = 0;
    for (size_t i = 1; i < keyframes_.size(); ++i) {
        const auto& kf = keyframes_[i];
        if (!kf.has_wheel_pose) continue;
        const double x2 = c * kf.wheel_pose.trans.x() - s2 * kf.wheel_pose.trans.y() + odom2d_tx_;
        const double y2 = s2 * kf.wheel_pose.trans.x() + c * kf.wheel_pose.trans.y() + odom2d_ty_;
        const double yaw2d = odom2d_yaw_ +
                             std::atan2(kf.wheel_pose.rot(1, 0), kf.wheel_pose.rot(0, 0));
        auto* cost = new ceres::AutoDiffCostFunction<AbsoluteXYError, 3, 3, 4>(
            new AbsoluteXYError(x2, y2, odom2d_sigma_xy_, yaw2d, odom2d_sigma_yaw_));
        problem.AddResidualBlock(cost, new ceres::HuberLoss(1.0),
                                 param_blocks[i * 2], param_blocks[i * 2 + 1]);
        ++added;
    }
    if (added > 0) {
        static int log2d = 0;
        if (++log2d % 10 == 0)
            std::cout << "[CeresBackend] odom2d prior edges=" << added
                      << " sigma_xy=" << odom2d_sigma_xy_
                      << " sigma_yaw=" << odom2d_sigma_yaw_ << std::endl;
    }
}

void CeresBackend::addLoopConstraints(
        ceres::Problem& problem, std::vector<double*>& param_blocks,
        const std::unordered_map<std::string, std::pair<double*, double*>>& prior_blocks) {
    std::lock_guard<std::recursive_mutex> lock(m_mutex);
    auto blocks_of = [&](const std::string& id) -> std::pair<double*, double*> {
        const auto it = kf_index_.find(id);
        if (it != kf_index_.end()) {
            const size_t i = it->second * 2;
            return {param_blocks[i], param_blocks[i + 1]};
        }
        const auto pit = prior_blocks.find(id);
        if (pit != prior_blocks.end()) return pit->second;
        return {nullptr, nullptr};
    };
    for (const auto& c : constraints_) {
        const auto from_blocks = blocks_of(c.from_kf);
        const auto to_blocks = blocks_of(c.to_kf);
        if (!from_blocks.first || !to_blocks.first) continue;
        if (from_blocks == to_blocks) continue;

        Eigen::Vector3d t_rel(c.relative_pose.trans.x(),
                              c.relative_pose.trans.y(),
                              c.relative_pose.trans.z());
        Eigen::Quaterniond q_rel(c.relative_pose.rot);

        if (c.w_xx > 0.0) {
            // 水平回环残差已按 sigma 归一化，核尺度由 mapping.backend.loop_loss_scale 控制。
            auto* cost2d = new ceres::AutoDiffCostFunction<RelativePose2DWeightedError, 3, 3, 4, 3, 4>(
                new RelativePose2DWeightedError(c.m2d_x, c.m2d_y, c.m2d_yaw,
                                                c.w_xx, c.w_xy, c.w_yy, c.w_yaw));
            // final_pass 也保留 Cauchy 核: 否则冲突回环在最后一次优化里会被硬拉,
            // 实测把轨迹拉偏 27m.
            problem.AddResidualBlock(cost2d, new ceres::CauchyLoss(loop_loss_scale_),
                                     from_blocks.first, from_blocks.second,
                                     to_blocks.first, to_blocks.second);
            continue;
        }
        auto* cost_fn = new ceres::AutoDiffCostFunction<RelativePoseError, 6, 3, 4, 3, 4>(
            new RelativePoseError(t_rel, q_rel, rotation_residual_scale_));

        double weight = 1.0 / c.cov;
        // 回环使用 Cauchy 核: 真回环在尺度内仍会被拉回, 假回环(几十米级残差)
        // 的梯度会被显著压低. 里程计边仍用 Huber, 保持轨迹连续.
        // final_pass 也保留 Cauchy 核, 防止少数冲突回环在最后优化里硬拉轨迹.
        auto* loss = new ceres::ScaledLoss(
            new ceres::CauchyLoss(loop_loss_scale_), weight, ceres::TAKE_OWNERSHIP);

        problem.AddResidualBlock(cost_fn, loss,
                                  from_blocks.first, from_blocks.second,
                                  to_blocks.first, to_blocks.second);
    }
}

void CeresBackend::updatePoses(const std::vector<double*>& param_blocks) {
    for (size_t i = 0; i < keyframes_.size(); ++i) {
        keyframes_[i].pose.trans.x() = param_blocks[i * 2][0];
        keyframes_[i].pose.trans.y() = param_blocks[i * 2][1];
        keyframes_[i].pose.trans.z() = param_blocks[i * 2][2];

        Eigen::Quaterniond q(param_blocks[i * 2 + 1][0], param_blocks[i * 2 + 1][1],
                             param_blocks[i * 2 + 1][2], param_blocks[i * 2 + 1][3]);
        q.normalize();
        keyframes_[i].pose.rot = q.toRotationMatrix();
    }
}

} // namespace rosiwit_slam
