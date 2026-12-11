// src/algorithms/faster_lio/faster_lio_frontend.cpp
//
// FASTER-LIO 前端适配层实现 (ROS-free, Phase 1)。
// 上游数学全部在 third_party/faster_lio, 这里只做 I/O / 外参 / 关键帧口径。
#include "algorithms/faster_lio/faster_lio_frontend.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>

#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>

#include "laser_mapping.h"

namespace rosiwit_slam {

namespace {

// 与 fast_lio2 的 IMU 缓冲上限一致: 200 Hz 下约 10 s, 足够覆盖任何正常帧间隔。
constexpr size_t kMaxImuBuffer = 2000;
constexpr size_t kMaxOdomBuffer = 600;

YAML::Node child(const YAML::Node& node, const char* key) {
    const YAML::Node n = (node && node.IsMap()) ? node[key] : YAML::Node();
    return n;
}

template <typename T>
bool readOptional(const YAML::Node& node, const char* dotted, T& out) {
    if (!node) return true;   // 未配置 -> 保留默认值
    try {
        out = node.as<T>();
    } catch (const std::exception& e) {
        std::cerr << "[FasterLio Config] 无法解析 " << dotted << ": " << e.what() << std::endl;
        return false;
    }
    return true;
}

bool readDouble(const YAML::Node& node, const char* dotted, double& out) {
    if (!readOptional(node, dotted, out)) return false;
    if (std::isfinite(out)) return true;
    std::cerr << "[FasterLio Config] " << dotted << " 不是有限数字 (nan/inf 会把状态带坏)" << std::endl;
    return false;
}

bool readDoubleList(const YAML::Node& node, const char* dotted, std::vector<double>& out) {
    if (!node) return true;
    try {
        out = node.as<std::vector<double>>();
    } catch (const std::exception& e) {
        std::cerr << "[FasterLio Config] 无法解析 " << dotted << ": " << e.what() << std::endl;
        return false;
    }
    return true;
}

std::string tempYamlPath() {
#ifdef _WIN32
    const char* dir = std::getenv("TEMP");
    if (!dir || !*dir) dir = std::getenv("TMP");
    if (!dir || !*dir) dir = ".";
    const char sep = '\\';
#else
    const char* dir = std::getenv("TMPDIR");
    if (!dir || !*dir) dir = "/tmp";
    const char sep = '/';
#endif
    static std::atomic<unsigned long> seq{0};
    const auto stamp = static_cast<unsigned long long>(
        std::chrono::steady_clock::now().time_since_epoch().count());
    return std::string(dir) + sep + "faster_lio_frontend_" + std::to_string(stamp) + "_" +
           std::to_string(seq.fetch_add(1)) + ".yaml";
}

// 把仓库配置的权威值落成上游 `InitWithoutROS` 认识的 YAML。
// 上游只从 mapping.extrinsic_T/R 读外参, 因此这里由 global.extrinsics 生成,
// 不在仓库配置里重复一份。
std::string writeCoreYaml(const FasterLioConfig& c) {
    const std::string path = tempYamlPath();
    std::ofstream ofs(path.c_str(), std::ios::out | std::ios::trunc);
    if (!ofs.good()) {
        std::cerr << "[FasterLio] 无法写临时配置: " << path << std::endl;
        return std::string();
    }
    ofs << std::setprecision(17);
    ofs << "max_iteration: " << c.max_iteration << "\n";
    ofs << "esti_plane_threshold: " << c.esti_plane_threshold << "\n";
    ofs << "filter_size_surf: " << c.filter_size_surf << "\n";
    ofs << "filter_size_map: " << c.filter_size_map << "\n";
    ofs << "ivox_grid_resolution: " << c.ivox_grid_resolution << "\n";
    ofs << "ivox_nearby_type: " << c.ivox_nearby_type << "\n";
    ofs << "cube_side_length: " << c.cube_side_length << "\n";
    ofs << "mapping:\n";
    ofs << "  gyr_cov: " << c.gyro_noise << "\n";
    ofs << "  acc_cov: " << c.acc_noise << "\n";
    ofs << "  b_gyr_cov: " << c.gyro_bias_random_walk << "\n";
    ofs << "  b_acc_cov: " << c.acc_bias_random_walk << "\n";
    ofs << "  det_range: " << c.det_range << "\n";
    // Phase 1: 点云导出 (getClouds/KeyFrame.cloud) 始终用配置的 r_il/t_il, 不跟随
    // 核心的在线外参估计, 否则 body 与 world 不在同一外参下。强制关闭在线估计;
    // 配置里若写了 estimate_imu_lidar_extrinsic=true, parseFasterLioConfig 告警。
    ofs << "  extrinsic_est_en: false\n";
    ofs << "  extrinsic_T: [" << c.t_il.x() << ", " << c.t_il.y() << ", " << c.t_il.z() << "]\n";
    ofs << "  extrinsic_R: [";
    for (int r = 0; r < 3; ++r) {
        for (int col = 0; col < 3; ++col) {
            if (r != 0 || col != 0) ofs << ", ";
            ofs << c.r_il(r, col);
        }
    }
    ofs << "]\n";
    ofs.flush();
    if (!ofs.good()) {
        ofs.close();
        std::remove(path.c_str());
        std::cerr << "[FasterLio] 写临时配置失败: " << path << std::endl;
        return std::string();
    }
    ofs.close();
    return path;
}

// 上游 scan_down_body_ 是雷达系; 仓库契约要求 IMU body: p_imu = r_il * p_lidar + t_il。
CloudType::Ptr transformToImuBody(const CloudType::Ptr& lidar_cloud, const M3D& r_il, const V3D& t_il) {
    CloudType::Ptr out(new CloudType());
    if (!lidar_cloud) return out;
    out->reserve(lidar_cloud->size());
    for (const auto& p : lidar_cloud->points) {
        PointType q = p;
        const V3D v = r_il * V3D(p.x, p.y, p.z) + t_il;
        q.x = static_cast<float>(v.x());
        q.y = static_cast<float>(v.y());
        q.z = static_cast<float>(v.z());
        out->push_back(q);
    }
    ensureCloudDims(*out);
    return out;
}

// 世界系输出左乘常量 R_align (body -> 重力对齐系)。只动 xyz, 其余字段保留。
void rotateCloudInPlace(const M3D& r, CloudType& cloud) {
    for (auto& p : cloud.points) {
        const V3D v = r * V3D(static_cast<double>(p.x), static_cast<double>(p.y), static_cast<double>(p.z));
        p.x = static_cast<float>(v.x());
        p.y = static_cast<float>(v.y());
        p.z = static_cast<float>(v.z());
    }
}

void rotatePointsInPlace(const M3D& r, PointVec& points) {
    for (auto& p : points) {
        const V3D v = r * V3D(static_cast<double>(p.x), static_cast<double>(p.y), static_cast<double>(p.z));
        p.x = static_cast<float>(v.x());
        p.y = static_cast<float>(v.y());
        p.z = static_cast<float>(v.z());
    }
}

}  // namespace

bool parseFasterLioConfig(const std::string& config_path, FasterLioConfig& out) {
    YAML::Node yaml;
    try {
        yaml = YAML::LoadFile(config_path);
    } catch (const std::exception& e) {
        std::cerr << "[FasterLio Config] 无法打开 " << config_path << ": " << e.what() << std::endl;
        return false;
    }
    if (!yaml || !yaml.IsMap()) {
        std::cerr << "[FasterLio Config] 配置为空或不是映射: " << config_path << std::endl;
        return false;
    }
    const YAML::Node root = yaml;   // const 视图: 查缺失键不会创建节点

    const YAML::Node global = child(root, "global");
    const YAML::Node gext = child(global, "extrinsics");
    const YAML::Node gin = child(global, "input");
    const YAML::Node mapping = child(root, "mapping");
    const YAML::Node frontend = child(mapping, "frontend");
    const YAML::Node fl = child(mapping, "faster_lio");

    // ---- 安装外参: 唯一来源 global.extrinsics ----
    if (gext) {
        std::vector<double> rot, trans;
        if (!readDoubleList(child(gext, "imu_lidar_rotation"), "global.extrinsics.imu_lidar_rotation", rot) ||
            !readDoubleList(child(gext, "imu_lidar_translation"), "global.extrinsics.imu_lidar_translation", trans)) {
            return false;
        }
        if (!rot.empty()) {
            if (rot.size() < 9) {
                std::cerr << "[FasterLio Config] global.extrinsics.imu_lidar_rotation 需要 9 个数 (行优先 3x3)"
                          << std::endl;
                return false;
            }
            out.r_il << rot[0], rot[1], rot[2],
                        rot[3], rot[4], rot[5],
                        rot[6], rot[7], rot[8];
        }
        if (!trans.empty()) {
            if (trans.size() < 3) {
                std::cerr << "[FasterLio Config] global.extrinsics.imu_lidar_translation 需要 3 个数" << std::endl;
                return false;
            }
            out.t_il << trans[0], trans[1], trans[2];
        }
        if (!readOptional(child(gext, "estimate_imu_lidar_extrinsic"),
                          "global.extrinsics.estimate_imu_lidar_extrinsic", out.extrinsic_est_en)) {
            return false;
        }
    }

    // ---- IMU 尺度: 唯一来源 global.input ----
    if (!readDouble(child(gin, "acc_scale"), "global.input.acc_scale", out.acc_scale) ||
        !readDouble(child(gin, "gyro_scale"), "global.input.gyro_scale", out.gyro_scale)) {
        return false;
    }
    if (!(out.acc_scale > 0.0) || !(out.gyro_scale > 0.0)) {
        std::cerr << "[FasterLio Config] global.input.acc_scale/gyro_scale 必须 > 0 (当前 "
                  << out.acc_scale << " / " << out.gyro_scale << ")" << std::endl;
        return false;
    }
    // 防现场把尺度放错位置: fast_lio2 允许 mapping.frontend 覆盖, FASTER-LIO 只认 global.input。
    if (frontend && (frontend["acc_scale"] || frontend["gyro_scale"])) {
        std::cerr << "[FasterLio Config] WARN: mapping.frontend.acc_scale/gyro_scale 不读取; "
                     "faster_lio_frontend 的唯一来源是 global.input.acc_scale/gyro_scale" << std::endl;
    }

    // ---- 噪声: mapping.frontend (与 fast_lio2 共用) ----
    if (!readDouble(child(frontend, "acc_noise"), "mapping.frontend.acc_noise", out.acc_noise) ||
        !readDouble(child(frontend, "gyro_noise"), "mapping.frontend.gyro_noise", out.gyro_noise) ||
        !readDouble(child(frontend, "acc_bias_random_walk"), "mapping.frontend.acc_bias_random_walk",
                     out.acc_bias_random_walk) ||
        !readDouble(child(frontend, "gyro_bias_random_walk"), "mapping.frontend.gyro_bias_random_walk",
                     out.gyro_bias_random_walk)) {
        return false;
    }
    if (!(out.acc_noise > 0.0) || !(out.gyro_noise > 0.0) || out.acc_bias_random_walk < 0.0 ||
        out.gyro_bias_random_walk < 0.0) {
        std::cerr << "[FasterLio Config] 噪声配置非法 (acc_noise/gyro_noise 需 > 0, bias random walk 需 >= 0)"
                  << std::endl;
        return false;
    }

    // ---- 重力对齐: mapping.frontend.gravity_align (与 fast_lio2/point_lio 共用) ----
    if (!readOptional(child(frontend, "gravity_align"), "mapping.frontend.gravity_align", out.gravity_align)) {
        return false;
    }

    // ---- 上游特有调参: mapping.faster_lio ----
    if (fl) {
        // 设计约束: 外参/尺度/噪声不在这里重复; 出现了也以权威来源为准, 但必须告警,
        // 否则现场会以为改这里的值生效。
        if (fl["extrinsic_T"] || fl["extrinsic_R"]) {
            std::cerr << "[FasterLio Config] WARN: mapping.faster_lio.extrinsic_T/R 已废弃且不读取; "
                         "雷达-IMU 外参唯一来源是 global.extrinsics (该处值优先)"
                      << std::endl;
        }
        if (fl["acc_scale"] || fl["gyro_scale"]) {
            std::cerr << "[FasterLio Config] WARN: mapping.faster_lio.acc_scale/gyro_scale 不读取; "
                         "唯一来源是 global.input" << std::endl;
        }
        // 重力对齐键与 fast_lio2/point_lio 共用 mapping.frontend.gravity_align,
        // 本块不放它; 放了也不读, 必须告警 (否则现场以为改这里生效)。
        if (fl["gravity_align"]) {
            std::cerr << "[FasterLio Config] WARN: mapping.faster_lio.gravity_align 不读取; "
                         "请写在 mapping.frontend.gravity_align (与 fast_lio2/point_lio 共用的键)"
                      << std::endl;
        }
        if (!readDouble(child(fl, "ivox_grid_resolution"), "mapping.faster_lio.ivox_grid_resolution",
                        out.ivox_grid_resolution) ||
            !readOptional(child(fl, "ivox_nearby_type"), "mapping.faster_lio.ivox_nearby_type",
                          out.ivox_nearby_type) ||
            !readDouble(child(fl, "filter_size_surf"), "mapping.faster_lio.filter_size_surf",
                        out.filter_size_surf) ||
            !readDouble(child(fl, "filter_size_map"), "mapping.faster_lio.filter_size_map",
                        out.filter_size_map) ||
            !readOptional(child(fl, "max_iteration"), "mapping.faster_lio.max_iteration", out.max_iteration) ||
            !readDouble(child(fl, "esti_plane_threshold"), "mapping.faster_lio.esti_plane_threshold",
                        out.esti_plane_threshold) ||
            !readDouble(child(fl, "det_range"), "mapping.faster_lio.det_range", out.det_range) ||
            !readOptional(child(fl, "cube_side_length"), "mapping.faster_lio.cube_side_length",
                          out.cube_side_length) ||
            !readDouble(child(fl, "keyframe_trans_thresh"), "mapping.faster_lio.keyframe_trans_thresh",
                        out.keyframe_trans_thresh) ||
            !readDouble(child(fl, "keyframe_rot_thresh"), "mapping.faster_lio.keyframe_rot_thresh",
                        out.keyframe_rot_thresh)) {
            return false;
        }
    }
    if (!(out.ivox_grid_resolution > 0.0) || !(out.filter_size_surf > 0.0) || !(out.filter_size_map > 0.0) ||
        out.max_iteration < 1 || !(out.esti_plane_threshold > 0.0) || !(out.det_range > 0.0) ||
        out.cube_side_length < 1 || !(out.keyframe_trans_thresh > 0.0) ||
        !(out.keyframe_rot_thresh > 0.0)) {
        std::cerr << "[FasterLio Config] mapping.faster_lio 数值非法 (分辨率/滤波/阈值必须 > 0, "
                     "max_iteration/cube_side_length 必须 >= 1)"
                  << std::endl;
        return false;
    }

    // Phase 1 不支持在线外参估计: 核心会用估计出的 offset_R_L_I 建 world cloud,
    // 而 getClouds/KeyFrame.cloud 仍用配置的 r_il/t_il, body 与 world 会不一致。
    // 显式关闭并告警 (不要静默接受一个不生效的开关)。
    if (out.extrinsic_est_en) {
        std::cerr << "[FasterLio Config] WARN: global.extrinsics.estimate_imu_lidar_extrinsic=true "
                     "在 Phase 1 不支持: 点云导出固定使用配置的 r_il/t_il, 在线估计会让 body 与 "
                     "world 不再同一外参; 已强制 extrinsic_est_en=false"
                  << std::endl;
        out.extrinsic_est_en = false;
    }
    return true;
}

FasterLioFrontend::FasterLioFrontend() = default;
FasterLioFrontend::~FasterLioFrontend() = default;

bool FasterLioFrontend::init(const std::string& config_path) {
    std::lock_guard<std::mutex> lk(m_process_mu);
    if (m_inited) return true;
    if (!parseFasterLioConfig(config_path, m_config)) return false;

    m_core.reset(new faster_lio::LaserMapping());
    const std::string core_yaml = writeCoreYaml(m_config);
    if (core_yaml.empty()) {
        m_core.reset();
        return false;
    }
    const bool ok = m_core->InitWithoutROS(core_yaml);
    std::remove(core_yaml.c_str());
    if (!ok) {
        std::cerr << "[FasterLio] InitWithoutROS 失败: " << config_path << std::endl;
        m_core.reset();
        return false;
    }
    m_inited = true;

    const Eigen::Vector3d rpy = m_config.r_il.eulerAngles(2, 1, 0);   // yaw,pitch,roll
    std::cout << "[FasterLio] init: r_il rpy_deg=[" << rpy.z() * 180.0 / M_PI << " "
              << rpy.y() * 180.0 / M_PI << " " << rpy.x() * 180.0 / M_PI << "] t_il=["
              << m_config.t_il.transpose() << "] acc_scale=" << m_config.acc_scale
              << " gyro_scale=" << m_config.gyro_scale
              << " esti_il=" << (m_config.extrinsic_est_en ? 1 : 0)
              << " gravity_align=" << (m_config.gravity_align ? 1 : 0)
              << " keyframe=" << m_config.keyframe_trans_thresh << "m/"
              << m_config.keyframe_rot_thresh << "rad" << std::endl;
    return true;
}

// 首个真正送进核心的帧: 冻结常量 R_align (调用方持 m_process_mu)。
// 样本集 = 核心 `ImuProcess::IMUInit` 首次看到的 meas.imu_, 即
//   [之前未被覆盖帧留在核心缓冲里的样本] + window[0, n_cover)
// (SyncPackages 只取 time <= lidar_end_time_, 前瞻样本不算)。
void FasterLioFrontend::freezeAlign(const std::vector<IMUSample, Eigen::aligned_allocator<IMUSample>>& window,
                                    size_t n_cover) {
    V3D acc_sum = m_init_acc_sum;
    size_t cnt = m_init_acc_n;
    for (size_t i = 0; i < n_cover && i < window.size(); ++i) {
        acc_sum += window[i].acc;
        ++cnt;
    }
    m_init_acc_sum.setZero();
    m_init_acc_n = 0;
    m_r_align = M3D::Identity();
    m_align_frozen = true;

    if (!m_config.gravity_align) {
        std::cout << "[FasterLio] gravity_align=0 (world = 首帧 IMU 机体系)" << std::endl;
        return;
    }
    if (cnt == 0) {
        std::cerr << "[FasterLio] WARN: gravity_align=1 但首帧无 IMU 样本, R_align 保持单位阵" << std::endl;
        return;
    }
    const V3D mean_acc = acc_sum / static_cast<double>(cnt);
    const double norm = mean_acc.norm();
    if (!std::isfinite(norm) || norm < 1e-6) {
        std::cerr << "[FasterLio] WARN: gravity_align=1 但首帧 IMU 均值 acc 退化 (|a|=" << norm
                  << "), R_align 保持单位阵" << std::endl;
        return;
    }
    // 与 fast_lio2 gravity_align 同式 (fast_lio2/map_builder/imu_processor.cpp:110-116)。
    m_r_align = Eigen::Quaterniond::FromTwoVectors((-mean_acc).normalized(), V3D(0.0, 0.0, -1.0))
                    .toRotationMatrix();
    const V3D up = mean_acc / norm;   // acc 指向重力反方向 (静止时)
    const double cos_tilt = std::max(-1.0, std::min(1.0, up.z()));
    const double tilt_deg = std::acos(cos_tilt) * 180.0 / M_PI;
    std::cout << "[FasterLio] gravity_align=1 tilt=" << tilt_deg << "deg samples=" << cnt
              << " |a|=" << norm << std::endl;
}

void FasterLioFrontend::applyAlign(PoseStamped& p) const {
    p.rot = m_r_align * p.rot;
    p.trans = m_r_align * p.trans;
    p.vel = m_r_align * p.vel;
}

void FasterLioFrontend::applyAlign(CloudType& cloud) const { rotateCloudInPlace(m_r_align, cloud); }

void FasterLioFrontend::applyAlign(PointVec& points) const { rotatePointsInPlace(m_r_align, points); }

void FasterLioFrontend::onImu(const IMUSample& s) {
    if (!m_inited) return;
    IMUSample scaled = s;
    scaled.acc = s.acc * m_config.acc_scale;
    scaled.gyro = s.gyro * m_config.gyro_scale;

    std::lock_guard<std::mutex> lk(m_imu_mu);
    if (m_imu_buffer.size() >= kMaxImuBuffer) m_imu_buffer.erase(m_imu_buffer.begin());
    // 与 fast_lio2 相同: Reentrant 组下回调可能乱序, 按时间插入而不是 push_back。
    if (!m_imu_buffer.empty() && scaled.time < m_imu_buffer.back().time) {
        auto it = std::upper_bound(m_imu_buffer.begin(), m_imu_buffer.end(), scaled.time,
                                   [](double t, const IMUSample& a) { return t < a.time; });
        m_imu_buffer.insert(it, scaled);
    } else {
        m_imu_buffer.push_back(scaled);
    }
}

void FasterLioFrontend::onWheelOdom(const PoseStamped& odom) {
    // FASTER-LIO 本身不用轮速; 仅缓存供 KeyFrame.wheel_pose 插值。
    std::lock_guard<std::mutex> lk(m_odom_mu);
    m_odom_buffer.push_back(odom);
    while (m_odom_buffer.size() > kMaxOdomBuffer) m_odom_buffer.erase(m_odom_buffer.begin());
}

void FasterLioFrontend::onLidar(const LidarFrame& f) {
    if (!m_inited || !m_core) return;
    {
        // 先标记本帧未出结果: 空帧/核心未同步时 getOdometry/getClouds 必须返回 false,
        // 不能把上一帧的位姿/点云当成当前帧。
        std::lock_guard<std::mutex> lk(m_process_mu);
        m_frame_ok = false;
    }
    if (!f.cloud || f.cloud->empty()) return;
    if (!(f.end_time > f.start_time)) {
        // 上游对 end <= start 的帧会改用点云 curvature 推算 end_time
        // (laser_mapping.cc:269-273), 覆盖判定就不可靠了; 这种帧直接拒绝。
        std::cerr << "[FasterLio] invalid lidar frame time range: start=" << f.start_time
                  << " end=" << f.end_time << std::endl;
        return;
    }

    if (f.imu_gap) {
        static int gap_log = 0;
        if (++gap_log <= 10 || gap_log % 50 == 0) {
            std::cerr << "[FasterLio] lidar frame with IMU gap at " << f.end_time
                      << " (total=" << gap_log << ")" << std::endl;
        }
        // 与 fast_lio2 相同: 不在适配层硬丢, 交给核心的 IMU 传播/覆盖逻辑。
    }

    // 只消费本帧时间窗内的 IMU, 外加 1 个 >= end_time 的前瞻样本
    // (上游 SyncPackages 要求 last_timestamp_imu >= lidar_end_time)。
    //
    // 覆盖判定必须在入队前做: SyncPackages 先写 lidar_end_time_ 再查 IMU 覆盖
    // (laser_mapping.cc:264-280), 覆盖不足时它已经把 lidar_end_time_ 推进到本帧
    // end_time, 而 state_point_/scan_down_* 还是上一帧的 —— 这种帧一旦入队,
    // getOdometry/getClouds 就会用新时间戳返回旧状态 (退化帧同理: 核心先 pop
    // 再在 "No point/Too few points" 处 return false, 状态也不更新)。
    std::vector<IMUSample, Eigen::aligned_allocator<IMUSample>> window;
    bool covered = false;
    size_t n_cover = 0;   // time <= end_time 的样本数 (= 核心 IMUInit 看到的 meas.imu_)
    {
        std::lock_guard<std::mutex> lk(m_imu_mu);
        covered = !m_imu_buffer.empty() && m_imu_buffer.back().time >= f.end_time - 1e-9;
        size_t n = 0;
        while (n < m_imu_buffer.size() && m_imu_buffer[n].time <= f.end_time + 1e-9) ++n;
        n_cover = n;
        window.assign(m_imu_buffer.begin(), m_imu_buffer.begin() + static_cast<std::ptrdiff_t>(n));
        if (covered && n < m_imu_buffer.size()) {
            window.push_back(m_imu_buffer[n]);   // 前瞻样本: 让 SyncPackages 能通过
            ++n;
        }
        m_imu_buffer.erase(m_imu_buffer.begin(), m_imu_buffer.begin() + static_cast<std::ptrdiff_t>(n));
    }

    std::lock_guard<std::mutex> lk(m_process_mu);
    // 首个被覆盖的帧: 在入队前用本帧窗 (不含前瞻) 冻结 R_align。再晚就来不及 ——
    // 核心可能已经拿这批样本做过 IMUInit, 而对齐必须与世界系"首帧"一致。
    if (covered && !m_align_frozen) freezeAlign(window, n_cover);
    for (const auto& s : window) {
        m_core->inputImu(s);
        // 未被覆盖的帧会把样本留在核心缓冲里, 由首个覆盖帧的 IMUInit 一并看到;
        // 这里同步累加, 保证冻结时用的样本集与核心完全一致。
        if (!m_align_frozen) {
            m_init_acc_sum += s.acc;
            ++m_init_acc_n;
        }
    }
    if (!covered) {
        // 没有覆盖到帧结束的 IMU: 不把本帧送进核心 (否则只会用旧状态换一个新时间戳)。
        // 已消费的 IMU 留在核心缓冲里, 下一帧的窗口/传播会带上。
        static int uncovered_log = 0;
        if (++uncovered_log <= 10 || uncovered_log % 50 == 0) {
            std::cerr << "[FasterLio] skip lidar frame without IMU coverage at " << f.end_time
                      << " (total=" << uncovered_log << ")" << std::endl;
        }
        return;
    }
    m_core->inputCloud(f.cloud, f.start_time, f.end_time);
    // 覆盖已保证, 所以本帧的 SyncPackages 一定成功; processOnce 的返回值即
    // "这一帧真的走完了更新" 的信号 (IMU 初始化帧 / 点太少 / 退化帧都是 false)。
    bool processed = false;
    while (m_core->processOnce()) processed = true;
    m_frame_ok = processed;
}

bool FasterLioFrontend::getOdometry(PoseStamped& out) {
    std::lock_guard<std::mutex> lk(m_process_mu);
    if (!m_inited || !m_core || !m_frame_ok) return false;
    // 时间由上游取 lidar_end_time_, 不用 now()。
    if (!m_core->getOdometry(out)) return false;
    applyAlign(out);   // 核心是首帧 IMU 系 -> 重力对齐系 (仅这里做一次)
    return true;
}

bool FasterLioFrontend::getClouds(CloudType::Ptr& body, CloudType::Ptr& world) {
    std::lock_guard<std::mutex> lk(m_process_mu);
    if (!m_inited || !m_core || !m_frame_ok) return false;
    CloudType::Ptr lidar_body;
    CloudType::Ptr core_world;
    if (!m_core->getBodyCloud(lidar_body) || !m_core->getWorldCloud(core_world)) return false;
    body = transformToImuBody(lidar_body, m_config.r_il, m_config.t_il);
    world.reset(new CloudType(*core_world));   // 拷贝: 上游每帧会原地覆盖
    ensureCloudDims(*world);
    applyAlign(*world);                        // body 系不动, 只对齐 world
    return true;
}

bool FasterLioFrontend::getKeyFrame(KeyFrame& out) {
    std::lock_guard<std::mutex> lk(m_process_mu);
    if (!m_inited || !m_core || !m_frame_ok) return false;

    PoseStamped odom;
    if (!m_core->getOdometry(odom)) return false;
    // 阈值比较前先对齐一次; m_last_kf_pose 也是对齐后的, 常量左乘不改变相对位姿。
    applyAlign(odom);
    if (m_has_last_kf && odom.time <= m_last_kf_time + 1e-9) return false;   // 同一帧不重复出关键帧

    double dt = -1.0, drot = -1.0;
    if (m_has_last_kf) {
        dt = (odom.trans - m_last_kf_pose.trans).norm();
        Eigen::Quaterniond dq(odom.rot * m_last_kf_pose.rot.transpose());
        dq.normalize();
        drot = Eigen::AngleAxisd(dq).angle();
        if (dt < m_config.keyframe_trans_thresh && drot < m_config.keyframe_rot_thresh) return false;
    }

    CloudType::Ptr lidar_body;
    if (!m_core->getBodyCloud(lidar_body)) return false;

    out.pose = odom;
    out.cloud = transformToImuBody(lidar_body, m_config.r_il, m_config.t_il);
    out.id = "kf_" + std::to_string(m_frame_counter++);
    out.timestamp = static_cast<int64_t>(odom.time * 1e6);

    // 轮速位姿可选 (FASTER-LIO 不用轮速): 前后两帧线性插值, 只给后端相对因子用。
    {
        std::lock_guard<std::mutex> lk_odom(m_odom_mu);
        const PoseStamped* a = nullptr;
        const PoseStamped* b = nullptr;
        for (const auto& o : m_odom_buffer) {
            if (o.time <= odom.time) {
                a = &o;
            } else {
                b = &o;
                break;
            }
        }
        if (a && b && (b->time - a->time) > 1e-4) {
            const double alpha = (odom.time - a->time) / (b->time - a->time);
            out.wheel_pose.time = odom.time;
            out.wheel_pose.trans = a->trans + alpha * (b->trans - a->trans);
            const Eigen::Quaterniond qa(a->rot), qb(b->rot);
            out.wheel_pose.rot = qa.slerp(alpha, qb).normalized().toRotationMatrix();
            out.has_wheel_pose = true;
        } else if (a && !b && (odom.time - a->time) < 0.5) {
            out.wheel_pose = *a;
            out.has_wheel_pose = true;
        }
    }

    m_last_kf_pose = out.pose;
    m_last_kf_time = odom.time;
    m_has_last_kf = true;
    return true;
}

bool FasterLioFrontend::getGlobalMap(PointVec& out) {
    std::lock_guard<std::mutex> lk(m_process_mu);
    if (!m_inited || !m_core) return false;
    // iVox 是 LRU: 只有当前节点 (不是历史全量), 与设计 §6 一致。
    if (!m_core->getGlobalMap(out)) return false;
    applyAlign(out);
    return true;
}

}  // namespace rosiwit_slam
