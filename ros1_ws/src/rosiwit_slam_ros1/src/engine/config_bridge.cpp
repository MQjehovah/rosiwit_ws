// ============================================================================
// config_bridge.cpp — 把 legacy 配置变成核心能吃的配置
//
// 单一职责: ROS 参数 / legacy JSON / 核心 YAML → 一份注入给核心的 override YAML。
//   * initCalibrationConfig(): 在线标定参数
//   * loadInputConfig(): 输入话题、自过滤、可选输入开关
//   * prepareCoreConfig(): legacy sensor_config → 输入话题 → 外参 → 写 override YAML → 兼容诊断
// 外参本身怎么从 TF 算出来, 在 mount_frames.cpp; 这里只调用。
// ============================================================================
#include "slam_algorithm.h"

#include <ros/package.h>

#include <yaml-cpp/yaml.h>
#include "slam_core/diagnostics.h"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/point_cloud2_iterator.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sys/stat.h>
#include <sys/types.h>

#include "slam_core/slam_factory.h"
#include "slam_core/slam_pipeline.h"

namespace rosiwit_slam_ros1 {

using namespace rosiwit_slam;



namespace {

/// 给核心写一份 override YAML: 文本复制基底, 末尾追加实际生效的 r_il/t_il / bbs_mount_r。
/// legacy profile 额外写 `map_directory: "/"` (M8/D9); 新接口不写, 保持原有相对路径语义。
[[maybe_unused]] std::string writeXz3dOverrideYaml(const std::string& base_yaml,
                                    const Eigen::Matrix3d& r_il,
                                    const Eigen::Vector3d& t_il,
                                    bool write_extrinsic,
                                    const Eigen::Matrix3d* r_bl,
                                    bool write_map_dir = true) {
    // 配置目录: HOME 在 systemd 下可能未设置, 且 roslaunch 的 CWD 常是 ROS_HOME。
    // 以前直接 home?:"." 会在 CWD=~/.ros 时拼出 ~/.ros/.ros/... (读了旧文件,
    // 表现为话题退回默认 /imu、/lidar, 雷达帧完全收不到)。优先 HOME, 其次 ROS_HOME。
    std::string cfg_root;
    const char* home = std::getenv("HOME");
    if (home && *home) {
        cfg_root = std::string(home) + "/.ros";
    } else {
        const char* ros_home = std::getenv("ROS_HOME");
        if (ros_home && *ros_home) {
            cfg_root = ros_home;   // ROS_HOME 本身已指向 ~/.ros
        } else {
            cfg_root = "./.ros";
        }
    }
    const std::string dir = cfg_root + "/rosiwit_slam_ros1";
    ::mkdir(cfg_root.c_str(), 0755);            // 失败也无所谓(可能已存在)
    ::mkdir(dir.c_str(), 0755);
    const std::string out_path =
        dir + (write_map_dir ? "/compat_legacy.yaml" : "/core_extrinsic.yaml");

    std::ifstream in(base_yaml);
    std::ofstream out(out_path, std::ios::trunc);
    if (!out.good()) {
        ROS_ERROR_STREAM("[slam_algo] cannot write override yaml: " << out_path);
        return base_yaml;   // 写不出来就退回基底, 至少不把 core 指向不存在的文件
    }
    if (in.good()) {
        // 写外参时**跳过基底里原有的 r_il/t_il 行**: 同一个键在 YAML 里出现两次属重复键,
        // yaml-cpp 取哪一份是未定义行为 (实测就出现了"注入成功但生效值还是老值")。
        // 先丢掉旧行, 再在末尾写推导值, 保证唯一。
        std::string line;
        while (std::getline(in, line)) {
            const size_t b = line.find_first_not_of(" \t");
            if (b != std::string::npos) {
                const std::string t = line.substr(b);
                if (t.rfind("esti_il:", 0) == 0 ||
                    t.rfind("estimate_imu_lidar_extrinsic:", 0) == 0 ||
                    t.rfind("bbs_mount_r:", 0) == 0) continue;
                if (write_extrinsic &&
                    (t.rfind("r_il:", 0) == 0 ||
                     t.rfind("imu_lidar_rotation:", 0) == 0 ||
                     t.rfind("t_il:", 0) == 0 ||
                     t.rfind("imu_lidar_translation:", 0) == 0)) continue;
            }
            out << line << "\n";
        }
    }
    out << "esti_il: false   # ROS layer feeds IMU body; never estimate extrinsic online\n";
    if (write_map_dir) {
        out << "\n# --- injected by rosiwit_slam_ros1 (legacy profile, M8) ---\n"
               "# 旧实现的地图读写都是 <dir>/map.pcd|.xzmap|.pgm|.yaml 的绝对路径, 而核心的\n"
               "# PcdMapManager 是 map_dir_ + \"/\" + name; 置成 \"/\" 让拼接退化为绝对路径。\n"
               "map_directory: \"/\"\n";
    }
    // 雷达-IMU 外参: 由启动时按 TF 推导 (见 computeXz3dExtrinsic), 写在这里覆盖基底配置。
    // write_extrinsic=false 表示 TF 推导失败 -> 不写, 让基底配置里的值生效。
    if (write_extrinsic) {
        char buf[512];
        std::snprintf(buf, sizeof(buf),
                      "\n# --- r_il/t_il 由启动时推导 (TF/同名帧), 不是手工写死 ---\n"
                      "r_il: [%.8f, %.8f, %.8f, %.8f, %.8f, %.8f, %.8f, %.8f, %.8f]\n"
                      "t_il: [%.8f, %.8f, %.8f]\n",
                      r_il(0, 0), r_il(0, 1), r_il(0, 2),
                      r_il(1, 0), r_il(1, 1), r_il(1, 2),
                      r_il(2, 0), r_il(2, 1), r_il(2, 2),
                      t_il.x(), t_il.y(), t_il.z());
        out << buf;
    }
    // 安装旋转 (base<-lidar) 以**矩阵**注入: 规避欧拉角顺序歧义, 供 BBS 车体系投影使用
    if (r_bl) {
        char rb[512];
        std::snprintf(rb, sizeof(rb),
                      "\n# base<-lidar 旋转(direct from TF), BBS 车体系投影用\n"
                      "bbs_mount_r: [%.8f, %.8f, %.8f, %.8f, %.8f, %.8f, %.8f, %.8f, %.8f]\n",
                      (*r_bl)(0, 0), (*r_bl)(0, 1), (*r_bl)(0, 2),
                      (*r_bl)(1, 0), (*r_bl)(1, 1), (*r_bl)(1, 2),
                      (*r_bl)(2, 0), (*r_bl)(2, 1), (*r_bl)(2, 2));
        out << rb;
    }
    out.close();
    return out_path;
}

} // namespace  <-- 临时收起匿名 namespace: 成员函数必须定义在 rosiwit_slam_ros1 里


namespace {  // 重新打开匿名 namespace, 供下面的 printCompatDiagnostics 使用

/// D7 / §5.10 B / 待办项 C 要的可诊断性: 把核心**实际生效**的外参与 acc_scale 打出来,
/// 因为"完全没位姿"最常见的两个原因就是加速度单位(acc_scale)与雷达-IMU 外参(r_il/t_il)。
/// 用 std::cout + endl (ROS_INFO 在 roslaunch 下是块缓冲的, 看不到)。
void printCompatDiagnostics(const std::string& base_yaml, const std::string& injected_yaml) {
    double acc_scale = 1.0;                  // 核心默认 (fast_lio2/map_builder/commons.h:47)
    std::string r_il = "(缺省)", t_il = "(缺省)";
    try {
        // **读注入后的文件**: 那才是核心实际拿到的配置 (基底里的 r_il/t_il 可能已被覆盖)。
        const YAML::Node c = YAML::LoadFile(injected_yaml);
        const YAML::Node inp = (c && c["global"] && c["global"]["input"])
                                   ? c["global"]["input"] : YAML::Node();
        if (inp && inp["acc_scale"]) acc_scale = inp["acc_scale"].as<double>(acc_scale);
        else if (c && c["acc_scale"]) acc_scale = c["acc_scale"].as<double>(acc_scale);
        // 安装外参只从 global.extrinsics 读 (2026-12-09, 与核心读取位置一致);
        // 旧位置 (根节点 r_il/t_il、mapping.frontend 下同名键) 不再读。
        const YAML::Node gext = (c && c["global"] && c["global"]["extrinsics"])
                                    ? c["global"]["extrinsics"] : YAML::Node();
        const YAML::Node rnode = gext ? gext["imu_lidar_rotation"] : YAML::Node();
        const YAML::Node tnode = gext ? gext["imu_lidar_translation"] : YAML::Node();
        if (rnode) r_il = YAML::Dump(rnode);
        if (tnode) t_il = YAML::Dump(tnode);
    } catch (const std::exception& e) {
        ROS_WARN_STREAM("[slam_algo] compat diagnostics: cannot read base yaml (" << e.what() << ")");
    }
    std::cout << "[compat] core yaml = " << injected_yaml << std::endl;
    std::cout << "[compat] effective acc_scale=" << acc_scale << " r_il=" << r_il
              << " t_il=" << t_il << std::endl;

    if (std::fabs(acc_scale - 1.0) < 1e-12) {
        std::cout << "[compat] INFO acc_scale=1.0（本车万集 IMU 实测为 m/s^2；"
                     "若换用 g 单位传感器需改为 9.81）" << std::endl;
    }
}

} // namespace

// ---------- 配置装配的三个入口 (构造函数只负责按顺序调用) ----------

void SlamAlgorithm::applySiteConfig() {
    // 出厂默认 = ~config_file (或 ~config_path) 指的文件; 没给就回到包里的 default.yaml。
    // 留在上一轮生成的文件上时不能当基底 —— 与 prepareCoreConfig() 的判断保持一致。
    const bool param_empty = config_path_.empty();
    if (param_empty || config_path_.find("compat_legacy.yaml") != std::string::npos ||
        config_path_.find("core_extrinsic.yaml") != std::string::npos) {
        factory_config_path_ = ros::package::getPath("rosiwit_slam_ros1") + "/config/default.yaml";
        if (param_empty) {
            ROS_WARN_STREAM("[slam_algo] ROS1 输入: ~config_file 未设置, 核心 YAML 回落到 "
                            << factory_config_path_);
        }
    } else {
        factory_config_path_ = config_path_;
    }
    // 现场配置: 机器自带的覆盖文件 (默认 config.yaml), 随机器走、不随版本刷掉。
    // 位置优先取 ROS 参数 ~external_config (兼容旧参数 ~site_config; 空串 = 不用);
    // 否则取出厂默认 global.external_config, 缺省回落到 kDefaultSiteConfigPath。
    if (pnh_.hasParam("external_config")) {
        pnh_.param<std::string>("external_config", site_config_location_, "");
    } else if (pnh_.hasParam("site_config")) {
        pnh_.param<std::string>("site_config", site_config_location_, "");
    } else {
        site_config_location_ = externalConfigPathFromFactory(factory_config_path_,
                                                              kDefaultSiteConfigPath);
    }

    std::string error;
    // 合并结果放内存盘 (tmpfs): 核心每次重建都会重读这个路径
    config_path_ = materializeEffectiveConfig(factory_config_path_, site_config_location_,
                                              "/dev/shm/rosiwit_slam", site_report_, error);

    // 结果必须打日志 (std::cout + endl: roslaunch 下 ROS_INFO 是块缓冲的): 现场靠它确认"到底生效了什么"。
    std::cout << "[slam_algo] config: factory=" << factory_config_path_
              << " | site=" << (site_report_.path.empty() ? "(none)" : site_report_.path)
              << " state=" << (site_report_.state == SiteConfigReport::State::Applied ? "applied"
                              : site_report_.state == SiteConfigReport::State::Invalid ? "INVALID" : "none")
              << " applied=" << site_report_.applied
              << " unknown=" << site_report_.unknownKeys.size()
              << " rejected=" << site_report_.rejected.size()
              << " notes=" << site_report_.notes.size()
              << " -> effective=" << config_path_ << std::endl;
    for (const auto& k : site_report_.unknownKeys) {
        ROS_WARN_STREAM("[slam_algo] config: site key not in factory defaults (typo?): " << k);
    }
    for (const auto& r : site_report_.rejected) {
        ROS_ERROR_STREAM("[slam_algo] config: key rejected: " << r);
    }
    for (const auto& n : site_report_.notes) {
        ROS_WARN_STREAM("[slam_algo] config: " << n);
    }
    for (const auto& ig : site_report_.ignored) {
        ROS_WARN_STREAM("[slam_algo] config: more than one site config file, ignored: " << ig);
    }
    if (site_report_.state == SiteConfigReport::State::Invalid) {
        ROS_ERROR_STREAM("[slam_algo] config: site config is INVALID (" << site_report_.path
                         << "): " << site_report_.error << " -> using factory defaults");
    }
    if (!error.empty()) {
        ROS_ERROR_STREAM("[slam_algo] config: cannot write the effective config (" << error
                         << ") -> using factory defaults");
    }
}

void SlamAlgorithm::initCalibrationConfig() {
    pnh_.param<bool>("online_calibration", online_calib_enabled_, true);
    bool calib_apply = false;
    pnh_.param<bool>("online_calibration_apply", calib_apply, false);
    rosiwit_slam::CalibrationApplyConfig calib_cfg;
    calib_cfg.enabled = calib_apply;
    pnh_.param<double>("calib_min_confidence", calib_cfg.min_confidence, 0.60);
    pnh_.param<int>("calib_stable_windows", calib_cfg.stable_windows, 3);
    pnh_.param<int>("calib_rollback_windows", calib_cfg.rollback_windows, 3);
    pnh_.param<double>("calib_max_time_offset", calib_cfg.max_time_offset, 0.05);
    pnh_.param<double>("calib_max_yaw_offset", calib_cfg.max_yaw_offset, 0.15);
    pnh_.param<double>("calib_max_step", calib_cfg.max_step, 0.01);
    calib_controller_.setConfig(calib_cfg);
}

void SlamAlgorithm::loadInputConfig(bool& vo_enabled, bool& odom_enabled,
                                        bool& absolute_enabled) {
    pnh_.param<std::string>("config_file", config_path_, "");
    if (config_path_.empty()) pnh_.param<std::string>("config_path", config_path_, "");
    applySiteConfig();   // 出厂默认 + 现场配置 -> config_path_ 指向实际生效的文件

    cfg_.imu_topic   = "/imu";
    cfg_.lidar_topic = "/velodyne_points";
    cfg_.body_frame  = "base_link";
    cfg_.world_frame = "odom";
    cfg_.scan_period_ms = 100.0f;
    cfg_.lidar_filter_num = 3;
    cfg_.lidar_min_range = 0.5;
    cfg_.lidar_max_range = 100.0;
    // 三个开关由参数带回调用方 (构造函数), 这里不再重复声明
    vo_enabled = odom_enabled = absolute_enabled = false;
    vo_odom_enabled_ = false;
    fisheye_vo_enabled_ = false;
    if (!config_path_.empty()) {
        try {
            YAML::Node c = YAML::LoadFile(config_path_);
            if (c) {
                const YAML::Node glob = c["global"];
                const YAML::Node inp = (glob && glob["input"]) ? glob["input"] : YAML::Node();
                const YAML::Node frames = (glob && glob["frames"]) ? glob["frames"] : YAML::Node();
                auto gi = [&](const char* key) -> YAML::Node {
                    if (inp && inp[key]) return inp[key];
                    return c[key];
                };
                auto gf = [&](const char* key) -> YAML::Node {
                    if (frames && frames[key]) return frames[key];
                    return c[key];
                };
                cfg_.imu_topic   = gi("imu_topic").as<std::string>(cfg_.imu_topic);
                cfg_.lidar_topic = gi("lidar_topic").as<std::string>(cfg_.lidar_topic);
                cfg_.body_frame  = gf("body_frame").as<std::string>(cfg_.body_frame);
                cfg_.world_frame = gf("world_frame").as<std::string>(cfg_.world_frame);
                cfg_.scan_period_ms = gi("scan_period_ms").as<float>(cfg_.scan_period_ms);
                cfg_.gyro_spike_max = gi("gyro_spike_max").as<double>(cfg_.gyro_spike_max);
                cfg_.imu_acc_min = gi("imu_acc_min").as<double>(cfg_.imu_acc_min);
                cfg_.imu_acc_max = gi("imu_acc_max").as<double>(cfg_.imu_acc_max);
                cfg_.acc_scale = gi("acc_scale").as<double>(cfg_.acc_scale);
                // 原本在 legacy JSON 的项: 现在只认 YAML (不再兼容旧键名)
                cfg_.rt_grid_map_publish_hz =
                    gi("rt_grid_map_publish_hz").as<double>(cfg_.rt_grid_map_publish_hz);
                if (glob && glob["debug_publish"]) cfg_.debug_publish = glob["debug_publish"].as<bool>();
                if (glob && glob["is_debug"])      cfg_.is_debug = glob["is_debug"].as<bool>();
                if (glob) {
                    const YAML::Node startup = glob["startup_mode"];
                    const YAML::Node legacy = glob["pipeline_mode"];
                    if (startup) {
                        cfg_.slam_init_type =
                            startup.as<std::string>(cfg_.slam_init_type);
                    } else if (legacy) {
                        cfg_.slam_init_type =
                            legacy.as<std::string>(cfg_.slam_init_type);
                        ROS_WARN("[rosiwit_slam_ros1] global.pipeline_mode is deprecated; "
                                 "use global.startup_mode");
                    }
                }
                if (frames && frames["use_tf"]) cfg_.use_tf = frames["use_tf"].as<bool>();
                cfg_.lidar_filter_num = gi("lidar_filter_num").as<int>(cfg_.lidar_filter_num);
                cfg_.lidar_min_range = gi("lidar_min_range").as<double>(cfg_.lidar_min_range);
                cfg_.lidar_max_range = gi("lidar_max_range").as<double>(cfg_.lidar_max_range);
                // 机身自过滤: mapping.frontend.self_filter.*
                const YAML::Node frontend =
                    (c["mapping"] && c["mapping"]["frontend"])
                        ? c["mapping"]["frontend"] : YAML::Node();
                const YAML::Node sf =
                    (frontend && frontend["self_filter"])
                        ? frontend["self_filter"] : YAML::Node();
                if (sf) {
                    cfg_.self_filter_enabled = sf["enabled"].as<bool>(cfg_.self_filter_enabled);
                    cfg_.self_x_min = sf["x_min"].as<double>(cfg_.self_x_min);
                    cfg_.self_x_max = sf["x_max"].as<double>(cfg_.self_x_max);
                    cfg_.self_y_min = sf["y_min"].as<double>(cfg_.self_y_min);
                    cfg_.self_y_max = sf["y_max"].as<double>(cfg_.self_y_max);
                    cfg_.self_z_min = sf["z_min"].as<double>(cfg_.self_z_min);
                    cfg_.self_z_max = sf["z_max"].as<double>(cfg_.self_z_max);
                }
                cfg_.odom_topic = gi("odom_topic").as<std::string>(cfg_.odom_topic);
                vo_odom_topic_ = gi("vo_odom_topic").as<std::string>(vo_odom_topic_);
                vo_odom_enabled_ = gi("use_vo_odom").as<bool>(vo_odom_enabled_);
                fisheye_vo_topic_ =
                    gi("fisheye_vo_topic").as<std::string>(fisheye_vo_topic_);
                fisheye_vo_enabled_ =
                    gi("use_fisheye_vo").as<bool>(fisheye_vo_enabled_);
                if (c["localization"] && c["localization"]["absolute"]) {
                    const YAML::Node a = c["localization"]["absolute"];
                    cfg_.absolute_topic = a["topic"].as<std::string>(cfg_.absolute_topic);
                    absolute_enabled = a["enabled"].as<bool>(false);
                }
                const YAML::Node vision = glob && glob["vision"] ? glob["vision"] : c["vision"];
                if (vision) {
                    vo_enabled = vision["enabled"].as<bool>(false);
                    cfg_.vo_topic = vision["vo_topic"].as<std::string>(cfg_.vo_topic);
                }
                odom_enabled = (inp && inp["use_odom"])
                                   ? inp["use_odom"].as<bool>(false)
                                   : c["enable_odom"].as<bool>(false);
                // 定位链路 odom 单一开关: localization.odom_mode=fuse 也要求订阅,
                // 否则只写 odom_mode 会静默没有数据 (与 ROS2 薄层一致).
                if (!odom_enabled && c["localization"] && c["localization"]["odom_mode"]) {
                    const std::string om =
                        c["localization"]["odom_mode"].as<std::string>("none");
                    odom_enabled = (om == "fuse");
                }
            }
        } catch (const std::exception& e) {
            ROS_WARN("[rosiwit_slam_ros1] config parse error: %s", e.what());
        }
    }
}

void SlamAlgorithm::prepareCoreConfig() {
    pnh_.param<std::string>("lidar_frame", mount_lidar_frame_, mount_lidar_frame_);
    pnh_.param<std::string>("imu_frame", mount_imu_frame_, mount_imu_frame_);
    pnh_.param<std::string>("base_frame", mount_base_frame_, mount_base_frame_);

    // ---- 外参 (TF) 与给核心的 override YAML ----
    // 输入话题、自过滤、debug/TF 开关都来自同一份 YAML (见 loadInputConfig);
    // 不再读 legacy 的 slam_conf.json / sensor_config.json。
    {
        // ---- M8: 给核心注入 map_directory: "/" 的 override YAML ----
        std::string base = config_path_;
        // 某些现场 launch 会把 config_file 留在上一轮生成的 override 上; 不能把它当基底,
        // 否则新参数(如 self_filter / realtime_post_pipeline)永远写不进核心 YAML.
        if (base.empty() || base.find("compat_legacy.yaml") != std::string::npos ||
            base.find("core_extrinsic.yaml") != std::string::npos) {
            base = ros::package::getPath("rosiwit_slam_ros1") + "/config/default.yaml";
            if (config_path_.empty()) {
                ROS_WARN_STREAM("[slam_algo] ROS1 输入: ~config_file 未设置, 核心 YAML 回落到 "
                                << base);
            }
        }
        // 雷达-IMU 外参: 优先按 TF / 同名帧自动推导; 推不出来就保留基底配置里的值。
        Eigen::Matrix3d r_il = Eigen::Matrix3d::Identity();
        Eigen::Vector3d t_il = Eigen::Vector3d::Zero();
        std::string extr_src;
        // 未指定覆盖方式或 TF 缺失时保留有效 YAML，避免用默认单位阵冲掉分置外参。
        Eigen::Matrix3d cfg_r = Eigen::Matrix3d::Identity();
        Eigen::Vector3d cfg_t = Eigen::Vector3d::Zero();
        try {
            const auto config = YAML::LoadFile(base);
            if (config["global"] && config["global"]["extrinsics"]) {
                const auto ext = config["global"]["extrinsics"];
                const auto rot = ext["imu_lidar_rotation"];
                const auto trans = ext["imu_lidar_translation"];
                if (rot && rot.IsSequence() && rot.size() == 9) {
                    for (int i = 0; i < 9; ++i) cfg_r(i / 3, i % 3) = rot[i].as<double>();
                    if (trans && trans.IsSequence() && trans.size() == 3)
                        for (int i = 0; i < 3; ++i) cfg_t(i) = trans[i].as<double>();
                }
            }
        } catch (const YAML::Exception& e) {
            ROS_ERROR_STREAM("[slam_algo] invalid extrinsics in " << base << ": " << e.what());
            // 保留原文件供核心 init 走既有错误处理，不注入半解析的安装变换。
            config_path_ = base;
            return;
        }
        const bool have_extr = pnh_.hasParam("extrinsic_frame_fix") &&
                               computeXz3dExtrinsic(r_il, t_il, extr_src);
        if (!have_extr) {
            r_il = cfg_r;
            t_il = cfg_t;
            extr_src = "config (core yaml)";
        }
        const bool override_il = !r_il.isApprox(cfg_r, 1e-9) || !t_il.isApprox(cfg_t, 1e-9);
        // base_link <- imu/lidar 先取一次(TF): 输出换算与 BBS 投影都要用.
        computeBaseFrames(/*blocking=*/true);
        // 实验开关: 在 TF 得到的安装旋转上叠加一个固定旋转 (排查 URDF/地图/驱动问题时用)。
        // ⚠ 2026-10-17 实测定案: 默认必须全 0, 平时**不许**带任何 extra:
        //   - IMU 静止重力 = [-0.02, 0.66, 0.75](传感器系), 与 URDF 原始 rpy(41.67/1.82/89.89) 的预测完全一致;
        //   - 原始点云用 R_orig 投到车体系后地面为 -0.93m 紧贴薄层(=安装高度), 叠 Rx90 则无地面层;
        //   - 旧图 AAA 世界系斜 59.8°(关键帧 z 漂到 69m), 当年"Rx90 使 BBS 0.598→0.9958"是在那张废图上
        //     得出的错误结论 —— Rx90 补偿的是坏地图的倾斜, 不是驱动/安装。DDD/FFF 图已水平, 无需任何 extra。
        //   - 另: rosrun 的 _param 会留在参数服务器上不随节点退出而清除(实测踩坑), 排查后必须
        //     `rosparam delete /xz_3d_slam_node/mount_extra_{roll,pitch,yaw}_deg`。
        double ex_roll = 0.0, ex_pitch = 0.0, ex_yaw = 0.0;
        pnh_.param<double>("mount_extra_roll_deg", ex_roll, ex_roll);
        pnh_.param<double>("mount_extra_pitch_deg", ex_pitch, ex_pitch);
        pnh_.param<double>("mount_extra_yaw_deg", ex_yaw, ex_yaw);
        const RigidTransform base_lidar = baseLidar();
        Eigen::Matrix3d r_bl_used = base_lidar.R;
        if (base_lidar.valid && (std::fabs(ex_roll) + std::fabs(ex_pitch) + std::fabs(ex_yaw) > 1e-9)) {
            const Eigen::Matrix3d R_ex =
                (Eigen::AngleAxisd(ex_yaw * M_PI / 180.0, Eigen::Vector3d::UnitZ())
                 * Eigen::AngleAxisd(ex_pitch * M_PI / 180.0, Eigen::Vector3d::UnitY())
                 * Eigen::AngleAxisd(ex_roll * M_PI / 180.0, Eigen::Vector3d::UnitX()))
                    .toRotationMatrix();
            r_bl_used = R_ex * base_lidar.R;
            std::cout << "[compat] mount extra rpy(deg)=[" << ex_roll << " " << ex_pitch
                      << " " << ex_yaw << "] applied (experimental)" << std::endl;
        }
        // 配准、发布与建图前端共用生效外参。运行时覆盖只写临时配置。
        config_path_ = base;
        // 安装外参只有一个来源 (URDF/TF/启动参数): 保存下来, 建核心/重建核心后注入.
        // 高度带裁剪用 base_footprint<-lidar (地面 z=0), 与位姿 z 无关.
        const RigidTransform bf = baseFootprintLidar();
        mount_r_bl_ = bf.valid ? bf.R : r_bl_used;
        mount_t_bl_ = bf.valid ? bf.t : base_lidar.t;
        mount_r_il_ = r_il;
        mount_t_il_ = t_il;
        mount_valid_ = bf.valid || base_lidar.valid;
        // 建图 planar.sensor_height 按 TF 推导 (2026-12-10): footprint <- IMU (核心状态原点) 的离地高度写进核心
        // 要读的配置, 优先于 yaml 里的值 (materializeConfigWithSensorHeight, 见 engine/site_config.h)。
        // bf 是 footprint <- lidar, 再右乘 lidar <- imu (= (imu <- lidar)^-1); 外参是默认的单位阵时就是 bf.t.z()。
        // 高度非正 (TF 写反 / 帧接错) 或没有 TF 时不写, 核心用 yaml 里的 mapping.frontend.planar.sensor_height。
        {
            std::string lidar_frame = "lidar", base_frame = "base_footprint";   // 与 baseFootprintLidar() 读的是同一组参数
            pnh_.param<std::string>("lidar_frame", lidar_frame, lidar_frame);
            pnh_.param<std::string>("base_frame", base_frame, base_frame);
            // 没有 footprint 帧时 baseFootprintLidar() 会退回 "base_link <- lidar + 0.07" 的估算 (写死的 7cm,
            // 不是 TF)。估算值不当离地高度: 它会以最高优先级盖掉现场配置里的 sensor_height, 日志还说是 TF。
            // 高度公式与可用范围见 engine/sensor_height.h。
            const bool bf_is_tf = bf.valid && !baseFootprintLidarIsFallback();
            const double h_raw = bf_is_tf ? sensorHeightAboveFootprint(bf.R, bf.t, mount_r_il_, mount_t_il_) : 0.0;
            const bool h_usable = usableSensorHeight(h_raw);
            const double h = h_usable ? h_raw : 0.0;
            std::cout << "[planar] sensor_height=";
            if (h > 0.0 || override_il) {
                std::string inject_err;
                config_path_ = materializeConfigWithSensorHeight(
                    base, h, "/dev/shm/rosiwit_slam", inject_err,
                    override_il ? &r_il : nullptr, override_il ? &t_il : nullptr);
                if (!inject_err.empty()) {
                    if (override_il) {
                        // 回退到同一份配置，不能让建图前端和定位使用不同的外参。
                        mount_r_il_ = r_il = cfg_r;
                        mount_t_il_ = t_il = cfg_t;
                        extr_src = "config (runtime override failed)";
                    }
                    std::cout << "config (runtime override failed: " << inject_err << ")";
                } else if (h > 0.0) {
                    std::cout << h << " (TF " << base_frame << "<-" << lidar_frame << ")";
                } else {
                    std::cout << "config (only IMU-lidar extrinsics overridden)";
                }
            } else if (bf_is_tf) {
                std::cout << "config (TF " << base_frame << " <- " << lidar_frame << " 给出的高度 " << h_raw
                          << " 不可用 (要在 " << kMinSensorHeight << " ~ " << kMaxSensorHeight << " m 之间), 不注入)";
            } else if (bf.valid) {
                // 走到这里 = 回退估算 (bf_is_tf 为假而 bf.valid 为真)
                std::cout << "config (TF 里没有 " << base_frame << " 帧; \"base_link + 0.07\" 的回退估算不是 TF,"
                             " 不当作离地高度)";
            } else {
                std::cout << "config (TF " << base_frame << " <- " << lidar_frame << " unavailable)";
            }
            std::cout << " -> mapping.frontend.planar.sensor_height" << std::endl;
        }
        try {
            const YAML::Node cy = YAML::LoadFile(base);
            auto max_diff = [](const YAML::Node& n, const Eigen::Matrix3d& M) -> double {
                if (!n || !n.IsSequence() || n.size() != 9) return -1.0;
                double d = 0.0;
                for (int i = 0; i < 9; ++i)
                    d = std::max(d, std::fabs(n[i].as<double>() - M(i / 3, i % 3)));
                return d;
            };
            // 配置里的安装外参只看 global.extrinsics (与核心读取位置一致); 旧位置不再读。
            const YAML::Node gext = (cy["global"] && cy["global"]["extrinsics"])
                                        ? cy["global"]["extrinsics"] : YAML::Node();
            const double d_il = have_extr
                ? max_diff(gext ? gext["imu_lidar_rotation"] : YAML::Node(), r_il) : -1.0;
            const YAML::Node mount_node = (gext && gext["mount_r_base_lidar"]) ? gext["mount_r_base_lidar"]
                                                                 : (gext ? gext["bbs_mount_r"] : YAML::Node());
            const double d_bl = base_lidar.valid ? max_diff(mount_node, r_bl_used) : -1.0;
            if (d_il >= 0.0 && d_il > 0.02)
                std::cout << "[compat] WARN global.extrinsics.imu_lidar_rotation(yaml) vs TF max diff=" << d_il
                          << " -> 已按运行时外参生成生效配置" << std::endl;
            if (d_bl >= 0.0 && d_bl > 0.02)
                std::cout << "[compat] WARN mount_r_base_lidar(yaml) vs TF max diff=" << d_bl
                          << " -> 安装姿态参数与 URDF/TF 不一致 (偏航轴按运行时安装外参计算)"
                          << std::endl;
        } catch (const std::exception&) {
            // yaml 读失败不阻塞启动: 核心自己会报错
        }
        std::cout << "[compat] extrinsic source = " << extr_src << std::endl;
        if (have_extr) {
            char eb[320];
            std::snprintf(eb, sizeof(eb),
                          "[compat] r_il(t_il) = [%.6f %.6f %.6f | %.6f %.6f %.6f | %.6f %.6f %.6f] t=[%.6f %.6f %.6f]",
                          r_il(0,0), r_il(0,1), r_il(0,2), r_il(1,0), r_il(1,1), r_il(1,2),
                          r_il(2,0), r_il(2,1), r_il(2,2), t_il.x(), t_il.y(), t_il.z());
            std::cout << eb << std::endl;
        }
        printCompatDiagnostics(base, config_path_);
    }
}

} // namespace rosiwit_slam_ros1
