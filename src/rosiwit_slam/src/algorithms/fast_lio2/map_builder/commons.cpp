#include "commons.h"

#include <cmath>

#ifndef YAML_CPP_DISABLED
#include <yaml-cpp/yaml.h>
#endif

bool parseFastLio2Config(const std::string& config_path, Config& out_cfg) {
#ifndef YAML_CPP_DISABLED
    try {
        YAML::Node config = YAML::LoadFile(config_path);
        if (!config) return false;
        // 建图参数标准层级：mapping.frontend.*；旧配置/ROS2 配置仍回退根节点。
        const YAML::Node frontend =
            (config["mapping"] && config["mapping"]["frontend"])
                ? config["mapping"]["frontend"] : config;
        auto get = [&](const char* key) -> YAML::Node {
            if (frontend[key]) return frontend[key];
            return config[key];
        };
        auto get_alias = [&](const char* key, const char* legacy) -> YAML::Node {
            if (frontend[key]) return frontend[key];
            if (frontend[legacy]) return frontend[legacy];
            if (config[key]) return config[key];
            return config[legacy];
        };
        // 安装外参只从 global.extrinsics 读 (2026-12-09): 它是建图前端 / 定位管线 / livo 共用的标定量,
        // 不做新旧位置回退 —— 根节点 r_il/t_il/esti_il、mapping.frontend 下同名键都不再读。
        // 没有时保持代码默认 (单位阵 / 零 / 不在线估计)。
        const YAML::Node gext = (config["global"] && config["global"]["extrinsics"])
                                    ? config["global"]["extrinsics"] : YAML::Node();
        auto get_ext = [&](const char* key) -> YAML::Node {
            return (gext && gext[key]) ? gext[key] : YAML::Node();
        };
        // 输入类参数既可在 mapping.frontend，也可在 global.input。
        const YAML::Node gin = (config["global"] && config["global"]["input"])
                                   ? config["global"]["input"] : YAML::Node();
        auto get_input = [&](const char* key, const char* legacy) -> YAML::Node {
            if (frontend[key]) return frontend[key];
            if (frontend[legacy]) return frontend[legacy];
            if (gin && gin[key]) return gin[key];
            if (gin && gin[legacy]) return gin[legacy];
            if (config[key]) return config[key];
            return config[legacy];
        };
        // 旧键 (与定位同义不同名, 2026-12-10 已废弃): 只告警, 不读取。三个旧位置
        // (mapping.frontend / global.input / 根节点) 里出现任何一处都提示一次, 并给出新键名。
        auto warnDeprecated = [&](const char* key, const char* replacement) {
            if (frontend[key] || (gin && gin[key]) || config[key]) {
                std::cerr << "[FastLio2 Config] WARN: 旧键 '" << key << "' 已废弃, 不读取; 改用 "
                          << replacement << std::endl;
            }
        };
        warnDeprecated("imu_init_samples", "mapping.frontend.imu_calib_samples");
        warnDeprecated("imu_init_num", "mapping.frontend.imu_calib_samples");
        warnDeprecated("wheel_min_span", "mapping.frontend.odom_vel_min_span");
        warnDeprecated("wheel_max_span", "mapping.frontend.odom_vel_max_span");
        warnDeprecated("planar_lock_enable", "mapping.frontend.planar.mode: lock_zrp");
        warnDeprecated("planar_lock_z", "mapping.frontend.planar.z (+ sensor_height)");
        warnDeprecated("planar_lock_roll_pitch", "mapping.frontend.planar.mode: lock_zrp (恒锁 roll/pitch)");
        warnDeprecated("ground_follow_z", "mapping.frontend.planar.mode: ground_plane");
        warnDeprecated("init_z", "mapping.frontend.planar.sensor_height");
        // 新块只从 mapping.frontend.planar 读。放错位置不读, 但要指出该放哪 —— 旧键以前就住在 global.input,
        // 放错是很自然的失误; 不提示的话现场以为锁了地面, 实际没锁。
        auto warnMisplacedPlanar = [&](const char* where, const YAML::Node& parent) {
            if (parent && parent["planar"]) {
                std::cerr << "[FastLio2 Config] WARN: " << where << " 下有 planar 块, 但建图只从 "
                             "mapping.frontend.planar 读 (mode / z / sensor_height); 这一处不生效" << std::endl;
            }
        };
        if (gin) warnMisplacedPlanar("global.input", gin);
        {
            const YAML::Node root = config;   // const 视图: 查缺失键不会顺手创建
            warnMisplacedPlanar("根节点", root);
            if (root["frontend"]) warnMisplacedPlanar("根节点 frontend", root["frontend"]);
        }
        // 地面/姿态约束 (2026-12-10): 键名与定位的 localization.planar.* 一致, 语义见 Config::planar_mode。
        // 只从 mapping.frontend.planar 读 (不放 global.input / 根节点); 上面的旧键不读、不回退。
        const YAML::Node planar = (config["mapping"] && config["mapping"]["frontend"] &&
                                   config["mapping"]["frontend"]["planar"])
                                      ? config["mapping"]["frontend"]["planar"] : YAML::Node();
        // 形状不对 (标量 / 序列) 要指明键: 解析器外层的 catch 会吞掉异常文本, 不处理的话现场只看到
        // "init failed" 却不知道是哪个键 (整条 pipeline 连定位一起起不来)。空块 = 什么都没配, 按默认走。
        if (planar && !planar.IsNull() && !planar.IsMap()) {
            std::cerr << "[FastLio2 Config] mapping.frontend.planar 必须是映射 (mode / z / sensor_height), 现在是"
                      << (planar.IsSequence() ? "序列" : "标量 '" + planar.Scalar() + "'") << std::endl;
            return false;
        }
        if (planar) {
            if (planar["mode"]) {
                if (!planar["mode"].IsScalar()) {
                    std::cerr << "[FastLio2 Config] mapping.frontend.planar.mode 没有取值"
                                 " (可选 none | lock_zrp | ground_plane)" << std::endl;
                    return false;
                }
                out_cfg.planar_mode = planar["mode"].as<std::string>();
            }
            // 数值键写坏了 (nan / inf / 文字 / 空) 要指明是哪个键: 这个值每帧直接写进状态, 不能静默失败。
            auto readDouble = [&](const char* key, double& out) -> bool {
                if (!planar[key]) return true;
                try {
                    out = planar[key].as<double>();
                } catch (const std::exception& e) {
                    std::cerr << "[FastLio2 Config] mapping.frontend.planar." << key << " 不是数字 ('"
                              << (planar[key].IsScalar() ? planar[key].Scalar() : std::string("<空>"))
                              << "'): " << e.what() << std::endl;
                    return false;
                }
                // YAML 原生写法 (.nan / .inf / -.inf —— yaml-cpp 的 emitter 输出非有限 double 用的就是它) 能被
                // as<double>() 解开: 非有限值写进状态会把整个状态变成 NaN, 在这里挡住。
                if (!std::isfinite(out)) {
                    std::cerr << "[FastLio2 Config] mapping.frontend.planar." << key << " 不是有限数字 ('"
                              << planar[key].Scalar() << "'): nan / inf 会把整个状态带坏" << std::endl;
                    return false;
                }
                return true;
            };
            if (!readDouble("z", out_cfg.planar_z) ||
                !readDouble("sensor_height", out_cfg.planar_sensor_height))
                return false;
        }
        // 枚举外的值报错, 不静默当成 none: 否则现场以为锁了地面, 实际没锁 (定位侧的 mount_lock / scan_plane
        // 是另一套机制, 建图不支持)。
        if (out_cfg.planar_mode != "none" && out_cfg.planar_mode != "lock_zrp" &&
            out_cfg.planar_mode != "ground_plane") {
            std::cerr << "[FastLio2 Config] mapping.frontend.planar.mode '" << out_cfg.planar_mode
                      << "' 不认识 (可选 none | lock_zrp | ground_plane)" << std::endl;
            return false;
        }
        // lock_zrp 需要正的离地高度: 否则 IMU body 被锁在 z<=0, 地面建在 "-安装高度", 与定位的 lock_zrp
        // (车体在安装高度) 差一个安装高度。没有可用的高度 (没有 TF、配置里也没给) 时不能照锁, 也不报错 ——
        // pipeline 一启动就创建建图前端, 解析失败会让整条 pipeline (连定位) 起不来 (2026-12-10 容器实测)。
        // 打一条醒目告警, 按 none 处理。
        if (out_cfg.planar_mode == "lock_zrp" && !(planarBodyZ(out_cfg) > 0.0)) {
            std::cerr << "[FastLio2 Config] WARN: mapping.frontend.planar.mode=lock_zrp 但没有可用的离地高度"
                         " (z + sensor_height = " << planarBodyZ(out_cfg) << " <= 0; 实机由 ROS 层按 TF 注入"
                         " sensor_height, 没有 TF 时要在配置里给)。照锁会把地面建在 \"-安装高度\", 按 none 处理"
                         " (不约束)。" << std::endl;
            out_cfg.planar_mode = "none";
        }

        out_cfg.lidar_filter_num = get_input("lidar_filter_num","lidar_filter_num").as<int>(out_cfg.lidar_filter_num);
        out_cfg.lidar_min_range  = get_input("lidar_min_range","lidar_min_range").as<double>(out_cfg.lidar_min_range);
        out_cfg.lidar_max_range  = get_input("lidar_max_range","lidar_max_range").as<double>(out_cfg.lidar_max_range);
        out_cfg.scan_resolution  = get_input("scan_voxel","scan_resolution").as<double>(out_cfg.scan_resolution);
        const YAML::Node gmap = (config["global"] && config["global"]["map"])
                                    ? config["global"]["map"] : YAML::Node();
        // global.map.voxel_resolution 是 3D 点云地图分辨率; 2D 栅格分辨率在 mapping.grid.resolution.
        out_cfg.map_resolution   = (gmap && gmap["voxel_resolution"])
                                       ? gmap["voxel_resolution"].as<double>()
                                       : out_cfg.map_resolution;
        out_cfg.cube_len         = get_alias("local_map_size","cube_len").as<double>(out_cfg.cube_len);
        out_cfg.det_range        = get_alias("detection_range","det_range").as<double>(out_cfg.det_range);
        out_cfg.move_thresh      = get_alias("map_move_threshold","move_thresh").as<double>(out_cfg.move_thresh);
        out_cfg.na               = get_alias("acc_noise","na").as<double>(out_cfg.na);
        out_cfg.ng               = get_alias("gyro_noise","ng").as<double>(out_cfg.ng);
        out_cfg.nba              = get_alias("acc_bias_random_walk","nba").as<double>(out_cfg.nba);
        out_cfg.nbg              = get_alias("gyro_bias_random_walk","nbg").as<double>(out_cfg.nbg);
        out_cfg.acc_scale        = get_input("acc_scale","acc_scale").as<double>(out_cfg.acc_scale);
        {
            // odom_mode 属于建图链路, 从 mapping 节点读; 兼容旧位置 global.input.
            const YAML::Node gmap_node = config["mapping"];
            std::string om = "";
            if (gmap_node && gmap_node["odom_mode"])
                om = gmap_node["odom_mode"].as<std::string>();
            else
                om = get_input("odom_mode", "odom_mode").as<std::string>("");
            // 取值 none | fuse | factor. gate (用轮速去卡激光更新) 已删除, 报错并按 none 处理.
            // 没写这个键是合法的 (旧配置 / 没有轮速的设备): 静默按 none.
            if (om.empty()) {
                om = "none";
            } else if (om != "fuse" && om != "factor" && om != "none") {
                std::cerr << "[FastLio2 Config] mapping.odom_mode '" << om << "'"
                          << (om == "gate" ? " 已删除 (用轮速去卡激光更新属于门控)" : " 不认识")
                          << ", 按 none 处理 (可选 none | fuse | factor)" << std::endl;
                om = "none";
            }
            out_cfg.odom_mode = om;
            out_cfg.odom_fuse = (om == "fuse");
            out_cfg.wheel_speed_sigma = get("wheel_speed_sigma").as<double>(out_cfg.wheel_speed_sigma);
            out_cfg.wheel_zero_sigma = get("wheel_zero_sigma").as<double>(out_cfg.wheel_zero_sigma);
            out_cfg.odom_vel_min_span = get("odom_vel_min_span").as<double>(out_cfg.odom_vel_min_span);
            out_cfg.odom_vel_max_span = get("odom_vel_max_span").as<double>(out_cfg.odom_vel_max_span);
            out_cfg.wheel_stop_span = get("wheel_stop_span").as<double>(out_cfg.wheel_stop_span);
            out_cfg.wheel_min_speed = get("wheel_min_speed").as<double>(out_cfg.wheel_min_speed);
            out_cfg.scale_lidar_noise_by_residuals =
                get("scale_lidar_noise_by_residuals").as<bool>(out_cfg.scale_lidar_noise_by_residuals);
            // ground_anchor_dt / ground_drift_max / ground_tilt_only 已删除 (2026-12-07, 旧的"锚定平面 +
            // 门控"实现); 配置里残留时静默忽略. ground_vz_sigma 保留键名, 语义改为沿地面法向的速度噪声.
            out_cfg.ground_vz_sigma =
                get("ground_vz_sigma").as<double>(out_cfg.ground_vz_sigma);
            out_cfg.ground_min_range =
                get("ground_min_range").as<double>(out_cfg.ground_min_range);
            out_cfg.ground_max_range =
                get("ground_max_range").as<double>(out_cfg.ground_max_range);
            out_cfg.ground_min_height =
                get("ground_min_height").as<double>(out_cfg.ground_min_height);
            out_cfg.flat_z_max =
                get_input("flat_z_max", "flat_z_max").as<double>(out_cfg.flat_z_max);
            out_cfg.accel_bias_max =
                get_input("accel_bias_max", "accel_bias_max")
                    .as<double>(out_cfg.accel_bias_max);
            out_cfg.physical_clamp_enable =
                get_input("physical_clamp_enable", "physical_clamp_enable")
                    .as<bool>(out_cfg.physical_clamp_enable);
            out_cfg.update_gate_enable =
                get_input("update_gate_enable", "update_gate_enable")
                    .as<bool>(out_cfg.update_gate_enable);
            out_cfg.init_rot_cov =
                get_input("init_rot_cov", "init_rot_cov")
                    .as<double>(out_cfg.init_rot_cov);
            out_cfg.map_insert_max_range =
                get_input("map_insert_max_range", "map_insert_max_range")
                    .as<double>(out_cfg.map_insert_max_range);
            out_cfg.map_insert_spin_range =
                get_input("map_insert_spin_range", "map_insert_spin_range")
                    .as<double>(out_cfg.map_insert_spin_range);
            out_cfg.map_insert_spin_speed =
                get_input("map_insert_spin_speed", "map_insert_spin_speed")
                    .as<double>(out_cfg.map_insert_spin_speed);
            out_cfg.map_insert_spin_yaw_rate =
                get_input("map_insert_spin_yaw_rate", "map_insert_spin_yaw_rate")
                    .as<double>(out_cfg.map_insert_spin_yaw_rate);
        }
        out_cfg.gyro_scale       = get_input("gyro_scale","gyro_scale").as<double>(out_cfg.gyro_scale);
        out_cfg.max_state_velocity =
            get_alias("max_state_velocity","max_state_velocity").as<double>(out_cfg.max_state_velocity);
        out_cfg.imu_calib_samples = get("imu_calib_samples").as<int>(out_cfg.imu_calib_samples);
        out_cfg.imu_static_init = get_input("imu_static_init","imu_static_init").as<bool>(out_cfg.imu_static_init);
        out_cfg.acc_scale_normalize = get_input("acc_scale_normalize","acc_scale_normalize").as<bool>(out_cfg.acc_scale_normalize);
        out_cfg.imu_gap_reset = get_input("imu_gap_reset","imu_gap_reset").as<bool>(out_cfg.imu_gap_reset);
        out_cfg.imu_max_prop_dt = get_input("imu_max_prop_dt","imu_max_prop_dt").as<double>(out_cfg.imu_max_prop_dt);
        out_cfg.near_search_num  = get_alias("nearest_search_points","near_search_num").as<int>(out_cfg.near_search_num);
        out_cfg.ieskf_max_iter   = get_alias("iekf_max_iterations","ieskf_max_iter").as<int>(out_cfg.ieskf_max_iter);
        out_cfg.min_effective_points = get("min_effective_points").as<int>(out_cfg.min_effective_points);
        out_cfg.trace_frames = get("trace_frames").as<bool>(out_cfg.trace_frames);
        out_cfg.official_p_update = get_input("official_p_update","official_p_update").as<bool>(out_cfg.official_p_update);
        out_cfg.degenerate_skip = get_input("degenerate_skip","degenerate_skip").as<bool>(out_cfg.degenerate_skip);
        out_cfg.degenerate_min_effective_points =
            get("degenerate_min_effective_points").as<int>(out_cfg.degenerate_min_effective_points);
        out_cfg.degenerate_ratio = get("degenerate_ratio").as<double>(out_cfg.degenerate_ratio);
        out_cfg.degenerate_gain = get("degenerate_gain").as<double>(out_cfg.degenerate_gain);
    out_cfg.degenerate_eigen_ratio =
        get("degenerate_eigen_ratio").as<double>(out_cfg.degenerate_eigen_ratio);
        out_cfg.gravity_align    = get("gravity_align").as<bool>(out_cfg.gravity_align);
        out_cfg.undistort_enable = get("undistort_enable").as<bool>(out_cfg.undistort_enable);
        out_cfg.esti_il          = get_ext("estimate_imu_lidar_extrinsic").as<bool>(out_cfg.esti_il);

        auto t_il = get_ext("imu_lidar_translation").as<std::vector<double>>(std::vector<double>{0,0,0});
        auto r_il = get_ext("imu_lidar_rotation").as<std::vector<double>>(std::vector<double>{1,0,0,0,1,0,0,0,1});
        if (t_il.size() >= 3 && r_il.size() >= 9) {
            out_cfg.t_il << t_il[0], t_il[1], t_il[2];
            out_cfg.r_il << r_il[0], r_il[1], r_il[2],
                            r_il[3], r_il[4], r_il[5],
                            r_il[6], r_il[7], r_il[8];
        }

        out_cfg.lidar_cov_inv = get_alias("lidar_information_weight","lidar_cov_inv").as<double>(out_cfg.lidar_cov_inv);
        out_cfg.robust_kernel = get("robust_kernel").as<std::string>(out_cfg.robust_kernel);
            out_cfg.enable_genz_weight =
                get_input("enable_genz_weight", "enable_genz_weight").as<bool>(out_cfg.enable_genz_weight);
            out_cfg.genz_planarity_threshold =
                get_input("genz_planarity_threshold", "genz_planarity_threshold").as<double>(out_cfg.genz_planarity_threshold);
            out_cfg.genz_kernel =
                get_input("genz_kernel", "genz_kernel").as<double>(out_cfg.genz_kernel);
        out_cfg.genz_near_dist_sq = get_input("genz_near_dist_sq","genz_near_dist_sq").as<double>(out_cfg.genz_near_dist_sq);
        out_cfg.reuse_correspondences =
            get_input("reuse_correspondences", "reuse_correspondences").as<bool>(out_cfg.reuse_correspondences);
        // genz_point_to_point (点到点开关) 已删除 (2026-12-07): 非平面点在 GenZ 路径下始终走点到点.
        // 现场配置里残留该键时静默忽略 (与已删除的旧轮速键同样处理).
        out_cfg.genz_p2p_cov_scale =
            get_input("genz_p2p_cov_scale", "genz_p2p_cov_scale").as<double>(out_cfg.genz_p2p_cov_scale);
        out_cfg.robust_scale  = get("robust_scale").as<double>(out_cfg.robust_scale);
        out_cfg.robust_floor  = get("robust_floor").as<double>(out_cfg.robust_floor);
        out_cfg.dynamic_removal = get("dynamic_removal").as<bool>(out_cfg.dynamic_removal);
        out_cfg.persist_thresh  = get("persist_thresh").as<int>(out_cfg.persist_thresh);
        out_cfg.persist_window  = get("persist_window").as<int>(out_cfg.persist_window);
        out_cfg.dynamic_residual_thresh = get("dynamic_residual_thresh").as<double>(out_cfg.dynamic_residual_thresh);
        out_cfg.free_space_carving = get("free_space_carving").as<bool>(out_cfg.free_space_carving);
        out_cfg.carve_free_thresh = get("carve_free_thresh").as<int>(out_cfg.carve_free_thresh);
        out_cfg.carve_stride = get("carve_stride").as<int>(out_cfg.carve_stride);
        return true;
    } catch (const std::exception& e) {
        return false;
    }
#else
    (void)config_path;
    (void)out_cfg;
    // yaml-cpp 不可用时使用 Config 结构体默认值，不阻止 FastLIO2 初始化
    return true;
#endif
}

bool esti_plane(PointVec &points, const double &thresh, V4D &out)
{
    Eigen::MatrixXd A(points.size(), 3);
    Eigen::MatrixXd b(points.size(), 1);
    A.setZero();
    b.setOnes();
    b *= -1.0;
    for (size_t i = 0; i < points.size(); i++)
    {
        A(i, 0) = points[i].x;
        A(i, 1) = points[i].y;
        A(i, 2) = points[i].z;
    }
    V3D normvec = A.colPivHouseholderQr().solve(b);
    double norm = normvec.norm();
    out[0] = normvec(0) / norm;
    out[1] = normvec(1) / norm;
    out[2] = normvec(2) / norm;
    out[3] = 1.0 / norm;
    for (size_t j = 0; j < points.size(); j++)
    {
        if (std::fabs(out(0) * points[j].x + out(1) * points[j].y + out(2) * points[j].z + out(3)) > thresh)
        {
            return false;
        }
    }
    return true;
}

float sq_dist(const PointType &p1, const PointType &p2)
{
    return (p1.x - p2.x) * (p1.x - p2.x) + (p1.y - p2.y) * (p1.y - p2.y) + (p1.z - p2.z) * (p1.z - p2.z);
}