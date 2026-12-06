// tools/bench_mapping.cpp
// 离线建图基准: 把 bag 里的 IMU / 点云 / 轮式里程计按录制顺序、在同一个线程里同步喂给核心
// (SlamPipeline —— 与节点同一个核心、同一份点云转换), 不依赖墙钟时序. 改建图前端 (激光-惯性里程计 /
// 轮速融合) 前后, 在同一 bag 上用它比轨迹.
// 可复现性 (2026-12-07 实测): 前端不是逐位确定的 —— ikd-tree 的后台重建线程异步换根, 查询时的树结构
// 随时序变化, 同配置两次运行的差别从 1e-6 rad 起步. 平稳段指标差 <= 0.02; 但滤波器处在"卡住/不卡住"
// 临界点的段落里, 这种差别会被放大成不同结果 (GenZ 点到点残差导致的走廊停滞就是这样: 同配置有的次
// 卡 10 段, 有的次 0 段). 所以一个配置至少跑两次; 结果对微小扰动敏感本身就是缺陷的证据.
//
// 用法: bench_mapping <bag> <config.yaml> <out_prefix> [--start S] [--end S] [--no-odom]
// 输出:
//   <out_prefix>.lio.csv   每帧前端位姿 (未经后端回环修正): t_stamp,t_bag,x,y,z,yaw_rad,pitch_rad,roll_rad (雷达/IMU 系, 世界坐标)
//   <out_prefix>.odom.csv  轮式里程计位姿: t_stamp,t_bag,x,y,yaw_rad (与 /odom 消息一致, odom 系)
//
// 输入转换与节点逐字一致:
//   * 点云: engine/cloud_convert.h (抽稀 / 距离裁剪 / 逐点时间) + base_link 机身盒自过滤
//   * IMU:  加速度合理性窗口 + 陀螺尖峰过滤 (SlamAlgorithm::processImuLocked)
//   * 里程计: T_odom_child * T_child_imu (SlamAlgorithm::onOdomMsg / imuFromChild), TF 取自 bag 的 /tf_static
#include <ros/ros.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2/buffer_core.h>
#include <tf2/exceptions.h>
#include <tf2_msgs/TFMessage.h>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "engine/cloud_convert.h"
#include "interface/frame_utils.h"
#include "slam_core/slam_factory.h"
#include "slam_core/slam_pipeline.h"

using namespace rosiwit_slam;
using rosiwit_slam_ros1::RigidTransform;

namespace {

template <typename T>
T getv(const YAML::Node& n, const char* key, const T& def) {
    if (n && n[key]) {
        try { return n[key].as<T>(); } catch (...) {}
    }
    return def;
}

/// ZYX 欧拉角 (yaw 连续), 与分析脚本里由四元数算 rpy 的约定一致
void writePose(std::FILE* f, double t, const M3D& R, const V3D& p) {
    const double yaw = std::atan2(R(1, 0), R(0, 0));
    const double pitch = std::asin(std::max(-1.0, std::min(1.0, -R(2, 0))));
    const double roll = std::atan2(R(2, 1), R(2, 2));
    std::fprintf(f, "%.4f,%.4f,%.4f,%.4f,%.4f,%.6f,%.6f,%.6f\n", t, t, p.x(), p.y(), p.z(), yaw, pitch, roll);
}

RigidTransform toRigid(const geometry_msgs::TransformStamped& tf) {
    Eigen::Quaterniond q(tf.transform.rotation.w, tf.transform.rotation.x,
                         tf.transform.rotation.y, tf.transform.rotation.z);
    q.normalize();
    RigidTransform out;
    out.set(q.toRotationMatrix(),
            Eigen::Vector3d(tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z));
    return out;
}

}  // namespace

int main(int argc, char** argv) {
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    ros::init(argc, argv, "bench_mapping", ros::init_options::AnonymousName);
    if (argc < 4) {
        std::fprintf(stderr, "usage: bench_mapping <bag> <config.yaml> <out_prefix> [--start S] [--end S] [--no-odom]\n");
        return 1;
    }
    const std::string bag_path = argv[1];
    const std::string cfg_path = argv[2];
    const std::string out_prefix = argv[3];
    double t_start = 0.0, t_end = 1e18;
    bool use_odom = true;
    for (int i = 4; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--start" && i + 1 < argc) t_start = std::atof(argv[++i]);
        else if (a == "--end" && i + 1 < argc) t_end = std::atof(argv[++i]);
        else if (a == "--no-odom") use_odom = false;
    }

    // ---- 节点会读的那几个输入参数 (与 SlamAlgorithm::loadInputConfig 同键) ----
    const YAML::Node cfg = YAML::LoadFile(cfg_path);
    const YAML::Node gin = cfg["global"] ? cfg["global"]["input"] : YAML::Node();
    const std::string imu_topic = getv<std::string>(gin, "imu_topic", "/imu");
    const std::string lidar_topic = getv<std::string>(gin, "lidar_topic", "/lidar");
    const std::string odom_topic = getv<std::string>(gin, "odom_topic", "/odom");
    const int filter_num = getv<int>(gin, "lidar_filter_num", 3);
    const double min_r = getv<double>(gin, "lidar_min_range", 0.5);
    const double max_r = getv<double>(gin, "lidar_max_range", 100.0);
    const double scan_period_ms = getv<double>(gin, "scan_period_ms", 100.0);
    const double acc_scale = getv<double>(gin, "acc_scale", 1.0);
    const double imu_acc_min = getv<double>(gin, "imu_acc_min", 0.0);
    const double imu_acc_max = getv<double>(gin, "imu_acc_max", 0.0);
    const double gyro_spike_max = getv<double>(gin, "gyro_spike_max", 0.0);
    // 机身自过滤盒 (mapping.frontend.self_filter, 与核心 commons.cpp 同键)
    const YAML::Node fe = (cfg["mapping"] && cfg["mapping"]["frontend"]) ? cfg["mapping"]["frontend"] : YAML::Node();
    const YAML::Node sf = fe ? fe["self_filter"] : YAML::Node();
    const bool self_filter_on = sf ? getv<bool>(sf, "enabled", false) : false;
    const double sx_min = getv<double>(sf, "x_min", -0.45), sx_max = getv<double>(sf, "x_max", 0.75);
    const double sy_min = getv<double>(sf, "y_min", -0.55), sy_max = getv<double>(sf, "y_max", 0.55);
    const double sz_min = getv<double>(sf, "z_min", 0.05), sz_max = getv<double>(sf, "z_max", 1.40);
    const YAML::Node frames = cfg["frames"] ? cfg["frames"] : YAML::Node();
    const std::string base_frame = getv<std::string>(frames, "body_frame", "base_link");
    // 引擎的帧名私有参数默认值 (slam_algorithm.h mount_*_frame_)
    const std::string imu_frame = "lidar";

    rosbag::Bag bag;
    try {
        bag.open(bag_path, rosbag::bagmode::Read);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "open bag failed: %s\n", e.what());
        return 1;
    }
    rosbag::View view(bag, rosbag::TopicQuery(std::vector<std::string>{
                                 imu_topic, lidar_topic, odom_topic, "/tf_static"}));
    const double bag_t0 = view.getBeginTime().toSec();
    const double bag_span = (view.getEndTime() - view.getBeginTime()).toSec();

    // ---- 核心: 与节点同一条启动路径 (create -> init -> resetForNewMapping -> mapping) ----
    const auto names = SlamFactory::listNames();
    if (names.empty()) {
        std::fprintf(stderr, "no SLAM algorithm registered\n");
        return 1;
    }
    std::unique_ptr<ISlamAlgorithm> algo = SlamFactory::create(names.front());
    if (!algo) {
        std::fprintf(stderr, "create algorithm failed\n");
        return 1;
    }
    if (!algo->init(cfg_path) || !algo->resetForNewMapping(cfg_path) || !algo->setPipelineMode("mapping")) {
        std::fprintf(stderr, "algorithm init failed (config=%s)\n", cfg_path.c_str());
        return 1;
    }

    std::FILE* lio_csv = std::fopen((out_prefix + ".lio.csv").c_str(), "w");
    std::FILE* odom_csv = std::fopen((out_prefix + ".odom.csv").c_str(), "w");
    if (!lio_csv || !odom_csv) {
        std::fprintf(stderr, "cannot write %s.*.csv\n", out_prefix.c_str());
        return 1;
    }
    std::fprintf(lio_csv, "t_stamp,t_bag,x,y,z,yaw_rad,pitch_rad,roll_rad\n");
    std::fprintf(odom_csv, "t_stamp,t_bag,x,y,yaw_rad\n");

    struct Ctx {
        std::FILE* lio_csv = nullptr;
        double frame_end = 0.0;
        long rows = 0;
    } ctx;
    ctx.lio_csv = lio_csv;
    algo->setOutputCallback([&ctx](const SlamOutput& o) {
        // 记前端自己的位姿 (out.odom_pose), 不是 out.pose: 后者叠了后端回环优化的 anchor
        // (slam_pipeline.cpp: out.pose = poseMul(anchor, odom)), anchor 由后端线程异步更新,
        // 按它记录会依赖线程时序 —— 整包跑三次三个结果 (实测). 前端才是这里要量的对象.
        // 位姿时刻取前端给的位姿时间, 没有就取本帧帧尾
        const PoseStamped& p = (o.has_odom_pose && o.odom_pose.time > 0.0) ? o.odom_pose : o.pose;
        const double t = p.time > 0.0 ? p.time : ctx.frame_end;
        writePose(ctx.lio_csv, t, p.rot, p.trans);
        ++ctx.rows;
    });
    // 建图前端由同步层驱动: 与引擎 frontendLoop 一样, 每喂一条输入就推进一次流水线
    SlamBase* base = dynamic_cast<SlamBase*>(algo.get());
    auto drain = [&]() { if (base) { while (base->tryPopAndProcess()) {} } };

    tf2::BufferCore tf_core;
    RigidTransform base_lidar;      // base_link <- lidar, 自过滤用
    RigidTransform child_imu;       // odom.child_frame_id <- lidar, 里程计合成到 IMU 系用
    std::map<std::string, RigidTransform> child_cache;
    bool base_lidar_ok = false;

    auto selfFilter = [&](CloudType::Ptr& cloud) {
        if (!self_filter_on || !base_lidar_ok || !cloud || cloud->empty()) return;
        CloudType::Ptr out(new CloudType);
        out->reserve(cloud->size());
        for (const auto& p : cloud->points) {
            const Eigen::Vector3d q = base_lidar.R * Eigen::Vector3d(p.x, p.y, p.z) + base_lidar.t;
            const bool in_body = q.x() >= sx_min && q.x() <= sx_max && q.y() >= sy_min && q.y() <= sy_max &&
                                 q.z() >= sz_min && q.z() <= sz_max;
            if (!in_body) out->push_back(p);
        }
        out->width = static_cast<uint32_t>(out->size());
        out->height = 1;
        out->is_dense = false;
        cloud = out;
    };

    long n_imu = 0, n_lidar = 0, n_odom = 0, n_tf = 0, n_imu_drop = 0;
    const auto wall0 = std::chrono::steady_clock::now();
    for (const rosbag::MessageInstance& m : view) {
        const double t = m.getTime().toSec() - bag_t0;
        if (t < t_start || t > t_end) continue;
        if (m.getTopic() == "/tf_static") {
            tf2_msgs::TFMessage::ConstPtr msg = m.instantiate<tf2_msgs::TFMessage>();
            if (!msg) continue;
            for (const auto& tr : msg->transforms) {
                try { tf_core.setTransform(tr, "bench_mapping", true); } catch (...) {}
            }
            ++n_tf;
            continue;
        }
        if (m.isType<sensor_msgs::Imu>()) {
            sensor_msgs::Imu::ConstPtr msg = m.instantiate<sensor_msgs::Imu>();
            if (!msg) continue;
            IMUSample s;
            s.acc = V3D(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
            s.gyro = V3D(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
            s.time = msg->header.stamp.toSec();
            const double an = s.acc.norm() * acc_scale;
            const bool bad_acc = !std::isfinite(an) ||
                                 (imu_acc_max > 0.0 && an > imu_acc_max) ||
                                 (imu_acc_min > 0.0 && an < imu_acc_min);
            const double gm = std::max(std::fabs(s.gyro.x()), std::max(std::fabs(s.gyro.y()), std::fabs(s.gyro.z())));
            const bool bad_gyro = !std::isfinite(gm) || (gyro_spike_max > 0.0 && gm > gyro_spike_max);
            if (bad_acc || bad_gyro) { ++n_imu_drop; continue; }
            algo->onImu(s);
            ++n_imu;
            drain();
            continue;
        }
        if (m.isType<sensor_msgs::PointCloud2>()) {
            sensor_msgs::PointCloud2::ConstPtr msg = m.instantiate<sensor_msgs::PointCloud2>();
            if (!msg) continue;
            if (!base_lidar_ok && self_filter_on) {
                try {
                    base_lidar = toRigid(tf_core.lookupTransform(base_frame, imu_frame, ros::Time(0)));
                    base_lidar_ok = true;
                } catch (const tf2::TransformException&) {
                    static bool warned = false;
                    if (!warned) {
                        warned = true;
                        std::fprintf(stderr, "[bench_mapping] no %s <- %s TF in bag; self filter skipped\n",
                                     base_frame.c_str(), imu_frame.c_str());
                    }
                }
            }
            LidarFrame f;
            f.cloud = rosiwit_slam_ros1::pointCloud2ToCore(msg, filter_num, min_r, max_r, scan_period_ms);
            if (!f.cloud || f.cloud->empty()) continue;
            selfFilter(f.cloud);
            if (f.cloud->empty()) continue;
            f.start_time = msg->header.stamp.toSec();
            f.end_time = f.start_time + scan_period_ms / 1000.0;
            ctx.frame_end = f.end_time;
            algo->onLidar(f);
            ++n_lidar;
            drain();
            continue;
        }
        if (use_odom && m.isType<nav_msgs::Odometry>()) {
            nav_msgs::Odometry::ConstPtr msg = m.instantiate<nav_msgs::Odometry>();
            if (!msg) continue;
            PoseStamped p;
            p.time = msg->header.stamp.toSec();
            p.trans = V3D(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
            const auto& q = msg->pose.pose.orientation;
            p.rot = Eigen::Quaterniond(q.w, q.x, q.y, q.z).toRotationMatrix();
            RigidTransform ci;
            const std::string child = msg->child_frame_id;
            if (child.empty() || child == imu_frame) {
                ci.set(Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero());
            } else {
                auto it = child_cache.find(child);
                if (it != child_cache.end()) {
                    ci = it->second;
                } else {
                    try {
                        ci = toRigid(tf_core.lookupTransform(child, imu_frame, ros::Time(0)));
                        child_cache[child] = ci;
                    } catch (const tf2::TransformException&) {
                        continue;   // 与引擎一致: 不知道 child -> imu 就丢弃这条里程计
                    }
                }
            }
            algo->onOdom(rosiwit_slam_ros1::composeRight(p, ci));
            const double yaw = std::atan2(p.rot(1, 0), p.rot(0, 0));
            std::fprintf(odom_csv, "%.4f,%.4f,%.4f,%.4f,%.6f\n", p.time, p.time, p.trans.x(), p.trans.y(), yaw);
            ++n_odom;
        }
    }
    bag.close();
    std::fclose(lio_csv);
    std::fclose(odom_csv);
    algo->waitForBackgroundIdle(3000);
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0).count();
    const double span = std::max(1.0, std::min(t_end, bag_span) - t_start);
    std::printf("[bench_mapping] imu=%ld (dropped %ld) lidar=%ld odom=%ld tf_static=%ld pose_rows=%ld in %.1fs wall (%.1fx real time)\n",
                n_imu, n_imu_drop, n_lidar, n_odom, n_tf, ctx.rows, wall, span / wall);
    std::printf("[bench_mapping] written %s.lio.csv %s.odom.csv\n", out_prefix.c_str(), out_prefix.c_str());
    return 0;
}
