// ============================================================================
// amcl_step.cpp — 2D 激光 AMCL (仓库自实现: algorithms/localization/amcl)
//
// 电梯期间维持定位 (2026-12-05). 轿厢里斜装的 3D 雷达对 0.3m 体素底图 fitness ~0.13, 3D 匹配
// 给不出证据; 2D 激光在离地 0.115m 看到完整的三面墙 (离散 ±1cm). 这里用 /scan (车体系点, 与平面
// 约束共用缓存) 对静态栅格 (/switch_map 载入的 PGM) 做粒子滤波, 位姿经 SlamAlgorithm::
// onAbsoluteMsg (与 /absolute_pose 同一入口: base -> 核心体系 + 协方差变换) 交给核心的绝对约束
// 通路. 核心侧: 各方向可信的绝对观测 = "强锚", 3D 匹配失败的帧也算强证据
// (见 localization_health.h / test_absolute_anchor.cpp).
//
// 这是一个**算法**单元 (与 planar_constraint.cpp 同类), 跑在池线程, 最新优先.
// 线程: amcl_ 与 amcl_* 计数只在 amclStep 里读写; 输入来自几处缓存 ——
//   扫描点   planar_mu_      (io 线程 laserScanCB 写)
//   里程计   amcl_odom_mu_   (io 线程 chassisOdomCB 写)
//   开关     amcl_gate_mu_   (io 线程 liftTypeCB 写应用层的 lift_type)
//   播种位姿 currentPoseSnapshot() (tick 写) + engine_.poseJumpSeq() (服务线程写, atomic)
//
// 开关 (elevator_2d_gate.h, 应用层 lift_type): 1 (电梯前准备点) 打开, 0/-1 关闭. 关着时整个步骤
//   不做任何计算. 打开时从当前位姿重新播种. 关闭 = "请求退出": 2D 位姿是否继续提供由**核心**的
//   交接相位决定 (engine_.elevatorPhase(), 2026-12-25 E01) —— 核心确认 3D 连续稳定才接管;
//   以前这里"一次 3D 健康"或固定 handover_timeout 到期就停发, 而核心一收到关闭就不再完整采纳 2D.
// 播种: 切图 / 重定位 / 初始位姿都走 SlamAlgorithm::applyInitPose -> poseJumpSeq()+1. 发现序号
//   变化 (或静态图快照换了) 就记一笔, 等这之后**发布出来的**位姿 (即核心已经吃到新初值的位姿)
//   再播种 —— 不在服务线程里挂钩子, 也不拿旧图的位姿播种.
// 提供位姿的策略:
//   先看有没有观测支撑: 扫描被地图解释的程度 (explained) >= min_explained 才提供. 图里没有 2D 雷达
//     看到的墙时 (回放实测: 某测试图的 PGM 里电梯厅没有墙, explained ~0.05) 位姿只是里程计推算.
//   3D 不健康 (未锁定, 或匹配度低于降级线 —— 轿厢内就是这种): 每次滤波器更新都提供给核心,
//     位姿由绝对强锚支撑.
//   3D 健康: 2D 位姿只在"连续两次与核心位姿偏差超标"且自身可信时以低频提供 (纠偏),
//     平时不干扰 3D 的解; 滤波器本身也降频 (只为发现偏差).
// ============================================================================
#include "ros1_slam_interface.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <sstream>

#include <boost/make_shared.hpp>

#include "internal.h"

using namespace rosiwit_slam;
using namespace rosiwit_slam_ros1::interface_internal;

namespace rosiwit_slam_ros1 {

// 定义在 subscribers.cpp: 最近一帧 /scan 的雷达原点 (TF base_link<-laser)
double planarSensorXBase();
double planarSensorYBase();

namespace {
// /initialpose 校验状态 (只由 amclStep 单线程读写, 不改 Ros1SlamInterface 布局)
bool g_amcl_seed_is_jump = false;       // 当前待处理播种来自 poseJumpSeq (切图/重定位/initialpose)
// 跨线程共享给 onInitialPoseMsg 校验用的最新扫描快照; amclStep 与 onInitialPoseMsg 共用此锁.
std::mutex g_amcl_api_mu;
std::vector<rosiwit_slam::PlanarPoint> g_amcl_api_pts;
double g_amcl_api_sensor_x = 0.0, g_amcl_api_sensor_y = 0.0;
double g_amcl_api_scan_wall = 0.0;
bool g_amcl_api_have_scan = false;

/// 角度归一到 (-pi, pi]
double amclNormAngle(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}
constexpr double kUntrustedVarTrans = 1.0;   // z: 2D 雷达观测不到 (sigma 1m, 核心不会采纳)
constexpr double kUntrustedVarRot = 0.25;    // roll/pitch: 同上 (sigma 0.5rad)
const char* phaseName(Elevator2dPhase p) {
    return p == Elevator2dPhase::Active ? "active" : (p == Elevator2dPhase::Handover ? "handover" : "off");
}

// 大图 (例如现场 12504x5359 的 PGM) 不能每次整图做 AMCL 距离场: 只裁车附近 2*roi_radius 的窗口.
// 小图 (<= 600 万格) 直接整图, 避免无谓的重复裁剪.
constexpr long long kAmclFullMapMaxCells = 6LL * 1000 * 1000;

bool buildAmclGrid(const nav_msgs::OccupancyGrid& src,
                   double cx, double cy, double roi_radius_m,
                   rosiwit_slam::PlanarGrid& out, bool& cropped) {
    const int sw = static_cast<int>(src.info.width);
    const int sh = static_cast<int>(src.info.height);
    const double res = src.info.resolution;
    if (sw <= 0 || sh <= 0 || !(res > 0.0) ||
        src.data.size() != static_cast<size_t>(sw) * sh) {
        return false;
    }
    const double ox = src.info.origin.position.x;
    const double oy = src.info.origin.position.y;
    const long long total = static_cast<long long>(sw) * sh;
    if (roi_radius_m <= 0.0 || total <= kAmclFullMapMaxCells) {
        out.width = sw;
        out.height = sh;
        out.resolution = res;
        out.origin_x = ox;
        out.origin_y = oy;
        out.data = src.data;
        cropped = false;
        return true;
    }
    if (!std::isfinite(cx) || !std::isfinite(cy)) return false;
    const int half = static_cast<int>(std::ceil(roi_radius_m / res));
    const int cc = static_cast<int>(std::floor((cx - ox) / res));
    const int cr = static_cast<int>(std::floor((cy - oy) / res));
    const int c0 = std::max(0, cc - half);
    const int c1 = std::min(sw - 1, cc + half);
    const int r0 = std::max(0, cr - half);
    const int r1 = std::min(sh - 1, cr + half);
    if (c1 < c0 || r1 < r0) return false;
    const int cw = c1 - c0 + 1;
    const int ch = r1 - r0 + 1;
    out.width = cw;
    out.height = ch;
    out.resolution = res;
    out.origin_x = ox + c0 * res;
    out.origin_y = oy + r0 * res;
    out.data.resize(static_cast<size_t>(cw) * ch);
    for (int r = 0; r < ch; ++r) {
        std::memcpy(out.data.data() + static_cast<size_t>(r) * cw,
                    src.data.data() + static_cast<size_t>(r0 + r) * sw + c0,
                    static_cast<size_t>(cw));
    }
    cropped = true;
    return true;
}
}  // namespace

void Ros1SlamInterface::scheduleAmclJob() {
    if (!aux2d_enabled_) return;
    if (amcl_job_busy_.exchange(true)) return;
    // 滤波器更新几 ms, 换图时建似然场几十 ms: 不放在发布线程上 (会顶住位姿/TF)
    aux_jobs_.submit(engine_, "pool", "amcl_step",
        [this] { amclStep(); },
        [this] { amcl_job_busy_.store(false); });
}

void Ros1SlamInterface::amclStep() {
    if (!aux2d_enabled_) return;
    if (slam_mode_ != SlamMode::LOCALIZATION) return;
    if (map_switch_busy_.load()) return;
    std::lock_guard<std::mutex> api_lk(g_amcl_api_mu);
    // 本任务开始时的加载代号 (E03): 切图期间/之后, 带着旧图结果的晚返回任务不能再投递.
    const std::uint64_t job_gen = switch_gen_.load();
    // 电梯交接 / 绝对观测计数 (核心侧, 只读)
    const rosiwit_slam::ElevatorDiag ediag = engine_.elevatorDiag();
    // 2D 辅助定位的两条独立线 (同一套播种/门控/喂入逻辑, 只换扫描来源与匹配器):
    //   use_ndt=false        : AMCL 线 (/scan 2D 激光 + 粒子滤波, amcl / amcl_primary)
    //   use_ndt=true         : NDT 线 (2D NDT 配准); 扫描来源由 ndt.source 决定:
    //                          2d_laser = /scan, 3d_projection = 压扁的 3D 点云
    const bool use_ndt = ndt_mode_;
    const bool ndt_from_3d = use_ndt && !ndt_source_2d_laser_;
    const char* tag = use_ndt ? "[ndt]" : "[amcl]";
    // 核心没开绝对约束 (localization.absolute.enabled=false) 时 onAbsolute 是空操作: 提供了也白提供.
    static bool warned_no_absolute = false;
    if (!engine_.useAbsolute()) {
        if (!warned_no_absolute) {
            warned_no_absolute = true;
            ROS_WARN("[ros1_slam] localization.elevator.mode=%s but localization.absolute.enabled=false:"
                     " the 2D pose is ignored by the core", elevator_mode_.c_str());
        }
        return;
    }

    // ---- 0. 开关 ----
    // provider != none 且对应线 enabled 时: 2D 辅助定位常驻维护 (即使不在电梯场景, 也低频更新,
    // 可在电梯 / 长走廊 / 全局辅助定位场景提供观测); 是否把 2D 位姿提供给核心由下面的场景门控 phase / feed_ok 决定.
    const double wall = ros::WallTime::now().toSec();
    bool feed_ok = false;
    Elevator2dPhase phase = Elevator2dPhase::Off;
    {
        std::lock_guard<std::mutex> lk(amcl_gate_mu_);
        // 交接是否完成由核心确认 (2026-12-25 E01): 核心还在电梯流程里 (等 3D 接管 / 超时仍输出 2D)
        // 就继续提供; 核心退出 (确认接管或超时降级) 才关. 不再用这里的"一次 3D 健康"或固定超时.
        feed_ok = amcl_gate_.feedAllowed(rosiwit_slam::elevatorCorePending(ediag.phase), wall);
        phase = amcl_gate_.phase;
        amcl_area_type_ = amcl_gate_.area_type;
    }
    const auto parsed_mode = rosiwit_slam::parseElevator2dMode(elevator_mode_);
    const bool primary_mode = rosiwit_slam::elevator2dTreats3dAsUnhealthy(parsed_mode);
    const auto st = engine_.localizationStatus();
    // "3D 健康" = 已锁定且匹配度不低于降级线. 轿厢内 fitness ~0.13, 属于不健康.
    // 2D 主模式 (mode=amcl_primary): 核心输出的 confidence 是 2D 的, 3D 只跑影子 ——
    // 在核心确认接管前 (Active/Handover 所有非 Off 阶段) 都必须按"3D 不健康"处理，
    // 每次滤波器更新都喂 2D 位姿；否则 Handover 阶段 healthy3d=true 会降频并走偏差门控，
    // 2D 时间戳超过核心 0.5s 窗口后核心会清 handover_good、2d-expired 退出主模式。
    bool healthy3d = (st == rosiwit_slam::ILocalization::LOCALIZED &&
                      engine_.getMatchingDegree() >= loc_degrade_matching_);
    if (primary_mode && phase != Elevator2dPhase::Off) {
        healthy3d = false;
    }
    // 应用层刚打开 -> 从当前位姿重新播种 (每次乘梯重新开始, 不沿用上一次的粒子云)
    if (amcl_want_seed_.exchange(false)) {
        amcl_seed_need_ = true;
        amcl_seed_wall_ = std::max(amcl_seed_wall_, amcl_want_seed_wall_.load());
    }

    // 降频: 3D 健康时, 或不在任何需要 2D 注入的场景 (phase=off, 仅后台维护) 时,
    // 滤波器的更新频率上限为 healthy_update_hz (默认 5Hz), 不阻塞/不抢核心 CPU.
    // 场景内且 3D 不健康时按扫描频率更新.
    const bool maintain_only = (phase == Elevator2dPhase::Off);
    if ((healthy3d || maintain_only) && amcl_seeded_ && !amcl_seed_need_ &&
        wall - amcl_last_update_wall_ < 1.0 / std::max(0.5, amcl_healthy_update_hz_)) {
        return;
    }

    // ---- 1. 新扫描 ----
    // amcl: 与平面约束共用 /scan 点缓存; ndt(3d_projection): 压扁的 3D 点云虚拟扫描;
    // ndt(2d_laser): 同样复用 /scan 点缓存.
    std::vector<rosiwit_slam::PlanarPoint> pts;
    double sensor_x = 0.0, sensor_y = 0.0;
    if (ndt_from_3d) {
        std::lock_guard<std::mutex> lk(ndt_scan_mu_);
        if (ndt_scan_seq_ == amcl_scan_seq_) return;
        pts = ndt_pts_base_;
        sensor_x = ndt_sensor_x_;
        sensor_y = ndt_sensor_y_;
        amcl_scan_stamp_ = ndt_pts_stamp_;
        amcl_scan_seq_ = ndt_scan_seq_;
    } else {
        std::lock_guard<std::mutex> lk(planar_mu_);
        if (planar_scan_seq_ == amcl_scan_seq_) return;
        pts = planar_pts_base_;
        sensor_x = planarSensorXBase();
        sensor_y = planarSensorYBase();
        amcl_scan_stamp_ = planar_pts_stamp_;
        amcl_scan_seq_ = planar_scan_seq_;
    }
    if (pts.size() < 30) return;
    g_amcl_api_pts = pts;
    g_amcl_api_sensor_x = sensor_x;
    g_amcl_api_sensor_y = sensor_y;
    g_amcl_api_scan_wall = wall;
    g_amcl_api_have_scan = true;

    // ---- 2. 静态栅格: 快照换了 (切图) 就重建似然场并回到"未播种";
    //         同一张图里: 大图只构建/维护车附近的 ROI 窗口 (避免 6700 万格全图 EDT 占内存/CPU).
    std::uint64_t grid_gen = 0;
    const GridMsgPtr snap = staticMapSnapshot(grid_gen);   // 共享快照 + 加载代号 (一次加锁)
    if (!snap || snap->data.empty() || snap->info.width <= 0 || snap->info.height <= 0) {
        // 目标层栅格缺失 (2026-12-25 E03): 切图时 PGM 没读出来/读锁超时. 定位器不能继续拿着上一层的
        // 距离场和估计 (否则 initialpose 回滚保护、ROI 中心都在用旧楼层的数据): 显式清空, 该层的
        // 2D 定位不可用, 核心只靠 3D / 重定位. 上报一次.
        if (amcl_seeded_ || amcl_roi_valid_ || amcl_grid_msg_) {
            const rosiwit_slam::PlanarGrid empty;
            if (use_ndt) ndt_.setMap(empty);
            else amcl_.setMap(empty);
            amcl_seeded_ = false;
            amcl_seed_need_ = true;
            amcl_roi_valid_ = false;
            amcl_roi_cropped_ = false;
            amcl_grid_msg_.reset();
            amcl_map_gen_ = 0;
            g_amcl_api_have_scan = false;
        }
        if (amcl_missing_grid_gen_ != grid_gen) {
            amcl_missing_grid_gen_ = grid_gen;
            ROS_ERROR("[ros1_slam] %s static grid missing (map load gen %llu): 2D localization"
                      " unavailable on this floor until the grid is loaded",
                     tag, static_cast<unsigned long long>(grid_gen));
        }
        return;
    }

    auto roiCenter = [&](double& cx, double& cy) -> bool {
        {
            std::lock_guard<std::mutex> lk(switch_seed_mu_);
            // 种子只属于它那次切换的地图 (E03): 代号不一致 = 上一次切换留下的, 不能当本图的 ROI 中心.
            if (switch_seed_valid_ && wall - switch_seed_wall_ < 60.0 &&
                switch_seed_gen_ == switch_gen_.load()) {
                cx = switch_seed_x_;
                cy = switch_seed_y_;
                return true;
            }
        }
        const rosiwit_slam::AmclEstimate est = use_ndt ? ndt_.estimate() : amcl_.estimate();
        if (amcl_seeded_ && est.valid) {
            cx = est.x;
            cy = est.y;
            return true;
        }
        const Xz3dPose cp = currentPoseSnapshot();
        if (std::isfinite(cp.x) && std::isfinite(cp.y)) {
            cx = cp.x;
            cy = cp.y;
            return true;
        }
        return false;
    };

    // 换图判定 = 快照指针变了 **或** 加载代号变了 (E03): 指针相同也不能保证是同一张图.
    const bool source_changed = (snap != amcl_grid_msg_) || (grid_gen != amcl_grid_gen_);
    double roi_cx = 0.0, roi_cy = 0.0;
    const bool have_roi_center = roiCenter(roi_cx, roi_cy);
    bool need_build = source_changed || !amcl_roi_valid_ || !(use_ndt ? ndt_.ready() : amcl_.ready());
    bool recenter = false;
    if (!need_build && amcl_roi_cropped_ && amcl_roi_radius_ > 0.0 && have_roi_center &&
        std::hypot(roi_cx - amcl_roi_cx_, roi_cy - amcl_roi_cy_) > 0.5 * amcl_roi_radius_) {
        need_build = true;
        recenter = true;
    }
    if (need_build) {
        rosiwit_slam::PlanarGrid g;
        bool cropped = false;
        const double use_cx = have_roi_center ? roi_cx : 0.0;
        const double use_cy = have_roi_center ? roi_cy : 0.0;
        if (!buildAmclGrid(*snap, use_cx, use_cy, amcl_roi_radius_, g, cropped)) return;
        const auto t0 = std::chrono::steady_clock::now();
        if (!amcl_cfg_loaded_) {
            amcl_cfg_ = rosiwit_slam::AmclConfig();
            amcl_cfg_.min_particles = std::max(10, amcl_min_particles_);
            amcl_cfg_.max_particles = std::max(amcl_cfg_.min_particles, amcl_max_particles_);
            // elevator.amcl.* 里配了的算法参数 (没配的保持 AmclConfig 的默认值)
            if (amcl_sigma_hit_ > 0.0) amcl_cfg_.laser_sigma_hit = amcl_sigma_hit_;
            if (amcl_max_beams_ > 0) amcl_cfg_.laser_max_beams = amcl_max_beams_;
            if (amcl_odom_alpha_ >= 0.0) {
                amcl_cfg_.odom_alpha1 = amcl_cfg_.odom_alpha2 = amcl_odom_alpha_;
                amcl_cfg_.odom_alpha3 = amcl_cfg_.odom_alpha4 = amcl_odom_alpha_;
            }
            if (!amcl_recovery_) amcl_cfg_.recovery_alpha_slow = amcl_cfg_.recovery_alpha_fast = 0.0;
            amcl_.configure(amcl_cfg_);
            amcl_cfg_loaded_ = true;
        }
        if (use_ndt && !ndt_cfg_loaded_) {
            ndt_cfg_ = rosiwit_slam::Ndt2dConfig();
            if (ndt_resolution_ > 0.0) ndt_cfg_.resolution = ndt_resolution_;
            if (ndt_min_score_ > 0.0) ndt_cfg_.min_score = ndt_min_score_;
            ndt_.configure(ndt_cfg_);
            ndt_cfg_loaded_ = true;
        }
        // ROI 平移: 必须从 AMCL 自己的上一帧估计恢复粒子, 不能回落到核心位姿重新播种!
        // 否则每隔 0.5*ROI(25m) 就把 3D 沿廊漂移复制进 2D AMCL, 长走廊里 2D 永远纠不了偏.
        // 首次建图/换图才从核心位姿(或 switch_seed)播种.
        const rosiwit_slam::AmclEstimate prev_est = use_ndt ? ndt_.estimate() : amcl_.estimate();
        const bool keep_est = recenter && amcl_seeded_ && prev_est.valid;
        if (use_ndt) ndt_.setMap(g); else amcl_.setMap(g);
        if (keep_est) {
            const double kxx = std::max(prev_est.cov_xx, 0.01);
            const double kyy = std::max(prev_est.cov_yy, 0.01);
            const double kyaw = std::max(prev_est.cov_yaw, 1e-4);
            if (use_ndt) ndt_.initPose(prev_est.x, prev_est.y, prev_est.yaw, kxx, prev_est.cov_xy, kyy, kyaw);
            else amcl_.initPose(prev_est.x, prev_est.y, prev_est.yaw, kxx, prev_est.cov_xy, kyy, kyaw);
            amcl_seeded_ = true;
            amcl_seed_need_ = false;
            amcl_dev_streak_ = 0;
        } else {
            amcl_seeded_ = false;
            amcl_seed_need_ = true;
            amcl_seed_wall_ = wall;
            g_amcl_seed_is_jump = false;
        }
        amcl_grid_msg_ = snap;
        amcl_grid_gen_ = grid_gen;     // 定位器现在用的是这个代号的图 (E03)
        amcl_map_gen_ = grid_gen;
        amcl_roi_valid_ = true;
        amcl_roi_cropped_ = cropped;
        if (have_roi_center) {
            amcl_roi_cx_ = roi_cx;
            amcl_roi_cy_ = roi_cy;
        }
        const double ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t0).count();
        std::cout << tag << " map " << g.width << "x" << g.height << " res=" << g.resolution
                  << " origin=(" << g.origin_x << "," << g.origin_y << ")"
                  << (cropped ? " ROI_center=(" : " full center=(")
                  << use_cx << "," << use_cy << ")"
                  << (recenter ? " recentered" : "")
                  << ": likelihood field built in " << ms << " ms" << std::endl;
    }

    // ---- 3. 里程计 (只取增量; 先于播种设置, 播种时参考点会复位到最新里程计) ----
    // 取**扫描时刻**的插值 (2026-12-25 E06): 以前直接用处理时刻的最新轮速位姿, 而扫描是几十~几百毫秒前
    // 采的 —— 车在动时先验带着 v x 延迟 的误差, 既浪费单帧修正额度, 也污染"相对里程计预测的修正量"
    // 这类收敛判据. 插值不到 (断档/时间戳来自未来) 时本帧不推进, 滤波器沿用上一次的参考.
    {
        double ox = 0.0, oy = 0.0, oyaw = 0.0;
        bool have_odom = false;
        bool odom_fallback = false;
        {
            std::lock_guard<std::mutex> lk(amcl_odom_mu_);
            have_odom = amcl_odom_valid_ &&
                        amcl_odom_hist_.at(amcl_scan_stamp_.toSec(), 0.5, 0.05, ox, oy, oyaw);
            if (!have_odom && amcl_odom_valid_ && amcl_odom_hist_.latest(ox, oy, oyaw)) {
                // 插值不到 (里程计延迟大 / 断档 / 时间戳不同时钟域): 回退到最新样本继续推进.
                // 否则滤波器每帧都拿"零运动"先验, 行驶中被逐帧拒绝, 而且没有任何日志.
                have_odom = true;
                odom_fallback = true;
            }
        }
        if (have_odom) {
            if (use_ndt) ndt_.setOdometry(ox, oy, oyaw);
            else amcl_.setOdometry(ox, oy, oyaw);
            if (odom_fallback) ++amcl_odom_fallback_n_;
        }
    }

    // ---- 4. 播种 / 重新播种 ----
    const uint32_t jump = engine_.poseJumpSeq();
    if (jump != amcl_jump_seq_) {
        amcl_jump_seq_ = jump;
        amcl_seed_need_ = true;
        amcl_seed_wall_ = wall;
        const rosiwit_slam::AmclEstimate cur_est = use_ndt ? ndt_.estimate() : amcl_.estimate();
        if (amcl_seeded_ && cur_est.valid) g_amcl_seed_is_jump = true;
    }
    if (!amcl_seeded_) amcl_seed_need_ = true;
    if (amcl_seed_need_) {
        // /switch_map 自带目标位姿: 换层后优先用它播种 (新图坐标, 不能用换图前的核心位姿).
        bool use_switch = false;
        double sx = 0.0, sy = 0.0, syaw = 0.0;
        {
            std::lock_guard<std::mutex> lk(switch_seed_mu_);
            // 种子只属于它那次切换的地图 (E03): 上一次切换留下的、没被消费的种子不能播种到另一张图.
            if (switch_seed_valid_ && wall - switch_seed_wall_ < 60.0 &&
                switch_seed_gen_ == switch_gen_.load()) {
                use_switch = true;
                sx = switch_seed_x_;
                sy = switch_seed_y_;
                syaw = switch_seed_yaw_;
                switch_seed_valid_ = false;
            }
        }
        bool loc_ready = false;
        bool seed_timeout = false;
        if (!use_switch) {
            // 无换图位姿时: 等这次跳变**之后**发布的位姿, 且核心在新图上 LOCALIZED,
            // 避免拿旧图坐标播种 (现场: 换层后 AMCL 被播到旧图 y=-53, expl≈0.02 -> LOST).
            // 超时判断放在最前 (2026-12-25 E10 启动等待环): 旧实现先要求"开门后发布过位姿", 而 2D
            // 主模式一打开核心就不再发布位姿, 5s 超时永远轮不到 —— ROS 等核心发布, 核心等 2D 就绪.
            seed_timeout = (wall - amcl_seed_wall_ >= 5.0);
            if (!seed_timeout) {
                if (amcl_pose_pub_wall_.load() < amcl_seed_wall_) return;
                const bool settled = (wall - amcl_seed_wall_ >= 0.5);
                if (!settled) return;
                loc_ready = (st == rosiwit_slam::ILocalization::LOCALIZED &&
                             engine_.getMatchingDegree() >= 0.75);
                if (!loc_ready) return;
            }
        }
        Xz3dPose cp;
        if (use_switch) {
            cp.x = sx;
            cp.y = sy;
            cp.yaw = syaw;
        } else {
            cp = currentPoseSnapshot();
        }
        if (!std::isfinite(cp.x) || !std::isfinite(cp.y) || !std::isfinite(cp.yaw)) return;
        // 错误的 initialpose 保护: 用同一套带射线一致性的 2D 似然评估候选位姿 vs 当前 2D 位姿.
        // 当前 2D 有明确观测支撑、候选位姿解释度明显更差 -> 拒绝覆盖, 并把保持的 2D 位姿
        // 强制喂回核心 (核心已被 /initialpose 改偏时由绝对约束拉回).
        // 2026-12-21 140045E5: 仅允许电梯 2D 门控真正开启 (feed_ok) 且证据过配置门槛时回滚;
        // 门控 Off 时 2D 只是后台维护, 其漂移位姿曾把核心刚正确重锁的位置拉偏 170m.
        auto explained_at = [&](double ex, double ey, double eyaw) {
            return use_ndt ? ndt_.explainedAt(ex, ey, eyaw, pts, sensor_x, sensor_y)
                           : amcl_.explainedAt(ex, ey, eyaw, pts, sensor_x, sensor_y);
        };
        bool reject_seed = false;
        const bool two_d_ready = use_ndt ? ndt_.ready() : amcl_.ready();
        if (!use_switch && g_amcl_seed_is_jump && amcl_seeded_ && two_d_ready) {
            const rosiwit_slam::AmclEstimate prev = use_ndt ? ndt_.estimate() : amcl_.estimate();
            if (prev.valid) {
                const double cand_expl = explained_at(cp.x, cp.y, cp.yaw);
                const double cur_expl = explained_at(prev.x, prev.y, prev.yaw);
                Elevator2dOverrideInput ov;
                ov.gate_active = feed_ok;   // 电梯 2D 真正开启才允许回滚核心位姿
                ov.seed_is_jump = g_amcl_seed_is_jump;
                ov.seeded = amcl_seeded_;
                ov.ready = two_d_ready;
                ov.prev_valid = prev.valid;
                ov.updates = amcl_updates_;
                ov.min_updates = amcl_min_updates_;
                ov.cur_explained = cur_expl;
                ov.min_explained = amcl_min_explained_;
                ov.cluster_weight = prev.cluster_weight;
                ov.min_cluster_weight = amcl_min_cluster_weight_;
                ov.cand_explained = cand_expl;
                if (shouldRollbackInitialPose(ov)) {
                    std::cout << tag << " reject /initialpose seed (explained cand=" << cand_expl
                              << " current=" << cur_expl << "): restore core to 2D pose ("
                              << prev.x << ", " << prev.y << ", " << prev.yaw * 180.0 / M_PI
                              << "deg)" << std::endl;
                    // 核心刚被错误 initialpose 改偏: 立刻用 AMCL 保持的正确位姿把核心恢复,
                    // 并把这个内部恢复产生的 jump 序号消费掉 (不重新播种 AMCL).
                    geometry_msgs::PoseWithCovarianceStamped rollback;
                    rollback.header.frame_id = kMapFrame;
                    rollback.header.stamp = amcl_scan_stamp_;
                    rollback.pose.pose.position.x = prev.x;
                    rollback.pose.pose.position.y = prev.y;
                    rollback.pose.pose.position.z = 0.0;
                    rollback.pose.pose.orientation.z = std::sin(0.5 * prev.yaw);
                    rollback.pose.pose.orientation.w = std::cos(0.5 * prev.yaw);
                    engine_.applyInitPose(rollback, /*zero_if_insane=*/false,
                                          /*force_z_zero=*/true, /*count_as_jump=*/true);
                    amcl_jump_seq_ = engine_.poseJumpSeq();
                    amcl_seed_need_ = false;
                    g_amcl_seed_is_jump = false;
                    reject_seed = true;
                }
            }
        }
        if (!reject_seed) {
            const double syaw_sigma = amcl_init_sigma_yaw_deg_ * M_PI / 180.0;
            const double sxy_var = amcl_init_sigma_xy_ * amcl_init_sigma_xy_;
            if (use_ndt) ndt_.initPose(cp.x, cp.y, cp.yaw, sxy_var, 0.0, sxy_var, syaw_sigma * syaw_sigma);
            else amcl_.initPose(cp.x, cp.y, cp.yaw, sxy_var, 0.0, sxy_var, syaw_sigma * syaw_sigma);
            amcl_seeded_ = true;
            amcl_seed_need_ = false;
            amcl_updates_ = 0;
            amcl_dev_streak_ = 0;
            g_amcl_seed_is_jump = false;
            std::cout << tag << " seeded at (" << cp.x << ", " << cp.y << ", "
                      << cp.yaw * 180.0 / M_PI << "deg) sigma_xy=" << amcl_init_sigma_xy_
                      << " sigma_yaw=" << amcl_init_sigma_yaw_deg_ << "deg switch="
                      << (use_switch ? 1 : 0) << " loc_ready=" << (loc_ready ? 1 : 0)
                      << " timeout=" << (seed_timeout ? 1 : 0)
                      << " match=" << engine_.getMatchingDegree() << std::endl;
        }
    }

    // ---- 5. 滤波器更新 ----
    amcl_last_update_wall_ = wall;
    // NDT 带上扫描时间戳 (E08): 重定位态的稳定计数按相邻更新的真实间隔清零.
    if (use_ndt ? !ndt_.update(pts, sensor_x, sensor_y, amcl_scan_stamp_.toSec())
                : !amcl_.update(pts, sensor_x, sensor_y)) {
        return;
    }
    ++amcl_updates_;
    const rosiwit_slam::AmclEstimate e = use_ndt ? ndt_.estimate() : amcl_.estimate();
    if (!e.valid) return;

    // 诊断: 1Hz 状态行 + (debug_publish 时) 粒子云
    const Xz3dPose cp = currentPoseSnapshot();
    const double dxy = std::hypot(e.x - cp.x, e.y - cp.y);
    const double dyaw = std::fabs(amclNormAngle(e.yaw - cp.yaw));
    // 2D 线启用后常驻后台维护；门控关闭且没有向核心投递任何 2D 观测时不再按 1Hz 打日志，
    // 避免 [ndt]/[amcl] 后台状态刷屏干扰定位分析。进入梯控窗口或确实产生注入时仍保留诊断。
    const bool amcl_window_active =
        (phase != Elevator2dPhase::Off) || feed_ok;
    const std::uint64_t feed_sent_now = amcl_feed_sent_.load();
    const bool feed_changed = (feed_sent_now != amcl_last_logged_feed_);
    if ((amcl_window_active || feed_changed) && wall - amcl_last_log_wall_ >= 1.0) {
        amcl_last_log_wall_ = wall;
        amcl_last_logged_feed_ = feed_sent_now;
        std::ostringstream os;
        os << tag << " gate=" << phaseName(phase) << " area_type=" << amcl_area_type_
           << " lift(cur_floor/reach/valid)=" << lift_is_current_floor_.load() << "/"
           << lift_is_reach_.load() << "/" << lift_valid_.load()
           << " est=(" << e.x << ", " << e.y << ", " << e.yaw * 180.0 / M_PI
           << "deg) sd=(" << std::sqrt(std::max(0.0, e.cov_xx)) << ", "
           << std::sqrt(std::max(0.0, e.cov_yy)) << ", "
           << std::sqrt(std::max(0.0, e.cov_yaw)) * 180.0 / M_PI
           << "deg) cw=" << e.cluster_weight << " n=" << e.particles
           << " L=" << e.avg_likelihood << " expl=" << e.explained << " neff=" << e.n_effective
           << " inject=" << (use_ndt ? 0.0 : amcl_.recoveryFraction())
           << " vs_core=(" << dxy << "m, " << dyaw * 180.0 / M_PI
           << "deg) 3d=" << (healthy3d ? "healthy" : "weak")
           << " core_phase=" << ediag.phase
           << " abs(sent/recv/gate/applied/stale)=" << amcl_feed_sent_.load() << "/"
           << ediag.abs_recv << "/" << ediag.abs_gate << "/" << ediag.abs_applied << "/"
           << ediag.abs_stale_dropped
           << " odom_fallback=" << amcl_odom_fallback_n_
           << " updates=" << amcl_updates_;   // 带时间戳: 回放分析按这一行对齐
        ROS_INFO_STREAM(os.str());
        if (!use_ndt && debug_publish_ && amcl_particles_puber_.getNumSubscribers() > 0) {
            geometry_msgs::PoseArray pa;
            pa.header.frame_id = kMapFrame;
            pa.header.stamp = amcl_scan_stamp_;
            pa.poses.reserve(amcl_.particles().size());
            for (const rosiwit_slam::AmclParticle& p : amcl_.particles()) {
                geometry_msgs::Pose q;
                q.position.x = p.x;
                q.position.y = p.y;
                q.position.z = cp.z;
                q.orientation.z = std::sin(0.5 * p.yaw);
                q.orientation.w = std::cos(0.5 * p.yaw);
                pa.poses.push_back(q);
            }
            amcl_particles_puber_.publish(pa);
        }
    }

    // ---- 6. 提供给核心 ----
    // 调试话题 (debug_publish): 每次滤波器更新都发, 回放时用来和参考位姿逐帧比较
    if (debug_publish_ && amcl_pose_puber_.getNumSubscribers() > 0) {
        geometry_msgs::PoseWithCovarianceStamped d;
        d.header.frame_id = kMapFrame;
        d.header.stamp = amcl_scan_stamp_;
        d.pose.pose.position.x = e.x;
        d.pose.pose.position.y = e.y;
        d.pose.pose.orientation.z = std::sin(0.5 * e.yaw);
        d.pose.pose.orientation.w = std::cos(0.5 * e.yaw);
        d.pose.covariance[0] = e.cov_xx;
        d.pose.covariance[7] = e.cov_yy;
        d.pose.covariance[35] = e.cov_yaw;
        amcl_pose_puber_.publish(d);
    }
    // 正常走廊 (非电梯相位) 的 2D 辅助注入: 常驻 AMCL 只在 3D 健康时纠偏, 不做 3D 不健康时的兜底.
    // 是否真的能纠正沿廊方向交给核心按协方差方向采纳:
    //   这里只要求"至少一个平面方向可观测"(sigma_min <= strong_sigma) + 航向可信,
    //   沿廊弱方向即使 sigma>sigma_max 也会被核心自动忽略, 不会把沿廊位姿硬拽走.
    const bool normal_feed = (phase == Elevator2dPhase::Off) && healthy3d;
    if (!feed_ok && !normal_feed) return;
    // 没有观测支撑的位姿不提供: 扫描没被地图解释 (图里没有 2D 雷达看到的墙, 或位姿错了) 时似然平坦,
    // 粒子云不散开、协方差照样很小, 但位姿其实只是里程计推算 —— 不能当成"各方向可信"交给核心.
    // 回放实测 (map3d 的 PGM 里电梯厅没有墙): 电梯厅里 explained ~0.05, 轿厢内 ~0.9, 出舱 1s 内掉到 ~0.1.
    // 2D 主模式在核心确认接管前 (Active 与 Handover) 都是"没墙也要靠 2D 主定位"的电梯窗口；
    // 非 primary 模式仍要求至少一定解释度（避免低解释度里程计推算位姿当强锚）。
    const bool elevator_window =
        primary_mode && (phase == Elevator2dPhase::Active || phase == Elevator2dPhase::Handover);
    if (!elevator_window && e.explained < amcl_min_explained_) return;
    // 主簇权重过低说明粒子云弥散/错锁在少数簇上, 位姿不可信. 2026-12-17 录包回放:
    // 走廊内两次异常 (cw=0.007 / cw≈0.45 但沿廊偏 2.8m) 的 2D 观测仍因"至少一个方向紧"
    // 被喂给核心并触发 0.8~1.8m 重锚; 这里先在源头把低置信度观测挡掉.
    if (!elevator_window && e.cluster_weight < amcl_min_cluster_weight_) return;
    if (amcl_updates_ < amcl_min_updates_) return;
    const bool deviated = dxy > amcl_feed_min_trans_ || dyaw > amcl_feed_min_yaw_;
    amcl_dev_streak_ = deviated ? (amcl_dev_streak_ + 1) : 0;
    if (healthy3d) {
        if (normal_feed) {
            // 正常走廊: 航向必须可信; 平面至少一个方向可观测 (2x2 协方差最小特征值).
            // 连续两次偏差超标才喂 (防单帧跳变), 并以 healthy_feed_hz 限频.
            const double yaw_sd = std::sqrt(std::max(0.0, e.cov_yaw));
            const double a = e.cov_xx, b = e.cov_xy, c = e.cov_yy;
            const double tr = a + c;
            const double disc = std::sqrt(std::max(0.0, (a - c) * (a - c) + 4.0 * b * b));
            const double lam_min = std::max(0.0, 0.5 * (tr - disc));
            const bool observable_dir = std::sqrt(lam_min) <= amcl_strong_sigma_;
            // 正常行驶时粒子云 yaw sigma ~4~5deg; 核心 absolute.yaw_sigma_max 默认 0.10rad(5.7deg),
            // 这里至少放到与核心同一口径, 否则 2D AMCL 在行驶中永远被门限挡在外面.
            const double yaw_limit = std::max(amcl_strong_yaw_sigma_, 0.10);
            if (yaw_sd > yaw_limit || !observable_dir) return;
            if (amcl_dev_streak_ < 2) return;
            if (wall - amcl_last_feed_wall_ < 1.0 / std::max(0.1, amcl_healthy_feed_hz_)) return;
        } else {
            // 3D 定位健康且处于电梯窗口: 只有 2D 位姿各方向都可信 (absolute.strong_*),
            // 且连续两次与核心位姿偏差超标时才低频提供 (防单帧误匹配)
            const bool trusted =
                std::sqrt(std::max(e.cov_xx, e.cov_yy)) <= amcl_strong_sigma_ &&
                std::sqrt(std::max(0.0, e.cov_yaw)) <= amcl_strong_yaw_sigma_;
            if (!trusted || amcl_dev_streak_ < 2) return;
            if (wall - amcl_last_feed_wall_ < 1.0 / std::max(0.1, amcl_healthy_feed_hz_)) return;
        }
    }

    // 投递前再校验加载代号 (E03 "旧任务晚返回"): 本任务计算期间发生了切图, 带着旧图结果的位姿不能进新图.
    if (switch_gen_.load() != job_gen || map_switch_busy_.load()) return;

    // 观测质量分级 (2026-12-25 E09): "可用于局部跟踪" vs "可用于楼层重锚". 核心只凭协方差判强锚, 而轿厢
    // 里的局部解很尖锐 (协方差小); 近方形轿厢旋转 90°/180° 的别名、低解释度 (门外地图缺墙/遮挡)、
    // 还没收敛 (重定位态) 都说明它只能跟踪. 非锚点级观测的协方差放大到强锚门限之上
    // (inflateToTrackingGrade): 仍 <= sigma_max 可用于修正, 但不再豁免判丢/锁定, 也不参与大修正确认.
    const bool anchor_grade =
        e.explained >= amcl_min_explained_ &&
        (use_ndt ? (e.peak_margin >= amcl_min_cluster_weight_ && !ndt_.relocalizing())
                 : e.cluster_weight >= amcl_min_cluster_weight_);
    rosiwit_slam::PlanarCov2 cov2;
    cov2.xx = std::max(0.0, e.cov_xx);
    cov2.xy = e.cov_xy;
    cov2.yy = std::max(0.0, e.cov_yy);
    cov2.yaw = std::max(0.0, e.cov_yaw);
    if (!anchor_grade) {
        cov2 = rosiwit_slam::inflateToTrackingGrade(cov2, amcl_strong_sigma_, amcl_strong_yaw_sigma_);
    }

    // 位姿是 base 系 (扫描点已换到 base_link); 协方差 (ROS 顺序 x,y,z,rx,ry,rz):
    // 平面与航向来自粒子云 (含不可观方向的大 sigma), z/roll/pitch 2D 雷达观测不到 -> 不可信.
    // 核心按方向采纳: 不可信的方向不会被它拉走; 各方向都可信 = 强锚.
    geometry_msgs::PoseWithCovarianceStamped m;
    m.header.frame_id = kMapFrame;
    m.header.stamp = amcl_scan_stamp_;   // 扫描时刻 (核心的有效窗 0.5s)
    m.pose.pose.position.x = e.x;
    m.pose.pose.position.y = e.y;
    m.pose.pose.position.z = cp.z;
    m.pose.pose.orientation.z = std::sin(0.5 * e.yaw);
    m.pose.pose.orientation.w = std::cos(0.5 * e.yaw);
    m.pose.covariance[0] = cov2.xx;
    m.pose.covariance[1] = cov2.xy;
    m.pose.covariance[6] = cov2.xy;
    m.pose.covariance[7] = cov2.yy;
    m.pose.covariance[14] = kUntrustedVarTrans;
    m.pose.covariance[21] = kUntrustedVarRot;
    m.pose.covariance[28] = kUntrustedVarRot;
    m.pose.covariance[35] = cov2.yaw;
    engine_.onAbsoluteUntrustedMsg(
        boost::make_shared<geometry_msgs::PoseWithCovarianceStamped>(m));
    ++amcl_feed_sent_;
    amcl_last_feed_wall_ = wall;
}

void Ros1SlamInterface::onInitialPoseMsg(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg) {
    if (!msg) return;
    // 切图装载期间核心长持 core_mu_: 回调在 io 线程上, 这里 applyInitPose 会把 io 线程
    // 卡到装图结束 (心跳/TF 全停). 新图初始位姿由 /switch_map 请求自带, 装载期间的
    // /initialpose 直接丢弃.
    if (map_switch_busy_.load()) return;
    if (!aux2d_enabled_ || slam_mode_ != SlamMode::LOCALIZATION) {
        engine_.applyInitPose(*msg, /*zero_if_insane=*/false, /*force_z_zero=*/false);
        return;
    }
    std::lock_guard<std::mutex> lk(g_amcl_api_mu);
    const double wall = ros::WallTime::now().toSec();
    const auto& pos = msg->pose.pose.position;
    const auto& q = msg->pose.pose.orientation;
    const double qn = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                  1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const bool use_ndt = ndt_mode_;
    const char* tag = use_ndt ? "[ndt]" : "[amcl]";
    const rosiwit_slam::AmclEstimate prev = use_ndt ? ndt_.estimate() : amcl_.estimate();
    const bool loc_ready = use_ndt ? ndt_.ready() : amcl_.ready();
    Elevator2dPhase gate_phase = Elevator2dPhase::Off;
    {
        std::lock_guard<std::mutex> gate_lk(amcl_gate_mu_);
        gate_phase = amcl_gate_.phase;
    }
    const bool gate_active = (gate_phase != Elevator2dPhase::Off);
    // 回滚保护只对当前这张图生效 (E03): 刚切图、2D 任务还没在新图上重建时, 定位器里仍是上一层的
    // 距离场和估计, 不能拿它否决新楼层上的 initialpose.
    const bool map_current = (amcl_map_gen_ == switch_gen_.load());
    if (g_amcl_api_have_scan && map_current && wall - g_amcl_api_scan_wall < 1.5 &&
        gate_active && loc_ready && prev.valid &&
        std::isfinite(pos.x) && std::isfinite(pos.y) && std::isfinite(qn) && qn >= 0.5) {
        const double cand_expl = use_ndt
            ? ndt_.explainedAt(pos.x, pos.y, yaw, g_amcl_api_pts, g_amcl_api_sensor_x, g_amcl_api_sensor_y)
            : amcl_.explainedAt(pos.x, pos.y, yaw, g_amcl_api_pts, g_amcl_api_sensor_x, g_amcl_api_sensor_y);
        const double cur_expl = use_ndt
            ? ndt_.explainedAt(prev.x, prev.y, prev.yaw, g_amcl_api_pts, g_amcl_api_sensor_x, g_amcl_api_sensor_y)
            : amcl_.explainedAt(prev.x, prev.y, prev.yaw, g_amcl_api_pts, g_amcl_api_sensor_x, g_amcl_api_sensor_y);
        Elevator2dOverrideInput ov;
        ov.gate_active = gate_active;
        ov.seed_is_jump = true;
        ov.seeded = true;
        ov.ready = loc_ready;
        ov.prev_valid = prev.valid;
        ov.updates = amcl_updates_;
        ov.min_updates = amcl_min_updates_;
        ov.cur_explained = cur_expl;
        ov.min_explained = amcl_min_explained_;
        ov.cluster_weight = prev.cluster_weight;
        ov.min_cluster_weight = amcl_min_cluster_weight_;
        ov.cand_explained = cand_expl;
        if (shouldRejectInitialPose(ov)) {
            std::cout << tag << " reject /initialpose (explained cand=" << cand_expl
                      << " current=" << cur_expl << "): keep core/2D pose ("
                      << prev.x << ", " << prev.y << ", " << prev.yaw * 180.0 / M_PI
                      << "deg)" << std::endl;
            return;
        }
    }
    engine_.applyInitPose(*msg, /*zero_if_insane=*/false, /*force_z_zero=*/false);
}

} // namespace rosiwit_slam_ros1
