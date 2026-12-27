// include/algorithms/localization/bridge_controller.h
//
// 桥接状态机（任务书 5.2；桥接设计第 3～4 节；2026-12-27，P4）。
//
// 机器人驶入堆货或布局变化区时，底图分数低于 0.60 也能在独立验证通过、误差在预算内的情况下继续局部跟踪
// 并报表降级；矛盾、跟踪失败、超预算或长期失去校验时隔离。四个阶段按传感器时间逐帧判定：
//   可信跟踪 → 准备（底图分数持续偏弱，或单帧急降；从这一刻起逐帧准备联合目标、隔离新写入）
//   → 局部桥接（连续几个有效帧的候选验证通过；局部健康与全局不确定度两个独立计数；误差预算）
//   → 隔离（预算耗尽、计数超限、失锁），直到独立的全局支持确认。
//
// 只依赖标准库和 Eigen；不依赖维护器内部、磁盘、点云。流水线每帧把事实交进来，在帧边界读决策。
#pragma once

#include <cmath>
#include <cstdint>

#include <Eigen/Core>

namespace rosiwit_slam {
namespace bridge {

enum class Stage : uint8_t { Trusted = 0, Prepare, LocalBridging, Isolated };
const char* stageName(Stage s);

struct Params {
    double weak_fitness = 0.70;        // 进入准备：底图分数低于它持续 weak_s（monitor.degraded_fitness）
    double weak_s = 0.5;               //   按传感器时间
    double sharp_drop_fitness = 0.60;  //   或单帧低于它（accept.min_coverage）
    double prepare_s = 3.0;            // 准备阶段的时限：这么久还没有凑够有效帧 → 隔离（等联合目标建好并切过来）
    int    candidate_frames = 3;       // 候选验证：连续几个不同时间戳的有效帧
    double local_min_fitness = 0.60;   // 局部跟踪有效：联合分数下限（accept.min_coverage）
    double local_lost_s = 3.0;         // 局部不健康累计 → 隔离
    double lost_fitness = 0.60;        // 全局不确定度：新鲜的底图分数低于它（monitor.lost_fitness）
    double global_lost_s = 3.0;        //   累计 → 隔离
    double probe_stale_s = 3.0;        // 底图探测的新鲜度
    int    verified_frames = 3;        // 新写门的候选授权: 连续几个不同时间戳的帧独立验证通过 (设计: “独立验证连续通过”)
    double budget_start_err_m = 0.05;  // 预算起点（m）
    double budget_odom_rate = 0.02;    // 里程误差率
    double budget_yaw_bias_deg = 1.0;  // 航向偏差（度）
    double budget_tolerance_m = 0.30;  // 容差（m，现场配置）
    double max_unverified_m = 20.0;    // 未验证里程上限（m，现场配置）
    double max_unverified_s = 60.0;    // 未验证时长上限（s，现场配置）
    /// 分数门限都在 [0, 1]；容差、两个上限、各个时长都必须 > 0 且有限；计数为正。
    bool valid() const {
        auto fin = [](double v) { return std::isfinite(v); };
        auto unit = [&](double v) { return fin(v) && v >= 0.0 && v <= 1.0; };
        auto pos = [&](double v) { return fin(v) && v > 0.0; };
        return unit(weak_fitness) && unit(sharp_drop_fitness) && unit(local_min_fitness) && unit(lost_fitness) &&
               pos(weak_s) && pos(prepare_s) && pos(local_lost_s) && pos(global_lost_s) && pos(probe_stale_s) &&
               pos(budget_tolerance_m) && pos(max_unverified_m) && pos(max_unverified_s) &&
               fin(budget_start_err_m) && budget_start_err_m >= 0.0 && fin(budget_odom_rate) && budget_odom_rate >= 0.0 &&
               fin(budget_yaw_bias_deg) && candidate_frames > 0 && verified_frames > 0;
    }
};

/// 原有禁写条件（任务书 5.2、持久工作图设计 6.1）：任何一条为真都不授权新写门。
/// （换图由流水线直接把状态机复位到可信跟踪，不经过这里。）
struct Forbidden {
    bool lost = false;
    bool false_lock = false;
    bool elevator = false;
    bool corridor_degenerate = false;
    bool rollback_window = false;
    bool shadow = false;
    bool any() const {
        return lost || false_lock || elevator || corridor_degenerate || rollback_window || shadow;
    }
};

/// 流水线每帧给出的事实。只放判据要用的量，不放点云。
struct Facts {
    double stamp = 0.0;                // 传感器时间（帧末）
    bool localized = false;
    bool accepted = false;             // 匹配被接受
    bool on_joint_target = false;      // 当前目标是联合目标 (工作图 ∪ 子图): 它的分数是自证的, 不能证明底图回升
    double fitness_joint = -1.0;       // 当前目标的分数（桥接时是联合目标）
    double fitness_base = -1.0;        // 后台纯底图探测（−1 = 没有）
    double fitness_base_age_s = 1e9;   //   距现在多久
    bool motion_consistent = true;     // 短窗运动一致
    uint64_t probe_id = 0;            // 0 = direct caller supplying a new sample on each frame
    bool stable_checked = false;       // 本帧算过独立稳定结构验证
    bool stable_verified = false;      //   结论
    bool stable_proven = false;        //   验证用的点集有来源证明（学习锚）；onFrame 把它带给 finishFrame
    double step_m = 0.0;               // 这一帧的位移
    Forbidden forbidden;
};

struct Decision {
    Stage stage = Stage::Trusted;
    bool prepare_joint = false;        // 逐帧准备联合目标（准备起）
    bool allow_local_tracking = false; // 底图低于 0.60 也继续局部跟踪
    bool degraded = false;             // 对报表降级
    bool isolate = false;              // 本帧进入隔离
    bool candidate_write = false;      // 新写门的候选授权（连续 verified_frames 帧验证通过、点集有来源证明、无禁写条件）
    bool over_budget = false;
    double err_est_m = 0.0;
    double unverified_m = 0.0;
    double unverified_s = 0.0;
    int weak_frames = 0;               // 进入准备的弱帧计数（诊断）
    int valid_frames = 0;              // 候选验证的有效帧计数（诊断）
    int verified_streak = 0;           // 连续验证通过的帧数（诊断）
    double local_bad_s = 0.0;
    double global_bad_s = 0.0;
    const char* reason = "";
};

class BridgeController {
public:
    void configure(const Params& p) { p_ = p.valid() ? p : Params{}; }
    const Params& params() const { return p_; }
    /// 换图、失锁、位姿注入：回到可信跟踪。
    void reset();
    /// 每帧一次，按传感器时间的顺序调用。同一时间戳的帧只算一次。
    /// 等价于 beginFrame(f) 再 finishFrame(f.stable_checked, f.stable_verified)。
    const Decision& onFrame(const Facts& f);
    /// 两步接口（流水线用）：先按分数、运动与两个计数器判定阶段，再由调用方按阶段决定要不要做独立验证，
    /// 把结果交给 finishFrame 刷新预算、决定授权。这样验证结果当帧生效，不差一帧。
    /// stable_proven：验证用的稳定点有来源证明（学习锚）。没有来源证明的验证只能刷新预算、不能授权新写门。
    Stage beginFrame(const Facts& f);
    const Decision& finishFrame(bool stable_checked, bool stable_verified, bool stable_proven = false);
    /// 独立的全局支持确认（回锚）：回到可信跟踪，预算清零。
    void onReanchored();
    /// 独立的全局支持确认但不换阶段（探测重锚落地、底图支撑仍低、桥接保留）：只刷新预算、清全局不确定度，
    /// 阶段不动，授权所需的连续验证帧数也不动。
    void noteGlobalSupport();
    const Decision& last() const { return d_; }
    Stage stage() const { return stage_; }
    /// 进入当前阶段的原因（诊断）。
    const char* reason() const { return reason_; }

private:
    void enter(Stage s, const char* reason);
    static void addTime(double& acc, double dt) { if (dt > 0.0) acc += dt; }

    Params p_;
    Decision d_;
    Stage stage_ = Stage::Trusted;
    const char* reason_ = "";
    bool has_stamp_ = false;
    double last_stamp_ = 0.0;
    bool fresh_ = false;               // beginFrame 判定: 这一帧的时间戳是不是新的
    bool localized_ = false;           // beginFrame 记下的事实, finishFrame 要用
    Forbidden forbidden_;
    bool local_valid_ = false;
    uint64_t last_probe_ = 0;
    double last_probe_stamp_ = 0.;
    double pending_step_m_ = 0.0;      // 这一帧的位移与时长: finishFrame 按验证结论决定计入预算还是刷新
    double pending_dt_ = 0.0;
    double weak_time_ = 0.0;           // Trusted：底图分数偏弱累计
    double recover_time_ = 0.0;        // Prepare：分数回升累计
    double prepare_time_ = 0.0;        // Prepare：进入准备后的时长 (时限)
    int weak_frames_ = 0;
    int valid_frames_ = 0;             // Prepare：连续有效帧（无效帧清零）
    int verified_streak_ = 0;          // LocalBridging：连续验证通过的帧数
};

}  // namespace bridge
}  // namespace rosiwit_slam
