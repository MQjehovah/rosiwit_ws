// src/algorithms/localization/bridge_controller.cpp
#include "algorithms/localization/bridge_controller.h"

#include <algorithm>
#include <cmath>

namespace rosiwit_slam {
namespace bridge {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kClockJumpS = 1.0;   // 传感器时间倒退超过它 = 时钟跳变 (重启 / 换源), 按新基准重新起算
}

const char* stageName(Stage s) {
    switch (s) {
        case Stage::Prepare:       return "prepare";
        case Stage::LocalBridging: return "local_bridging";
        case Stage::Isolated:      return "isolated";
        default:                   return "trusted";
    }
}

void BridgeController::reset() {
    stage_ = Stage::Trusted;
    reason_ = "";
    d_ = Decision{};
    has_stamp_ = false;
    last_stamp_ = 0.0;
    fresh_ = false;
    localized_ = false;
    forbidden_ = Forbidden{};
    weak_time_ = recover_time_ = prepare_time_ = 0.0;
    weak_frames_ = valid_frames_ = verified_streak_ = 0;
    last_probe_ = 0;
    last_probe_stamp_ = 0.;
    local_valid_ = false;
    pending_step_m_ = pending_dt_ = 0.0;
}

void BridgeController::enter(Stage s, const char* reason) {
    stage_ = s;
    reason_ = reason;
    d_.stage = s;
    d_.reason = reason;
    d_.isolate = (s == Stage::Isolated);
    if (s == Stage::LocalBridging) {
        d_.unverified_m = 0.0;
        d_.unverified_s = 0.0;
        d_.err_est_m = p_.budget_start_err_m;
        d_.over_budget = false;
        d_.local_bad_s = 0.0;
        d_.global_bad_s = 0.0;
        verified_streak_ = 0;
        d_.verified_streak = 0;
    }
    if (s == Stage::Prepare) {
        prepare_time_ = 0.0;
        valid_frames_ = 0;
        d_.valid_frames = 0;
        recover_time_ = 0.0;
    }
    // 上一段最后那一帧的位移 / 时长不能带进新阶段 (预算是安全量, 不带脏值)。
    pending_step_m_ = pending_dt_ = 0.0;
}

void BridgeController::onReanchored() {
    recover_time_ = 0.0;
    prepare_time_ = 0.0;
    valid_frames_ = verified_streak_ = 0;
    weak_time_ = 0.0;
    weak_frames_ = 0;
    pending_step_m_ = pending_dt_ = 0.0;
    d_ = Decision{};
    enter(Stage::Trusted, "reanchored");
}

void BridgeController::noteGlobalSupport() {
    if (stage_ != Stage::LocalBridging) return;
    d_.unverified_m = 0.0;
    d_.unverified_s = 0.0;
    d_.global_bad_s = 0.0;
    d_.err_est_m = p_.budget_start_err_m;
    d_.over_budget = false;
    pending_step_m_ = pending_dt_ = 0.0;
}

Stage BridgeController::beginFrame(const Facts& f) {
    // 帧间时长：同一时间戳只算一次（结算补交、重复帧）；小幅倒退不算新帧、也不改基准；倒退超过 1 s 是时钟跳变，
    // 按新基准重新起算 (不累计时长)。向前跳变没有对称处理 (dt 全额累计, 一帧就到时限 —— 保守方向, 可接受)。
    double dt = 0.0;
    const bool backwards = has_stamp_ && f.stamp < last_stamp_;
    if (backwards && last_stamp_ - f.stamp > kClockJumpS) {
        last_stamp_ = f.stamp;
        fresh_ = true;
    } else if (backwards) {
        fresh_ = false;
    } else {
        if (has_stamp_ && f.stamp > last_stamp_) dt = f.stamp - last_stamp_;
        fresh_ = !has_stamp_ || f.stamp != last_stamp_;
        has_stamp_ = true;
        last_stamp_ = f.stamp;
    }
    localized_ = f.localized;
    forbidden_ = f.forbidden;

    Decision nd;
    nd.stage = stage_;
    nd.reason = reason_;
    nd.unverified_m = d_.unverified_m;
    nd.unverified_s = d_.unverified_s;
    nd.err_est_m = d_.err_est_m;
    nd.local_bad_s = d_.local_bad_s;
    nd.global_bad_s = d_.global_bad_s;
    nd.over_budget = d_.over_budget;
    nd.weak_frames = weak_frames_;
    nd.valid_frames = valid_frames_;
    nd.verified_streak = verified_streak_;
    d_ = nd;

    const bool weak = f.localized && f.fitness_joint >= 0.0 && f.fitness_joint < p_.weak_fitness;
    const bool valid_frame = f.localized && f.motion_consistent && f.fitness_joint >= p_.local_min_fitness;
    local_valid_ = valid_frame && f.accepted && !forbidden_.any();
    const bool base_fresh = f.fitness_base >= 0.0 && f.fitness_base_age_s >= 0.0 &&
                            f.fitness_base_age_s <= p_.probe_stale_s;
    const bool sample = fresh_ && base_fresh && (!f.probe_id || f.probe_id > last_probe_);
    double sample_dt = dt;
    if (sample && f.probe_id) {
        if (last_probe_ && f.stamp > last_probe_stamp_)
            sample_dt = std::min(p_.probe_stale_s, f.stamp - last_probe_stamp_);
        last_probe_ = f.probe_id;
        last_probe_stamp_ = f.stamp;
    }

    switch (stage_) {
        case Stage::Trusted: {
            if (!f.localized) {
                if (f.forbidden.lost) {
                    weak_time_ = 0.0;
                    weak_frames_ = 0;
                }
                break;
            }
            if (weak && fresh_) {
                addTime(weak_time_, dt);
                ++weak_frames_;
            } else if (!weak) {
                weak_time_ = 0.0;
                weak_frames_ = 0;
            }
            d_.weak_frames = weak_frames_;
            if ((weak && weak_time_ >= p_.weak_s) || (f.fitness_joint >= 0.0 && f.fitness_joint < p_.sharp_drop_fitness)) {
                enter(Stage::Prepare, weak_time_ >= p_.weak_s ? "weak_streak" : "sharp_drop");
            }
            break;
        }
        case Stage::Prepare: {
            if (!f.localized) {
                if (f.forbidden.lost) enter(Stage::Isolated, "lost");
                break;
            }
            if (fresh_) {
                addTime(prepare_time_, dt);
                // 准备阶段的有效帧要连续：运动一致且当前目标（切过来的联合目标）能解释扫描。不要求被全局接受：
                // 联合目标的分数是自证的，能不能信任由后面的独立验证与预算决定。无效帧清零（跳变打断验证）。
                if (valid_frame) ++valid_frames_;
                else valid_frames_ = 0;
                // 分数回升看的是底图：联合目标的分数是自证的，换到联合目标之后只有新鲜的底图探测能证明回升。
                if (sample) {
                    if (f.fitness_base >= p_.weak_fitness) addTime(recover_time_, sample_dt);
                    else recover_time_ = 0.;
                } else if (!base_fresh) {
                    if (!f.on_joint_target && valid_frame && f.fitness_joint >= p_.weak_fitness)
                        addTime(recover_time_, dt);
                    else recover_time_ = 0.;
                }
            }
            d_.valid_frames = valid_frames_;
            if (recover_time_ >= p_.weak_s) {
                weak_time_ = 0.0;
                weak_frames_ = 0;
                enter(Stage::Trusted, "recovered");
                break;
            }
            if (valid_frames_ >= p_.candidate_frames) {
                enter(Stage::LocalBridging, "candidate_ok");
                break;
            }
            // 等联合目标建好并切过来要时间；这么久还没凑够有效帧就隔离（走原保护）。
            if (prepare_time_ >= p_.prepare_s) enter(Stage::Isolated, "no_valid_candidate");
            break;
        }
        case Stage::LocalBridging: {
            if (!f.localized) {
                enter(Stage::Isolated, "lost");
                break;
            }
            if (fresh_) {
                // 局部健康：匹配被接受且联合分数够；否则累计，一次高分只清自己这个计数。
                const bool local_bad = !f.motion_consistent || !f.accepted || f.fitness_joint < p_.local_min_fitness;
                if (local_bad) addTime(d_.local_bad_s, dt);
                else d_.local_bad_s = 0.0;
                // 全局不确定度：底图探测新鲜且低于判丢线；停更的探测是未知，既不计也不清。
                if (sample && f.fitness_base < p_.lost_fitness) addTime(d_.global_bad_s, sample_dt);
                else if (sample) d_.global_bad_s = 0.0;
                // 预算里按里程增长的那一部分；时长与刷新在 finishFrame（要知道这一帧的验证结论）。
                pending_step_m_ = std::max(0.0, f.step_m);
                pending_dt_ = dt;
            } else {
                // A frozen sensor clock must not hide motion or renew trust.
                pending_step_m_ = std::max(0.0, f.step_m);
                pending_dt_ = 0.0;
            }
            if (d_.local_bad_s >= p_.local_lost_s) {
                enter(Stage::Isolated, "local_unhealthy");
                break;
            }
            // 全局不确定的隔离判定在 finishFrame: 独立验证通过的帧先清计数 (任务书 5.2: 没有独立支撑时才只允许有界桥接)。
            break;
        }
        case Stage::Isolated: {
            d_.degraded = true;
            d_.isolate = false;   // 只在进入隔离的那一帧为真
            break;
        }
        default:
            break;
    }
    return stage_;
}

const Decision& BridgeController::finishFrame(bool stable_checked, bool stable_verified, bool stable_proven) {
    if (stage_ == Stage::LocalBridging) {
        // Check the complete step before permitting reacquisition. A single
        // match at the far end of a jump cannot make that jump trustworthy.
        d_.unverified_m += pending_step_m_;
        addTime(d_.unverified_s, pending_dt_);
        const double rate = p_.budget_odom_rate + std::sin(p_.budget_yaw_bias_deg * kPi / 180.0);
        d_.err_est_m = p_.budget_start_err_m + d_.unverified_m * rate;
        d_.over_budget = d_.err_est_m > p_.budget_tolerance_m || d_.unverified_m > p_.max_unverified_m ||
                         d_.unverified_s > p_.max_unverified_s;
        const bool support = fresh_ && local_valid_ && stable_checked && stable_verified && !d_.over_budget;
        if (support) noteGlobalSupport();
        if (support && stable_proven) verified_streak_ = std::min(p_.verified_frames, verified_streak_ + 1);
        else verified_streak_ = 0;
        d_.verified_streak = verified_streak_;
        if (d_.over_budget) enter(Stage::Isolated, "over_budget");
        else if (d_.global_bad_s >= p_.global_lost_s) enter(Stage::Isolated, "global_uncertain");
        else {
            // 新写门的候选授权：点集有来源证明 (学习锚)、连续 verified_frames 帧验证通过、无禁写条件、定位态。
            // 实际放行还要过新写门开关、机器人位置与写图门里的位姿稳定 (流水线)。
            d_.candidate_write = fresh_ && stable_proven && verified_streak_ >= p_.verified_frames &&
                                 localized_ && !forbidden_.any();
        }
    }
    // 禁写条件、非定位态：任何阶段都不授权新写门。
    if (forbidden_.any() || !localized_) d_.candidate_write = false;
    d_.prepare_joint = (stage_ == Stage::Prepare || stage_ == Stage::LocalBridging);
    d_.allow_local_tracking = (stage_ == Stage::LocalBridging);
    d_.degraded = (stage_ == Stage::LocalBridging || stage_ == Stage::Isolated);
    return d_;
}

const Decision& BridgeController::onFrame(const Facts& f) {
    beginFrame(f);
    return finishFrame(f.stable_checked, f.stable_verified, f.stable_proven);
}

}  // namespace bridge
}  // namespace rosiwit_slam
