// src/algorithms/localization/bridge_controller.cpp
#include "algorithms/localization/bridge_controller.h"

#include <cmath>

namespace rosiwit_slam {
namespace bridge {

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
    weak_time_ = recover_time_ = 0.0;
    weak_frames_ = valid_frames_ = invalid_streak_ = 0;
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
    }
}

void BridgeController::onReanchored() {
    recover_time_ = 0.0;
    valid_frames_ = 0;
    invalid_streak_ = 0;
    weak_time_ = 0.0;
    weak_frames_ = 0;
    d_ = Decision{};
    enter(Stage::Trusted, "reanchored");
}

const Decision& BridgeController::onFrame(const Facts& f) {
    // 帧间时长：同一时间戳只算一次（结算补交、重复帧）。
    double dt = 0.0;
    if (has_stamp_ && f.stamp > last_stamp_) dt = f.stamp - last_stamp_;
    const bool fresh = !has_stamp_ || f.stamp != last_stamp_;
    has_stamp_ = true;
    last_stamp_ = f.stamp;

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
    d_ = nd;

    const bool weak = f.localized && f.fitness_joint >= 0.0 && f.fitness_joint < p_.weak_fitness;
    const bool valid_frame = f.localized && f.accepted && f.motion_consistent && f.fitness_joint >= p_.local_min_fitness;
    const char* lost_reason = f.forbidden.map_switch ? "map_switch" : "lost";

    switch (stage_) {
        case Stage::Trusted: {
            if (!f.localized) {
                if (f.forbidden.lost || f.forbidden.map_switch) {
                    weak_time_ = 0.0;
                    weak_frames_ = 0;
                }
                break;
            }
            if (weak && fresh) {
                addTime(weak_time_, dt);
                ++weak_frames_;
            } else if (!weak) {
                weak_time_ = 0.0;
                weak_frames_ = 0;
            }
            d_.weak_frames = weak_frames_;
            if ((weak && weak_time_ >= p_.weak_s) || (f.fitness_joint >= 0.0 && f.fitness_joint < p_.sharp_drop_fitness)) {
                recover_time_ = 0.0;
                valid_frames_ = 0;
                invalid_streak_ = 0;
                enter(Stage::Prepare, weak_time_ >= p_.weak_s ? "weak_streak" : "sharp_drop");
            }
            break;
        }
        case Stage::Prepare: {
            if (!f.localized) {
                if (f.forbidden.lost || f.forbidden.map_switch) enter(Stage::Isolated, lost_reason);
                break;
            }
            if (fresh) {
                if (valid_frame) {
                    ++valid_frames_;
                    invalid_streak_ = 0;
                } else if (!f.accepted) {
                    ++invalid_streak_;
                }
                // 分数回升看的是底图: 联合目标的分数是自证的, 换到联合目标之后只有新鲜的底图探测能证明回升。
                const bool base_recovered = f.fitness_base >= 0.0 && f.fitness_base_age_s <= p_.probe_stale_s
                                                ? f.fitness_base >= p_.weak_fitness
                                                : (!f.on_joint_target && f.fitness_joint >= p_.weak_fitness);
                if (base_recovered) addTime(recover_time_, dt);
                else recover_time_ = 0.0;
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
            // 准备阶段还没有预算：连续不被接受的帧按候选验证的同一尺度判（三倍）。
            if (invalid_streak_ >= p_.candidate_frames * 3) enter(Stage::Isolated, "no_valid_candidate");
            break;
        }
        case Stage::LocalBridging: {
            if (!f.localized) {
                enter(Stage::Isolated, lost_reason);
                break;
            }
            if (fresh) {
                // 局部健康：匹配被接受且联合分数够；否则累计，一次高分只清自己这个计数。
                const bool local_bad = !f.accepted || f.fitness_joint < p_.local_min_fitness;
                if (local_bad) addTime(d_.local_bad_s, dt);
                else d_.local_bad_s = 0.0;
                // 全局不确定度：底图探测新鲜且低于判丢线；停更的探测是未知，既不计也不清。
                const bool base_fresh = f.fitness_base >= 0.0 && f.fitness_base_age_s <= p_.probe_stale_s;
                if (base_fresh && f.fitness_base < p_.lost_fitness) addTime(d_.global_bad_s, dt);
                else if (base_fresh) d_.global_bad_s = 0.0;
                // 预算：按未验证里程与时长增长；独立验证通过的帧刷新。
                if (f.stable_checked && f.stable_verified) {
                    d_.unverified_m = 0.0;
                    d_.unverified_s = 0.0;
                } else {
                    d_.unverified_m += std::max(0.0, f.step_m);
                    addTime(d_.unverified_s, dt);
                }
                const double rate = p_.budget_odom_rate + std::sin(p_.budget_yaw_bias_deg * M_PI / 180.0);
                d_.err_est_m = p_.budget_start_err_m + d_.unverified_m * rate;
                d_.over_budget = d_.err_est_m > p_.budget_tolerance_m || d_.unverified_m > p_.max_unverified_m ||
                                 d_.unverified_s > p_.max_unverified_s;
            }
            if (d_.local_bad_s >= p_.local_lost_s) {
                enter(Stage::Isolated, "local_unhealthy");
                break;
            }
            if (d_.global_bad_s >= p_.global_lost_s) {
                enter(Stage::Isolated, "global_uncertain");
                break;
            }
            if (d_.over_budget) {
                enter(Stage::Isolated, "over_budget");
                break;
            }
            d_.candidate_write = fresh && f.stable_checked && f.stable_verified && !f.forbidden.any();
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
    // 禁写条件、非定位态：任何阶段都不授权新写门。
    if (f.forbidden.any() || !f.localized) d_.candidate_write = false;
    d_.prepare_joint = (stage_ == Stage::Prepare || stage_ == Stage::LocalBridging);
    d_.allow_local_tracking = (stage_ == Stage::LocalBridging);
    d_.degraded = (stage_ == Stage::LocalBridging || stage_ == Stage::Isolated);
    return d_;
}

}  // namespace bridge
}  // namespace rosiwit_slam
