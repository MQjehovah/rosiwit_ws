// test/test_bridge_controller.cpp
//
// 桥接状态机的契约（任务书 5.2；桥接设计第 3～5 节；2026-12-27，P4；T14、T15 的逻辑部分）：
// 四个阶段按传感器时间逐帧判定；局部健康与全局不确定度分开计数；误差预算按未验证里程增长、独立验证通过才刷新；
// 禁写条件在任何阶段都不授权新写门。合成事实序列，不构造流水线。
#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <string>
#include <vector>

#include "algorithms/localization/bridge_controller.h"
#include "algorithms/localization/bridge_motion.h"

using namespace rosiwit_slam::bridge;

namespace {

TEST(BridgeMotion, AccumulatedDriftGapAndTiltedGyro) {
    using namespace rosiwit_slam;
    MotionCheck check;
    PoseStamped odom, pose;
    IMUSample gyro;
    const V3D up = V3D::UnitY(), bias(0., .2, 0.);
    auto sample = [&](double t, bool anchor) {
        gyro.time = odom.time = t;
        gyro.gyro = up + bias;
        odom.trans.x() = t;
        check.onImu(gyro);
        check.onOdom(odom);
        pose.rot = Eigen::AngleAxisd(t, V3D::UnitZ()).toRotationMatrix();
        return check.evaluate(t, pose, up, bias, anchor);
    };
    EXPECT_FALSE(sample(0.,false).available);
    EXPECT_TRUE(sample(0.,true).consistent);
    for (int i = 1; i <= 20; ++i) {
        pose.trans.x() = .05*i;
        EXPECT_TRUE(sample(.05*i,false).consistent);
    }
    pose.trans.x() += .45;
    EXPECT_FALSE(sample(1.05,false).consistent);
    EXPECT_FALSE(sample(2.,false).available);
    EXPECT_TRUE(sample(2.,true).consistent);
    pose.rot.setIdentity();
    EXPECT_FALSE(check.evaluate(2.,pose,up,bias,false).consistent);
    EXPECT_FALSE(check.evaluate(2.5,pose,up,bias,false).available);
    check.reset();
    EXPECT_FALSE(sample(2.6,false).available);
}

Facts good(double t, double fitness = 0.95) {
    Facts f;
    f.stamp = t;
    f.localized = true;
    f.accepted = true;
    f.fitness_joint = fitness;
    f.motion_consistent = true;
    return f;
}

// 把一条轨迹喂进去，返回阶段变化 (时间, 阶段) 的序列。
std::vector<std::pair<double, Stage>> run(BridgeController& c, double t0, double t1, double dt,
                                          const std::function<Facts(double)>& gen) {
    std::vector<std::pair<double, Stage>> out;
    Stage last = c.stage();
    out.emplace_back(t0, last);
    const int n = static_cast<int>(std::llround((t1 - t0) / dt));
    for (int i = 1; i <= n; ++i) {
        const double t = t0 + i * dt;
        const Decision& d = c.onFrame(gen(t));
        if (d.stage != last) {
            last = d.stage;
            out.emplace_back(t, last);
        }
    }
    return out;
}

// 直接进入局部桥接：底图分数持续偏弱 (0.60～0.70 之间) weak_s 秒 → 准备 → 3 个有效帧 (换到联合目标之后)。
// 单帧低于 0.60 的急降另行测试 (第一帧就进入准备)。
void driveToBridging(BridgeController& c, double& t) {
    t = 0.0;
    for (int i = 0; i < 10; ++i) c.onFrame(good(t += 0.1, 0.90));
    for (int i = 0; i < 6; ++i) c.onFrame(good(t += 0.1, 0.65));     // 底图 0.65: 0.5 s 后进入准备
    ASSERT_EQ(c.stage(), Stage::Prepare);
    EXPECT_EQ(c.reason(), std::string("weak_streak"));
    for (int i = 0; i < 3; ++i) {                                    // 联合目标 0.95: 候选验证
        Facts f = good(t += 0.1, 0.95);
        f.on_joint_target = true;
        c.onFrame(f);
    }
    ASSERT_EQ(c.stage(), Stage::LocalBridging);
}

double firstTime(const std::vector<std::pair<double, Stage>>& seq, Stage s) {
    for (const auto& p : seq)
        if (p.second == s) return p.first;
    return -1.0;
}

}  // namespace

// 桥接设计第 5 节第一行：可信起步后突发遮挡，底图 0.45 —— 单帧急降，第一帧就进入准备（不再等 1 Hz tick）；
// 3 个有效帧后局部桥接，报表降级；预算内一直保持。
TEST(BridgeController, SuddenOcclusionPreparesBeforeLost) {
    BridgeController c;
    double t = 0.0;
    for (int i = 0; i < 10; ++i) c.onFrame(good(t += 0.1, 0.90));
    ASSERT_EQ(c.stage(), Stage::Trusted);
    const Decision& first = c.onFrame(good(t += 0.1, 0.45));
    EXPECT_EQ(first.stage, Stage::Prepare) << "低于 0.60 的第一帧就准备";
    EXPECT_TRUE(first.prepare_joint);
    EXPECT_EQ(c.reason(), std::string("sharp_drop"));
    for (int i = 0; i < 3; ++i) {
        Facts f = good(t += 0.1, 0.95);
        f.on_joint_target = true;
        c.onFrame(f);
    }
    ASSERT_EQ(c.stage(), Stage::LocalBridging);
    // 预算内（每 10 帧独立验证一次刷新预算）：保持局部桥接
    for (int i = 0; i < 60; ++i) {
        Facts f = good(t += 0.1, 0.97);
        f.on_joint_target = true;
        f.step_m = 0.1;
        f.stable_checked = (i % 10 == 9);
        f.stable_verified = f.stable_checked;
        const Decision& d = c.onFrame(f);
        ASSERT_EQ(d.stage, Stage::LocalBridging) << "i=" << i;
        EXPECT_TRUE(d.allow_local_tracking);
        EXPECT_TRUE(d.degraded);
        EXPECT_FALSE(d.over_budget);
        EXPECT_LE(d.err_est_m, c.params().budget_tolerance_m);
    }
}

// 同一条轨迹用 5 / 10 / 15 Hz 采样：阶段序列相同；进入准备相差不超过一个 15 Hz 采样间隔 (0.21 s)，
// 进入局部桥接不超过 0.5 s (候选验证按帧数, 帧率不同), 预算耗尽不超过 1 s。
TEST(BridgeController, SameTrajectoryAtFiveTenFifteenHzGivesSameStages) {
    std::vector<std::vector<std::pair<double, Stage>>> seqs;
    for (const double hz : {5.0, 10.0, 15.0}) {
        BridgeController c;
        const double dt = 1.0 / hz;
        const auto gen = [&](double t) {
            Facts f = good(t);
            f.fitness_joint = t < 1.0 ? 0.90 : (t < 1.6 ? 0.45 : 0.97);   // 1.0 s 突发遮挡, 1.6 s 起联合目标
            f.on_joint_target = t >= 1.6;
            f.step_m = 1.0 * dt;                                            // 1 m/s
            return f;
        };
        seqs.push_back(run(c, 0.0, 12.0, dt, gen));
    }
    for (size_t k = 1; k < seqs.size(); ++k) {
        ASSERT_EQ(seqs[k].size(), seqs[0].size());
        for (size_t i = 0; i < seqs[0].size(); ++i) EXPECT_EQ(seqs[k][i].second, seqs[0][i].second) << "seq " << k << " step " << i;
    }
    // 1 m/s, 容差 0.30 m: 0.05 + m·(0.02 + sin 1°) > 0.30 → m > 6.67 m; 进入桥接后开始计
    for (const auto& s : seqs) {
        ASSERT_EQ(s.size(), 4u);
        EXPECT_NEAR(firstTime(s, Stage::Prepare), 1.0, 0.21) << "单帧急降: 第一个低于 0.60 的采样就准备";
        EXPECT_NEAR(firstTime(s, Stage::LocalBridging), 1.6, 0.5);
        EXPECT_NEAR(firstTime(s, Stage::Isolated), 1.6 + 6.67, 1.0);
    }
}

// T14 第二例：一排货架恒定错位，联合 0.99、运动一致，稳定结构验证不通过 → 永不授权；预算耗尽 → 明确隔离。
TEST(BridgeController, RackOffsetNeverWritesAndIsolatesOnBudget) {
    // 容差先耗尽: 0.05 + m·(0.02 + sin 1°) > 0.30 在 6.7 m 处
    {
        BridgeController c;
        double t = 0.0;
        driveToBridging(c, t);
        bool any_write = false;
        for (int i = 0; i < 60 && c.stage() == Stage::LocalBridging; ++i) {
            Facts f = good(t += 0.1, 0.99);
            f.on_joint_target = true;
            f.step_m = 0.5;
            f.stable_checked = true;
            f.stable_verified = false;
            const Decision& d = c.onFrame(f);
            any_write = any_write || d.candidate_write;
        }
        EXPECT_FALSE(any_write);
        ASSERT_EQ(c.stage(), Stage::Isolated);
        EXPECT_EQ(c.reason(), std::string("over_budget"));
        EXPECT_TRUE(c.last().over_budget);
        EXPECT_GT(c.last().err_est_m, c.params().budget_tolerance_m);
        // 隔离之后不再授权，直到回锚
        Facts f = good(t += 0.1, 0.99);
        f.on_joint_target = true;
        f.stable_checked = f.stable_verified = true;
        EXPECT_FALSE(c.onFrame(f).candidate_write);
    }
    // 未验证里程的上限先到 (容差放得很大)
    {
        BridgeController c;
        Params p;
        p.budget_tolerance_m = 100.0;
        c.configure(p);
        double t = 0.0;
        driveToBridging(c, t);
        for (int i = 0; i < 60 && c.stage() == Stage::LocalBridging; ++i) {
            Facts f = good(t += 0.1, 0.99);
            f.on_joint_target = true;
            f.step_m = 0.5;
            f.stable_checked = true;
            f.stable_verified = false;
            c.onFrame(f);
        }
        ASSERT_EQ(c.stage(), Stage::Isolated);
        EXPECT_EQ(c.reason(), std::string("over_budget"));
        EXPECT_GT(c.last().unverified_m, c.params().max_unverified_m);
        EXPECT_LT(c.last().err_est_m, 100.0) << "容差没耗尽, 是里程上限";
    }
}

// T14 第一例：真实稳定锚足够 → 刷新预算并授权；稳定验证一旦不通过，授权立即收回。
TEST(BridgeController, StableAnchorsRefreshBudgetAndAuthorize) {
    BridgeController c;
    double t = 0.0;
    driveToBridging(c, t);
    for (int i = 0; i < 40; ++i) {
        Facts f = good(t += 0.1, 0.97);
        f.step_m = 0.5;
        f.stable_checked = f.stable_verified = f.stable_proven = true;
        const Decision& d = c.onFrame(f);
        ASSERT_EQ(d.stage, Stage::LocalBridging);
        // 授权要连续 verified_frames (3) 个新帧验证通过 (设计: 独立验证连续通过), 预算则是当帧刷新
        EXPECT_EQ(d.candidate_write, i >= c.params().verified_frames - 1) << "i=" << i;
        EXPECT_DOUBLE_EQ(d.unverified_m, 0.0);
        EXPECT_DOUBLE_EQ(d.err_est_m, c.params().budget_start_err_m);
    }
    Facts f = good(t += 0.1, 0.97);
    f.step_m = 0.5;
    f.stable_checked = true;
    f.stable_verified = false;
    EXPECT_FALSE(c.onFrame(f).candidate_write);
    f = good(t += 0.1, 0.97);
    f.stable_checked = false;      // 这一帧没算验证: 也不能授权
    EXPECT_FALSE(c.onFrame(f).candidate_write);
}

// T15：任何模式都不能绕过禁写条件。其它条件全部满足 (先拿到授权)，逐条打开禁写条件 → 不授权，阶段不变。
// 换图不经过这里: 流水线直接把状态机复位到可信跟踪。
TEST(BridgeController, ForbiddenConditionsAlwaysBlockWrite) {
    const char* names[] = {"false_lock", "elevator", "corridor_degenerate", "rollback_window", "shadow"};
    for (int k = 0; k < 5; ++k) {
        BridgeController c;
        double t = 0.0;
        driveToBridging(c, t);
        for (int i = 0; i < 3; ++i) {                  // 先拿到授权: 连续 3 帧验证通过、点集有来源证明
            Facts f = good(t += 0.1, 0.97);
            f.step_m = 0.1;
            f.stable_checked = f.stable_verified = f.stable_proven = true;
            c.onFrame(f);
        }
        ASSERT_TRUE(c.last().candidate_write) << names[k];
        Facts f = good(t += 0.1, 0.97);
        f.step_m = 0.1;
        f.stable_checked = f.stable_verified = f.stable_proven = true;
        switch (k) {
            case 0: f.forbidden.false_lock = true; break;
            case 1: f.forbidden.elevator = true; break;
            case 2: f.forbidden.corridor_degenerate = true; break;
            case 3: f.forbidden.rollback_window = true; break;
            default: f.forbidden.shadow = true; break;
        }
        const Decision& d = c.onFrame(f);
        EXPECT_FALSE(d.candidate_write) << names[k];
        EXPECT_EQ(d.stage, Stage::LocalBridging) << names[k] << ": 只挡授权, 不改阶段";
    }
    // 失锁：进入隔离
    {
        BridgeController c;
        double t = 0.0;
        driveToBridging(c, t);
        Facts f = good(t += 0.1, 0.97);
        f.localized = false;
        f.forbidden.lost = true;
        f.stable_checked = f.stable_verified = f.stable_proven = true;
        const Decision& d = c.onFrame(f);
        EXPECT_TRUE(d.isolate);
        EXPECT_EQ(d.stage, Stage::Isolated);
        EXPECT_FALSE(d.candidate_write);
    }
}

// 两个计数器各自清零：局部好、全局坏累计 3 s → 隔离；反过来也隔离；一次高分只清自己那一个。
TEST(BridgeController, TwoCountersAreIndependent) {
    {
        // 独立验证不通过时: 局部好 (联合分数高) 不清全局不确定度 —— 底图探测一直说不好, 3 s 后隔离。
        BridgeController c;
        double t = 0.0;
        driveToBridging(c, t);
        for (int i = 0; i < 40 && c.stage() == Stage::LocalBridging; ++i) {
            Facts f = good(t += 0.1, 0.97);
            f.fitness_base = 0.50;
            f.fitness_base_age_s = 0.0;
            f.stable_checked = true;
            f.stable_verified = false;     // 稳定结构验证不了 (或没通过): 底图又一直说不好
            const Decision& d = c.onFrame(f);
            ASSERT_DOUBLE_EQ(d.local_bad_s, 0.0);
            EXPECT_GT(d.global_bad_s, 0.0) << "局部好帧 (被接受、分数高) 不清全局不确定度";
        }
        ASSERT_EQ(c.stage(), Stage::Isolated);
        EXPECT_EQ(c.reason(), std::string("global_uncertain"));
    }
    {
        // 独立验证通过 = 有独立的全局支撑 (任务书 5.2: 没有独立支撑时才只允许有界桥接): 全局不确定度与预算
        // 一起刷新, 底图一直低分也不隔离 —— 变化区可以远长于固定秒数 (桥接设计第 4 节)。
        BridgeController c;
        double t = 0.0;
        driveToBridging(c, t);
        for (int i = 0; i < 100; ++i) {
            Facts f = good(t += 0.1, 0.97);
            f.fitness_base = 0.50;
            f.fitness_base_age_s = 0.0;
            f.stable_checked = f.stable_verified = true;
            const Decision& d = c.onFrame(f);
            ASSERT_EQ(c.stage(), Stage::LocalBridging) << "第 " << i << " 帧";
            ASSERT_DOUBLE_EQ(d.global_bad_s, 0.0);
            ASSERT_DOUBLE_EQ(d.unverified_s, 0.0);
        }
    }
    {
        // 验证断断续续: 没验证的帧照常累计, 验证通过的那一帧清掉。
        BridgeController c;
        double t = 0.0;
        driveToBridging(c, t);
        for (int i = 0; i < 25; ++i) {
            Facts f = good(t += 0.1, 0.97);
            f.fitness_base = 0.50;
            f.fitness_base_age_s = 0.0;
            c.onFrame(f);
        }
        EXPECT_NEAR(c.last().global_bad_s, 2.5, 1e-6);
        Facts f = good(t += 0.1, 0.97);
        f.fitness_base = 0.50;
        f.fitness_base_age_s = 0.0;
        f.stable_checked = f.stable_verified = true;
        c.onFrame(f);
        EXPECT_DOUBLE_EQ(c.last().global_bad_s, 0.0);
    }
    {
        // 局部坏 (不被接受) 累计到 3 s 先隔离; 期间底图探测也一直不好, 全局不确定度照常在涨 (没有被局部的坏帧清掉),
        // 只是判定顺序上局部不健康在前。
        BridgeController c;
        double t = 0.0;
        driveToBridging(c, t);
        for (int i = 0; i < 40 && c.stage() == Stage::LocalBridging; ++i) {
            Facts f = good(t += 0.1, 0.97);
            f.accepted = false;
            f.fitness_base = 0.50;
            f.fitness_base_age_s = 0.0;
            const Decision& d = c.onFrame(f);
            EXPECT_GT(d.global_bad_s, 0.0) << "i=" << i;
        }
        ASSERT_EQ(c.stage(), Stage::Isolated);
        EXPECT_EQ(c.reason(), std::string("local_unhealthy"));
        EXPECT_GT(c.last().global_bad_s, 2.5) << "没被清掉";
    }
    {
        // 一帧局部好的: 只清局部那一个计数, 全局不确定度不动 (这一帧没有独立验证)。
        BridgeController c;
        double t = 0.0;
        driveToBridging(c, t);
        for (int i = 0; i < 10; ++i) {           // 局部坏 1 s, 底图也坏 1 s
            Facts f = good(t += 0.1, 0.97);
            f.accepted = false;
            f.fitness_base = 0.50;
            f.fitness_base_age_s = 0.0;
            c.onFrame(f);
        }
        Facts f = good(t += 0.1, 0.97);           // 一帧好的: 只清局部
        f.fitness_base = 0.50;
        f.fitness_base_age_s = 0.0;
        const Decision& d = c.onFrame(f);
        EXPECT_DOUBLE_EQ(d.local_bad_s, 0.0);
        EXPECT_NEAR(d.global_bad_s, 1.1, 1e-9) << "全局不确定度没被局部的坏帧清掉, 照常累计";
    }
}

// 底图探测停更（后台忙）：既不计全局不确定度，也不清已有的累计——不把旧结果当成新证据。
// (没有独立支撑的帧: 独立验证通过会清计数, 见 TwoCountersAreIndependent)
TEST(BridgeController, StaleBaseProbeIsUnknown) {
    BridgeController c;
    double t = 0.0;
    driveToBridging(c, t);
    for (int i = 0; i < 20; ++i) {                // 新鲜且不好: 累计 2 s
        Facts f = good(t += 0.1, 0.97);
        f.fitness_base = 0.50;
        f.fitness_base_age_s = 0.0;
        c.onFrame(f);
    }
    EXPECT_NEAR(c.last().global_bad_s, 2.0, 1e-9);
    for (int i = 0; i < 10; ++i) {                // 停更 10 s
        Facts f = good(t += 0.1, 0.97);
        f.fitness_base = 0.50;
        f.fitness_base_age_s = 10.0;
        c.onFrame(f);
    }
    EXPECT_NEAR(c.last().global_bad_s, 2.0, 1e-9) << "停更: 不计也不清";
    EXPECT_EQ(c.stage(), Stage::LocalBridging);
    Facts f = good(t += 0.1, 0.97);               // 新鲜且好: 清
    f.fitness_base = 0.90;
    f.fitness_base_age_s = 0.0;
    EXPECT_DOUBLE_EQ(c.onFrame(f).global_bad_s, 0.0);
}

TEST(BridgeController, ReanchorReturnsToTrustedAndClearsBudget) {
    BridgeController c;
    double t = 0.0;
    driveToBridging(c, t);
    Facts f = good(t += 0.1, 0.97);
    f.step_m = 5.0;
    c.onFrame(f);
    EXPECT_GT(c.last().unverified_m, 0.0);
    c.onReanchored();
    EXPECT_EQ(c.stage(), Stage::Trusted);
    EXPECT_DOUBLE_EQ(c.last().unverified_m, 0.0);
    EXPECT_FALSE(c.last().degraded);
    // 回到可信跟踪后分数仍弱: 重新按时间进入准备
    for (int i = 0; i < 6; ++i) c.onFrame(good(t += 0.1, 0.45));
    EXPECT_EQ(c.stage(), Stage::Prepare);
}

// 准备阶段不要求被全局接受: 运动一致、联合目标能解释扫描就算有效帧 (能不能信任由后面的独立验证与预算决定);
// 这么久还没凑够有效帧 (联合目标迟迟建不好) → 隔离, 走原保护。
TEST(BridgeController, PrepareTakesLocallyValidFramesAndTimesOut) {
    {
        BridgeController c;
        double t = 0.0;
        for (int i = 0; i < 10; ++i) c.onFrame(good(t += 0.1, 0.90));
        c.onFrame(good(t += 0.1, 0.45));
        ASSERT_EQ(c.stage(), Stage::Prepare);
        for (int i = 0; i < 3; ++i) {
            Facts f = good(t += 0.1, 0.95);
            f.accepted = false;            // 全局没被接受 (Mahalanobis 等), 但运动一致、分数够
            f.on_joint_target = true;
            c.onFrame(f);
        }
        EXPECT_EQ(c.stage(), Stage::LocalBridging) << "3 个局部有效的帧";
    }
    {
        BridgeController c;
        double t = 0.0;
        for (int i = 0; i < 10; ++i) c.onFrame(good(t += 0.1, 0.90));
        c.onFrame(good(t += 0.1, 0.45));
        ASSERT_EQ(c.stage(), Stage::Prepare);
        for (int i = 0; i < 40 && c.stage() == Stage::Prepare; ++i) c.onFrame(good(t += 0.1, 0.45));
        ASSERT_EQ(c.stage(), Stage::Isolated);
        EXPECT_EQ(c.reason(), std::string("no_valid_candidate"));
        EXPECT_GT(t - 1.1, c.params().prepare_s - 0.2) << "按时长 (3 s) 超时";
    }
}

TEST(BridgeController, InvalidParamsFallBackToDefaults) {
    BridgeController c;
    Params p;
    p.budget_tolerance_m = 0.0;
    p.max_unverified_m = -1.0;
    c.configure(p);
    EXPECT_DOUBLE_EQ(c.params().budget_tolerance_m, Params{}.budget_tolerance_m);
    EXPECT_DOUBLE_EQ(c.params().max_unverified_m, Params{}.max_unverified_m);
    EXPECT_FALSE(p.valid());
    EXPECT_TRUE(Params{}.valid());
    // 分数门限必须在 [0, 1] (从 monitor / accept 装配, 现场配错时回落到默认而不是带着非法值跑)
    Params p2;
    p2.weak_fitness = 1.5;
    EXPECT_FALSE(p2.valid());
    Params p3;
    p3.lost_fitness = -0.1;
    EXPECT_FALSE(p3.valid());
    Params p4;
    p4.probe_stale_s = 0.0;
    EXPECT_FALSE(p4.valid());
    Params p5;
    p5.verified_frames = 0;
    EXPECT_FALSE(p5.valid());
}

// 同一时间戳的帧只算一次（候选验证要不同时间戳；预算的时长不重复累计）。
TEST(BridgeController, SameStampCountsOnce) {
    BridgeController c;
    double t = 0.0;
    for (int i = 0; i < 10; ++i) c.onFrame(good(t += 0.1, 0.90));
    for (int i = 0; i < 6; ++i) c.onFrame(good(t += 0.1, 0.45));
    ASSERT_EQ(c.stage(), Stage::Prepare);
    const double ts = t + 0.1;
    for (int i = 0; i < 3; ++i) c.onFrame(good(ts, 0.95));
    EXPECT_EQ(c.last().valid_frames, 1);
    EXPECT_EQ(c.stage(), Stage::Prepare);
    c.onFrame(good(ts + 0.1, 0.95));
    c.onFrame(good(ts + 0.2, 0.95));
    EXPECT_EQ(c.stage(), Stage::LocalBridging);
}

TEST(BridgeController, StageNamesAreStable) {
    EXPECT_STREQ(stageName(Stage::Trusted), "trusted");
    EXPECT_STREQ(stageName(Stage::Prepare), "prepare");
    EXPECT_STREQ(stageName(Stage::LocalBridging), "local_bridging");
    EXPECT_STREQ(stageName(Stage::Isolated), "isolated");
}

// P4 评审 A I1：准备阶段的有效帧要连续 —— 中间一帧运动不一致 (跳变) 就清零, 重新数。
TEST(BridgeController, ValidFramesMustBeConsecutive) {
    BridgeController c;
    double t = 0.0;
    for (int i = 0; i < 10; ++i) c.onFrame(good(t += 0.1, 0.90));
    c.onFrame(good(t += 0.1, 0.45));
    ASSERT_EQ(c.stage(), Stage::Prepare);
    const auto joint = [&](double tt) {                      // 已切到联合目标: 它的分数不能证明底图回升
        Facts f = good(tt, 0.95);
        f.on_joint_target = true;
        return f;
    };
    for (int i = 0; i < 2; ++i) c.onFrame(joint(t += 0.1));
    EXPECT_EQ(c.last().valid_frames, 2);
    Facts j = joint(t += 0.1);
    j.motion_consistent = false;
    c.onFrame(j);
    EXPECT_EQ(c.last().valid_frames, 0) << "跳变打断验证";
    for (int i = 0; i < 2; ++i) c.onFrame(joint(t += 0.1));
    EXPECT_EQ(c.stage(), Stage::Prepare) << "跳变之后要重新数满 3 帧";
    c.onFrame(joint(t += 0.1));
    EXPECT_EQ(c.stage(), Stage::LocalBridging);
}

// P4 评审 A I2：上一段局部桥接最后一帧的位移 / 时长不能带进下一段的预算 (进入局部桥接的那一帧)。
TEST(BridgeController, StalePendingStepDoesNotLeakIntoNextBridging) {
    BridgeController c;
    double t = 0.0;
    driveToBridging(c, t);
    Facts f = good(t += 0.1, 0.97);
    f.step_m = 5.0;
    c.onFrame(f);                                   // 第一段最后一帧: 5 m, 没验证 → 进预算
    EXPECT_GT(c.last().unverified_m, 0.0);
    c.onReanchored();                               // 回锚 → 可信跟踪, 预算清零
    for (int i = 0; i < 6; ++i) c.onFrame(good(t += 0.1, 0.45));   // 仍弱: 再进准备
    ASSERT_EQ(c.stage(), Stage::Prepare);
    for (int i = 0; i < 3; ++i) c.onFrame(good(t += 0.1, 0.95));
    ASSERT_EQ(c.stage(), Stage::LocalBridging);
    EXPECT_DOUBLE_EQ(c.last().unverified_m, 0.0) << "第二段进入帧不带上一段的 5 m";
    EXPECT_DOUBLE_EQ(c.last().unverified_s, 0.0);
}

// P4 评审 B I-5 / A：新写门的候选授权要 (1) 点集有来源证明 (学习锚), (2) 连续 verified_frames 个新帧验证通过。
// 没有来源证明的验证只刷新预算、清全局不确定度, 永不授权。
TEST(BridgeController, CandidateWriteNeedsConsecutiveVerifiedFramesAndProvenance) {
    BridgeController c;
    double t = 0.0;
    driveToBridging(c, t);
    const auto verified = [&](double tt, bool proven) {
        Facts f = good(tt, 0.97);
        f.step_m = 0.1;
        f.stable_checked = f.stable_verified = true;
        f.stable_proven = proven;
        return f;
    };
    for (int i = 0; i < 5; ++i) {
        const Decision& d = c.onFrame(verified(t += 0.1, false));
        EXPECT_FALSE(d.candidate_write) << "没有来源证明: 不授权 (i=" << i << ")";
        EXPECT_DOUBLE_EQ(d.unverified_m, 0.0) << "但预算照常刷新";
    }
    c.onFrame(good(t += 0.1, 0.97));                // 一帧没验证: 连续计数清零
    EXPECT_EQ(c.last().verified_streak, 0);
    for (int i = 0; i < c.params().verified_frames - 1; ++i) {
        const Decision& d = c.onFrame(verified(t += 0.1, true));
        EXPECT_FALSE(d.candidate_write) << "连续帧数还不够 (i=" << i << ")";
        EXPECT_EQ(d.verified_streak, i + 1);
    }
    EXPECT_TRUE(c.onFrame(verified(t += 0.1, true)).candidate_write);
    EXPECT_FALSE(c.onFrame(verified(t, true)).candidate_write) << "重复时间戳的帧不算连续: 清零";
    for (int i = 0; i < c.params().verified_frames; ++i) c.onFrame(verified(t += 0.1, true));
    ASSERT_TRUE(c.last().candidate_write);
    Facts bad = verified(t += 0.1, true);
    bad.stable_verified = false;
    EXPECT_FALSE(c.onFrame(bad).candidate_write) << "验证一旦不通过, 授权立即收回";
}

// P4 评审 A Minor：传感器时间倒退 —— 小幅倒退不算新帧、不改基准; 倒退超过 1 s 是时钟跳变, 按新基准重新起算。
TEST(BridgeController, TimeBackwardsIsNotFresh) {
    BridgeController c;
    double t = 0.0;
    for (int i = 0; i < 10; ++i) c.onFrame(good(t += 0.1, 0.90));
    c.onFrame(good(t += 0.1, 0.45));
    ASSERT_EQ(c.stage(), Stage::Prepare);
    c.onFrame(good(t + 0.1, 0.95));
    EXPECT_EQ(c.last().valid_frames, 1);
    c.onFrame(good(t - 0.05, 0.95));                 // 倒退 0.15 s (小抖动): 不算新帧
    EXPECT_EQ(c.last().valid_frames, 1);
    c.onFrame(good(t + 0.05, 0.95));                 // 仍低于基准 (t+0.1): 不算新帧
    EXPECT_EQ(c.last().valid_frames, 1);
    c.onFrame(good(t + 0.2, 0.95));                  // 高于基准: 新帧
    EXPECT_EQ(c.last().valid_frames, 2);
    c.onFrame(good(t - 5.0, 0.95));                  // 时钟跳变: 重新起算, 这一帧算新帧
    EXPECT_EQ(c.last().valid_frames, 3);
    EXPECT_EQ(c.stage(), Stage::LocalBridging);
    c.onFrame(good(t - 5.0 + 0.1, 0.97));            // 新基准继续往前
    EXPECT_EQ(c.last().stage, Stage::LocalBridging);
}

// P4 评审 A I7：两步接口 —— 验证结果当帧生效 (不差一帧); isolate 只在进入隔离的那一帧为真。
TEST(BridgeController, TwoStepInterfaceAppliesVerificationSameFrame) {
    BridgeController c;
    double t = 0.0;
    driveToBridging(c, t);
    Facts f = good(t += 0.1, 0.97);
    f.step_m = 1.0;
    ASSERT_EQ(c.beginFrame(f), Stage::LocalBridging);
    EXPECT_DOUBLE_EQ(c.finishFrame(false, false).unverified_m, 1.0) << "没验证: 1 m 进预算";
    f = good(t += 0.1, 0.97);
    f.step_m = 1.0;
    c.beginFrame(f);
    EXPECT_DOUBLE_EQ(c.finishFrame(true, true).unverified_m, 0.0) << "同一帧验证通过: 当帧刷新";
    f = good(t += 0.1, 0.97);
    f.localized = false;
    f.forbidden.lost = true;
    ASSERT_EQ(c.beginFrame(f), Stage::Isolated);
    const Decision& d = c.finishFrame(false, false);
    EXPECT_TRUE(d.isolate);
    EXPECT_EQ(d.stage, Stage::Isolated);
    f = good(t += 0.1, 0.97);
    c.beginFrame(f);
    EXPECT_FALSE(c.finishFrame(false, false).isolate) << "下一帧 isolate 为假";
    EXPECT_EQ(c.stage(), Stage::Isolated) << "仍隔离";
}


// P4 复审 I-1: 探测重锚落地但底图支撑仍低 (桥接保留) —— 只刷新预算、清全局不确定度, 阶段不动; 之后的帧照常累计。
TEST(BridgeController, NoteGlobalSupportRefreshesBudgetWithoutChangingStage) {
    BridgeController c;
    double t = 0.0;
    driveToBridging(c, t);
    for (int i = 0; i < 10; ++i) {              // 2 m 未验证里程 (预算内), 底图探测 1 s 不好
        Facts f = good(t += 0.1, 0.97);
        f.step_m = 0.2;
        f.fitness_base = 0.50;
        f.fitness_base_age_s = 0.0;
        c.onFrame(f);
    }
    ASSERT_EQ(c.stage(), Stage::LocalBridging);
    EXPECT_GT(c.last().unverified_m, 0.0);
    EXPECT_GT(c.last().global_bad_s, 0.0);
    c.noteGlobalSupport();
    EXPECT_EQ(c.stage(), Stage::LocalBridging) << "桥接保留: 阶段不动";
    EXPECT_DOUBLE_EQ(c.last().unverified_m, 0.0);
    EXPECT_DOUBLE_EQ(c.last().unverified_s, 0.0);
    EXPECT_DOUBLE_EQ(c.last().global_bad_s, 0.0);
    EXPECT_DOUBLE_EQ(c.last().err_est_m, c.params().budget_start_err_m);
    Facts f = good(t += 0.1, 0.97);           // 不是永久免疫
    f.step_m = 0.2;
    f.fitness_base = 0.50;
    f.fitness_base_age_s = 0.0;
    c.onFrame(f);
    EXPECT_GT(c.last().unverified_m, 0.0);
    EXPECT_GT(c.last().global_bad_s, 0.0);
    // 不在局部桥接时什么都不改
    BridgeController d;
    double t2 = 0.0;
    for (int i = 0; i < 10; ++i) d.onFrame(good(t2 += 0.1, 0.90));
    d.onFrame(good(t2 += 0.1, 0.45));
    ASSERT_EQ(d.stage(), Stage::Prepare);
    d.noteGlobalSupport();
    EXPECT_EQ(d.stage(), Stage::Prepare);
}

TEST(BridgeController, InvalidMotionOrRejectedFrameCannotRefreshOrAuthorize) {
    for (int reason = 0; reason < 3; ++reason) {
        BridgeController c;
        double t;
        driveToBridging(c, t);
        for (int i = 0; i < 4; ++i) {
            Facts f = good(t += .1, .98);
            f.stable_checked = f.stable_verified = f.stable_proven = true;
            f.motion_consistent = reason != 0;
            f.accepted = reason != 1;
            f.step_m = reason == 2 ? 7. : .2;
            EXPECT_FALSE(c.onFrame(f).candidate_write);
        }
        EXPECT_GT(c.last().unverified_m, 0.);
        if (reason == 2) EXPECT_EQ(c.stage(), Stage::Isolated);
    }
}

TEST(BridgeController, ProbeIsConsumedOnceAndFrozenTimeDoesNotHideMotion) {
    BridgeController c;
    double t;
    driveToBridging(c, t);
    auto f = good(t, .98);
    f.fitness_base = .4;
    f.probe_id = 1;
    for (int i = 0; i < 25; ++i) {
        f.stamp += .1;
        f.fitness_base_age_s = i * .1;
        c.onFrame(f);
    }
    EXPECT_NEAR(c.last().global_bad_s, .1, 1e-6);
    f.step_m = .5;
    for (int i = 0; i < 20; ++i) c.onFrame(f);
    EXPECT_EQ(c.stage(), Stage::Isolated);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
