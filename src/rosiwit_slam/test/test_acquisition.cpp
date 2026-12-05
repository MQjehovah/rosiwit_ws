// test/test_acquisition.cpp
//
// 初始化 (捕获) 阶段的锁定判定 (localization_health.h, 2026-12-04).
//
// 背景 (舱内切图实验, remap_20261203): 切图后节点进入初始化状态, 位姿其实跟住了 —— 舱内
// 扫描被地图解释了 98% 以上 (不打折的覆盖率 0.98~1.00), 匹配修正 0.00~0.08 m; 但点数少,
// 得分被点数打折压到 0.11~0.17, 到不了恢复线 0.80, 于是整个乘梯过程 (40 s) 都锁不上,
// 直到出舱走廊里得分回到 0.98. 锁定要看的不是点数够不够, 而是 "假设位姿是否持续被验证".
#include <gtest/gtest.h>

#include "algorithms/localization/localization_health.h"

using namespace rosiwit_slam;

namespace {
constexpr double kReloc = 0.80;   // relocation_fitness
constexpr int kPatience = 3;      // localized_patience
constexpr int kWeakFrames = 30;   // weak_lock_frames
constexpr int kSeedOk = false, kConverged = true, kAccepted = true;

// 舱内实测的一帧: 得分 0.13 (被打折), 不打折的覆盖率 0.98.
AcqEvidence cabinFrame(bool accepted = kAccepted) {
    return classifyAcquisitionFrame(kSeedOk, kConverged, accepted, 0.13, 0.98, kReloc);
}
}  // namespace

// ---- 证据分类 ----

// 走廊: 得分达到恢复线 -> 强证据.
TEST(Acquisition, HighScoreIsStrong) {
    EXPECT_EQ(classifyAcquisitionFrame(kSeedOk, kConverged, kAccepted, 0.98, 0.97, kReloc),
              AcqEvidence::kStrong);
}

// 轿厢: 得分低但地图解释了扫描的 98% -> 弱证据 (不是 "没有证据").
// 抓的错: 低分帧一律当成没有证据 (旧行为, 舱内永远锁不上).
TEST(Acquisition, LowScoreButScanExplainedIsWeak) {
    EXPECT_EQ(cabinFrame(), AcqEvidence::kWeak);
}

// 低分且地图只解释了一部分 (稀疏底图 / 位姿不对): 没有证据.
TEST(Acquisition, LowScoreAndScanPartiallyExplainedIsNone) {
    EXPECT_EQ(classifyAcquisitionFrame(kSeedOk, kConverged, kAccepted, 0.13, 0.60, kReloc),
              AcqEvidence::kNone);
}

// 没被接收 / 没收敛 / 种子被拒: 没有证据.
TEST(Acquisition, RejectedFrameIsNone) {
    EXPECT_EQ(cabinFrame(false), AcqEvidence::kNone);
    EXPECT_EQ(classifyAcquisitionFrame(kSeedOk, false, kAccepted, 0.98, 0.98, kReloc),
              AcqEvidence::kNone);
    EXPECT_EQ(classifyAcquisitionFrame(true, kConverged, kAccepted, 0.98, 0.98, kReloc),
              AcqEvidence::kNone);
}

// ---- 锁定判定 ----

// 强证据连续 localized_patience 帧锁定 (原有行为), 不是靠弱证据.
TEST(Acquisition, StrongFramesLockAfterPatience) {
    AcquisitionState s;
    bool weak = true;
    for (int i = 0; i < kPatience - 1; ++i)
        EXPECT_FALSE(updateAcquisition(s, AcqEvidence::kStrong, kPatience, kWeakFrames, weak));
    EXPECT_TRUE(updateAcquisition(s, AcqEvidence::kStrong, kPatience, kWeakFrames, weak));
    EXPECT_FALSE(weak);
}

// 弱证据靠 "验证收支" 累计到 weak_lock_frames 才锁定: 单帧弱证据信息量小, 靠持续性补足.
// 抓的错: 弱证据立刻锁定, 或弱证据永远锁不上.
TEST(Acquisition, WeakFramesLockAfterWeakWindow) {
    AcquisitionState s;
    bool weak = false;
    for (int i = 0; i < kWeakFrames - 1; ++i)
        EXPECT_FALSE(updateAcquisition(s, AcqEvidence::kWeak, kPatience, kWeakFrames, weak)) << "i=" << i;
    EXPECT_FALSE(weak);
    EXPECT_TRUE(updateAcquisition(s, AcqEvidence::kWeak, kPatience, kWeakFrames, weak));
    EXPECT_TRUE(weak);
}

// 中间出现一帧没有证据 (被拒 / 对不上): 只抵消一帧, 不清零. 舱内约 30% 的帧因 ICP 修正方向
// 不一致被拒, 它们是中性的 (不提供证据, 单帧也不构成反证); 要求连续 weak_lock_frames 帧
// 被验证的概率只有 0.7^30, 实测 36 s 才碰上一次.
TEST(Acquisition, MissingEvidenceOnlyDecaysWeakStreak) {
    AcquisitionState s;
    bool weak = false;
    for (int i = 0; i < kWeakFrames - 1; ++i) updateAcquisition(s, AcqEvidence::kWeak, kPatience, kWeakFrames, weak);
    updateAcquisition(s, AcqEvidence::kNone, kPatience, kWeakFrames, weak);
    EXPECT_EQ(s.weak_streak, kWeakFrames - 2);
    EXPECT_FALSE(updateAcquisition(s, AcqEvidence::kWeak, kPatience, kWeakFrames, weak));
    EXPECT_TRUE(updateAcquisition(s, AcqEvidence::kWeak, kPatience, kWeakFrames, weak));
}

// 连续多帧没有证据: 计数降到 0 为止, 不会变负.
TEST(Acquisition, ManyMissingFramesDropWeakStreakToZero) {
    AcquisitionState s;
    bool weak = false;
    for (int i = 0; i < 5; ++i) updateAcquisition(s, AcqEvidence::kWeak, kPatience, kWeakFrames, weak);
    for (int i = 0; i < 10; ++i) updateAcquisition(s, AcqEvidence::kNone, kPatience, kWeakFrames, weak);
    EXPECT_EQ(s.weak_streak, 0);
}

// 验证率高于一半 (舱内实测 ~70%): 计数净增长, 在几十帧内锁定.
TEST(Acquisition, ValidationRateAboveHalfLocks) {
    AcquisitionState s;
    bool weak = false;
    int locked_at = -1;
    for (int i = 0; i < 200; ++i) {
        const AcqEvidence e = (i % 10 < 7) ? AcqEvidence::kWeak : AcqEvidence::kNone;
        if (updateAcquisition(s, e, kPatience, kWeakFrames, weak)) { locked_at = i; break; }
    }
    EXPECT_GE(locked_at, 0) << "70% 验证率应能锁定";
    EXPECT_LE(locked_at, 120) << "70% 验证率应在 ~80 帧内锁定";
    EXPECT_TRUE(weak);
}

// 验证率低于一半 (位姿错, 扫描多半对不上): 计数不增长, 永远锁不上.
// 抓的错: 弱证据只增不减 -> 任何假设攒够了都能锁定.
TEST(Acquisition, ValidationRateBelowHalfNeverLocks) {
    AcquisitionState s;
    bool weak = false;
    for (int i = 0; i < 400; ++i) {
        const AcqEvidence e = (i % 3 == 0) ? AcqEvidence::kWeak : AcqEvidence::kNone;
        EXPECT_FALSE(updateAcquisition(s, e, kPatience, kWeakFrames, weak)) << "i=" << i;
    }
    EXPECT_LT(s.weak_streak, 5);
}

// 强弱交替 (得分在恢复线附近抖动): 每一帧都验证了假设, 走持续通道, weak_lock_frames 帧后锁定.
// 抓的错: 强证据帧把弱证据计数清零 -> 得分在恢复线附近抖动时两条通道都攒不起来, 永远锁不上.
TEST(Acquisition, AlternatingStrongAndWeakLocksByWeakWindow) {
    AcquisitionState s;
    bool weak = false;
    int locked_at = -1;
    for (int i = 0; i < 100; ++i) {
        const AcqEvidence e = (i % 2) ? AcqEvidence::kWeak : AcqEvidence::kStrong;
        if (updateAcquisition(s, e, kPatience, kWeakFrames, weak)) { locked_at = i; break; }
    }
    EXPECT_EQ(locked_at, kWeakFrames - 1);
    EXPECT_TRUE(weak);
}

// weak_lock_frames <= 0: 关闭弱证据锁定 (弱证据不锁, 强证据照常).
TEST(Acquisition, WeakLockCanBeDisabled) {
    AcquisitionState s;
    bool weak = false;
    for (int i = 0; i < 100; ++i)
        EXPECT_FALSE(updateAcquisition(s, AcqEvidence::kWeak, kPatience, 0, weak));
    for (int i = 0; i < kPatience; ++i)
        updateAcquisition(s, AcqEvidence::kStrong, kPatience, 0, weak);
    EXPECT_EQ(s.strong_streak, kPatience);
}

// ---- 绝对强锚 (2026-12-05): 位姿由可信绝对观测支撑的帧 ----
//
// 背景: 轿厢里斜装 3D 雷达对 0.3m 体素底图的匹配 fitness ~0.13, 3D 匹配本身给不出证据;
// 但 2D 激光 AMCL (仓库自实现, algorithms/localization/amcl) 对栅格图的位姿在轿厢里
// 各方向 sigma 只有几厘米 / 2~3°. 这种帧的位姿由绝对观测支撑, 与 3D 匹配的好坏无关,
// 应当算强证据: INIT 中连续 localized_patience 帧即锁定, LOCALIZED 中不计丢失.
// "可信" = 平面内最大平移 sigma <= strong_sigma 且 航向 sigma <= strong_yaw_sigma (任一 <= 0 = 关闭).

TEST(Acquisition, TrustedAbsoluteIsStrongAnchor) {
    EXPECT_TRUE(absoluteIsStrongAnchor(0.08, 0.03, 0.15, 0.06));
    EXPECT_TRUE(absoluteIsStrongAnchor(0.15, 0.06, 0.15, 0.06));     // 边界
}

// 任一方向不可信 (走廊沿廊 sigma 大 / 航向多峰): 不是强锚.
TEST(Acquisition, UntrustedDirectionIsNotStrongAnchor) {
    EXPECT_FALSE(absoluteIsStrongAnchor(0.30, 0.03, 0.15, 0.06));    // 某个平移方向弱
    EXPECT_FALSE(absoluteIsStrongAnchor(0.05, 0.20, 0.15, 0.06));    // 航向弱
    EXPECT_FALSE(absoluteIsStrongAnchor(0.05, 0.03, 0.0, 0.06));     // 关闭 (<= 0)
    EXPECT_FALSE(absoluteIsStrongAnchor(0.05, 0.03, 0.15, 0.0));
}

// 3D 匹配失败 (种子被拒 / 没收敛 / 没接收 / 得分 0.13), 但有可信绝对锚 -> 强证据.
TEST(Acquisition, AbsoluteAnchorMakesFailedScanMatchStrong) {
    EXPECT_EQ(classifyAcquisitionFrame(true, false, false, 0.13, 0.13, kReloc, true),
              AcqEvidence::kStrong);
}

// 没有绝对锚: 行为不变 (同一帧是 "没有证据").
TEST(Acquisition, WithoutAbsoluteAnchorBehaviorUnchanged) {
    EXPECT_EQ(classifyAcquisitionFrame(true, false, false, 0.13, 0.13, kReloc, false),
              AcqEvidence::kNone);
    EXPECT_EQ(classifyAcquisitionFrame(true, false, false, 0.13, 0.13, kReloc),
              AcqEvidence::kNone);
    EXPECT_EQ(cabinFrame(), AcqEvidence::kWeak);
}

// 绝对强锚连续 localized_patience 帧 -> 锁定, 走强证据通道 (不是弱证据的持续通道).
TEST(Acquisition, AbsoluteAnchorLocksAfterPatience) {
    AcquisitionState s;
    bool weak = true;
    const AcqEvidence e = classifyAcquisitionFrame(false, false, false, 0.13, 0.13, kReloc, true);
    for (int i = 0; i < kPatience - 1; ++i)
        EXPECT_FALSE(updateAcquisition(s, e, kPatience, kWeakFrames, weak));
    EXPECT_TRUE(updateAcquisition(s, e, kPatience, kWeakFrames, weak));
    EXPECT_FALSE(weak);
    EXPECT_EQ(s.strong_streak, kPatience);
}

// 绝对强锚与普通强证据/无证据交替 (AMCL 尚未收敛的帧不给绝对位姿): 强证据计数按连续帧算,
// 会被中间的无证据帧清零 —— 这是预期行为, 锁定时机取决于绝对锚是否连续.
TEST(Acquisition, AbsoluteAnchorStreakResetsWhenAnchorMissing) {
    AcquisitionState s;
    bool weak = false;
    const AcqEvidence anchored = classifyAcquisitionFrame(false, false, false, 0.13, 0.13, kReloc, true);
    const AcqEvidence missing = classifyAcquisitionFrame(false, false, false, 0.13, 0.13, kReloc, false);
    updateAcquisition(s, anchored, kPatience, kWeakFrames, weak);
    updateAcquisition(s, anchored, kPatience, kWeakFrames, weak);
    EXPECT_FALSE(updateAcquisition(s, missing, kPatience, kWeakFrames, weak));
    EXPECT_EQ(s.strong_streak, 0);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
