// include/algorithms/localization/maintainer/visit_tracker.h
//
// 访问跟踪（任务书 4.1、5.1；2026-12-27，P3）。
//
// V 的比较只发生在两次可信访问之间：机器人来到一块区域（开启访问）、在里面可靠地观测、离开（确认离开并关闭），
// 下次再来另开一次。一个访问对每个表面最多产出一个占空结论。
//
// 规则（任务书 4.1 的建议划分，数值是待标定的建议值）：
//   - 固定地图坐标的 5 m 平面块，只对实际观测过的块建记录；
//   - 首次可靠观测开启访问；机器人到块边界的最短平面距离超过学习半径 + 2 m，且之后沿连续里程再行驶 2 m，才确认离开；
//     中途回到学习半径 + 2 m 以内就重新计。边界来回抖动、无回波、掉帧、静止、跨日、任务名变化都不单独触发新访问；
//   - 离开已证的块先放进 closing，由调用方核对水位（这个访问期间的观测所属的 W 单位都已封存）后再 close；
//   - 有界容量：到达上限、跟踪中断、切图时未能闭合的访问丢弃，不视为确认空闲；
//   - 重启（或跟踪中断后恢复）时机器人所在的那些块没有离开证明：这一次访问对已有历史的表面不做比较，
//     等一次可信离开再进入。在它们之外连续位移可以证明离开。
//
// 只在地图更新线程上使用；不依赖 PCL、维护器内部和流水线。
#pragma once

#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <Eigen/Core>

#include "slam_core/map_evidence.h"

namespace rosiwit_slam {
namespace visit_tracker {

constexpr double kBlockM = 5.0;            // 平面块边长
constexpr double kLeaveExtraM = 2.0;       // 离开判定：超出学习半径再多出的距离
constexpr double kLeaveOdomM = 2.0;        // 离开判定：之后沿连续里程再行驶的距离
constexpr size_t kMaxOpenBlocks = 256;     // 同时打开的访问数下限（随学习半径放大：2·(2⌈R/5⌉+1)²，R = 15 m 时约 45 个块围着机器人）
constexpr size_t kMaxSurfacesPerBlock = 4096;
constexpr uint32_t kMinConclusionViews = 2;   // 一个结论至少要几个独立单位支持
constexpr double kMaxSpeedMps = 3.0;       // 相邻两个可信观测之间的速度上限，超过算跟踪中断

using BlockKey = int64_t;

inline int32_t blockCoord(double x) { return static_cast<int32_t>(std::floor(x / kBlockM)); }

/// 平面块 (floor(x/5), floor(y/5)) 打包成一个 64 位键。
inline BlockKey blockOf(double x, double y) {
    const uint32_t bx = static_cast<uint32_t>(blockCoord(x));
    const uint32_t by = static_cast<uint32_t>(blockCoord(y));
    return static_cast<BlockKey>((static_cast<uint64_t>(bx) << 32) | by);
}

/// 表面的身份：体素键 + 表面代号（与维护器的账本一致；同体素再现的点是新的表面）。
struct SurfaceKey {
    int64_t voxel = 0;
    uint32_t sid = 0;
    bool operator==(const SurfaceKey& o) const { return voxel == o.voxel && sid == o.sid; }
    struct Hash {
        size_t operator()(const SurfaceKey& k) const {
            const uint64_t a = static_cast<uint64_t>(k.voxel) * 0x9E3779B97F4A7C15ull;
            const uint64_t b = static_cast<uint64_t>(k.sid) * 0xC2B2AE3D27D4EB4Full;
            const uint64_t h = a ^ b;
            return static_cast<size_t>(h ^ (h >> 32));
        }
    };
};

/// 一个表面对一次访问的占空结论。conflict 为真时 observed 是 Unknown：两个方向都有可信强证据。
struct Conclusion {
    SurfaceKey surface;
    map_evidence::OccState observed = map_evidence::OccState::Unknown;
    bool conflict = false;
    uint32_t support = 0;   // 支持这个结论的独立单位数
};

struct ClosedBlock {
    BlockKey block = 0;
    bool trusted_entry = false;   // 这次访问有没有离开证明
    std::vector<Conclusion> conclusions;
};

class VisitTracker {
public:
    /// learn_radius_m：只统计这个距离内的证据；indep_min_trans_m：两个单位算独立视角的基线（取 view_min_trans）。
    void configure(double learn_radius_m, double indep_min_trans_m);
    /// 启动、跟踪中断后恢复：打开的访问全部丢弃（不算空闲），记下位置作为“离开证明”的参照。
    void restart(double x, double y);
    /// 每个可信观测的位姿（地图坐标）与时间（秒）：累计里程，判离开。相邻两个观测快得不合理时按中断处理。
    void update(double x, double y, double stamp);
    /// 离开已证、等调用方核对水位后 close() 的块。取走即清。
    std::vector<BlockKey> takeClosing();
    /// 一个可信观测：位姿周围学习半径内的块开启访问（或刷新它的最后一个观测序号）。scan_seq 单调递增。
    void noteObservation(double x, double y, uint32_t scan_seq);
    /// 这个访问期间最后一个观测的扫描序号；0 = 没打开。
    uint32_t lastSeq(BlockKey b) const;
    bool isOpen(BlockKey b) const { return open_.count(b) != 0; }
    bool trustedEntry(BlockKey b) const;
    /// 水位核对通过后关闭：产出结论，这个块算已离开（下一次访问有离开证明）。
    ClosedBlock close(BlockKey b);
    /// 封存的单位结果。块没打开、或观测位姿离块超过学习半径时忽略。
    void add(BlockKey b, const SurfaceKey& s, bool hit, const Eigen::Vector2f& unit_pose);
    /// 容量、切图：打开的访问不产出结论。
    void discardOpen();

    size_t openBlocks() const { return open_.size(); }
    size_t capacity() const { return max_open_; }
    size_t surfaces(BlockKey b) const;
    uint32_t dropped() const { return dropped_; }
    uint32_t closedCount() const { return closed_; }
    uint32_t interrupts() const { return interrupts_; }
    double learnRadius() const { return radius_; }

private:
    struct Tally {
        Eigen::Vector2f hit_first = Eigen::Vector2f::Zero();
        Eigen::Vector2f free_first = Eigen::Vector2f::Zero();
        bool hit_has_first = false;
        bool free_has_first = false;
        uint32_t hit_indep = 0;
        uint32_t free_indep = 0;
    };
    struct Visit {
        bool trusted_entry = false;
        bool closing = false;
        uint32_t last_seq = 0;
        double far_odom = -1.0;
        std::unordered_map<SurfaceKey, Tally, SurfaceKey::Hash> surfaces;
    };
    static double distToBlock(double x, double y, BlockKey b);
    void open(BlockKey b);

    double radius_ = map_evidence::kVolatilityRangeM;
    double indep_min_trans_ = 2.0;
    double odom_ = 0.0;
    bool has_pos_ = false;
    double last_x_ = 0.0, last_y_ = 0.0, last_stamp_ = 0.0;
    double restart_x_ = 0.0, restart_y_ = 0.0;
    bool has_restart_ = false;
    std::unordered_map<BlockKey, Visit> open_;
    std::vector<BlockKey> order_;                 // 打开的先后（容量满时丢最早的）
    std::unordered_set<BlockKey> unproven_;       // 上一次访问不是被离开规则关掉的
    std::unordered_set<BlockKey> proven_;         // 这一次运行里已经有可信离开
    std::vector<BlockKey> closing_;
    size_t max_open_ = kMaxOpenBlocks;
    uint32_t dropped_ = 0;
    uint32_t closed_ = 0;
    uint32_t interrupts_ = 0;
};

}  // namespace visit_tracker
}  // namespace rosiwit_slam
