// include/algorithms/localization/corridor_relock.h
//
// 长走廊"沿轴重锁"后台 worker (2026-11-30, Step 3).
//
// 为什么放后台: 跟踪线程的单帧预算只有 ~100ms, 而沿轴搜索要建栅格 + 2 次 GICP
// (100~300ms 级)。放在后台后, 走廊里可以每 3s 常跑, 而不是 10s 碰运气的窄窗搜索。
//
// 工作内容 (只做一维):
//   1) 把工作图目标裁到 guess 附近, 投影成 2D 占据栅格;
//   2) 沿弱轴取 offset (±radius) × 小范围 yaw, 用"扫描点落格命中率"打分;
//   3) 取前 K 个 (要求单峰, 见 axis_search.h) 做完整 GICP 精配;
//   4) 输出**修正量** (T_corr = T_refined · T_guess⁻¹) 而不是绝对位姿 ——
//      提交到采纳之间车辆还在动, 跟踪线程把修正量作用到"当前位姿"即可。
//
// 线程安全: 单槽任务 + 单槽结果; 只允许一个 worker 实例, matcher 归它独占。
#pragma once

#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>

#include "slam_core/i_scan_matcher.h"
#include "algorithms/localization/motion_quality.h"
#include "slam_core/localization_stage_types.h"

namespace rosiwit_slam {

struct CorridorRelockConfig {
    bool   enabled = true;
    double period_s = 3.0;        // 两次提交的最小时间间隔
    double min_travel_m = 2.0;    // 距上次提交沿弱轴至少走这么远
    double radius_m = 3.0;        // 沿轴搜索半径
    double step_m = 0.2;          // 沿轴搜索步长
    double yaw_deg = 3.0;         // yaw 搜索半窗
    int    candidates = 2;        // 精配候选数
    double gain = 0.05;           // 精配 fitness 至少比提交时高多少 (上层判据)
    double max_age_s = 2.0;       // 结果超过此时间作废
    double cell_m = 0.3;          // 打分栅格边长
    double z_half_m = 3.0;        // 高度带: guess.z ± z_half
    int    max_scan_pts = 1500;   // 打分用扫描点上限 (均匀抽稀)
    // 采纳几何门: 重锁只允许沿弱轴的小修正 + 小 yaw; 横向/高度/倾斜异常拒绝.
    double max_lateral_m = 0.3;
    double max_vertical_m = 0.3;
    double max_tilt_deg = 5.0;
    double max_yaw_deg = 10.0;
    SlipMode stall = SlipMode::Off;
    SlipMode axis = SlipMode::Off;
};

/// 负栅格索引不能直接左移 (C++17 未定义行为): 先转 uint32 再组合.
inline int64_t corridorRelockCellKey(int32_t ix, int32_t iy) {
    return (static_cast<uint64_t>(static_cast<uint32_t>(ix)) << 32) |
           static_cast<uint32_t>(iy);
}

struct CorridorRelockGeometry {
    bool   valid = false;
    double along = 0.0;    // 机器人自身沿弱轴位移 (m)
    double lateral = 0.0;  // 横向位移 (m)
    double vertical = 0.0; // 高度变化 (m)
    double yaw_deg = 0.0;
    double tilt_deg = 0.0; // 去掉 yaw 后的残余倾斜
};

/// 用提交位姿与精配位姿计算机器人自身修正量, 不含绕地图原点的旋转杠杆臂.
CorridorRelockGeometry decomposeCorridorRelock(const PoseStamped& guess,
                                               const PoseStamped& refined,
                                               const Eigen::Vector3d& weak_dir);
bool corridorRelockGeometryOk(const CorridorRelockGeometry& g,
                              const CorridorRelockConfig& cfg);

/// 提交节拍: 每段走廊独立计时/计里程; 普通退出后再次进入可立即提交.
inline bool corridorRelockSubmitDue(double now, double axis_travel,
                                    double last_submit_t, double last_submit_travel,
                                    const CorridorRelockConfig& cfg) {
    if (now - last_submit_t < cfg.period_s) return false;
    if (last_submit_t > 0.0 &&
        axis_travel - last_submit_travel < cfg.min_travel_m) return false;
    return true;
}

struct CorridorRelockJob {
    CloudType::Ptr scan;                    // lidar 系扫描
    CloudType::Ptr target;                  // world 系工作图裁剪
    PoseStamped guess;                      // world<-lidar
    Eigen::Vector3d weak_dir = Eigen::Vector3d::UnitX();
    double fitness_now = 0.0;               // 提交时的匹配 fitness (参照)
    double stamp = 0.0;                     // 提交帧时间
    uint64_t generation = 0;                // 所属地图代号 (换图后的旧结果不能用, 2026-12-02 审计 C-M2)
    uint64_t corridor_epoch = 0;            // 走廊段编号: 退出/重锚后旧任务作废
    uint64_t pose_version = 0;              // 位姿参考版本: 人工设位/其它重锚后旧结果作废
    uint64_t target_rev = 0;
    bool probe = false;
};

struct CorridorRelockResult {
    bool   ok = false;
    uint64_t generation = 0;                // 来自 job
    uint64_t corridor_epoch = 0;            // 来自 job
    uint64_t pose_version = 0;              // 来自 job
    Eigen::Matrix3d R_corr = Eigen::Matrix3d::Identity();   // world 系修正旋转
    Eigen::Vector3d t_corr = Eigen::Vector3d::Zero();       // world 系修正平移
    Eigen::Vector3d weak_dir = Eigen::Vector3d::UnitX();    // 实际使用的弱轴 (单位)
    double offset_along = 0.0;   // 沿弱轴修正量 (m, 有符号; 诊断/合理性检查)
    double offset_lateral = 0.0; // 横向位移 (m)
    double offset_vertical = 0.0;// 高度变化 (m)
    double tilt_deg = 0.0;       // 去掉 yaw 后的残余倾斜
    double yaw_deg = 0.0;        // 修正 yaw (deg)
    double fitness_refined = -1.0;
    double fitness_now = 0.0;
    double stamp = 0.0;
    bool   peak_ok = false;      // 粗筛是否单峰 (false 时 ok 必为 false)
    uint64_t target_rev = 0;
    bool probe = false, axis_candidate = false;
    Eigen::Vector3d origin = Eigen::Vector3d::Zero();
    double axis_gain = 0;
};

/// 结果是否仍属于当前走廊段/位姿参考/地图, 且未超时.
inline bool corridorRelockResultCurrent(const CorridorRelockResult& r,
                                        uint64_t corridor_epoch,
                                        uint64_t pose_version,
                                        uint64_t generation,
                                        double now, double max_age_s, uint64_t target_rev = 0) {
    if (!r.ok || !r.peak_ok) return false;
    if (r.target_rev != target_rev || !std::isfinite(r.fitness_refined) ||
        !std::isfinite(r.fitness_now)) return false;
    if (r.generation != generation) return false;
    if (r.corridor_epoch != corridor_epoch) return false;
    if (r.pose_version != pose_version) return false;
    const double age = now - r.stamp;
    return age >= 0.0 && age <= max_age_s;
}

inline bool stallProbeDue(double now, double since, double last, const CorridorRelockConfig& c) {
    const double delay = std::max(3.0, 2.0*c.period_s);
    return c.stall != SlipMode::Off && since >= 0 && now-since >= delay && now-last >= delay;
}

// Two distinct views of the same correction in the same map and pose epoch.
struct AxisConfirmation {
    CorridorRelockResult prev;
    bool add(const CorridorRelockResult& r, double max_gap) {
        const auto p = prev;
        prev = r;
        if (!r.ok || !r.peak_ok || !r.axis_candidate || !p.axis_candidate || !p.ok || !p.peak_ok ||
            p.generation != r.generation || p.corridor_epoch != r.corridor_epoch ||
            p.pose_version != r.pose_version || p.target_rev != r.target_rev ||
            r.stamp <= p.stamp || r.stamp-p.stamp > max_gap) return false;
        return std::abs(r.weak_dir.dot(p.weak_dir)) > .98 &&
               std::abs((r.origin-p.origin).dot(r.weak_dir)) >= .35 &&
               (r.offset_along*r.weak_dir-p.offset_along*p.weak_dir).norm() < .20 &&
               std::abs(r.yaw_deg-p.yaw_deg) < 2;
    }
};


class CorridorRelockWorker {
public:
    CorridorRelockWorker(std::unique_ptr<IScanMatcher> matcher,
                         const ScanMatcherConfig& matcher_cfg,
                         const CorridorRelockConfig& cfg);
    ~CorridorRelockWorker();

    CorridorRelockWorker(const CorridorRelockWorker&) = delete;
    CorridorRelockWorker& operator=(const CorridorRelockWorker&) = delete;

    void start();
    void stop();

    /// 提交任务; 已有任务在跑/排队时返回 false (丢新任务, 不排队)。
    bool submit(CorridorRelockJob job);
    /// 取走最新结果 (没有则 false)。
    bool take(CorridorRelockResult& out);
    /// 作废未消费的 pending/result (退出走廊/重锚/换图). 在途任务的结果由 epoch 校验丢弃.
    void cancel();
    bool busy() const;

private:
    void run();
    CorridorRelockResult process(const CorridorRelockJob& job);

    std::unique_ptr<IScanMatcher> m_matcher;
    CorridorRelockConfig m_cfg;

    std::thread m_thread;
    mutable std::mutex m_mu;
    std::condition_variable m_cv;
    CorridorRelockJob m_pending;
    bool m_have_pending = false;
    bool m_processing = false;
    bool m_stop = false;
    CorridorRelockResult m_result;
    bool m_have_result = false;
};

}  // namespace rosiwit_slam
