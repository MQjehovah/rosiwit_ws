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
};

struct CorridorRelockJob {
    CloudType::Ptr scan;                    // lidar 系扫描
    CloudType::Ptr target;                  // world 系工作图裁剪
    PoseStamped guess;                      // world<-lidar
    Eigen::Vector3d weak_dir = Eigen::Vector3d::UnitX();
    double fitness_now = 0.0;               // 提交时的匹配 fitness (参照)
    double stamp = 0.0;                     // 提交帧时间
    uint64_t generation = 0;                // 所属地图代号 (换图后的旧结果不能用, 2026-12-02 审计 C-M2)
};

struct CorridorRelockResult {
    bool   ok = false;
    uint64_t generation = 0;                // 来自 job
    Eigen::Matrix3d R_corr = Eigen::Matrix3d::Identity();   // world 系修正旋转
    Eigen::Vector3d t_corr = Eigen::Vector3d::Zero();       // world 系修正平移
    double offset_along = 0.0;   // 沿弱轴修正量 (m, 有符号; 诊断/合理性检查)
    double yaw_deg = 0.0;        // 修正 yaw (deg)
    double fitness_refined = -1.0;
    double fitness_now = 0.0;
    double stamp = 0.0;
    bool   peak_ok = false;      // 粗筛是否单峰 (false 时 ok 必为 false)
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
