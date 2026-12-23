// include/algorithms/scan_context/scan_context_lc.h
#pragma once
#include "slam_core/i_loop_closure.h"
#include "slam_core/pipeline_types.h"
#include "algorithms/scan_context/scan_context.h"
#include "algorithms/scan_context/scan_matcher_2d.h"
#include "algorithms/scan_context/batch_loop_refine.h"
#include <deque>
#include <unordered_map>
#include <unordered_set>
#include <mutex>

namespace rosiwit_slam {

// ScanContext 候选 + 2D 近距匹配验证的回环检测.
//
// 2026-12-16 重写验证链路 (原 3D GICP 验证的问题见 scan_matcher_2d.h):
//   1. 候选 = 位姿附近 (<= spatial_loop_radius_m) 的全部历史关键帧 + RingKey 外观 top-N;
//   2. 每个候选用 2D 近距 (<= match_range, 高度带内) 子图, 以里程计先验为中心做
//      平移/yaw 全局网格搜索 + 截断 ICP;
//   3. 接受 = 双向内点率 + 至少一个方向可观测 + 可观测方向上无多解 + 多候选序列一致性
//      (同一回访的相邻候选必须在可观测方向上给出同一个修正量);
//      大修正 (>= match_large_*) 还要求更多候选一致;
//   4. 只约束可观测方向: 长走廊里沿走廊方向不可观测, 约束带 2D 信息矩阵, 不给虚假约束;
//   5. 所有阈值都是几何量 (m / deg / 比例), 不含任何场地相关的坐标或特判.
class ScanContextLoopClosure : public ILoopClosure {
public:
    ScanContextLoopClosure() = default;
    ~ScanContextLoopClosure() override = default;

    bool init(const std::string& config_path) override;
    void addKeyFrame(const KeyFrame& kf) override;
    void addPriorKeyFrames(const std::vector<KeyFrame>& kfs) override;
    bool detect(PoseStamped& relative_pose, double& cov,
                std::string& matched_kf_id) override;
    bool saveDatabase(const std::string& path) override;
    bool getKeyframes(std::vector<KeyFrame>& out) override;
    void updatePoses(const std::vector<PoseStamped>& corrected) override;
    std::vector<Constraint> detectConstraints(bool& any) override;
    /// 建图结束前的批量回环精化 (mapping.loop_closure.batch.enabled): 全部关键帧两两匹配,
    /// 鲁棒位姿图剔除不自洽的回环, 返回自洽的回环约束. 未启用/关键帧太少时返回空.
    std::vector<Constraint> detectConstraintsBatch() override;

private:
    struct KeyFrameRecord {
        std::string id;
        PoseStamped pose;
        CloudType::Ptr cloud;
        ScanContext::Descriptor desc;
        bool has_descriptor = false;
        // 水平机体系 (只保留 yaw) 的近距 2D 点: 匹配验证只用这部分 (见 scan_matcher_2d.h)
        ScanMatcher2D::Points pts_fine;     // 0.05 m
        ScanMatcher2D::Points pts_coarse;   // 0.20 m
        // 远距 2D 点 (6~30 m, 高度带 0.35~2.5 m, 0.3 m 抽稀): 只给批量精化用 (大厅/开阔区域里的远距回环)
        ScanMatcher2D::Points pts_far;
        double yaw = 0.0;                   // pose.rot 的平面 yaw (rad)
        bool is_prior = false;              // 扩展建图旧图关键帧 (只作回环锚点, 不导出为本会话帧)
    };

    void addKeyFrameLocked(const KeyFrame& kf, bool is_prior);

    struct CandidateMatch {
        size_t idx = 0;
        MatchResult2D m;
        double corr_t = 0.0;       // 相对里程计的平移修正 (m)
        double corr_yaw = 0.0;     // 相对里程计的 yaw 修正 (rad)
        double score = 0.0;        // min(inlier_fwd, inlier_rev)
        double cx = 0.0, cy = 0.0, cyaw = 0.0;  // 按该候选修正后的最新帧位姿 (世界系)
        double tight_axis = 0.0;   // 平移最可观测方向 (候选水平机体系, rad)
        bool yaw_obs = false;      // yaw 可观测
        bool tr_tight_obs = false; // tight 轴可观测
        bool tr_loose_obs = false; // loose 轴可观测
        bool loose_soft = false;   // loose 轴在米级尺度上有结构 (门框/开口): 用软约束而不是不约束
        bool passed = false;
    };

    // 跨检测积累的证据: 一次检测里通过的候选常常是前一趟里相邻的几帧 (子图大部分重合,
    // 不算独立证据). 把本次检测给出的"修正变换"记下来, 之后 (窗口不重叠的) 检测若给出
    // 同一修正变换, 就累加独立证据数; 够数才接受大修正.
    //   修正变换 (世界系): x -> Rz(dth)(x - c) + c + d,  c = 检测时最新帧的位置
    struct PendingCorr {
        double cx = 0.0, cy = 0.0;   // c
        double dx = 0.0, dy = 0.0;   // d
        double dth = 0.0;            // rad
        int evidence = 0;            // 已累计的独立证据数
        size_t latest_idx = 0;       // 最近一次产生该证据的检测帧
        size_t ref_idx = 0;          // 检测时的最新帧 (位姿回写时按它的变化重新锚定)
        size_t cand_idx = 0;         // 该次检测一致簇里的最优候选 (另一侧的锚定参考)
    };

    /// 以 center 关键帧为参考, 把邻近关键帧的近距 2D 点拼成局部子图 (水平机体系)
    void buildSubmap2D(size_t center_idx, int half_window,
                       ScanMatcher2D::Points& fine, ScanMatcher2D::Points& coarse) const;
    Constraint makeConstraint(const KeyFrameRecord& cand, const KeyFrameRecord& latest,
                              const CandidateMatch& cm, double consist_ratio,
                              int ev_tight, int ev_loose, bool agree_yaw) const;
    /// 由水平机体系下的 2D 测量 (mx, my, myaw) 和信息权重组装回环约束 (在线/批量共用)
    Constraint assembleConstraint(const KeyFrameRecord& cand, const KeyFrameRecord& latest,
                                  double mx, double my, double myaw,
                                  double w_xx, double w_xy, double w_yy, double w_yaw,
                                  const MatchResult2D& m) const;
    static double planarYaw(const Eigen::Matrix3d& R) {
        return std::atan2(R(1, 0), R(0, 0));
    }
    /// loose 轴 (平移次可观测方向) 的测量是否可信 (与批量精化同一规则):
    /// 0.3m 内有下降, 且 米级尺度上有结构 (loose_far 小) 或 纵向测量相对里程计先验有足够增益 (loose_gain 大),
    /// 且纵向 1m 外没有分数相近的其它解.
    bool looseObservable(const MatchResult2D& m) const {
        return m.loose_drop >= m_match_obs_min_drop && !(m_match_loose_amb_check && m.ambiguous_loose) &&
               (m.loose_far <= m_match_loose_far_max || m.loose_gain >= m_match_loose_gain_min);
    }

    std::deque<KeyFrameRecord> m_keyframes;
    std::unordered_map<std::string, size_t> m_kf_index;
    mutable std::mutex m_mutex;

    ScanContext m_sc;
    ScanMatcher2D m_matcher;

    int m_min_keyframe_gap = 30;
    double m_dist_thresh = 0.4;
    double m_candidate_ratio = 0.3;
    int m_max_candidates = 10;          // 每轮最多验证的外观候选数
    // 空间近邻候选: 位姿距离 <= 此值的历史关键帧全部进入验证 (按距离排序, 上限 max_spatial_candidates).
    // 以前只取最近 4 个: 里程计漂移 2m 时, "最近" 的几个其实是前一趟里错开 1~2m 的帧,
    // 真正对得上的那帧排在 5 名之外, 根本没有被验证过.
    double m_spatial_loop_radius_m = 3.0;
    int m_max_spatial_candidates = 24;
    int m_max_loops_per_detect = 3;     // 一次检测最多接受的回环数 (互相一致的候选里挑)
    int m_loop_min_index_gap = 3;       // 同一次检测接受的回环, 候选下标至少隔这么多
    int m_cfg_num_rings = 20;
    int m_cfg_num_sectors = 60;
    double m_cfg_max_radius = 80.0;

    // 2D 近距匹配参数 (几何量)
    double m_match_range = 8.0;         // 近点半径 (m): 俯装雷达在这个半径内 360° 都有覆盖
    double m_match_zmin = 0.25;         // 高度带下限 (m), 去地面
    double m_match_zmax = 2.0;          // 高度带上限 (m)
    double m_match_t_max = 3.0;          // 平移搜索半径 (m, 相对里程计先验)
    double m_match_yaw_max_deg = 8.0;   // yaw 搜索半径 (deg, 相对里程计先验)
    double m_match_inlier_min = 0.50;   // 源点 (最新帧子图) 内点率下限: 最新帧的观测必须被候选解释
    double m_match_inlier_rev_min = 0.35; // 目标点内点率下限 (反向): 候选子图里有一定比例也被最新帧看到即可,
                                           // 动态物体/视角遮挡会让它明显低于正向
    double m_match_obs_min_drop = 0.10; // 某方向偏 2deg/0.3m 时内点率相对下降 >= 此值才算 (弱) 可观测
    double m_match_obs_strong_drop = 0.50; // >= 此值为强可观测 (完全采信测量); 之间为弱可观测 (软约束)
    double m_match_yaw_strong_drop = 0.25;
    double m_match_seq_consist_m = 0.20;    // 候选间修正量一致性 (m, 只在可观测方向上比较)
    double m_match_seq_consist_deg = 1.0;   // 候选间修正量一致性 (deg)
    double m_match_large_trans_m = 1.0;     // 大修正阈值 (m): 需要 >= match_large_min_consist 个候选一致
    double m_match_large_yaw_deg = 3.0;     // 大修正阈值 (deg)
    int m_match_large_min_consist = 3;
    int m_match_min_consist = 2;            // 普通修正需要的最少一致候选数 (只有 1 个候选通过时按强门限)
    // 部分可观测回环的信息权重 (1/sigma), 按方向的可观测性 drop 和独立证据数选取:
    double m_match_sigma_tight_m = 0.06;        // 强可观测 (drop >= 50%)
    double m_match_sigma_weak_tight_m = 0.15;   // 弱可观测 + >= 3 个独立候选一致
    double m_match_sigma_loose_soft_m = 0.5;    // 弱可观测 + 2 个独立候选一致
    double m_match_sigma_loose_m = 2.0;         // 不可观测 / 只有 1 个独立证据: 近似不约束 (修正量用里程计)
    double m_match_loose_far_max = 0.75;        // (诊断) 沿 loose 轴偏 1.5m 后剩余分数 <= 此值 => 米级尺度上有结构
    double m_match_loose_gain_min = 2.0;       // (实验性, 默认关闭: gain 属于 [-1,1]) 或: 纵向测量相对里程计先验多解释的源点比例 >= 此值
    bool m_match_loose_amb_check = false;      // (实验性, 默认关闭) loose 轴 1m 外有分数相近的解时拒绝该轴测量
    double m_match_sigma_yaw_deg = 0.5;         // 强可观测 yaw
    double m_match_sigma_yaw_weak_tight_deg = 1.0;
    double m_match_sigma_yaw_soft_deg = 2.0;    // 弱可观测 yaw
    double m_match_yaw_free_cap_deg = 5.0;      // 不可观测 yaw: 超过此值的修正量视为噪声, 用里程计
    double m_match_sigma_yaw_loose_deg = 20.0;

    // 建图结束时的批量回环精化 (见 batch_loop_refine.h); 门限默认沿用上面的 match_*
    BatchLoopParams m_batch;
    bool m_batch_enabled = false;

    // 回环约束进入后端前的门控
    double m_max_relative_trans_m = 8.0;   // 相对平移幅度上限 (m); 相对 yaw 不限 (两趟航向可差 180°)
    double m_max_consistency_trans_m = 8.0;
    double m_max_consistency_rot_deg = 30.0;
    double m_odom_gate_m = 10.0;   // <=0 表示关闭里程计门控
    int m_submap_half_window = 3;  // 2D 子图: 左右各取几个关键帧
    int m_pending_max_age = 300;   // 跨检测证据的有效期 (关键帧数)
    mutable int m_gate_skipped = 0;

    // 已生成过约束的 (cand, latest) 对与已用过的旧候选帧: 防止同一段回访连续
    // 生成大量高度重复的约束把后端过度加权; 用哈希集合避免线性扫描和无限增长.
    std::unordered_set<uint64_t> m_detected_loop_keys;
    std::unordered_set<size_t> m_used_loop_candidates;
    std::vector<PendingCorr> m_pending;
};

} // namespace rosiwit_slam
