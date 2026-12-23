// include/algorithms/scan_context/batch_loop_refine.h
// 批量回环精化 (建图结束前做一次, 与地图/场所无关).
//
// 在线回环每次只能看当前帧附近的几个候选, 大修正要凑够多个独立证据才能接受 (见 scan_context_lc.h);
// 凑不够的回访就一直没进后端, 地图里表现为同一面墙被几趟画成几条线.
// 批量时整条轨迹都在: 同一处回访的所有帧两两成对, 一个回环只要与全图其它回环自洽即可保留,
// 由 "求解 -> 剔除残差最大的一小部分回环 -> 再求解" 来把关.
//
// 位姿图的代价全部是高斯 (不加鲁棒核):
//   * 里程计边加 Huber 会让轨迹在一条边上被 "撕开" (一条边偏 30m 的代价只有几百), 回环加 Cauchy
//     让错回环的代价有上界, 两者叠加后解会整体转十几度、末端平移上百米 (2026-12-16 实测).
//   * 离群回环由残差剔除处理; 每轮只剔除残差最大的一小部分, 避免首轮被带偏后误杀好回环.
#pragma once
#include "algorithms/scan_context/scan_matcher_2d.h"
#include <cstddef>
#include <string>
#include <vector>

namespace YAML {
class Node;
}

namespace rosiwit_slam {

struct BatchLoopKeyframe {
    double x = 0, y = 0, yaw = 0;        // 水平机体系位姿 (只含 yaw)
    ScanMatcher2D::Points fine, coarse;  // 近距 2D 点 (本帧水平机体系), 0.05 / 0.20 m
    // 远距 2D 点 (6~30 m, 高度带 0.35~2.5 m, 0.3 m 抽稀; 本帧水平机体系). 可为空 = 不做远距回环.
    // 大厅/开阔区域里近处没有可匹配的结构, 两趟之间只靠里程计链相连, 相对误差 0.5~1 m, 远处的墙/柱子
    // 在栅格里被画成两套; 远距子图之间匹配可以把这些约束补上.
    ScanMatcher2D::Points far;
};

struct BatchLoopParams {
    double radius = 4.0;           // 候选: 位姿距离 <= radius (m)
    int gap = 30;                  // 候选: 关键帧下标间隔 >= gap
    int stride = 1;                // 候选抽稀: 只取 (i % stride == 0 && j % stride == 0) 的配对 (相邻配对高度冗余)
    // 匹配阶段时间预算 (s): 超时后不再启动新的配对匹配 (未完成的配对直接忽略),
    // 保证大图存图前的批量回环精化不会拖到十几分钟; <=0 = 不限.
    double time_budget_s = 120.0;
    // 远距回环 (实验性, 默认关闭 = 0; 需要 BatchLoopKeyframe::far 非空): 位姿距离 <= far_radius 的配对额外做一次
    // 远距子图匹配, 只在很可信时建约束. 2026-12-16: 思路验证过 (大厅里远距匹配能找到 4~5m 的相对误差),
    // 但 xzmap 点云抽稀后每帧只有 ~150 个远距点, 离线结果还不稳定, 没有达到可以默认打开的程度.
    double far_radius = 0.0;
    int far_half = 6;              // 远距子图: 中心帧前后各取几帧
    double far_t_max = 6.0;        // 远距匹配平移搜索半径 (m)
    double far_yaw_max_deg = 10.0;
    double far_inlier_min = 0.60;  // 远距回环的双向内点率门限 (0.3 m 容差)
    double far_obs_min_drop = 0.15;
    double far_gain_min = 0.20;    // 远距测量相对里程计先验的增益门限
    double sigma_far = 0.25;       // 远距回环 sigma (m)
    double sigma_far_weak = 0.60;
    double sigma_far_yaw_deg = 1.0;
    double sigma_far_yaw_weak_deg = 3.0;
    double far_range_min = 6.0;    // 远距点范围 (m) 与高度带
    double far_range_max = 30.0;
    double far_zmin = 0.35;
    double far_zmax = 2.5;
    double t_max = 4.0;            // 匹配平移搜索半径 (m, 相对里程计先验)
    double yaw_max_deg = 10.0;     // 匹配 yaw 搜索半径 (deg)
    int submap_half = 3;           // 子图: 中心帧前后各取几帧
    // 子图抽稀间距 (m). 节点内部的关键帧点云比导出的密得多: 0.05 m 时子图点数是离线数据的 4 倍多,
    // 1 万对匹配要 55 分钟; 匹配内点门限本来就是 0.10 m, 0.10 m 抽稀不改变结果, 13 分钟跑完.
    double submap_voxel = 0.10;
    // 调试: 非空时把批量精化的输入关键帧 (精化前的位姿 + 近距 2D 点) 写成
    // "<dump_dir>/batch_keyframes.bin" (与离线工具同一格式, z 恒为 0), 用于离线评估精化前后. 默认关闭.
    std::string dump_dir;
    int threads = 0;               // 匹配线程数 (0 = OpenMP 默认)
    // 门限: 与在线 match_* 同一语义 (几何量)
    double inlier_min = 0.50, inlier_rev_min = 0.35;
    double obs_min = 0.10, obs_strong = 0.50, loose_far_max = 0.75;
    // (实验性, 默认关闭: gain 属于 [-1,1], 2.0 永不触发) 只靠 "增益" 接受 loose 轴测量. 2026-12-16 在新包上
    // 离线验证: 长直走廊里各配对的纵向极值相互差 1~2 m, 启用后回访对齐率反而下降, 未找到可靠门限.
    double loose_gain_min = 2.0;
    // (实验性, 默认关闭) loose 轴方向 1m 外有分数相近的解时拒绝该轴测量
    bool loose_amb_check = false;
    // 邻域共识 (只靠增益被接受的纵向测量): 同两趟里 i/j 各在 loose_consensus_win 内的配对, 世界系修正量
    // 与本对相差 < loose_consist_m 的算支持; 支持数 < loose_consensus_min (按 stride 折算) 的退回不可观测.
    double loose_consist_m = 0.6;
    int loose_consensus_min = 3;
    int loose_consensus_win = 8;
    double yaw_strong = 0.50;
    double sigma_tight = 0.06, sigma_weak = 0.5, sigma_free = 2.0;          // m
    double sigma_yaw_deg = 0.5, sigma_yaw_weak_deg = 2.0, sigma_yaw_free_deg = 20.0;    double yaw_free_cap_deg = 5.0;
    // 位姿图
    double odom_sigma = 0.10;      // 相邻关键帧相对位移噪声 (m)
    double odom_yaw_deg = 0.3;     // 相邻关键帧相对 yaw 噪声 (deg)
    double resid_thr = 5.0;        // 归一化残差 (sigma) 超过此值的回环被剔除
    double drop_frac = 0.05;       // 每轮最多剔除的比例 (至少 3 条)
    // 解后整体残差门限 (归一化 sigma): 中位数/rms 超限说明约束集仍互相矛盾,
    // 安全网拒绝本次精化 (2026-12-18 实测一次压短 20m 的结果 median 0.81/rms 1.35).
    double resid_median_max = 0.75;
    double resid_rms_max = 1.25;
    int iters = 30;
};

struct BatchMatchRecord {
    int i = 0, j = 0;              // 约束 j -> i
    MatchResult2D m;
    MatchResult2D mf;              // 远距匹配结果 (has_far 时有效)
    bool has_far = false;          // 这一对做了远距匹配 (且结果有效)
    bool near_done = false;        // 这一对做了近距匹配 (在近距候选范围内)
};

struct BatchLoop {
    int i = 0, j = 0;              // 约束 j -> i, 测量在 j 的水平机体系
    double tx = 0, ty = 0, tyaw = 0;
    double w_xx = 0, w_xy = 0, w_yy = 0, w_yaw = 0;   // 1/sigma (信息矩阵 W = w_t u u^T + w_l u_perp u_perp^T)
    double corr_t = 0, corr_l = 0, corr_yaw = 0;      // 相对里程计的修正量 (tight 轴 / loose 轴 / yaw, m, m, rad)
    int level_t = 0, level_l = 0, level_yaw = 0;      // 0 不可观测 (用里程计) / 1 弱 / 2 强
    MatchResult2D m;               // 诊断
    // 求解结果
    bool active = true;
    double resid = 0, ex = 0, ey = 0, eth = 0;        // 归一化残差 / 未归一化误差 (j 系, m, m, rad)
    bool far = false;             // 远距回环 (sigma 更大; 内点容差 0.3 m)
};

class BatchLoopRefine {
public:
    /// 1) 匹配: 所有时隔 >= gap、位姿距离 <= radius 的关键帧两两做 2D 近距匹配 (多线程)
    static void match(const std::vector<BatchLoopKeyframe>& kfs, const BatchLoopParams& p,
                      std::vector<BatchMatchRecord>& out);
    /// 2) 由匹配结果生成回环: 按每个方向的可观测性给权重; 内点不足 / 可观测方向上多解的丢弃.
    ///    stats = {匹配失败, 内点不足, 多解, 全方向不可观测}; demoted (可空) = 因邻域不一致被退回不可观测的纵向测量数;
    ///    n_far (可空) = 建立的远距回环数
    static void buildLoops(const std::vector<BatchLoopKeyframe>& kfs, const BatchLoopParams& p,
                           const std::vector<BatchMatchRecord>& recs, std::vector<BatchLoop>& loops,
                           size_t stats[4], size_t* demoted = nullptr, size_t* n_far = nullptr);
    /// 3) 鲁棒位姿图 (全高斯代价): 求解 -> 剔除残差最大的回环 -> 再求解, 直到没有回环超过 resid_thr.
    ///    loops[*].active/resid 被更新; poses = 精化后的 (x, y, yaw) * N.
    ///    sane (可空): 精化后相邻关键帧的步长/航向增量相对里程计的改变是否都在物理范围内
    ///    (步长改变 > 0.25 m 或航向增量改变 > 1 deg 即为 false), 且解后回环残差中位数/rms
    ///    不超过 resid_median_max/resid_rms_max; 不满足时调用方应放弃本次精化.
    /// 返回每轮日志.
    static std::string solve(const std::vector<BatchLoopKeyframe>& kfs, const BatchLoopParams& p,
                             std::vector<BatchLoop>& loops, std::vector<double>& poses, bool* sane = nullptr);
    /// 读 yaml 节点 (batch 子树) 覆盖参数
    static void loadParams(const YAML::Node& node, BatchLoopParams& p);

    /// 按 poses (x,y,yaw)*N 摆放关键帧时, recs 里有多少对回访是 "对齐" 的 (双向内点率过门限,
    /// 与建回环的门限相同). 用同一批配对在精化前/后各算一次: 精化不能让对齐的回访对变少.
    static size_t alignedPairCount(const std::vector<BatchLoopKeyframe>& kfs, const BatchLoopParams& p,
                                   const std::vector<BatchMatchRecord>& recs, const std::vector<double>& poses);
};

}  // namespace rosiwit_slam
