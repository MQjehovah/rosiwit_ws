// include/algorithms/scan_context/scan_matcher_2d.h
// 2D 近距 scan matching (回环验证的核心计算, 与地图/场所无关).
//
// 为什么不用 3D GICP 做回环验证:
//   * 雷达俯装 ~42°, 远处 (>8m) 只在"抬头方向"有覆盖; 两个关键帧航向不同时, 远处点云
//     大面积不重叠, 点到点/点到面 ICP 会把这些没有对应关系的点硬拉近, fitness 被
//     抬到 1m 量级 —— 真回环被当成失败丢掉 (实测 odom_gap 0.15m 的真回访 fitness 1.04m).
//   * 近距 (<=8m) 一圈都有覆盖, 与航向无关, 墙线在两趟里都看得到.
//   * 里程计在两趟之间的漂移可达 2m / 数度, 从里程计初值出发的局部 ICP 进不了收敛域;
//     这里以里程计先验为中心对平移/yaw 做全局网格搜索, 再做截断 ICP 精化.
//   * 接受判据是"内点率 + 各方向可观测性", 都是几何量, 不依赖任何场地参数.
//     长走廊里沿走廊方向不可观测 (墙是连续的): 这类回环只约束可观测的方向,
//     结果里给出每个方向的可观测性, 由调用方生成带信息矩阵的约束.
#pragma once
#include <vector>
#include <Eigen/Eigen>

namespace rosiwit_slam {

struct MatcherConfig2D {
    double t_max = 2.5;              // 平移搜索半径 (m, 相对里程计先验)
    double t_step_coarse = 0.25;     // 粗搜平移步长 (m)
    double t_step_fine = 0.05;       // 精搜平移步长 (m)
    double t_probe = 0.30;           // 可观测性探测位移 (m)
    double yaw_max_deg = 8.0;        // yaw 搜索半径 (deg, 相对里程计先验)
    double yaw_step_coarse_deg = 2.0;
    double yaw_step_fine_deg = 0.25;
    double yaw_probe_deg = 2.0;      // yaw 可观测性探测角 (deg)
    double inlier_dist = 0.10;       // 内点最近邻距离 (m)
    double cell = 0.30;              // 目标点栅格 (m)
    int icp_iters = 30;
    double amb_radius = 0.5;         // 周期性/多解检测: 离主极大超过此距离的次极大 (m)
    double amb_ratio = 0.90;         //   次极大分数 >= amb_ratio * 主极大 且在可观测方向上错开 -> 多解
    double amb_tight = 0.30;         //   在可观测 (tight) 方向上的错开量阈值 (m)
    double obs_min_drop = 0.10;      // 某方向的相对下降 >= 此值视为可观测 (多解检测只看可观测方向)
    double loose_probe = 1.5;        // 不可观测轴上的大尺度探测位移 (m): 门框/开口等纵向结构在这个尺度上可见
};

struct MatchResult2D {
    bool ok = false;             // 搜索/精化是否得到有限结果 (接受与否由调用方按分数判断)
    double yaw = 0.0;            // rad; p_tgt = Rz(yaw) * p_src + (tx, ty)
    double tx = 0.0, ty = 0.0;   // m (tgt 系)
    double inlier_fwd = 0.0;     // 源点内点率 (最近邻 <= inlier_dist)
    double inlier_rev = 0.0;     // 目标点内点率 (反向)
    double rmse = 0.0;           // 内点 rms 距离 (m)
    double yaw_sharp = 0.0;      // yaw 偏 +-yaw_probe 时内点率的相对下降 (可观测性)
    double drop[4] = {0, 0, 0, 0};  // 平移沿 0/45/90/135deg 偏 +-t_probe 时内点率的相对下降
    double trans_sharp = 0.0;    // = tight_drop
    // 平移可观测性二次型 drop(phi) = a cos² + 2b cos sin + c sin² 的特征分解:
    double tight_axis = 0.0;     // rad (tgt 系): 平移最可观测的方向 (连续值, 不量化到 45deg)
    double loose_axis = 0.0;     // rad (tgt 系): 与 tight_axis 正交
    double tight_drop = 0.0;     // tight 轴方向上的相对下降 (>=0)
    double loose_drop = 0.0;     // loose 轴方向上的相对下降 (>=0)
    double loose_far = 0.0;      // 沿 loose 轴偏 +-loose_probe 时剩余的分数比例 (0~1):
                                 // 接近 1 = 这个方向在米级尺度上也没有结构 (真不可观测);
                                 // 明显 < 1 = 有门框/开口等大尺度结构, 只是 0.3m 内是平的
    bool ambiguous = false;      // 在可观测方向上还有分数相近的另一个解 (周期结构/多解)
    double loose_gain = 0.0;     // loose 轴测量相对里程计先验多解释的源点比例: 最优解的内点数减去
                                  // "纵向退回先验 (横向/yaw 保持最优)" 处的内点数, 再除以源点数.
                                  // 长直走廊里门洞/横向岔口只占点的 10~20%, loose_far 仍接近 1, 但把纵向
                                  // 位置挪回先验会丢掉这些点: gain 大 = 纵向位置确实被结构钉住了;
                                  // 没有结构时纵向极值是任意的, 挪回先验几乎不丢点: gain ~ 0.
    bool ambiguous_loose = false; // loose 轴方向 1m 以外还有分数相近 (>= amb_ratio) 的解 (周期门柱/平坦山脊)
    double second = 0.0;         // 粗搜次局部极大 / 主极大 (诊断)
};

class ScanMatcher2D {
public:
    struct Points {
        std::vector<float> x, y;
        size_t size() const { return x.size(); }
    };

    explicit ScanMatcher2D(const MatcherConfig2D& cfg = MatcherConfig2D()) : cfg_(cfg) {}

    // src: 待对齐的点 (最新关键帧子图, 自身水平机体系); tgt: 参考点 (候选子图, 自身水平机体系).
    // 搜索以里程计先验 (init_*) 为中心: 平移 +-t_max, yaw +-yaw_max. 两趟航向可以差任意角度,
    // 搜索的是"相对里程计的修正量", 不是相对单位阵.
    MatchResult2D match(const Points& src_fine, const Points& src_coarse, const Points& tgt_fine,
                        double init_tx = 0.0, double init_ty = 0.0, double init_yaw = 0.0) const;

    /// 2D 体素抽稀 (每格保留第一个点), 就地修改
    static void decimate(std::vector<float>& x, std::vector<float>& y, double vox);

    // 将 (bx, by) (参考帧 src 系) 按 2D 相对位姿 (dx, dy, dth) 转到本帧: p = Rz(dth) b + d
    static void appendTransformed(std::vector<float>& x, std::vector<float>& y,
                                  const std::vector<float>& bx, const std::vector<float>& by,
                                  double dth, double dx, double dy);

    /// 源点按 (yaw, tx, ty) 变换后落在 tgt 点 inl_dist 内的比例 (正向内点率, 栅格查找).
    /// 供调用方在两个位姿集之间做 "回访对对齐率" 的前后对比.
    static double inlierFraction(const Points& src, const Points& tgt, double yaw, double tx, double ty,
                                 double inl_dist);

private:
    MatcherConfig2D cfg_;
};

} // namespace rosiwit_slam
