// ============================================================
// 2D NDT 电梯定位 (试验, 2026-12-21): localization.elevator.mode = ndt
//
// 与 AMCL (algorithms/localization/amcl) 同一角色: 电梯期间 2D 定位, 位姿经核心绝对约束通路送入核心;
// 区别是:
//   - 扫描来源: 不是 /scan (2D 激光), 而是"压扁的 3D 激光点云" —— 3D 点云按高度带取墙点、投到 xy、
//     按方位角分箱取最近点, 得到车体系下的虚拟 2D 扫描 (压扁在 ROS1 接口层做, 见 amcl_step.cpp);
//   - 匹配器: 确定性的 2D NDT (正态分布变换, Gauss-Newton 迭代, 从先验出发), 不跑粒子滤波.
//     格子/迭代/修正量门限对齐旧 xz_3d_slam 的 2D NDT 做法 (resolution 0.5m, 30 轮,
//     正常态单帧修正 <=10cm/0.2rad, 重定位态 <=1.0m/30deg).
// 背景: 轿厢内斜装 3D 雷达对 0.3m 体素底图 fitness ~0.13; 2D 激光 AMCL 精度好, 但想试"完全靠 3D"
//   (只用 3D 雷达点云 + 2D 占据栅格). 估计结构沿用 AmclEstimate, 让 amcl_step 共用同一套播种/门控/
//   喂入逻辑: cluster_weight = 1(收敛) / 0(未收敛); particles / n_effective 无意义 (=0);
//   avg_likelihood 存平均 NDT 响应 (0~1); explained 仍是 AmclMap 距离场的同口径解释度.
//
// 只依赖标准库 + Eigen, 不依赖 ROS/PCL.
// ============================================================
#ifndef ROSIWIT_SLAM__ALGORITHMS__LOCALIZATION__NDT2D__NDT2D_LOCALIZER_H_
#define ROSIWIT_SLAM__ALGORITHMS__LOCALIZATION__NDT2D__NDT2D_LOCALIZER_H_

#include <cstdint>
#include <vector>

#include "algorithms/localization/amcl/amcl_localizer.h"     // AmclMap (explained 距离场), AmclEstimate
#include "algorithms/localization/planar_scan_matcher.hpp"   // PlanarGrid, PlanarPoint

namespace rosiwit_slam
{

struct Ndt2dConfig
{
    // ---- 目标 (NDT 格) ----
    double resolution = 0.5;       // 格边长 (m): 对齐旧实现 PCL NDT resolution 0.5
    double cov_regular = 0.0025;   // 每格协方差对角加的正则项 (m^2): 线状墙面垂直方向 sigma ~5cm
    // ---- 优化 (Gauss-Newton) ----
    int max_iterations = 30;
    double step_max_trans = 0.10;  // 单次迭代平移步长上限 (m)
    double step_max_yaw = 0.10;    // 单次迭代航向步长上限 (rad)
    double stop_trans = 1e-3;      // 收敛: 单次迭代步长 < 它
    double stop_yaw = 1e-3;
    // ---- 接受判据 ----
    double min_score = 0.50;         // 最终平均 NDT 响应 (sum e / 落在目标格内的点数, 0~1) 下限
    double min_scored_ratio = 0.50;  // 落在目标格内的点占全部扫描点的比例下限
    int min_points = 30;
    // ---- 单帧修正量限制 (相对先验; 对齐旧实现) ----
    double max_correction_trans = 0.10;        // 正常态: 100ms 一帧最多走 10cm
    double max_correction_yaw = 0.20;
    double reloc_max_correction_trans = 1.0;   // 重定位态 (刚播种): 放宽到 1m / 30deg
    double reloc_max_correction_yaw = 0.52;
    // ---- 重定位态: initPose 之后连续 N 帧"稳定"才退出 ----
    // 稳定 = 估计相对**同期里程计预测**的修正量 dxy_corr/dyaw_corr 小于门限 (不是相邻两帧最终位姿之差:
    // 车在行驶时帧间位姿本来就在变, 0.35m/s@10Hz 就是 3.5cm), 且响应与有效覆盖达标.
    int reloc_stable_frames = 3;
    double reloc_stable_trans = 0.02;          // 相对里程计预测的平移修正 < 2cm
    double reloc_stable_yaw = 0.3 * 3.14159265358979323846 / 180.0;   // < 0.3deg
    double reloc_stable_min_score = 0.60;
    // 搜索期上限 (2026-12-25 E08): 重定位态允许 1m 的单帧修正, 不能因为一直"不稳定"就无限保持.
    int reloc_max_frames = 60;                 // 成功更新累计到这么多帧仍不稳定也退出
    double reloc_stable_max_gap_s = 0.5;       // 相邻两次更新间隔超过它: 稳定计数清零 (中间的运动没被约束)
    // ---- explained 口径 (与 AmclConfig 一致, 供 min_explained 门用) ----
    double laser_sigma_hit = 0.1;   // m
    double laser_z_hit = 0.95;
    double laser_z_rand = 0.05;
    int laser_max_beams = 60;
    double laser_range_max = 30.0;
    // ---- 协方差: cov = cov_scale * H^-1 (H: Gauss-Newton 信息矩阵), 再夹到 [min_sigma, max_sigma] ----
    double cov_scale = 25.0;
    double min_sigma_xy = 0.01;
    double max_sigma_xy = 1.0;
    double min_sigma_yaw = 0.01;
    double max_sigma_yaw = 0.6;
};

class Ndt2dLocalizer
{
public:
    void configure(const Ndt2dConfig & cfg);
    /// 目标地图: 占据栅格 (>=100 障碍, <0 未知, 其它 free). 会重建 NDT 格与 explained 距离场, 清空位姿状态.
    void setMap(const PlanarGrid & grid);
    bool ready() const { return ready_; }

    /// 初始位姿 (车体系在 map 系): 进入重定位态 (放宽单帧修正限制, 直到连续稳定).
    void initPose(double x, double y, double yaw,
                  double cov_xx, double cov_xy, double cov_yy, double cov_yaw);
    /// 里程计累计位姿 (任意固定坐标系). 每次 update 取与上次的增量推进先验.
    void setOdometry(double x, double y, double yaw);
    /// 一次配准. pts_base: 车体系 2D 点 (x 前 y 左). 返回 false = 没收敛/没被接受, 位姿保持先验 (valid=false).
    /// stamp (秒, 可选): 这份扫描的时间戳; 用来判断相邻两次更新的间隔 (E08 的长间隔清计数).
    bool update(const std::vector<PlanarPoint> & pts_base, double sensor_x, double sensor_y,
                double stamp = -1.0);
    AmclEstimate estimate() const { return est_; }
    /// 与 AmclLocalizer::explainedAt 同口径: 某位姿对当前扫描的解释度 (0~1, 含射线一致性).
    double explainedAt(double x, double y, double yaw,
                       const std::vector<PlanarPoint> & pts_base,
                       double sensor_x, double sensor_y) const;
    bool relocalizing() const { return reloc_; }
    int cellCount() const { return static_cast<int>(cells_.size()); }

private:
    struct Cell
    {
        double mx = 0.0, my = 0.0;              // 障碍点均值 (map 系)
        double l00 = 0.0, l01 = 0.0, l11 = 0.0; // 信息矩阵 Lambda = Sigma^-1
    };
    const Cell * lookup(double x, double y) const;
    double wrapPi(double a) const;

    Ndt2dConfig cfg_;
    // 目标格
    std::vector<Cell> cells_;
    std::vector<int32_t> cell_index_;   // [iy * ncx_ + ix] -> cells_ 下标 / -1
    int ncx_ = 0, ncy_ = 0;
    double ox_ = 0.0, oy_ = 0.0, res_ = 0.5;
    bool ready_ = false;
    AmclMap exp_map_;                   // explained 距离场 (与 AMCL 同口径)
    // 位姿 / 里程计状态
    AmclEstimate est_;
    bool seeded_ = false;
    bool reloc_ = false;
    int reloc_stable_count_ = 0;
    int reloc_frames_ = 0;                 // 本次重定位态以来成功更新的帧数 (搜索期上限用)
    bool reloc_have_stamp_ = false;
    double reloc_last_stamp_ = 0.0;        // 上一次成功更新的扫描时间戳
    double prev_x_ = 0.0, prev_y_ = 0.0, prev_yaw_ = 0.0;   // 上一帧输出位姿 (下一帧先验从这里 + 里程计增量出发)
    bool have_odom_ = false;
    double odom_x_ = 0.0, odom_y_ = 0.0, odom_yaw_ = 0.0;
    double ref_odom_x_ = 0.0, ref_odom_y_ = 0.0, ref_odom_yaw_ = 0.0;
};

}  // namespace rosiwit_slam

#endif  // ROSIWIT_SLAM__ALGORITHMS__LOCALIZATION__NDT2D__NDT2D_LOCALIZER_H_
