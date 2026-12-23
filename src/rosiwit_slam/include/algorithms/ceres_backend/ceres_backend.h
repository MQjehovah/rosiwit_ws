#pragma once
#include <string>
#include <array>
#include <vector>
#include <mutex>
#include <unordered_map>
#include <Eigen/Eigen>
#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include "slam_core/i_backend.h"

namespace rosiwit_slam {

struct KeyFrameNode {
    PoseStamped pose;
    // 入图时冻结的原始位姿 (用于回环优化后的平面化: 保留原始 roll/pitch/z,
    // 只接受平面 x/y/yaw 修正, 防止 3D 姿态小误差随 anchor 累积成 z/俯仰漂移).
    PoseStamped init_pose;
    std::string id;
    int64_t timestamp = 0;
    // 入图时冻结的相邻里程计测量, 不能每次 optimize 从当前(可能已修正)
    // 位姿重新推导, 否则上一次修正会变成新的观测.
    PoseStamped odom_relative;
    bool has_odom_relative = false;
    // 轮速 /odom 在关键帧时刻的位姿 (odom 自身系), 用于 3-DoF 相对因子
    PoseStamped wheel_pose;
    bool has_wheel_pose = false;
};

struct RelPoseConstraint {
    std::string from_kf;
    std::string to_kf;
    PoseStamped relative_pose;
    double cov = 1.0;
    // 2D 加权 (见 Constraint::w_xx): w_xx > 0 时生效
    double w_xx = -1.0, w_xy = 0.0, w_yy = 0.0, w_yaw = 0.0;
    double m2d_x = 0.0, m2d_y = 0.0, m2d_yaw = 0.0;
};

class CeresBackend : public IBackend {
public:
    CeresBackend();
    ~CeresBackend() override = default;

    bool init(const std::string& config_path) override;
    void addKeyFrame(const KeyFrame& kf) override;
    void addPriorPose(const std::string& id, const PoseStamped& pose) override;
    void addConstraints(const std::vector<Constraint>& constraints) override;
    bool optimize() override;
    /// 建图结束时的最后一次优化 (批量回环精化): 保留 Huber/Cauchy 鲁棒核, 同样做单次修正幅度事务检查
    bool optimizeFinal() override;
    /// 轮速因子开启时需要周期性优化 (不再依赖回环触发)
    // 2D 先验/轮速因子都需要周期优化, 否则后端只在有回环时才跑, 因子永不生效.

    bool getUpdatedPoses(std::vector<PoseStamped>& poses) override;
    bool getPoseById(const std::string& id, PoseStamped& pose) override;
    bool rollbackLastOptimize() override;

private:
    void addOdometryConstraints(ceres::Problem& problem, std::vector<double*>& param_blocks);
    void addLoopConstraints(ceres::Problem& problem, std::vector<double*>& param_blocks,
                            const std::unordered_map<std::string, std::pair<double*, double*>>& prior_blocks);
    void addWheelConstraints(ceres::Problem& problem, std::vector<double*>& param_blocks);
    void addOdom2dConstraints(ceres::Problem& problem, std::vector<double*>& param_blocks);
    void ensureOdom2dAlign();
    void updatePoses(const std::vector<double*>& param_blocks);

    std::vector<KeyFrameNode> keyframes_;
    std::vector<RelPoseConstraint> constraints_;
    std::unordered_map<std::string, size_t> kf_index_;
    // 扩展建图的旧图关键帧 (固定锚点): 只在优化问题里作为常量参数块出现, 不进入 keyframes_
    std::unordered_map<std::string, PoseStamped> prior_poses_;
    std::recursive_mutex m_mutex;

    // 最近一次成功 optimize() 的回滚点 (供地图管理器拒绝修正时 rollbackLastOptimize 使用)
    std::vector<PoseStamped> snapshot_poses_;
    std::vector<RelPoseConstraint> snapshot_constraints_;
    size_t snapshot_last_success_ = 0;
    bool has_snapshot_ = false;
    // optimizeFinal() 期间为真: 允许更多迭代 (鲁棒核与事务检查仍然保留)
    bool final_pass_ = false;

    int optimize_period_ = 10;
    int num_optimizations_ = 0;
    double huber_loss_ = 1.0;
    double loop_loss_scale_ = 5.0;          // 回环因子 Cauchy 核尺度(m); 假回环会被强降权
    // 旋转残差以弧度计, 与平移米 1:1 混合会让姿态约束比平移弱 ~57 倍:
    // 优化器会靠把回环中段扭转十几度来"凑"平移残差, 真回环也被整图修正上限回滚.
    // 乘以等效杠杆臂(m/rad)后, 旋转与平移残差量纲接近, 修正沿轨迹平滑分布.
    double rotation_residual_scale_ = 10.0; // m/rad
    // 里程计边的平移噪声 (m/关键帧), 相邻关键帧约 1m. LIO 相对漂移一般 1~3cm, 这里留了余量.
    double odom_sigma_m_ = 0.10;
    double max_optimization_trans_m_ = 20.0; // 单次含新约束优化的最大平移修正
    double max_optimization_rot_deg_ = 60.0; // 单次含新约束优化的最大旋转修正
    int max_iterations_ = 50;
    // 上一次成功优化时的约束数; 失败时截断到该值, 防止假回环永久留在图里.
    size_t last_success_constraints_ = 0;
    // 回环约束"自洽性"守卫: 优化后残差还这么大的回环, 说明它和图里其它约束矛盾
    // (典型: 假回环 / ICP 锁到相似结构)。这种约束不能留在图里 —— 它会通过
    // 里程计边把整条轨迹匀着拉歪, 地图就"被回环改得更差"。直接剔除并重解。
    double loop_residual_trans_m_ = 0.40;   // 回环残差(平移)上限 m
    double loop_residual_rot_deg_ = 5.0;    // 回环残差(旋转)上限 deg
    // 轮速相对位姿因子 (相邻关键帧, 3-DoF)
    bool use_wheel_factor_ = false;
    // 2D 位姿的绝对 x/y 先验 (松耦合后端约束)
    bool use_odom2d_prior_ = false;
    double odom2d_sigma_xy_ = 0.30;   // m
    double odom2d_sigma_yaw_ = 0.0;   // rad, 0 = 不加 yaw
    int odom2d_align_num_ = 30;       // 用于一次性对齐的关键帧数
    bool odom2d_align_ok_ = false;
    double odom2d_yaw_ = 0.0;         // 2D 系 -> 世界系 的旋转
    double odom2d_tx_ = 0.0, odom2d_ty_ = 0.0;
    double wheel_sigma_xy_ = 0.49;   // m
    double wheel_sigma_yaw_ = 0.154; // rad
    /// 剔除残差超限的回环约束, 返回剔除数量.
    /// only_new=true 只判定下标 >= first_new 的 (本次新增, 未经验证) 约束;
    /// only_new=false 只判定下标 < first_new 的 (已确立) 约束. 新约束总在尾部.
    size_t dropInconsistentLoops(const std::vector<std::array<double, 3>> & trans,
                                 const std::vector<std::array<double, 4>> & rot,
                                 size_t first_new, bool only_new);
};

} // namespace rosiwit_slam
