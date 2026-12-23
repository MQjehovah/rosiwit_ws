#pragma once
#include "slam_core/pipeline_types.h"

namespace rosiwit_slam {

class IBackend {
public:
    virtual ~IBackend() = default;
    virtual bool init(const std::string& config_path) = 0;
    virtual void addKeyFrame(const KeyFrame& kf) = 0;
    /// 扩展建图: 旧图关键帧作为固定锚点加入后端 (不参与里程计链, 只供跨会话回环约束使用)
    virtual void addPriorPose(const std::string& /*id*/, const PoseStamped& /*pose*/) {}
    virtual void addConstraints(const std::vector<Constraint>& constraints) = 0;
    virtual bool optimize() = 0;
    /// 建图结束时的最后一次优化 (批量回环精化的结果): 与 optimize() 相同, 但不做 "单次修正幅度"
    /// 事务检查 —— 自洽性已由批量求解按残差把关, 而整条轨迹一起精化时早期关键帧的位移本来就可能很大.
    virtual bool optimizeFinal() { return optimize(); }
    virtual bool getUpdatedPoses(std::vector<PoseStamped>& poses) = 0;
    /// 按 keyframe id 查询后端当前位姿. 回环队列可能落后于主后端队列,
    /// 这时回环线程应直接使用后端已有(可能已修正)的位姿, 而不是再按 anchor 重建.
    virtual bool getPoseById(const std::string& /*id*/, PoseStamped& /*pose*/) { return false; }
    /// 撤销最近一次成功 optimize() 的结果 (位姿 + 约束), 回到优化前状态. 地图管理器拒绝
    /// 该次修正时调用, 保证后端/地图/回环库在同一坐标系. 默认不支持 (返回 false).
    virtual bool rollbackLastOptimize() { return false; }
    /// 轮速因子开启时需要周期性优化 (默认 false: 由回环触发即可)
    virtual bool wantsPeriodicOptimize() const { return false; }
};

} // namespace rosiwit_slam
