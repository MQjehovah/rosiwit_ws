#pragma once
#include "slam_core/pipeline_types.h"

namespace rosiwit_slam {

class ILoopClosure {
public:
    virtual ~ILoopClosure() = default;
    virtual bool init(const std::string& config_path) = 0;
    virtual void addKeyFrame(const KeyFrame& kf) = 0;
    /// 扩展建图: 把旧图关键帧 (位姿已转换到当前会话系) 加入回环库, 用于跨会话闭环.
    /// 这些帧只作为回环候选, 不应出现在 getKeyframes/saveDatabase 的本会话结果里.
    virtual void addPriorKeyFrames(const std::vector<KeyFrame>& /*kfs*/) {}
    virtual bool detect(PoseStamped& relative_pose, double& cov,
                        std::string& matched_kf_id) = 0;
    /// 默认适配只支持单结果的实现，调用方补齐当前帧 ID。
    /// 多结果实现返回空表示已检测且无匹配，不能再调用 detect 重跑。
    virtual std::vector<Constraint> detectConstraints(bool& any) {
        Constraint c;
        any = detect(c.relative_pose, c.cov, c.from_kf);
        return any ? std::vector<Constraint>{c} : std::vector<Constraint>{};
    }
    /// 建图结束前的批量回环精化: 所有时隔足够的邻近关键帧两两匹配, 鲁棒位姿图剔除不自洽的回环,
    /// 返回自洽的回环约束 (调用方交后端做最后一次优化). 默认不支持 (返回空).
    virtual std::vector<Constraint> detectConstraintsBatch() { return {}; }
    virtual bool saveDatabase(const std::string& path) { (void)path; return false; }

    // 导出全部关键帧 (按添加顺序, 含描述子生成失败的帧), 供地图格式导出等用途
    virtual bool getKeyframes(std::vector<KeyFrame>& out) { (void)out; return false; }
    /// 后端优化后的位姿回写。后端只把修正结果交给 map_manager 重建点云; 而导出 xzmap
    /// 用的是 loop closure 里的关键帧位姿 (入队时的原始前端位姿)。不回写就会出现
    /// "map.pcd 是修正后的, 而 xzmap 里是回环前的漂移位姿", 重新载入后底图对不上。
    virtual void updatePoses(const std::vector<PoseStamped>& /*corrected*/) {}
};

} // namespace rosiwit_slam
