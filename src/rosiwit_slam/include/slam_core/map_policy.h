// include/slam_core/map_policy.h
// 地图写入策略 (2026-12-01): 把"这一帧要不要进地图 / 要不要开子图 / 要不要结算"
// 的判据从 onLidar 里四散的 && 长串收成**一处具名判定**。
//
// 为什么: 现场调参失败的典型形态是"我改了一个阈值, 但它被另一个布尔量吃掉",
// 因为同一条链在三个地方各写了一遍 (开图、写关键帧、锚定结算)。判据一旦有名字,
// 排查时就能直接问"policy 认为现在能写吗", 而不是读 800 行 if。
//
// 设计约定:
//   - 这里**只放判定, 不放状态**。输入是当前帧的观测量和配置值, 输出是布尔/阈值。
//   - 阈值只从这里来; 调用方不再出现裸数字。
//   - validate() 只报"逻辑自相矛盾", 不做值域裁剪 —— 现场阈值要能自由调。
#pragma once
#include <string>
#include <vector>

namespace rosiwit_slam {

/// 阈值快照 (由配置一次装配; 单位与 yaml 一致)
struct MapPolicyCfg {
    // monitor 状态机 (必须 lost < degraded < credible, 否则状态机区间为空)
    double credible_fitness = 0.75;
    double degraded_fitness = 0.70;
    double lost_fitness = 0.50;
    // 写图门槛
    double write_bar_bridging = 0.35;   // 桥接态写子图的最小 fitness
    double max_rmse = 0.06;             // 单帧写入的残差上限 (<=0 = 不限)
    double pose_corr_m = 0.10;          // 位姿稳定: 平移修正上限 (m)
    double pose_corr_deg = 1.0;         // 位姿稳定: 旋转修正上限 (deg)
    // 行为开关
    bool   monitor_enabled = true;      // monitor.enabled=false 时不看 fitness 阈值
    bool   maintainer_shadow = false;   // 影子模式: 只统计不写
    bool   corridor_block_write = true; // 走廊内禁止写图
    // 子图
    bool   session_map_enabled = true;
    double settle_anchor_s = 0.0;       // 0 = 关闭锚定结算
};

struct MapPolicy {
    MapPolicyCfg c;

    /// 是否处于"可信跟踪": 状态机 LOCALIZED 且本帧 fitness 达可信线
    /// monitor.enabled=false 时跳过 fitness 阈值 (只看状态机)
    bool tracking(bool localized, double fitness) const {
        if (!localized) return false;
        return !c.monitor_enabled || fitness >= c.credible_fitness;
    }

    /// 写图用的"锚定在底图上"判据 (2026-11-25 T4):
    /// 开图态 + 目标里没有子图 (不自证) + fitness 达可信线。
    /// 注意与 baseAnchored() 的区别: 这里**不**用后台探测值 (写图要用本帧
    /// 真实匹配度), 而结算用后台探测 (避开子图自证)。两个判据不能互换。
    bool writeAnchored(bool localized, bool on_submap, bool joint_cached, double fitness) const {
        if (!localized || on_submap || joint_cached) return false;
        return fitness >= c.credible_fitness;
    }

    /// 本帧写图门槛: 开图态用 lost_fitness (底图支撑是唯一依据),
    /// 桥接态用 write_fitness_bridging (子图刚建立时对先验天然只有 0.4~0.5)
    double writeBar(bool on_submap) const {
        return on_submap ? c.write_bar_bridging : c.lost_fitness;
    }

    /// 位姿是否足够稳 (修正量小 + 残差合理): 抖动的位姿写进图就是"糊边"
    bool poseStable(double corr_m, double corr_deg, double rmse) const {
        if (c.pose_corr_m > 0.0 && corr_m > c.pose_corr_m) return false;
        if (c.pose_corr_deg > 0.0 && corr_deg > c.pose_corr_deg) return false;
        if (c.max_rmse > 0.0 && rmse >= 0.0 && rmse > c.max_rmse) return false;
        return true;
    }

    /// 走廊内是否允许写图
    bool corridorWriteOk(bool in_corridor) const {
        return !(c.corridor_block_write && in_corridor);
    }

    /// "锚回底图": 桥接态下本帧 fitness 是**联合目标**的支撑度, 不代表底图锚定,
    /// 所以优先用后台底图探测值 fitness_base; 没有探测值时才退回"非桥接 + 联合 fitness"。
    bool baseAnchored(bool localized, bool corridor_ok, bool on_submap,
                      double fitness_base, double fitness_joint) const {
        if (!localized || !corridor_ok) return false;
        if (fitness_base >= 0.0) return fitness_base >= c.credible_fitness;
        return !on_submap && fitness_joint >= c.credible_fitness;
    }

    /// 每帧写**全局地图**的完整门 (Localized 任务是否投递)。
    /// 顺序与原 onLidar 里的 && 串一致, 只是有了名字。
    /// 桥接态 (子图自建图) 不走这条: 那时候写的是关键帧, 见 canWriteKeyframe()。
    bool canWriteFrame(bool localized, bool on_submap, bool joint_cached, bool accepted,
                       bool converged, double fitness, double corr_m, double corr_deg,
                       double rmse, int coast_count, bool in_corridor) const {
        if (c.maintainer_shadow) return false;
        if (!writeAnchored(localized, on_submap, joint_cached, fitness)) return false;
        if (!accepted || !converged) return false;
        if (coast_count != 0) return false;              // 外推帧不写
        if (!corridorWriteOk(in_corridor)) return false;
        return poseStable(corr_m, corr_deg, rmse);
    }

    /// 子图关键帧是否写入 (桥接期自建图): 门槛更松, 但仍要求位姿稳 + 走廊可写
    bool canWriteKeyframe(bool accepted, bool converged, double fitness, double corr_m,
                          double corr_deg, bool in_corridor) const {
        if (!accepted || !converged) return false;
        if (!corridorWriteOk(in_corridor)) return false;
        if (fitness < c.write_bar_bridging) return false;
        return poseStable(corr_m, corr_deg, -1.0);   // 子图不看 rmse
    }

    /// 何时把子图证据结算进底图: 锚定够久 + 有 ≥2 个关键帧
    bool shouldSettleAnchored(bool anchored, double anchored_for_s, size_t n_kf) const {
        if (c.settle_anchor_s <= 0.0) return false;
        if (!anchored || n_kf <= 1) return false;
        return anchored_for_s >= c.settle_anchor_s;
    }

    /// 逻辑自检: 返回自相矛盾的项 (空 = 配置可用)。
    /// 只查"区间为空/门槛必然不可达"这类硬冲突, 不查数值偏好。
    std::vector<std::string> validate() const {
        std::vector<std::string> bad;
        if (!(c.lost_fitness < c.degraded_fitness))
            bad.emplace_back("lost_fitness >= degraded_fitness: 降级区间为空");
        if (!(c.degraded_fitness < c.credible_fitness))
            bad.emplace_back("degraded_fitness >= credible_fitness: 可信区间为空");
        if (c.write_bar_bridging > c.credible_fitness)
            bad.emplace_back("write_fitness_bridging > credible_fitness: 桥接态永远写不进去");
        if (c.settle_anchor_s > 0.0 && !c.session_map_enabled)
            bad.emplace_back("settle_anchor_s > 0 但 session_map.enabled=false: 没有子图可结算");
        if (c.max_rmse > 0.0 && c.max_rmse > 1.0)
            bad.emplace_back("max_rmse > 1.0 m: 基本等于不设限, 检查单位(应为 m)");
        return bad;
    }
};

}  // namespace rosiwit_slam
