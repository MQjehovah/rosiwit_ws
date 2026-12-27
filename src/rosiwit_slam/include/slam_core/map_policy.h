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
    // 2026-12-02: 非桥接态写图只保留**一个**覆盖率下限, 与 monitor.lost_fitness 解耦
    // (否则调丢定位阈值会连带卡死写图)。比较对象是 res.fitness_all —— 分母是
    // 动态滤除前的可见点, 天然吸收掉原来 anchor_min_ratio 的作用。
    double write_min_fitness = 0.60;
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

    /// 写图门的 4 组输入 (2026-12-02 精简: 原来 7 个布尔, 其中覆盖率判了三遍):
    ///   mode_ok      LOCALIZED && 目标不是自证子图 && !shadow && 走廊可写
    ///   quality_ok   本帧被接受 (含 Mahalanobis 新息检验) && 连续帧 && 位姿稳定(corr/rmse)
    ///   evidence_ok  内点 >= 下限 && w_support >= 下限 (insert_gate::anchorOk)
    ///   coverage     诚实覆盖率 (res.fitness_all; 动态滤除前的可见点为分母)
    bool canWriteFrame(bool mode_ok, bool quality_ok, bool evidence_ok,
                       double coverage) const {
        return mode_ok && quality_ok && evidence_ok && coverage >= c.write_min_fitness;
    }

    /// 大变化区的新写门 (2026-12-27, P4; 任务书 5.2: 独立分支, 原写门保持原义)。桥接期间的帧只有
    /// 四项都满足才放行:
    ///   forbidden_clear  原有禁写条件 (失锁、切图、假锁、乘梯、走廊退化、回滚窗口未结束、shadow) 均未触发
    ///   stable_verified  独立稳定结构验证通过 (冻结的可信点、固定采样、次峰差; 不是联合目标的分数)
    ///   budget_ok        误差预算未超限
    ///   quality_ok       本帧被接受 && 连续帧 && 位姿稳定
    /// 由独立的开关控制, 默认关; 参数未标定时保持关闭。
    bool canWriteVerifiedFrame(bool forbidden_clear, bool stable_verified, bool budget_ok, bool quality_ok) const {
        return forbidden_clear && stable_verified && budget_ok && quality_ok;
    }

    /// 本帧写图门槛: 开图态只用一个覆盖率下限 (write_min_fitness),
    /// 桥接态用 write_fitness_bridging (子图刚建立时对先验天然只有 0.4~0.5)
    double writeBar(bool on_submap) const {
        return on_submap ? c.write_bar_bridging : c.write_min_fitness;
    }

    /// "锚回底图"的结算判据: 桥接态下本帧 fitness 是**联合目标**的支撑度, 不代表底图锚定,
    /// 所以优先用后台底图探测值 fitness_base; 没有探测值时才退回"非桥接 + 联合 fitness"。
    bool baseAnchored(bool localized, bool corridor_ok, bool on_submap,
                      double fitness_base, double fitness_joint) const {
        if (!localized || !corridor_ok) return false;
        if (fitness_base >= 0.0) return fitness_base >= c.credible_fitness;
        return !on_submap && fitness_joint >= c.credible_fitness;
    }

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
        if (c.write_min_fitness > 1.0 || c.write_min_fitness < 0.0)
            bad.emplace_back("write_min_fitness 应在 [0,1]: 写图覆盖率下限");
        if (c.settle_anchor_s > 0.0 && !c.session_map_enabled)
            bad.emplace_back("settle_anchor_s > 0 但 session_map.enabled=false: 没有子图可结算");
        if (c.max_rmse > 0.0 && c.max_rmse > 1.0)
            bad.emplace_back("max_rmse > 1.0 m: 基本等于不设限, 检查单位(应为 m)");
        return bad;
    }
};

}  // namespace rosiwit_slam
