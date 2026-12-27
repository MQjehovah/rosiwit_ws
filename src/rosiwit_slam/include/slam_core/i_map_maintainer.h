// include/slam_core/i_map_maintainer.h
#pragma once
#include <string>
#include <vector>
#include <cstdint>
#include <cstddef>
#include <cmath>
#include <memory>
#include <unordered_set>
#include "slam_core/localization_stage_types.h"
#include "slam_core/map_model.h"
#include "slam_core/map_version.h"
#include "algorithms/localization/maintainer/observation_ledger.h"
#include "algorithms/localization/maintainer/change_learning.h"

#include <functional>

namespace rosiwit_slam {

/// 一个表面的匹配资格变了 (任务书第 6 节: 升降级必须双向传播; 2026-12-27, P3)。
/// 维护器在写线程提交之后发布 (不持模型锁), 跟踪线程在帧边界取走: matchable 为真是升格 (把点加进
/// provider), 为假是降格 (从 provider 和 store 里删掉)。map_generation 不符的通知属于旧图, 丢弃。
struct EligibilityChange {
    uint64_t map_generation = 0;
    int64_t voxel = 0;
    uint32_t surface = 0;                 // 表面代号
    Eigen::Vector3d point = Eigen::Vector3d::Zero();   // 代表点 (世界系)
    float w = 0.0f;
    bool matchable = false;
    Eigen::Vector3f normal = Eigen::Vector3f::Zero();
};

/// 地图维护阶段 (第6阶段): 长期运行时吸收环境变化.
/// 采用"非破坏性叠加": 原始地图保持冻结, 检测到的变化以叠加层(overlay)形式累积;
/// 配准目标 = 原局部地图 + overlay, 从而原图文件与索引永不被改写.
///
/// ★2026-11-30 统一地图模型: 底图以 MapModel (points + 下标对齐 meta) 形式持有,
///   w 走 meta[i].w, intensity 只表示反射率 —— 不再"intensity 兼职 w"。
class IMapMaintainer {
public:
    using DeadSet = std::unordered_set<int64_t>;   // 判死体素集 (w 降到 0)
    virtual ~IMapMaintainer() = default;

    virtual std::string name() const = 0;

    /// 判死体素集的写时复制快照 (不变内容, 任何线程可读)。fitness_base 后台探测用它
    /// 过滤底图点, 避免在后台任务里访问维护器对象。
    virtual std::shared_ptr<const DeadSet> deadBaseSnapshot() const { return nullptr; }

    /// 判死体素的边长 (m); 0 = 未启用
    virtual double voxelSize() const { return 0.0; }

    /// 判死体素 key (与实现内部编码一致, 21 bit/轴)
    static int64_t voxelKeyOf(int cx, int cy, int cz) {
        const int64_t ox = static_cast<int64_t>(cx) & 0x1FFFFF;
        const int64_t oy = static_cast<int64_t>(cy) & 0x1FFFFF;
        const int64_t oz = static_cast<int64_t>(cz) & 0x1FFFFF;
        return (ox << 42) | (oy << 21) | oz;
    }

    /// 剔除判死体素的点, 并**按同一 index 同步剔除并行权重** w —— 点云与 w 必须
    /// 成对移动, 否则 w 与点错位 (2026-12-02 w 唯一真源)。
    static void filterDeadBaseWithW(const DeadSet& snap, CloudType::Ptr& cloud,
                                    std::vector<float>& w, double voxel) {
        if (!cloud || cloud->empty() || snap.empty() || voxel <= 0.0) return;
        if (w.size() != cloud->size()) { w.clear(); return; }   // 对不上: 宁可不给 w
        CloudType::Ptr kept(new CloudType());
        std::vector<float> kept_w;
        kept->reserve(cloud->size());
        kept_w.reserve(w.size());
        for (size_t i = 0; i < cloud->size(); ++i) {
            const auto& p = cloud->points[i];
            const int64_t vk = voxelKeyOf(static_cast<int>(std::floor(p.x / voxel)),
                                          static_cast<int>(std::floor(p.y / voxel)),
                                          static_cast<int>(std::floor(p.z / voxel)));
            if (snap.count(vk)) continue;
            kept->push_back(p);
            kept_w.push_back(w[i]);
        }
        cloud = kept;
        w.swap(kept_w);
    }

    /// 按"点所在体素"批量把账本 w 写进 w (与 cloud 同 index)。
    /// 用于任意分辨率的配准目标 (关键帧原始点云): 几何分辨率与 w 体素解耦,
    /// w 仍由账本按体素裁决。默认实现: 视为已确认 (类默认 128/255)。
    virtual void annotateCloudWithW(const CloudType& cloud, std::vector<float>& w) const {
        w.assign(cloud.points.size(), map_evidence::kDefaultBaseW);
    }

    /// 动态体素快照 (写时复制): 只看叠加层里"连续被 free 证据穿过"的体素,
    /// 供匹配前剔除人/叉车等移动物。空/未启用时返回 nullptr。
    /// 与 deadBase 的区别: dead 是"结构消失"(从目标里删), dynamic 是"本来就不该进图"。
    struct DynamicVoxelSnapshot {
        double voxel = 0.3;
        std::shared_ptr<const std::unordered_set<int64_t>> keys;
    };
    virtual std::shared_ptr<const DynamicVoxelSnapshot> dynamicVoxelsSnapshot() const {
        return nullptr;
    }

    virtual bool init(const std::string& /*config_path*/) { return true; }
    virtual void configure(const MaintainerConfig& /*cfg*/) {}

    /// 载入原始地图(冻结) 与可选关键帧。
    /// base 是**共享**的 MapModel: 维护器把新提交的结构 append 进同一个模型
    /// (points 与 meta 一起长), 所以调用方看到的点云与 w 始终一致。
    virtual void setBaseMap(const std::string& /*map_path*/, const MapModelPtr& /*base*/) {}
    virtual void setKeyframes(const std::vector<LocalKeyframe>& /*keyframes*/) {}

    /// 每帧定位完成后调用.
    /// @param pose_confident 本帧位姿是否可信(由配准采纳判据决定); false(过桥外推)时
    ///        不写入/不雕刻, 避免把变化写到漂移位姿上而污染地图.
    virtual void onLocalized(const PoseStamped& /*pose*/, const CloudType::Ptr& /*scan_body*/,
                             const MatchResult& /*match*/, bool /*pose_confident*/) {}

    // ---- 证据链 (2026-12-27, 任务书 4.2): 带观测身份的唯一入口 ----
    /// @param pose 这一帧的输出位姿 (scan_body 与 rays 都在它的车体系里)
    /// @param obs 采集时定下的身份、计票单位与准入结论 (不受信的观测不写)
    /// @param rays 写图用的射线; 为空时只支持命中, 不出自由证据
    /// @param match 仅诊断用, 可空
    /// 返回台账的结论: 只有 Accepted 表示这一帧被处理了。
    virtual obs_ledger::SubmitResult submitObservation(
        const PoseStamped& /*pose*/, const obs_ledger::ObservationRef& /*obs*/,
        const CloudType::Ptr& /*scan_body*/, const std::shared_ptr<const BeamRays>& /*rays*/,
        const MatchResult* /*match*/) {
        return obs_ledger::SubmitResult::VoidUntrusted;
    }
    /// 装图之后: 观测身份里的地图代号与会话号。换图后旧代号的观测都是过期的。
    virtual void setObservationScope(uint64_t /*map_generation*/, uint32_t /*session_id*/) {}
    /// 队列丢弃了带着这个身份的任务 (任意线程)。
    virtual void noteDropped(const obs_ledger::ObservationId& /*id*/) {}
    /// 带单位的回执（流水线的队列丢弃回调用这个）：实现方据此把这个计票单位标成证据不完整。
    virtual void noteDropped(const obs_ledger::ObservationRef& obs) { noteDropped(obs.id); }

    /// 返回位姿附近(半径内)的 overlay 点云(世界系), 用于叠加到配准目标
    virtual CloudType::Ptr getOverlay(const PoseStamped& /*pose*/) { return nullptr; }

    /// 返回全部 overlay 点云(世界系), 供刷新全局重定位器 (lifelong)
    virtual CloudType::Ptr snapshotOverlay() { return nullptr; }
    /// 重定位器的环境点云 (2026-12-27): 叠加层里活着、且没有退出匹配资格的点。默认等同 snapshotOverlay。
    virtual CloudType::Ptr snapshotRelocEnvironment() { return snapshotOverlay(); }
    /// Detached working-map geometry for the background relocalizer. Null = no ledger.
    virtual CloudType::Ptr snapshotMatchable() const { return {}; }

    /// 同 snapshotOverlay, 但 w 走**旁路数组**而不是 intensity (intensity 只留反射率)。
    /// 调试与诊断用。保存不走它: 见 snapshotOverlayMeta。
    virtual void snapshotOverlayWeighted(CloudType::Ptr& out, std::vector<float>& w) {
        out.reset();
        w.clear();
    }

    /// 保存用的交接 (2026-12-26, 任务书 3.2): 叠加层点 + 与之间下标对齐的**完整** meta (w、flags、v),
    /// 在同一次账本快照里取出。保存路径只认它, 不再只拿 w 再重建标志 (那样会丢掉 V 与状态)。
    /// 默认实现退化为只有 w。
    virtual void snapshotOverlayMeta(CloudType::Ptr& out, std::vector<VoxelMeta>& meta) {
        std::vector<float> w;
        snapshotOverlayWeighted(out, w);
        meta.assign(w.size(), VoxelMeta{});
        for (std::size_t i = 0; i < w.size(); ++i) meta[i].w = w[i];
    }

    /// 工作图点集版本号: 任何点**写入工作图** (提交, 含未确认的) / 删除 / 载入时自增。
    /// 2026-12-02 起它不再兼任目标缓存的失效判据 (提交的新点要确认后才进目标, 拿它判
    /// 会让每次未确认的提交都触发一次后台重建) —— 目标缓存请用 targetRevision()。
    virtual uint64_t revision() const { return 0; }
    /// 匹配目标内容版本号: 目标里**可能出现**的点集变了才自增 (载入 / 覆盖层重置 /
    /// 点升格进目标 / 已在目标里的点判死)。配准目标缓存用它判断失效 ——
    /// 静态环境下目标不增长, 目标(降采样+KD树)可跨帧复用, 不必每帧重建
    /// (实测每帧重建把位姿输出拖到 10Hz, 雷达是 15.8Hz)。
    /// 默认 = revision() (老实现方: 写入即进目标)。
    virtual uint64_t targetRevision() const { return revision(); }
    /// 落盘版本号: **只给落盘触发用**, 别拿去判目标缓存失效。
    /// 语义 = "自上次落盘以来有没有值得持久化的变化", 包含 w 的变化
    /// (hit 投票 / free 衰减 / 判死 / 载入), 而 revision() 只反映增删点。
    /// 2026-12-01: 落盘原来只看 revision(), 纯 w 更新永远不会落盘 (AO7 实测
    /// 跑 21h、map.overlay.pcd 停在 11-26)。
    virtual uint64_t saveRevision() const { return 0; }

    /// 统一版本号 (2026-12-01): 语义化三件套, 见 slam_core/map_version.h。
    /// 默认实现由 revision()/saveRevision() 组合, 老的实现方不用改;
    /// 新代码只读 version(), 不再各自决定"哪个计数器代表变化"。
    virtual MapVersion version() const {
        MapVersion v;
        v.geo = revision();
        v.weight = saveRevision();
        return v;
    }

    /// 诊断: 最近一帧参与"新结构候选"计票的体素数 / 本帧实际沉淀的体素数
    virtual size_t lastNovelVotes() const { return 0; }
    virtual size_t lastNovelCommitted() const { return 0; }

    /// 取出并清空"自上次调用以来新增"的 overlay 点 (供存储底座增量插入)
    virtual void popOverlayDelta(CloudType::Ptr& out) { out.reset(); }

    /// 持久化/载入 overlay (原图不变)
    virtual bool save(const std::string& /*path*/) { return false; }
    virtual bool load(const std::string& /*path*/) { return false; }

    // ---- 统一工作图 (Phase A): 底图也进同一套 w 账本 ----
    /// 载入的底图是否已带 w (工作图文件): 是则账本从 meta[i].w 播种,
    /// 否则(原图 map.pcd) 全部按 base_voxel_w 播种。
    /// 必须在 setBaseMap 之前调用。
    virtual void setBaseEmbeddedWeights(bool /*on*/) {}
    /// 底图是否已是"工作图"(带 w, overlay 已烘焙进去): 跟踪线程用它决定
    /// 是否还需要单独叠加 overlay (拿主锁). 非 overlay 实现返回 false.
    virtual bool baseEmbedded() const { return false; }

    /// 把账本的 w 写进模型 meta 并标出要丢弃的点 (整模型一次完成: 分片标注 + 压缩)。
    /// 需要账本 —— 只在账本的写者线程 (跟踪线程 / 换图线程) 上调用。
    virtual void annotateBaseWeights(MapModel& model) const {
        annotateBaseWeightsRange(model, 0, model.size());
        compactAnnotated(model);
    }
    /// 分片标注: 对 [begin, end) 逐点写 meta[i].w; w<=0 / 非有限点打 VoxelMeta::kDrop。
    /// **不压缩、不改点数** —— 调用方可以在自己的时间预算内分多次调用
    /// (每片的持锁范围就是这一片), 最后再 compactAnnotated()。
    /// 线程安全: 段内持锁。
    virtual void annotateBaseWeightsRange(MapModel& /*model*/, size_t /*begin*/,
                                          size_t /*end*/) const {}
    /// 压缩: 去掉带 kDrop 标记的点 (原地, 写指针恒不超过读指针, meta 同步移动)。
    /// 不需要账本, 不持锁 —— 可以放在后台线程 / 任意时刻做。
    static void compactAnnotated(MapModel& model) {
        if (!model.points) return;
        auto& pts = model.points->points;
        auto& meta = model.meta;
        const size_t n = std::min(pts.size(), meta.size());
        size_t keep = 0;
        for (size_t i = 0; i < n; ++i) {
            if (meta[i].flags & VoxelMeta::kDrop) continue;
            if (keep != i) {
                pts[keep] = pts[i];
                meta[keep] = meta[i];
            }
            ++keep;
        }
        pts.resize(keep);
        meta.resize(keep);
        model.points->width = static_cast<uint32_t>(keep);
        model.points->height = 1;
    }
    /// 剔除 w 已降到 0 的底图点 (匹配目标用); 无死亡体素时原样返回。
    virtual CloudType::Ptr filterDeadBase(const CloudType::Ptr& cloud) const { return cloud; }
    /// 稳定的工作图模型快照 (深拷贝, 账本锁内完成)。addPoint 会把新提交的结构
    /// 追加到工作图 (与管道同一个 MapModel), 落盘/调试导出直接读它会与地图更新线程
    /// 的 push 并发 (2026-11-28 实车 SIGSEGV: 行驶中 map save 的 voxelDownsample 撞上 append)。
    /// 需要在后台线程使用底图的地方都走这个快照。
    virtual MapModelPtr snapshotBaseModel() const { return MapModelPtr(); }
    /// 与版本号一起冻结有效代表点。没有实现原子快照的维护器不允许发布工作图。
    virtual MapModelPtr snapshotForSave(MapVersion&) const { return {}; }
    /// 快照 + 体素降采样**一趟完成** (2026-11-30): 调试整图发布专用。
    /// 先拷贝再降采样会多占一份整图 (259 万点 = 124 MB), 而这份数据只是给人看的。
    /// leaf<=0 时退回 m_voxel。
    virtual MapModelPtr snapshotBaseModelVoxel(float /*leaf*/) const { return snapshotBaseModel(); }
    /// 直接产出"发布用"的点云 (x,y,z,intensity=当前 w), 一趟完成、只分配输出缓冲。
    /// 调试整图发布专用: 不拷贝整图、不动 model 的 intensity、不产生中间 CloudType。
    /// out 会被 clear; 调用方可复用同一个 buffer (避免每 60s 重新分配 40MB)。
    virtual bool buildWeightedXI(pcl::PointCloud<pcl::PointXYZI>& /*out*/, float /*leaf*/) const {
        return false;
    }
    /// 内存归因 (诊断, 2026-11-30): 账本/索引的条目数与估算占用 (JSON 片段, 不带外层花括号)。
    /// 读方在 1Hz 诊断线程上, 只做 size() 级别的读取, 持锁时间可忽略。
    virtual std::string memStatsJson() const { return "{}"; }
    /// 回收已删除体素的点 (落盘时刻调用一次, 批量压缩)。
    virtual void reclaim() {}
    // ---- 资格的升降 (任务书第 6 节; 2026-12-27, P3) ----
    /// 取走自上次以来发布的资格变化 (任意线程; 实现方自己加小锁, 不拿模型锁)。没有维护器时返回 false。
    virtual bool popEligibilityChanges(std::vector<EligibilityChange>& out) { out.clear(); return false; }
    /// 取走自上次以来退出匹配资格的代表点 (给 store 删)。
    virtual void popOverlayErase(CloudType::Ptr& out) { out.reset(); }
    /// 剔除不可匹配的点 (判死、跌破门限、apply 下被隔离的易变点)。按体素键快照, 读方不拿模型锁。
    virtual CloudType::Ptr filterUnmatchable(const CloudType::Ptr& cloud) const { return cloud; }
    /// 判死 ∪ 退出匹配 的体素键快照 (写时复制); 没有维护器时为空。
    virtual std::shared_ptr<const DeadSet> unmatchableSnapshot() const { return nullptr; }
    /// 给目标写 w 和旁算通道 (q = W·(1−V)², anchor = 1 学习锚候选), 并原地删掉不可匹配的点。
    /// 返回 false = 没有维护器或没有通道 (调用方把 w 清空)。
    virtual bool keepMatchable(CloudType::Ptr& cloud, std::vector<float>& w, std::vector<float>& q,
                               std::vector<uint8_t>& anchor) const {
        (void)cloud;
        w.clear();
        q.clear();
        anchor.clear();
        return false;
    }
    /// 变化学习的三档模式 (任务书 5.2)。切换时作废旁算结果。
    virtual void setVolatilityMode(change_learning::Mode /*mode*/) {}
    virtual change_learning::Learner::Stats volatilityStats() const { return change_learning::Learner::Stats{}; }
    /// 诊断: 打开的访问数、已关闭的访问数、丢弃的访问数 (缓存)。
    virtual void visitCounts(uint32_t* /*open*/, uint32_t* /*closed*/, uint32_t* /*dropped*/) const {}
    /// 跟踪中断 (失锁后恢复、回滚): 打开的访问全部丢弃, 不当作空闲。
    virtual void noteTrackingInterrupted() {}
    /// 指定体素的逐项追踪 (任务书 7.3; 回放工具): 世界坐标, 实现方按自己的体素编码。空 = 关 (默认)。
    virtual void setTraceVoxels(const std::vector<Eigen::Vector3d>& /*world*/) {}
    /// 追踪输出的 sink (测试用); 空 = 标准输出。
    virtual void setTraceSink(std::function<void(const std::string&)> /*sink*/) {}
    /// 兼容空操作。无采集身份的世界系拼接云不能授权长期更新。
    virtual void mergeChunk(const PoseStamped& /*pose*/, const CloudType::Ptr& /*world*/) {}

    /// A 阶段(影子): 最近一次"位姿可信"帧的扫描点里, 落在 overlay 体素上的点中
    /// w >= maintainer.persistency_anchor 的占比 (0~1)。只统计, 不参与决策。
    /// @param anchor_age 出参: 命中锚点体素中"最久未再观测"的帧龄; 无锚点则 0
    /// @param session_map_pts 出参: 参与统计的点数 (落在 overlay 体素上的扫描点)
    /// @return 占比; 无变化结构可见时返回 -1 (调用方记 n/a)
    virtual double persistencyCoverage(const PoseStamped& /*pose*/,
                                 int* /*anchor_age*/ = nullptr,
                                 size_t* /*session_map_pts*/ = nullptr) const { return -1.0; }
    /// 同上, 但是**账本自己在最近一次写入后算好的缓存值**: 不拿账本的锁, 任何线程都可以调
    /// (定位线程的 1Hz 状态日志用它 —— 账本写入在地图更新线程上, 持锁可达几百 ms)。没有记录时返回 -1。
    virtual double cachedPersistencyCoverage(int* /*anchor_age*/ = nullptr,
                                             size_t* /*session_map_pts*/ = nullptr) const { return -1.0; }
};

} // namespace rosiwit_slam
