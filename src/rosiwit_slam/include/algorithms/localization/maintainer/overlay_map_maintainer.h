// include/algorithms/localization/maintainer/overlay_map_maintainer.h
#pragma once
#include <unordered_map>
#include <array>
#include <functional>
#include <unordered_set>
#include <deque>
#include <cstdint>
#include <vector>
#include <cmath>
#include <mutex>
#include <atomic>
#include <memory>
#include "slam_core/i_map_maintainer.h"
#include "slam_core/map_evidence.h"
#include "slam_core/map_model.h"
#include "algorithms/localization/maintainer/observation_ledger.h"
#include "algorithms/localization/maintainer/change_learning.h"
#include "algorithms/localization/maintainer/ray_surface.h"
#include "algorithms/localization/maintainer/view_voting.h"
#include "algorithms/localization/maintainer/voxel_trace.h"

namespace rosiwit_slam {

/// 非破坏性叠加地图维护:
///   - 原图冻结, 不改写;
///   - 新结构 (离活着的表面 > delta_min、按独立视角重复确认) 提交进工作图 + w 账本;
///   - 提交点达到匹配资格才升格: 资格通知在提交之后发布, 流水线在帧边界把它加进局部地图提供器,
    ///     store 的增量由 Lifelong 任务取走 (2026-12-27; 之前是持有模型锁时调用的 commit sink, 只有升格);
    ///     跌破门限 / 被隔离 / 判死则降格, 同一条通知的反向 —— 在线与重启后的资格一致 (W08);
///   - getOverlay() (调试/导出/重定位库刷新) 返回位姿附近的 overlay, 不再是配准目标来源。
///
/// 证据链 (2026-12-27, 任务书 4.2、4.3; P2):
///   - 唯一入口是 submitObservation: 先过观测台账 (同一扫描只记一次), 不受信的观测不写;
///   - 命中来自扫描端点, 穿透来自写图用的射线 (光束表), 关系统一由 ray_surface 判定;
///     没有射线时只支持命中, 不出自由证据;
///   - 命中在每个计票单位内即时应用 (每单位每个表面只应用最强的一次, 哪怕 0 格也标记
///     "这个单位有命中"); 穿透等单位关闭才应用, 该单位对这个表面有过命中、单位不完整
///     (有观测被丢弃)、或单位是超时关闭的, 都不扣 —— 所以结果不依赖处理顺序 (W07);
///   - 计票单位在采集时生成 (view_voting), 这里只使用; 一个单位对一个表面只有相对上一次
///     计入的单位有足够的基线或视线方向差时才计入 (防止原地来回旋转反复确认同一面);
///   - 候选查询只看账本里活着的表面: 判死的点不再挡住原位重建 (W03)。
/// 公式只在 map_evidence / ray_surface / view_voting 里; 这里只找候选、调模块、把净结果写进账本。
class OverlayMapMaintainer : public IMapMaintainer {
public:
    using DeadSet = std::unordered_set<int64_t>;   // 判死体素集 (底图里 w 降到 0 的体素)
    std::string name() const override { return "overlay"; }
    void configure(const MaintainerConfig& cfg) override {
        std::lock_guard<std::recursive_mutex> lk(m_mu);
        if (cfg.dynamic_enabled != m_cfg.dynamic_enabled || cfg.dynamic_ttl_frames != m_cfg.dynamic_ttl_frames ||
            cfg.dynamic_max_keys != m_cfg.dynamic_max_keys) {
            m_dynamic_dirty = true;
            std::lock_guard<std::mutex> snapshot_lock(m_dynamic_mu);
            m_dynamic_snap.reset();
        }
        m_cfg = cfg;
        // 满票换算成格数只在这里做一次 (0 = 用类默认的一格); 计票时不再碰浮点的配置值。
        m_gain_ticks = m_cfg.persistency_hit_gain > 0 ? map_evidence::gainTicks(m_cfg.persistency_hit_gain) : 1;
        resolveSigmas();
        int k = m_cfg.persistency_unit;
        if (k < 0) k = 0;
        if (k > 3) k = 3;
        m_unit_kind = static_cast<view_voting::VoteUnit>(k);
        m_legacy_view.configure(m_cfg.view_min_trans, m_cfg.view_min_rot_deg);
        m_legacy_clock.configure(m_cfg.persistency_session_hours);
        // 变化学习 (2026-12-27, P3): 三档模式、半衰期与滞回、学习半径。参数非法时模块回落到代码默认。
        change_learning::Mode mode = static_cast<change_learning::Mode>(
            m_cfg.volatility_mode >= 0 && m_cfg.volatility_mode <= 2 ? m_cfg.volatility_mode : 0);
        map_evidence::VParams vp;
        vp.half_life = m_cfg.volatility_half_life;
        vp.enter = m_cfg.volatility_enter;
        vp.exit = m_cfg.volatility_exit;
        if (mode != m_learn.mode()) setVolatilityMode(mode);
        m_learn.configure(mode, vp);
        m_isolate_volatile = (mode == change_learning::Mode::Apply);
        m_visits.configure(m_cfg.volatility_range, m_cfg.view_min_trans);
        {
            std::lock_guard<std::mutex> lk(m_diag_mu);
            m_vol_cache = m_learn.stats();     // 诊断缓存从配置起就是对的, 不必等第一次写入
        }
    }
    void setBaseMap(const std::string& map_path, const MapModelPtr& base) override;

    // ---- 证据链入口 (2026-12-27) ----
    /// 唯一入口 (地图更新线程)。obs 是采集时定下的身份、计票单位与准入结论; rays 是写图用的
    /// 射线 (pose 的车体系), 没有就只支持命中。返回台账的结论: 只有 Accepted 才处理了这一帧。
    obs_ledger::SubmitResult submitObservation(const PoseStamped& pose,
                                               const obs_ledger::ObservationRef& obs,
                                               const CloudType::Ptr& scan_body,
                                               const std::shared_ptr<const BeamRays>& rays,
                                               const MatchResult* match) override {
        std::lock_guard<std::recursive_mutex> lk(m_mu);
        const obs_ledger::SubmitResult r = submitObservationLocked(pose, obs, scan_body, rays, match);
        refreshDiagLocked(pose);      // 写完把诊断缓存/判死快照发布出去 (读方不加主锁)
        return r;
    }
    /// 流水线装图之后告诉维护器当前的地图代号与会话号 (观测身份的前两项)。
    void setObservationScope(uint64_t map_generation, uint32_t session_id) override {
        std::lock_guard<std::recursive_mutex> lk(m_mu);
        m_ledger_gen = map_generation;
        m_ledger_session = session_id;
        m_ledger.reset(map_generation, session_id);
        m_elig_gen.store(map_generation);     // 资格通知属于哪张图
    }
    /// 队列丢弃的回执 (任意线程): 观测记为"已作废-被丢弃", 受信的可以补交一次。
    void noteDropped(const obs_ledger::ObservationId& id) override { m_ledger.noteDropped(id); }
    /// 带单位的回执: 它所在的单位证据不完整 (首尾被丢的观测落在收到的序号区间之外, 只能靠回执记)。
    /// 用自己的小锁, 不拿主锁 (回执来自跟踪线程)。
    void noteDropped(const obs_ledger::ObservationRef& obs) override {
        m_ledger.noteDropped(obs.id);
        markIncomplete(obs.unit);
    }
    /// 生成一个观测引用 (供没有采集端的调用方和测试用): 序号自增, 单位由维护器自己的视角跟踪器
    /// 按这个位姿给出。流水线不走这里 —— 它在采集线程上生成。
    obs_ledger::ObservationRef nextObservation(const PoseStamped& pose, bool trusted);

    /// 兼容入口只有端点，不能从滤波后的点云生成自由空间证据。
    void onLocalized(const PoseStamped& pose, const CloudType::Ptr& scan_body,
                     const MatchResult& match, bool pose_confident) override {
        std::lock_guard<std::recursive_mutex> lk(m_mu);
        if (!scan_body || scan_body->empty()) return;
        const obs_ledger::ObservationRef obs = nextObservation(pose, pose_confident);
        submitObservationLocked(pose, obs, scan_body, nullptr, &match);
        refreshDiagLocked(pose);
    }
    CloudType::Ptr getOverlay(const PoseStamped& pose) override {
        std::lock_guard<std::recursive_mutex> lk(m_mu);
        return getOverlayLocked(pose);
    }
    // ★线程安全 (2026-11-26 实机段错误根因): 之前零锁, 并发读写 unordered_map -> 进入定位瞬间
    //   (overlay_map 首发布) 与账本更新相撞 -> SIGSEGV (exit -11)。所有公开入口统一加递归锁。
    // ★线程模型 (2026-11-27): 写账本 (submitObservation) 只在**地图更新线程** (MapUpdateWorker)
    //   上; IO 发布线程 snapshotOverlay/getOverlay、换图线程 setBaseMap 仍拿主锁 (它们不是实时路径)。
    //   **跟踪线程不再拿主锁**: 它只读下面这些不加锁的视图 —— revision / lastNovel* (原子量),
    //   filterDeadBase (判死体素集的写时复制快照), cachedPersistencyCoverage (每次写入后算好的缓存)。
    CloudType::Ptr snapshotOverlay() override {
        std::lock_guard<std::recursive_mutex> lk(m_mu);
        return snapshotOverlayLocked(false);
    }
    CloudType::Ptr snapshotMatchable() const override;
    /// 只有达到匹配资格的叠加点可以交给全局重定位。
    CloudType::Ptr snapshotRelocEnvironment() override {
        std::lock_guard<std::recursive_mutex> lk(m_mu);
        return snapshotOverlayLocked(true);
    }
    void popOverlayDelta(CloudType::Ptr& out) override {
        std::lock_guard<std::recursive_mutex> lk(m_mu);
        popOverlayDeltaLocked(out);
    }

    /// 最近一次可信帧的扫描点里, 落在账本体素上的点中 w >= cfg.persistency_anchor 的占比。无变化结构可见时返回 -1.
    double persistencyCoverage(const PoseStamped& pose,
                                  int* anchor_age = nullptr,
                                  size_t* session_map_pts = nullptr) const override {
        std::lock_guard<std::recursive_mutex> lk(m_mu);   // 现算: 拿主锁 (测试/外部调用用)
        return persistencyCoverageLocked(pose, anchor_age, session_map_pts);
    }
    double cachedPersistencyCoverage(int* anchor_age = nullptr,
                                      size_t* session_map_pts = nullptr) const override {
        std::lock_guard<std::mutex> lk(m_diag_mu);        // 只保护三个数的拷贝, 从不在写账本时持有
        if (anchor_age) *anchor_age = m_diag.age;
        if (session_map_pts) *session_map_pts = m_diag.pts;
        return m_diag.cov;
    }

    /// 开始一个新会话(任务): w 按 session 计票时, 每个会话最多 +1。
    /// 由 /start_task 调用; 超过 persistency_session_hours 也会自动换。
    void beginPersistencySession();
    /// 诊断/测试: 某点所在体素的权重, 换成格数 (255 格); 不存在返回 -1。不加锁 (与此前一致)。
    int persistencyTicksAt(const Eigen::Vector3d& p) const;
    /// 诊断/测试: 某点所在体素的权重, 0～1 刻度; 不存在返回 false。
    bool persistencyWAt(const Eigen::Vector3d& p, float& w) const;
    /// 批量: 按体素把账本 w 写进 w (与 cloud 同 index); 判死体素写 0。
    void annotateCloudWithW(const CloudType& cloud, std::vector<float>& w) const override;

    /// 诊断: 最近一帧参与"新结构候选"计票的体素数 / 本帧实际沉淀的体素数
    size_t lastNovelVotes() const override { return m_novel_votes.load(); }        // 原子量: 读方不加锁
    size_t lastNovelCommitted() const override { return m_novel_committed.load(); }

    size_t overlaySize() const { return m_overlay_count; }
    /// 工作图体素的 w 账本查询 (目标里剔除已衰减的底图点)。返回快照 (写时复制, 不加主锁)。
    std::shared_ptr<const DeadSet> deadBaseVoxels() const { return deadBaseSnapshot(); }
    double voxelSize() const { return m_voxel; }
    static int64_t voxelKeyOf(int cx, int cy, int cz) { return voxelKey(cx, cy, cz); }
    bool baseEmbedded() const override { return m_base_embedded.load(); }
    void setBaseEmbeddedWeights(bool on) override {
        std::lock_guard<std::recursive_mutex> lk(m_mu);
        m_base_embedded = on;
    }
    void annotateBaseWeightsRange(MapModel& model, size_t begin, size_t end) const override;
    /// 工作图模型快照: m_base_model 会被 addPoint 追加 (与管道同一份), 落盘/导出
    /// 必须拿这份稳定拷贝 (points + meta 一起拷), 否则并发 push 会 segfault (2026-11-28)。
    MapModelPtr snapshotBaseModel() const override;
    MapModelPtr snapshotForSave(MapVersion& version) const override;
    /// 快照 + 体素降采样一趟完成 (调试整图发布用, 省一份整图拷贝)
    MapModelPtr snapshotBaseModelVoxel(float leaf) const override;
    bool buildWeightedXI(pcl::PointCloud<pcl::PointXYZI>& out, float leaf) const override;
    /// overlay 快照 + 旁路 w (intensity 不再兼职 w)
    void snapshotOverlayWeighted(CloudType::Ptr& out, std::vector<float>& w) override;
    /// 保存用: 叠加层点 + 完整 meta (同下标对齐, 同一次账本快照)。snapshotOverlayWeighted 由它导出。
    void snapshotOverlayMeta(CloudType::Ptr& out, std::vector<VoxelMeta>& meta) override;
    CloudType::Ptr filterDeadBase(const CloudType::Ptr& cloud) const override {
        return filterDeadBaseWith(deadBaseSnapshot(), cloud, m_voxel);
    }
    // 快照过滤 (静态: 不碰 this 的任何可变状态)。snap 为空或 cloud 为空时原样返回。
    static CloudType::Ptr filterDeadBaseWith(const std::shared_ptr<const DeadSet>& snap,
                                              const CloudType::Ptr& cloud, double voxel) {
        if (!cloud || !snap || snap->empty() || voxel <= 0.0) return cloud;
        CloudType::Ptr out(new CloudType());
        out->reserve(cloud->size());
        for (const auto& p : cloud->points) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            if (snap->count(voxelKey(static_cast<int>(std::floor(p.x / voxel)),
                                      static_cast<int>(std::floor(p.y / voxel)),
                                      static_cast<int>(std::floor(p.z / voxel))))) continue;
            out->push_back(p);
        }
        return out;
    }
    /// 回收已删除体素的点: 由落盘时刻调用 (1h 一次)。
    void reclaim() override {
        std::lock_guard<std::recursive_mutex> lk(m_mu);
        compactCells();
    }
    // ---- 资格的升降 (任务书第 6 节: 升降级必须双向传播; 2026-12-27, P3) ----
    // 写线程在提交之后把变化放进队列 (发布时不持模型锁, 回调也不在锁里跑), 跟踪线程在帧边界取走。
    // 以前只有升格回调, 而且是在持有模型锁时调用的。
    bool popEligibilityChanges(std::vector<EligibilityChange>& out) override {
        std::lock_guard<std::mutex> lk(m_elig_mu);
        out.clear();
        const uint64_t gen = m_elig_gen.load();
        for (const EligibilityChange& c : m_elig_pending)
            if (c.map_generation == gen) out.push_back(c);     // 旧图的通知丢弃, 不跨图发布
        m_elig_pending.clear();
        return !out.empty();
    }
    void popOverlayErase(CloudType::Ptr& out) override {
        std::lock_guard<std::recursive_mutex> lk(m_mu);
        out = m_pending_erase;
        m_pending_erase.reset();
    }
    std::shared_ptr<const DeadSet> unmatchableSnapshot() const override {
        std::lock_guard<std::mutex> lk(m_dead_mu);
        return m_excl_snap;
    }
    CloudType::Ptr filterUnmatchable(const CloudType::Ptr& cloud) const override {
        return filterDeadBaseWith(unmatchableSnapshot(), cloud, m_voxel);
    }
    bool keepMatchable(CloudType::Ptr& cloud, std::vector<float>& w, std::vector<float>& q,
                       std::vector<uint8_t>& anchor) const override;
    void setVolatilityMode(change_learning::Mode mode) override;
    change_learning::Learner::Stats volatilityStats() const override {
        std::lock_guard<std::mutex> lk(m_diag_mu);        // 每次写入之后缓存的拷贝 (读方不拿主锁)
        return m_vol_cache;
    }
    /// 跟踪中断 (任意线程): 下一个观测到来时打开的访问全部丢弃 (不算空闲), 恢复处所在的块按重启处理。
    void noteTrackingInterrupted() override { m_visit_interrupt.store(true); }
    /// 指定体素的逐项追踪 (任务书 7.3): 按本维护器的体素尺寸编码; 空 = 关。最多 voxel_trace::VoxelTrace::kMaxVoxels 个。
    void setTraceVoxels(const std::vector<Eigen::Vector3d>& world) override;
    void setTraceSink(std::function<void(const std::string&)> sink) override { m_trace.setSink(std::move(sink)); }
    /// 诊断: 打开的访问数、已关闭的访问数、丢弃的访问数 (缓存, 与 volatilityStats 同时刷新)。
    void visitCounts(uint32_t* open, uint32_t* closed, uint32_t* dropped) const override {
        std::lock_guard<std::mutex> lk(m_diag_mu);
        if (open) *open = m_visits_open_cache;
        if (closed) *closed = m_visits_closed_cache;
        if (dropped) *dropped = m_visits_dropped_cache;
    }
    uint64_t revision() const override { return m_revision.load(); }   // 原子量: 工作图点集版本 (读方不加锁)
    uint64_t targetRevision() const override { return m_target_rev.load(); }   // 原子量: 目标缓存判失效在定位线程上
    uint64_t saveRevision() const override { return m_saverev.load(); }  // 原子量: w 版本 (落盘触发用)
    /// 语义化版本 (2026-12-01): geo = 点增删, weight = w 变化, evidence = 投票/衰减累计次数。
    MapVersion version() const override {
        MapVersion v;
        v.geo = m_revision.load();
        v.weight = m_saverev.load();
        v.evidence = m_w_votes.load() + m_w_decays.load();
        return v;
    }
    /// 内存归因 (诊断): 账本/索引的条目数与估算占用 (JSON 片段, 不带外层花括号)
    std::string memStatsJson() const override;
    // ---- 加锁实现 (由上面的公开入口统一加锁) ----
    CloudType::Ptr snapshotOverlayLocked(bool skip_demoted = false);
    void popOverlayDeltaLocked(CloudType::Ptr& out);
    CloudType::Ptr filterDeadBaseLocked(const CloudType::Ptr& cloud) const;
    CloudType::Ptr getOverlayLocked(const PoseStamped& pose);

private:
    static int64_t voxelKey(int cx, int cy, int cz);

    // 嵌套类型的前置声明: 下面的成员声明要用到它们, 定义在后面。
    struct PersistencyVoxel;
    struct CandidateVoxel;
    struct EvSurf;

    // ---- 证据链 ----
    obs_ledger::SubmitResult submitObservationLocked(const PoseStamped& pose,
                                                     const obs_ledger::ObservationRef& obs,
                                                     const CloudType::Ptr& scan_body,
                                                     const std::shared_ptr<const BeamRays>& rays,
                                                     const MatchResult* match);
    /// 本帧一个表面的证据 (取最强)。
    struct EvSurf {
        int64_t vk = 0;
        uint32_t sid = 0;
        int hit = 0;
        bool hit_seen = false;
        int free = 0;
        Eigen::Vector3f origin = Eigen::Vector3f::Zero();   // 最强证据那束光的光心 (世界系)
    };
    void addEvidence(int64_t vk, PersistencyVoxel& v, const ray_surface::Relation& rel, bool is_hit,
                     const Eigen::Vector3f& origin);
    /// 指定体素的逐项追踪 (任务书 7.3): 一次观测开始时记身份并给每个追踪体素拍快照, 结束时每个体素记一行前后;
    /// 证据事件 (HIT / FREE / NEW / 资格翻转 / 判死) 与拒绝原因各记一行。关着时什么都不做。
    struct TraceSnap {
        float w = -1.0f, v = -1.0f;
        uint8_t state = 0xFF;
        bool promoted = false;
        uint32_t sid = 0;
        bool alive = false;
    };
    void traceObservationStart(const obs_ledger::ObservationRef& obs, const Eigen::Vector2d& pose_xy);
    void traceObservationEnd(const obs_ledger::ObservationRef& obs, const Eigen::Vector2d& pose_xy);
    void traceRejected(const obs_ledger::ObservationRef& obs, obs_ledger::SubmitResult res);
    TraceSnap traceSnapOf(int64_t vk) const;
    voxel_trace::VoxelTrace m_trace;
    std::vector<TraceSnap> m_trace_before;
    obs_ledger::ObservationRef m_trace_obs;        // 当前这次观测的身份 (证据事件行用)
    /// 命中: 扫描端点附近 (27 邻域) 的账本体素, 按端点层规则判定。
    void observeEndpoints(const PoseStamped& pose, const CloudType::Ptr& scan_body);
    /// 穿透与遮挡: 可雕刻的射线沿途找账本体素 (按 carve_stride 抽样, 位图预筛), 精确判定。
    void carveBeams(const BeamRays& rays_world);
    /// 命中即时应用 (每单位每表面只应用最强的一次)。
    void applyHits(uint32_t unit);
    /// 这个位置有没有被本帧可雕刻的射线干净地穿过 (取消未确认的新面候选用)。
    bool passedThrough(const Eigen::Vector3f& p) const;
    /// 单位关闭: 把聚合器里这个单位的穿透应用掉 (命中已经应用过)。
    void applyFreeResults(const view_voting::UnitKey& u, bool timed_out, bool complete);
    /// 关闭到期的单位。
    void sealDueUnits(const obs_ledger::ObservationRef& obs);
    /// 这个单位对这个表面算不算新的独立视角 (只用于 view 单位)。
    bool unitIndependent(const PersistencyVoxel& v, const Eigen::Vector3f& origin, uint32_t unit) const;
    /// 光心相对上一次计入时有没有 >= view_min_trans 的基线。
    bool reachedByBaseline(const Eigen::Vector3f& last_origin, const Eigen::Vector3f& origin) const;
    /// 把一次计入记在表面上: 单位、光心, 以及这次是不是用掉了原地旋转的那一次确认。
    void markCounted(PersistencyVoxel& v, const Eigen::Vector3f& origin, uint32_t unit);
    bool candidateIndependent(const CandidateVoxel& c, const Eigen::Vector3f& origin,
                              const Eigen::Vector3f& surface, uint32_t unit) const;
    /// 离 w 最近的活着的代表点 (只看账本), 返回距离 (m) 和它的体素键; 没有返回很大的数。
    double nearestAlive(const Eigen::Vector3d& w, double radius, int64_t* near_vk) const;

    void addPoint(const PointType& point, uint32_t unit, const Eigen::Vector3f& origin);
    void rebuildCells();
    /// 新结构沉淀: 只看几何证据 —— 离活着的表面 > delta_min + 独立视角重复确认 + 最小簇
    void collectNovel(const PoseStamped& pose, const CloudType::Ptr& body, uint32_t unit,
                      const BeamRays* world, bool current);
    void flushBuffer();
    void optimizePoses();   // GTSAM 位姿图平滑缓冲关键帧

    MaintainerConfig m_cfg;
    std::string m_map_path;
    MapModelPtr m_base_model;                   // 工作图模型 (points + meta), 与管道共享
    double m_voxel = 0.3;
    double m_cell = 10.0;
    // 新结构候选: 与 w 用同一套计票单位。votes 够 persist_hits 才 addPoint; 同一单位只算一次。
    struct CandidateVoxel {
        uint32_t paired_sid = 0;
        Eigen::Vector3f first_pos = Eigen::Vector3f::Zero();
        uint32_t votes = 0;       // 已计入的独立单位数
        uint32_t last_unit = 0;   // 上次计入的单位
        long last_frame = 0;      // 上次出现的帧号 (过期清理用)
        bool has_origin = false;
        bool rot_used = false;    // 当前光心位置上的那一次原地旋转确认已经用掉
        Eigen::Vector3f origin = Eigen::Vector3f::Zero();   // 上次计入时的光心
        Eigen::Vector3f pos = Eigen::Vector3f::Zero();      // 最近一次出现的位置 (世界系)
    };
    std::unordered_map<int64_t, CandidateVoxel> m_hits;
    // 体素可信度 w 的账本。只在受信观测上写。
    struct PersistencyVoxel {
        // w 的唯一真源是 MapModel::meta[pi].w (float)。账本只记"哪个点"和计票单位。
        uint32_t pi = 0xFFFFFFFFu;   // 模型点下标 (meta[pi].w)
        uint32_t sid = 0;            // 表面代号: 条目创建时领取; 判死后同体素再现的点是新的表面
        uint32_t last_frame = 0;     // 最近一次有端点落在 r_hit 内的帧号 (诊断/帧龄衰减用)
        uint32_t hit_unit = 0;       // 最近一次有命中的单位 (哪怕 0 格): 这个单位不再扣分
        uint32_t free_unit = 0;      // 最近一次计入穿透的单位
        uint32_t counted_unit = 0;   // 最近一次计入任何证据的单位 (独立视角判据用)
        uint16_t hit_applied = 0;    // hit_unit 内已经应用的最强命中 (格)
        bool     from_base = false;  // 该体素来自底图 (点不在 m_cells, 死亡时进 m_dead_base)
        // 该体素的点现在是否具备匹配资格 (provider 的关键帧点云 / store 里有没有它)。双向: 升格与降格
        // 都经 refreshEligibilityLocked 翻转并发通知 (2026-12-27; 以前单向, 衰减不撤回)。
        bool     promoted = false;
        bool     was_promoted = false;  // 曾经具备匹配资格: 退出后不再交给重定位器 (从未升格的新结构照旧交)
        bool     has_cnt = false;
        bool     rot_used = false;   // 当前光心位置上的那一次原地旋转确认已经用掉
        bool     has_free = false;       // day 0 is a valid unit
        bool     anchor_suspended = false;
        // 证据强度随"观测到本地图点的距离"衰减 -> 每个体素记住自己的代表点 (体素内偏移, 毫米)。
        uint16_t rx = 0, ry = 0, rz = 0;
        Eigen::Vector3f cnt_origin = Eigen::Vector3f::Zero();   // 上次计入时的光心
    };
    std::unordered_map<int64_t, PersistencyVoxel> m_persistency;
    uint32_t m_sid_counter = 0;                 // 表面代号发号器
    /// w 的唯一读口: 真源在模型 meta，账本只持点下标。
    float wOf(const PersistencyVoxel& v) const {
        if (!m_base_model || v.pi >= m_base_model->meta.size()) return 0.0f;
        return m_base_model->meta[v.pi].w;
    }
    // 模型与叠加层保存的是同一份 float 坐标。近似比较会把回收队列中的旧点也当成新点。
    static bool samePointCoords(const PointType& a, const PointType& b) {
        return a.x == b.x && a.y == b.y && a.z == b.z;
    }
    /// 账本条目的代表点是不是这个点 (外来底图的坐标允许有舍入误差)。
    bool sameRepresentative(const PersistencyVoxel& v, const PointType& p) const {
        if (!m_base_model || v.pi >= m_base_model->size()) return true;
        const PointType& r = m_base_model->points->points[v.pi];
        if (!v.from_base) return samePointCoords(r, p);
        return std::fabs(r.x - p.x) < 1e-3f && std::fabs(r.y - p.y) < 1e-3f && std::fabs(r.z - p.z) < 1e-3f;
    }
    /// 叠加层点的 meta (保存用): w 取账本; flags = kNovel, 过了 kStatic 线再加 kStatic; v 取未知
    /// (账本到 P3 变化学习才有 V)。调用方持锁。
    VoxelMeta overlayMetaOf(const PersistencyVoxel& v) const;
    float& wRef(PersistencyVoxel& v) {
        if (!m_base_model || v.pi >= m_base_model->meta.size()) {
            m_w_out_of_range = true;     // 越界不再静默: 诊断里能看到 (2026-12-27)
            return w_dummy_;
        }
        return m_base_model->meta[v.pi].w;
    }
    // 账本的占用位图 (派生索引, 与 m_persistency 同步增删): 每 8^3 体素一块, 512 bit。
    std::unordered_map<int64_t, std::array<uint64_t, 8>> m_occ;
    // 最近一次查过的块 (连续查询几乎都在同一块里)。只读查询 (nearestAlive) 也要用它, 所以是 mutable。
    mutable int64_t m_occ_cache_key = -1;
    mutable const uint64_t* m_occ_cache_words = nullptr;
    void occSet(int vx, int vy, int vz);
    void occClear(int vx, int vy, int vz);
    bool occupied(int vx, int vy, int vz) const;

    // ---- w 证据模型 (ELite 式 5/6, 见 .cpp 顶部说明) ----
    void resolveSigmas();
    /// 资格刷新 (调用方持 m_mu): 这个表面的匹配资格变了就记一笔 —— 升格推 store 增量, 降格推 store 删除增量,
    /// 两种都发布一条资格变化 (提交之后、不持锁地被取走), 并让目标缓存失效。幂等。
    void refreshEligibilityLocked(int64_t vk, PersistencyVoxel& v);
    /// 全部账本条目重算一遍资格 (切换 volatility_mode 之后)。
    void refreshAllEligibilityLocked();
    /// 代表点 (世界系) 的读写: 体素内偏移 (mm)
    void setRep(PersistencyVoxel& v, const Eigen::Vector3d& p, int vx, int vy, int vz) const;
    Eigen::Vector3d repPoint(const PersistencyVoxel& v, int vx, int vy, int vz) const;
    static void coordsOf(int64_t vk, int& vx, int& vy, int& vz);
    /// observeEndpoints 的逐帧分组: 同一扫描体素里的端点共用一组候选地图体素 (27 邻域里的账本体素)
    struct Cand {
        int64_t key = 0;
        PersistencyVoxel* v = nullptr;
        Eigen::Vector3d p = Eigen::Vector3d::Zero();
    };
    struct Group {
        bool scanned = false;    // 候选已收集
        bool own = false;        // 这个扫描体素自己就是账本体素
        uint32_t off = 0, n = 0; // 候选在 m_cand 里的区间
    };
    std::unordered_map<int64_t, Group> m_groups;   // 仅 observeEndpoints 内使用 (帧末清空)
    std::vector<Cand> m_cand;
    std::unordered_map<uint32_t, EvSurf> m_ev;     // 本帧的证据 (表面代号 -> 证据)
    std::vector<int64_t> m_ray_keys;               // carveBeams: 本束已收集的账本体素
    std::vector<Eigen::Vector3f> m_pts;            // classifyBeam 的候选 (复用)
    std::vector<ray_surface::Relation> m_rels;     // classifyBeam 的结果 (复用, 热路径上不分配)
    std::vector<std::pair<int64_t, PersistencyVoxel*>> m_ray_cand;
    /// 判死的统一记账 (不删账本条目, 由调用方 erase —— 调用方可能正持有账本迭代器)。
    void killVoxelLocked(int64_t vk, PersistencyVoxel& v, bool dynamic_evidence);
    /// 帧龄衰减兜底 (decay_frames > 0 时): 只扫 m_cells (叠加几何), 按 last_frame 判死
    void decayStaleOverlayLocked();
    // ---- 观测身份与计票单位 ----
    obs_ledger::ObservationLedger m_ledger;
    uint64_t m_ledger_gen = 0;
    uint32_t m_ledger_session = 0;
    uint32_t m_legacy_seq = 0;                     // 旧入口的序号 (流水线不走这里)
    view_voting::VoteUnit m_unit_kind = view_voting::VoteUnit::View;
    view_voting::ViewTracker m_legacy_view;        // 旧入口: 按位姿生成视角号
    view_voting::UnitClock m_legacy_clock;
    view_voting::UnitAggregator m_aggregator;      // 每个单位内每个表面的最强证据
    struct UnitInfo {
        bool opened = false;
        double first_stamp = 0.0;     // 这个单位的第一个观测的采集时间 (超时封存的基准)
        Eigen::Vector2f first_pose = Eigen::Vector2f::Zero();   // 第一个观测的平面位置 (访问证据的范围与基线)
        uint32_t min_seq = 0xFFFFFFFFu;
        uint32_t max_seq = 0;
        double last_stamp = 0.0;
    };
    std::unordered_map<view_voting::UnitKey, UnitInfo, view_voting::UnitKey::Hash> m_unit_info;
    // 证据不完整的单位 (有观测被队列丢弃, 或任务抛了异常)。回执来自跟踪线程: 自己的小锁, 不拿主锁。
    std::mutex m_incomplete_mu;
    std::unordered_set<view_voting::UnitKey, view_voting::UnitKey::Hash> m_incomplete;
    std::deque<view_voting::UnitKey> m_incomplete_order;
    void markIncomplete(const view_voting::UnitKey& u);
    bool unitIncompleteLocked(const view_voting::UnitKey& u);
    void pruneIncompleteLocked();
    // ---- 变化学习 (2026-12-27, 任务书 5.1、5.2; P3) ----
    change_learning::Learner m_learn;             // 只在地图更新线程上使用
    visit_tracker::VisitTracker m_visits;         // 只在地图更新线程上使用
    std::atomic<bool> m_visit_interrupt{false};   // 跟踪线程置位, 写线程消费
    bool m_isolate_volatile = false;              // apply: 带 kVolatile 的点不进匹配目标
    /// 每个可信观测到来时: 离开已证的块核对水位后关闭, 结论交给学习器 (apply 下写回 meta)。
    void closeDueVisitsLocked();
    void commitVisitLocked(const visit_tracker::ClosedBlock& cb);
    /// 封存的单位结果 -> 访问证据 (只用封存后的结果: 同一单位不能同时生效)。
    void feedVisitsLocked(const view_voting::UnitResult& r);
    void feedVisitSurfaceLocked(uint32_t sid, bool hit, const Eigen::Vector2f& origin);
    change_learning::SurfaceState stateOfLocked(const PersistencyVoxel& v) const;
    void writeStateLocked(PersistencyVoxel& v, const change_learning::SurfaceState& st);
    void publishEligibilityLocked(const EligibilityChange& c) {
        std::lock_guard<std::mutex> lk(m_elig_mu);
        m_elig_pending.push_back(c);
    }
    std::mutex m_elig_mu;                         // 只保护通知队列 (叶子锁)
    std::vector<EligibilityChange> m_elig_pending;
    std::atomic<uint64_t> m_elig_gen{0};          // 通知属于哪张图 (setObservationScope 给出)
    CloudType::Ptr m_pending_erase;
    std::shared_ptr<DeadSet> m_excl_snap;
    std::unordered_set<int64_t> m_excl_changed;  // only touched bins; published once per observation
    bool m_reset_exclusions = true;
    change_learning::Learner::Stats m_vol_cache;  // 诊断缓存 (m_diag_mu)
    uint32_t m_visits_open_cache = 0, m_visits_closed_cache = 0, m_visits_dropped_cache = 0;
    bool m_visits_started = false;              // 第一个观测 (或中断后的第一个) 重启访问跟踪
    uint32_t m_visit_floor = 0;  // ignore units opened before a mode switch or tracking interruption
    uint32_t m_newest_unit_value[4] = {0u, 0u, 0u, 0u};   // 每种单位已见过的最大值
    VerifiedAreaPtr m_write_area;  // 仅当前观测有效，受 m_mu 保护
    view_voting::UnitKey m_cur_unit;                      // 正在处理的观测的单位
    uint32_t m_cur_seq = 0;                               // 它的扫描序号
    double m_cur_stamp = 0.0;                             // 它的采集时间
    std::unordered_set<int64_t> m_traversed;              // 本帧可雕刻的射线经过的、且是新结构候选所在的体素
    std::unordered_set<int64_t> m_trav_cand;              // 本帧开雕刻前的新结构候选体素 (只对这些体素记"经过")
    std::unordered_set<int64_t> m_trav_cand_blocks;       // 候选体素所在的 8^3 块 (块级预筛时要算"有东西")
    std::unordered_map<int64_t, uint32_t> m_occ_cnt;      // 每个 8^3 块里的账本体素数 (块级预筛)
    std::vector<BeamRay> m_carve_rays;                    // 本帧用来雕刻的射线 (世界系)
    std::unordered_map<uint32_t, int64_t> m_free_sid_vk;   // 等待单位关闭的穿透: 表面代号 -> 体素键
    ray_surface::Params m_ray_params;
    double m_sigma_hit = 0.25, m_sigma_free = 0.05, m_r_hit = 0.3, m_r_free = 0.06;
    int m_gain_ticks = 1;   ///< 满强度一票的格数 (configure 时由 persistency_hit_gain 换算)
    /// 底图云是否已是"工作图"
    std::atomic<bool> m_base_embedded{false};
    /// 工作图里 w 衰减到 0 的体素集合: 匹配目标里剔除这些体素里的点, 落盘时同样按它丢弃 -> 跨会话持久。
    std::unordered_set<int64_t> m_dead_base;
    /// 判死体素集的当前快照 (写时复制, 指向的内容不可变) —— 读方不加账本主锁
    std::shared_ptr<const DeadSet> deadBaseSnapshot() const override {
        std::lock_guard<std::mutex> lk(m_dead_mu);
        return m_dead_snap;
    }

    /// 动态体素快照 (写时复制)。读方不拿账本主锁; 未启用时返回 nullptr。
    std::shared_ptr<const DynamicVoxelSnapshot> dynamicVoxelsSnapshot() const override {
        std::lock_guard<std::mutex> lk(m_dynamic_mu);
        return m_dynamic_snap;
    }

    // 一次写入之后 (持 m_mu) 调用: 把诊断覆盖率算好缓存起来, 判死体素集有变化就发布一份新快照。
    void refreshDiagLocked(const PoseStamped& pose) {
        double cov = -1.0;
        int age = 0;
        size_t pts = 0;
        if (m_last_world && !m_last_world->empty()) cov = persistencyCoverageLocked(pose, &age, &pts);
        {
            std::lock_guard<std::mutex> lk(m_diag_mu);
            m_diag.cov = cov;
            m_diag.age = age;
            m_diag.pts = pts;
        }
        if (m_dead_dirty || m_reset_exclusions || !m_excl_changed.empty()) {
            // Copy outside the reader lock. Updating a private snapshot costs O(changes);
            // an outstanding probe keeps its own immutable version.
            std::shared_ptr<DeadSet> next;
            if (m_reset_exclusions) next = std::make_shared<DeadSet>();
            else {
                std::lock_guard<std::mutex> lk(m_dead_mu);
                next = m_excl_snap;
            }
            if (!next) next = std::make_shared<DeadSet>();
            auto apply = [&]() {
                for (const auto vk : m_excl_changed) {
                    const auto it = m_persistency.find(vk);
                    if (it != m_persistency.end() && it->second.promoted) next->erase(vk);
                    else next->insert(vk);
                }
            };
            std::shared_ptr<const DeadSet> dead;
            if (m_dead_dirty) dead = std::make_shared<const DeadSet>(m_dead_base);
            {
                std::unique_lock<std::mutex> lk(m_dead_mu);
                if (m_reset_exclusions || next.use_count() > 2 || m_excl_changed.size() > 256) {
                    lk.unlock();
                    if (!m_reset_exclusions) next = std::make_shared<DeadSet>(*next);
                    apply();
                    lk.lock();
                } else {
                    apply();
                }
                m_excl_snap.swap(next);
                if (dead) m_dead_snap.swap(dead);
            }
            m_excl_changed.clear();
            m_dead_dirty = m_reset_exclusions = false;
        }
        {
            std::lock_guard<std::mutex> lk(m_diag_mu);
            m_vol_cache = m_learn.stats();
            m_visits_open_cache = static_cast<uint32_t>(m_visits.openBlocks());
            m_visits_closed_cache = m_visits.closedCount();
            m_visits_dropped_cache = m_visits.dropped();
        }
        if (m_cfg.dynamic_enabled && (m_dynamic_dirty ||
            (m_dynamic_expiry >= 0 && m_frame >= m_dynamic_expiry))) {
            m_dynamic_dirty = false;
            buildDynamicSnapshotLocked();
        }
    }
    double persistencyCoverageLocked(const PoseStamped& pose, int* anchor_age, size_t* session_map_pts) const;
    /// 由账本重建动态体素快照 (持 m_mu)，内容变化或到达下一个过期帧时调用。
    void buildDynamicSnapshotLocked();
    struct Diag { double cov = -1.0; int age = 0; size_t pts = 0; };
    Diag m_diag;                                 // 缓存的覆盖率诊断 (m_diag_mu)
    mutable std::mutex m_diag_mu;                // 从不在写账本时持有
    mutable std::mutex m_dead_mu;                // 只保护 m_dead_snap 指针的读写; 从不在写账本时持有
    std::shared_ptr<const DeadSet> m_dead_snap;   // 写时复制快照
    bool m_dead_dirty = true;                    // m_dead_base 变过, 下次写入后要发布快照 (持 m_mu)
    // 动态体素快照: 与 dead 分开, 只用于匹配前剔除移动物。
    mutable std::mutex m_dynamic_mu;
    std::shared_ptr<const DynamicVoxelSnapshot> m_dynamic_snap;
    bool m_dynamic_dirty = true;
    long m_dynamic_expiry = -1;  // first frame requiring a TTL refresh, even with no new deletions
    std::unordered_map<int64_t, uint32_t> m_dynamic_keys;   // 被 free 证据删掉的叠加层体素 -> 删除帧
    mutable std::mutex m_mem_mu;          // 只保护 m_mem_cache (内存诊断缓存)
    mutable std::string m_mem_cache;
    mutable std::recursive_mutex m_mu;   // 全对象递归锁 (见公开入口说明)
    CloudType::Ptr m_last_world;   // 最近一次可信帧的扫描点(世界系, 按体素去重, 供 persistencyCoverage)
    std::unordered_map<int64_t, CloudType::Ptr> m_cells;  // 粗分块索引
    /// 已删除点 (voxel key -> 该体素内被删的点) 的待回收清单: w 降到 0 时登记,
    /// 由 reclaim() 从 m_cells 里精确删除 (同体素在回收前长出新点时不能按体素删)。
    std::unordered_map<int64_t, std::vector<PointType>> m_pending_remove;
    void compactCells();
    Eigen::Vector3d m_last_add = Eigen::Vector3d::Zero();
    bool m_have_last = false;
    int m_low_count = 0;
    long m_frame = 0;
    size_t m_overlay_count = 0;
    std::atomic<size_t> m_novel_votes{0};       // 本帧计票的候选体素数(诊断; 原子量, 读方不加锁)
    std::atomic<size_t> m_novel_committed{0};   // 本帧沉淀的体素数(诊断; 原子量, 读方不加锁)
    // [诊断] collectNovel 各分支计数
    size_t m_dbg_scan = 0, m_dbg_seen = 0, m_dbg_base = 0, m_dbg_kd = 0, m_dbg_cluster = 0;
    std::atomic<uint64_t> m_revision{0};   // 工作图点集版本号
    std::atomic<uint64_t> m_target_rev{0}; // 匹配目标内容版本号
    std::atomic<uint64_t> m_saverev{0};    // 落盘版本: w 变一次 +1
    std::atomic<size_t>   m_w_votes{0};    // 命中的 w 累加次数
    std::atomic<size_t>   m_w_decays{0};   // free 衰减 / 判死次数
    bool m_w_out_of_range = false;         // 诊断: 有账本条目的点下标越界 (写被丢弃)
    float w_dummy_ = 0.0f;

    // L13 位姿图: 变化关键帧缓冲 (pose + 机体系点云 + 采集时的单位)
    struct KfBuf { PoseStamped pose; CloudType::Ptr body; uint32_t unit = 0; std::shared_ptr<const BeamRays> rays; };
    std::vector<KfBuf> m_buf;
    // One undelivered promotion per voxel. A later demotion cancels it.
    std::unordered_map<int64_t, PointType> m_pending_store;
};

} // namespace rosiwit_slam
