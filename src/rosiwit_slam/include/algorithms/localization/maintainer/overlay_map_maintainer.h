// include/algorithms/localization/maintainer/overlay_map_maintainer.h
#pragma once
#include <unordered_map>
#include <array>
#include <functional>
#include <unordered_set>
#include <cstdint>
#include <vector>
#include <cmath>
#include <pcl/kdtree/kdtree_flann.h>
#include "slam_core/i_map_maintainer.h"
#include "slam_core/map_evidence.h"
#include <mutex>
#include <atomic>
#include <memory>

namespace rosiwit_slam {

/// 非破坏性叠加地图维护:
///   - 原图冻结, 不改写;
///   - 新结构 (离底图 > delta_min、按计票单位重复确认) 提交进工作图 + w 账本;
///   - 提交点 w 首次 >= match_w_min 才升格: 经 commit sink 进局部地图提供者 / store,
///     参与配准 (2026-12-02 之前提交即进目标, 下一帧扫描对上自己刚写的点 -> 自证);
///   - getOverlay() (调试/导出/重定位库刷新) 返回位姿附近的 overlay, 不再是配准目标来源.
class OverlayMapMaintainer : public IMapMaintainer {
public:
    using DeadSet = std::unordered_set<int64_t>;   // 判死体素集 (底图里 w 降到 0 的体素)
    std::string name() const override { return "overlay"; }
    void configure(const MaintainerConfig& cfg) override {
        m_cfg = cfg;
        // 满票换算成格数只在这里做一次 (0 = 用类默认的一格); 计票时不再碰浮点的配置值。
        m_gain_ticks = m_cfg.persistency_hit_gain > 0 ? map_evidence::gainTicks(m_cfg.persistency_hit_gain) : 1;
        resolveSigmas();
    }
    void setBaseMap(const std::string& map_path, const MapModelPtr& base) override;
    void onLocalized(const PoseStamped& pose, const CloudType::Ptr& scan_body,
                     const MatchResult& match, bool pose_confident) override {
        std::lock_guard<std::recursive_mutex> lk(m_mu);
        onLocalizedLocked(pose, scan_body, match, pose_confident);
        refreshDiagLocked(pose);      // 写完把诊断缓存/判死快照发布出去 (读方不加主锁)
    }
    void onLocalizedLocked(const PoseStamped& pose, const CloudType::Ptr& scan_body,
                     const MatchResult& match, bool pose_confident);
    CloudType::Ptr getOverlay(const PoseStamped& pose) override {
        std::lock_guard<std::recursive_mutex> lk(m_mu);
        return getOverlayLocked(pose);
    }
    // ★线程安全 (2026-11-26 实机段错误根因): 之前零锁, 并发读写 unordered_map -> 进入定位瞬间
    //   (overlay_map 首发布) 与账本更新相撞 -> SIGSEGV (exit -11)。所有公开入口统一加递归锁。
    // ★线程模型 (2026-11-27): 写账本 (onLocalized / mergeChunk) 只在**地图更新线程** (MapUpdateWorker)
    //   上; IO 发布线程 snapshotOverlay/getOverlay、换图线程 setBaseMap 仍拿主锁 (它们不是实时路径)。
    //   **跟踪线程不再拿主锁**: 它只读下面这些不加锁的视图 —— revision / lastNovel* (原子量),
    //   filterDeadBase (判死体素集的写时复制快照), cachedPersistencyCoverage (每次写入后算好的缓存)。
    //   持主锁的一次写入实测 30~550ms, 跟踪线程每帧都要读账本, 等这把锁 = 账本开销原样回到帧预算里。
    CloudType::Ptr snapshotOverlay() override {
        std::lock_guard<std::recursive_mutex> lk(m_mu);
        return snapshotOverlayLocked();
    }
    void popOverlayDelta(CloudType::Ptr& out) override {
        std::lock_guard<std::recursive_mutex> lk(m_mu);
        popOverlayDeltaLocked(out);
    }

    /// A 阶段(影子): 最近一次可信帧的扫描点里, 落在 overlay 体素上的点中
    /// w >= cfg.persistency_anchor 的占比; 只统计, 不参与决策. 无变化结构可见时返回 -1.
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
    /// 由 /start_task (或换图/节点启动) 调用; 超过 persistency_session_hours 也会自动换。
    void beginPersistencySession();
    /// 诊断/测试: 某点所在体素的权重, 换成格数 (255 格); 不存在返回 -1。不加锁 (与此前一致)。
    int persistencyTicksAt(const Eigen::Vector3d& p) const;
    /// 诊断/测试: 某点所在体素的权重, 0～1 刻度; 不存在返回 false。
    bool persistencyWAt(const Eigen::Vector3d& p, float& w) const;
    /// 批量: 按体素把账本 w 写进 w (与 cloud 同 index); 判死体素写 0。
    /// 几何分辨率 (0.3/0.1/原始) 与 w 体素解耦, 但语义仍由账本裁决。
    void annotateCloudWithW(const CloudType& cloud, std::vector<float>& w) const override;

    /// 诊断: 最近一帧参与"新结构候选"计票的体素数 / 本帧实际沉淀的体素数
    size_t lastNovelVotes() const override { return m_novel_votes.load(); }        // 原子量: 读方不加锁
    size_t lastNovelCommitted() const override { return m_novel_committed.load(); }

    size_t overlaySize() const { return m_overlay_count; }
    /// 统一工作图 Phase A: 底图体素的 w 账本查询 (目标里剔除已衰减的底图点)。
    /// 返回快照 (写时复制, 不加主锁) —— 内容不可变, 可以在任何线程上读。
    std::shared_ptr<const DeadSet> deadBaseVoxels() const { return deadBaseSnapshot(); }
    double voxelSize() const { return m_voxel; }
    static int64_t voxelKeyOf(int cx, int cy, int cz) { return voxelKey(cx, cy, cz); }
    // 统一工作图: 工作图文件里 w 在 meta 里 (FLOAT32), intensity 只表示反射率
    /// 底图是否已是"工作图"(带 w, 已烘焙之前的 overlay)。
    /// 原子量: 跟踪线程在 tryBoundedRecovery 里要读它, 不能为此拿主锁。
    bool baseEmbedded() const override { return m_base_embedded.load(); }
    void setBaseEmbeddedWeights(bool on) override {
        std::lock_guard<std::recursive_mutex> lk(m_mu);
        m_base_embedded = on;
    }
    void annotateBaseWeightsRange(MapModel& model, size_t begin, size_t end) const override;
    /// 工作图模型快照: m_base_model 会被 addPoint 追加 (与管道同一份), 落盘/导出
    /// 必须拿这份稳定拷贝 (points + meta 一起拷), 否则并发 push 会 segfault (2026-11-28)。
    MapModelPtr snapshotBaseModel() const override;
    /// 快照 + 体素降采样一趟完成 (调试整图发布用, 省一份整图拷贝)
    MapModelPtr snapshotBaseModelVoxel(float leaf) const override;
    bool buildWeightedXI(pcl::PointCloud<pcl::PointXYZI>& out, float leaf) const override;
    /// overlay 快照 + 旁路 w (intensity 不再兼职 w)
    void snapshotOverlayWeighted(CloudType::Ptr& out, std::vector<float>& w) override;
    /// 保存用: 叠加层点 + 完整 meta (同下标对齐, 同一次账本快照)。snapshotOverlayWeighted 由它导出。
    void snapshotOverlayMeta(CloudType::Ptr& out, std::vector<VoxelMeta>& meta) override;
    CloudType::Ptr filterDeadBase(const CloudType::Ptr& cloud) const override {
        // 判死体素集的快照 (写时复制): 读方 (目标裁剪 / 覆盖率重裁剪, 可能在定位线程上) 不拿主锁,
        // 不会卡在地图更新线程的一次写入上 (实车实测每次 30~550ms)。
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
    /// 回收已删除体素的点 (w 降到 0 / 硬删的那些): 由落盘时刻调用 (1h 一次)。
    /// 逐条删除要扫整格点云, 太贵; 攒到落盘时全量扫一遍, 成本可忽略。
    void reclaim() override {
        std::lock_guard<std::recursive_mutex> lk(m_mu);
        compactCells();
    }
    /// w-map 段级融合: 把一块 (位姿+世界系点云) 走完整账目 ——
    /// 命中票 / 自由票(雕刻) / 新结构提交, 一次完成。用于子图关键帧走出覆盖时。
    void mergeChunk(const PoseStamped& pose, const CloudType::Ptr& world) {
        std::lock_guard<std::recursive_mutex> lk(m_mu);
        mergeChunkLocked(pose, world);
        refreshDiagLocked(pose);
    }
    /// 提交钩子: 新结构升格时回调 (w-map 模式下管道用它把点插进工作图分块缓存)
    void setCommitHook(std::function<void(const Eigen::Vector3d&, float)> hook) {
        m_commit_sink = std::move(hook);
    }
    uint64_t revision() const override { return m_revision.load(); }   // 原子量: 工作图点集版本 (读方不加锁)
    uint64_t targetRevision() const override { return m_target_rev.load(); }   // 原子量: 目标缓存判失效在定位线程上
    uint64_t saveRevision() const override { return m_saverev.load(); }  // 原子量: w 版本 (落盘触发用)
    /// 语义化版本 (2026-12-01): geo = 点增删, weight = w 变化, evidence = 投票/衰减累计次数。
    /// 读方不加锁 (三个原子量分别 load)。
    MapVersion version() const override {
        MapVersion v;
        v.geo = m_revision.load();
        v.weight = m_saverev.load();
        v.evidence = m_w_votes.load() + m_w_decays.load();
        return v;
    }
    /// 内存归因 (诊断): 账本/索引的条目数与估算占用 (JSON 片段, 不带外层花括号)
    std::string memStatsJson() const override;
    // ---- 加锁实现 (原函数体改名, 由上面的公开入口统一加锁) ----
    CloudType::Ptr snapshotOverlayLocked();
    void popOverlayDeltaLocked(CloudType::Ptr& out);
    CloudType::Ptr filterDeadBaseLocked(const CloudType::Ptr& cloud) const;
    void mergeChunkLocked(const PoseStamped& pose, const CloudType::Ptr& world);
    void beginObservationLocked(const PoseStamped& pose, bool confident);
    CloudType::Ptr getOverlayLocked(const PoseStamped& pose);

private:
    static int64_t voxelKey(int cx, int cy, int cz);

    void addPoint(const Eigen::Vector3d& p);
    void rayCarve(const PoseStamped& pose, const CloudType::Ptr& scan_body);
    void observeHits(const PoseStamped& pose, const CloudType::Ptr& scan_body);
    uint32_t currentUnitKey() const;
    void rebuildCells();
    /// 懒建底图索引(降采样点云 + KD树 + 体素粗筛表)
    void ensureBaseIndex();
    /// 该体素是否属于底图 (替代原 m_base_voxels 集合, 见 .cpp 说明)
    bool isBaseVoxel(int64_t vk) const;
    /// 新结构沉淀: 与 fitness 解耦, 只看"离底图 > delta_min" + 计票单位 + 最小簇
    void collectNovel(const PoseStamped& pose, const CloudType::Ptr& body);
    void flushBuffer();
    void optimizePoses();   // GTSAM 位姿图平滑缓冲关键帧

    MaintainerConfig m_cfg;
    std::string m_map_path;
    MapModelPtr m_base_model;                   // 工作图模型 (points + meta), 与管道共享
    // 2026-12-01 (S3): 只为"离底图最近距离"服务 -> 只需 xyz。
    // 原来存 PointXYZINormal (48 B/点), 259 万点 = 124 MB; PointXYZ (16 B) = 41 MB, 省 83 MB。
    // 必须是**快照**: addPoint 会往 m_base_model 追加点, 直接建树会因 realloc 悬空。
    pcl::PointCloud<pcl::PointXYZ>::Ptr m_base;
    pcl::KdTreeFLANN<pcl::PointXYZ> m_base_kdtree;
    bool m_has_base = false;
    std::unordered_set<int64_t> m_base_voxels;   // 底图体素(粗筛: 同体素直接跳过 KD)
    bool m_base_indexed = false;                 // 懒建标志
    double m_voxel = 0.3;
    double m_cell = 10.0;
    // 新结构候选: 与 w 用同一套计票单位 (frame/view/session/day).
    // votes 够 persist_hits 才 addPoint; 单帧同体素只算一次.
    struct CandidateVoxel {
        uint16_t votes = 0;      // 已获得的计票单位数
        uint32_t last_key = 0;   // 上次计票的单位键 (session/day)
        uint32_t last_frame = 0; // 上次观测的帧号 (view 用; 0=从未)
    };
    std::unordered_map<int64_t, CandidateVoxel> m_hits;
    // A 阶段(影子): 体素可信度 w. 计票单位见 cfg.persistency_unit (frame/view/session/day).
    // 只在可信帧写; shadow=true 时不参与决策.
    struct PersistencyVoxel {
        // S2 (2026-12-01): w 的唯一真源是 MapModel::meta[pi].w (float)。
        // 账本只记"哪个点"和计票单位, 不再存一份 w。
        uint32_t pi = 0xFFFFFFFFu;   // 模型点下标 (meta[pi].w)
        uint32_t last_key = 0;   // 上次计票的单位键 (session/day)
        uint32_t last_frame = 0; // 最近一次有端点落在 r_hit 内的帧号 (诊断/帧龄衰减用;
                                 //   2026-12-02 取代原 m_voxel_seen 影子表, 账本就是唯一出处;
                                 //   同时是 hit_x 的有效期标记: last_frame == 当前帧 时 hit_x 才有效)
        uint32_t last_view = 0;       // 上次 hit 的视角编号 (view 单位)
        uint32_t last_miss_view = 0;  // 上次 free 证据的视角编号
        uint32_t last_miss_frame = 0; // 本帧 free 证据的记账帧号 (同一帧只取最近的一次)
        uint32_t last_miss_key = 0;   // 上次 free 证据的计票单位键 (session/day)
        bool     from_base = false;  // 该体素来自底图 (点不在 m_cells, 死亡时进 m_dead_base)
        // 2026-12-02: 该体素的点是否已经在匹配目标里 (provider 的关键帧点云 / store)。
        // 新提交的点 w 很低, 要等 w 首次 >= match_w_min 才经 commit sink 交出去 ——
        // 提交即交 = 下一帧扫描对上自己刚写的点 (实机"墙自证"根因)。
        // 单向: 之后再衰减不撤回, 判死由 m_dead_base 快照从目标里剔除。
        bool     promoted = false;
        // ★ELite 式 5: 证据强度随"观测到本地图点的距离"衰减 -> 每个体素记住自己的代表点
        //   (体素内偏移, 毫米; 底图 = 该体素的地图点, overlay = 提交时的扫描端点)。
        uint16_t rx = 0, ry = 0, rz = 0;
        // 本帧 free 证据的最近距离 (mm): 同一帧多次掠过只投一票, 取最强的那次
        // (只在 last_miss_frame == 当前帧 时有效; hit 侧的同等角色见 hit_x)
        uint16_t free_x = 0xFFFF;
        // 本帧 hit 证据的最近距离 (mm): 记在**体素**上, 同一帧里相邻几个扫描体素组的候选
        // 共用这一份最强值 (只在 last_frame == 当前帧 时有效; 帧末投票后置回 0xFFFF =
        // 本帧已处理, 同一帧里再遇到它的候选不再投)。
        uint16_t hit_x = 0xFFFF;
    };
    std::unordered_map<int64_t, PersistencyVoxel> m_persistency;
    /// w 的唯一读写口 (S2): 真源在模型 meta，账本只持点下标。
    float wOf(const PersistencyVoxel& v) const {
        if (!m_base_model || v.pi >= m_base_model->meta.size()) return 0.0f;
        return m_base_model->meta[v.pi].w;
    }
    /// 账本条目的代表点是不是这个点 (比坐标, 不比下标: 外来模型的下标对不上)。
    bool sameRepresentative(const PersistencyVoxel& v, const PointType& p) const {
        if (!m_base_model || v.pi >= m_base_model->size()) return true;
        const PointType& r = m_base_model->points->points[v.pi];
        return std::fabs(r.x - p.x) < 1e-3f && std::fabs(r.y - p.y) < 1e-3f && std::fabs(r.z - p.z) < 1e-3f;
    }
    /// 叠加层点的 meta (保存用): w 取账本; flags = kNovel, 过了 kStatic 线再加 kStatic; v 取未知
    /// (账本到 P3 变化学习才有 V)。调用方持锁。
    VoxelMeta overlayMetaOf(const PersistencyVoxel& v) const;
    float& wRef(PersistencyVoxel& v) {
        static thread_local float dummy = 0.0f;
        if (!m_base_model || v.pi >= m_base_model->meta.size()) return dummy;
        return m_base_model->meta[v.pi].w;
    }
    // 账本的占用位图 (派生索引, 与 m_persistency 同步增删): 每 8^3 体素一块, 512 bit。
    // 只回答"这个体素在账本里吗" —— 一次位测试 (~1ns) 代替一次哈希查找 (实机 260 万条
    // 账本上 100~160ns)。端点附近 27 个邻格 / 射线沿途的采样点绝大多数是空体素。
    std::unordered_map<int64_t, std::array<uint64_t, 8>> m_occ;
    int64_t m_occ_cache_key = -1;                    // 最近一次查过的块 (连续查询几乎都在同一块里)
    const uint64_t* m_occ_cache_words = nullptr;
    void occSet(int vx, int vy, int vz);
    void occClear(int vx, int vy, int vz);
    bool occupied(int vx, int vy, int vz);

    // ---- w 证据模型 (ELite 式 5/6, 见 .cpp 顶部说明) ----
    void resolveSigmas();
    /// 立即投一票占据证据 (观测正好落在地图点上: 新体素创建 / 重复观测的旧路径)
    void voteHit(int64_t vk, double x);
    /// 升格: w 首次 >= match_w_min 的点经 commit sink 交给匹配目标 (+ store 增量)。
    /// 调用方持 m_mu; 幂等 (已升格的直接返回)。
    void promoteIfConfirmedLocked(PersistencyVoxel& v);
    bool hitUnitAllows(const PersistencyVoxel& v) const;     // 计票单位: 本单位还没投过 hit 票
    bool freeUnitAllows(const PersistencyVoxel& v) const;
    /// 代表点 (世界系) 的读写: 体素内偏移 (mm)
    void setRep(PersistencyVoxel& v, const Eigen::Vector3d& p, int vx, int vy, int vz) const;
    Eigen::Vector3d repPoint(const PersistencyVoxel& v, int vx, int vy, int vz) const;
    /// observeHits 的逐帧分组: 同一扫描体素里的端点共用一组候选地图体素 (27 邻域里的账本体素)
    struct Cand {
        int64_t key = 0;
        PersistencyVoxel* v = nullptr;
        Eigen::Vector3d p = Eigen::Vector3d::Zero();
        double best2 = 0.0;      // 本帧最近的观测距离²
        bool has = false;
    };
    struct Group {
        bool scanned = false;    // 候选已收集
        bool own = false;        // 这个扫描体素自己就是账本体素
        uint32_t off = 0, n = 0; // 候选在 m_cand 里的区间
    };
    std::unordered_map<int64_t, Group> m_groups;   // 仅 observeHits 内使用 (帧末清空)
    std::vector<Cand> m_cand;
    std::vector<std::pair<int64_t, PersistencyVoxel*>> m_free_touch;   // 本帧有 free 证据的体素
    void applyFreeVotes();
    /// 判死的统一记账 (不删账本条目, 由调用方 erase —— 调用方可能正持有账本迭代器):
    ///   meta.w = 0 + 位图清位 + 进判死集 (匹配目标剔除 / 落盘丢弃 / 可重生) + overlay 几何登记回收。
    ///   dynamic_evidence: 这次死亡是 free 证据 (位置曾有过结构又被射线穿过) -> 进动态候选表;
    ///   按帧龄衰减 / 容量重置不是动态证据, 不进。
    void killVoxelLocked(int64_t vk, PersistencyVoxel& v, bool dynamic_evidence);
    /// 帧龄衰减兜底 (decay_frames > 0 时): 只扫 m_cells (叠加几何), 按 last_frame 判死
    void decayStaleOverlayLocked();
    double m_sigma_hit = 0.25, m_sigma_free = 0.05, m_r_hit = 0.3, m_r_free = 0.06;
    int m_gain_ticks = 1;   ///< 满强度一票的格数 (configure 时由 persistency_hit_gain 换算)
    /// 底图云是否已是"工作图"(intensity = w, 已烘焙之前的 overlay)
    std::atomic<bool> m_base_embedded{false};
    /// 工作图里 w 衰减到 0 的体素集合 (底图点 + 后来升格进工作图的提交点):
    /// 匹配目标里剔除这些体素里的点 (墙挪了/拆了 = 射线穿过 -> w 递减为 0),
    /// 落盘时同样按它丢弃 -> 跨会话持久。
    std::unordered_set<int64_t> m_dead_base;
    std::atomic<bool> m_carve_enabled{true};   // 静止不雕刻
    // ★视角编号 (2026-11-26 根因修复): view 计票单位必须显式化 —— 位姿移动超过
    // 阈值才产生新视角。静止机器人只有一个视角, hit/miss 都只计一票:
    // 否则 miss 侧的"每帧"语义会把静止时未被当前扫描返回的真实几何逐帧减死
    // (射线抽样间歇 = 假的新视角), 工作图被自更新侵蚀 -> 位姿缓漂。

    /// 判死体素集的当前快照 (写时复制, 指向的内容不可变) —— 读方不加账本主锁
    std::shared_ptr<const DeadSet> deadBaseSnapshot() const override {
        std::lock_guard<std::mutex> lk(m_dead_mu);
        return m_dead_snap;
    }

    /// 动态体素快照 (写时复制): 只看叠加层里 miss >= dynamic_min_free 且 w < dynamic_max_w
    /// 的体素。读方不拿账本主锁; 未启用时返回 nullptr。
    std::shared_ptr<const DynamicVoxelSnapshot> dynamicVoxelsSnapshot() const override {
        if (!m_cfg.dynamic_enabled) return nullptr;
        std::lock_guard<std::mutex> lk(m_dynamic_mu);
        return m_dynamic_snap;
    }

    // 一次写入之后 (持 m_mu) 调用: 把诊断覆盖率算好缓存起来 (定位线程的 1Hz 状态日志只读缓存),
    // 判死体素集有变化就发布一份新快照。写账本的线程 = 地图更新线程 (MapUpdateWorker)。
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
        // 2026-12-02: 判死集大了 (实机行驶几分钟就上万条) 每帧整份拷贝是毫秒级 -> 每 8 帧发布一次,
        //   小集合照旧立即发布。刚死的体素最多晚 8 帧才从匹配目标里剔除, 与它死之前没有区别。
        if (m_dead_dirty && (m_dead_base.size() < 4096 || (m_frame % 8) == 0)) {
            m_dead_dirty = false;
            std::shared_ptr<const DeadSet> fresh = std::make_shared<const DeadSet>(m_dead_base);   // 拷贝在锁外做
            std::lock_guard<std::mutex> lk(m_dead_mu);
            m_dead_snap.swap(fresh);
        }
        if (m_cfg.dynamic_enabled && m_dynamic_dirty) {
            m_dynamic_dirty = false;
            buildDynamicSnapshotLocked();
        }
    }
    double persistencyCoverageLocked(const PoseStamped& pose, int* anchor_age, size_t* session_map_pts) const;
    /// 由账本重建动态体素快照 (持 m_mu); 只在 dynamic_enabled && dirty 时调用。
    void buildDynamicSnapshotLocked();
    struct Diag { double cov = -1.0; int age = 0; size_t pts = 0; };
    Diag m_diag;                                 // 缓存的覆盖率诊断 (m_diag_mu)
    mutable std::mutex m_diag_mu;                // 从不在写账本时持有
    mutable std::mutex m_dead_mu;                // 只保护 m_dead_snap 指针的读写; 从不在写账本时持有
    std::shared_ptr<const DeadSet> m_dead_snap;   // 写时复制快照
    bool m_dead_dirty = true;                    // m_dead_base 变过, 下次写入后要发布快照 (持 m_mu)
    // 动态体素快照 (2026-12-01): 与 dead 分开, 只用于匹配前剔除移动物。
    mutable std::mutex m_dynamic_mu;
    std::shared_ptr<const DynamicVoxelSnapshot> m_dynamic_snap;
    bool m_dynamic_dirty = true;
    std::unordered_map<int64_t, uint32_t> m_dynamic_keys;   // 被 free 证据删掉的叠加层体素 -> 删除帧
    mutable std::mutex m_mem_mu;          // 只保护 m_mem_cache (内存诊断缓存)
    mutable std::string m_mem_cache;
    mutable std::recursive_mutex m_mu;   // 全对象递归锁 (见公开入口说明)
    uint32_t m_view_id = 1;
    PoseStamped m_view_pose;
    bool m_view_valid = false;
    std::function<void(const Eigen::Vector3d&, float)> m_commit_sink;
    uint32_t m_session_id = 1;     // 计票单位 = session
    uint32_t m_day_index = 0;      // 计票单位 = day (pose.time/86400)
    double   m_session_start_s = -1.0;
    CloudType::Ptr m_last_world;   // 最近一次可信帧的扫描点(世界系, 按体素去重, 供 persistencyCoverage)
    std::unordered_map<int64_t, CloudType::Ptr> m_cells;  // 粗分块索引
    /// 已删除点 (voxel key -> 该体素内被删的点) 的待回收清单: w 降到 0 时登记,
    /// 由 reclaim() 从 m_cells 里精确删除。不能只记 voxel key —— 同体素在回收前
    /// 长出新点时, 按体素删会把新点一起删掉 (2026-12-25 问题 14)。
    std::unordered_map<int64_t, std::vector<PointType>> m_pending_remove;
    void compactCells();
    Eigen::Vector3d m_last_add = Eigen::Vector3d::Zero();
    bool m_have_last = false;
    int m_low_count = 0;
    long m_frame = 0;
    size_t m_overlay_count = 0;
    std::atomic<size_t> m_novel_votes{0};       // 本帧计票的候选体素数(诊断; 原子量, 读方不加锁)
    std::atomic<size_t> m_novel_committed{0};   // 本帧沉淀的体素数(诊断; 原子量, 读方不加锁)
    // [诊断] collectNovel 各分支计数, 定位"新结构不进 overlay"
    size_t m_dbg_scan = 0, m_dbg_seen = 0, m_dbg_base = 0, m_dbg_kd = 0, m_dbg_cluster = 0;
    std::atomic<uint64_t> m_revision{0};   // 工作图点集版本号: 点写入工作图 (提交, 含未确认的) / 判死 / 载入时自增 (读方不加锁)
    // 匹配目标内容版本号 (2026-12-02): 目标里可能出现的点集变了才自增 —— 载入 / 覆盖层重置 /
    // 升格 (未确认的提交点确认后进目标) / 已在目标里的点判死。提交未确认点不改它: 那不改变
    // 目标, 没必要让目标缓存失效去重建 (后台一次裁剪 + KD + 协方差 ~0.8s CPU)。
    std::atomic<uint64_t> m_target_rev{0};
    // 权重版本号 + 计数 (2026-12-01): 落盘要能看到"只改了 w"的情况, 诊断要能看到
    // "底图体素到底被投过票没有"。三个都是原子量, 读方不加锁。
    std::atomic<uint64_t> m_saverev{0};      // 落盘版本: w 变一次 +1 (别用于目标缓存)
    std::atomic<size_t>   m_w_votes{0};    // 命中的 w 累加次数
    std::atomic<size_t>   m_w_decays{0};   // free 衰减 / 判死次数

    // L13 位姿图: 变化关键帧缓冲 (pose + 机体系点云)
    struct KfBuf { PoseStamped pose; CloudType::Ptr body; };
    std::vector<KfBuf> m_buf;
    CloudType::Ptr m_pending_store;   // 新增 overlay 点(供 store 增量插入)
};

} // namespace rosiwit_slam
