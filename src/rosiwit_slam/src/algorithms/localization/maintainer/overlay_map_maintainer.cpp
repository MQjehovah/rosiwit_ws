// src/algorithms/localization/maintainer/overlay_map_maintainer.cpp
#include "algorithms/localization/maintainer/overlay_map_maintainer.h"
#include "algorithms/localization/localization_utils.h"
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>

#include <algorithm>
#include <limits>
#include <utility>

#ifdef USE_GTSAM
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/inference/Symbol.h>
#endif

namespace rosiwit_slam {

namespace {
// ---- ELite (Gil et al., ICRA 2025, "Ephemerality meets LiDAR-based Lifelong Mapping") 式 5/6 ----
// 公式与常数在 slam_core/map_evidence.h (stepTicks), 只此一份。
// 式 5: f(x) = min(α(1 − e^(−x²/σ²)) + β, α) —— 观测到地图点的距离为 x 时, 这个观测给出的
//       "瞬态"概率。x = 0 -> 0.1 (强占据证据); x ≥ 1.27σ -> 0.5 (中性: 不提供任何信息)。
// 式 6: ε' = fε / (fε + (1−f)(1−ε)) —— 贝叶斯更新, 在对数几率域里就是加 logit(1 − f)。
// 映射到 w (公开刻度 0~1, 内部按 255 格整数运算): 满强度一票 (x = 0) = persistency_hit_gain 换算的格数。
// 计票一律走 map_evidence::applyHit / applyFree, 与归一化之前的整数格运算逐格相同。
constexpr int kBlkShift = 3;                         // 占用位图: 每块 8^3 体素
// 单位多久没有新观测就封存 (只保留命中, 丢弃穿透)。视角长期不变时不能靠等待生成新视角。
constexpr double kUnitIdleSealS = 60.0;

inline int floorDiv8(int v) { return (v - (v & 7)) >> 3; }

// A read-only phase spans many overlapping boxes, each at most 7^3 cells.
// The eight block parities keep all blocks of one box resident even at corners.
// Never reuse across ledger changes (including an erased or newly filled block).
class OccupiedWindow {
    using Blocks = std::unordered_map<int64_t, std::array<uint64_t, 8>>;
    struct Entry {
        int64_t key = -1;
        const uint64_t* words = nullptr;
    };
    const Blocks& blocks_;
    Entry entries_[8];

    unsigned column(int x, int y, int bz) {
        const int bx = floorDiv8(x), by = floorDiv8(y);
        Entry& e = entries_[((bx & 1) << 2) | ((by & 1) << 1) | (bz & 1)];
        const int64_t key = OverlayMapMaintainer::voxelKeyOf(bx, by, bz);
        if (e.key != key) {
            const auto it = blocks_.find(key);
            e.words = it == blocks_.end() ? nullptr : it->second.data();
            e.key = key;
        }
        return e.words ? unsigned((e.words[x & 7] >> (8 * (y & 7))) & 255u) : 0u;
    }

public:
    explicit OccupiedWindow(const Blocks& blocks) : blocks_(blocks) {}

    // Lexicographic order preserves nearest-point ties and beam candidate order.
    // Visitor returns false only when no further candidates are needed.
    template<class Visitor>
    void visit(int x0, int x1, int y0, int y1, int z0, int z1, Visitor visitor) {
        const int bz = floorDiv8(z0), offset = z0 & 7;
        const unsigned mask = (1u << (z1 - z0 + 1)) - 1u;
        for (int x = x0; x <= x1; ++x) {
            for (int y = y0; y <= y1; ++y) {
                unsigned bits = column(x, y, bz);
                if (floorDiv8(z1) != bz) bits |= column(x, y, bz + 1) << 8;
                bits = (bits >> offset) & mask;
                for (int z = z0; bits; bits >>= 1, ++z) {
                    if ((bits & 1u) && !visitor(x, y, z)) return;
                }
            }
        }
    }
};
} // namespace

int64_t OverlayMapMaintainer::voxelKey(int cx, int cy, int cz) {
    const int64_t ox = static_cast<int64_t>(cx) & 0x1FFFFF;
    const int64_t oy = static_cast<int64_t>(cy) & 0x1FFFFF;
    const int64_t oz = static_cast<int64_t>(cz) & 0x1FFFFF;
    return (ox << 42) | (oy << 21) | oz;
}

void OverlayMapMaintainer::setBaseMap(const std::string& map_path, const MapModelPtr& base) {
    // 换图期间地图更新线程可能正在一次写入里: 入口加锁串行化 (调用方会先 flush 掉排队的任务)。
    std::lock_guard<std::recursive_mutex> lk(m_mu);
    // 换图必须清空上一张图的叠加层/体素去重/增量缓存。否则旧 overlay 会
    // 继续叠加到新图局部目标上，造成"新图里混着上一张图的点" (切图干扰)。
    m_cells.clear();
    m_persistency.clear();
    m_last_world.reset();
    m_pending_store.clear();
    m_overlay_count = 0;
    // 2026-12-02 审计 A-15: 这些也是按图的状态, 不清会跳图带票/带动态黑名单/版本号漂移
    m_hits.clear();
    m_buf.clear();
    m_novel_votes = 0;
    m_novel_committed = 0;
    m_pending_remove.clear();
    m_dynamic_keys.clear();
    m_dynamic_dirty = true;
    m_dynamic_expiry = -1;
    m_saverev.store(0);
    m_w_votes.store(0);
    m_w_decays.store(0);
    m_frame = 0;
    m_low_count = 0;
    m_have_last = false;
    ++m_revision;
    ++m_target_rev;     // 换图: 目标内容全变
    // 证据链的状态都是按图的 (2026-12-27): 上一张图的观测身份、还没关闭的计票单位、等待关闭的
    // 穿透全部作废。流水线随后用 setObservationScope 给出真实的地图代号与会话号。
    ++m_ledger_gen;
    m_ledger_session = 0;
    m_ledger.reset(m_ledger_gen, m_ledger_session);
    m_legacy_seq = 0;
    m_legacy_view.reset();
    m_legacy_clock.reset();
    m_aggregator = view_voting::UnitAggregator();
    m_unit_info.clear();
    {
        std::lock_guard<std::mutex> lk(m_incomplete_mu);
        m_incomplete.clear();
        m_incomplete_order.clear();
    }
    m_free_sid_vk.clear();
    m_ev.clear();
    m_traversed.clear();
    m_carve_rays.clear();
    for (int i = 0; i < 4; ++i) m_newest_unit_value[i] = 0;
    // 变化学习的状态也是按图的 (2026-12-27, P3): 已删位置的记录、旁算结果、打开的访问、还没取走的资格通知。
    m_learn.clearTombstones();
    m_learn.clearTentative();
    m_visits = visit_tracker::VisitTracker();
    m_visits.configure(m_cfg.volatility_range, m_cfg.view_min_trans);
    m_visits_started = false;
    m_visit_interrupt.store(false);
    {
        std::lock_guard<std::mutex> lk(m_elig_mu);
        m_elig_pending.clear();
    }
    m_pending_erase.reset();
    m_excl_changed.clear();
    m_reset_exclusions = true;

    m_occ.clear();                 // 账本的派生索引, 随账本一起清
    m_occ_cnt.clear();
    m_map_path = map_path;
    m_voxel = m_cfg.voxel > 0 ? m_cfg.voxel : 0.3;
    m_cell = m_cfg.cell > 0 ? m_cfg.cell : 10.0;
    resolveSigmas();
    // 底图体素在装图/切图这条本来就阻塞的非实时路径上播种 (见下面遍历全图播种)。
    m_base_model = base;
    if (m_base_model) m_base_model->syncMeta();   // 不变式: points 与 meta 等长
    m_dead_base.clear();
    m_dead_dirty = true;        // 换图: 函数末尾发布一份空快照
    // ---- 统一工作图: 底图体素进同一套 w 账本 ----
    // 底图点不复制进 m_cells, 账本只记 w: 射线穿过 -> w 递减, 到 0 -> 进 m_dead_base ->
    // 匹配目标里剔除对应的底图点; 被观测命中 -> w 累积。
    if (m_base_model && !m_base_model->empty()) {
        const float w0 = static_cast<float>(m_cfg.base_voxel_w > 0 ? m_cfg.base_voxel_w
                                                                   : map_evidence::kDefaultBaseW);
        const double v = m_voxel;
        size_t seeded = 0, dead = 0;
        const auto& pts = m_base_model->points->points;
        const auto& meta = m_base_model->meta;
        for (size_t i = 0; i < pts.size(); ++i) {
            const auto& p = pts[i];
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            const int vx = static_cast<int>(std::floor(p.x / v));
            const int vy = static_cast<int>(std::floor(p.y / v));
            const int vz = static_cast<int>(std::floor(p.z / v));
            const int64_t vk = voxelKey(vx, vy, vz);
            // 同一体素的第 2+ 个点: w 是**体素级**语义, 跟代表点一致。
            auto rep = m_persistency.find(vk);
            if (rep != m_persistency.end()) {
                if (i < m_base_model->meta.size())
                    m_base_model->meta[i].w = wOf(rep->second);
                continue;
            }
            PersistencyVoxel pv;
            pv.from_base = true;
            pv.pi = static_cast<uint32_t>(i);          // 与模型下标对齐: 点就是这一个
            if (i >= m_base_model->meta.size()) continue;
            if (m_base_embedded) {
                const float wf = meta[i].w;            // 工作图已带 w
                const float w = std::min(map_evidence::kMaxW, std::max(0.0f, wf));
                if (!(w > 0.0f)) { ++dead; continue; }  // 理论上不会: 落盘已剔除
                m_base_model->meta[i].w = w;
            } else {
                m_base_model->meta[i].w = w0;            // 原图没 w -> 播种
            }
            setRep(pv, Eigen::Vector3d(p.x, p.y, p.z), vx, vy, vz);   // 代表点 = 该体素的地图点
            pv.sid = ++m_sid_counter;                     // 表面代号
            // 载图门与 provider/store 共用 (mapPointMatchable); 与在线的资格判据是同一个门 (apply 下隔离易变点)。
            pv.promoted = mapPointMatchable(
                m_base_model->meta[i],
                m_cfg.match_w_min > 0 ? static_cast<float>(m_cfg.match_w_min) : 0.0f, m_isolate_volatile);
            pv.was_promoted = pv.promoted;        // 载入时就在目标里的点, 日后退出匹配不再交给重定位器
            if (!pv.promoted) m_excl_changed.insert(vk);
            m_persistency.emplace(vk, pv);
            occSet(vx, vy, vz);
            ++seeded;
        }
        std::cout << "[overlay] base voxels in w ledger: " << seeded
                  << " (dead=" << dead << ", ledger=" << m_persistency.size()
                  << ", embedded_weights=" << (m_base_embedded ? 1 : 0) << ")" << std::endl;
    }
    refreshDiagLocked(PoseStamped());   // 诊断缓存清零 + 发布 (空的) 判死体素快照
}

void OverlayMapMaintainer::addPoint(const PointType& point, uint32_t unit, const Eigen::Vector3f& origin) {
    const Eigen::Vector3d p = point.getVector3fMap().cast<double>();
    // 容量上限: 叠加层长期运行会无限增长。超过上限时整体重置叠加层并告警 —— 底图不动。
    // 2026-12-02 审计 A-8: 只看非底图体素数 (本会话新提交的结构), 重置只丢 overlay 部分。
    if (!m_pending_remove.empty() && m_cfg.max_voxels > 0 &&
        m_overlay_count >= static_cast<size_t>(m_cfg.max_voxels)) compactCells();
    if (m_cfg.max_voxels > 0 && m_overlay_count >= static_cast<size_t>(m_cfg.max_voxels)) {
        for (auto it = m_persistency.begin(); it != m_persistency.end();) {
            if (it->second.from_base) { ++it; continue; }
            killVoxelLocked(it->first, it->second, false);
            it = m_persistency.erase(it);
        }
        // 真正回收工作模型里被删掉的 overlay 点（只做 kDrop 标记会让 points/meta 随重置次数
        // 无限增长）；剩余都是底图条目，同步重映射它们的 pi。
        if (m_base_model && m_base_model->points) {
            auto& pts = m_base_model->points->points;
            auto& meta = m_base_model->meta;
            if (meta.size() < pts.size()) meta.resize(pts.size());
            std::vector<uint8_t> keep(pts.size(), 0);
            for (const auto& kv : m_persistency) {
                if (kv.second.pi < keep.size()) keep[kv.second.pi] = 1;
            }
            std::vector<int32_t> remap(pts.size(), -1);
            size_t out = 0;
            for (size_t i = 0; i < pts.size(); ++i) {
                if (!keep[i]) continue;
                if (out != i) {
                    pts[out] = pts[i];
                    meta[out] = meta[i];
                }
                remap[i] = static_cast<int32_t>(out++);
            }
            pts.resize(out);
            meta.resize(out);
            m_base_model->points->width = static_cast<uint32_t>(out);
            m_base_model->points->height = 1;
            for (auto& kv : m_persistency) {
                if (kv.second.pi < remap.size() && remap[kv.second.pi] >= 0)
                    kv.second.pi = static_cast<uint32_t>(remap[kv.second.pi]);
            }
            // 清理不再对应任何模型点的 dead_base 键（overlay 死点键；底图死键仍在模型里则保留）
            std::unordered_set<int64_t> live_vox;
            live_vox.reserve(out / 4 + 16);
            const double vox = m_voxel > 1e-6 ? m_voxel : 0.3;
            for (size_t i = 0; i < out; ++i) {
                const auto& p = pts[i];
                live_vox.insert(voxelKey(static_cast<int>(std::floor(p.x / vox)),
                                         static_cast<int>(std::floor(p.y / vox)),
                                         static_cast<int>(std::floor(p.z / vox))));
            }
            for (auto it = m_dead_base.begin(); it != m_dead_base.end();) {
                if (live_vox.count(*it) == 0) it = m_dead_base.erase(it);
                else ++it;
            }
            m_dead_dirty = true;
        }
        m_cells.clear();
        m_last_world.reset();
        m_pending_store.clear();
        m_hits.clear();
        m_pending_remove.clear();   // m_cells 已清, 没有几何要回收
        m_overlay_count = 0;
        ++m_revision;
        ++m_target_rev;             // 已升格的点也一起判死: 目标内容变了
        std::cerr << "[OverlayMapMaintainer] overlay reset: reached max_voxels="
                  << m_cfg.max_voxels << std::endl;
    }
    const int vx = static_cast<int>(std::floor(p.x() / m_voxel));
    const int vy = static_cast<int>(std::floor(p.y() / m_voxel));
    const int vz = static_cast<int>(std::floor(p.z() / m_voxel));
    const int64_t vk = voxelKey(vx, vy, vz);
    if (m_persistency.count(vk)) return;      // 这个体素已经有活着的表面 (collectNovel 已经挡掉)
    // 这个体素之前被判死, 现在又真的长出结构: 撤销判死, 否则落盘时会按 m_dead_base 把刚提交的点丢掉。
    if (m_dead_base.erase(vk) != 0) m_dead_dirty = true;
    if (m_dynamic_keys.erase(vk) != 0) m_dynamic_dirty = true;   // 真长出结构: 不再当动态区
    PersistencyVoxel& pv = m_persistency[vk];           // 新表面: 领取新的表面代号, 不继承旧表面的 W
    setRep(pv, p, vx, vy, vz);                         // 代表点 = 提交时的扫描端点
    occSet(vx, vy, vz);
    // w 只存在于模型 meta -> 先把点插进工作图 (以 w=0 初始化), 再投票。
    if (!m_base_model) m_base_model = std::make_shared<MapModel>();
    {
        PointType bp = point;
        VoxelMeta vm;
        vm.w = 0.0f;
        vm.flags = VoxelMeta::kNovel;   // 提交点 (随工作图落盘): 载图门按 match_w_min 卡它, 底图点不卡
        // 已删位置的记录 (任务书 5.1“删除与复现”): 同体素同层复现时继承已确认的变化统计, W 从首票开始,
        // 状态写成待复核 —— 复核前不作锚。
        change_learning::SurfaceState st;
        uint32_t retired = 0;
        if (m_learn.recall(vk, Eigen::Vector3f(bp.x, bp.y, bp.z), st, &retired)) {
            m_free_sid_vk.erase(retired);
            vm.v = st.v;
            if (st.learned() && m_learn.mode() == change_learning::Mode::Apply)
                st.volatile_flag = map_evidence::inheritedVolatileFlag(st.v, st.volatile_flag, m_learn.params());
            // Empty is the last verified state. The next closed occupied
            // visit must count as a flip, not a second consecutive hit.
            if (st.state == map_evidence::OccState::Confirmed) st.state = map_evidence::OccState::Occupied;
            vm.flags = static_cast<uint8_t>(vm.flags | map_evidence::encodeState(st.state) |
                                            (st.volatile_flag ? VoxelMeta::kVolatile : 0));
        }
        m_base_model->push(bp, vm);
        pv.pi = static_cast<uint32_t>(m_base_model->size() - 1);
    }
    // 新结构只在入账时领取一次首票 (任务书 2.1): 满强度的一票, 记在入账的那个单位上。
    const int first = map_evidence::stepTicks(0.0, m_sigma_hit, m_gain_ticks);
    pv.sid = ++m_sid_counter;
    pv.last_frame = static_cast<uint32_t>(m_frame);
    pv.hit_unit = unit;
    pv.counted_unit = unit;
    pv.hit_applied = static_cast<uint16_t>(first);
    pv.has_cnt = true;
    pv.cnt_origin = origin;
    wRef(pv) = map_evidence::ticksToW(first);
    ++m_saverev;
    ++m_w_votes;
    if (m_trace.watching(vk)) {                   // 追踪 (任务书 7.3): 新结构入账
        voxel_trace::Event e;
        e.kind = "new";
        e.vk = vk;
        e.sid = pv.sid;
        e.unit = unit;
        e.map_gen = m_trace_obs.id.map_generation;
        e.session = m_trace_obs.id.session_id;
        e.sensor = m_trace_obs.id.sensor_id;
        e.scan_seq = m_cur_seq;
        e.stamp = m_cur_stamp;
        e.trusted = m_trace_obs.trusted;
        e.label = "NEW";
        e.ticks = first;
        e.w_before = 0.0f;
        e.w_after = wOf(pv);
        e.rev_before = m_revision.load();
        e.rev_after = m_revision.load();
        e.save_before = m_saverev - 1;
        e.save_after = m_saverev;
        m_trace.record(e);
    }
    m_excl_changed.insert(vk);
    refreshEligibilityLocked(vk, pv);

    const int cx = static_cast<int>(std::floor(p.x() / m_cell));
    const int cy = static_cast<int>(std::floor(p.y() / m_cell));
    const int cz = static_cast<int>(std::floor(p.z() / m_cell));
    auto& cell = m_cells[voxelKey(cx, cy, cz)];
    if (!cell) cell.reset(new CloudType());
    PointType q0;
    q0.x = static_cast<float>(p.x());
    q0.y = static_cast<float>(p.y());
    q0.z = static_cast<float>(p.z());
    // Static objects can return at exactly the old coordinates before
    // reclaim(). Reuse that cell entry instead of deleting both copies later.
    const auto pending = m_pending_remove.find(vk);
    if (pending != m_pending_remove.end()) {
        auto& old = pending->second;
        const auto match = std::find_if(old.begin(), old.end(), [&](const PointType& point) {
            return samePointCoords(point, q0);
        });
        if (match != old.end()) {
            old.erase(match);
            if (old.empty()) m_pending_remove.erase(pending);
            ++m_revision;
            return;
        }
    }
    cell->push_back(q0);
    ++m_overlay_count;
    ++m_revision;   // 工作图点集变了。目标没变 -> m_target_rev 不动。
}

// ============================================================================
// 证据链 (2026-12-27, 任务书 4.2、4.3; P2)
//
// 旧路径的两处根因 (W02、W07):
//   - 自由票按 0.10 m 步进、只查采样点所在的体素: 采样间隔 (0.1) 大于近线容差的直径 (0.12),
//     射线从代表点旁边 3 cm 以外经过就可能没有采样点落进 6 cm 球; 靠体素边界的点也查不到。
//   - 命中票与自由票各自按单位门立即生效: 同一单位内先命中后穿透, 穿透被挡住; 先穿透后命中,
//     穿透已经扣分甚至判死 —— 结果取决于帧到达顺序。
//
// 现在: 命中来自扫描端点, 穿透来自写图用的射线, 关系统一由 ray_surface 按精确距离判定;
// 命中即时应用 (每单位每表面一次), 穿透记进聚合器、等单位关闭才应用。
// ============================================================================

void OverlayMapMaintainer::addEvidence(int64_t vk, PersistencyVoxel& v, const ray_surface::Relation& rel,
                                       bool is_hit, const Eigen::Vector3f& origin) {
    if (m_write_area) {
        if (!m_base_model || v.pi >= m_base_model->size()) return;
        const auto& p = m_base_model->points->points[v.pi];
        if (!m_write_area->contains(p.x, p.y, p.z)) return;
    }
    EvSurf& s = m_ev[v.sid];
    s.vk = vk;
    s.sid = v.sid;
    s.origin = origin;
    // 命中和穿透都记进聚合器: 单位关闭时由它裁决 —— 这个单位对这个表面有过可信的同面命中
    // (哪怕 0 格) 就不扣 (W07)。不能只靠账本上的一个标记: 后一个单位的命中会把它覆盖掉。
    m_aggregator.add(m_cur_unit, v.sid, rel, origin);
    m_free_sid_vk[v.sid] = vk;      // 表面代号 -> 体素键: 穿透等单位关闭; 封存的结论也给访问跟踪用
    if (m_trace.watching(vk)) {                   // 追踪 (任务书 7.3): 这个体素收到的证据与投影距离
        voxel_trace::Event e;
        e.kind = "evidence";
        e.vk = vk;
        e.sid = v.sid;
        e.unit = m_cur_unit.value;
        e.scan_seq = m_cur_seq;
        e.stamp = m_cur_stamp;
        e.label = is_hit ? "HIT" : "FREE";
        e.lateral = rel.lateral;
        e.along = rel.along;
        e.ticks = rel.ticks;
        m_trace.record(e);
    }
    if (is_hit) {
        s.hit_seen = true;
        s.hit = std::max(s.hit, rel.ticks);
        return;
    }
    s.free = std::max(s.free, rel.ticks);
}

void OverlayMapMaintainer::observeEndpoints(const PoseStamped& pose, const CloudType::Ptr& scan_body,
                                            std::vector<uint8_t>& same_surface) {
    // 占据证据 = 扫描端点, 记给端点附近 (27 邻域, r_hit 内) 的账本体素, 强度随距离衰减;
    // 只有端点所在的那一层得命中 (W04: 隔着前表面不给后表面加票)。
    // 代价控制: 先按扫描体素分组 (同一扫描体素里的端点共用一组候选), 候选收集用占用位图预筛。
    if (!m_last_world) m_last_world.reset(new CloudType());
    else m_last_world->clear();
    m_groups.clear();
    m_cand.clear();
    if (!scan_body || scan_body->empty()) return;
    const double inv = 1.0 / m_voxel;
    const double r2 = m_r_hit * m_r_hit;
    OccupiedWindow occupied(m_occ);
    for (size_t index = 0; index < scan_body->size(); ++index) {
        const auto& p = scan_body->points[index];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const Eigen::Vector3d e = pose.rot * Eigen::Vector3d(p.x, p.y, p.z) + pose.trans;
        const int vx = static_cast<int>(std::floor(e.x() * inv));
        const int vy = static_cast<int>(std::floor(e.y() * inv));
        const int vz = static_cast<int>(std::floor(e.z() * inv));
        const int64_t vk = voxelKey(vx, vy, vz);
        Group& g = m_groups[vk];
        if (!g.scanned) {
            g.scanned = true;
            g.off = static_cast<uint32_t>(m_cand.size());
            g.n = 0;
            occupied.visit(vx-1, vx+1, vy-1, vy+1, vz-1, vz+1, [&](int nx, int ny, int nz) {
                const int64_t nk = voxelKey(nx, ny, nz);
                auto it = m_persistency.find(nk);
                if (it == m_persistency.end()) return true;
                m_cand.push_back({nk, &it->second, repPoint(it->second, nx, ny, nz)});
                ++g.n;
                if (nx == vx && ny == vy && nz == vz) g.own = true;
                return true;
            });
            if (g.own) {   // 这个扫描体素自己就是账本体素: 每帧记一个点, 供 persistencyCoverage 统计
                PointType q;
                q.x = static_cast<float>(e.x());
                q.y = static_cast<float>(e.y());
                q.z = static_cast<float>(e.z());
                m_last_world->push_back(q);
            }
        }
        if (g.n == 0) continue;
        m_pts.clear();
        m_ray_hits.clear();
        for (uint32_t i = g.off; i < g.off + g.n; ++i) {
            const Cand& cd = m_cand[i];
            if ((e - cd.p).squaredNorm() < r2) {
                m_pts.push_back(cd.p.cast<float>());
                m_ray_hits.push_back(&cd);
            }
        }
        if (m_pts.empty()) continue;
        if (!same_surface.empty()) same_surface[index] = 1;
        // 光心 -> 端点 的射线: 端点层判定要看每个候选沿这束光的深度
        const Eigen::Vector3d d = e - pose.trans;
        const double len = d.norm();
        if (!(len > 1e-6)) continue;
        BeamRay ray;
        ray.origin = pose.trans.cast<float>();
        ray.dir = (d / len).cast<float>();
        ray.range = static_cast<float>(len);
        ray.flags = kBeamValid | kBeamCarve;
        ray_surface::classifyBeamInto(ray, m_pts, m_ray_params, m_rels);
        for (size_t i = 0; i < m_rels.size(); ++i) {
            if (m_rels[i].label != ray_surface::Label::Hit) continue;
            const Cand& hit = *m_ray_hits[i];
            addEvidence(hit.key, *hit.v, m_rels[i], true, ray.origin);
        }
    }
    m_groups.clear();
    m_cand.clear();
}

void OverlayMapMaintainer::carveBeams(const BeamRays& rays) {
    // 自由空间证据: 可雕刻的射线沿途找账本体素 (按 carve_stride 抽样, 相位逐帧轮转), 位图预筛,
    // 再由 ray_surface 按光束到代表点的精确距离判定 —— 没有采样量化, 不随格界翻转 (W02)。
    const int n = static_cast<int>(rays.rays.size());
    if (n == 0) return;
    const int stride = std::max(1, m_cfg.carve_stride);
    const int phase = stride > 1 ? static_cast<int>(m_frame % stride) : 0;
    const double step = std::max(0.02, m_voxel / 3.0);
    const double inv = 1.0 / m_voxel;
    // 采样点离体素面小于这个距离时, 面那一侧的邻格也要查: 代表点离射线 <= r_free, 而采样点沿射线
    // 最多偏离它的投影半个步长。
    const double tol = m_r_free + 0.5 * step + 0.005;
    // m_hits stays unchanged during carving. Query it directly for traversal evidence.
    OccupiedWindow occupied(m_occ);
    // 块级预筛 (2026-12-27 评审第 1 条): 先按 8^3 体素 (2.4 m) 的块沿光束走一遍, 找出有账本体素或候选的
    // 第一块与最后一块, 细采样只覆盖这一段。房间内部的束绝大多数长度都是空的, 逐采样做预筛是地图更新线程
    // 剩下的最大一笔开销。
    const double blk = m_voxel * 8.0;
    m_trav_cand_blocks.clear();
    for (const auto& kv : m_hits) {
        const int64_t vk = kv.first;
        int cx = 0, cy = 0, cz = 0;
        coordsOf(vk, cx, cy, cz);
        m_trav_cand_blocks.insert(voxelKey(floorDiv8(cx), floorDiv8(cy), floorDiv8(cz)));
    }
    // Dead layers are not geometry. Index only their bounded in-memory
    // history against the same beam blocks, including block boundaries.
    struct Missing { visit_tracker::SurfaceKey key; Eigen::Vector3f rep; };
    std::unordered_map<int64_t, std::vector<Missing>> missing;
    if (m_learn.mode() == change_learning::Mode::Apply) {
        m_learn.forEachMissing([&](visit_tracker::SurfaceKey key, const Eigen::Vector3f& p) {
            const double margin = std::min(blk, std::max(m_r_free, m_r_hit));
            auto cell = [&](double x) { return static_cast<int>(std::floor(x / blk)); };
            for (int x = cell(p.x()-margin); x <= cell(p.x()+margin); ++x)
                for (int y = cell(p.y()-margin); y <= cell(p.y()+margin); ++y)
                    for (int z = cell(p.z()-margin); z <= cell(p.z()+margin); ++z)
                        missing[voxelKey(x,y,z)].push_back({key, p});
        });
    }
    std::vector<visit_tracker::SurfaceKey> missing_keys;
    const int carved = (n + stride - 1) / stride;
    m_carve_rays.reserve(static_cast<size_t>(carved));
    m_ray_cand.reserve(64);
    const double inf = std::numeric_limits<double>::infinity();
    for (int i = phase; i < n + phase; i += stride) {
        const BeamRay& r = rays.rays[i % n];
        if (!beamCanCarve(r.flags) || !beamHasEndpoint(r.flags) || (r.flags & kBeamFiltered)) continue;
        const Eigen::Vector3d o = r.origin.cast<double>();
        const Eigen::Vector3d u = r.dir.cast<double>();
        const double len = static_cast<double>(r.range);
        if (!(len > step * 2.) || !std::isfinite(len) || !o.allFinite() || !u.allFinite() ||
            std::abs(u.squaredNorm()-1.) > .001) continue;
        // ---- 块级 DDA: 参数 t 沿单位方向, 位置 = o + t·u ----
        int bx = static_cast<int>(std::floor(o.x() / blk)), by = static_cast<int>(std::floor(o.y() / blk)),
            bz = static_cast<int>(std::floor(o.z() / blk));
        const int sx = u.x() > 0.0 ? 1 : -1, sy = u.y() > 0.0 ? 1 : -1, sz = u.z() > 0.0 ? 1 : -1;
        double t_max_x = u.x() != 0.0 ? ((bx + (sx > 0 ? 1 : 0)) * blk - o.x()) / u.x() : inf;
        double t_max_y = u.y() != 0.0 ? ((by + (sy > 0 ? 1 : 0)) * blk - o.y()) / u.y() : inf;
        double t_max_z = u.z() != 0.0 ? ((bz + (sz > 0 ? 1 : 0)) * blk - o.z()) / u.z() : inf;
        const double t_dx = u.x() != 0.0 ? blk / std::fabs(u.x()) : inf;
        const double t_dy = u.y() != 0.0 ? blk / std::fabs(u.y()) : inf;
        const double t_dz = u.z() != 0.0 ? blk / std::fabs(u.z()) : inf;
        double t_enter = 0.0, first_t = -1.0, last_t = -1.0;
        missing_keys.clear();
        m_pts.clear();
        for (int iter = 0; iter < 512 && t_enter < len; ++iter) {
            const int64_t bk = voxelKey(bx, by, bz);
            if (!missing.empty()) {
                const auto group = missing.find(bk);
                if (group != missing.end()) for (const auto& p : group->second) {
                    const Eigen::Vector3d v = p.rep.cast<double>() - o;
                    if (v.cross(u).squaredNorm() > std::max(m_r_free*m_r_free, m_r_hit*m_r_hit)) continue;
                    // Repeated block entries are harmless: the unit takes the strongest vote.
                    missing_keys.push_back(p.key);
                    m_pts.push_back(p.rep);
                }
            }
            if (m_occ_cnt.count(bk) != 0 || m_trav_cand_blocks.count(bk) != 0) {
                const double t_exit = std::min(t_max_x, std::min(t_max_y, t_max_z));
                if (first_t < 0.0) first_t = t_enter;
                last_t = t_exit;
            }
            if (t_max_x < t_max_y && t_max_x < t_max_z) {
                bx += sx; t_enter = t_max_x; t_max_x += t_dx;
            } else if (t_max_y < t_max_z) {
                by += sy; t_enter = t_max_y; t_max_y += t_dy;
            } else {
                bz += sz; t_enter = t_max_z; t_max_z += t_dz;
            }
        }
        if (!missing_keys.empty()) {
            ray_surface::classifyBeamInto(r, m_pts, m_ray_params, m_rels);
            for (size_t j = 0; j < missing_keys.size(); ++j) {
                const auto& rel = m_rels[j];
                if (rel.label != ray_surface::Label::Free && rel.label != ray_surface::Label::Hit) continue;
                const auto key = missing_keys[j];
                if (m_write_area && !m_write_area->contains(m_pts[j].x(), m_pts[j].y(), m_pts[j].z())) continue;
                // A hit vetoes a free ray. Only collectNovel can create geometry.
                if (m_cur_unit.kind == view_voting::VoteUnit::Session ||
                    m_cur_unit.kind == view_voting::VoteUnit::Day) {
                    auto& ev = m_ev[key.sid];
                    ev.vk = key.voxel;
                    ev.sid = key.sid;
                    if (rel.label == ray_surface::Label::Hit) ev.hit_seen = true;
                    else ev.free = std::max(ev.free, rel.ticks);
                } else {
                    m_aggregator.add(m_cur_unit, key.sid, rel, r.origin);
                }
            }
        }
        if (first_t < 0.0) continue;                     // 整束光不经过任何有东西的块
        // 细采样从第一块入口前 (一步 + 容差) 到最后一块出口后 (一步 + 容差), 与逐采样预筛的结论相同。
        const double d0 = std::max(step, first_t - tol - step);
        const double d1 = std::min(len, last_t + tol + step);
        const Eigen::Vector3d du = u * step;
        Eigen::Vector3d q = o + du * (d0 / step);
        m_ray_cand.clear();
        int prev_x0 = 1, prev_x1 = 0, prev_y0 = 1, prev_y1 = 0, prev_z0 = 1, prev_z1 = 0;
        int last_vx = std::numeric_limits<int>::max(), last_vy = 0, last_vz = 0;
        for (double d = d0; d < d1; d += step, q += du) {
            const int vx = static_cast<int>(std::floor(q.x() * inv));
            const int vy = static_cast<int>(std::floor(q.y() * inv));
            const int vz = static_cast<int>(std::floor(q.z() * inv));
            if (vx != last_vx || vy != last_vy || vz != last_vz) {   // 换了体素才查一次候选表
                last_vx = vx; last_vy = vy; last_vz = vz;
                if (!m_hits.empty()) {
                    const auto key = voxelKey(vx, vy, vz);
                    if (m_hits.count(key)) m_traversed.insert(key);
                }
            }
            // 预筛按采样点在体素里的位置决定查哪几侧的邻格, 每个采样点都要做。
            const double fx = q.x() - vx * m_voxel, fy = q.y() - vy * m_voxel, fz = q.z() - vz * m_voxel;
            const int ax0 = (fx < tol) ? -1 : 0, ax1 = (fx > m_voxel - tol) ? 1 : 0;
            const int ay0 = (fy < tol) ? -1 : 0, ay1 = (fy > m_voxel - tol) ? 1 : 0;
            const int az0 = (fz < tol) ? -1 : 0, az1 = (fz > m_voxel - tol) ? 1 : 0;
            const int x0 = vx + ax0, x1 = vx + ax1, y0 = vy + ay0, y1 = vy + ay1;
            const int z0 = vz + az0, z1 = vz + az1;
            // Consecutive samples frequently cover the same cells. The traversal
            // check above is independent and must still run for each new voxel.
            if (x0 >= prev_x0 && x1 <= prev_x1 && y0 >= prev_y0 && y1 <= prev_y1 &&
                z0 >= prev_z0 && z1 <= prev_z1) continue;
            occupied.visit(x0, x1, y0, y1, z0, z1, [&](int nx, int ny, int nz) {
                if (nx >= prev_x0 && nx <= prev_x1 && ny >= prev_y0 && ny <= prev_y1 &&
                    nz >= prev_z0 && nz <= prev_z1) return true;
                const int64_t nk = voxelKey(nx, ny, nz);
                for (const auto& rc : m_ray_cand)
                    if (rc.first == nk) return true;
                auto it = m_persistency.find(nk);
                if (it != m_persistency.end()) m_ray_cand.emplace_back(nk, &it->second);
                return true;
            });
            prev_x0 = x0; prev_x1 = x1; prev_y0 = y0; prev_y1 = y1; prev_z0 = z0; prev_z1 = z1;
        }
        if (!m_hits.empty()) m_carve_rays.push_back(r);
        if (m_ray_cand.empty()) continue;
        m_pts.clear();
        for (const auto& rc : m_ray_cand) {
            int cx = 0, cy = 0, cz = 0;
            coordsOf(rc.first, cx, cy, cz);
            m_pts.push_back(repPoint(*rc.second, cx, cy, cz).cast<float>());
        }
        ray_surface::classifyBeamInto(r, m_pts, m_ray_params, m_rels);
        for (size_t k = 0; k < m_rels.size(); ++k) {
            if (m_rels[k].label != ray_surface::Label::Free) continue;
            addEvidence(m_ray_cand[k].first, *m_ray_cand[k].second, m_rels[k], false, r.origin);
        }
    }
}

bool OverlayMapMaintainer::unitIndependent(const PersistencyVoxel& v, const Eigen::Vector3f& origin,
                                           uint32_t unit) const {
    // 一个单位对一个表面是不是新的独立观测 (只用于 view 单位; frame / session / day 是兼容模式,
    // 语义保持原样 —— 每个单位各记一次):
    //   - 光心相对上一次计入时有 >= view_min_trans 的基线: 是 (持久工作图设计 5.2);
    //   - 原地旋转产生的新视角 (任务书 4.1: 30° 是新的计票单位): 同一个光心位置上对同一个面
    //     至多再确认一次 —— 来回旋转不反复确认同一面。
    if (v.counted_unit == unit) return true;
    if (m_unit_kind != view_voting::VoteUnit::View) return true;
    if (!v.has_cnt) return true;
    if (reachedByBaseline(v.cnt_origin, origin)) return true;
    return !v.rot_used;
}

bool OverlayMapMaintainer::reachedByBaseline(const Eigen::Vector3f& last_origin,
                                             const Eigen::Vector3f& origin) const {
    const double min_trans = m_cfg.view_min_trans > 0.0 ? m_cfg.view_min_trans : 0.2;
    return (origin - last_origin).cast<double>().norm() + 1e-9 >= min_trans;
}

void OverlayMapMaintainer::applyHits(uint32_t unit) {
    for (auto& kv : m_ev) {
        EvSurf& s = kv.second;
        if (!s.hit_seen) continue;
        auto it = m_persistency.find(s.vk);
        if (it == m_persistency.end() || it->second.sid != s.sid) continue;
        PersistencyVoxel& v = it->second;
        v.last_frame = static_cast<uint32_t>(m_frame);
        if (v.hit_unit != unit) {
            if (!unitIndependent(v, s.origin, unit)) continue;
            v.hit_unit = unit;        // 这个单位有可信的同面命中 (哪怕 0 格): 这个单位不再扣分
            v.hit_applied = 0;
        }
        if (s.hit <= v.hit_applied) continue;      // 每个单位每个表面只应用最强的一次 (更强时补差)
        const int delta = s.hit - v.hit_applied;
        // 饱和后的命中仍是观测证据，但不会改变工作图，不应触发整图重写。
        if (wOf(v) < map_evidence::kMaxW) {
            const float w_before = wOf(v);
            const uint64_t save_before = m_saverev;
            wRef(v) = map_evidence::applyHit(wOf(v), delta);
            ++m_saverev;
            if (m_trace.watching(s.vk)) {
                voxel_trace::Event e;
                e.kind = "hit";
                e.vk = s.vk;
                e.sid = v.sid;
                e.unit = unit;
                e.scan_seq = m_cur_seq;
                e.stamp = m_cur_stamp;
                e.label = "HIT";
                e.ticks = delta;
                e.w_before = w_before;
                e.w_after = wOf(v);
                e.save_before = save_before;
                e.save_after = m_saverev;
                m_trace.record(e);
            }
        }
        ++m_w_votes;
        v.hit_applied = static_cast<uint16_t>(s.hit);
        markCounted(v, s.origin, unit);
        refreshEligibilityLocked(s.vk, v);
    }
}

void OverlayMapMaintainer::markCounted(PersistencyVoxel& v, const Eigen::Vector3f& origin, uint32_t unit) {
    if (v.has_cnt && v.counted_unit == unit) {
        v.cnt_origin = origin;       // 同一个单位里再计入: 只刷新光心, 不动 rot_used (它只由换单位那一记决定)
        return;
    }
    const bool by_baseline = v.has_cnt && reachedByBaseline(v.cnt_origin, origin);
    const bool first = !v.has_cnt;
    v.counted_unit = unit;
    v.has_cnt = true;
    v.cnt_origin = origin;
    v.rot_used = !first && !by_baseline;      // 原地旋转出的单位: 这个光心位置上的那一次额外确认已经用掉
}

void OverlayMapMaintainer::applyFreeResults(const view_voting::UnitKey& u, bool timed_out, bool complete) {
    (void)timed_out;   // 超时封存不单独丢弃穿透: 只有证据不完整才丢 (见下)
    m_aggregator.seal(u, [&](const view_voting::UnitResult& r) {
        // W keeps direct hits. V needs a complete observation unit in either direction.
        if (complete && r.kind == view_voting::UnitResult::Kind::Hit) feedVisitsLocked(r);
        if (r.kind != view_voting::UnitResult::Kind::Free) return;   // 这个单位对这个表面有过可信的同面命中
        // 超时封存 (视角长期不变): 只在证据不完整时丢弃穿透 (持久工作图设计 5.2)
        if (!complete) return;                 // 这个单位有观测被丢弃: 不接受孤立的负票
        feedVisitsLocked(r);
        const auto sv = m_free_sid_vk.find(r.surface);
        if (sv == m_free_sid_vk.end()) return;
        const int64_t vk = sv->second;
        auto it = m_persistency.find(vk);
        if (it == m_persistency.end() || it->second.sid != r.surface) return;   // 新表面不背旧账
        PersistencyVoxel& v = it->second;
        if (v.hit_applied && v.hit_unit == u.value) return;
        if (v.has_free && v.free_unit == u.value) return;
        if (v.counted_unit != u.value && !unitIndependent(v, r.origin, u.value)) return;
        v.free_unit = u.value;
        v.has_free = true;
        markCounted(v, r.origin, u.value);
        const float w_before = wOf(v);
        const uint64_t save_before = m_saverev;
        wRef(v) = map_evidence::applyFree(wOf(v), -r.net_ticks);   // 减到 0 以下归零 = 判死
        ++m_saverev;      // 衰减/判死也是 w 变化
        if (m_trace.watching(vk)) {
            voxel_trace::Event e;
            e.kind = "free";
            e.vk = vk;
            e.sid = v.sid;
            e.unit = u.value;
            e.label = "FREE";
            e.ticks = -static_cast<int>(r.net_ticks);
            e.w_before = w_before;
            e.w_after = wOf(v);
            e.save_before = save_before;
            e.save_after = m_saverev;
            e.reason = complete ? "unit_complete" : "unit_incomplete";
            m_trace.record(e);
        }
        ++m_w_decays;
        refreshEligibilityLocked(vk, v);   // 跌破门限: 退出匹配 (W08); 判死的那一笔在 killVoxelLocked 里
        if (!(wOf(v) > 0.0f)) {
            killVoxelLocked(vk, v, true);
            m_persistency.erase(it);
        }
    });
    // 表面代号 -> 体素键 的映射不在这里删 (2026-12-27 评审后续): 同一个表面的穿透可能在更新的单位里还挂着,
    // 关掉一个单位就删, 那个表面最后一次被看到的负票就丢了 (连续观测时会被新证据重新填上, 只有离开视野前
    // 的最后一票丢)。它随账本条目的生死增删 (addPoint / killVoxelLocked / setBaseMap)。
}

void OverlayMapMaintainer::sealDueUnits(const obs_ledger::ObservationRef& obs) {
    // 单位的关闭 (任务书 4.1; 持久工作图设计 5.2):
    //   - 被更新的同类单位取代, 且它的观测都已处理 (已处理水位不小于它的最大序号);
    //   - 视角持续 kUnitIdleSealS 不变 (从它的第一个观测算起, 例如机器人停下): 封存。只对 view 单位 ——
    //     session / day 是兼容模式, 封存之后同一会话剩下的观测都会被当成迟到, 所以它们只被下一个会话 / 第二天取代;
    //   frame 单位一帧一个, 处理完立即关闭。已封存的单位拒绝迟到的证据。
    //   关之前核对证据完整性: 有观测被丢弃 (回执记下的单位, 或序号区间里的) 就不接受孤立的负票。
    //   没有任何证据的单位 (那一帧看到的都是还没入账的新结构) 不在聚合器里, 但在 m_unit_info 里登记过:
    //   也要按同样的条件关掉, 否则它的登记永远留着 (P2 时只是漏一点内存; P3 起访问跟踪按它核对水位, 块会关不掉)。
    const uint32_t settled = m_ledger.settledWatermark();
    std::vector<view_voting::UnitKey> keys = m_aggregator.openUnitKeys();
    {
        std::unordered_set<view_voting::UnitKey, view_voting::UnitKey::Hash> open(keys.begin(), keys.end());
        for (const auto& kv : m_unit_info)
            if (!open.count(kv.first)) keys.push_back(kv.first);
    }
    pruneIncompleteLocked();
    for (const view_voting::UnitKey& u : keys) {
        auto ui = m_unit_info.find(u);
        if (ui == m_unit_info.end()) continue;
        const UnitInfo info = ui->second;
        bool close = false, timed_out = false;
        const size_t k = static_cast<size_t>(u.kind);
        if (u.kind == view_voting::VoteUnit::Frame) {
            close = true;
        } else if (k < 4u && m_newest_unit_value[k] > u.value && settled >= info.max_seq) {
            close = true;
        } else if (u.kind == view_voting::VoteUnit::View && obs.stamp - info.first_stamp > kUnitIdleSealS) {
            close = true;
            timed_out = true;
        }
        if (!close) continue;
        const bool complete = !unitIncompleteLocked(u) && m_ledger.countDropped(info.min_seq, info.max_seq) == 0;
        applyFreeResults(u, timed_out, complete);
        m_unit_info.erase(u);
    }
}

void OverlayMapMaintainer::markIncomplete(const view_voting::UnitKey& u) {
    std::lock_guard<std::mutex> lk(m_incomplete_mu);
    if (m_incomplete.insert(u).second) {
        m_incomplete_order.push_back(u);
        while (m_incomplete_order.size() > 4096) {      // 有界: 丢最早的 (那种单位多半早就关了)
            m_incomplete.erase(m_incomplete_order.front());
            m_incomplete_order.pop_front();
        }
    }
}

bool OverlayMapMaintainer::unitIncompleteLocked(const view_voting::UnitKey& u) {
    std::lock_guard<std::mutex> lk(m_incomplete_mu);
    return m_incomplete.count(u) != 0;
}

void OverlayMapMaintainer::pruneIncompleteLocked() {
    // 已经不在等关闭的单位 (封存过的) 不用再记。持主锁时调用; 小锁是叶子锁。
    std::lock_guard<std::mutex> lk(m_incomplete_mu);
    for (auto it = m_incomplete_order.begin(); it != m_incomplete_order.end();) {
        if (m_unit_info.count(*it) == 0) {
            m_incomplete.erase(*it);
            it = m_incomplete_order.erase(it);
        } else {
            ++it;
        }
    }
}

bool OverlayMapMaintainer::passedThrough(const Eigen::Vector3f& p) const {
    // 这个位置有没有被本帧可雕刻的射线干净地穿过 (光束到点 <= r_free, 且在回波之前)。
    const int64_t vk = voxelKey(static_cast<int>(std::floor(p.x() / m_voxel)),
                                static_cast<int>(std::floor(p.y() / m_voxel)),
                                static_cast<int>(std::floor(p.z() / m_voxel)));
    if (m_traversed.count(vk) == 0) return false;
    const Eigen::Vector3d w = p.cast<double>();
    for (const BeamRay& r : m_carve_rays) {
        const Eigen::Vector3d o = r.origin.cast<double>();
        const Eigen::Vector3d u = r.dir.cast<double>();
        const double s = (w - o).dot(u);
        if (!(s > 0.0) || !(s < static_cast<double>(r.range) - m_ray_params.end_guard)) continue;
        if ((w - o - s * u).norm() < m_r_free) return true;
    }
    return false;
}

bool OverlayMapMaintainer::candidateIndependent(const CandidateVoxel& c, const Eigen::Vector3f& origin,
                                                const Eigen::Vector3f& surface, uint32_t unit) const {
    (void)surface;
    // 与表面的判据相同 (见 unitIndependent): view 单位下, 有基线的新视角, 或者同一光心位置上的
    // 那一次原地旋转确认; 其余单位是兼容模式, 每个单位各算一次。
    if (c.last_unit == unit) return true;
    if (m_unit_kind != view_voting::VoteUnit::View) return true;
    if (!c.has_origin) return true;
    if (reachedByBaseline(c.origin, origin)) return true;
    return !c.rot_used;
}

void OverlayMapMaintainer::coordsOf(int64_t vk, int& vx, int& vy, int& vz) {
    vx = static_cast<int>((vk >> 42) & 0x1FFFFF);
    if (vx & 0x100000) vx -= 0x200000;
    vy = static_cast<int>((vk >> 21) & 0x1FFFFF);
    if (vy & 0x100000) vy -= 0x200000;
    vz = static_cast<int>(vk & 0x1FFFFF);
    if (vz & 0x100000) vz -= 0x200000;
}

void OverlayMapMaintainer::beginPersistencySession() {
    m_legacy_clock.newSession();   // 旧入口的 session 计数; 流水线的会话号来自采集端
    std::cout << "[OverlayMapMaintainer] new session (legacy unit clock)" << std::endl;
}


// ============================================================================
// w 证据模型 (2026-11-27, 移植 ELite 式 5/6; docs/architecture/SCHEME_PERSISTENT_MAP.md §3)
//
// 旧模型: 命中 = 扫描端点**落在体素里** +8; free = 射线采样点**落在体素里** -8。
// 体素 0.3m 下这两条硬边界一个太松一个太紧: free 票对从墙前 30cm 内掠过的射线全记满,
// 命中票却只认"端点与地图点同体素" —— 今天的扫描与地图差几厘米 (跨体素) 就拿不到命中。
// 实机 (2026-11-27 02:39 起): 沿走廊跑 3 分钟判死 1.06 万个底图点, 23 分钟 1.6 万个,
// fitness 持续下降; 而 cov_base (对未剔除的底图) 始终是平的 —— 不是地图变差, 是自更新
// 的"删除"侧在过度删除。
//
// ELite (Gil et al., ICRA 2025) 的做法 (见 slam_core/map_evidence.h 的 stepTicks): 证据强度随"观测到地图点
// 的距离"指数衰减, 远了趋于中性; 关联用最近邻而不是体素包含。移植要点:
//   占据证据 (扫描端点):  端点附近 r_hit = 1.2σ_hit 内的**每个**账本体素各记一次
//                         (ELite 的 k 近邻)。σ_hit 的默认值让证据恰好在 inlier_dist 处
//                         归零: 账本的"命中"与匹配器的"内点"是同一个距离判据。
//   自由证据 (射线采样点): 采样点必须从地图点 r_free = 1.2σ_free (voxel/6 -> 6cm) 内经过。
//                         σ 小, free 证据就够不着真实墙面 —— ELite 用 2.5cm 也是这个道理
//                         (我们是在线、每视角一票, 直接照搬 2.5cm 则鬼影删不掉: 仿真验证)。
//   累加: 对数几率域 (式 6); w=128 即 ELite 的 ε 初值 0.5。
//   每个计票单位 (frame/view/session/day) 每个体素最多一票, 同一帧取最强的那次观测。
// 二维仿真 (走廊, 行驶 40m, 200 个视角): 7 种 ±15cm 偏移下墙体判死 0 (旧模型每种偏移
// 死 168~175 个); 墙前 0.5m 的鬼影在第 54~189 个视角被删。
// ============================================================================

void OverlayMapMaintainer::resolveSigmas() {
    const double v = m_cfg.voxel > 0 ? m_cfg.voxel : 0.3;
    // σ_hit: 1.2σ = voxel (= inlier_dist) -> 命中判据与匹配器内点判据一致
    m_sigma_hit = m_cfg.persistency_sigma_hit > 0 ? m_cfg.persistency_sigma_hit : v * (5.0 / 6.0);
    // σ_free: voxel/6 -> 只有贴着地图点经过的射线才算自由证据
    m_sigma_free = m_cfg.persistency_sigma_free > 0 ? m_cfg.persistency_sigma_free : v / 6.0;
    m_r_hit = 1.2 * m_sigma_hit;
    m_r_free = 1.2 * m_sigma_free;
    // 判定用的参数与这里同源 (任务书 4.3 第 3 条: 沿用原参数)。回波前一个体素内不出自由证据,
    // 与旧采样路径的终点 (d < len − voxel) 一致。
    m_ray_params.sigma_hit = m_sigma_hit;
    m_ray_params.sigma_free = m_sigma_free;
    m_ray_params.end_guard = std::max(0.30, m_voxel);
    m_ray_params.gain_ticks = m_gain_ticks;
}

namespace {
inline int signExtend21(int64_t v) { return static_cast<int>(v & 0x100000 ? v - 0x200000 : v); }
} // namespace

void OverlayMapMaintainer::occSet(int vx, int vy, int vz) {
    const int64_t bk = voxelKey(floorDiv8(vx), floorDiv8(vy), floorDiv8(vz));
    std::array<uint64_t, 8>& w = m_occ[bk];
    const int idx = ((vx & 7) * 8 + (vy & 7)) * 8 + (vz & 7);
    if (((w[idx >> 6] >> (idx & 63)) & 1u) == 0u) ++m_occ_cnt[bk];   // 块级预筛用: 这一块里有几个账本体素
    w[idx >> 6] |= (uint64_t(1) << (idx & 63));
}

void OverlayMapMaintainer::occClear(int vx, int vy, int vz) {
    const int64_t bk = voxelKey(floorDiv8(vx), floorDiv8(vy), floorDiv8(vz));
    auto it = m_occ.find(bk);
    if (it == m_occ.end()) return;
    const int idx = ((vx & 7) * 8 + (vy & 7)) * 8 + (vz & 7);
    if (((it->second[idx >> 6] >> (idx & 63)) & 1u) == 0u) return;   // 本来就没占
    it->second[idx >> 6] &= ~(uint64_t(1) << (idx & 63));
    auto cit = m_occ_cnt.find(bk);
    if (cit != m_occ_cnt.end() && --cit->second == 0u) m_occ_cnt.erase(cit);
}

void OverlayMapMaintainer::setRep(PersistencyVoxel& v, const Eigen::Vector3d& p,
                                  int vx, int vy, int vz) const {
    auto mm = [this](double d) {
        return static_cast<uint16_t>(std::max(0L, std::min(65535L, std::lround(d * 1000.0))));
    };
    v.rx = mm(p.x() - vx * m_voxel);
    v.ry = mm(p.y() - vy * m_voxel);
    v.rz = mm(p.z() - vz * m_voxel);
}

Eigen::Vector3d OverlayMapMaintainer::repPoint(const PersistencyVoxel& v,
                                               int vx, int vy, int vz) const {
    return Eigen::Vector3d(vx * m_voxel + 0.001 * v.rx,
                           vy * m_voxel + 0.001 * v.ry,
                           vz * m_voxel + 0.001 * v.rz);
}




void OverlayMapMaintainer::refreshEligibilityLocked(int64_t vk, PersistencyVoxel& v) {
    if (!m_base_model || !m_base_model->points || v.pi >= m_base_model->points->size() ||
        v.pi >= m_base_model->meta.size())
        return;
    // 匹配资格与载图门是同一个判据 (mapPointMatchable): 在线与重启后一致 (W08)。
    // match_w_min = 0 只关闭新点的附加门, 保留 64/255 的基础门 (任务书 2.2);
    // 旧的"入账即进匹配目标"要显式打开兼容开关 (默认关)。apply 下带 kVolatile 的点不进目标。
    const VoxelMeta& meta = m_base_model->meta[v.pi];
    bool ok = mapPointMatchable(meta, m_cfg.match_w_min > 0 ? static_cast<float>(m_cfg.match_w_min) : 0.0f,
                                m_isolate_volatile);
    // The legacy switch relaxes the first weight threshold for new points
    // only. Never bypass death, exclusion or volatile isolation.
    if (!ok && m_cfg.legacy_match_w_min_zero_immediate && m_cfg.match_w_min <= 0 &&
        !v.from_base && map_evidence::isUnitW(meta.w) && meta.w > 0 &&
        !(meta.flags & (VoxelMeta::kDead | VoxelMeta::kDrop)) &&
        !(m_isolate_volatile && (meta.flags & VoxelMeta::kVolatile))) ok = true;
    if (ok == v.promoted) return;
    if (m_trace.watching(vk)) {                   // 追踪 (任务书 7.3): 匹配资格的翻转
        voxel_trace::Event e;
        e.kind = "eligibility";
        e.vk = vk;
        e.sid = v.sid;
        e.unit = m_cur_unit.value;
        e.scan_seq = m_cur_seq;
        e.stamp = m_cur_stamp;
        e.w_before = meta.w;
        e.w_after = meta.w;
        e.v_before = meta.v;
        e.v_after = meta.v;
        e.promoted_before = v.promoted;
        e.promoted_after = ok;
        e.reason = ok ? "promoted" : "demoted";
        m_trace.record(e);
    }
    v.promoted = ok;
    if (ok) v.was_promoted = true;
    const PointType& r = m_base_model->points->points[v.pi];
    if (ok) {
        // 升格: store 增量 (流水线 Lifelong 任务取走) + 通知 (帧边界进 provider)。
        m_pending_store[vk] = r;
    } else {
        // 降格 (跌破门限、被隔离、判死): store 删除增量 + 通知。点仍在工作图里 (判死的除外, 它按 m_dead_base 丢)。
        m_pending_store.erase(vk);
        if (!m_pending_erase) m_pending_erase.reset(new CloudType());
        m_pending_erase->push_back(r);
    }
    ++m_target_rev;   // 目标里的点集变了: 目标缓存失效 (工作图点集没变, m_revision 不动)
    m_excl_changed.insert(vk);
    EligibilityChange c;
    c.map_generation = m_elig_gen.load();
    c.voxel = vk;
    c.surface = v.sid;
    c.point = Eigen::Vector3d(r.x, r.y, r.z);
    c.normal = r.getNormalVector3fMap();
    c.w = wOf(v);
    c.matchable = ok;
    publishEligibilityLocked(c);
}

void OverlayMapMaintainer::refreshAllEligibilityLocked() {
    for (auto& entry : m_persistency) {
        refreshEligibilityLocked(entry.first, entry.second);
    }
}

void OverlayMapMaintainer::setVolatilityMode(change_learning::Mode mode) {
    std::lock_guard<std::recursive_mutex> lk(m_mu);
    if (!m_learn.setMode(mode)) return;
    m_visits.discardOpen();
    m_visits_started = false;
    m_isolate_volatile = (mode == change_learning::Mode::Apply);
    if (!m_persistency.empty()) ++m_target_rev;  // invalidate cached anchor masks across modes
    refreshAllEligibilityLocked();       // apply 下带 kVolatile 的点退出匹配; 离开 apply 时恢复
    refreshDiagLocked(PoseStamped());
}

change_learning::SurfaceState OverlayMapMaintainer::stateOfLocked(const PersistencyVoxel& v) const {
    change_learning::SurfaceState st;
    if (!m_base_model || v.pi >= m_base_model->meta.size()) return st;
    const VoxelMeta& meta = m_base_model->meta[v.pi];
    st.v = map_evidence::isUnitW(meta.v) ? meta.v : 0.5f;
    st.state = map_evidence::decodeState(meta.flags);
    st.volatile_flag = (meta.flags & VoxelMeta::kVolatile) != 0;
    return st;
}

void OverlayMapMaintainer::writeStateLocked(PersistencyVoxel& v, const change_learning::SurfaceState& st) {
    if (!m_base_model || v.pi >= m_base_model->meta.size()) return;
    VoxelMeta& meta = m_base_model->meta[v.pi];
    meta.v = st.v;
    meta.flags = static_cast<uint8_t>((meta.flags & ~(VoxelMeta::kOccStateMask | VoxelMeta::kVolatile)) |
                                      map_evidence::encodeState(st.state) |
                                      (st.volatile_flag ? VoxelMeta::kVolatile : 0));
}

void OverlayMapMaintainer::closeDueVisitsLocked() {
    // 离开已证的块: 等在它里面开始的单位都封存了才关 (任务书 4.2: 关访问前核对水位)。
    // 还没到水位的块下一帧 update 会再提出来 (far_odom 还在); 机器人回来了它就继续这一次访问。
    for (const visit_tracker::BlockKey b : m_visits.takeClosing()) {
        const uint32_t last = m_visits.lastSeq(b);
        bool ready = true;
        for (const auto& kv : m_unit_info) {
            if (kv.first.kind == view_voting::VoteUnit::Session ||
                kv.first.kind == view_voting::VoteUnit::Day) continue;
            if (kv.second.min_seq >= m_visit_floor && kv.second.min_seq <= last) {
                ready = false;
                break;
            }
        }
        if (!ready) continue;
        const visit_tracker::ClosedBlock cb = m_visits.close(b);
        commitVisitLocked(cb);   // off 仍需处理已提交锚点的暂停与恢复，Learner 自行屏蔽学习
    }
}

void OverlayMapMaintainer::commitVisitLocked(const visit_tracker::ClosedBlock& cb) {
    for (const visit_tracker::Conclusion& c : cb.conclusions) {
        auto it = m_persistency.find(c.surface.voxel);
        if (it == m_persistency.end() || it->second.sid != c.surface.sid) {
            m_learn.settleMissing(c, cb.trusted_entry);
            continue;
        }
        PersistencyVoxel& v = it->second;
        if (cb.trusted_entry && !c.conflict && c.observed == map_evidence::OccState::Occupied &&
            v.anchor_suspended) {
            v.anchor_suspended = false;
            if (v.promoted) ++m_target_rev;
        }
        change_learning::SurfaceState io = stateOfLocked(v);
        const change_learning::SurfaceState before = io;
        if (!m_learn.commit(c.surface, c, cb.trusted_entry, io)) continue;
        if (m_learn.mode() != change_learning::Mode::Apply) continue;
        if (v.promoted) ++m_target_rev;  // anchor mask or Q may change without crossing the W gate
        if (io.v == before.v && io.state == before.state && io.volatile_flag == before.volatile_flag)
            continue;                       // 只置了冲突标记: meta 没变, 不推进落盘版本
        writeStateLocked(v, io);
        ++m_saverev;                       // 只变 V 也算落盘版本变化
        refreshEligibilityLocked(c.surface.voxel, v);   // 易变位的翻转可能改变匹配资格
    }
}

void OverlayMapMaintainer::feedVisitsLocked(const view_voting::UnitResult& r) {
    if (r.unit.kind == view_voting::VoteUnit::Session || r.unit.kind == view_voting::VoteUnit::Day) return;
    const auto ui = m_unit_info.find(r.unit);
    if (ui == m_unit_info.end() || ui->second.min_seq < m_visit_floor) return;
    feedVisitSurfaceLocked(static_cast<uint32_t>(r.surface), r.kind == view_voting::UnitResult::Kind::Hit,
                           ui->second.first_pose);
}

void OverlayMapMaintainer::feedVisitSurfaceLocked(uint32_t sid, bool hit, const Eigen::Vector2f& origin) {
    const auto sv = m_free_sid_vk.find(sid);
    if (sv == m_free_sid_vk.end()) return;
    const visit_tracker::SurfaceKey key{sv->second, sid};
    auto it = m_persistency.find(key.voxel);
    Eigen::Vector3f rep;
    if (it != m_persistency.end() && it->second.sid == sid) {
        if (m_learn.mode() == change_learning::Mode::Off &&
            stateOfLocked(it->second).state != map_evidence::OccState::Confirmed) return;
        int cx = 0, cy = 0, cz = 0;
        coordsOf(key.voxel, cx, cy, cz);
        rep = repPoint(it->second, cx, cy, cz).cast<float>();
        if (!hit && !it->second.anchor_suspended) {
            auto& live = it->second;
            live.anchor_suspended = true;
            if (live.promoted &&
                stateOfLocked(live).state == map_evidence::OccState::Confirmed) ++m_target_rev;
        }
    } else if (!m_learn.missingPosition(key, rep)) return;
    m_visits.add(visit_tracker::blockOf(rep.x(), rep.y()), key, hit, origin);
}

bool OverlayMapMaintainer::keepMatchable(CloudType::Ptr& cloud, std::vector<float>& w,
                                         std::vector<float>& q, std::vector<uint8_t>& anchor) const {
    // 建目标时用 (跟踪线程 / 后台建目标线程): 按账本写 w 与旁算通道 (observe 下用旁算的 V), 并原地删掉
    // 不可匹配的点 (判死、跌破门限、apply 下被隔离的易变点)。账本外的点 (注入的关键帧里没有对应体素的)
    // 按默认底图权值保留, 与 annotateCloudWithW 一致。
    w.clear();
    q.clear();
    anchor.clear();
    if (!cloud || m_voxel <= 0.0) return false;
    std::lock_guard<std::recursive_mutex> lk(m_mu);
    const float w_default = static_cast<float>(m_cfg.base_voxel_w > 0 ? m_cfg.base_voxel_w
                                                                      : map_evidence::kDefaultBaseW);
    const float commit_min_w = m_cfg.match_w_min > 0 ? static_cast<float>(m_cfg.match_w_min) : 0.0f;
    const float anchor_min_w = static_cast<float>(m_cfg.persistency_anchor);
    const bool isolate = m_isolate_volatile;
    CloudType& c = *cloud;
    size_t keep = 0;
    w.reserve(c.points.size());
    q.reserve(c.points.size());
    anchor.reserve(c.points.size());
    for (size_t i = 0; i < c.points.size(); ++i) {
        const auto& p = c.points[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const int64_t vk = voxelKey(static_cast<int>(std::floor(p.x / m_voxel)),
                                    static_cast<int>(std::floor(p.y / m_voxel)),
                                    static_cast<int>(std::floor(p.z / m_voxel)));
        if (m_dead_base.count(vk) != 0) continue;                 // 判死: 不进目标
        auto it = m_persistency.find(vk);
        float wi = w_default;
        float qi = 0.0f;
        uint8_t ai = 0;
        if (it != m_persistency.end()) {
            // 桥接会冻结 anchor 并据此授权写图，只有诊断 Q 可以使用 observe 的试算状态。
            const auto committed = stateOfLocked(it->second);
            const auto st = m_learn.view({vk, it->second.sid}, committed);
            const uint8_t flags = m_base_model && it->second.pi < m_base_model->meta.size()
                                      ? m_base_model->meta[it->second.pi].flags
                                      : static_cast<uint8_t>(it->second.from_base ? 0 : VoxelMeta::kNovel);
            const bool conflict = it->second.anchor_suspended || (isolate && st.conflict);
            const auto elig = map_evidence::classify(flags, wOf(it->second), committed.v, commit_min_w,
                                                     anchor_min_w, m_learn.params(), isolate, conflict);
            if (elig == map_evidence::Eligibility::Dead || elig == map_evidence::Eligibility::Unmatchable) continue;
            wi = wOf(it->second);
            qi = map_evidence::anchorQ(wi, map_evidence::encodeState(st.state), st.v);
            ai = (elig == map_evidence::Eligibility::Anchor) ? 1u : 0u;
        }
        c.points[keep] = p;
        w.push_back(wi);
        q.push_back(qi);
        anchor.push_back(ai);
        ++keep;
    }
    c.points.resize(keep);
    c.width = static_cast<uint32_t>(keep);
    c.height = 1;
    return true;
}


void OverlayMapMaintainer::killVoxelLocked(int64_t vk, PersistencyVoxel& v, bool dynamic_evidence) {
    const bool from_base = v.from_base;
    // 已删位置的记录 (任务书 5.1“删除与复现”): 移除几何前把 V、状态转交给有界内存, 同层复现时继承。
    if (m_base_model && v.pi < m_base_model->meta.size() &&
        ((dynamic_evidence && m_learn.mode() == change_learning::Mode::Apply) ||
         map_evidence::decodeState(m_base_model->meta[v.pi].flags) != map_evidence::OccState::Unknown)) {
        int cx = 0, cy = 0, cz = 0;
        coordsOf(vk, cx, cy, cz);
        const uint32_t retired = m_learn.remember({vk, v.sid}, stateOfLocked(v),
                                                  repPoint(v, cx, cy, cz).cast<float>());
        if (retired) m_free_sid_vk.erase(retired);
        m_free_sid_vk[v.sid] = vk;
    } else {
        m_free_sid_vk.erase(v.sid);
    }
    m_learn.forget({vk, v.sid});
    // 2026-12-02: 已经在目标里的点死了 -> 目标内容变了, 目标缓存要重建 (重建时判死快照把它剔掉)。
    // 2026-12-27: 退出匹配也发通知 (provider / store 里的点要删), 由 refreshEligibilityLocked 统一做。
    // 2026-12-02: 判死的统一出口 (free 证据归零 / 帧龄衰减 / 容量重置)。先写 meta 再动账本:
    // wRef 指向共享工作图的 meta[pi], 调用方 erase 账本条目后 v 就悬空了。
    wRef(v) = 0.0f;
    if (m_base_model && v.pi < m_base_model->meta.size())
        m_base_model->meta[v.pi].flags |= VoxelMeta::kDrop;
    ++m_saverev;      // 判死改变了要写出的点集 (以前漏了这一笔)
    refreshEligibilityLocked(vk, v);
    occClear(signExtend21(vk >> 42), signExtend21((vk >> 21) & 0x1FFFFF), signExtend21(vk & 0x1FFFFF));
    // 判死 = 工作图里这个体素上的点不再参与匹配、落盘时丢弃。底图点和
    // 提交进工作图的点 (不论是否已升格) 都要记: 后者除了在 m_cells 里回收, 还有一份
    // 拷贝已经追加进工作图 (addPoint -> m_base_model), 不记就会在落盘时
    // 按 base_voxel_w 复活 (见 annotateBaseWeightsRange)。
    m_dead_base.insert(vk);
    m_dead_dirty = true;
    m_excl_changed.insert(vk);
    if (!from_base) {
        // 精确记录被删的点: 同体素回收前可能已长出新点, 不能按 voxel key 一起删.
        PointType dead;
        if (m_base_model && v.pi < m_base_model->size()) {
            dead = m_base_model->points->points[v.pi];
        } else {
            const int vx = signExtend21(vk >> 42);
            const int vy = signExtend21((vk >> 21) & 0x1FFFFF);
            const int vz = signExtend21(vk & 0x1FFFFF);
            const Eigen::Vector3d rp = repPoint(v, vx, vy, vz);
            dead.x = static_cast<float>(rp.x());
            dead.y = static_cast<float>(rp.y());
            dead.z = static_cast<float>(rp.z());
        }
        m_pending_remove[vk].push_back(dead);
        // 记录"这里曾经有叠加层结构、后来被 free 证据删掉"的位置, 供动态点剔除。
        if (dynamic_evidence && m_cfg.dynamic_enabled) {
            m_dynamic_keys[vk] = static_cast<uint32_t>(m_frame);
            m_dynamic_dirty = true;
        }
    }
}

void OverlayMapMaintainer::decayStaleOverlayLocked() {
    const uint32_t age = static_cast<uint32_t>(std::max(0, m_cfg.decay_frames));
    for (const auto& kv : m_cells) {
        if (!kv.second) continue;
        for (const auto& p : kv.second->points) {
            const int64_t vk = voxelKey(static_cast<int>(std::floor(p.x / m_voxel)),
                                        static_cast<int>(std::floor(p.y / m_voxel)),
                                        static_cast<int>(std::floor(p.z / m_voxel)));
            auto it = m_persistency.find(vk);
            if (it == m_persistency.end() || it->second.from_base) continue;
            if (!sameRepresentative(it->second, p)) continue;  // 同体素旧死点
            // last_frame <= 当前帧 (它只会被写成当时的 m_frame), uint32 减法不会回绕
            if (static_cast<uint32_t>(m_frame) - it->second.last_frame <= age) continue;
            killVoxelLocked(vk, it->second, false);
            m_persistency.erase(it);
        }
    }
}

void OverlayMapMaintainer::compactCells() {
    // 批量回收: 把已删除体素的点从 m_cells 移除, 空分块删除。
    // 只在 pending 达到阈值时调用 (摊还成本), 语义 = "@w 降到 0 就去除"。
    if (m_pending_remove.empty()) return;
    size_t removed = 0;
    for (auto it = m_cells.begin(); it != m_cells.end();) {
        auto& cell = it->second;
        if (!cell) { it = m_cells.erase(it); continue; }
        auto& pts = cell->points;
        size_t keep = 0;
        for (size_t i = 0; i < pts.size(); ++i) {
            const auto& p = pts[i];
            const int vx = static_cast<int>(std::floor(p.x / m_voxel));
            const int vy = static_cast<int>(std::floor(p.y / m_voxel));
            const int vz = static_cast<int>(std::floor(p.z / m_voxel));
            const auto pit = m_pending_remove.find(voxelKey(vx, vy, vz));
            bool dead = false;
            if (pit != m_pending_remove.end()) {
                for (const auto& d : pit->second) {
                    if (samePointCoords(d, p)) { dead = true; break; }
                }
            }
            if (dead) { ++removed; continue; }
            pts[keep++] = pts[i];
        }
        pts.resize(keep);
        cell->width = static_cast<uint32_t>(keep);
        it = (keep == 0) ? m_cells.erase(it) : std::next(it);
    }
    if (m_overlay_count >= removed) m_overlay_count -= removed;
    else m_overlay_count = 0;
    m_pending_remove.clear();
    if (removed > 0) ++m_revision;
}

int OverlayMapMaintainer::persistencyTicksAt(const Eigen::Vector3d& p) const {
    float w = 0.0f;
    return persistencyWAt(p, w) ? map_evidence::wToTicks(w) : -1;
}

bool OverlayMapMaintainer::persistencyWAt(const Eigen::Vector3d& p, float& w) const {
    const int64_t vk = voxelKey(static_cast<int>(std::floor(p.x() / m_voxel)),
                                static_cast<int>(std::floor(p.y() / m_voxel)),
                                static_cast<int>(std::floor(p.z() / m_voxel)));
    auto it = m_persistency.find(vk);
    if (it == m_persistency.end()) return false;
    w = wOf(it->second);
    return true;
}

void OverlayMapMaintainer::annotateCloudWithW(const CloudType& cloud,
                                              std::vector<float>& w) const {
    w.assign(cloud.points.size(), 0.0f);
    if (m_voxel <= 0.0) return;
    const float w_default = static_cast<float>(m_cfg.base_voxel_w > 0 ? m_cfg.base_voxel_w
                                                                      : map_evidence::kDefaultBaseW);
    std::lock_guard<std::recursive_mutex> lk(m_mu);
    for (size_t i = 0; i < cloud.points.size(); ++i) {
        const auto& p = cloud.points[i];
        const int64_t vk = voxelKey(static_cast<int>(std::floor(p.x / m_voxel)),
                                    static_cast<int>(std::floor(p.y / m_voxel)),
                                    static_cast<int>(std::floor(p.z / m_voxel)));
        if (m_dead_base.count(vk) != 0) continue;          // 判死: w=0
        auto it = m_persistency.find(vk);
        w[i] = (it == m_persistency.end()) ? w_default : wOf(it->second);
    }
}

obs_ledger::ObservationRef OverlayMapMaintainer::nextObservation(const PoseStamped& pose, bool trusted) {
    // 旧入口的观测身份: 序号自增, 单位由维护器自己的视角跟踪器按这个位姿给出。
    // 流水线不走这里 —— 它在采集线程上生成身份和单位 (任务书 4.1)。
    std::lock_guard<std::recursive_mutex> lk(m_mu);
    obs_ledger::ObservationRef o;
    o.id.map_generation = m_ledger_gen;
    o.id.session_id = m_ledger_session;
    o.id.sensor_id = 0;
    o.id.scan_seq = ++m_legacy_seq;
    o.stamp = pose.time;
    const uint32_t view = m_legacy_view.onScan(pose.rot, pose.trans);
    const std::pair<uint32_t, uint32_t> sd = m_legacy_clock.onScan(pose.time);
    o.unit = view_voting::unitFor(m_unit_kind, view, o.id.scan_seq, sd.first, pose.time);
    o.trusted = trusted;
    return o;
}

// ---- 指定体素的逐项追踪 (任务书 7.3; 2026-12-27) ----
void OverlayMapMaintainer::setTraceVoxels(const std::vector<Eigen::Vector3d>& world) {
    std::vector<int64_t> keys;
    const double v = m_voxel > 0.0 ? m_voxel : 0.3;
    for (const Eigen::Vector3d& p : world) {
        if (!p.allFinite()) continue;
        keys.push_back(voxelKey(static_cast<int>(std::floor(p.x() / v)), static_cast<int>(std::floor(p.y() / v)),
                                static_cast<int>(std::floor(p.z() / v))));
    }
    m_trace.setKeys(keys);
    m_trace_before.assign(m_trace.keys().size(), TraceSnap{});
}

OverlayMapMaintainer::TraceSnap OverlayMapMaintainer::traceSnapOf(int64_t vk) const {
    TraceSnap s;
    auto it = m_persistency.find(vk);
    if (it == m_persistency.end() || !m_base_model || it->second.pi >= m_base_model->meta.size()) return s;
    const PersistencyVoxel& v = it->second;
    const VoxelMeta& meta = m_base_model->meta[v.pi];
    s.w = meta.w;
    s.v = meta.v;
    s.state = static_cast<uint8_t>(meta.flags & 0x30);
    s.promoted = v.promoted;
    s.sid = v.sid;
    s.alive = true;
    return s;
}

namespace {
const char* submitResultName(obs_ledger::SubmitResult r) {
    switch (r) {
        case obs_ledger::SubmitResult::Accepted: return "accepted";
        case obs_ledger::SubmitResult::Duplicate: return "duplicate";
        case obs_ledger::SubmitResult::VoidUntrusted: return "void_untrusted";
        case obs_ledger::SubmitResult::VoidBeyondWatermark: return "void_beyond_watermark";
        case obs_ledger::SubmitResult::VoidStaleGeneration: return "void_stale_generation";
        case obs_ledger::SubmitResult::LateSealedUnit: return "late_sealed_unit";
        default: return "?";
    }
}
}  // namespace

void OverlayMapMaintainer::traceObservationStart(const obs_ledger::ObservationRef& obs,
                                                 const Eigen::Vector2d& pose_xy) {
    if (!m_trace.enabled()) return;
    m_trace.beginObservation();
    m_trace_obs = obs;
    voxel_trace::Event e;
    e.kind = "obs";
    e.unit = obs.unit.value;
    e.map_gen = obs.id.map_generation;
    e.session = obs.id.session_id;
    e.sensor = obs.id.sensor_id;
    e.scan_seq = obs.id.scan_seq;
    e.stamp = obs.stamp;
    e.trusted = obs.trusted;
    e.visit = m_visits.closedCount();
    const uint64_t bk = visit_tracker::blockOf(pose_xy.x(), pose_xy.y());
    e.block_x = static_cast<int32_t>(bk >> 32);
    e.block_y = static_cast<int32_t>(bk & 0xffffffffu);
    e.rev_before = m_revision.load();
    e.save_before = m_saverev.load();
    m_trace.record(e);
    const auto& keys = m_trace.keys();
    for (size_t i = 0; i < keys.size(); ++i) m_trace_before[i] = traceSnapOf(keys[i]);
}

void OverlayMapMaintainer::traceObservationEnd(const obs_ledger::ObservationRef& obs,
                                               const Eigen::Vector2d& pose_xy) {
    if (!m_trace.enabled()) return;
    const auto& keys = m_trace.keys();
    const uint64_t bk = visit_tracker::blockOf(pose_xy.x(), pose_xy.y());
    for (size_t i = 0; i < keys.size(); ++i) {
        const TraceSnap& b = m_trace_before[i];
        const TraceSnap a = traceSnapOf(keys[i]);
        if (!b.alive && !a.alive) continue;        // 这个体素在账本里没有条目: 这一帧与它无关
        voxel_trace::Event e;
        e.kind = "voxel";
        e.vk = keys[i];
        e.sid = a.alive ? a.sid : b.sid;
        e.unit = obs.unit.value;
        e.visit = m_visits.closedCount();
        e.block_x = static_cast<int32_t>(bk >> 32);
        e.block_y = static_cast<int32_t>(bk & 0xffffffffu);
        e.map_gen = obs.id.map_generation;
        e.session = obs.id.session_id;
        e.sensor = obs.id.sensor_id;
        e.scan_seq = obs.id.scan_seq;
        e.stamp = obs.stamp;
        e.w_before = b.w;
        e.w_after = a.alive ? a.w : 0.0f;           // 这一帧里判死: 之后是 0
        e.v_before = b.v;
        e.v_after = a.alive ? a.v : b.v;
        e.state_before = b.state;
        e.state_after = a.alive ? a.state : b.state;
        e.promoted_before = b.promoted;
        e.promoted_after = a.alive ? a.promoted : false;
        e.rev_before = m_revision.load();
        e.rev_after = m_revision.load();
        e.save_before = m_saverev.load();
        e.save_after = m_saverev.load();
        if (!a.alive && b.alive) e.reason = "dead_after";
        m_trace.record(e);
    }
}

void OverlayMapMaintainer::traceRejected(const obs_ledger::ObservationRef& obs, obs_ledger::SubmitResult res) {
    if (!m_trace.enabled()) return;
    m_trace.beginObservation();
    voxel_trace::Event e;
    e.kind = "rejected";
    e.unit = obs.unit.value;
    e.map_gen = obs.id.map_generation;
    e.session = obs.id.session_id;
    e.sensor = obs.id.sensor_id;
    e.scan_seq = obs.id.scan_seq;
    e.stamp = obs.stamp;
    e.trusted = obs.trusted;
    e.reason = submitResultName(res);
    m_trace.record(e);
}

obs_ledger::SubmitResult OverlayMapMaintainer::submitObservationLocked(
        const PoseStamped& pose, const obs_ledger::ObservationRef& obs, const CloudType::Ptr& scan_body,
        const std::shared_ptr<const BeamRays>& rays, const MatchResult* match) {
    // 唯一入口 (地图更新线程)。先过台账: 同一扫描只记一次 (W05)。
    const Eigen::Vector2d trace_xy(pose.trans.x(), pose.trans.y());
    const obs_ledger::SubmitResult res = m_ledger.submit(obs);
    if (res != obs_ledger::SubmitResult::Accepted) {            // 重复 / 过期 / 作废: 不处理
        traceRejected(obs, res);
        return res;
    }
    if (!scan_body || scan_body->empty()) {
        m_ledger.noteCommitted(obs.id);
        return res;
    }
    if (m_aggregator.sealed(obs.unit)) {           // 迟到: 这个单位已经封存 (例如视角持续 60 s 后机器人还停着)
        m_ledger.noteCommitted(obs.id);
        traceRejected(obs, obs_ledger::SubmitResult::LateSealedUnit);
        return obs_ledger::SubmitResult::LateSealedUnit;
    }
    if (!obs.trusted) {                            // 过桥/漂移期: 不写、不雕刻, 避免污染地图
        m_low_count = 0;
        m_ledger.noteCommitted(obs.id);
        traceRejected(obs, obs_ledger::SubmitResult::VoidUntrusted);
        return res;
    }
    m_write_area = obs.area;
    traceObservationStart(obs, trace_xy);
    ++m_frame;
    m_novel_votes = 0;
    m_novel_committed = 0;
    const uint32_t unit = obs.unit.value;
    m_cur_unit = obs.unit;
    m_cur_seq = obs.id.scan_seq;
    m_cur_stamp = obs.stamp;
    {
        const size_t k = static_cast<size_t>(obs.unit.kind);
        if (k < 4u) m_newest_unit_value[k] = std::max(m_newest_unit_value[k], obs.unit.value);
        UnitInfo& info = m_unit_info[obs.unit];     // 等待关闭的单位: 记下这次观测 (第一个观测的时刻是超时基准)
        if (!info.opened) {
            info.opened = true;
            info.first_stamp = obs.stamp;
            info.first_pose = Eigen::Vector2f(static_cast<float>(pose.trans.x()), static_cast<float>(pose.trans.y()));
        }
        info.min_seq = std::min(info.min_seq, obs.id.scan_seq);
        info.max_seq = std::max(info.max_seq, obs.id.scan_seq);
        info.last_stamp = obs.stamp;
    }
    // 变化学习 (任务书 4.1、5.1): 每个可信观测推进访问跟踪 —— 启动 / 跟踪中断后恢复时重启 (打开的访问丢弃,
    // 恢复处所在的块没有离开证明), 累计里程判离开, 离开已证的块核对水位后关闭并把结论交给学习器。
    {
        const double px = pose.trans.x(), py = pose.trans.y();
        const bool interrupted = m_visit_interrupt.exchange(false);
        if (!m_visits_started || interrupted) {
            m_visit_floor = obs.id.scan_seq;
            m_visits.restart(px, py);
            m_visits_started = true;
        }
        const auto jumps = m_visits.interrupts();
        m_visits.update(px, py, obs.stamp);
        if (m_visits.interrupts() != jumps) m_visit_floor = obs.id.scan_seq;
        closeDueVisitsLocked();
        m_visits.noteObservation(px, py, obs.id.scan_seq);
    }

    // 1) 命中: 扫描端点附近的账本体素
    m_ev.clear();
    // With delta_min >= r_hit the endpoint search is a subset of the novel
    // search. A point within r_hit is already known to be on an existing surface.
    // No representative is removed or moved before collectNovel. Never reuse
    // these flags for a pose-graph replay or a smaller novelty radius.
    std::vector<uint8_t> same_surface;
    if (scan_body && (!m_cfg.pose_graph || m_write_area) && m_cfg.delta_min >= m_r_hit && m_r_hit > 0)
        same_surface.resize(scan_body->size());
    observeEndpoints(pose, scan_body, same_surface);
    // 2) 穿透与遮挡: 写图用的射线 (车体系 -> 世界系)。没有射线就不出自由证据 (只支持命中)。
    m_traversed.clear();
    m_carve_rays.clear();
    BeamRays world;
    if (rays && !rays->rays.empty()) {
        world = toWorld(*rays, pose.rot, pose.trans);
        carveBeams(world);
    }
    // 3) 命中即时应用 (每个单位每个表面只应用最强的一次)
    // A day or session is a W budget, not a viewpoint. Aggregate this
    // scan's hit-over-free result; VisitTracker still requires a baseline.
    if (obs.unit.kind == view_voting::VoteUnit::Session || obs.unit.kind == view_voting::VoteUnit::Day) {
        const bool complete = !unitIncompleteLocked(obs.unit);
        for (const auto& kv : m_ev) {
            const auto& e = kv.second;
            if (complete && (e.hit_seen || e.free > 0))
                feedVisitSurfaceLocked(e.sid, e.hit_seen, pose.trans.head<2>().cast<float>());
        }
    }
    applyHits(unit);
    // 4) 新结构沉淀: 与 fitness 解耦, 只看几何证据
    if (!m_cfg.pose_graph || m_write_area) {
        collectNovel(pose, scan_body, unit, &world, true, same_surface);
        m_low_count = 0;
    }
    // 5) 能关闭的单位: 应用它的穿透
    sealDueUnits(obs);
    m_ledger.noteCommitted(obs.id);
    traceObservationEnd(obs, trace_xy);

    if (m_cfg.pose_graph && !m_write_area) {
        // L13: 变化关键帧缓冲, fitness 恢复或达阈值时 flush (GTSAM 位姿图平滑)
        const double fitness = match ? match->fitness : 1.0;
        if (fitness >= m_cfg.fitness_trigger) {
            m_low_count = 0;
            if (!m_buf.empty()) flushBuffer();
        } else if (++m_low_count >= m_cfg.min_confirm) {
            const double moved = m_have_last ? (pose.trans - m_last_add).norm() : 1e9;
            if (moved >= m_cfg.min_keyframe_dist) {
                KfBuf k;
                k.pose = pose;
                k.body = scan_body;
                k.unit = unit;
                k.rays = rays;
                m_buf.push_back(std::move(k));
                m_last_add = pose.trans;
                m_have_last = true;
                if (static_cast<int>(m_buf.size()) >= std::max(2, m_cfg.pg_min_keyframes)) flushBuffer();
            }
        }
    }

    // 帧龄衰减兜底 (默认关: w 模型已取代硬删): 只扫叠加几何, 每 16 帧一次。
    if (!m_write_area && m_cfg.decay_frames > 0 && (m_frame % 16) == 0) decayStaleOverlayLocked();
    m_write_area.reset();
    return res;
}

// 实时帧和结算帧都要推进证据计数，否则整批结算共用一个视角和射线采样相位。



// 新结构沉淀: 与 fitness 解耦.
// 新增点没有对应点, 不进 fitness 的分子/分母, 所以"环境变了"不一定会让 fitness 下降;
// 反过来 fitness 低也可能只是稀疏/遮挡. 判据只看几何证据:
//   1) 离底图 > delta_min (防"双层墙"), 底图同体素直接跳过(不解 KD);
//   2) 单帧同体素只算一个候选点;
//   3) 26 邻域最小簇 novel_min_cluster, 滤掉孤立噪点;
//   4) 按 persistency_unit 计票, 够 persist_hits 才写入.
void OverlayMapMaintainer::collectNovel(const PoseStamped& pose, const CloudType::Ptr& body, uint32_t unit,
                                         const BeamRays* world, bool current,
                                         const std::vector<uint8_t>& same_surface) {
    // 新结构沉淀: 与 fitness 解耦。判据只看几何证据:
    //   1) 离**活着的**表面 > delta_min (同一个面 <= r_hit 不算新; 沿同一条结构挪了位置、落在
    //      (r_hit, delta_min] 的是替换候选, 至少三个独立基线确认); 候选查询只看账本, 判死的点不再挡住原位重建 (W03);
    //   2) 单帧同体素只算一个候选点; 26 邻域最小簇 novel_min_cluster, 滤掉孤立噪点;
    //   3) 按独立视角计数, 够 persist_hits 才入账, 入账只给一次首票 (W01);
    //   4) 可靠的穿透取消未确认的候选; 遮挡不算失败。
    if (!body || body->empty()) return;
    const int persist = std::max(1, m_cfg.persist_hits);
    const int min_cluster = m_cfg.novel_min_cluster;
    const double dmin = std::max(0.0, m_cfg.delta_min);

    // 候选表只增不减会让长期运行内存无界: 每 600 帧清一次"很久没再看到"的候选.
    if (m_frame % 600 == 0 && !m_hits.empty()) {
        for (auto it = m_hits.begin(); it != m_hits.end();) {
            if (m_frame - it->second.last_frame > 600) it = m_hits.erase(it);
            else ++it;
        }
    }

    struct Novel {
        PointType p;
        uint32_t paired_sid = 0;
        int cx = 0, cy = 0, cz = 0;
    };
    std::unordered_map<int64_t, Novel> novel;
    novel.reserve(body->size() / 4 + 16);
    // Index physical first returns once. A downsampled centroid alone cannot prove a displacement.
    std::unordered_multimap<int64_t, const BeamRay*> endpoints;
    if (world && dmin > m_r_hit) {
        endpoints.reserve(world->rays.size());
        for (const auto& ray : world->rays) {
            if (!(ray.flags & kBeamCarve) || !(ray.flags & kBeamValid) || !(ray.range > 0)) continue;
            const Eigen::Vector3f end = ray.origin + ray.range * ray.dir;
            if (!end.allFinite()) continue;
            endpoints.emplace(voxelKey(int(std::floor(end.x()/m_voxel)), int(std::floor(end.y()/m_voxel)),
                                       int(std::floor(end.z()/m_voxel))), &ray);
        }
    }
    // 整帧扫描的体素集合: 最小簇按它算. 已经沉淀/被底图覆盖的部分同样是"邻居".
    std::unordered_set<int64_t> scan_voxels;
    if (min_cluster > 1) scan_voxels.reserve(body->size());
    OccupiedWindow occupied(m_occ);
    const double inv = 1.0 / m_voxel;
    const int nv = std::min(3, std::max(0, static_cast<int>(std::ceil(dmin * inv))));
    const double same = std::min(m_r_hit, dmin);
    m_dbg_scan = 0; m_dbg_seen = 0; m_dbg_base = 0; m_dbg_kd = 0; m_dbg_cluster = 0;
    for (size_t index = 0; index < body->size(); ++index) {
        const auto& p = body->points[index];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        ++m_dbg_scan;
        const Eigen::Vector3d w = pose.rot * Eigen::Vector3d(p.x, p.y, p.z) + pose.trans;
        if (m_write_area && !m_write_area->contains(w.x(), w.y(), w.z())) continue;
        const int cx = static_cast<int>(std::floor(w.x() / m_voxel));
        const int cy = static_cast<int>(std::floor(w.y() / m_voxel));
        const int cz = static_cast<int>(std::floor(w.z() / m_voxel));
        const int64_t vk = voxelKey(cx, cy, cz);
        if (min_cluster > 1) scan_voxels.insert(vk);
        if (novel.find(vk) != novel.end()) continue;                         // 同帧同体素只留一个点
        auto lit = m_persistency.find(vk);
        if (lit != m_persistency.end()) {
            lit->second.last_frame = static_cast<uint32_t>(m_frame);         // 已有活着的表面: 刷新存活
            if (lit->second.from_base) ++m_dbg_base; else ++m_dbg_seen;
            continue;
        }
        if (!same_surface.empty() && same_surface[index]) { ++m_dbg_kd; continue; }
        int64_t near_vk = 0;
        double d = std::numeric_limits<double>::max();
        // Preserve the original reciprocal-based neighborhood at voxel boundaries.
        const int x = int(std::floor(w.x() * inv)), y = int(std::floor(w.y() * inv));
        const int z = int(std::floor(w.z() * inv));
        occupied.visit(x-nv, x+nv, y-nv, y+nv, z-nv, z+nv, [&](int nx, int ny, int nz) {
            const auto nk = voxelKey(nx, ny, nz);
            const auto it = m_persistency.find(nk);
            if (it == m_persistency.end()) return true;
            const double dist = (repPoint(it->second, nx, ny, nz) - w).norm();
            if (dist < d) { d = dist; near_vk = nk; }
            return d > same;  // same surface: no replacement or new vote possible
        });
        if (d <= same) { ++m_dbg_kd; continue; }                            // 同一个面
        Novel n;
        if (d <= dmin) {
            const auto& old = m_persistency.at(near_vk);
            const auto& p0 = m_base_model->points->points[old.pi];
            if (m_write_area && !m_write_area->contains(p0.x,p0.y,p0.z)) continue;
            const Eigen::Vector3f offset = w.cast<float>() - p0.getVector3fMap();
            const auto range = endpoints.equal_range(vk);
            for (auto it = range.first; it != range.second; ++it) {
                const auto& ray = *it->second;
                if ((ray.origin + ray.range * ray.dir - w.cast<float>()).norm() > 0.10f) continue;
                const float along = offset.dot(ray.dir);
                if (std::abs(along) <= m_r_hit || (offset - along * ray.dir).norm() > m_r_free) continue;
                n.paired_sid = old.sid;
                break;
            }
            if (!n.paired_sid) { ++m_dbg_kd; continue; }
        }
        n.p.intensity = std::isfinite(p.intensity) ? p.intensity : 0.f;
        const Eigen::Vector3f normal = pose.rot.cast<float>() * p.getNormalVector3fMap();
        n.p.getNormalVector3fMap().setZero();
        if (normal.allFinite() && normal.squaredNorm() > 1e-8f)
            n.p.getNormalVector3fMap() = normal.normalized();
        n.p.x = static_cast<float>(w.x());
        n.p.y = static_cast<float>(w.y());
        n.p.z = static_cast<float>(w.z());
        n.cx = cx;
        n.cy = cy;
        n.cz = cz;
        novel.emplace(vk, n);
    }
    // [诊断] 每 100 帧打一次分支计数 (退出匹配的账本体素数、变化学习的计数)
    auto log_status = [&]() {
        if (m_frame % 100 != 0) return;
        size_t unmatchable = 0;
        for (const auto& kv : m_persistency)
            if (!kv.second.promoted) ++unmatchable;
        size_t replacements = 0;
        for (const auto& kv : m_hits) if (kv.second.paired_sid) ++replacements;
        const change_learning::Learner::Stats st = m_learn.stats();
        const uint32_t m_vol_learned = st.learned, m_vol_volatile = st.volatile_n, m_vol_conflict = st.conflicts;
        std::cout << "[maint] scan=" << m_dbg_scan
                  << " seen=" << m_dbg_seen
                  << " base=" << m_dbg_base
                  << " kd=" << m_dbg_kd
                  << " cand=" << novel.size()
                  << " cluster_rej=" << m_dbg_cluster
                  << " votes=" << m_novel_votes
                  << " commits=" << m_novel_committed
                  << " replace=" << replacements
                  << " dead_base=" << m_dead_base.size()
                   << " unmatchable=" << unmatchable
                   << " vol=" << change_learning::modeName(m_learn.mode())
                   << " learned=" << m_vol_learned << " volatile=" << m_vol_volatile
                   << " conflict=" << m_vol_conflict
                   << " visits=" << m_visits.openBlocks() << "/" << m_visits.closedCount()
                   << " tomb=" << st.tombstones << std::endl;
    };

    const Eigen::Vector3f origin = pose.trans.cast<float>();
    for (const auto& kv : novel) {
        const Novel& n = kv.second;
        if (min_cluster > 1) {
            int cnt = 0;
            for (int dx = -1; dx <= 1; ++dx)
                for (int dy = -1; dy <= 1; ++dy)
                    for (int dz = -1; dz <= 1; ++dz)
                        if (scan_voxels.count(voxelKey(n.cx + dx, n.cy + dy, n.cz + dz))) ++cnt;
            if (cnt < min_cluster) { ++m_dbg_cluster; continue; }   // 孤立点/散点: 不是结构
        }
        // 这一帧看到了这个候选 (它的端点就在扫描里): 与已有表面的规则一致 —— 同一单位里有命中的面
        // 不被穿透扣分, 所以本帧不再用"有光束从旁边经过"取消它 (箱子棱边上的点会被斜后方那束光
        // 误判, 27 个点只剩 26 个)。可靠的穿透只取消这一帧没再看到的旧候选 (见循环之后)。
        const Eigen::Vector3f s(n.p.x, n.p.y, n.p.z);
        CandidateVoxel& cand = m_hits[kv.first];
        if (cand.paired_sid != n.paired_sid ||
            (n.paired_sid && cand.has_origin && (cand.first_pos - s).norm() > 0.1f))
            cand = CandidateVoxel{};
        if (!cand.has_origin) {
            cand.paired_sid = n.paired_sid;
            cand.first_pos = s;
        }
        const bool baseline = !n.paired_sid || !cand.has_origin || reachedByBaseline(cand.origin, origin);
        if (baseline && (!cand.has_origin || cand.last_unit != unit) && candidateIndependent(cand, origin, s, unit)) {
            if (cand.votes < 0xFFFF) ++cand.votes;
            cand.last_unit = unit;
            const bool by_baseline = cand.has_origin && reachedByBaseline(cand.origin, origin);
            const bool first = !cand.has_origin;
            cand.rot_used = !first && !by_baseline;
            cand.origin = origin;
            cand.has_origin = true;
            ++m_novel_votes;
        }
        cand.last_frame = m_frame;
        cand.pos = s;
        if (cand.votes >= static_cast<uint32_t>(n.paired_sid ? std::max(3, persist) : persist)) {
            // The legacy capacity reset deletes the entire overlay. A scoped write
            // cannot authorize such a reset, even when the new point itself is local.
            if (m_write_area && m_cfg.max_voxels > 0 &&
                m_overlay_count >= static_cast<size_t>(m_cfg.max_voxels)) continue;
            m_hits.erase(kv.first);
            addPoint(n.p, unit, origin);   // 只给一次首票, 之前的出现不补投
            ++m_novel_committed;
        }
    }
    // 可靠的穿透取消未确认的候选 (遮挡不算失败): 这一帧没再看到、位置上又有光束干净地穿过的旧候选。
    for (auto it = m_hits.begin(); it != m_hits.end() && current;) {
        const auto& p = it->second.pos;
        if (m_write_area && !m_write_area->contains(p.x(), p.y(), p.z())) { ++it; continue; }
        if (it->second.last_frame != m_frame && passedThrough(it->second.pos))
            it = m_hits.erase(it);
        else
            ++it;
    }
    log_status();
}

void OverlayMapMaintainer::flushBuffer() {
    if (m_buf.empty()) return;
    optimizePoses();
    for (auto& k : m_buf) {
        BeamRays world;
        if (k.rays) world = toWorld(*k.rays, k.pose.rot, k.pose.trans);
        collectNovel(k.pose, k.body, k.unit, &world, false);
    }
    m_buf.clear();
}

void OverlayMapMaintainer::optimizePoses() {
#ifdef USE_GTSAM
    const int n = static_cast<int>(m_buf.size());
    if (n < 2) return;
    using gtsam::symbol_shorthand::X;
    auto toPose = [](const PoseStamped& p) {
        return gtsam::Pose3(gtsam::Rot3(p.rot), gtsam::Point3(p.trans.x(), p.trans.y(), p.trans.z()));
    };
    gtsam::NonlinearFactorGraph graph;
    gtsam::Values init;
    for (int i = 0; i < n; ++i) init.insert(X(i), toPose(m_buf[i].pose));
    // 首帧中等先验(位置来自定位, 可信但不硬锁)
    auto prior_noise = gtsam::noiseModel::Diagonal::Variances(
        (gtsam::Vector6() << 1e-2, 1e-2, 1e-2, 1e-2, 1e-2, 1e-2).finished());
    graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(X(0), toPose(m_buf[0].pose), prior_noise);
    // 相邻关键帧里程约束
    gtsam::Vector6 mv;
    mv << 4e-4, 4e-4, 4e-4, 2.5e-3, 2.5e-3, 2.5e-3;
    auto motion_noise = gtsam::noiseModel::Diagonal::Variances(mv);
    for (int i = 1; i < n; ++i) {
        const gtsam::Pose3 dp = toPose(m_buf[i - 1].pose).between(toPose(m_buf[i].pose));
        graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(i - 1), X(i), dp, motion_noise);
    }
    try {
        gtsam::LevenbergMarquardtOptimizer opt(graph, init);
        gtsam::Values res = opt.optimize();
        for (int i = 0; i < n; ++i) {
            const gtsam::Pose3 g = res.at<gtsam::Pose3>(X(i));
            m_buf[i].pose.trans = g.translation();
            m_buf[i].pose.rot = g.rotation().matrix();
        }
    } catch (const std::exception&) { /* 失败则保留原缓冲位姿 */ }
#endif
}

CloudType::Ptr OverlayMapMaintainer::getOverlayLocked(const PoseStamped& pose) {
    CloudType::Ptr out(new CloudType());
    if (m_cells.empty()) return out;
    const double radius = m_cfg.radius > 0 ? m_cfg.radius : 60.0;
    const int span = static_cast<int>(std::ceil(radius / m_cell));
    const int cx = static_cast<int>(std::floor(pose.trans.x() / m_cell));
    const int cy = static_cast<int>(std::floor(pose.trans.y() / m_cell));
    const int cz = static_cast<int>(std::floor(pose.trans.z() / m_cell));
    const double r2 = radius * radius;
    for (int dx = -span; dx <= span; ++dx)
        for (int dy = -span; dy <= span; ++dy)
            for (int dz = -span; dz <= span; ++dz) {
                auto it = m_cells.find(voxelKey(cx + dx, cy + dy, cz + dz));
                if (it == m_cells.end() || !it->second) continue;
                for (const auto& p : it->second->points) {
                    const int vx = static_cast<int>(std::floor(p.x / m_voxel));
                    const int vy = static_cast<int>(std::floor(p.y / m_voxel));
                    const int vz = static_cast<int>(std::floor(p.z / m_voxel));
                    const int64_t vk = voxelKey(vx, vy, vz);
                    // 一次账本查找同时回答"还在吗"和"w 够不够" (原来是 m_voxel_seen + 账本两次哈希)
                    auto pit = m_persistency.find(vk);
                    if (pit == m_persistency.end() || pit->second.from_base) continue;
                    if (!sameRepresentative(pit->second, p)) continue;  // 同体素旧死点   // 已衰减/被雕刻
                    // 只让"高可信度"的 overlay 点参与匹配 (w>=match_w_min);
                    // 低于门槛的是虚影/单次观测, 只留在调试云里, 不进目标。
                    if (m_cfg.match_w_min > 0 &&
                        !(wOf(pit->second) >= static_cast<float>(m_cfg.match_w_min))) continue;
                    const double ddx = p.x - pose.trans.x();
                    const double ddy = p.y - pose.trans.y();
                    const double ddz = p.z - pose.trans.z();
                    if (ddx * ddx + ddy * ddy + ddz * ddz <= r2) out->push_back(p);
                }
            }
    return out;
}

double OverlayMapMaintainer::persistencyCoverageLocked(const PoseStamped& pose,
                                          int* anchor_age, size_t* session_map_pts) const {
    // A 阶段(影子): 统计"当前扫描点中落在 overlay(变化结构)上的点"里, w>=persistency_anchor 的占比.
    // 分母只含变化结构上的点; 纯底图区域不参与 (那里本来就是静态的, 不构成判断依据).
    // 只读, 不改变任何状态; 返回 -1 = 本帧没有可见的变化结构 (日志记 n/a).
    if (anchor_age) *anchor_age = 0;
    if (session_map_pts) *session_map_pts = 0;
    if (!m_last_world || m_last_world->empty()) return -1.0;
    const double radius = m_cfg.radius > 0 ? m_cfg.radius : 60.0;
    const double r2 = radius * radius;
    const float anchor = static_cast<float>(m_cfg.persistency_anchor > 0 ? m_cfg.persistency_anchor
                                                                         : map_evidence::kDefaultAnchorW);
    size_t total = 0;
    size_t trusted = 0;
    long oldest = -1;
    for (const auto& p : m_last_world->points) {
        const double dx = p.x - pose.trans.x();
        const double dy = p.y - pose.trans.y();
        const double dz = p.z - pose.trans.z();
        if (dx * dx + dy * dy + dz * dz > r2) continue;
        const int64_t vk = voxelKey(static_cast<int>(std::floor(p.x / m_voxel)),
                                    static_cast<int>(std::floor(p.y / m_voxel)),
                                    static_cast<int>(std::floor(p.z / m_voxel)));
        auto wit = m_persistency.find(vk);
        if (wit == m_persistency.end()) continue;
        ++total;
        if (wOf(wit->second) >= anchor) {
            ++trusted;
            const long last = wit->second.last_frame;
            if (oldest < 0 || last < oldest) oldest = last;
        }
    }
    if (session_map_pts) *session_map_pts = total;
    if (oldest >= 0) {
        const long age = m_frame - oldest;
        if (anchor_age) *anchor_age = static_cast<int>(age < 0 ? 0 : age);
    }
    if (total == 0) return -1.0;
    return static_cast<double>(trusted) / static_cast<double>(total);
}

void OverlayMapMaintainer::popOverlayDeltaLocked(CloudType::Ptr& out) {
    out.reset();
    if (m_pending_store.empty()) return;
    out.reset(new CloudType());
    out->reserve(m_pending_store.size());
    for (const auto& entry : m_pending_store) out->push_back(entry.second);
    m_pending_store.clear();
}

CloudType::Ptr OverlayMapMaintainer::snapshotMatchable() const {
    std::lock_guard<std::recursive_mutex> lk(m_mu);
    if (!m_base_model) return {};
    CloudType::Ptr out(new CloudType);
    out->reserve(m_persistency.size());
    for (const auto& kv : m_persistency) {
        const auto& v = kv.second;
        if (v.promoted && v.pi < m_base_model->size()) out->push_back(m_base_model->points->points[v.pi]);
    }
    return out;
}

CloudType::Ptr OverlayMapMaintainer::snapshotOverlayLocked(bool skip_demoted) {
    CloudType::Ptr out(new CloudType());
    for (const auto& kv : m_cells) {
        if (!kv.second) continue;
        for (const auto& p : kv.second->points) {
            const int vx = static_cast<int>(std::floor(p.x / m_voxel));
            const int vy = static_cast<int>(std::floor(p.y / m_voxel));
            const int vz = static_cast<int>(std::floor(p.z / m_voxel));
            const int64_t vk = voxelKey(vx, vy, vz);
            auto wit = m_persistency.find(vk);
            if (wit == m_persistency.end() || wit->second.from_base) continue;
            if (!sameRepresentative(wit->second, p)) continue;  // 同体素旧死点   // 已衰减/被雕刻
            // 只跳过“曾经升格又退出匹配”的点；从未升格的新结构仍交给重定位器。
            if (skip_demoted && wit->second.was_promoted && !wit->second.promoted) continue;
            // intensity 保持点自己的值 (反射率)。W 不再经由 intensity 交给在线模块:
            // 这份快照的消费者 (全局重定位器的环境更新) 只投影 xyz。
            out->push_back(p);
        }
    }
    return out;
}

void OverlayMapMaintainer::snapshotOverlayWeighted(CloudType::Ptr& out,
                                                   std::vector<float>& w) {
    // 只给 w 的视图由完整 meta 的快照导出: 遍历账本的代码只留一份。
    std::vector<VoxelMeta> meta;
    snapshotOverlayMeta(out, meta);
    w.resize(meta.size());
    for (size_t i = 0; i < meta.size(); ++i) w[i] = meta[i].w;
}

// 叠加层点的 meta (保存用): w、v、状态位、易变标记都取模型里这个点的 meta (2026-12-27, P3: 以前 v 写死 0.5),
// kNovel 照旧, kStatic 按 w。
VoxelMeta OverlayMapMaintainer::overlayMetaOf(const PersistencyVoxel& v) const {
    VoxelMeta m;
    m.w = wOf(v);
    m.flags = VoxelMeta::kNovel;                     // 本图新提交的结构 (随文件落盘, 载图门按它卡)
    if (m.w >= map_evidence::kStaticMarkW)
        m.flags = static_cast<std::uint8_t>(m.flags | VoxelMeta::kStatic);
    if (m_base_model && v.pi < m_base_model->meta.size()) {
        const VoxelMeta& live = m_base_model->meta[v.pi];
        if (map_evidence::isUnitW(live.v)) m.v = live.v;
        m.flags = static_cast<std::uint8_t>(m.flags | (live.flags & (VoxelMeta::kOccStateMask | VoxelMeta::kVolatile)));
    }
    return m;
}

void OverlayMapMaintainer::snapshotOverlayMeta(CloudType::Ptr& out, std::vector<VoxelMeta>& meta) {
    std::lock_guard<std::recursive_mutex> lk(m_mu);
    out.reset(new CloudType());
    meta.clear();
    for (const auto& kv : m_cells) {
        if (!kv.second) continue;
        for (const auto& p : kv.second->points) {
            const int64_t vk = voxelKey(static_cast<int>(std::floor(p.x / m_voxel)),
                                        static_cast<int>(std::floor(p.y / m_voxel)),
                                        static_cast<int>(std::floor(p.z / m_voxel)));
            auto it = m_persistency.find(vk);
            if (it == m_persistency.end() || it->second.from_base) continue;
            if (!sameRepresentative(it->second, p)) continue;  // 同体素旧死点   // 已衰减/被雕刻
            out->push_back(p);          // intensity 保持点自己的值 (扫描端点 = 0)
            meta.push_back(overlayMetaOf(it->second));
        }
    }
}

MapModelPtr OverlayMapMaintainer::snapshotForSave(MapVersion& frozen) const {
    auto snap = std::make_shared<MapModel>();
    std::vector<uint8_t> live;
    {
        // The ledger already elects one representative per cell. Capture membership
        // and metadata together, before releasing the writer for the next scan.
        std::lock_guard<std::recursive_mutex> lk(m_mu);
        if (!m_base_model || !m_base_model->aligned()) return {};
        live.resize(m_base_model->size(), 0);
        for (const auto& kv : m_persistency) {
            const size_t i = kv.second.pi;
            if (i >= live.size() || live[i]) return {};
            live[i] = 1;
        }
        *snap->points = *m_base_model->points;
        snap->meta = m_base_model->meta;
        frozen = version();
    }
    for (size_t i = 0; i < live.size(); ++i) {
        auto& m = snap->meta[i];
        if (!live[i] || (m.flags & VoxelMeta::kDead) || m.w == 0.f) m.flags |= VoxelMeta::kDrop;
        if (m.w >= map_evidence::kStaticMarkW) m.flags |= VoxelMeta::kStatic;
        else m.flags &= static_cast<uint8_t>(~VoxelMeta::kStatic);
    }
    IMapMaintainer::compactAnnotated(*snap);
    return snap;
}

MapModelPtr OverlayMapMaintainer::snapshotBaseModel() const {
    // ★必须在账本锁内拷贝: addPoint() 会把新提交的结构直接 push 到
    //   m_base_model (与管道同一个 MapModel), 落在证据/提交计数里。
    //   落盘线程若直接对工作图做 voxelDownsample, 会与地图更新线程的 vector
    //   重新分配并发 -> 迭代器失效 -> SIGSEGV (2026-11-28 实车, 行驶中第二次落盘)。
    std::lock_guard<std::recursive_mutex> lk(m_mu);
    if (!m_base_model) return MapModelPtr();
    auto snap = std::make_shared<MapModel>();
    snap->points.reset(new CloudType(*m_base_model->points));
    snap->meta = m_base_model->meta;
    return snap;
}

// ---- 统一工作图: 一个文件同时装几何和权重 (meta 里的 w, intensity 只留反射率) ----
// 落盘前调用: 给底图点写上它所在体素的 w, 标出 w==0 的点 -> 跨会话"删除"生效,
// 不需要额外的 sidecar 文件 (w 就在 PCD 的独立字段里)。
// 判死体素已经不在账本里 (key 在 m_dead_base), 这里按判死集合打 drop 标记, 见下面注释。
void OverlayMapMaintainer::annotateBaseWeightsRange(MapModel& model, size_t begin,
                                                    size_t end) const {
    // 只写 meta, 不改点数/不改 intensity: 调用方可以把它切成有界的小片分多次调用
    // (工作图落盘: 账本只有跟踪线程在写, 需要账本的这一步就由跟踪线程在自己的帧预算内
    // 分片完成, 见 localization_pipeline.cpp mapSaveWorker 上方注释)。持锁范围 = 这一片。
    if (m_voxel <= 0.0 || !model.points) return;
    const float w_default = static_cast<float>(m_cfg.base_voxel_w > 0 ? m_cfg.base_voxel_w
                                                                      : map_evidence::kDefaultBaseW);
    std::lock_guard<std::recursive_mutex> lk(m_mu);
    auto& pts = model.points->points;
    if (model.meta.size() < pts.size()) model.meta.resize(pts.size());
    end = std::min(end, pts.size());
    for (size_t i = begin; i < end; ++i) {
        const PointType& p = pts[i];
        VoxelMeta& m = model.meta[i];
        if (m.flags & (VoxelMeta::kDead | VoxelMeta::kDrop)) {
            m.flags |= VoxelMeta::kDrop;
            continue;
        }
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
            m.flags |= VoxelMeta::kDrop;
            continue;
        }
        const int64_t vk = voxelKey(static_cast<int>(std::floor(p.x / m_voxel)),
                                    static_cast<int>(std::floor(p.y / m_voxel)),
                                    static_cast<int>(std::floor(p.z / m_voxel)));
        // ★判死的体素在 applyFreeVotes 里已经从 m_persistency 里 erase (只留 key 在
        //   m_dead_base), 所以这里必须先查判死集合。否则查不到 w -> 回落到
        //   base_voxel_w(128), 把已经删除的底图点当成"没观测过"又写回工作图。
        //   (2026-11-28 实机: 账本判死 25,592 个体素, 整点落盘 0 点被丢弃、文件里
        //    一个 w<=0 都没有, 重启后这些点全部以 128 复活。)
        if (m_dead_base.count(vk) != 0) {
            m.flags |= VoxelMeta::kDrop;
            continue;
        }
        // S2 (2026-12-01): w 就在这张表里 (meta[i].w), 不再从账本回填。
        // 这里只剩两件事: 判死的标 kDrop, 确认的标 kStatic。
        // 原来"w<=0 就丢" 的逻辑依靠账本里有没有这个体素,
        // 现在直接看 meta（w=0 就是判死/未确认）。两者结论一致。
        // S2: w 的真源是 meta 本身。这里只处理三种情况:
        //   a) 已判死体素            -> 标 kDrop
        //   b) 账本里有这个体素      -> 保留 meta.w (不再覆盖!), 只刷 kStatic
        //   c) 账本里没有 (外来的图)  -> 用 base_voxel_w 播种
        // c) 是"拿一张没 w 的原图建工作图"走的路, 不能当成判死。
        // 没带 w (外来的原图 / 未播种) -> 用 base_voxel_w 播种。
        // 已判死的体素在上面就 continue 了, 所以这里 w<=0 不可能是"判死"。
        if (!(m.w > 0.0f)) {
            auto it = m_persistency.find(vk);
            if (it == m_persistency.end()) {
                m.w = w_default;                       // 账本没有: 播种
            } else if (sameRepresentative(it->second, p)) {
                m.w = wOf(it->second);                 // 这个点就是账本代表点: 用它的 w
            } else {
                // 2026-12-02 审计 A-11: 代表点是另一个点 = 这个体素"判死后重生"留下的旧几何。
                //   之前把新 w 写到旧位置上, 新点又被降采样丢掉 -> 文件里"新权重 + 旧位置"。
                m.flags |= VoxelMeta::kDrop;
                continue;
            }
        }
        const float w = m.w;
        if (!(w > 0.0f)) {
            m.flags |= VoxelMeta::kDrop;            // 已删除: 不写进工作图
        } else {
            m.flags &= static_cast<uint8_t>(~VoxelMeta::kDrop);
            if (w >= map_evidence::kStaticMarkW) m.flags |= VoxelMeta::kStatic;
            else             m.flags &= static_cast<uint8_t>(~VoxelMeta::kStatic);
        }
    }
}

// 该体素是否属于底图 (collectNovel 用来排除"底图已有的结构")。
// 替代原 m_base_voxels 集合 (2026-11-30, -79 MB): 底图体素在账本里 from_base=true;
// 判死的底图体素已被 applyFreeVotes erase, 但 key 仍留在 m_dead_base —— 两者都算底图。

// 动态体素快照: 最近被 free 证据删掉的叠加层体素 (人/叉车/货箱离开后的位置)。
// 只读快照, 供匹配前剔除"又回到这些位置"的点; 不参与任何写图决策。
void OverlayMapMaintainer::buildDynamicSnapshotLocked() {
    auto snap = std::make_shared<DynamicVoxelSnapshot>();
    snap->voxel = m_voxel;
    auto keys = std::make_shared<std::unordered_set<int64_t>>();
    const long ttl = std::max(1, m_cfg.dynamic_ttl_frames);
    const size_t cap = static_cast<size_t>(std::max(1, m_cfg.dynamic_max_keys));
    if (m_dynamic_keys.size() > cap) m_dynamic_keys.clear();   // 异常增长: 宁可不用
    keys->reserve(m_dynamic_keys.size() * 2 + 8);
    m_dynamic_expiry = -1;
    for (auto it = m_dynamic_keys.begin(); it != m_dynamic_keys.end();) {
        const long age = m_frame - static_cast<long>(it->second);
        if (age > ttl) {
            it = m_dynamic_keys.erase(it);
        } else {
            const long expiry = static_cast<long>(it->second) + ttl + 1;
            if (m_dynamic_expiry < 0 || expiry < m_dynamic_expiry) m_dynamic_expiry = expiry;
            keys->insert(it->first);
            ++it;
        }
    }
    snap->keys = keys;
    std::lock_guard<std::mutex> lk(m_dynamic_mu);
    m_dynamic_snap = snap;
}

// 调试发布用: 直接产出 x/y/z + intensity(=当前 w) 的轻量云, 一趟完成。
// 与 annotateBaseWeightsRange 同一套 w 判定 (判死/无记录/<=0), 但**不**改 model 的
// intensity, 也不分配整图中间副本 —— 259 万点 × 16 B = 41 MB, 只有 48 B 全字段的 1/3。
// 调用方通常复用同一个 buffer, 所以稳态下每次发布只剩这一份 + ROS 序列化那一份。
// 注意: 整趟遍历在账本锁 (m_mu) 内 —— 每 60s 一次, 阻塞的是地图更新/落盘线程,
// 不是跟踪线程 (跟踪只读 revision / 判死快照 / w 覆盖率缓存)。
bool OverlayMapMaintainer::buildWeightedXI(pcl::PointCloud<pcl::PointXYZI>& out,
                                           float leaf) const {
    std::lock_guard<std::recursive_mutex> lk(m_mu);
    out.clear();
    if (!m_base_model || !m_base_model->points || m_voxel <= 0.0) return false;
    const auto& pts = m_base_model->points->points;
    if (pts.empty()) return false;
    const float v = leaf > 0.0f ? leaf : static_cast<float>(m_voxel);
    const float inv = 1.0f / std::max(0.05f, v);
    const float w_default = static_cast<float>(m_cfg.base_voxel_w > 0 ? m_cfg.base_voxel_w
                                                                      : map_evidence::kDefaultBaseW);
    // 2026-12-01 内存: 工作图本身已按 m_voxel 降采样 -> 1 体素 1 点。
    // 这时再建 "2.6M 条的哈希集"每次发布白花 ~100 MB (arena 还不退 OS),
    // 直接跳过去重。真要降采样 (leaf < m_voxel) 才走哈希。
    const bool need_dedup = v < static_cast<float>(m_voxel) * 0.999f;
    std::unordered_set<uint64_t> seen;
    if (need_dedup) seen.reserve(pts.size() / 2 + 8);
    out.reserve(pts.size());
    for (size_t i = 0; i < pts.size(); ++i) {
        if (i < m_base_model->meta.size() &&
            (m_base_model->meta[i].flags & (VoxelMeta::kDrop | VoxelMeta::kDead))) continue;
        const PointType& p = pts[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const int32_t ix = static_cast<int32_t>(std::floor(p.x * inv));
        const int32_t iy = static_cast<int32_t>(std::floor(p.y * inv));
        const int32_t iz = static_cast<int32_t>(std::floor(p.z * inv));
        // 与 MapModel::downsampleVoxel 同一套哈希
        if (need_dedup) {
            const uint64_t key = (static_cast<uint64_t>(static_cast<uint32_t>(ix)) * 73856093ull) ^
                                 (static_cast<uint64_t>(static_cast<uint32_t>(iy)) * 19349663ull) ^
                                 (static_cast<uint64_t>(static_cast<uint32_t>(iz)) * 83492791ull);
            if (!seen.insert(key).second) continue;
        }
        const int64_t vk = voxelKey(static_cast<int>(std::floor(p.x / m_voxel)),
                                    static_cast<int>(std::floor(p.y / m_voxel)),
                                    static_cast<int>(std::floor(p.z / m_voxel)));
        if (m_dead_base.count(vk) != 0) continue;
        float w = w_default;
        auto it = m_persistency.find(vk);
        if (it != m_persistency.end()) w = wOf(it->second);
        if (w <= 0.0f) continue;            // 已删除: 不发给调试端
        pcl::PointXYZI q;
        q.x = p.x; q.y = p.y; q.z = p.z;
        q.intensity = w * map_evidence::kLegacyScale;   // 调试刻度 0~255: 现场按这个范围配色
        out.push_back(q);
    }
    return !out.empty();
}

MapModelPtr OverlayMapMaintainer::snapshotBaseModelVoxel(float leaf) const {    // ★一趟做三件事 (2026-11-30): 拷贝 + 体素去重 + 带 meta。
    //   调试整图发布曾经是"整图快照(124MB) -> annotate -> 再拷一份 -> ROS 再 VoxelGrid(124MB)",
    //   2.59M 点上一次发布churn 约 390 MB, glibc 不归还 arena, RSS 就上去了。
    //   这里直接产出降采样后的模型 (0.5m 时约 1/3 点数), 后面只剩"写 intensity + 序列化"。
    std::lock_guard<std::recursive_mutex> lk(m_mu);
    auto out = std::make_shared<MapModel>();
    if (!m_base_model || !m_base_model->points) return out;
    const auto& pts = m_base_model->points->points;
    const auto& meta = m_base_model->meta;
    const float v = leaf > 0.0f ? leaf : static_cast<float>(m_voxel);
    const float inv = 1.0f / std::max(0.05f, v);
    std::unordered_set<uint64_t> seen;
    seen.reserve(pts.size() / 2 + 8);
    out->reserve(pts.size() / 2 + 8);
    for (size_t i = 0; i < pts.size(); ++i) {
        if (i < meta.size() && (meta[i].flags & (VoxelMeta::kDrop | VoxelMeta::kDead))) continue;
        const PointType& p = pts[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const int32_t ix = static_cast<int32_t>(std::floor(p.x * inv));
        const int32_t iy = static_cast<int32_t>(std::floor(p.y * inv));
        const int32_t iz = static_cast<int32_t>(std::floor(p.z * inv));
        // 与 MapModel::downsampleVoxel 同一套哈希 (换哈希会改变可见点集)
        const uint64_t key = (static_cast<uint64_t>(static_cast<uint32_t>(ix)) * 73856093ull) ^
                             (static_cast<uint64_t>(static_cast<uint32_t>(iy)) * 19349663ull) ^
                             (static_cast<uint64_t>(static_cast<uint32_t>(iz)) * 83492791ull);
        if (!seen.insert(key).second) continue;
        out->push(p, i < meta.size() ? meta[i] : VoxelMeta{});
    }
    return out;
}

// 内存归因 (诊断, 2026-11-30): 账本与索引的实际条目数 + 估算占用。// 用法: 通过 /slam/debug/loc_stats 的 "mem" 字段读出, 不需要额外通道。
// 估算按"条目数 x 单条开销(含 unordered_map 节点与桶数组摊分)"，只求量级正确。
std::string OverlayMapMaintainer::memStatsJson() const {
    // 2026-12-02 审计 A-10: 这个函数在 1Hz 诊断线程上调, 而账本单次写入持锁 30~550ms。
    //   用 try_lock: 抢不到就报上一次的缓存 (反正只是量级判断), 不让诊断线程跟账本抢锁。
    std::unique_lock<std::recursive_mutex> lk(m_mu, std::try_to_lock);
    if (!lk.owns_lock()) {
        std::lock_guard<std::mutex> ck(m_mem_mu);
        return m_mem_cache.empty() ? std::string("{}") : m_mem_cache;
    }
    const double MB = 1024.0 * 1024.0;
    const size_t base_pts = (m_base_model && m_base_model->points) ? m_base_model->points->size() : 0;
    size_t cell_pts = 0;
    for (const auto& kv : m_cells) if (kv.second) cell_pts += kv.second->size();
    const change_learning::Learner::Stats st = m_learn.stats();
    std::ostringstream os;
    os.setf(std::ios::fixed);
    os.precision(1);
    os << "{\"ledger\":" << m_persistency.size()
       << ",\"ledger_mb\":" << static_cast<double>(m_persistency.size() * (sizeof(PersistencyVoxel) + 12)) / MB
       << ",\"occ\":" << m_occ.size()
       << ",\"occ_mb\":" << static_cast<double>(m_occ.size() * (sizeof(int64_t) + sizeof(std::array<uint64_t, 8>) + 12)) / MB
       << ",\"dead_base\":" << m_dead_base.size()
       << ",\"cells\":" << m_cells.size()
       << ",\"cell_pts\":" << cell_pts
       << ",\"cell_mb\":" << static_cast<double>(cell_pts * sizeof(PointType)) / MB
       << ",\"save_rev\":" << m_saverev.load()
       << ",\"w_votes\":" << m_w_votes.load()
       << ",\"w_decays\":" << m_w_decays.load()
       << ",\"base_pts\":" << base_pts
       << ",\"base_mb\":" << static_cast<double>(base_pts * sizeof(pcl::PointXYZ)) / MB
       << ",\"base_full_mb\":"                   // 若还在用整份 PointXYZINormal 快照的代价 (S3 已去掉)
       << static_cast<double>(base_pts * sizeof(PointType)) / MB
       << ",\"unmatchable\":" << [&] { size_t n = 0; for (const auto& kv : m_persistency) if (!kv.second.promoted) ++n; return n; }()
       << ",\"volatility\":{\"mode\":\"" << change_learning::modeName(m_learn.mode()) << "\""
       << ",\"tentative\":" << (st.tentative ? 1 : 0)
       << ",\"learned\":" << st.learned
       << ",\"volatile\":" << st.volatile_n
       << ",\"conflicts\":" << st.conflicts
       << ",\"tombstones\":" << st.tombstones
       << ",\"visits_open\":" << m_visits.openBlocks()
       << ",\"visits_closed\":" << m_visits.closedCount()
       << ",\"visits_dropped\":" << m_visits.dropped()
       << ",\"range_m\":" << m_cfg.volatility_range
       << "}"
       << "}";
    std::string out = os.str();
    { std::lock_guard<std::mutex> ck(m_mem_mu); m_mem_cache = out; }
    return out;
}

// 匹配目标用: 剔除 w 已降到 0 的底图点 (墙挪了/拆了 -> 射线证据判死)。
// 无死亡体素时原样返回, 不复制。
CloudType::Ptr OverlayMapMaintainer::filterDeadBaseLocked(const CloudType::Ptr& cloud) const {
    if (!cloud || m_dead_base.empty() || m_voxel <= 0.0) return cloud;
    CloudType::Ptr out(new CloudType());
    out->reserve(cloud->size());
    for (const auto& p : cloud->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const int64_t vk = voxelKey(static_cast<int>(std::floor(p.x / m_voxel)),
                                    static_cast<int>(std::floor(p.y / m_voxel)),
                                    static_cast<int>(std::floor(p.z / m_voxel)));
        if (m_dead_base.count(vk)) continue;
        out->push_back(p);
    }
    return out;
}

} // namespace rosiwit_slam
