// src/algorithms/localization/maintainer/overlay_map_maintainer.cpp
#include "algorithms/localization/maintainer/overlay_map_maintainer.h"
#include "algorithms/localization/localization_utils.h"
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>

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
    m_pending_store.reset();
    m_overlay_count = 0;
    // 2026-12-02 审计 A-15: 这些也是按图的状态, 不清会跳图带票/带动态黑名单/版本号漂移
    m_hits.clear();
    m_buf.clear();
    m_novel_votes = 0;
    m_novel_committed = 0;
    m_session_start_s = -1.0;
    m_day_index = 0;
    m_pending_remove.clear();
    m_dynamic_keys.clear();
    m_saverev.store(0);
    m_w_votes.store(0);
    m_w_decays.store(0);
    m_view_id = 1;
    m_view_valid = false;
    m_frame = 0;
    m_low_count = 0;
    m_have_last = false;
    ++m_revision;
    ++m_target_rev;     // 换图: 目标内容全变

    m_occ.clear();                 // 账本的派生索引, 随账本一起清
    m_occ_cache_key = -1;
    m_occ_cache_words = nullptr;
    m_map_path = map_path;
    m_voxel = m_cfg.voxel > 0 ? m_cfg.voxel : 0.3;
    m_cell = m_cfg.cell > 0 ? m_cfg.cell : 10.0;
    resolveSigmas();
    // 底图索引 (降采样拷贝 + KD 树 + 体素集) 在本函数末尾建好 (2026-11-27; 原先懒建, 推迟到首次写账本)。
    // 懒建的理由是"切图带初始位姿不碰它, 省下全图降采样+建树"; 自从底图体素进账本 (下面遍历全图播种) 后
    // 就不成立了 —— 每次运行第一次 onLocalized 都要建, 实测在**跟踪线程**上卡 3.1s (真实数据回放, 首个
    // 100 帧窗口 post 最大 3133ms)。行驶中重启/切图之后来这么一下足以把跟丢。放到装图/切图这条本来就
    // 阻塞的非实时路径上, 代价相同, 时机对了。
    m_base_model = base;
    if (m_base_model) m_base_model->syncMeta();   // 不变式: points 与 meta 等长
    m_base.reset();
    m_has_base = false;
    m_base_indexed = false;
    m_dead_base.clear();
    m_dead_dirty = true;        // 换图: 函数末尾发布一份空快照
    // ---- 统一工作图 (Phase A): 底图体素进同一套 w 账本 ----
    // 底图点不复制进 m_cells (几何仍走底图云的 KD 树, 性能不变), 账本只记 w:
    //   射线穿过 -> w 递减, 到 0 -> 进 m_dead_base -> 匹配目标里剔除对应的底图点
    //   (墙挪了/拆了会被自由空间证据自然吸收 = 方案 §3 的"底图小错可修")
    //   被观测命中 -> w 累积 (固定结构权重随时间变大 = T2 的"固定物体权重更大")
    // 底图与 overlay 同一体素网格 (都是 0.3m), 账本 ≈ 1:1 对应底图点, 不是额外一份几何。
    // 工作图文件 (map.overlay.pcd) 里 w 在 meta 里, intensity 是反射率;
    // 原图 map.pcd 没有 w -> 此时全部按 base_voxel_w 播种。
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
            // (S2 之前它们的 w 由 annotate 从账本回填, 现在直接写进 meta)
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
            // 2026-12-02: 载图门与 provider/store 共用 (mapPointMatchable)。载入时就在目标里的点
            //   不再经 commit sink 重交; 不在目标里的 (上次会话提交后没确认完的 / 侵蚀到 64 以下
            //   的) 等 w 涨上去再升格。
            pv.promoted = mapPointMatchable(
                m_base_model->meta[i],
                m_cfg.match_w_min > 0 ? static_cast<float>(m_cfg.match_w_min) : 0.0f);
            m_persistency.emplace(vk, pv);
            occSet(vx, vy, vz);
            ++seeded;
        }
        std::cout << "[overlay] base voxels in w ledger: " << seeded
                  << " (dead=" << dead << ", ledger=" << m_persistency.size()
                  << ", embedded_weights=" << (m_base_embedded ? 1 : 0) << ")" << std::endl;
    }
    // 没有增量日志: 只有一个全量工作图文件 (map.overlay.pcd, 1h 落盘),
    // 加载时它整体就是底图 (intensity = w)。这里不再读旧的 overlay 增量文件。
    ensureBaseIndex();     // 见上面"底图索引"的说明: 不留给第一次写账本 (跟踪线程)
    refreshDiagLocked(PoseStamped());   // 诊断缓存清零 + 发布 (空的) 判死体素快照
}

void OverlayMapMaintainer::addPoint(const Eigen::Vector3d& p) {
    // 容量上限: 叠加层长期运行会无限增长 (实体素/单点只增不减). 超过上限时
    // 整体重置叠加层并告警 —— 底图不动, 叠加层只是"变化缓存", 重建代价可控,
    // 比无界内存增长/OOM 安全. yaml: maintainer.max_voxels
    // 2026-12-02 审计 A-8: 原来按 m_voxel_seen.size() 计数, 而它对每个命中的**底图**体素也写
    //   -> 259 万点底图跑一圈就能触发, 一旦触发把整个底图账本清空, 自更新死到重启。
    //   改成: 只看非底图体素数 (本会话新提交的结构), 且重置只丢 overlay 部分。
    if (m_cfg.max_voxels > 0 && m_overlay_count >= static_cast<size_t>(m_cfg.max_voxels)) {
        // 2026-12-02: 重置 = 把全部叠加体素按"判死"记账 (meta.w=0 + 位图清位 + 进判死集), 底图不动。
        //   原来 m_occ.clear() 把底图体素的位图也清了 -> 重置之后 occupied() 对底图全 false,
        //   observeHits/rayCarve 再也碰不到底图, 自更新静默失效到重启。
        //   提交进工作图的点 (含还没升格的) 还在共享工作图里: 进判死集 = 匹配目标剔除 + 落盘丢弃 + 可重生 (A-11),
        //   否则它们成了没有账本条目的孤儿 (永不衰减, 照常落盘, 同体素还会再提交一个点)。
        for (auto it = m_persistency.begin(); it != m_persistency.end();) {
            if (it->second.from_base) { ++it; continue; }
            killVoxelLocked(it->first, it->second, false);
            it = m_persistency.erase(it);
        }
        m_cells.clear();
        m_last_world.reset();
        m_pending_store.reset();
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
    PointType q0;
    q0.x = static_cast<float>(p.x());
    q0.y = static_cast<float>(p.y());
    q0.z = static_cast<float>(p.z());
    // 体素去重: 账本里有 (活的底图体素在 collectNovel 已被 isBaseVoxel 挡掉, 这里只会是叠加体素)
    if (m_persistency.count(vk)) {
        voteHit(vk, 0.0);           // 重复观测 -> 按计票单位累加
        return;
    }
    // 这个体素之前被判死 (点已从匹配目标里剔除), 现在又真的长出结构: 撤销判死,
    // 否则落盘时会按 m_dead_base 把刚提交的点也一起丢掉。
    if (m_dead_base.erase(vk) != 0) m_dead_dirty = true;
    if (m_dynamic_keys.erase(vk) != 0) m_dynamic_dirty = true;   // 真长出结构: 不再当动态区
    PersistencyVoxel& pv = m_persistency[vk];           // 新体素从 0 起, 本次观测即一次 hit
    setRep(pv, p, vx, vy, vz);                         // 代表点 = 提交时的扫描端点
    occSet(vx, vy, vz);
    // S2: w 只存在于模型 meta -> 先把点插进工作图 (以 w=0 初始化),
    // 再投票; 之后所有读写都走 meta[pi].w。
    if (!m_base_model) m_base_model = std::make_shared<MapModel>();
    {
        PointType bp;
        bp.x = q0.x; bp.y = q0.y; bp.z = q0.z;
        bp.intensity = 0.0f;   // 扫描端点没带反射率: 留 0, 不拿 w 冒充
        VoxelMeta vm;
        vm.w = 0.0f;
        vm.flags = VoxelMeta::kNovel;   // 提交点 (随工作图落盘): 载图门按 match_w_min 卡它, 底图点不卡
        m_base_model->push(bp, vm);
        pv.pi = static_cast<uint32_t>(m_base_model->size() - 1);
    }
    voteHit(vk, 0.0);

    const int cx = static_cast<int>(std::floor(p.x() / m_cell));
    const int cy = static_cast<int>(std::floor(p.y() / m_cell));
    const int cz = static_cast<int>(std::floor(p.z() / m_cell));
    auto& cell = m_cells[voxelKey(cx, cy, cz)];
    if (!cell) cell.reset(new CloudType());
    cell->push_back(q0);
    ++m_overlay_count;
    ++m_revision;   // 工作图点集变了 (落盘/诊断口径)。目标没变 -> m_target_rev 不动。
    // 2026-12-02: 提交 ≠ 进匹配目标。这里只记账 (账本 / m_cells / 工作图模型, 落盘和调试云
    //   都能看到它); 点要等 w 首次 >= match_w_min 才由 promoteIfConfirmedLocked 经 commit sink
    //   交给 provider/store。原来"提交即升格"让 w=8 的点当场进目标: 下一帧扫描对上自己刚写
    //   的结构, fitness_all 升高, 写图门继续放行 (实机"墙自证"根因)。
}

void OverlayMapMaintainer::rayCarve(const PoseStamped& pose, const CloudType::Ptr& scan_body) {
    // 自由空间证据 (ELite 式 5 的自由项): 沿"传感器原点 -> 扫描端点"的射线前进, 途经的
    // 账本体素若**离射线足够近** (≤ r_free = 1.2σ_free, 0.3 体素下 6cm) 才记一票自由证据。
    // 旧实现是"采样点落在体素里就扣满 8": 0.3m 体素等于把 ELite 的 σ (2.5cm) 放大十倍,
    // 任何从墙前 30cm 内掠过的射线都给真实墙面记一票 —— 底图被侵蚀的直接原因。
    // 射线末端前一个体素内不采样 (d < len − m_voxel): 端点所在表面附近是"无证据区"
    // (ELite 同样只在射线长度的 20%~90% 之间取自由采样点)。
    if (!scan_body || scan_body->empty()) return;
    // 采样间距 = voxel/3: 必须与 σ_free 同量级 —— 间距 0.3m 时"贴着地图点经过"这件事会被
    // 采样量化吃掉 (鬼影删除慢一个数量级, 仿真验证); 位图预筛让密采样不再付哈希查找。
    const double step = std::max(0.02, m_voxel / 3.0);
    const int stride = std::max(1, m_cfg.carve_stride);
    const double inv = 1.0 / m_voxel;
    const double r2 = m_r_free * m_r_free;
    const uint32_t frame = static_cast<uint32_t>(m_frame);
    m_free_touch.clear();
    const int n = static_cast<int>(scan_body->size());
    // 抽样相位逐帧轮转: 按点序每 stride 个取一条射线, 而扫描点序有周期结构 (环 x 方位)。
    // 周期与 stride 不互素时, 固定相位会永远跳过某些方向 (合成扫描 24 排 / stride 3 ->
    // 只有 z 序号 ≡ 0 的排被采样, 经过目标物的那一排从不采样 —— 鬼影一票证据都收不到)。
    const int phase = stride > 1 ? static_cast<int>(m_frame % stride) : 0;
    // 下标绕回 (i % n): 每帧采样的射线条数与相位无关。直接从 i = phase 起步会在点数少于
    // phase 时 (单测里的单点扫描) 一条都不采。
    for (int i = phase; i < n + phase; i += stride) {
        const auto& p = scan_body->points[i % n];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const Eigen::Vector3d end = pose.rot * Eigen::Vector3d(p.x, p.y, p.z) + pose.trans;
        const Eigen::Vector3d dir = end - pose.trans;
        const double len = dir.norm();
        if (len < step * 2) continue;
        const Eigen::Vector3d du = dir * (step / len);
        const double d_end = len - m_voxel;
        Eigen::Vector3d q = pose.trans + du;
        for (double d = step; d < d_end; d += step, q += du) {
            const int vx = static_cast<int>(std::floor(q.x() * inv));
            const int vy = static_cast<int>(std::floor(q.y() * inv));
            const int vz = static_cast<int>(std::floor(q.z() * inv));
            // 空体素一次位测试排除。位图是账本的派生索引 (增删都走 occSet / killVoxelLocked 同步),
            // 账本里没有的体素位图里也没有; 下面 find 失败只可能是瞬时不一致, 以账本为准。
            if (!occupied(vx, vy, vz)) continue;
            auto it = m_persistency.find(voxelKey(vx, vy, vz));
            if (it == m_persistency.end()) continue;   // 位图与账本不同步时以账本为准
            PersistencyVoxel& v = it->second;
            const Eigen::Vector3d pp = repPoint(v, vx, vy, vz);
            const double x2 = (q - pp).squaredNorm();
            if (!(x2 < r2)) continue;
            const uint16_t xm = static_cast<uint16_t>(std::sqrt(x2) * 1000.0 + 0.5);
            if (v.last_miss_frame != frame) {          // 本帧第一次: 挂到投票清单
                v.last_miss_frame = frame;
                v.free_x = xm;
                m_free_touch.emplace_back(voxelKey(vx, vy, vz), &v);
            } else if (xm < v.free_x) {                // 同一帧更近的观测: 只取最强的一次
                v.free_x = xm;
            }
        }
    }
    applyFreeVotes();
}

void OverlayMapMaintainer::beginPersistencySession() {
    ++m_session_id;
    if (m_session_id == 0) m_session_id = 1;
    m_session_start_s = -1.0;   // 下一帧重新记起点
    std::cout << "[OverlayMapMaintainer] new session=" << m_session_id << std::endl;
}

uint32_t OverlayMapMaintainer::currentUnitKey() const {
    switch (m_cfg.persistency_unit) {
        case 0:  return static_cast<uint32_t>(m_frame);
        case 1:  return static_cast<uint32_t>(m_frame);
        case 2:  return m_session_id;
        default: return m_day_index;
    }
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
}

namespace {
inline int floorDiv8(int v) { return (v - (v & 7)) >> 3; }   // 负坐标也按向下取整
inline int signExtend21(int64_t v) { return static_cast<int>(v & 0x100000 ? v - 0x200000 : v); }
inline bool samePointCoords(const PointType& a, const PointType& b) {
    return std::fabs(a.x - b.x) < 1e-6f && std::fabs(a.y - b.y) < 1e-6f &&
           std::fabs(a.z - b.z) < 1e-6f;
}
} // namespace

void OverlayMapMaintainer::occSet(int vx, int vy, int vz) {
    std::array<uint64_t, 8>& w = m_occ[voxelKey(floorDiv8(vx), floorDiv8(vy), floorDiv8(vz))];
    const int idx = ((vx & 7) * 8 + (vy & 7)) * 8 + (vz & 7);
    w[idx >> 6] |= (uint64_t(1) << (idx & 63));
    m_occ_cache_key = -1;          // m_occ 可能刚 rehash: 之前缓存的块指针作废
    m_occ_cache_words = nullptr;
}

void OverlayMapMaintainer::occClear(int vx, int vy, int vz) {
    const int64_t bk = voxelKey(floorDiv8(vx), floorDiv8(vy), floorDiv8(vz));
    auto it = m_occ.find(bk);
    if (it == m_occ.end()) return;
    const int idx = ((vx & 7) * 8 + (vy & 7)) * 8 + (vz & 7);
    it->second[idx >> 6] &= ~(uint64_t(1) << (idx & 63));
    m_occ_cache_key = -1;
    m_occ_cache_words = nullptr;
}

bool OverlayMapMaintainer::occupied(int vx, int vy, int vz) {
    const int64_t bk = voxelKey(floorDiv8(vx), floorDiv8(vy), floorDiv8(vz));
    if (bk != m_occ_cache_key) {
        auto it = m_occ.find(bk);
        m_occ_cache_key = bk;
        m_occ_cache_words = (it == m_occ.end()) ? nullptr : it->second.data();
    }
    if (!m_occ_cache_words) return false;
    const int idx = ((vx & 7) * 8 + (vy & 7)) * 8 + (vz & 7);
    return (m_occ_cache_words[idx >> 6] >> (idx & 63)) & 1u;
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

bool OverlayMapMaintainer::hitUnitAllows(const PersistencyVoxel& v) const {
    switch (m_cfg.persistency_unit) {
        case 0:  return true;                              // frame: 每帧
        case 1:  return v.last_view != m_view_id;          // view: 位姿移动超过阈值才算新视角。
                                                         // 静止时只有一个视角, 每体素只计一票。
        case 2:  return v.last_key != m_session_id;        // session
        default: return v.last_key != m_day_index;         // day
    }
}

bool OverlayMapMaintainer::freeUnitAllows(const PersistencyVoxel& v) const {
    switch (m_cfg.persistency_unit) {
        case 0:  return true;
        case 1:  return v.last_miss_view != m_view_id;     // 与 hit 完全对称
        case 2:  return v.last_miss_key != m_session_id;
        default: return v.last_miss_key != m_day_index;
    }
}

void OverlayMapMaintainer::voteHit(int64_t vk, double x) {
    auto it = m_persistency.find(vk);
    if (it == m_persistency.end()) return;
    PersistencyVoxel& v = it->second;
    const int d = map_evidence::stepTicks(x, m_sigma_hit, m_gain_ticks);
    v.last_frame = static_cast<uint32_t>(m_frame);
    if (d <= 0 || !hitUnitAllows(v)) return;
    v.last_view = m_view_id;
    if (m_cfg.persistency_unit >= 2) v.last_key = currentUnitKey();
    if (wOf(v) < map_evidence::kMaxW) {
        wRef(v) = map_evidence::applyHit(wOf(v), d);
        ++m_saverev;
    }
    ++m_w_votes;
    promoteIfConfirmedLocked(v);
}

void OverlayMapMaintainer::promoteIfConfirmedLocked(PersistencyVoxel& v) {
    if (v.promoted) return;
    // 门限直接比较 0~1 的浮点值 (此前先截断成整数再比, 对整数门限两者等价)。
    if (m_cfg.match_w_min > 0 && !(wOf(v) >= static_cast<float>(m_cfg.match_w_min))) return;
    if (!m_base_model || !m_base_model->points || v.pi >= m_base_model->points->size()) return;
    v.promoted = true;
    const PointType& r = m_base_model->points->points[v.pi];
    // 两条进匹配目标的通道都只收已确认的点: store 增量 (管道 Lifelong 任务取走) + commit sink
    // (当场进 provider 的关键帧点云)。match_w_min=0 时等价于旧行为 (提交即升格)。
    if (!m_pending_store) m_pending_store.reset(new CloudType());
    m_pending_store->push_back(r);
    ++m_target_rev;   // 目标里多了一个点: 目标缓存失效 (工作图点集没变, m_revision 不动)
    if (m_commit_sink) m_commit_sink(Eigen::Vector3d(r.x, r.y, r.z), wOf(v));
}

void OverlayMapMaintainer::applyFreeVotes() {
    const uint32_t frame = static_cast<uint32_t>(m_frame);
    for (auto& kv : m_free_touch) {
        PersistencyVoxel& v = *kv.second;
        const int d = map_evidence::stepTicks(static_cast<double>(v.free_x) * 0.001, m_sigma_free,
                                              m_gain_ticks);
        if (d <= 0 || !freeUnitAllows(v)) continue;
        // ★占据证据优先 (ELite 跨会话关联的规则: 新会话在该点关联距离内有点 -> 共存, 不删)。
        //   同一计票单位内已有扫描端点落在 r_hit (inlier_dist) 内的体素, 不叠加自由证据。
        //   删除的充要条件于是变成"没有扫描落在它附近, 且射线从它旁边穿过":
        //   - 今天的墙面与地图差 10cm (地图点在真实表面后面 10cm, 射线确实从它的位置穿过):
        //     仍有端点落在它 inlier_dist 内 -> 不衰减。否则每趟经过都掉 ~90, 第二趟就死,
        //     而新结构门控 (delta_min 0.5m) 又不允许在 10cm 外补点 -> 整面墙丢光。
        //   - 挪走的货物 / 挪了 0.5m 的墙: 附近没有端点 -> 自由证据照常衰减 -> 删除。
        //   (旧实现里同一帧的命中 +8 与 free -8 互相抵消, 等价于"命中优先"只在 hit/free 恰好
        //    同帧时成立; 掠射的 free 票常常出现在没有端点落进**同体素**的帧里, 于是净扣。)
        const bool hit_now = (m_cfg.persistency_unit == 0) ? (v.last_frame == frame)
                                                           : !hitUnitAllows(v);
        if (hit_now) continue;
        v.last_miss_view = m_view_id;
        if (m_cfg.persistency_unit >= 2) v.last_miss_key = currentUnitKey();
        const bool from_base = v.from_base;
        wRef(v) = map_evidence::applyFree(wOf(v), d);   // 减到 0 以下归零 = 判死
        ++m_saverev;      // 衰减/判死也是 w 变化
        ++m_w_decays;
        if (!(wOf(v) > 0.0f)) {
            killVoxelLocked(kv.first, v, true);
            m_persistency.erase(kv.first);
        }
    }
    m_free_touch.clear();
}

void OverlayMapMaintainer::killVoxelLocked(int64_t vk, PersistencyVoxel& v, bool dynamic_evidence) {
    const bool from_base = v.from_base;
    // 2026-12-02: 已经在目标里的点死了 -> 目标内容变了, 目标缓存要重建 (重建时判死快照把它剔掉)。
    if (v.promoted) ++m_target_rev;
    // 2026-12-02: 判死的统一出口 (free 证据归零 / 帧龄衰减 / 容量重置)。先写 meta 再动账本:
    // wRef 指向共享工作图的 meta[pi], 调用方 erase 账本条目后 v 就悬空了。
    wRef(v) = 0.0f;
    occClear(signExtend21(vk >> 42), signExtend21((vk >> 21) & 0x1FFFFF), signExtend21(vk & 0x1FFFFF));
    // 判死 = 工作图里这个体素上的点不再参与匹配、落盘时丢弃。底图点和
    // 提交进工作图的点 (不论是否已升格) 都要记: 后者除了在 m_cells 里回收, 还有一份
    // 拷贝已经追加进工作图 (addPoint -> m_base_model), 不记就会在落盘时
    // 按 base_voxel_w 复活 (见 annotateBaseWeightsRange)。
    m_dead_base.insert(vk);
    m_dead_dirty = true;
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

void OverlayMapMaintainer::observeHits(const PoseStamped& pose, const CloudType::Ptr& scan_body) {
    // A 阶段 (ELite 式 5/6): 占据证据 = 扫描端点, 记给**端点附近**的每个账本体素 (r_hit 内),
    // 强度随距离衰减 (见上方"w 证据模型"说明)。必须在雕刻之前: 同一帧里被命中的体素先拿到
    // 占据证据。每个计票单位每体素最多一票, 同一帧取最强的那次观测。
    //
    // 代价: 端点附近 27 个邻格里的账本体素都是候选。逐端点查 27 次哈希 = 8000×27×150ns
    // ≈ 32ms/帧 (实机 260 万条账本), 不可接受; 而 27 格里绝大多数是空的。所以
    //   1) 先按扫描体素分组 (同一扫描体素里的端点共用一组候选), 每组只收集一次候选;
    //   2) 候选收集用占用位图预筛, 只有确实在账本里的邻格才做哈希查找。
    // 新结构仍走 collectNovel 的持久化门控 (按 persistency_unit 计票) —— w 只衡量持久结构
    // 被重复看到的次数, 不会把瞬时点云抬成高可信。
    if (!m_last_world) m_last_world.reset(new CloudType());
    else m_last_world->clear();
    m_groups.clear();
    m_cand.clear();
    if (!scan_body || scan_body->empty()) return;
    const double inv = 1.0 / m_voxel;
    const double r2 = m_r_hit * m_r_hit;
    const uint32_t frame = static_cast<uint32_t>(m_frame);
    for (const auto& p : scan_body->points) {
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
            for (int a = -1; a <= 1; ++a)
                for (int b = -1; b <= 1; ++b)
                    for (int c = -1; c <= 1; ++c) {
                        const int nx = vx + a, ny = vy + b, nz = vz + c;
                        if (!occupied(nx, ny, nz)) continue;
                        const int64_t nk = voxelKey(nx, ny, nz);
                        auto it = m_persistency.find(nk);
                        if (it == m_persistency.end()) continue;   // 位图与账本不同步时以账本为准
                        Cand cd;
                        cd.key = nk;
                        cd.v = &it->second;
                        cd.p = repPoint(it->second, nx, ny, nz);
                        cd.best2 = r2;
                        m_cand.push_back(cd);
                        ++g.n;
                        if (a == 0 && b == 0 && c == 0) g.own = true;
                    }
            if (g.own) {   // 这个扫描体素自己就是账本体素: 每帧记一个点, 供 persistencyCoverage 统计
                PointType q;
                q.x = static_cast<float>(e.x());
                q.y = static_cast<float>(e.y());
                q.z = static_cast<float>(e.z());
                m_last_world->push_back(q);
            }
        }
        // 本帧最近的观测 (强度最高)。同一扫描体素里的端点共用这组候选, 只有距离计算;
        // 最强值同时记在**账本体素**上 (hit_x): 同一个体素会出现在相邻几个扫描体素组的
        // 候选里, "同帧取最强"必须是体素级的, 不能只是组内的。
        for (uint32_t i = g.off; i < g.off + g.n; ++i) {
            Cand& cd = m_cand[i];
            const double dx = e.x() - cd.p.x(), dy = e.y() - cd.p.y(), dz = e.z() - cd.p.z();
            const double d2 = dx * dx + dy * dy + dz * dz;
            if (d2 < cd.best2) {
                cd.best2 = d2;
                cd.has = true;
                const uint16_t xm = static_cast<uint16_t>(std::sqrt(d2) * 1000.0 + 0.5);
                PersistencyVoxel& cv = *cd.v;
                if (cv.last_frame != frame || xm < cv.hit_x) {
                    cv.last_frame = frame;
                    cv.hit_x = xm;
                }
            }
        }
    }
    // 帧末统一投票: 每个体素一票, 强度 = 体素上的本帧最强 (hit_x)。相邻扫描体素组里还有这个
    // 体素的候选 (cd.has 同样为真): 投过之后 hit_x 置回 0xFFFF, 再遇到就跳过。
    // (2026-12-02 前"取最强"只在组内成立: 先处理的邻组用弱证据占掉本视角唯一的一票,
    //  自己端点的满强度被每视角一票的门挡掉 —— 0.3m 间距的 27 点箱子换个视角只升格 6 个)
    for (auto& cd : m_cand) {
        if (!cd.has) continue;
        PersistencyVoxel& v = *cd.v;
        if (v.last_frame != frame || v.hit_x == 0xFFFFu) continue;
        const int d = map_evidence::stepTicks(static_cast<double>(v.hit_x) * 0.001, m_sigma_hit,
                                              m_gain_ticks);
        v.hit_x = 0xFFFFu;
        if (d <= 0 || !hitUnitAllows(v)) continue;
        v.last_view = m_view_id;
        if (m_cfg.persistency_unit >= 2) v.last_key = currentUnitKey();
        // 饱和后的命中仍是观测证据，但不会改变工作图，不应触发整图重写。
        if (wOf(v) < map_evidence::kMaxW) {
            wRef(v) = map_evidence::applyHit(wOf(v), d);
            ++m_saverev;
        }
        ++m_w_votes;
        promoteIfConfirmedLocked(v);
    }
    // Cand 里是指向账本条目的指针: 下一步 rayCarve 可能删掉条目 —— 用完立即清, 不留悬空指针。
    m_groups.clear();
    m_cand.clear();
}

// 实时帧和结算帧都要推进证据计数，否则整批结算共用一个视角和射线采样相位。
void OverlayMapMaintainer::beginObservationLocked(const PoseStamped& pose, bool confident) {
    ++m_frame;
    // 内存回收 (#6) 交给落盘时刻 (1h 一次, 全量扫一遍): 逐条回收太贵 (见 reclaim())。
    // 这里只留一个极大上限的安全阀, 防止长期不落盘时清单无限增长 (只有 key, 很小)。
    m_novel_votes = 0;
    m_novel_committed = 0;
    // 计票单位 = session/day 需要的记账
    if (pose.time > 0.0) {
        m_day_index = static_cast<uint32_t>(pose.time / 86400.0);
        if (m_session_start_s < 0.0) {
            m_session_start_s = pose.time;
        } else if (m_cfg.persistency_session_hours > 0 &&
                   pose.time - m_session_start_s > 3600.0 * m_cfg.persistency_session_hours) {
            beginPersistencySession();
            m_session_start_s = pose.time;
        }
    }
    // 落盘只有一条路径: 管道在 1h 定时器里调用 reclaim() 并写全量工作图 (map.overlay.pcd)。

    // 过桥/漂移期(位姿不可信): 不写、不雕刻, 避免污染地图
    if (!confident) { m_low_count = 0; return; }

    // 视角推进 (view 计票单位): 位姿相对上一个视角位移 >= view_min_trans 或旋转
    // >= view_min_rot_deg 才算新视角。2026-12-02: 原来硬编码 0.2m/2° (走廊里每秒 2~3 个
    // "视角", 同一个错位姿几秒就能把刚提交的墙确认到 anchor), 改为配置。
    const double view_trans = m_cfg.view_min_trans > 0.0 ? m_cfg.view_min_trans : 0.2;
    const double view_rot = m_cfg.view_min_rot_deg > 0.0 ? m_cfg.view_min_rot_deg : 2.0;
    if (!m_view_valid) {
        m_view_pose = pose;
        m_view_valid = true;
    } else {
        const double dxy = (pose.trans - m_view_pose.trans).norm();
        const Eigen::Matrix3d dR = pose.rot * m_view_pose.rot.transpose();
        const double dang =
            std::acos(std::max(-1.0, std::min(1.0, (dR.trace() - 1.0) * 0.5))) *
            57.2957795;
        if (dxy >= view_trans || dang >= view_rot) {
            ++m_view_id;
            if (m_view_id == 0) m_view_id = 1;
            m_view_pose = pose;
        }
    }
}

void OverlayMapMaintainer::onLocalizedLocked(const PoseStamped& pose, const CloudType::Ptr& scan_body,
                                       const MatchResult& match, bool pose_confident) {
    if (!scan_body || scan_body->empty()) return;
    beginObservationLocked(pose, pose_confident);
    if (!pose_confident) return;
    // A 阶段: 观测命中 -> w += 8。必须先于雕刻: 同一帧里被命中的体素
    // 立即更新上次视角, 雕刻的 view 门随即把它排除 (不被同帧自由票误伤)。
    observeHits(pose, scan_body);
    // 清除: 看到"本该有货的地方是空的" -> 移除该处 overlay
    rayCarve(pose, scan_body);

    if (m_cfg.pose_graph) {
        // L13: 变化关键帧缓冲, fitness 恢复或达阈值时 flush (GTSAM 位姿图平滑)
        if (match.fitness >= m_cfg.fitness_trigger) {
            m_low_count = 0;
            if (!m_buf.empty()) flushBuffer();
        } else if (++m_low_count >= m_cfg.min_confirm) {
            const double moved = m_have_last ? (pose.trans - m_last_add).norm() : 1e9;
            if (moved >= m_cfg.min_keyframe_dist) {
                KfBuf k; k.pose = pose; k.body = scan_body;
                m_buf.push_back(std::move(k));
                m_last_add = pose.trans;
                m_have_last = true;
                if (static_cast<int>(m_buf.size()) >= std::max(2, m_cfg.pg_min_keyframes)) flushBuffer();
            }
        }
    } else {
        // 新结构沉淀: 与 fitness 解耦. 新增点没有对应点, 不会进 fitness 的分子/分母,
        // 所以"环境变了"不一定让 fitness 下降; 反过来 low fitness 也可能只是稀疏/遮挡.
        // 真正的判据是几何证据: 离底图 > delta_min + 按计票单位重复确认 + 最小簇.
        collectNovel(pose, scan_body);
        m_low_count = 0;
    }

    // 衰减兜底: 长期未再观测的叠加体素移除
    // 帧龄衰减兜底 (默认关: w 模型已取代硬删): 只扫叠加几何, 每 16 帧一次。
    //   原来每帧全量扫 m_voxel_seen, 且只把它从"已见"表里删掉 —— 账本条目和升格点都还在,
    //   只是 getOverlay 不再吐出那个格里的点, 之后同体素还能再提交一个点 (模型里重复)。
    if (m_cfg.decay_frames > 0 && (m_frame % 16) == 0) decayStaleOverlayLocked();
}

void OverlayMapMaintainer::ensureBaseIndex() {
    if (m_base_indexed) return;
    m_base_indexed = true;
    if (!m_base_model || m_base_model->empty()) return;
    if (!m_base) {
        // S3 (2026-12-01): 快照只保留 xyz。原来复制整份 PointXYZINormal
        // (法向/曲率/强度对"最近距离"毫无用处), 259 万点就白占 124 MB。
        // 快照不再降采样: 工作图本身已按 m_voxel 降采样, 重复降采样不会减点,
        // 只会多一份中间云 (2.59M 点的临时副本 = 124 MB 峰值)。
        m_base.reset(new pcl::PointCloud<pcl::PointXYZ>());
        m_base->reserve(m_base_model->size());
        for (const auto& p : m_base_model->points->points) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            m_base->push_back(pcl::PointXYZ(p.x, p.y, p.z));
        }
        m_base->width = static_cast<uint32_t>(m_base->size());
        m_base->height = 1;
        m_base_kdtree.setInputCloud(m_base);
    }
    if (!m_base || m_base->empty()) return;
    m_has_base = true;
    // ★2026-11-30 内存: 不再单独维护 m_base_voxels (259 万条 = 79 MB)。
    //   "是否底图体素"在账本里本来就记着 (PersistencyVoxel::from_base),
    //   判死的底图体素被 erase 后 key 留在 m_dead_base —— 见 isBaseVoxel()。
}

// 新结构沉淀: 与 fitness 解耦.
// 新增点没有对应点, 不进 fitness 的分子/分母, 所以"环境变了"不一定会让 fitness 下降;
// 反过来 fitness 低也可能只是稀疏/遮挡. 判据只看几何证据:
//   1) 离底图 > delta_min (防"双层墙"), 底图同体素直接跳过(不解 KD);
//   2) 单帧同体素只算一个候选点;
//   3) 26 邻域最小簇 novel_min_cluster, 滤掉孤立噪点;
//   4) 按 persistency_unit 计票, 够 persist_hits 才写入.
void OverlayMapMaintainer::collectNovel(const PoseStamped& pose, const CloudType::Ptr& body) {
    if (!body || body->empty()) return;
    ensureBaseIndex();
    const int persist = std::max(1, m_cfg.persist_hits);
    const int min_cluster = m_cfg.novel_min_cluster;
    const double dmin2 = m_cfg.delta_min * m_cfg.delta_min;

    // 候选表只增不减会让长期运行内存无界: 每 600 帧清一次"很久没再看到"的候选.
    if (m_frame % 600 == 0 && !m_hits.empty()) {
        for (auto it = m_hits.begin(); it != m_hits.end();) {
            if (m_frame - static_cast<long>(it->second.last_frame) > 600) it = m_hits.erase(it);
            else ++it;
        }
    }

    struct Novel {
        PointType p;
        int cx = 0, cy = 0, cz = 0;
    };
    std::unordered_map<int64_t, Novel> novel;
    novel.reserve(body->size() / 4 + 16);
    // 整帧扫描的体素集合: 最小簇按它算. 已经沉淀/被底图覆盖的部分同样是"邻居",
    // 否则新长出来的一小块会因为邻居都被算成"非新体素"而误判成孤立噪点.
    std::unordered_set<int64_t> scan_voxels;
    scan_voxels.reserve(body->size());
    m_dbg_scan = 0; m_dbg_seen = 0; m_dbg_base = 0; m_dbg_kd = 0; m_dbg_cluster = 0;
    std::vector<int> idx(1);
    std::vector<float> sq(1);
    for (const auto& p : body->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        ++m_dbg_scan;
        const Eigen::Vector3d w = pose.rot * Eigen::Vector3d(p.x, p.y, p.z) + pose.trans;
        const int cx = static_cast<int>(std::floor(w.x() / m_voxel));
        const int cy = static_cast<int>(std::floor(w.y() / m_voxel));
        const int cz = static_cast<int>(std::floor(w.z() / m_voxel));
        const int64_t vk = voxelKey(cx, cy, cz);
        scan_voxels.insert(vk);
        if (novel.find(vk) != novel.end()) continue;                         // 同帧同体素只留一个点
        auto lit = m_persistency.find(vk);
        if (lit != m_persistency.end()) {
            if (lit->second.from_base) { ++m_dbg_base; continue; }   // 底图同一体素已有观测: 不是新结构
            lit->second.last_frame = m_frame; ++m_dbg_seen; continue;  // 已沉淀的叠加体素: 刷新存活
        }
        PointType q;
        q.x = static_cast<float>(w.x());
        q.y = static_cast<float>(w.y());
        q.z = static_cast<float>(w.z());
        // 底图 KD 树存的是 PointXYZ 快照 (S3): 用同类型查询。
        const pcl::PointXYZ qb(q.x, q.y, q.z);
        if (m_has_base && m_base_kdtree.nearestKSearch(qb, 1, idx, sq) > 0 &&
            sq[0] <= dmin2) {
            ++m_dbg_kd;
            continue;   // 离底图太近: 位姿误差/重采样差异, 不是新结构
        }
        Novel n;
        n.p = q;
        n.cx = cx;
        n.cy = cy;
        n.cz = cz;
        novel.emplace(vk, n);
    }
    // [诊断] 每 100 帧打一次分支计数 (定位"新结构不沉淀")。是全局状态, 不依赖本帧有没有新结构候选
    // (下面 novel.empty() 会提前返回), 所以先定义、两条路径都调。
    auto log_status = [&]() {
        if (m_frame % 100 != 0) return;
        std::cout << "[maint] scan=" << m_dbg_scan
                  << " seen=" << m_dbg_seen
                  << " base=" << m_dbg_base
                  << " kd=" << m_dbg_kd
                  << " cand=" << novel.size()
                  << " cluster_rej=" << m_dbg_cluster
                  << " votes=" << m_novel_votes
                  << " commits=" << m_novel_committed
                  // 判死的工作图体素总数 (底图 + 已升格进工作图的提交点; 全局, 精确):
                  // 账本是否在侵蚀工作图的直接度量 (tools/drive_report.py)。
                  // 行驶几分钟就从 0 涨到上万 = 在删真实的墙。
                  << " dead_base=" << m_dead_base.size() << std::endl;
    };
    if (novel.empty()) {
        log_status();
        return;
    }

    const uint32_t frame = static_cast<uint32_t>(m_frame);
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
        CandidateVoxel& cand = m_hits[kv.first];
        bool count = false;
        switch (m_cfg.persistency_unit) {
            case 0:  count = true; break;   // frame: 每帧
            case 1:  // view: 连续看到只算一票, 离开过视野再回来才 +1
                     count = (cand.last_frame == 0) || (frame > cand.last_frame + 1); break;
            case 2:  count = (cand.last_key != m_session_id); break;   // session
            default: count = (cand.last_key != m_day_index); break;    // day
        }
        cand.last_frame = frame;
        if (count) {
            if (cand.votes < 0xFFFF) ++cand.votes;
            if (m_cfg.persistency_unit >= 2) cand.last_key = currentUnitKey();
            ++m_novel_votes;
        }
        if (cand.votes >= persist) {
            addPoint(Eigen::Vector3d(n.p.x, n.p.y, n.p.z));
            m_hits.erase(kv.first);
            ++m_novel_committed;
        }
    }
    log_status();
}

void OverlayMapMaintainer::flushBuffer() {
    if (m_buf.empty()) return;
    optimizePoses();
    for (auto& k : m_buf) collectNovel(k.pose, k.body);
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
    out = m_pending_store;
    m_pending_store.reset();
}

// w-map 段级融合 (走出子图覆盖时的一次性记账):
//   命中票  -> 该段观测到的地图体素 w += gain (确认/成熟)
//   自由票  -> 射线穿过但段内无命中的底图体素 w -= gain (挪走/消失的衰减)
//   新结构  -> 离底图 > delta_min 的点按 persist_hits 提交 (融进工作图)
// 每种证据均与命中/雕刻同源, 只是打包一次性处理。


// w-map 段级融合 (走出子图覆盖时的一次性记账):
//   命中票  -> 该段观测到的地图体素 w += gain (确认/成熟)
//   自由票  -> 射线穿过但段内无命中的底图体素 w -= gain (挪走/消失的衰减)
//   新结构  -> 离底图 > delta_min 的点按 persist_hits 提交 (融进工作图)
// 每种证据均与命中/雕刻同源, 只是打包一次性处理。
void OverlayMapMaintainer::mergeChunkLocked(const PoseStamped& pose, const CloudType::Ptr& world) {
    if (!world || world->empty()) return;
    beginObservationLocked(pose, true);
    // world -> body (用该块自己的注册位姿逆变换), 之后走与普通帧完全相同的账目
    Eigen::Matrix4d Ti = Eigen::Matrix4d::Identity();
    Ti.block<3, 3>(0, 0) = pose.rot.transpose();
    Ti.block<3, 1>(0, 3) = -pose.rot.transpose() * pose.trans;
    CloudType::Ptr body(new CloudType());
    pcl::transformPointCloud(*world, *body, Ti);
    observeHits(pose, body);      // 命中票 (w += gain, view 门控)
    rayCarve(pose, body);         // 自由票 (w -= gain, 对称计票)
    collectNovel(pose, body);     // 新结构提交 (persist_hits 门控)
}

CloudType::Ptr OverlayMapMaintainer::snapshotOverlayLocked() {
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

// 叠加层点的 meta (保存用)。与此前保存合并处写死的规则相同, 只是从流水线挪到了账本这一侧:
// 新增结构的 V 和状态以后只需在这里接上。
VoxelMeta OverlayMapMaintainer::overlayMetaOf(const PersistencyVoxel& v) const {
    VoxelMeta m;
    m.w = wOf(v);
    m.flags = VoxelMeta::kNovel;                     // 本图新提交的结构 (随文件落盘, 载图门按它卡)
    if (m.w >= map_evidence::kStaticMarkW)
        m.flags = static_cast<std::uint8_t>(m.flags | VoxelMeta::kStatic);
    m.v = 0.5f;                                      // 未知: 账本要到 P3 变化学习才有 V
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
bool OverlayMapMaintainer::isBaseVoxel(int64_t vk) const {
    // 2026-12-02 审计: 只看**活的**底图体素。判死的体素不算 "底图已有结构" —— 否则 collectNovel 对它直接 continue,
    //   死体素在会话内永远不能重新提交 (addPoint 里"撤销判死"的分支不可达, 2026-12-02 审计发现)。
    //   墙拆了又堆回来时, 新结构要能重新进图 (仍需 persist_hits 多次观测确认)。
    auto it = m_persistency.find(vk);
    return it != m_persistency.end() && it->second.from_base;
}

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
    for (auto it = m_dynamic_keys.begin(); it != m_dynamic_keys.end();) {
        const long age = m_frame - static_cast<long>(it->second);
        if (age > ttl) {
            it = m_dynamic_keys.erase(it);
        } else {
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
    for (const auto& p : pts) {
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
    const size_t base_pts = m_base ? m_base->size() : 0;
    size_t cell_pts = 0;
    for (const auto& kv : m_cells) if (kv.second) cell_pts += kv.second->size();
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
