// ============================================================================
// session_map.cpp — v2 (ROLL 式段级临时建图), 见 session_map.h 顶部说明
// ============================================================================
#include "algorithms/localization/local_map/session_map.h"
#include <pcl/common/transforms.h>

#include <algorithm>
#include <cmath>
#include <iostream>

namespace rosiwit_slam {

static int64_t vkey(double x, double y, double z, double v) {
    const int64_t ix = static_cast<int64_t>(std::floor(x / v));
    const int64_t iy = static_cast<int64_t>(std::floor(y / v));
    const int64_t iz = static_cast<int64_t>(std::floor(z / v));
    return ((ix & 0x1FFFFF) << 42) | ((iy & 0x1FFFFF) << 21) | (iz & 0x1FFFFF);
}

// vkey 把坐标截成 21 位有符号; 反解时补回符号位 (只用于按距离裁剪命中表)。
static int64_t signExtend21(int64_t v) {
    v &= 0x1FFFFF;
    return (v & 0x100000) ? (v | ~int64_t(0x1FFFFF)) : v;
}

void SessionMap::reset(const PoseStamped& robot, double now_s) {
    anchor_ = robot;               // 兼容字段: 开图位姿
    robot_trans_ = robot.trans;    // 兼容旧成员语义
    robot_rot_ = robot.rot;        // 最近机器人姿态 (开图即更新)
    created_s_ = now_s;
    active_ = true;
    have_robot_ = true;
    capacity_warned_ = false;
    confirmed_ = newest_only_ = 0;
    m_kfs.clear();
    m_frame = 0;
    vox_rep_.clear();
    publishSize();
    view_.reset();
    view_dirty_ = true;
    // 开图即建第一个关键帧 (锚定在当前估计位姿)
    EpKf k;
    k.pose = robot;
    k.world.reset(new CloudType());
    m_kfs.push_back(std::move(k));
    std::cout << "[submap] v2 opened: anchor=(" << robot.trans.x() << ", "
              << robot.trans.y() << ") radius=" << cfg_.radius << std::endl;
}

void SessionMap::deactivate() {
    active_ = false;
    confirmed_ = newest_only_ = 0;
    publishSize();
    m_kfs.clear();
    m_frame = 0;
    vox_rep_.clear();
    view_.reset();
    view_dirty_ = true;
}

SessionMap::Snapshot SessionMap::snapshot() const {
    Snapshot s;
    s.cfg = cfg_;
    s.active = active_;
    s.anchor = anchor_;
    s.created_s = created_s_;
    s.robot_trans = robot_trans_;
    s.robot_rot = robot_rot_;
    s.have_robot = have_robot_;
    s.kfs = m_kfs;
    s.last_kf_pos = m_last_kf_pos_;
    s.vox_rep = vox_rep_;
    s.kf_seq = m_kf_seq;
    s.frame = m_frame;
    return s;
}

void SessionMap::restore(const Snapshot& s) {
    cfg_ = s.cfg;
    active_ = s.active;
    anchor_ = s.anchor;
    created_s_ = s.created_s;
    robot_trans_ = s.robot_trans;
    robot_rot_ = s.robot_rot;
    have_robot_ = s.have_robot;
    m_kfs = s.kfs;
    m_last_kf_pos_ = s.last_kf_pos;
    vox_rep_ = s.vox_rep;
    m_kf_seq = s.kf_seq;
    m_frame = s.frame;
    view_.reset();
    view_dirty_ = true;
    capacity_warned_ = false;
    confirmed_ = newest_only_ = 0;
    for (const auto& kv : vox_rep_) {
        if (kv.second.n >= static_cast<uint32_t>(std::max(1, cfg_.min_kf_hits))) ++confirmed_;
        else if (!m_kfs.empty() && kv.second.last_kf == m_kfs.back().seq) ++newest_only_;
    }
    publishSize();
}

void SessionMap::pruneKfs() {
    // 关键帧级裁剪: 质心超出 radius×1.5 的关键帧整体丢弃 (内存恒定的最后兜底)。
    // 2026-12-02 审计 C4: 原来是 x1.2 且每帧 update() 末尾都跑, 比 popLeavingKfs (同半径, 每 25 tick 且在 update 之后)
    //   先把离开的帧删掉了 -> "走出覆盖 = 融合+雕刻一次" 行驶时几乎永不触发 (AO7 21h 账本零变化的根因)。
    //   现在: 管道每 tick 先 popLeavingKfs (x1.2) 结算, 这里只做 x1.5 兜底。
    const double r = cfg_.radius * 1.5;
    const double r2 = r * r;
    Eigen::Vector3d ref = m_kfs.back().centroid;   // 以最新关键帧为参考
    if (have_robot_) ref = robot_trans_;
    // ★先判有没有要裁的帧, 没有就原样返回、绝不碰 m_kfs。
    //   不能先 move 再按条件 swap: 没裁剪时 nk.size()==m_kfs.size() 不 swap,
    //   m_kfs 里全是 move 后的空壳 (world==nullptr), 下一帧 update() 里
    //   push_back 直接 SIGSEGV (2026-11-26 实机: 子图一开必崩, 根因即此)。
    bool any_prune = false;
    for (const auto& k : m_kfs) {
        // centroid 在 update() 里由世界系点累加得到 (acc += w), 不要再乘 kf.pose:
        // 旧写法把世界系质心又当成本体系变换了一次, 机器人离地图原点 >radius 时
        // (c ≈ 2*位置) 会把全部关键帧裁掉 -> 子图在远处永远是空的 (2026-11-28 发现)。
        const Eigen::Vector3d c = k.centroid;
        if ((c - ref).squaredNorm() > r2) { any_prune = true; break; }
    }
    if (!any_prune) return;
    std::vector<EpKf> nk;
    nk.reserve(m_kfs.size());
    for (auto& k : m_kfs) {
        const Eigen::Vector3d c = k.centroid;
        if ((c - ref).squaredNorm() > r2) { forgetKfVoxels(k); continue; }   // 裁掉的帧把体素计数减回去
        nk.push_back(std::move(k));
    }
    const bool removed_newest = nk.empty() || nk.back().seq != m_kfs.back().seq;
    m_kfs.swap(nk);
    if (removed_newest) rebuildKfHits();
    view_dirty_ = true;
}

void SessionMap::update(const CloudType& scan_body, const PoseStamped& pose_world,
                        const obs_ledger::ObservationRef& obs,
                        const std::shared_ptr<const BeamRays>& rays, bool force_new_kf) {
    if (!active_ || scan_body.empty()) return;
    if (!pose_world.trans.allFinite() || !pose_world.rot.allFinite()) return;

    // 最新关键帧还没有点 (刚 reset/flush 后) -> 本帧就写进去
    // 最新关键帧还没有点 (reset 刚建的空帧 / flush 后) -> 本帧直接写进它, 不新建
    const bool back_empty = m_kfs.empty() || !m_kfs.back().world || m_kfs.back().world->empty();
    bool new_kf = m_kfs.empty();
    // 原地转向也要产出新关键帧 (2026-12-24): 只按平移建帧时, 原地旋转看到的新
    // 视角永远进不了子图. 旋转门限取固定 15° (非配置参数; 只用于建帧, 不控制定位).
    constexpr double kKfMinYawDeg = 15.0;
    if (!m_kfs.empty() && !back_empty) {
        const Eigen::Vector3d dp = pose_world.trans - m_kfs.back().pose.trans;
        const Eigen::Matrix3d Rrel = pose_world.rot * m_kfs.back().pose.rot.transpose();
        const double dyaw = std::atan2(Rrel(1, 0), Rrel(0, 0));
        const bool moved = (dp.norm() >= cfg_.kf_min_dist);
        const bool turned = (std::fabs(dyaw) * 57.29577951308232 >= kKfMinYawDeg);
        new_kf = (m_kfs.empty() || moved || turned);
    }
    // 大变化区 (2026-12-27, P4): 调用方指定 (桥接准备期的临时层进入帧) —— 静止时底图解释不了的新结构也要进子图,
    // 否则联合目标永远解释不了扫描, 准备阶段凑不出有效帧。每次进入准备最多强制一帧 (调用方保证), 不会按帧堆积。
    // 最新关键帧是空的时本来就会写进它 (back_empty), 不必新建。
    if (force_new_kf && !m_kfs.empty() && !back_empty) new_kf = true;
    // 注: 子图大角度倾斜的根因在写入位姿/修正变换 (旧代码把 solver 的 roll/pitch
    // 带进 applyWorldCorrection), 已在上游用 yaw-only 修正修复; 这里不再用倾斜
    // 门槛拒绝帧, 避免把正常坡道/转向帧卡在子图外.
    robot_trans_ = pose_world.trans;
    robot_rot_ = pose_world.rot;
    have_robot_ = true;
    ++m_frame;
    // 2026-12-02 现场修复: 关键帧只由"移动"驱动 (原 kf_min_frames 帧数分支是死代码, I1 激活后
    //   静止时每 N 帧存一整帧扫描, 而裁剪只按半径 -> 5.5h 涨 6GB)。静止时子图不为空由
    //   back_empty 就地填入保证 (I1 的真正修复)。
    const bool store_scan = new_kf || back_empty;
    if (new_kf) {
        EpKf k;
        k.pose = pose_world;
        k.world.reset(new CloudType());
        newest_only_ = 0;
        m_kfs.push_back(std::move(k));
        // 硬上限: 半径内原地来回开时 pruneKfs (按距离) 永不删除, 必须 FIFO 丢最老。
        //   丢帧同步减回体素计数 (vox_rep_), 否则视图会留下只被丢弃帧支撑的体素。
        if (cfg_.max_keyframes > 0) {
            while (m_kfs.size() > cfg_.max_keyframes && m_kfs.size() > 1) {
                forgetKfVoxels(m_kfs.front());
                m_kfs.erase(m_kfs.begin());
            }
        }
        view_dirty_ = true;
    }
    // ★一个关键帧只存一次扫描 (2026-11-26 实机: 子图"全是糊的"):
    //   旧实现把**每一帧**的扫描都按当时的世界位姿堆进同一个关键帧。位姿每帧
    //   有零点几度的抖动/融合滞后, 几百帧叠加就在同一面墙上形成"毛边图层",
    //   厚度随距离放大 —— 子图作为匹配目标完全不可用。
    //   ROLL 式临时建图: 关键帧只在其创建时记录一帧扫描, 帧间不再堆积;
    //   子图 = 少量关键帧扫描的并集, 每个关键帧内部自洽 (无跨帧位姿抖动)。
    if (store_scan) {
        EpKf& kf = m_kfs.back();
        // 空关键帧就地填充前换新点云指针: 防止与修正前 Snapshot 共享并在原地追加.
        if (back_empty) kf.world.reset(new CloudType());
        kf.pose = pose_world;
        kf.seq = ++m_kf_seq;
        kf.obs = obs;                 // 采集时的身份、单位与准入结论, 结算时原样带回
        kf.trusted = obs.trusted;
        kf.rays = rays;
        kf.world->reserve(scan_body.size());
        Eigen::Vector3d acc = Eigen::Vector3d::Zero();
        size_t npts = 0;
        // 动态点剔除: 统计每个体素在多少个**关键帧**里出现过 (同一关键帧内先按体素去重,
        // 否则一帧里同一个行人几十个点就把票数堆满了)。缺失/少于阈值 => 瞬态, 不进视图。
        // 体素表增量维护: 同一关键帧内同体素只算一次 (与原 vox_rep_ 计票规则一致)。
        // 总是维护 (min_kf_hits<=1 时也维护): 视图现在直接从这张表扫描出来。
        for (const auto& p : scan_body.points) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            const Eigen::Vector3d w =
                pose_world.rot * Eigen::Vector3d(p.x, p.y, p.z) + pose_world.trans;
            PointType q = p;
            q.x = static_cast<float>(w.x());
            q.y = static_cast<float>(w.y());
            q.z = static_cast<float>(w.z());
            // 以最终存储的 float 坐标为准，避免跨体素边界后无法撤回原票。
            recordVoxel(q, kf.seq);
            kf.world->push_back(q);
            acc += w;
            ++npts;
        }
        if (npts) kf.centroid = acc / static_cast<double>(npts);
        view_dirty_ = true;   // 有新点进来才标脏 (原来每次 update 都标脏 -> 每秒白重建一次)
    }

    // 关键帧级裁剪: 质心超出 radius×1.2 的关键帧整体丢弃
    pruneKfs();
    publishSize();
}

std::vector<SessionMap::EpKf> SessionMap::popAllKfs(bool keep_newest, size_t keep_n) {
  std::vector<EpKf> out;
  // keep_newest=true: 保留最新的 keep_n 帧 (默认 1), 把更老的搬走。
  // keep_n > 1 用于"锚回底图后的周期结算": 子图要留一个桥接窗口,
  // 不能只留 1 帧 (否则下次进桥接子图为空/太薄, 必须重建)。
  const size_t keep = keep_newest ? std::max<size_t>(1, keep_n) : 0;
  if (m_kfs.size() <= keep) return out;   // 没有更老的帧可交, 保持子图原样
  const size_t pop_n = m_kfs.size() - keep;
  out.reserve(pop_n);
  for (size_t i = 0; i < pop_n; ++i) out.push_back(std::move(m_kfs[i]));
  m_kfs.erase(m_kfs.begin(),
              m_kfs.begin() + static_cast<std::vector<EpKf>::difference_type>(pop_n));
  settleKfs(out, m_kfs.empty());
  return out;
}

void SessionMap::settleKfs(std::vector<EpKf>& kfs, bool removed_newest) {
    // 整批按退出前的票数过滤，撤票必须使用原始点云 (包括被滤掉的瞬态点)。
    std::vector<CloudType::Ptr> filtered;
    if (cfg_.min_kf_hits > 1) {
        filtered.reserve(kfs.size());
        for (const auto& k : kfs) {
            CloudType::Ptr kept(new CloudType());
            if (k.world) {
                kept->reserve(k.world->size());
                for (const auto& p : k.world->points)
                    if (!voxelTransient(vkey(p.x, p.y, p.z, cfg_.voxel))) kept->push_back(p);
            }
            filtered.push_back(std::move(kept));
        }
    }
    if (removed_newest) rebuildKfHits();
    else for (const auto& k : kfs) forgetKfVoxels(k);
    for (size_t i = 0; i < filtered.size(); ++i) kfs[i].world.swap(filtered[i]);
    view_.reset();
    view_dirty_ = true;
    publishSize();
}

namespace {
// 把一个刚体变换作用到一帧世界系点云 + 质心上
void transformKfCloud(SessionMap::EpKf& k, const Eigen::Matrix3d& R, const Eigen::Vector3d& t) {
    // Authorization belongs to the capture pose. A corrected keyframe remains
    // usable for tracking but cannot replay stale world-space permission.
    if (t.squaredNorm() > 1e-12 || !R.isApprox(Eigen::Matrix3d::Identity(), 1e-9)) {
        k.trusted = k.obs.trusted = false;
        k.obs.area.reset();
        k.rays.reset();
    }
    if (k.world && !k.world->empty()) {
        Eigen::Affine3d A = Eigen::Affine3d::Identity();
        A.linear() = R;        // x' = R x + t (不用 .translate() 右乘: 平移会被旋转)
        A.translation() = t;
        CloudType::Ptr w(new CloudType());
        pcl::transformPointCloud(*k.world, *w, A);
        const Eigen::Vector4f dims(k.world->width, k.world->height, 1.0f, 1.0f);
        k.world = w;
        k.world->width = static_cast<uint32_t>(dims.x());
        k.world->height = static_cast<uint32_t>(dims.y());
    }
    k.centroid = R * k.centroid + t;
}
}  // namespace

void SessionMap::publishSize() {
    // 从 vox_rep_ 精确统计可见体素：增量计数器在“跨 min_kf_hits 门槛”和
    // forgetKfVoxels 删除时会漏减/重复计数，不能用它做抽样分母和 BRIDGING 触发。
    if (!active_ || m_kfs.empty()) {
        confirmed_ = newest_only_ = 0;
        m_cached_size.store(0);
        return;
    }
    const uint32_t min_hits = static_cast<uint32_t>(std::max(1, cfg_.min_kf_hits));
    const bool filter_transient = cfg_.min_kf_hits > 1;
    const uint32_t newest_seq = m_kfs.empty() ? 0u : m_kfs.back().seq;
    size_t confirmed = 0, newest = 0;
    for (const auto& kv : vox_rep_) {
        const VoxRep& e = kv.second;
        if (e.n == 0) continue;
        if (e.n >= min_hits) ++confirmed;
        else if (!filter_transient || e.last_kf == newest_seq) ++newest;
    }
    confirmed_ = confirmed;
    newest_only_ = newest;
    const size_t n = confirmed_ + newest_only_;
    m_cached_size.store(cfg_.max_points ? std::min(n, cfg_.max_points) : n);
}

void SessionMap::recordVoxel(const PointType& p, uint32_t seq) {
    auto& v = vox_rep_[vkey(p.x, p.y, p.z, cfg_.voxel)];
    // 同一关键帧连续处理，序号即可去重，无需每帧另建哈希集合。
    if (v.n && v.last_kf == seq) return;
    if (!v.n) { v.x = p.x; v.y = p.y; v.z = p.z; }
    v.last_kf = seq;
    ++v.n;
    const auto min_hits = static_cast<uint32_t>(std::max(1, cfg_.min_kf_hits));
    if (v.n == min_hits) ++confirmed_;
    else if (v.n < min_hits) ++newest_only_;
}

void SessionMap::rebuildKfHits() {
    vox_rep_.clear();
    confirmed_ = newest_only_ = 0;
    for (const auto& k : m_kfs) {
        newest_only_ = 0;
        if (!k.world) continue;
        for (const auto& p : k.world->points) recordVoxel(p, k.seq);
    }
    publishSize();
}

void SessionMap::forgetKfVoxels(const EpKf& kf) {
    if (!kf.world || kf.world->empty()) return;
    std::unordered_set<int64_t> seen;
    seen.reserve(kf.world->size() * 2 + 1);
    for (const auto& p : kf.world->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const int64_t vk = vkey(p.x, p.y, p.z, cfg_.voxel);
        if (!seen.insert(vk).second) continue;
        auto it = vox_rep_.find(vk);
        if (it == vox_rep_.end()) continue;
        if (it->second.n == static_cast<uint32_t>(std::max(1, cfg_.min_kf_hits))) {
            --confirmed_;
            if (it->second.n > 1 && it->second.last_kf == m_kfs.back().seq) ++newest_only_;
        }
        --it->second.n;
        if (it->second.n == 0) vox_rep_.erase(it);
    }
}

size_t SessionMap::applyExitCorrection(const PoseStamped& reliable) {
    if (m_kfs.empty()) return 0;
    // ROLL Fig.3 简化闭式解: 里程计因子把关键帧串联, 两端各一个全局匹配因子。
    // 当只有末端一个可靠位姿时, 最优解 = 把末端残差按序号线性分摊到全部关键帧
    // (漂移平滑假设下的线性摊平 ≈ GTSAM 解, 免依赖)。
    // ★ 2026-12-02 审计 C3: v2 存的是世界系点云, 只改 pose 不动点 = 对跟踪目标/结算空操作。
    //   每帧用 T_i = pose_new_i ∘ pose_old_i⁻¹ 刚体搬点云和质心, 再重建 vox_rep_。
    const size_t n = m_kfs.size();
    const Eigen::Vector3d d_last = reliable.trans - m_kfs.back().pose.trans;
    const Eigen::Matrix3d dR_last = reliable.rot * m_kfs.back().pose.rot.transpose();
    Eigen::Quaterniond qd(dR_last);
    qd.normalize();
    const Eigen::Quaterniond q_id = Eigen::Quaterniond::Identity();
    for (size_t i = 0; i < n; ++i) {
        const double a = (n > 1) ? static_cast<double>(i) / static_cast<double>(n - 1) : 1.0;
        const PoseStamped old = m_kfs[i].pose;
        // 旋转残差同样按 a 分摊: Δ(a) = slerp(I, Δ, a), 在世界系左乘到该帧原姿态上
        // (末帧 a=1 => Δ·old.rot = reliable.rot, 与平移的 old + d_last = reliable.trans 对称)。
        // ★旧写法 q0.slerp(a, qd) 是把关键帧的**绝对姿态**朝**残差增量**插值: 末帧被赋成增量本身
        //   (≈单位阵), 点云跟着被转掉整个车体安装横滚/航向。2026-12-10 现场 (BP6): 位姿一直是对的
        //   (位姿走 C = Tout·Tin⁻¹ 的矩阵公式), 子图却在退出桥接后混进 roll≈40° 的飞点。
        const Eigen::Quaterniond qi = q_id.slerp(a, qd).normalized();
        m_kfs[i].pose.trans += a * d_last;
        m_kfs[i].pose.rot = qi.toRotationMatrix() * old.rot;
        const Eigen::Matrix3d R = m_kfs[i].pose.rot * old.rot.transpose();
        const Eigen::Vector3d t = m_kfs[i].pose.trans - R * old.trans;
        transformKfCloud(m_kfs[i], R, t);
    }
    rebuildKfHits();
    view_dirty_ = true;
    return n;
}

void SessionMap::applyCorrection(const Eigen::Matrix4d& C) {
    if (!active_) return;
    // 2026-12-02 审计 C3: 点云/质心一起搬, vox_rep_ 重建 (v1 是逐点变换的, v2 丢了这半截)
    const Eigen::Matrix3d R = C.block<3, 3>(0, 0);
    const Eigen::Vector3d t = C.block<3, 1>(0, 3);
    for (auto& k : m_kfs) {
        k.pose.rot = R * k.pose.rot;
        k.pose.trans = R * k.pose.trans + t;
        transformKfCloud(k, R, t);
    }
    rebuildKfHits();
    view_dirty_ = true;
}



std::vector<SessionMap::EpKf> SessionMap::popLeavingKfs(const Eigen::Vector3d& cur_xy) {
    // 走出覆盖: 关键帧质心距当前机器人位置 > radius×1.2 → 整帧退出。
    // 退出前管道会对每帧做一次「融合+雕刻」(w 账本记账), 然后这些帧不再属于子图。
    std::vector<EpKf> out;
    const double r2 = (cfg_.radius * 1.2) * (cfg_.radius * 1.2);
    // ★先判有没有要退出的帧, 没有就原样返回、绝不碰 m_kfs。
    //   不能先 move 再按条件 swap: 没有退出帧时 m_kfs 会剩下 move 后的空壳
    //   (world==nullptr), 下一帧 update() 里 push_back 直接 SIGSEGV。
    bool any_leaving = false;
    for (const auto& k : m_kfs) {
        const Eigen::Vector3d c = k.centroid;   // 世界系质心, 见 pruneKfs 注释
        if ((c.head<2>() - cur_xy.head<2>()).squaredNorm() > r2) { any_leaving = true; break; }
    }
    if (!any_leaving) return out;
    std::vector<EpKf> keep;
    keep.reserve(m_kfs.size());
    for (auto& k : m_kfs) {
        const Eigen::Vector3d c = k.centroid;
        if ((c.head<2>() - cur_xy.head<2>()).squaredNorm() > r2) out.push_back(std::move(k));
        else keep.push_back(std::move(k));
    }
    const bool removed_newest = keep.empty() || keep.back().seq != m_kfs.back().seq;
    m_kfs.swap(keep);
    settleKfs(out, removed_newest);
    std::cout << "[submap] leaving chunk: " << out.size() << " kfs merged out (remained "
              << m_kfs.size() << ")" << std::endl;
    return out;
}

CloudType::Ptr SessionMap::pointsWorld() const {
    if (view_ && !view_dirty_) return view_;
    CloudType::Ptr out(new CloudType());
    if (!active_ || m_kfs.empty()) return out;
    // 视图 = 体素表的线性扫描 (一个体素一个代表点):
    //   过滤: 关键帧数 >= min_kf_hits (静态结构) 或是最新关键帧的点 (免过滤, 保证子图刚开/刚移动时视图不为空)。
    //   2026-12-02: 原来每次重建把所有关键帧的点逐个哈希去重 (每秒几十万次插入), 现在只扫一遍表。
    //   顺便修了 M6: 旧帧的瞬态点先占住体素导致最新帧同体素的点被去重掉、什么都不发。
    const bool filter_transient = (cfg_.min_kf_hits > 1);
    const uint32_t newest_seq = m_kfs.back().seq;
    // 用与下方过滤完全相同的口径统计可见体素数（不依赖可能滞后的增量计数）。
    size_t total = 0;
    for (const auto& kv : vox_rep_) {
        const VoxRep& e = kv.second;
        if (e.n == 0) continue;
        if (filter_transient && e.n < static_cast<uint32_t>(cfg_.min_kf_hits) &&
            e.last_kf != newest_seq) continue;
        ++total;
    }
    const size_t limit = cfg_.max_points ? std::min(total, cfg_.max_points) : total;
    out->reserve(limit);
    size_t sample = 0;
    if (limit < total && !capacity_warned_) {
        std::cout << "[submap] view cap reached (" << limit << ")" << std::endl;
        capacity_warned_ = true;
    }
    for (const auto& kv : vox_rep_) {
        const VoxRep& e = kv.second;
        if (e.n == 0) continue;
        if (filter_transient && e.n < static_cast<uint32_t>(cfg_.min_kf_hits) && e.last_kf != newest_seq) continue;
        // 等距抽取恰好 limit 个点，不分配超上限的中间点云。
        sample += limit;
        if (sample < total) continue;
        sample -= total;
        PointType q;
        q.x = e.x; q.y = e.y; q.z = e.z;
        q.intensity = 0.0f;
        out->push_back(q);
    }
    out->width = static_cast<uint32_t>(out->size());
    out->height = 1;
    out->is_dense = false;
    view_ = out;
    view_dirty_ = false;
    return view_;
}

CloudType::Ptr SessionMap::pointsWorld(const Eigen::Vector3d& center, double radius) const {
    CloudType::Ptr full = pointsWorld();
    CloudType::Ptr out(new CloudType());
    if (!full || full->empty()) return out;
    const double r2 = radius * radius;
    for (const auto& p : full->points) {
        const double dx = p.x - center.x(), dy = p.y - center.y();
        if (dx * dx + dy * dy <= r2) out->push_back(p);
    }
    out->width = static_cast<uint32_t>(out->size());
    out->height = 1;
    return out;
}

bool SessionMap::voxelTransient(int64_t vk) const {
    if (cfg_.min_kf_hits <= 1) return false;
    auto it = vox_rep_.find(vk);
    // 缺记录 = 没有证据/未见过 -> 按支持处理 (不误删)
    return it != vox_rep_.end() && it->second.n < static_cast<uint32_t>(cfg_.min_kf_hits);
}


}  // namespace rosiwit_slam
