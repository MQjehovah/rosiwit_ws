// ============================================================================
// session_map.h — 突变场景用的滚动子图 v2 (ROLL 式段级临时建图)
//
// 参考论文: ROLL (IROS 2022, arXiv:2203.03923) —— Long-Term Robust LiDAR-based
// Localization With Temporary Mapping in Changing Environments.
//
// v1 的问题: 点存进单一哈希表 (anchor 系), 丢失了"这段点是什么时候/以什么位姿
// 注册"的来源信息 —— 导致 (1) 桥接期的漂移只能整图刚性搬移 (zip-up), 段内
// 漂移无法摊平; (2) 掠射 free 证据按帧计数, 静止时误删真实几何。
//
// v2 (ROLL 式):
//   * 桥接期的扫描按【关键帧】注册 (每 kf_min_dist 米或原地转向约 15° 一个),
//     每个关键帧带着自己注册时的估计位姿 —— 保留来源信息
//   * 段结束时 (重锚成功), 用可靠匹配位姿作为末端约束, 把整段的漂移按关键帧
//     序号线性摊平 (ROLL Fig.3 两全局因子位姿图的简化闭式解) —— 段级修正
//   * 动态点剔除 (2026-11-28): 体素必须在 >= min_kf_hits 个关键帧里出现过才进视图/
//     融合 —— 行人、门、反光等单帧瞬态只出现在 1 个关键帧, 自然被淘汰; 静态结构在
//     沿途多个关键帧里重复出现. 最新关键帧不过滤, 保证子图刚开/刚移动时视图不为空.
//     (旧版在这里按"扫描点体素"投 free 票, 投错了对象 —— 静止 3 帧就把全部点判死,
//      见 131ee52; 现在的判据只看"跨关键帧重复观测", 不依赖射线.)
//   * 视图 = 全体关键帧点 变换→合并→体素去重 (缓存), 动态瞬态体素跳过
// ============================================================================
#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <Eigen/Eigen>

#include "slam_core/slam_types.h"
#include "algorithms/localization/maintainer/observation_ledger.h"

namespace rosiwit_slam {

class SessionMap {
public:
  struct Config {
    double radius = 25.0;        // 机器人周围保留半径 (m); 超出的关键帧整体裁剪
    double voxel = 0.15;         // 视图合并时的体素去重 (m)
    size_t max_points = 400000;  // 视图点数上限 (0 不限)
    double kf_min_dist = 1.0;    // 关键帧最小间距 (m)
    // 2026-12-02 现场: 关键帧只由"移动"驱动 (帧数触发会让静止时每 N 帧存一整帧扫描,
    //   而裁剪只按半径 -> 5.5h 涨 6GB)。max_keyframes: 半径内原地来回开时的硬上限,
    //   超出按 FIFO 丢最老 (每帧 ~0.5MB, 400 帧 ~200MB)。
    size_t max_keyframes = 400;
    int min_kf_hits = 2;         // 动态点剔除: 体素至少被 N 个关键帧看到才保留 (0/1=关闭)
                                 // 单关键帧出现的点通常是行人/门/反光等瞬态。最新关键帧
                                 // 例外 (不过滤), 保证子图刚开/刚移动时视图不为空。
  };

  void configure(const Config& c) { cfg_ = c; }
  const Config& config() const { return cfg_; }

  /// 开图 (位姿可信时调用)
  void reset(const PoseStamped& robot, double now_s);
  bool active() const { return active_; }
  const PoseStamped& anchor() const { return anchor_; }
  double ageS(double now_s) const { return active_ ? (now_s - created_s_) : 0.0; }
  /// 匹配视图点数，按关键帧增减维护，桥接门控不依赖调试话题是否发云。
  size_t size() const { return sizeCached(); }
  size_t keyframes() const { return m_kfs.size(); }
  /// 最新关键帧的注册位姿 (无关键帧时返回 false). 供段级修正把"末端可靠位姿"
  /// 换算到该关键帧时刻, 避免把关键帧之后的运动误当成漂移摊进子图.
  bool lastKeyframePose(PoseStamped& out) const {
    if (m_kfs.empty()) return false;
    out = m_kfs.back().pose;
    return true;
  }
  size_t sizeCached() const { return m_cached_size.load(); }

  /// 桥接注册: 一帧机体系点云 + 当时的估计位姿。
  /// 内部: 变换到世界系 → 追加到当前关键帧 (按距离/帧数滚动切新关键帧) →
  ///       掠射 free 投票 (每帧每体素一票) → 老关键帧裁剪。
  /// obs / trusted / rays (2026-12-27): 这一帧扫描的观测身份、采集时是否过了写图门、写图用的射线。
  void update(const CloudType& scan_body, const PoseStamped& pose_world,
              const obs_ledger::ObservationRef& obs = obs_ledger::ObservationRef(),
              const std::shared_ptr<const BeamRays>& rays = std::shared_ptr<const BeamRays>(),
              bool force_new_kf = false);   // 2026-12-27 P4: 桥接准备期的临时层进入帧 (静止也建新关键帧)

  /// 段级出口修正 (ROLL Fig.3 简化闭式解): 用重锚得到的可靠位姿作为末端约束,
  /// 把整段关键帧的漂移按序号线性摊平。返回参与修正的关键帧数。
  size_t applyExitCorrection(const PoseStamped& reliable);

  /// zip-up 兼容入口: C 为 world 系修正变换, 作用于全部关键帧位姿。
  void applyCorrection(const Eigen::Matrix4d& C);

  /// 旧接口兼容: (dR, dT) 形式的 zip-up
  void applyWorldCorrection(const Eigen::Matrix3d& dR, const Eigen::Vector3d& dT) {
    if (!active_) return;
    Eigen::Matrix4d C = Eigen::Matrix4d::Identity();
    C.block<3, 3>(0, 0) = dR;
    C.block<3, 1>(0, 3) = dT;
    applyCorrection(C);
  }

  /// 世界系合并视图 (体素去重 + 半径裁剪, 带缓存)。
  /// intensity = 0 (v2 子图是纯几何; w 账本在 maintainer 侧)。
  CloudType::Ptr pointsWorld() const;
  /// 只取 center 周围 radius 内的点 (走同一份缓存, 距离筛选)
  CloudType::Ptr pointsWorld(const Eigen::Vector3d& center, double radius) const;

  /// 关闭并清空 (重新看到高可信几何时调用)
  void deactivate();

  /// 修正前状态快照: 用于重锚/大修正失败时回滚 (点云共享只读, 修正路径会新分配点云;
  /// update 写入空关键帧前也会换新指针, 因此快照不会被后续修改污染).
  struct Snapshot;
  Snapshot snapshot() const;
  void restore(const Snapshot& s);

  /// 段内关键帧 (注册位姿 + 世界系点云)。走出覆盖时整体交给 w 账本融合。
  struct EpKf {
    PoseStamped pose;          // 注册时的估计位姿 (world)
    CloudType::Ptr world;      // 世界系点云 (观测时变换)
    Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
    uint32_t seq = 0;          // 关键帧序号 (视图里"最新帧免过滤"用)
    // 2026-12-27 (任务书 4.2): 这一帧扫描的观测身份、采集时的可信标记和写图用的射线 (车体系)。
    // 结算时原样带给维护器: 同一扫描只记一次, 没过写图门的帧不补发授权。
    obs_ledger::ObservationRef obs;
    bool trusted = false;
    std::shared_ptr<const BeamRays> rays;
  };

  /// 走出子图覆盖的关键帧整体退出 (由管道取走做一次性融合+雕刻)。
  /// 只按 XY 距离判断 (z 由车辆高度决定, 不参与)。
  std::vector<EpKf> popLeavingKfs(const Eigen::Vector3d& cur_xy);
  /// 取出**全部**关键帧并清空 (2026-12-01)。
  /// 用于"位姿锚回底图后周期性结算": 原逻辑只有走出覆盖区才 mergeChunk,
  /// 桩上/小范围活动永远不触发, 子图证据全部留在内存、失电即丢。
  /// keep_newest=true 时保留**最新 keep_n 帧**关键帧 (默认 1)。只留 1 帧会把
  /// 子图清到 ~3k 点, 重锚后下次进桥接太薄/为空 (AO7 2026-12-09 现场);
  /// 锚定结算应留一个滚动窗口 (session_map.settle_keep_kfs)。
  std::vector<EpKf> popAllKfs(bool keep_newest = true, size_t keep_n = 1);

private:
  void recordVoxel(const PointType& p, uint32_t seq);
  void publishSize();
  std::atomic<size_t> m_cached_size{0};
  size_t confirmed_ = 0;    // 达到 min_kf_hits 的体素数
  size_t newest_only_ = 0;  // 最新帧中尚未达到门槛的体素数
  void pruneKfs();
  /// 修正后重建体素表 (按世界体素键, 刚体变换后键全变)
  void rebuildKfHits();   // = 重建 vox_rep_
  /// 一个关键帧离开子图时, 把它贡献的体素计数减回去
  void forgetKfVoxels(const EpKf& kf);
  void settleKfs(std::vector<EpKf>& kfs, bool removed_newest);
  /// 该体素是否只被过少的关键帧看到 (动态瞬态)。缺记录时按"支持"处理 (不误删)。
  bool voxelTransient(int64_t vk) const;

  // 体素表 (2026-12-02 优化, 代替原 体素命中表 与"全帧重建视图"):
  //   每个体素记 代表点 (第一个看到它的关键帧的点) + 出现过它的关键帧数 + 最后一个含它的关键帧序号。
  //   关键帧存点时增量维护 (O(帧点数)), 视图 = 遍历这张表的线性扫描 (O(体素数), 不再每帧把所有关键帧的点
  //   重新哈希去重 —— 桥接期间每秒几十万次哈希插入是跟踪线程持 m_session_map_mu 等的大头)。
  //   关键帧离开/裁剪时计数减回 (表随关键帧生灭, 不再需要按距离裁表)。
  struct VoxRep {
    float x = 0.f, y = 0.f, z = 0.f;   // 代表点
    uint32_t n = 0;                    // 默认窗口可容纳 400 帧，不能在 255 饱和
    uint32_t last_kf = 0;              // 最后一个含它的关键帧序号
  };

public:
  struct Snapshot {
    Config cfg;
    bool active = false;
    PoseStamped anchor;
    double created_s = 0.0;
    Eigen::Vector3d robot_trans = Eigen::Vector3d::Zero();
    Eigen::Matrix3d robot_rot = Eigen::Matrix3d::Identity();
    bool have_robot = false;
    std::vector<EpKf> kfs;
    Eigen::Vector3d last_kf_pos = Eigen::Vector3d::Zero();
    std::unordered_map<int64_t, VoxRep> vox_rep;
    uint32_t kf_seq = 0;
    uint32_t frame = 0;
  };

private:
  Config cfg_;
  bool active_ = false;
  PoseStamped anchor_;               // 兼容字段 (= 开图位姿)
  double created_s_ = 0.0;
  Eigen::Vector3d robot_trans_ = Eigen::Vector3d::Zero();  // 最近机器人位置 (world)
  Eigen::Matrix3d robot_rot_ = Eigen::Matrix3d::Identity(); // 最近机器人姿态 (world)
  bool have_robot_ = false;

  std::vector<EpKf> m_kfs;           // 段内关键帧
  Eigen::Vector3d m_last_kf_pos_ = Eigen::Vector3d::Zero();

  std::unordered_map<int64_t, VoxRep> vox_rep_;
  uint32_t m_kf_seq = 0;
  uint32_t m_frame = 0;

  mutable CloudType::Ptr view_;
  mutable bool view_dirty_ = true;
  mutable bool capacity_warned_ = false;
};

}  // namespace rosiwit_slam
