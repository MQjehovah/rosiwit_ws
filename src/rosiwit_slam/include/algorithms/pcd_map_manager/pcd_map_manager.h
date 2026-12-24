#pragma once
#include <string>
#include <mutex>
#include <thread>
#include <condition_variable>
#include <atomic>
#include <memory>
#include <unordered_map>
#include "slam_core/i_map_manager.h"
#include "slam_core/i_grid_map_generator.h"
#include "slam_core/ground_posegraph.h"
#include "algorithms/grid_map/grid_map_postprocess.h"

namespace rosiwit_slam {

class PcdMapManager : public IMapManager {
public:
    PcdMapManager();
    ~PcdMapManager() override;

    bool init(const std::string& config_path) override;
    bool saveMap(const std::string& name) override;
    bool loadMap(const std::string& name) override;
    /// 多会话建图: 把另一段 PCD 追加/融合到当前地图（同一 map 坐标系）。
    bool appendMap(const std::string& name);
    /// 多会话对齐: initial 为 session 初始位姿 (time<0=identity)，align=true 时用 ICP 精配准。
    bool appendMap(const std::string& name, const PoseStamped& initial,
                   bool align = true, double max_fitness = 1.0);
    bool getGlobalMap(PointVec& out) override;
    bool addSubMap(const KeyFrame& kf) override;
    bool onBackendOptimized(const std::vector<PoseStamped>& corrected, bool final_pass = false) override;
    bool getCorrectionAnchor(PoseStamped& out) override;

    /// 用给定点云生成 2D 栅格 (扩展建图: 合并后的点云, 坐标系已变换到旧图),
    /// 不写内部缓存/不改全局图。final_quality=false 用实时 /map 的后处理参数。
    bool generateGridFromCloud(const CloudType::Ptr& cloud, double resolution, GridInfo& out,
                               bool final_quality = false,
                               bool use_prior_grid = true) override;
    /// 逐帧观测快照 (扩展建图合并时搬走).
    bool getObservations(std::vector<Observation>& out) override;
    /// 用合并后的点云+观测替换地图 (会话已结束: 清 submaps 并停止后端重建).
    bool replaceMap(const CloudType::Ptr& cloud, const std::vector<Observation>& obs) override;
    /// 旧图 2D 栅格 (扩图出栅格时补回旧区域 free space).
    bool setPriorGrid(const GridInfo& grid) override;

    // 2D 占据栅格地图 (IMapManager 接口覆写)
    bool generateGridMap(double resolution = 0.05) override;
    // ---- 2026-12-01: 增量实时栅格 (每帧只盖本帧点, 发布只拷格子) ----
    /// 用累加器出实时 /map。空时返回 false, 调用方回退到全量生成。
    /// 2026-12-01: 用**与最终 map.pgm 完全相同的流程**出一张栅格给实时 /map:
    /// 逐帧观测 (buildFromObservations, 含 free space) + 最终后处理
    /// (dilate/close/连通域去噪) + 旧图联合。不写盘。
    bool buildFinalGridLike(double resolution, GridInfo& out) override;
    void unlockForMapping() override;
    /// 异步实时栅格 (2026-12-02 B-I6): 构建在自己的线程上跑, 核心锁只在取快照时短暂持有。
    ///   之前 getRealtimeGrid 在 core_mu_ 内同步跑全量 ray cast (ARM 上 200~250ms, 每秒一次),
    ///   前端处理与此互斥 -> 位姿输出按秒卡顿。
    bool requestRealtimeGrid(double resolution);
    /// 取最近一次完成的图: 共享的不可变快照 (2026-12-05 之前是整图按值拷贝 —— 扩展建图时
    /// 就是每秒拷一遍整张旧图 67 MB, 而且调用方是在跟踪线程的锁里调的)。
    bool pollRealtimeGrid(std::shared_ptr<const GridInfo>& out);
    void setGridTransform(const Eigen::Affine3d& T) override;
    /// 把一张已有点云灌进累加器 (载图 / 扩展建图的旧图部分)
    bool saveGridMap(const std::string& pgm_path, const std::string& yaml_path,
                     double resolution = 0.05) override;
    GridInfo getGridInfo() const override;
    uint64_t getRevision() const override { return m_revision_.load(); }
    bool setGridMapGenerator(const std::string& name) override;

    bool loadGridMap(const std::string& pgm_path, const std::string& yaml_path);

    // PcdMapManager 扩展 (额外 frame_id 参数)
    bool saveGridMap(const std::string& pgm_path, const std::string& yaml_path,
                     double resolution, const std::string& frame_id);
    /// 全量数据导出: dir/observations.txt + dir/obs/*.pcd + dir/global_map.pcd + dir/meta.txt
    bool dumpMapData(const std::string& dir) override;

private:
    struct Submap {
        PoseStamped pose;          // 前端原始位姿(与交付后端顺序一致)
        PoseStamped world_pose;    // 当前修正坐标系下的位姿 (onBackendOptimized 更新)
        CloudType::Ptr cloud;      // 关键帧点云(保持原始引用, 不被外部修改)
    };
    /// 观测被 max_observation_points 截断时, 用完整 submaps_ 重建逐帧观测供最终栅格使用
    void buildObservationsFromSubmaps(const std::vector<Submap>& submaps,
                                      std::vector<Observation>& out) const;

    CloudType::Ptr global_map_;
    std::string map_dir_;
    bool initialized_ = false;
    std::vector<int8_t> m_grid_data;
    int m_grid_w = 0, m_grid_h = 0;
    double m_grid_res = 0.05;
    uint64_t m_grid_revision = 0;
    double m_grid_ox = 0, m_grid_oy = 0;

    std::vector<Submap> submaps_;        // addSubMap 顺序保存的关键帧(原始位姿)
    // 扩展建图存图后: 地图已被合并图替换 (旧图坐标系), 本会话的帧不能再并入,
    // 否则新旧坐标系混进一张图。下一次 resetForNewMapping 会换新实例, 标志自然复位。
    bool final_map_locked_ = false;
    // 扩展建图: 旧图 2D 栅格。射线证据只有本会话的帧, 出栅格时先用新结果,
    // 新图 unknown 的格子用旧图补 (否则旧区域的 free space 会变成 unknown,
    // nav 把 unknown 当障碍, 扩完图旧区域就走不了了)。
    // 不可变快照 (2026-12-05): 以前是按值成员, 每次出栅格都要在地图锁里拷一遍整张旧图
    // (实测 67 MB); 现在换图只换指针, 拷贝 O(1)。
    std::shared_ptr<const GridInfo> m_prior_grid_;
    bool m_has_prior_grid_ = false;
    /// 把旧图栅格叠到 info 上 (只填空 unknown 格)。
    void overlayPriorGrid(GridInfo& info);
    // 长时建图内存上限: 每个关键帧点云都留在 submaps_ 供后端重建, 45min/2km 路线会
    // 线性涨到数 GB. 超过上限后丢最旧关键帧; 一旦截断, 后端重建只覆盖最近窗口,
    // 为安全起见 onBackendOptimized 直接跳过重建 (保留增量 global_map_).
    // 不能截断 submaps: 一旦截断 onBackendOptimized 会跳过整图重建和锚点更新,
    // 后续回环修正进不了 map.pcd/map.pgm, 新关键帧也会留在旧坐标系.
    // 点云本身已由回环模块共享持有, 这里保留全部关键帧只增加很少的容器开销.
    size_t max_submap_points_ = 50000000;  // yaml: map_manager.max_submap_points
    bool submaps_truncated_ = false;
    void trimSubmaps();
    PoseStamped m_frontier_anchor_;      // 前沿锚点 A = G_last*P_last^{-1}, 新位姿经 A∘R 转到修正系
    mutable std::mutex m_mutex_;         // 保护 global_map_ / submaps_ / anchor; const 查询也加锁
    std::atomic<int> m_submap_log_n{0};    // 本实例内的子图序号 (日志用, 每个新 manager 从 1 开始)
    std::atomic<uint64_t> m_revision_{0}; // 地图内容版本号
    double save_voxel_ = 0.3;            // 保存/重建全局地图时的体素大小(m), yaml: map_save_voxel
    // 增量体素累积: voxel key -> (global_map_ 里的下标, 该体素已合并的点数).
    // addSubMap 以前每个关键帧都拿整张累积图重跑一遍 pcl::VoxelGrid (O(N^2):
    // 关键帧越多每个关键帧越慢, 地图越大越卡)。现在只对新帧逐点并入, 用滑动平均
    // 得到与 VoxelGrid centroid 相同的结果, 单帧代价 O(新帧点数)。
    struct VoxelAcc {
        size_t index = 0;
        uint32_t count = 0;
    };
    std::unordered_map<int64_t, VoxelAcc> map_voxels_;
    static int64_t voxelKey(float x, float y, float z, double leaf);
    void accumulateCloud(const CloudType& cloud, double leaf);
    void rebuildVoxels(double leaf);
    // 动态点剔除 (多帧一致性): 保存时只保留在 >= N 个观测帧里出现过的体素.
    // 只在单帧出现的点通常是行人/门/反光等瞬态. 0/1 = 关闭.
    // yaml: mapping.map_manager.dynamic_min_views
    int dynamic_min_views_ = 0;
    // 后端修正量的合理性上限: 相邻两次优化之间的锚点跳变量超过它就拒绝本次修正并告警。
    // 实机教训: 后端滞后导致 corrected/submaps 下标错位时, 锚点会跳 5~36m, 整张图瞬间错位重叠。
    // yaml: mapping.map_manager.max_correction_trans_m / max_correction_rot_deg
    double m_max_correction_trans_m = 1.5;              // m
    double m_max_correction_rot_rad = 15.0 * M_PI / 180.0;  // rad

    // 2D 占据栅格: 生成策略 + 参数 (yaml: grid_map_generator / grid_*)
    std::unique_ptr<IGridMapGenerator> grid_gen_;
    std::string grid_gen_name_ = "height_projection";
    GridMapConfig grid_cfg_;
    // 异步栅格线程
    void gridWorker();
    bool buildGridLockedFree(const std::vector<Observation>& observations, const GridMapConfig& cfg,
                             const GridPostConfig& post, const std::string& gen_name, double save_voxel,
                             const Eigen::Affine3d& T, const GridInfo& prior, bool has_prior,
                             GridInfo& out) const;
    std::thread m_grid_thread;
    mutable std::mutex m_grid_mu;
    std::condition_variable m_grid_cv;
    bool m_grid_stop = false;
    bool m_grid_pending = false;
    double m_grid_pending_res = 0.05;
    std::shared_ptr<const GridInfo> m_grid_result;   // 最近一次完成的图
    std::shared_ptr<const GridInfo> m_grid_building;   // 正在对外提供的图 (取快照旰拷贝)
    // 2026-12-03: 实时 /map 局部窗口 — 每次只重推机器人周围 R+2m 内的观测, 并进常驻整图
    //   (全量重推代价随关键帧数线性涨, ARM 上一张整站图每次数秒, 1Hz 跟不上)
    double realtime_window_m_ = 15.0;          // yaml: mapping.grid.realtime_window_m (半径 m, 0=全量)
    std::shared_ptr<GridInfo> m_rt_full;       // 常驻整图 (仅 grid worker 写, m_grid_mu 保护)
    uint64_t m_rt_built_revision = ~static_cast<uint64_t>(0);   // 上次结果对应的地图版本 (没变就不重推)
    double m_rt_built_res = 0.0;
    Eigen::Affine3d m_rt_built_T = Eigen::Affine3d::Identity();
    std::shared_ptr<const GridInfo> mergeRealtimeWindow(const GridInfo& local,
                                                        const Eigen::Vector3d& center, double R);
    /// 生成/保存的 2D 图以常驻整图 (实时 /map 的底图) 为底, 只并入 info 的已知格。
    /// 观测被 max_observation_points 截断后, 最终重建只覆盖最近一批帧 (2026-12-07 现场)。
    void overlayRealtimeBase(GridInfo& info);
    void resetRealtimeGridCache();             // 换图/载图/扩展合并后清常驻整图
    GridPostConfig grid_post_cfg_;      // 最终 PGM 的 2D 后处理管道
    // 会话系 -> 地图系 (扩展建图, finalize 后置回单位)。
    // 2026-12-05: 独立小锁。以前和 global_map_/submaps_ 共用 m_mutex_, 而取实时栅格的线程
    // 是**拿着跟踪线程的锁**来设它的 —— 关键帧入图 (addSubMap) 一起, 跟踪线程就停摆。
    mutable std::mutex m_grid_T_mu_;
    Eigen::Affine3d m_grid_T_ = Eigen::Affine3d::Identity();
    Eigen::Affine3d gridTransform() const;
    GridPostConfig grid_realtime_post_cfg_;
    std::vector<Observation> observations_;   // 逐帧观测(原点+世界系扫描), 供射线类策略使用
    // 观测帧无界增长: 每个关键帧一份世界系点云, 长时建图会线性吃内存 (每个点 48B)。
    // 超过上限后丢最旧的帧; 一旦截断, 保存时的"多帧一致性动态点过滤"就失去完整
    // 视野, saveMap 会**跳过**该过滤并告警 (否则老静态点会被误删)。
    size_t max_observation_points_ = 2000000;   // yaml: map_manager.max_observation_points
    bool observations_truncated_ = false;
    bool ground_posegraph_enable_ = false;   // yaml: map_manager.ground_posegraph_enable
    bool ground_posegraph_applied_ = false;
    void trimObservations();
};

} // namespace rosiwit_slam
