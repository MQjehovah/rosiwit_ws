#pragma once
#include <memory>
#include <atomic>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <queue>
#include <deque>
#include <memory>
#include <string>
#include <chrono>
#include "rosiwit_common/channel.hpp"
#include "rosiwit_common/thread.hpp"
#include "slam_core/i_slam_algorithm.h"
#include "slam_core/slam_base.h"
#include "slam_core/i_frontend.h"
#include "slam_core/i_backend.h"
#include "slam_core/i_loop_closure.h"
#include "slam_core/i_map_manager.h"
#include "slam_core/i_localization.h"
#include "slam_core/mapping_sanity.h"
#include "slam_core/voxel_downsample.h"
#include "algorithms/visual/visual_constraint_source.h"

namespace rosiwit_slam {

enum class PipelineMode { IDLE, MAPPING, LOCALIZATION };

/// 后端任务 (建图线程的输入).
enum class BackendTask { ADD_KF, MAP_SUBMAP, LOOP_CLOSURE, OPTIMIZE, STOP, MAPPING_FRAME };
struct BackendItem {
    BackendTask task;
    KeyFrame kf;
};

/// 后端优化后回写的前沿锚点. 独立 shared 状态: 旧 worker 即使晚于 pipeline 退出,
/// 也只会写自己那份 state, 不会碰新实例或已析构的 SlamPipeline.
struct AnchorState {
    std::mutex mu;
    PoseStamped anchor;
    bool have = false;
};

/// 自包含的后端线程. 只持有 shared_ptr<IBackend/IMapManager/AnchorState>,
/// 不引用 SlamPipeline 的成员; reset/析构用 stopAsync() 放弃线程即可, 不会 use-after-free.
///
/// 线程与队列都用 rosiwit_common 的基础层:
///   * 主队列 / 回环队列 = 有界 Channel (满时丢最旧, 与历史行为一致)
///   * 两条线程 = Thread (body 捕获 shared_ptr self, 保证放弃后状态仍活)
///   * OPTIMIZE 不占队列: 合并原子标志, 队列空时才真正跑优化
class BackendWorker : public std::enable_shared_from_this<BackendWorker> {
public:
    BackendWorker(std::shared_ptr<IBackend> backend,
                  std::shared_ptr<IMapManager> map_mgr,
                  std::shared_ptr<ILoopClosure> loop,
                  std::shared_ptr<AnchorState> anchor);
    void start();
    void push(BackendTask task, const KeyFrame& kf = KeyFrame{});
    /// 仍存活的后台线程数 (abandon 之后用它做有界等待)
    int inflight() const { return m_inflight.load(); }
    /// 置停止并 detach; 正在执行的 optimize 会自然结束, 不阻塞调用线程.
    void stopAsync();
    /// 周期 checkpoint (PCD)。长航时即使进程被杀, 也不会一张图都不留.
    void setAutosave(double interval_s, std::string path) {
        m_autosave_interval_s = interval_s;
        m_autosave_path = std::move(path);
        m_last_autosave = std::chrono::steady_clock::now();
    }
    /// 建图结束、存图之前的批量回环精化 (在调用线程里同步执行, 一般是存图服务线程):
    /// 等待后端与回环已提交任务处理完成 -> 全部关键帧两两匹配 + 鲁棒位姿图 -> 自洽回环交后端做最后一次优化 ->
    /// 修正位姿回写地图/回环库/锚点. 回环模块不支持批量精化时直接返回 false.
    bool refineAllLoops();

private:
    void run(rosiwit_common::CancelToken token);
    void runLoop(rosiwit_common::CancelToken token);
    void requestOptimize();

    // 调用者持有 m_anchor_update_mu。
    void optimizeAndPublishAnchor();
    std::atomic<uint64_t> m_backend_done{0}, m_loop_done{0};

    std::shared_ptr<IBackend>    m_backend;
    std::shared_ptr<IMapManager> m_map_mgr;
    std::shared_ptr<ILoopClosure> m_loop;
    std::shared_ptr<AnchorState> m_anchor;

    std::unique_ptr<rosiwit_common::Thread> m_thread;
    rosiwit_common::Channel<BackendItem> m_queue{500, rosiwit_common::OverflowPolicy::kDropOldest};

    // 回环检测单独线程: ScanContext + GICP 很重, 绝不能和 ADD_KF/MAP_SUBMAP
    // 共用同一个 worker, 否则一次 top-K ICP 会把后端队列堵满并丢关键帧.
    std::unique_ptr<rosiwit_common::Thread> m_loop_thread;
    rosiwit_common::Channel<KeyFrame> m_loop_queue{200, rosiwit_common::OverflowPolicy::kDropOldest};
    int m_loop_lc_keyframes = 0;
    // OPTIMIZE 不占队列: 合并成 pending 标志, 等主队列排空后必跑一次,
    // 避免"后端优化被 queue full 静默吞掉".
    std::atomic<bool> m_optimize_requested{false};
    // 轮速因子开启时的周期优化计数 (原来只有回环接受才优化)
    int kf_since_optimize_ = 0;
    static constexpr int optimize_period_kf_ = 20;
    std::atomic<int> m_inflight{0};     // 两条线程的存活计数 (abandon 后仍可观测)

    double m_autosave_interval_s = 0.0;
    std::string m_autosave_path;
    std::chrono::steady_clock::time_point m_last_autosave;
    // 序列化 optimize/anchor 更新 与 回环线程加帧/检测: 避免优化期间新关键帧用旧锚点/旧位姿入回环库.
    std::mutex m_anchor_update_mu;
};

class SlamPipeline : public SlamBase {
public:
    bool init(const std::string& config_path) override;
    void onImu(const IMUSample& s) override;
    void onOdom(const PoseStamped& odom) override;
    void onRelative(const PoseStamped& pose,
                    const Eigen::Matrix<double, 6, 6>& cov) override;
    void onLidar(const LidarFrame& f) override;
    /// 图像输入：直接转给前端（LIVO 前端内部缓存/同步；纯 LIO 前端忽略）。
    void onImage(const ImageFrame& f) override;
    std::string name() const override { return m_pipeline_name; }
    bool getGlobalMap(PointVec& out) override;
    bool getGlobalMap(CloudType& out) override;

    bool getOverlayCloud(PointVec& out) override;
    bool getWorkingMapCloud(PointVec& out) override;
    bool getWorkingMapCloud(CloudType& out) override;
    /// 2026-12-01 修复: w 轻量云的转发一直缺失, ROS1 接口得到基类默认 false
    /// -> /slam/debug/overlay_map 永远走 fallback。
    bool getWorkingMapCloudXI(pcl::PointCloud<pcl::PointXYZI>& out, float leaf = 0.3f) override;

    uint64_t workingMapRevision() const override;
    bool getSessionMapCloud(PointVec& out) override;
    std::string motionQualityJson() const;
    std::string debugStatsJson() override;
    SlamState state() const override;

    bool saveMap(const std::string& path) override;
    bool loadMap(const std::string& path) override;
    bool loadLocalizationMapData(const MapData& data) override;
    bool exportMapData(MapData& out) override;
    void cancelMapLoad() override;
    bool appendMap(const std::string& path) override;
    bool resetForNewMapping(const std::string& config_path) override;

    // ---- 扩展建图 (App update_map_operation) ----
    /// 以旧图为先验开一轮建图会话。**要求调用方先把核心重建过** (resetCore):
    /// 这里只挂旧图/初始位姿/切 mapping, 不再重建 (重建期间不能出错, 也不能让
    /// 前端在安装外参注入之前就跑帧)。新会话在自身坐标系建图, 对外输出与保存时
    /// 按 map <- 会话 的变换叠加; prior_grid 可为空。
    bool beginExtendMapping(const MapData& prior, const GridInfo& prior_grid,
                            const PoseStamped& init_pose,
                            const std::string& config_path) override;
    /// 保存前把会话结果与旧图合并: 点云/观测写回 map_manager (栅格随之重建),
    /// 关键帧缓存给 exportMapData。幂等。
    bool finalizeExtendMapping(MapMergeStats& out) override;
    bool isExtending() const override { return m_extending.load(); }
    /// 建图会话是否已发散 (2026-12-05)。发散的会话不会被并入旧图。
    bool isMappingDiverged(std::string* why = nullptr) const override;
    /// 建图结束、存图之前的批量回环精化 (见 BackendWorker::refineAllLoops); 每轮建图只做一次
    bool refineLoopsBeforeSave() override;
    bool saveGridMap(const std::string& pgm_path, const std::string& yaml_path, double resolution) override;
    bool dumpMapData(const std::string& dir) override;
    /// 与 saveGridMap 同一条生成路径 (逐帧观测 + 地面处理), 结果给实时 /map 用 (按值, 持锁版)。
    bool getRealtimeGrid(double resolution, rosiwit_slam::GridInfo& out) override;
    /// 实时 /map 的无锁版入口: 给出地图管理器的强引用与坐标变换, 等待/取快照由调用方在核心锁外做。
    std::shared_ptr<IMapManager> realtimeGridSource(Eigen::Affine3d* session_to_map) override;
    /// 按需触发一次全局重定位 (转发给定位流水线)
    void requestRelocalization() override;
    void setExecutor(rosiwit_common::IExecutor* ex) override;
    /// 运行时注入安装外参: 转发给定位流水线 (扫描变换 + 偏航轴 up_body + 杆臂).
    void setMountExtrinsic(const Eigen::Matrix3d& r_base_lidar,
                           const Eigen::Matrix3d& r_il,
                           const Eigen::Vector3d& t_il,
                           const Eigen::Vector3d& t_base_lidar) override;
    /// 电梯状态: 转发给定位流水线 (2D 位姿期间同时锁 z/roll/pitch).
    void setElevatorActive(bool on) override;
    /// 电梯流程相位 (交接由核心确认) 与诊断计数: 转发定位流水线.
    int elevatorPhase() const override;
    ElevatorDiag elevatorDiag() const override;
    bool setGridMapGenerator(const std::string& name) override;
    bool setPipelineMode(const std::string& mode) override;
    std::string getPipelineMode() const override;
    ILocalization::Status localizationStatus() const override;
    bool setInitPose(const PoseStamped& pose) override;
    GridInfo getGridInfo() const override;
    uint64_t getRevision() const override;
    bool getHighRatePose(double t, PoseStamped& out) override;
    bool getPoseCov(PoseStamped& out, Eigen::Matrix<double, 6, 6>& cov) override;
    /// init 时从配置读到的雷达 -> IMU 外参 (定位模式输出点云转到 IMU 系用); 配置里没有或格式不对返回 false。
    bool getLidarToImu(Eigen::Matrix4f& out) const;
    double getMatchingDegree() const override;    void onAbsolute(const PoseStamped& pose, const Eigen::Matrix<double, 6, 6>& cov, bool trusted = true) override;
    void onIntensityLandmarks(const std::vector<IntensityLandmarkPoint>& pts, double stamp) override;
    /// 运动先验的等效不确定度 (米/弧度)
    bool priorUncertainty(double& xy_sigma, double& yaw_sigma) const override;
    std::string poseFusionDiagnostics() const override;

    PipelineMode getMode() const { return m_mode.load(); }
    void setMode(PipelineMode mode);
    bool loadMapForLocalization(const std::string& path, const PoseStamped& init_pose);

    // 视觉松耦合 (route b): 外部 VO 库输出 -> 后端因子
    void onVisualOdometry(double time, const PoseStamped& vo_pose) override;
    void onVisualLoop(const std::string& from_id, const std::string& to_id,
                      const PoseStamped& rel, double cov) override;

public:
    bool onSyncedPackage(const SyncPackage& pkg, SlamOutput& out) override;
    bool handleMapping(const SyncPackage& pkg, SlamOutput& out);

    std::string m_pipeline_name;
    int m_frame_count = 0;
    bool m_rgb_enabled = true;
    PoseStamped m_last_map_kf;
    bool m_have_map_kf = false;
    int m_kf_stale_reject = 0;   // 连续因 m_last_map_kf 过期被拒的帧数; 达到阈值后重设参考帧
    std::atomic<int> m_kf_skip_log{0};        // 本轮会话内被发散门丢掉的关键帧计数 (日志用)
    std::atomic<int> m_backend_null_drop_n{0}; // pipeline 成员, 每次重建重新计数
    // (都用 atomic: 旧前端线程 abandon 后可能还有一帧在 handleMapping 里)

    // 建图会话发散锁存 (2026-12-05, 见 slam_core/mapping_sanity.h): 前端估计速度超过物理上限
    // (或状态非有限) 即锁存, 到下一次会话 (resetForNewMapping / beginExtendMapping) 才清。
    // 现场教训: 跟踪线程被打爆 -> IMU 断流 -> 里程计发散, 保存时照样并进了旧图。
    DivergenceLatch m_mapping_latch{5.0};
    MappingSanityConfig m_mapping_sanity;
    /// 每帧里程计过一遍发散锁存 (handleMapping 里调)。
    void noteMappingOdometry(const PoseStamped& odom);

    ~SlamPipeline() override;

private:
    friend struct LocalizationTestAccess;
    void pushBackendTask(BackendTask task, const KeyFrame& kf = KeyFrame{});

    // 定位模式重处理队列: sensor callback 只入队, 独立 worker 消费.
    // 全局重定位/GICP 可能持续数秒，绝不能占用 ROS spinner 或 50Hz 泵。
    // 容量 2 + 丢最旧: GICP 跟不上时宁可处理最新帧 (旧帧对跟踪没用)。
    // 每帧记下入队时刻 (单调时钟): [LocPerf] 里的 age_ms = 这帧在队列里等了多久。
    // ★这里的丢弃以前在日志里是**看不见的** ([slam_algo] input 1s 报的是 ROS 层 input_ 通道的
    //   统计, 不是本队列): 2026-11-27 实车 318s 行驶回放分析, 3184 帧进 2500 帧出 (21% 被丢)。
    struct LocFrame {
        LidarFrame frame;
        std::chrono::steady_clock::time_point t_enqueue;
    };
    rosiwit_common::Channel<LocFrame> m_loc_buf{2, rosiwit_common::OverflowPolicy::kDropOldest};
    std::unique_ptr<rosiwit_common::Thread> m_loc_worker;

    void handleLocalization(const LocFrame& lf);
    void localizationWorker(rosiwit_common::CancelToken token);
    /// 停止定位 worker (join) 并丢弃残留帧; 幂等
    void stopLocalizationWorker();

    // 定位模式下的 LIO 相对观测 (可选): IMU 在 sensor callback 只入队,
    // 由定位 worker 在喂雷达前一次性消费 —— 前端不是线程安全的。
    // 只消费 time <= 本帧 end_time 的样本, 保证与扫描时间窗一致。
    std::mutex m_lio_imu_mu;
    std::deque<IMUSample> m_lio_imu_buf;
    bool   m_use_lio_relative = false;
    double m_lio_rel_cov_trans = 0.02;
    double m_lio_rel_cov_rot = 0.002;
    double m_lio_frontend_hz = 10.0;
    double m_last_lio_feed_time = -1.0;
    uint64_t m_lio_feeds = 0;
    uint64_t m_lio_skipped = 0;
    // 定位专用 LIO 前端: 与建图前端**分开实例**, 避免模式切换时残留状态,
    // 也避免定位 worker 与建图线程同时进同一个前端。
    std::mutex m_lio_frontend_mu;
    std::unique_ptr<IFrontend> m_lio_frontend;
    std::string m_frontend_name;
    bool m_direct_imu = false;   // LIVO: IMU 收到就喂前端, 不再按同步包门控
    std::string m_config_path;
    /// 进入定位模式时创建独立 LIO 前端 (失败则关闭 LIO 相对观测)
    void createLioFrontend();
    /// 在定位 worker 线程喂前端并转发相对观测 (与 onLidar 同线程)
    void updateLioRelative(const LidarFrame& f);

    // 核心只保存通用 PCD/PGM 等；xzmap 导出由 ROS1 适配层完成。

    std::unique_ptr<IFrontend>     m_frontend;
    std::shared_ptr<ILoopClosure>  m_loop;
    std::unique_ptr<ILocalization> m_localization;
    std::unique_ptr<VisualConstraintSource> m_visual;   // 视觉松耦合因子源
    VisualConstraintConfig m_visual_cfg;

    // 彩色地图累积 (只有真正带色的前端, 如 LIVO, 才需要) ----
    // 前端给出带色世界点云 (rgb_world_cloud) 时按帧增量并入 0.2m 彩色体素表,
    // 只占体素表内存, 不再在跟踪线程里对整张累积图做 voxelDownsampleRGB。
    // 纯 LIO 前端没有颜色: 以前这里会把 world_cloud 全部当灰度点攒到 6M~12M,
    // 再在持 core_mu_ 的跟踪线程里做数秒的全图体素降采样 (22~28 分钟必卡 5s,
    // 输入队列打满丢 600+ 帧 IMU -> 建图发散)。灰度只在 saveMap 时按需合成.
    void accumulateRgbMap(const pcl::PointCloud<pcl::PointXYZRGB>::Ptr& rgb);
    void resetRgbMap();
    std::mutex m_rgb_map_mu;
    std::unique_ptr<VoxelAccumulatorRGB> m_rgb_acc;
    std::atomic<bool> m_rgb_gray_fallback{false};
    size_t m_rgb_map_raw = 0;        // 已累积的原始点数 (日志)
    size_t m_rgb_map_frames = 0;     // 有彩色输出的帧数
    static constexpr double kRgbMapLeaf = 0.2;   // 与 saveMap 颜色查表体素一致
    std::atomic<PipelineMode> m_mode{PipelineMode::IDLE};
    std::atomic<bool> m_localization_map_loaded{false};

    // ---- 扩展建图 (App update_map_operation) ----
    // 新会话在自身坐标系建图; m_extend_init = map <- 会话 的初始位姿。
    // 输出位姿/点云与 /global_map、实时 /map 都按它叠加, 保存时合并点云/关键帧。
    std::mutex m_extend_mu;
    std::atomic<bool> m_extending{false};
    bool m_extend_finalized = false;          // finalize 已执行 (幂等)
    PoseStamped m_extend_init;                // App 给的 map <- 会话起点 (body)
    // 实际的 map <- 会话 变换: 会话第一帧的位姿未必是单位阵 (前端世界系可能
    // 重力对齐/带安装姿态), 所以第一帧到达时用 init ∘ first_pose^{-1} 标定一次。
    PoseStamped m_extend_corr;
    bool m_extend_have_corr = false;
    MapData m_extend_prior;                   // 旧图 (点云/关键帧/观测)
    bool m_extend_prior_seeded = false;       // 旧图关键帧是否已按会话世界系注入回环/后端
    CloudType::Ptr m_extend_prior_cloud;      // 旧图点云缓存 (避免每次发布都 exportCloud)
    /// 首帧到达、会话->地图变换标定完成后, 把旧图关键帧变换到会话世界系注入回环/后端
    void seedExtendPriorKeyFrames(const PoseStamped& session_pose_world);
    std::vector<KeyFrame> m_extend_merged_kfs;  // finalize 后的导出关键帧
    MapMergeStats m_extend_stats;
    /// 旧图点云 + 变换到旧图坐标系的会话点云 (实时预览用; 未 finalize 时)。
    bool buildExtendedPreviewCloud(CloudType::Ptr& out);
    /// 清掉扩展建图状态 (退出/重新开始扩图/普通建图)。
    void clearExtendState();
    /// 上次触发后端的 m_frame_count (防止"计数停在 50 的倍数"时每帧都优化)
    size_t m_last_optimize_kf_ = 0;

    // 雷达 -> IMU 外参 (init 时从 global.extrinsics 读; 旧位置根节点 r_il/t_il 不再读);
    // 定位模式输出点云前需要先把扫描转到 IMU 系。
    bool m_lidar_to_imu_valid = false;
    Eigen::Matrix4f m_lidar_to_imu = Eigen::Matrix4f::Identity();
    // 后端: 主线程与 worker 共享 backend/map_mgr; worker 自带队列与生命周期.
    std::shared_ptr<IBackend>      m_backend;
    std::shared_ptr<IMapManager>   m_map_mgr;
    std::shared_ptr<AnchorState>   m_anchor;
    std::shared_ptr<BackendWorker> m_backend_worker;
    /// 后端两条线程的存活计数 (abandon 之后仍可能 >0)
    std::atomic<int> m_backend_inflight{0};
    // 本轮建图是否已做过结束时的批量回环精化 (每轮只做一次; resetForNewMapping 清零)
    bool m_batch_refined = false;
    bool waitForBackgroundIdle(int timeout_ms) override;
};

} // namespace rosiwit_slam
