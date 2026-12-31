// include/algorithms/localization/localization_pipeline.h
#pragma once
#include <memory>
#include <string>
#include <thread>
#include <mutex>
#include <deque>
#include <condition_variable>
#include <atomic>
#include <cstdint>
#include "slam_core/map_policy.h"
#include "algorithms/localization/bridge_motion.h"
#include "algorithms/localization/local_map/session_map.h"
#include "slam_core/i_localization.h"
#include "rosiwit_common/executor.hpp"
#include "slam_core/i_scan_matcher.h"
#include "slam_core/i_local_map_provider.h"
#include "slam_core/i_motion_prior.h"
#include "slam_core/i_pose_fusion.h"
#include "slam_core/i_global_localizer.h"
#include "slam_core/i_localization_monitor.h"
#include "slam_core/i_map_maintainer.h"
#include "algorithms/localization/maintainer/map_update_worker.h"
#include "algorithms/localization/constraints/planar_constraint.h"
#include "algorithms/localization/frame_perf.h"   // 成员是不完整类型时 make_unique 里的 unique_ptr 移动赋值编不过
#include "algorithms/localization/hypothesis/hypothesis_manager.h"
#include "algorithms/localization/smoother/fixed_lag_smoother.h"
#include "algorithms/localization/corridor_monitor.h"
#include "algorithms/localization/landmark/corridor_fingerprint.h"
#include "algorithms/localization/corridor_relock.h"
#include "algorithms/localization/corridor_longitudinal_belief.h"
#include "algorithms/localization/elevator_2d_gate.h"   // localization.elevator.mode 解析 (纯函数)
#include "algorithms/localization/elevator_handover.h"   // 出梯交接判定 / 诊断 (纯函数)
#include "algorithms/localization/localization_health.h"
#include "algorithms/localization/localization_consensus.h"
#include "algorithms/localization/base_reanchor_arbiter.h"
#include "algorithms/localization/submap_step_policy.h"
#include "algorithms/localization/bridge_controller.h"
#include "algorithms/localization/local_map/stable_structure_verifier.h"
#include "algorithms/localization/dynamic/voxel_visibility_filter.h"
#include "algorithms/localization/dynamic/body_fixed_guard.h"
#include "algorithms/localization/landmark/reflector_tracking.h"
#include "algorithms/localization/landmark/intensity_landmark_map.h"
#include "slam_core/i_map_store.h"

namespace rosiwit_slam {

/// 可编排定位流水线: 把定位拆成 5 个可插拔阶段, 由配置选择算法.
///   全局重定位 → 运动先验(预测) → 局部地图 → 配准 → 健康监测
/// 输出位姿 = 配准修正 (通过接受判据) 否则 = 先验预测.
class LocalizationPipeline : public ILocalization, public GroundVoSink {
public:
    LocalizationPipeline() = default;
    ~LocalizationPipeline() override;

    bool init(const std::string& config_path) override;
    bool setMap(const std::string& map_name) override;
    /// 注入线程池: 重定位建库 / 全局搜索改投池; 不注入则保持自带线程
    void setExecutor(rosiwit_common::IExecutor* ex) override { m_executor = ex; }
    bool setMapData(const MapData& data) override;
    /// 先验地图快照 (定位模式下 /global_map 的数据源)
    bool getMapCloud(PointVec& out) override;
    bool getMapCloud(CloudType& out) override;
    bool getOverlayCloud(PointVec& out) override;
    bool getSessionMapCloud(PointVec& out) override;
    /// 1Hz 调试状态 JSON (是否桥接/目标构成/点数/fitness_base/拒绝原因等)
    std::string debugStatsJson() override;
    bool getWorkingMapCloud(PointVec& out) override;
    bool getWorkingMapCloud(CloudType& out) override;
    bool getWorkingMapCloudXI(pcl::PointCloud<pcl::PointXYZI>& out, float leaf = 0.3f) override;
    uint64_t workingMapRevision() const override;
    /// 运行时注入安装外参 (来自 URDF/TF/启动参数); 统一驱动扫描变换与偏航轴 up_body.
    void setMountExtrinsic(const Eigen::Matrix3d& r_base_lidar,
                           const Eigen::Matrix3d& r_il,
                           const Eigen::Vector3d& t_il,
                           const Eigen::Vector3d& t_base_lidar) override;
    /// 电梯状态: 进梯时记下当前 z, 期间把车体 z/roll/pitch 锁住 (2D 位姿只解 x/y/yaw).
    /// on=false 只是"请求退出": 交接 (等 3D 接管确认 / 超时) 由流水线自己推进, 见 elevatorPhase().
    /// 跑在 ROS 回调线程: 只登记请求, 不改任何估计状态; 最多晚一帧 (worker 帧边界) 生效.
    void setElevatorActive(bool on) override;
    int elevatorPhase() const override;
    ElevatorDiag elevatorDiag() const override;
    /// 地面机器人约束: 位姿 = x/y/yaw + 固定安装姿态 (R=Rz(yaw)*R_mount, z=安装高度).
    /// 竖直墙 + 无地面地图下, z/roll/pitch 是弱观测, 漂了会让远处墙点全部错开.
    void planarizePose(PoseStamped& p) const;
    void cancelSetMap() override { m_cancel_set_map.store(true); }
    void setInitPose(const PoseStamped& pose) override;
    void onImu(const IMUSample& s) override;
    void onOdom(const PoseStamped& odom) override;
    void onRelative(const PoseStamped& pose,
                    const Eigen::Matrix<double, 6, 6>& cov) override;
    std::string motionQualityJson() const override;
    bool consumeGroundVo(const PoseStamped&, const Eigen::Matrix<double,6,6>&) override;
    void resetRelativeAnchor() override;
    std::string poseFusionName() const override { return m_fusion_name; }
    /// 定位链路支持 odom: localization.odom_mode: fuse 时同时喂 motion_prior 和
    /// pose_fusion(eskf); 具体开关见 init() 里的 m_odom_fuse.
    bool supportsOdom() const override { return true; }
    void onLidar(const LidarFrame& f) override { processLidar(f); }
    bool processLidar(const LidarFrame& f, CloudType::Ptr* body = nullptr) override;
    /// 按需触发全局重定位: 置 LOST 并清冷却, 下一次 onLidar 进入冷启动/重定位分支
    void requestRelocalization() override;
    Status getStatus() override;
    bool getPose(PoseStamped& out) override;
    bool getPoseWithCov(PoseStamped& out, Eigen::Matrix<double, 6, 6>& cov) override;
    /// 先验不确定度 (米/弧度): 由运动先验的打滑权重推出.
    bool priorUncertainty(double& xy_sigma, double& yaw_sigma) const override;
    bool predictAt(double t, PoseStamped& out) override;
    void onAbsolute(const PoseStamped& pose, const Eigen::Matrix<double, 6, 6>& cov,
                    bool trusted = true) override;
    void onIntensityLandmarks(const std::vector<IntensityLandmarkPoint>& pts,
                              double stamp) override;

    // 供离线评估/调试: 最近一帧配准结果与置信度 (加锁返回快照, 供 ROS2 多线程读)
    MatchResult lastMatch() const {
        std::lock_guard<std::mutex> lk(m_snapshot_mu);
        return m_snapshot_match;
    }
    double confidence() const {
        std::lock_guard<std::mutex> lk(m_snapshot_mu);
        return scanExpiredLocked() ? 0.0 : m_snapshot_confidence;
    }
    std::string describe() const;
    /// 位姿融合诊断 (direct 模式下计数值无意义)
    FusionDiag fusionDiag() const;
    std::string poseFusionDiagnostics() const override;
private:
    friend struct LocalizationTestAccess;
    void resetMapTrackingState();
    /// @param keep_prior [out] 为 true 表示 "预测位姿本身就是证据" (ICP 无力再改善且扫描在预测
    ///        位姿上已被地图解释, 见 localization_accept.h): 本帧算被接收, 但不采纳 ICP 修正,
    ///        调用方让 out_pose 取 guess. 不需要时传 nullptr.
    bool acceptMatch(const MatchResult& res, const CloudType::Ptr& scan,
                     const PoseStamped& guess, const char** reject_reason = nullptr,
                     bool* keep_prior = nullptr);
    /// 锚质量(行业标准, Zhang ICRA 2016): 本帧收敛+被采纳 + 内点数 + JtJ 最小特征值比.
    /// 只看 fitness 会把"假锁"(几何退化但残差小)当成可信, 用它写地图等于把错误固化.
    bool anchorOk(const MatchResult& res, bool accepted) const;
    /// 按逐点时间戳把一帧扫描补偿到帧末位姿; 旋转时避免点云在时间上被拉斜.
    CloudType::Ptr deskewScan(const LidarFrame& f, const PoseStamped& end_pose);

    /// 去畸变模型 (2026-12-27): 帧内按采样时间插值的位姿。扫描点与光束表共用同一套插值,
    /// 这样每束光的光心 (同一个变换作用在雷达原点上) 和端点与扫描点走的是同一条路。
    struct DeskewModel {
        bool valid = false;                                          // false: 不补偿, 点原样
        double span_ms = 0.0;                                        // 帧时间跨度
        double a0 = 0.0, angle_deg = 0.0, gap = 0.0, max_curv = 0.0; // 诊断
        bool gyro_ok = false;
        Eigen::Quaterniond qf = Eigen::Quaterniond::Identity();     // 帧始姿态 (世界系)
        Eigen::Quaterniond q1 = Eigen::Quaterniond::Identity();     // 帧末姿态 (世界系)
        Eigen::Vector3d tf = Eigen::Vector3d::Zero();               // 帧始位置
        Eigen::Vector3d te = Eigen::Vector3d::Zero();               // 帧末位置
    };
    /// 首帧、缺少逐点时间、运动过小或异常时不构建模型。
    bool buildDeskewModel(const LidarFrame& f, const PoseStamped& end_pose, DeskewModel& m) const;
    /// 用模型把一个雷达系的点变到帧末雷达系。
    static void deskewPoint(const DeskewModel& m, const PointType& in, PointType& out);
    CloudType::Ptr deskewWithModel(const DeskewModel& m, const CloudType::Ptr& cloud) const;
    /// 写图用的射线: 光束表 (雷达系) -> 帧末车体系。与同一模型的去畸变点走同一条路。
    /// 最近回波落在高度带之外的束整束作废 (不让带外的远点顶替成首回波)。没有光束表时返回空。
    std::shared_ptr<const BeamRays> prepareBeams(const LidarFrame& f, const DeskewModel& m) const;
    bool tryBoundedRecovery(const CloudType::Ptr& scan);   // 出口重锁(有界局部重定位)
    CloudType::Ptr buildTarget(const PoseStamped& pose);
    CloudType::Ptr buildTarget(const PoseStamped& pose, std::vector<float>* w);
    /// 带旁算通道 (2026-12-27, P3)
    CloudType::Ptr buildTarget(const PoseStamped& pose, std::vector<float>* w, TargetQual* qual);
    /// 锚定模式目标: 底图 crop + overlay (压制同区域旧点) —— 探测重锚/正常锚定用
    CloudType::Ptr buildAnchoredTarget(const PoseStamped& pose);   // 局部地图 + 叠加层(含压制)
    /// 带权重版本: 同时给出与点云同 index 的 w (来自 MapModel::meta)。
    /// w == nullptr 时不产出权重。子图/注入关键帧没有 meta 时 w 为空。
    CloudType::Ptr buildAnchoredTarget(const PoseStamped& pose, std::vector<float>* w);
    /// 带权重与旁算通道 (2026-12-27, P3): qual 与点云同 index (q = W·(1−V)², 学习锚候选), 与 w 同生同灭。
    CloudType::Ptr buildAnchoredTarget(const PoseStamped& pose, std::vector<float>* w, TargetQual* qual);
    /// 目标 + w 交给配准器: 只有"目标已按匹配器体素分辨率降采样"时才带 w (下标才对得上)
    void applyTargetToMatcher(IScanMatcher& m, const CloudType::Ptr& target,
                              const std::vector<float>& w);
    void applyTargetToMatcher(IScanMatcher& m, const CloudType::Ptr& target, const std::vector<float>& w,
                              const TargetQual& qual);
    /// 扫描预处理: 按给定帧末位姿去畸变 + 雷达->IMU + 高度带裁剪。
    /// 匹配用 guess 版本; 写地图必须用"匹配解 res.pose"再算一遍, 否则点云会被
    /// 转差 corr_deg 那几度, 同一面墙写两次就是两层(实车叠图根因之一)。
    /// uncropped (可空): 输出**裁剪前**的车体系扫描 —— 地面约束要看到地面,
    /// 裁剪后的点云 z>match_z_min, 地板已被去掉。
    /// model (可空): 调用方已建好的去畸变模型。写图路径把同一个模型同时交给这里和 prepareBeams。
    CloudType::Ptr prepareScan(const LidarFrame& f, const PoseStamped& end_pose,
                               CloudType::Ptr* uncropped = nullptr, const DeskewModel* model = nullptr);
    /// 只做 雷达系 -> IMU/车体系 的外参变换 (不依赖位姿, 冷启动也能用).
    /// 全局重定位的查询点云必须和地图关键帧同系: 本机雷达俯装 41.67°, 直接用
    /// 雷达系点云算 ScanContext 描述子会和关键帧(车体系)对不上 -> 永远召回失败.
    CloudType::Ptr toBodyFrame(const CloudType::Ptr& cloud) const;

    /// 子图 vs 先验图 的一致性观测 (只测不改): 把子图刚性地对齐到先验图,
    /// 输出残余刚体变换 (Δt, Δyaw)。Δt≈0 => 两者一致; 明显非零 => 子图已经偏了。
    // ★只在后台线程跑 (2026-11-27): 它要整图裁剪 + 两次降采样 + 建 KD 树 + 几万次最近邻,
    //   恒等分数 >= 0.12 时再跑 PCL GICP (30 轮) —— 原先每 30 秒在跟踪线程上同步执行,
    //   真实数据回放里单帧卡 1.2~3.3s。只测不改的诊断没有任何理由占实时线程。
    //   跟踪线程只投递位姿快照; 上一轮没跑完就丢弃这一轮 (诊断不排队)。
    void kickConsistencyCheck(const PoseStamped& pose);
    void consistencyWorker();                 // 兼容路径 (未注入执行器)
    void checkSubmapPriorConsistency(const PoseStamped& pose);
    bool ensureRelocalizerMap();   // 全局重定位库就绪检查(后台构建中返回 false, 绝不阻塞)
    void relocBuildWorker();       // 兼容路径(未注入执行器): 常驻等待请求
    bool runRelocBuildOnce();      // 池任务: 构建一次重定位库
    void kickRelocBuild();         // 投递 (有在途则不重复投)
    void globalRelocWorker();      // 兼容路径(未注入执行器): 常驻等待请求
    bool runGlobalRelocOnce();     // 池任务: 做一次全局搜索
    void kickGlobalReloc();        // 投递 (有在途则不重复投)
    void updateSnapshotLocked(double stamp, double wall, bool confirmed);   // onLidar 持锁时刷新无锁读快照

    // 各阶段 (由配置选择)
    std::unique_ptr<IGlobalLocalizer>     m_relocalizer;
    std::unique_ptr<IMotionPrior>         m_prior;
    std::unique_ptr<ILocalMapProvider>    m_local_map;
    std::unique_ptr<IScanMatcher>         m_matcher;
    std::unique_ptr<IScanMatcher>         m_global_matcher;   // 全局候选精配专用，独立线程使用

    // ★目标双缓冲 (2026-11-26 架构修复): 地图静态, 建目标 (裁剪+KD树+GICP协方差,
    //   110ms~1.8s) 放后台线程; 跟踪线程只做对齐, 建好在帧边界原子切换。
    //   旧实现每移动 0.5m 在跟踪线程同步重建 -> 周期性卡死 -> 被迫抽稀目标 ->
    //   覆盖率评分失真 (0.93 -> 0.84)。
    std::unique_ptr<IScanMatcher>         m_matcher_spare;   // 后台建好的新目标
    std::unique_ptr<IScanMatcher>         m_matcher_aux;     // 恢复/假设种子专用, 不碰跟踪目标
    std::thread m_target_thread;                              // 后台建目标线程
    std::mutex m_target_mu;
    std::condition_variable m_target_cv;
    bool m_target_stop = false;
    bool m_target_req = false;            // 有建目标请求
    bool m_target_req_joint = false;      // 本次请求的目标是否含子图 (桥接联合)
    std::atomic<bool> m_target_ready{false};  // 在锁外只做快速检查
    std::atomic<bool> m_target_building{false};
    PoseStamped m_target_req_center;
    uint64_t m_target_req_rev = 0;
    // 子图代: 每次子图被重锚/搬移/丢弃时 +1. 联合目标必须带上建成时的代,
    // 帧边界只接受与当前代一致的目标, 防止旧联合目标把位姿/子图拉回修正前.
    std::atomic<uint64_t> m_submap_epoch{0};
    uint64_t m_target_req_epoch = 0;
    uint64_t m_spare_epoch = 0;
    uint64_t m_cached_epoch = 0;
    bool m_target_retry = false;   // 建目标期间又请求: 建完后立刻再建一次
    bool m_spare_valid = false;
    bool m_spare_joint = false;           // spare 是桥接联合目标 (底图∪子图)
    CloudType::Ptr m_spare_target;
    std::vector<float> m_spare_target_w;  // 与 m_spare_target 同 index 的 w (可空)
    TargetQual m_spare_target_qual;       // 与 m_spare_target 同 index 的旁算通道 (可空)
    PoseStamped m_spare_center;
    uint64_t m_spare_rev = 0;
    // 当前跟踪目标是否含子图。桥接退出后到 base 目标切回来之前, 旧联合目标还在用:
    // 它的 fitness 是自证的, 必须用它挡住写图门 (mode_ok)。
    bool m_cached_target_joint = false;
    // 桥接联合目标的后台重建周期 (秒)。子图是局部补丁, 滞后 1~2s 完全够用;
    // 绝不能在跟踪线程上同步重建 (2026-11-29 实车: 每 5 帧一次 400~800ms 卡顿,
    // 丢帧率冲到 ~15~50%)。
    double m_submap_target_refresh_s = 2.0;
    double m_last_joint_target_req = -1.0e9;   // 上一次联合目标请求的帧时间
    void targetBuildWorker();
    void requestTargetBuild(const PoseStamped& center, bool joint);
    /// 子图内容/位姿被修正后调用: 推进代并请求尽快重建联合目标.
    void bumpSubmapEpoch();
    CloudType::Ptr buildJointTarget(const PoseStamped& pose);
    CloudType::Ptr buildJointTarget(const PoseStamped& pose, uint64_t* submap_epoch);   // 底图(剔判死点) ∪ 子图
    // 工作图 provider 访问锁: 后台建目标线程 (getLocalMap) 与地图更新线程的提交钩子
    // (addWorldPoint 往同一关键帧点云 push_back) 并发 -> 串行化。
    std::mutex m_local_map_mu;
    // 跟踪线程只投递请求。后台冻结账本版本、保存并在换图互斥区发布。
    std::thread m_save_thread;
    std::mutex m_save_mu;             // 保护下面所有 m_save_* 状态 (阶段之间交接用, 处理期间不持)
    std::condition_variable m_save_cv;
    bool m_save_stop = false;         // 析构: 退出 worker
    bool m_save_req = false;          // 待处理请求 (未开始)
    bool m_save_busy = false;         // 落盘进行中 (任一阶段)
    bool m_save_abort = false;        // 换图 / 析构: 放弃在途落盘 (不写盘)
    bool requestWorkingMapSave(std::chrono::steady_clock::time_point now);
    std::chrono::steady_clock::time_point m_next_save{};
    MapVersion m_saved_version{};
    uint64_t m_save_req_gen = 0;      // 请求时刻的地图代号: 保存成功后只清掉同一张图的"待重写"
    // 工作图文件的状态 (2026-12-26, 任务书 3.1)。只在 setMap / setMapData (持 m_state_mu) 里写,
    // 保存线程读, 所以用 atomic。
    std::atomic<bool> m_working_map_rejected{false};       // 认不出的工作图: 不覆盖、不重生成、不保存
    std::atomic<bool> m_working_map_needs_rewrite{false};  // 读入的是旧格式: 下一个允许保存的时间点升级成 U2
    std::string m_save_req_path;      // 请求时刻的工作图路径
    void mapSaveWorker();             // 落盘线程
    void abortMapSaveAndWait();
    // [DumpTurn] 转弯诊断: 原始 IMU 环形缓冲 (~2s), 转储时写盘供离线复现去畸变
    std::deque<IMUSample> m_imu_ring;
    std::mutex m_imu_ring_mu;
    std::unique_ptr<ILocalizationMonitor> m_monitor;
    std::unique_ptr<IMapMaintainer>       m_maintainer;   // 第6阶段: 非破坏性叠加地图维护
    // ★地图更新线程 (2026-11-27): 账本 (维护器) 的全部读写都在它上面串行执行 —— 逐帧写入
    //   onLocalized、段级结算 mergeChunk、lifelong 刷新、工作图落盘的分片标注。跟踪线程只做
    //   写入门槛判定并投递任务 (永不阻塞), 读账本只走不加锁的快照/缓存。
    //   账本写入是地图更新的功能, 不属于定位: 之前它在跟踪线程上每帧 32ms (p90 40ms, 尖峰
    //   400~550ms), 跟踪线程平均每帧 126ms > 预算 100ms -> 队列常满, 21% 的帧被丢。
    //   声明在 m_maintainer 之后 (先于它析构); 析构函数体第一件事就是停它。
    std::unique_ptr<MapUpdateWorker>      m_map_update;
    void onMapUpdateJob(MapUpdateWorker::Job& job);   // 地图更新线程: 执行一个任务
    /// 后台建好的目标要不要交接 (2026-12-27 评审): 手里没有目标就交接; 有的话, 备用的版本不比它旧就交接
    /// (交接后 stale 判定发现落后会再请求, 最多落后一次构建)。
    static bool spareShouldReplace(bool has_cached, uint64_t spare_rev, uint64_t cached_rev) {
        return !has_cached || spare_rev >= cached_rev;
    }
    /// 帧边界 (跟踪线程, 2026-12-27, P3): 取走维护器发布的资格变化 —— 升格的点进 provider, 降格的点从
    /// provider 里删。store 的删除增量由地图更新线程在 Lifelong 任务里取走, 跟踪线程在帧尾交给 store。
    void applyEligibilityChanges();

    // ---- 大变化区 (2026-12-27, P4; 任务书 5.2; 桥接设计第 3 节) ----
    /// 每帧一次 (写图门之前): 把事实交给桥接状态机, 处于准备 / 局部桥接时对冻结的稳定点集做独立验证,
    /// 开关打开时按决策改 m_on_submap 等; 开关关着时只旁算。决策留在 m_bridge_last 供写图门与诊断用。
    void runBridge(const MatchResult& res, bool accepted, const CloudType::Ptr& scan_body,
                   const PoseStamped& out_pose, double stamp, bool corridor_weak_hold);
    bool m_beam_visibility = false;
    std::atomic<size_t> m_hidden_points{0};
    bool m_independent_motion = false;
    bridge::MotionCheck m_raw_motion;
    bridge::MotionCheck::Result m_motion_result;
    bool m_bridge_enabled = false;              // localization.bridge.enabled (默认关)
    bool m_new_write_gate_enabled = false;      // localization.bridge.new_write_gate (默认关)
    bridge::BridgeController m_bridge;          // 只在跟踪线程上使用
    bridge::Decision m_bridge_last;
    stable_verify::Result m_bridge_stable;        // 本帧的独立稳定结构验证结果 (诊断; 写在跟踪线程, 诊断线程读, 用 m_bridge_diag_mu)
    std::mutex m_bridge_diag_mu;                  // 只保护 m_bridge_last / m_bridge_stable 的跨线程读写
    int m_bridge_verify_runs = 0;                 // 真正做了独立验证的次数 (旁算节流的测试用)
    std::vector<Eigen::Vector3d> m_trace_voxels;  // 指定体素的逐项追踪 (任务书 7.3; 回放工具), 空 = 关
    bool m_bridge_last_write = false;             // 本帧是不是只经新写门 (验证分支) 放行、原写门没放行 (诊断 / 测试)
    bool m_bridge_motion_ok = true;               // 本帧的短窗运动一致 (子图临时层的准入要用)
    bool m_bridge_forced_kf = false;              // 本次进入准备后是否已强制存过临时层进入帧 (最多一帧)
    int m_bridge_verify_count = 0;                // 旁算时独立验证的帧计数 (每 5 帧做一次)
    /// 进入准备那一刻的稳态钟读数: 之前发布的底图探测值对桥接状态机不算数 (旁算不能作废探测值, 用时间下限)。
    std::atomic<int64_t> m_bridge_probe_floor_ns{0};
    std::atomic<int> m_bridge_frozen_points{0};   // 冻结点集的点数 (诊断线程读)
    /// 原有禁写条件的唯一出处: 状态机的事实与新写门的调用都用它。
    bridge::Forbidden bridgeForbidden(bool corridor_weak_hold) const;
    /// 新写门的授权 (两个开关都开 + 冻结点集邻域内 + 状态机候选授权)。
    bool newWriteGateOk(const PoseStamped& out_pose) const;
    /// base_credible_streak 退出用的底图分数下限: 桥接开关打开时不低于进入准备的弱线 (否则状态机被反复拉回)。
    double bridgeCredibleBar() const;
    /// 换图、位姿注入、重锁: 桥接状态机回到可信跟踪, 冻结点集与决策清空。
    void resetBridgeState();
    /// 大变化区隔离: 作废手里的匹配目标 (含自证的联合目标) 与在途的构建结果。
    void dropCachedTarget();
    stable_verify::FrozenStable m_frozen_stable;   // 进入准备时冻结的稳定点集
    bridge::Params m_bridge_cfg;                   // 装配后的参数 (monitor / accept + 现场配置的预算)
    Eigen::Vector2d m_bridge_pred_step = Eigen::Vector2d::Zero();   // 运动先验在匹配前给出的这一帧位移
    double m_bridge_pred_dyaw = 0.0;
    PoseStamped m_prev_out_pose;
    bool m_have_prev_out = false;
    double m_bridge_last_log = -1.0e9;          // [bridge] 日志节流
    void submitMapUpdate(MapUpdateWorker::Job job);   // 跟踪线程: 入队 (永不阻塞)
    // 载图: 按 mapPointMatchable 重建 map store (与匹配目标同一个门; meta.w 须已播种)
    void buildStoreFromWorkingMap();
    // 载图 (use_map_keyframes): 把之前会话确认过的提交点补交进 provider
    void replayConfirmedCommits();
    std::unique_ptr<FramePerf>            m_frame_perf;   // 帧耗时分解 (首次 onLidar 时建; 只在跟踪线程上用)
    // 第7阶段: 位姿融合 (direct=直通 / eskf=IMU+odom 推进 + 匹配观测限幅修正)
    std::unique_ptr<IPoseFusion>          m_fusion;
    mutable std::mutex                    m_fusion_mu;
    std::atomic<bool> m_cancel_set_map{false};

    // 配置
    ScanMatcherConfig   m_matcher_cfg;
    LocalMapConfig      m_local_map_cfg;
    MotionPriorConfig   m_motion_cfg;
    GlobalLocalizeConfig m_global_cfg;
    MonitorConfig       m_monitor_cfg;
    AcceptConfig        m_accept_cfg;
    // 长走廊模式 (2026-11-30): 方向性退化 + 沿弱轴累计位移 -> Corridor.
    // Step 2 阶段只观察/记录并禁止退化帧写图; 沿轴搜索 (Step 3) 在后台 worker.
    MotionQuality m_quality;
    SlipMode m_quality_mode = SlipMode::Off, m_ground_mode = SlipMode::Off;
    SlipMode m_guard_mode = SlipMode::Off, m_slip_belief = SlipMode::Off;
    SlipBudget m_budget, m_shadow_budget;
    bool m_quality_enabled = false;
    std::atomic<bool> m_slip_block{false};
    double m_slip_limit = .5, m_structure_ratio = .4;
    double m_suspect_since = -1, m_last_probe = -1e9;
    double m_belief_time = -1;
    AxisConfirmation m_axis_confirmation;
    double beliefEstimate() const {
        return m_slip_belief == SlipMode::Apply ? m_corridor_belief.modePosition() :
                                                 m_corridor_belief.mean();
    }
    SlipMode m_fp_mode = SlipMode::Off;
    corridor_fp::Tracker m_fp;
    CloudType::Ptr m_fp_target;
    CorridorMonitor     m_corridor;
    CorridorOutput      m_corridor_out;
    double              m_corridor_lost_patience_scale = 3.0;
    bool                m_unhealthy_corridor_coast = false;
    bool                m_corridor_block_write = true;
    bool                m_corridor_base_only = true;   // 走廊内匹配目标排除会话子图
    bool                m_corridor_2d_enabled = true;  // 长走廊是否接入 2D(AMCL/NDT) 弱轴绝对观测
    // 长走廊估计模式: legacy=原状态机+弱轴点观测; multi_hypothesis=纵向一维多假设贝叶斯滤波
    CorridorLongitudinalMode      m_corridor_estimator_mode = CorridorLongitudinalMode::Legacy;
    CorridorLongitudinalBeliefConfig m_corridor_belief_cfg;
    CorridorLongitudinalBelief    m_corridor_belief;
    double m_corridor_belief_last_guess_s = 0.0;
    double m_corridor_belief_origin_x = 0.0;      // 走廊局部坐标参考点 (激活时的位姿)
    double m_corridor_belief_origin_y = 0.0;
    bool   m_corridor_belief_have_guess = false;
    int    m_corridor_belief_release_streak = 0;
    double m_corridor_belief_log_s = -1.0e9;
    double m_corridor_belief_3d_log_s = -1.0e9;
    void resetCorridorBelief();
    void predictCorridorBelief(const PoseStamped& guess, double now);
    void updateCorridorBeliefAfterMatch(const MatchResult& res, const PoseStamped& guess,
                                        const CloudType::Ptr& scan, bool accepted, double now);
    bool corridorBaseOnlyActive() const;
    bool wantsJointTarget() const;
    bool sessionTargetCurrent() const;
    void updateTargetAnchor(const PoseStamped& guess, const MatchResult& res, bool accepted,
                            double innovation, double lag);
    // 沿轴重锁 (Step 3): 后台 worker + 单槽结果; 只做一维搜索, 输出修正量。
    std::unique_ptr<CorridorRelockWorker> m_corridor_worker;
    CorridorRelockConfig m_corridor_relock_cfg;
    // 动态点剔除 (experimental.dynamic_removal, 默认关): 只影响**匹配用**扫描,
    // 写图仍用原始 scan —— 否则新静态结构会被自己的过滤挡住, 永远确认不了。
    DynamicRemovalConfig m_dynamic_removal_cfg;
    SlipMode m_body_fixed_mode = SlipMode::Off;
    BodyFixedGuard m_body_fixed;
    std::atomic<bool> m_body_fixed_block{false};
    std::atomic<size_t> m_body_candidates{0}, m_body_background{0}, m_body_removed{0};
    std::unique_ptr<VoxelVisibilityFilter> m_dynamic_filter;
    // 沿弱轴 landmark 连续跟踪 (corridor.reflector_landmark, 默认关):
    // 每帧一维观测 -> 只挪沿轴分量; 不 reset 先验/融合/子图, 不重锚。
    LandmarkAxisConfig m_landmark_cfg;
    std::unique_ptr<LandmarkAxisTracker> m_landmark_tracker;
    // 不标定强度 landmark: 定位置信时把 2D/3D 高强回波按当前位姿累积到 map 系,
    // 退化走廊里与当前高强扫描做沿弱轴 1D 签名相关; 无人工标定/不写缓存文件。
    std::unique_ptr<IntensityLandmarkMap> m_intensity_landmarks;
    ReflectorSequence m_landmark_consistency;
    ReflectorMotion m_reflector_motion;
    CorridorEvidence m_corridor_evidence;
    V3D m_reflector_axis = V3D::Zero();
    std::atomic<double> m_reflector_slip_stamp{-1e9};
    PoseStamped m_last_landmark_learning;
    void resetReflectorTracking();
    mutable std::mutex m_ext_landmark_mu;
    struct ExtIntensityScan {
        double stamp = -1.0;
        std::vector<IntensityLandmarkPoint> pts;
    };
    std::deque<ExtIntensityScan> m_ext_landmark_scans;
    bool m_landmark_static_loaded = false;
    bool m_landmarks_dirty = false;
    double m_last_landmark_save_attempt_s = -1e9;
    double m_landmark_last_cache_log_s = -1e9;
    double m_landmark_last_log_s = 0.0;
    void flushIntensityLandmarks(bool force = false);
    double m_last_corridor_submit_t = -1.0e9;
    double m_last_corridor_submit_travel = 0.0;
    // 走廊段/位姿参考版本: 退出走廊、人工设位、其它重锚后, 在途重锁结果作废 (L03).
    uint64_t m_corridor_epoch = 0;
    uint64_t m_corridor_pose_version = 0;
    void tryApplyCorridorRelock(double now);
    bool applyCorridorOffset(double now, const CorridorRelockResult& result);
    void syncProbeAnchor(const PoseStamped& pose);
    void maybeSubmitCorridorRelock(const CloudType::Ptr& scan, double now);
    /// 重置走廊状态机 + relock 提交节流 (换图 / 位姿注入 / 绝对重锚时调用)。
    void resetCorridorState();
    /// 清空自学习强度 landmark (换图/重定位/大重锚/判丢后旧 landmark 不再可信)。
    void resetIntensityLandmarks();
    /// 重锚到给定位姿 (走廊重锁 / 大绝对修正共用): 重置先验/融合/子图/平滑器/
    /// 多假设。走廊状态不由这里改: 沿轴重锁调用 onAnchor() 保留走廊, 绝对重锚
    /// 调用 resetCorridorState() 完整重置。tag 用于日志。
    void adoptPoseRelock(const PoseStamped& pose, const char* tag, bool preserve_motion = false);
    void anchorEstimators(const PoseStamped& pose, bool preserve_motion);

    // 雷达 -> IMU 外参 (init 时从 global.extrinsics 读; 旧位置根节点 r_il/t_il 不再读)。
    // 建图前端在内部做了这个变换, 定位路径没有; 实机雷达前倾 43 度时,
    // 不改会把雷达系点云直接和 IMU/车体系的图做匹配, 永远收敛不了。
    bool m_lidar_to_imu_valid = false;
    Eigen::Matrix3d m_base_r = Eigen::Matrix3d::Identity();  // base_footprint <- lidar 安装旋转
    bool   m_base_r_valid = false;
    double m_fixed_z = -1.0;                                  // 雷达在地图系的目标高度, <0 = 未设
    // 自转中心 (转动瞬心) 在 base 系的 xy, 标定值; 默认 base 原点.
    // 差速底盘的轮速模型假设 base 原点就是瞬心. 标定必须用机器人**自转**的数据
    // (手动推的轨迹瞬心随手法漂移), 方法见 default.yaml 的 rotation_center 注释.
    Eigen::Vector2d m_rot_center = Eigen::Vector2d::Zero();
    double m_planar_z = 0.0;                                   // planar.z: body(车底) 目标高度
    bool   m_fix_planar = true;                               // 地面约束开关
    // 电梯锁 (2026-12-09): 应用层 lift_type=1 期间, 2D 位姿只解 x/y/yaw.
    // 进梯时把当前雷达 z 记进 m_elevator_z, 期间 planarizePose() 把 z/roll/pitch 锁死.
    // 退出: 应用层报关闭后进入 ExitPending, 等 3D 接管确认或超时才解除 (2026-12-25 E01).
    // 三个量都可能被 ROS 回调线程写, 用 atomic.
    std::atomic<bool>   m_elevator_active{false};
    std::atomic<bool>   m_elevator_lock{false};
    std::atomic<double> m_elevator_z{0.0};
    // 电梯交接相位 (2026-12-25 E01/E10): 由核心统一拥有, ROS 侧只读.
    //   Active        应用层 lift_type=1
    //   ExitPending   应用层已报退出, 等 3D 接管确认 (2D 仍按电梯窗口完整采纳)
    //   ExitTimedOut  等待超过 handover_timeout: 非主模式直接 Off; 2D 主模式仍输出 2D (显式降级)
    //   Off           不在电梯流程 (已接管 / 超时退出 / 2D 断流退出)
    std::atomic<int>    m_elevator_phase{static_cast<int>(ElevatorHandoverPhase::Off)};
    // 应用层请求槽 (ROS 回调线程写, worker 在帧边界消费): setElevatorActive() 只往这里放"最近一次请求",
    // 相位/计时起点/确认器全部由 worker 推进 (单写者). 以前 ROS 线程直接写 ExitPending: 关闭落在
    // 一帧中间时 worker 读到 ExitPending 却还拿着上一次的计时起点, 立刻判"超时"并释放电梯锁.
    std::atomic<bool>   m_elevator_req_pending{false};
    std::atomic<bool>   m_elevator_req_open{false};
    std::atomic<int>    m_handover_result{0};        // 0 未完成 / 1 已接管 / 2 超时
    double m_elevator_exit_t = -1.0;                 // 进入 ExitPending 那一帧的帧时间 (worker)
    ElevatorHandoverConfig m_elevator_handover_cfg;  // handover_timeout 读 elevator.handover_timeout
    /// worker: 消费应用层的最近一次请求 (进入 Active / 请求退出 -> ExitPending), 每帧开头调用.
    void applyElevatorRequestOnFrame(double frame_time);
    // 绝对观测计数 (诊断: 发送/接收/门控/实际作用). 接收与丢弃在 onAbsolute (持状态锁),
    // 门控与作用在 onLidar; ROS 层从别的线程读, 用 atomic.
    std::atomic<std::uint32_t> m_abs_recv_n{0}, m_abs_gate_n{0}, m_abs_apply_n{0}, m_abs_stale_n{0};
    void processOrderedLidar(const LidarFrame& f, bool& confirmed, CloudType::Ptr* output_scan);
    double m_scan_watermark = -1.0;   // m_state_mu
    std::atomic<double> m_imu_stamp{-1.0}, m_wheel_stamp{-1.0};
    // m_snapshot_mu 保护，传感器时间与单调时钟分别检查。
    double m_scan_stamp = -1.0;
    double m_scan_wall = -1.0;
    int m_recovery_needed = 0;
    bool scanExpiredLocked() const;
    bool scanTimedOutLocked() const;
    double m_abs_map_t0 = -1.0;                      // 换图后第一帧的帧时间; 早于它的观测属于旧图 (E03)
    AbsBigCorrectionTracker m_abs_big_tracker;       // 不可信 2D 大修正的连续确认 (E05)
    // 电梯/换层: 2D 主模式 (方案 B). 在车里/出梯等待 3D 时, 输出由 2D 位姿决定,
    // 3D 只跑影子; 3D 连续稳定后才接管. 不用 2D 压 3D, 也不用锁 z.
    // 2026-12-25 (E10): 只有在**首个新鲜 2D 位姿到达**后才置 true (2D 就绪再切主输出);
    // 2D 断流超过 handover_timeout 则退出 (见 onLidar 的 2D 主模式块).
    std::atomic<bool>   m_elevator_2d_primary{false};
    double m_elevator_2d_last_t = -1.0;         // 最近一次新鲜 2D 的帧时间 (worker)
    // localization.elevator.mode (开机读一次, 改配置后重启生效):
    //   none / amcl  = 之前的行为 (AMCL 只经绝对约束, 3D 主导 + 进梯锁 z)
    //   amcl_primary = 电梯期间 2D 主输出 (方案 B). 只有这个值才切 m_elevator_2d_primary.
    Elevator2dMode m_elevator_mode = Elevator2dMode::Amcl;
    std::atomic<bool>   m_2d_valid{false};
    mutable std::mutex  m_2d_mu;
    PoseStamped m_2d_pose;           // 最近一次 2D 绝对位姿 (base 系; z 忽略)
    std::uint64_t m_2d_map_gen = 0;  // m_2d_pose 所属地图代次 (换图后旧观测失效)
    V3D m_mount_t = V3D::Zero();     // 雷达在 base 系的安装平移 (t_base_lidar)
    std::atomic<int> m_handover_good{0};         // 3D 接管连续稳定帧数 (worker)
    /// 把 2D base 位姿换成核心的 lidar 位姿; z 用当前地图地面 + 安装高. false=无 2D.
    bool elevator2dLidarPose(double frame_time, PoseStamped& out) const;
    /// 每帧推进电梯相位 (worker, 持状态锁): 处理"请求退出 -> ExitPending", 电梯锁的捕获/释放.
    void updateElevatorPhaseOnFrame(double frame_time);
    /// 非主模式的交接评估 (ExitPending 期间每帧): 3D 连续稳定且与 2D 一致才算接管, 否则超时降级.
    void evaluateHandoverNonPrimary(const MatchResult& res, bool accepted, const PoseStamped& two_d,
                                    bool have_2d, double frame_time);
    /// 2D 主模式退出 (2D 断流超时): 相位 Off、主输出关闭, 先验/融合从最后输出位姿重新起算, 走 3D 捕获.
    void exitElevatorPrimary(const char* reason, double frame_time);
    /// 配置是否要求 2D 主输出 (amcl_primary 且 absolute.enabled).
    bool elevatorPrimaryCfg() const {
        return elevator2dIsPrimary(m_elevator_mode) && m_abs_cfg.enabled;
    }
    // 进梯瞬间的 lidar->map 姿态: 期间 roll/pitch 保持它 (不依赖标称安装角), yaw 跟 2D.
    mutable std::mutex m_elevator_mu;
    M3D m_elevator_rot = M3D::Identity();
    // roll/pitch 锁 (2026-11-27): true = 猜测姿态恒为"水平 + 安装角"(原行为); false = 带上地图倾斜量 m_map_tilt。
    // 实测 (真实扫描回放): 匹配器每帧相对"水平"猜测要转 1.6~5.1°, LM 每轮只转 0.1~0.4°, 每帧 12 轮跑满,
    // 求解 100+ms。把匹配器解里稳定的这部分倾斜放进猜测, 迭代 12 -> 5~6。
    bool   m_lock_roll_pitch = true;
    // 倾斜量的估计 = 逐帧"精度加权"融合, 不是时间低通。每帧测量 = 匹配器解的姿态; 它的不确定度来自求解器
    // 自己的 Hessian (MatchResult::tilt_cov), 只取决于这帧点云的几何:
    //   行驶帧 (3000+ 点, 40m+ 远点) σ≈0.07~0.13° (信息比停靠帧高 100~300 倍);
    //   被近处物体包围的停靠帧 (280 点, 3.6m 内) σ≈1~2° —— 而且它的解沿"倾斜 + 高度"的斜沟
    //   偏离真值 (IMU 重力核对: 真值 1.3°, 解 5.4°, 同时高度抬高 14cm)。按时间低通时它和行驶帧同权。
    // 融合增益 K = I (I0 + I)⁻¹, I0 = 当前估计的等效精度 1/m_tilt_sigma_deg²:
    //   行驶帧每帧采信 6~30% (中位 ~18%): 启动后 20s 内跟上 (时间低通要 50~60s), 出库后 ~2s;
    //   停靠帧 <0.2%: 停 55s 估计只动了 0.3° (时间低通几秒内就被拽到 5.4°, 出库后 20~40s 才回得来)。
    // 引擎给不出 tilt_cov 时不学 (猜测保持水平 = 原行为)。
    double m_tilt_sigma_deg = 0.03;                           // planar.tilt_sigma_deg: 当前估计的等效不确定度
    // 地图倾斜量是否也带进**输出**姿态。false (默认): 只放进给匹配器的猜测位姿, 输出姿态仍是
    // "水平 + 安装角" —— 对外发布的四元数与原来完全相同; 求解器的收敛只取决于猜测, 提速一分不少。
    // true: 输出姿态与地图一致 (带倾斜), 对外可见 (ROS 层发布的是完整四元数)。
    bool   m_tilt_output = false;
    Eigen::Matrix3d m_map_tilt = Eigen::Matrix3d::Identity(); // 地图水平面 -> 重力水平面 (地图系, 绕水平轴)
    Eigen::Vector3d m_tilt_vec = Eigen::Vector3d::Zero();     // 上面的旋转向量 (只含 x/y 分量)
    double m_tilt_frame_sigma = -1.0;                         // 最近一帧测量的 σ (rad), 只用于诊断
    void   updateMapTilt(const PoseStamped& match, const Eigen::Matrix2d& tilt_cov);
    void   resetMapTilt() {                                   // 倾斜是地图的属性: 换图后重新估计
        m_map_tilt = M3D::Identity();
        m_tilt_vec = V3D::Zero();
        m_tilt_frame_sigma = -1.0;
    }
    Eigen::Matrix4f m_lidar_to_imu = Eigen::Matrix4f::Identity();
    // 写图判据唯一出处 (2026-12-01): 阈值从配置装配一次,
    // onLidar 里只调具名判定, 不再出现裸阈值与 && 长串。
    MapPolicy           m_policy;
    MaintainerConfig    m_maintainer_cfg;

    // ---- B 阶段: 突变场景滚动子图 (shadow: 只累积 + 日志, 暂不参与匹配) ----
    // 高可信几何看不到 (persistency_cov 低) 时开子图, 冻住锚; 恢复后关闭。
    SessionMap m_session_map;
    mutable std::mutex m_session_map_mu;   // onLidar 与 setMap/setInitPose 都会碰子图
    bool   m_session_map_enabled = true;
    // 锚质量判据 (行业标准): JtJ 最小特征值比 (Zhang, ICRA 2016) + 内点数 + w 支撑
    int    m_anchor_min_inliers = 50;     // 绝对下限(防 3 个点也当锚)
    double m_anchor_min_eig_ratio = 1e-3;
    // 桥接状态机 (2026-12-24 重锚仲裁版):
    //   进入 = 对底图支撑 (fitness) < monitor.degraded_fitness 连续 m_anchor_patience 个 1Hz tick
    //   纠正 = 后台纯底图 GICP: base_after 相对 base_before 有收益 + 多帧一致 + 非退化/姿态合理;
    //          小修正对齐子图, 大修正丢弃重建; 不确定 Hold; 可重复纠正并有回滚快照.
    //   退出 = 纠正后 base_after >= monitor.credible_fitness (否则保留桥接并继续用对齐后的子图)
    //   anchorOk 只用于写图门槛, 不再决定桥接。
    int    m_anchor_patience = 5;
    bool   m_ever_localized = false;      // 至少成功定位过一次 (之后才允许开会话地图/锚定)
    bool   m_base_only_valid = false;
    // ---- fitness_base 后台探测 (2026-11-29) ----
    // 每 1s 一次 (专用 matcher, 后台执行器/兼容线程), 按模式分两条便宜的路径:
    //   OPEN:     只算覆盖率 (底图 crop + KD + evaluateCoverage, ~100ms) -> 指标;
    //   BRIDGING: 对底图做 GICP (目标缓存 ≤3s/3m) -> fitness_base + 重锚提案。
    // 跟踪线程零开销; 重锚提案在帧边界采纳 (见 m_reanchor_*)。
    struct BaseProbeJob {
        CloudType::Ptr scan;
        PoseStamped pose;
        std::shared_ptr<const IMapMaintainer::DeadSet> dead;   // 判死体素快照 (后台过滤用)
        double voxel = 0.3;
        uint64_t generation = 0;
        int64_t captured = 0;
        uint64_t segment = 0;
        uint64_t target_rev = 0;
        // 投递时的模式: true = 桥接 -> 对底图做 GICP 探测 (可发重锚提案);
        //                 false = OPEN -> 只算覆盖率 (fitness_base 指标), 不花 setTarget/GICP 的钱。
        bool solve = false;
    };
    void submitBaseProbe(const CloudType::Ptr& scan, const PoseStamped& pose);
    void runBaseProbeJob(const BaseProbeJob& job);
    void baseProbeWorker();
    std::thread m_probe_thread;
    std::mutex m_probe_mu;
    std::condition_variable m_probe_cv;
    bool m_probe_stop = false;
    bool m_probe_req = false;
    BaseProbeJob m_probe_job;
    std::atomic<bool> m_probe_busy{false};
    std::mutex m_probe_done_mu;
    std::condition_variable m_probe_done_cv;
    std::unique_ptr<IScanMatcher> m_probe_matcher;   // 后台探测专用 (不与跟踪线程的 aux 共享)
    // 桥接探测的目标缓存 (只在探测线程访问): 底图 KD + GICP 协方差重建一次 ~300~400ms,
    // 每秒重建会把一个核实打满。按"代数/位移/时间"复用, 最多 3s。
    bool m_probe_target_valid = false;
    CloudType::Ptr m_probe_target_cloud;
    uint64_t m_probe_target_gen = 0;
    uint64_t m_probe_target_rev = 0;
    std::atomic<uint64_t> m_probe_segment{1};
    bool m_probe_base_only = false;   // 跟踪线程：上次处理重锚时的走廊目标模式
    uint64_t m_reanchor_segment = 0;
    uint64_t m_reanchor_target_rev = 0;
    int64_t m_reanchor_captured = 0;
    Eigen::Vector3d m_probe_target_center = Eigen::Vector3d::Zero();
    double m_probe_target_built_s = -1.0;
    // 同一次纯底图探测的全部证据。与提案同锁发布，禁止混用不同扫描的分数和采集时间。
    struct BaseSupport {
        double before = -1.0;
        double after = -1.0;
        int64_t captured = 0;  // steady_clock ticks
        uint64_t target_rev = 0;
        double age_s = 0.;
    };
    BaseSupport m_base_support;
    BaseSupport freshBaseSupport();
    void advanceProbeSegment();
    bool baseCanCarry(const BaseSupport& support) const;
    std::mutex m_reanchor_mu;
    MatchResult m_reanchor_result;                   // 探测的配准结果 (fitness/协方差)
    PoseStamped m_reanchor_input;                    // 探测的输入位姿 (算世界系修正量)
    double m_reanchor_base_before = -1.0;            // 当前位姿在纯底图上的基线分
    double m_reanchor_base_after = -1.0;             // 优化后位姿在纯底图上的得分
    uint64_t m_reanchor_gen = 0;
    bool m_reanchor_valid = false;
    bool m_reanchor_exit = false;        // true = 达到 credible, 采纳后退出桥接
    BaseReanchorArbiter m_reanchor_arbiter;          // 多帧确认/门控/小修正或丢弃决策
    int m_base_credible_streak = 0;                  // 当前位姿纯底图支撑连续可信的探测次数
    // 修正前回退快照 (修正后下一轮探测若证明更差则回滚位姿与子图).
    struct ReanchorRollback {
        bool valid = false;
        PoseStamped pose_before;
        SessionMap::Snapshot submap;
        Eigen::Matrix4d applied_correction = Eigen::Matrix4d::Identity();
        double base_before = -1.0;
        double base_after = -1.0;
        double time = 0.0;
        bool was_on_submap = false;
        bool was_drop = false;      // 丢弃重建的修正不恢复旧子图, 只允许重新丢弃/重定位
        int good_probes = 0;
        int bad_probes = 0;
    };
    ReanchorRollback m_reanchor_rollback;
    std::atomic<bool> m_reanchor_rollback_active{false};
    void clearReanchorRollback() {
        m_reanchor_rollback = ReanchorRollback();
        m_reanchor_rollback_active.store(false);
    }
    double m_last_status_log = -1.0;      // 1Hz 状态/log 块的上一次帧时间 (按实例, 不跨实例)
    // 锚定状态只有 m_on_submap 一个 (m_anchor_on_base 已合并, 见下)
    int    m_consistency_tick = 0;        // 子图↔先验一致性观测的节拍 (机器人侧新增)
    // 观测周期 (秒)。计数器 m_consistency_tick 在 onLidar 的 1Hz 状态块里累加 (按帧时间每秒一次),
    // 所以单位是秒不是帧 —— 原代码写 `% 30`, 注释里当成"每 30 帧"是读错了: 实际就是每 30 秒。
    // 默认 300s (原 30s): 走到 GICP 分支的一次观测在后台要 2.6~3.2s 吃满一个核, 实测它运行的窗口里
    // 跟踪线程仍有单帧到 280ms (nice 之后也一样: 抢的是内存/三级缓存)。输出只是一行日志, 没人消费。
    int    m_consistency_period = 300;    // session_map.consistency_period_s
    std::atomic<bool> m_consistency_job{false};   // 有观测在途
    // ---- 输出位姿限速 (安全): 位姿跳变不再直通导航 (实机: 匹配在两个对齐间
    // 振荡 ±15m, 导航看到瞬移会急停/窜车) —— 合法跳变 (种子/有界恢复/换图) 走旁路。
    bool   m_out_lim_bypass = false;
    bool   m_out_lim_valid = false;
    PoseStamped m_out_lim_prev;
    double m_out_v_max = 2.0;             // 输出位姿平移速度上限 (m/s)
    // P4 加权锚定: 静态支撑 (内点落在 w>=128 体素的占比) 下限
    double m_anchor_w_support_min = 0.30;
    int    m_seg_merge_tick = 0;          // 走出覆盖的段级融合节拍
    int    m_yaw_trace_n = -1;           // 重定位后逐帧 yaw 轨迹 (诊断, <0=关)
    double m_sm_match_gap_deg = 1e9;     // 融合位姿 vs 匹配的角差 (写图一致性判据)
    double m_sm_match_gap_m = 1e9;       // 同上, 平移差
    double m_out_wz_max = 1.6;            // 输出位姿偏航角速度上限 (rad/s ≈91°/s)
    // 软着陆: 种子/重定位刚生效后的前 N 帧限制单帧修正量(1°/5cm),
    // 防止首帧跳变把点云写岔成两层(机器人侧新增, 锚定切换路径由 zip-up 即时搬移, 不再使用)
    int    m_soft_land_frames = 0;
    // ---- 子图桥接模式 ----
    bool m_on_submap = false;             // 桥接请求；实际匹配目标看 m_cached_target_joint
    // 桥接支持的连续计数: weak = 底图支撑 < monitor.degraded_fitness 的连续 1Hz tick;
    // ok = 支撑恢复的连续帧。名字沿用旧字段 (debugStatsJson 兼容), 语义已改为"底图支撑"。
    int    m_anchor_weak_streak = 0;
    int    m_anchor_ok_streak = 0;
    double m_session_map_radius = 25.0;
    double m_session_map_match_radius = 25.0;   // 参与匹配的子图半径(<=0=全部); 存储仍用 radius_m
    // 子图是"瞬时补丁", 写入门槛必须比 overlay 低: 变化区里 fitness(对先验) 天然低,
    // 若还要求和先验匹配得上, 就永远写不进去 -> 桥接时没有跟踪源 -> 必丢(2026-11-24 实机)。
    double m_sm_write_fitness = 0.35;   // 桥接态写子图的最低 fitness
    // 统一工作图 (map.overlay.pcd) 落盘周期 (分钟): revision 有变化才写。
    // 2026-11-25: 临时 10 分钟 (现场验证 overlay 自更新), 验证完回 60。
    double m_working_map_save_min = 60.0;
    /// 子图 → 底图 周期结算 (秒): 位姿锚回底图后持续这么久就把剩余关键帧并进 w 账本。
    /// 0 = 关闭 (保持旧行为: 只有走出子图覆盖才结算)。
    // ---- 工作图栅格 (2026-12-01) ----
    // 2D 占据栅格不是"另一个子系统", 而是**同一张地图的另一种格式**:
    // 从同一个 MapModel 导出 (只取 w>0 的点), 走同一次落盘事务,
    // 存在同一个地图目录 (map.grid.pgm + map.grid.yaml),
    // 用同一个版本号 (geo) 判断变化。
    bool        m_working_grid = false;   // 默认关: 自更新不自动刷栅格 (\u6805格由显式操作\u51b3定)
    std::string m_working_grid_gen = "height_projection";
    double      m_working_grid_res = 0.05;
    double      m_working_grid_min_h = 0.1;
    double      m_working_grid_max_h = 2.0;
    std::atomic<size_t> m_grid_ok_n{0};
    std::atomic<size_t> m_grid_fail_n{0};
    std::string m_grid_last_err;      // m_save_evt_mu 保护
    double m_session_flush_anchor_s = 0.0;
    double m_anchor_since_s = -1.0;       // 连续锚定的起始时刻 (-1 = 未锚定)
    // S1b 换图代: 每次换图 +1; 队列里带旧代号的任务直接丢弃。
    std::atomic<uint64_t> m_map_gen{0};
    std::atomic<size_t> m_stale_jobs{0};
    std::atomic<size_t> m_flush_kfs_n{0}; // 已并回账本的关键帧数 (诊断)
    // ---- 子图结算 (2026-12-01): 唯一入口 settleSubmap(reason) ----
    // 原来"结算"散落两处 (离开覆盖的 25 tick 计数 + 锚定计时), 谁都不负责
    // "回桩/切图时把剩余证据落地"。现在所有理由走同一个函数, 并按理由计数。
    enum class SettleReason { LeavingCoverage = 0, AnchoredIdle, SessionEnd, MapSwitch, Manual, Untrusted, kCount };
    size_t settleSubmap(SettleReason why, const PoseStamped& at);
    std::atomic<size_t> m_settle_kfs[static_cast<int>(SettleReason::kCount)] = {};   // 每个理由并回的关键帧数
    std::atomic<size_t> m_settle_calls[static_cast<int>(SettleReason::kCount)] = {}; // 每个理由触发次数
    std::atomic<size_t> m_settle_deferred{0};        // 回滚观察窗内推迟的结算次数 (诊断)

    // ---- 观测身份 (2026-12-27, 任务书 4.2) ----
    // 采集时给每一帧分配身份 (地图代号, 会话号, 传感器, 扫描序号) 和计票单位 (视角号按连续局部运动
    // 在跟踪线程上生成, 不在地图更新线程上按任务位姿重新生成)。换图后扫描序号不归零。
    obs_ledger::ObservationRef makeFrameObservation(const PoseStamped& pose, double stamp, bool trusted);
    view_voting::ViewTracker m_view_tracker;         // 视角号
    view_voting::UnitClock m_unit_clock;             // session / day 两种兼容单位
    view_voting::VoteUnit m_vote_unit = view_voting::VoteUnit::View;
    uint32_t m_obs_session = 0;                      // 会话号: 本流水线实例的标识
    uint32_t m_scan_seq = 0;                         // 扫描序号 (采集顺序)
    // 重锚观察窗内不提交长期修改 (任务书 4.2): 修正后的位姿还没被确认, 受信的实时观测不投递
    // (回滚时已经写进去的证据收不回来)。不留待确认的缓冲: 每个观测带着点云和光束表约 2.5 MB,
    // 4 GB 的设备攒不起一个 15 s 的窗口。代价: 每次重锚修正后最多 15 s 的证据不要了。
    std::atomic<size_t> m_window_dropped{0};        // 观察窗内丢弃的受信观测数 (诊断)
    void submitObservationJob(MapUpdateWorker::Job job);
    // 唯一入口的结论按类计数 (2026-12-27 评审): 以前返回值被丢掉, 不可信 / 重复 / 迟到的拒绝是静默的,
    // 结算日志还把被拒的关键帧记成"已并回账本"。下标 = obs_ledger::SubmitResult。
    std::atomic<size_t> m_submit_cnt[6] = {};
    std::atomic<size_t> m_submit_last[6] = {};     // 上一次打印时的值
    std::atomic<size_t> m_settle_accepted{0};      // 结算任务里真正入账的关键帧数
    void noteSubmitResult(obs_ledger::SubmitResult r, bool settled);
    // 落盘事件计数 (诊断): 现场日志读不到, 用 loc_stats 看
    std::atomic<size_t> m_save_req_n{0};
    std::atomic<size_t> m_save_ok_n{0};
    std::atomic<size_t> m_save_fail_n{0};
    std::string m_save_last_err;          // 最近一次落盘失败原因 (m_save_evt_mu 保护)
    std::mutex  m_save_evt_mu;
    double m_sm_write_corr_m = 0.25;    // 允许的单帧修正
    double m_sm_write_corr_deg = 3.0;

    double m_session_map_voxel = 0.15;
    size_t m_session_map_max_points = 300000;
    size_t m_session_map_max_kfs = 400;     // 子图关键帧硬上限 (半径内来回开时 FIFO 丢最老)
    int    m_session_map_min_kf_hits = 2;   // 子图动态点剔除: 体素至少被 N 个关键帧看到
    int    m_settle_keep_kfs = 30;          // 锚回底图周期结算时保留的最近关键帧数 (桥接窗口)
    /// 服务/换图线程调用: 加锁清空子图, 并退出子图桥接模式
    void resetSessionMap() {
        advanceProbeSegment();   // 包括在途探测；先释放提案锁再拿子图锁
        std::lock_guard<std::mutex> lk(m_session_map_mu);
        m_session_map.deactivate();
        m_anchor_since_s = -1.0;
        m_anchor_weak_streak = m_anchor_ok_streak = 0;
        bumpSubmapEpoch();
        m_have_submap_anchor = false;   // 换图/重置后子图窗口锚必须重来
        m_on_submap = false;
        if (m_cached_target_joint) m_has_cached_target = false;
        clearReanchorRollback();
        m_escape_cnt = 0;               // 换图后逃逸候选作废
        m_escape_prev_valid = false;
    }
    PlanarConstraintConfig m_planar_cfg;
    std::string m_relocalizer_name = "none";
    std::string m_prior_name = "constant_velocity";
    std::string m_local_map_name = "radius_submap";
    std::string m_matcher_name = "pp_icp";
    std::string m_monitor_name = "windowed";
    std::string m_maintainer_name = "none";
    std::string m_fusion_name = "direct";   // direct | eskf
    PoseFusionConfig m_fusion_cfg;

    // 状态
    // 并发契约:
    //   - onLidar 是唯一的大状态写入者; 它持 m_state_mu 整个执行期.
    //   - setMap 走 m_state_mu；setInitPose/requestRelocalization 只入命令队列，
    //     由 onLidar worker 消费，服务线程不等待长耗时重定位。
    //   - getStatus/getPose/getPoseCov/confidence 走轻量快照，不等待 onLidar 内的
    //     全局重定位/GICP，避免 ROS spinner 被拖住。
    //   - 高频输出 predictAt 只走 m_prior_mu；所有 m_prior->xxx 都走 m_prior_mu.
    mutable std::mutex m_state_mu;
    mutable std::mutex m_prior_mu;
    mutable std::mutex m_snapshot_mu;
    // 命令和全局候选统一由 m_global_mu 保护，校验与提交不可分开。
    PoseStamped m_pending_init;
    bool m_pending_init_valid = false;
    bool m_pending_init_manual = true;   // true=手动/服务 (可瞬移), false=全局重定位自动候选 (走限速)
    bool m_pending_reloc = false;
    PoseStamped m_snapshot_pose;
    Eigen::Matrix<double, 6, 6> m_snapshot_cov = Eigen::Matrix<double, 6, 6>::Identity();
    MatchResult m_snapshot_match;
    bool m_snapshot_joint = false;
    bool m_snapshot_bridge = false;
    size_t m_snapshot_target_points = 0;
    bool m_snapshot_valid = false;
    bool m_snapshot_from_2d = false;
    double m_snapshot_abs_time = -1.0;
    bool m_snapshot_2d_fresh = false;   // 本帧是否实际采用有效的 2D 观测 (m_state_mu)
    double m_snapshot_confidence = 0.0;
    CloudType::Ptr m_map;             // 别名 = m_model->points (运行期消费者用它)
    MapModelPtr m_model;              // 权威地图: points + 下标对齐 meta (w/flags)
    std::string m_map_path;
    PoseStamped m_pose;
    /// localization.odom_mode: fuse 时为 true. 单一开关: 同时决定运动先验
    /// (motion_prior.use_odom) 与位姿融合层是否接收 odom.
    bool m_odom_fuse = false;
    /// 逸出保护: 最后一次**被接受**的匹配位姿。位姿跑出地图(局部地图为空)时回退到这里,
    /// 避免运动先验在无修正情况下一直积分, 越漂越远(实机曾漂到离图 96m, 从此再也匹配不上)。
    PoseStamped m_last_accepted;
    bool m_have_last_accepted = false;
    // 去畸变起点: 上一帧**输出**位姿 (帧末更新)。
    // m_pose 在本帧匹配后已被覆盖成本帧位姿 (time == f.end_time), 写图路径
    // end=res.pose(time==f.end_time) 时 "end<=start" 会让 deskew 静默跳过 ——
    // 写进子图的扫描从未去畸变, 旋转时整片糊 (2026-11-26 根因)。
    PoseStamped m_deskew_prev_pose;
    bool m_deskew_prev_valid = false;
    bool m_deskew_enabled = true;
    double m_deskew_max_gap = 0.30;       // 上一接受帧到当前帧起始的最大间隔(s)
    double m_deskew_min_angle_deg = 0.2;
    double m_deskew_min_translation_m = 0.003;
    std::atomic<Status> m_status{INIT};
    std::atomic<bool> m_initialized{false};
    MatchResult m_last_match;

    // 局部地图缓存 (位姿小幅移动时复用, 避免每帧重建 KD-tree/体素)
    CloudType::Ptr m_cached_target;
    std::vector<float> m_cached_target_w;   // 与 m_cached_target 同 index 的 w (可空)
    TargetQual m_cached_target_qual;        // 与 m_cached_target 同 index 的旁算通道 (可空)
    PoseStamped m_cached_target_pose;
    bool m_has_cached_target = false;
    /// setInitPose 后首帧必须通过 global.relocation_fitness；失败仍留在 INIT，
    /// 由 lost_patience 连续帧计数决定何时 LOST。
    bool m_seed_pending = false;
    /// 种子观察窗剩余帧数: 进入 LOCALIZED 时置为 monitor.scrutiny_frames,
    /// 期间每帧都要求 fitness >= relocation_fitness, 否则退回 INIT。
    int m_scrutiny_frames = 0;
    uint64_t m_cached_target_rev = 0;   // 建缓存时的维护层版本号(overlay 变更 -> 失效)
    // 子图窗口锚 (2026-11-25): 只有"已验证帧"才把窗口中心吸附到匹配位姿,
    // 弱帧(贴墙/稀疏/退化)保持旧锚点, 防止弱匹配把子图窗口带偏 -> 自洽锁歪.
    PoseStamped m_submap_anchor;
    bool m_have_submap_anchor = false;
    // 冻结逃逸 (2026-11-25): 连续拒绝期间, 记录"匹配自己是否稳定"。
    // 匹配每帧都指向同一个位姿 = 真值在那边, 门控却不让过 -> 放行一次.
    int  m_escape_cnt = 0;              // 连续一致帧数
    bool m_escape_prev_valid = false;
    PoseStamped m_escape_prev;          // 上一帧候选
    PoseStamped m_escape_first;         // 本轮首个候选(限制累计离散)
    double m_escape_last_fire_t = -1e9;  // 上次逃逸时间(冷却)

    // 全局重定位库后台构建 (2026-10-17 推行丢失事故: 懒建把 44.6s 的 FPFH 全图特征
    // 构建塞进 onLidar 回调, 单线程 spinner 冻结, 雷达停处理/界面冻住。行业惯例:
    // 重活不进实时路径 -> setMap 后立即后台线程预建, 回调只查结果)
    rosiwit_common::IExecutor* m_executor = nullptr;
    std::atomic<bool> m_reloc_job{false};    // 建库任务在途
    std::atomic<bool> m_global_job{false};   // 全局搜索任务在途
    std::thread m_reloc_thread;
    std::mutex m_reloc_mu;
    std::condition_variable m_reloc_cv;
    // 全局重定位搜索线程：只做 FPFH 候选搜索，不持 m_state_mu；
    // 找到候选后通过 m_pending_init 交给本地 tracking worker。
    std::thread m_global_thread;
        std::thread m_consistency_thread;                        // 兼容路径的一致性观测线程
        std::mutex m_consistency_mu;
        std::condition_variable m_consistency_cv;
        bool m_consistency_stop = false;
        bool m_consistency_pending = false;
        PoseStamped m_consistency_pose;
    std::mutex m_global_mu;
    std::condition_variable m_global_cv;
    CloudType::Ptr m_global_scan;
    // 由 m_global_mu 保护，区别同一张图上的不同定位请求。
    uint64_t m_reloc_epoch = 0;
    uint64_t m_global_scan_epoch = 0;
    uint64_t m_global_scan_generation = 0;
    bool m_global_scan_valid = false;
    bool m_global_request = false;
    bool m_global_stop = false;
    std::atomic<uint64_t> m_global_generation{0};
    int m_global_cooldown = 0;
    std::atomic<bool> m_reloc_building{false};
    bool m_reloc_request = false;       // setMap 置位, worker 消费
    bool m_reloc_stop = false;
    bool m_reloc_ready = false;         // 构建完成且对应当前地图
    CloudType::Ptr m_reloc_map_snap;    // 构建目标的地图快照(指针比对判断是否过期)
    std::string m_reloc_path_snap;
    // 建库用的关键帧快照 (ScanContext 这类地点描述子库要 位姿 + 本体系点云).
    // 只存 shared_ptr: 点云与局部地图共用, 不额外拷贝点.
    std::vector<LocalKeyframe> m_reloc_kfs_snap;
    // 冷启动消歧: top1-top2 精配分差小于该值 => 保留多假设跟踪(重复结构双解)
    double m_ambiguity_margin = 0.02;
    // 跟踪期重播种可达性门控: 候选离当前位姿超该值不进假设池(31m 瞬移教训)
    double m_reseed_radius = 5.0;
    // 状态机连续帧计数：健康帧累计到 localized_patience -> LOCALIZED；
    // 不健康帧累计到 lost_patience -> LOST。LOCALIZED 不因单帧异常回到 INIT。
    // m_acq: 初始化阶段的锁定计数 (强/弱证据各自的连续帧数, 判据见 localization_health.h).
    AcquisitionState m_acq;
    int m_unhealthy_streak = 0;
    // 匹配位姿与融合输出持续分歧帧数 (创新过大但 ESKF 一直拒收 -> 判定定位不可信)
    int m_inconsistent_streak = 0;
    // 阈值来自 localization.monitor.*: 匹配位姿 vs 融合输出的平移/航向分歧超过它算一帧不一致,
    // 连续 lost_patience 帧即判 LOST (现场: GICP 每帧匹配到 ~10m 外, 但 ESKF 一直拒收)
    double m_consensus_trans_m = 1.0;
    double m_consensus_yaw_deg = 20.0;

    // lifelong: 用叠加层刷新全局重定位器。计数在跟踪线程 (每 refresh_frames 帧投递一个任务),
    // 刷新本身在地图更新线程 (要拿账本快照) —— m_last_overlay_size 只在地图更新线程上读写。
    int m_refresh_counter = 0;
    // 叠加层几何版本: 点数相同但内容替换/清空时也必须刷新重定位环境 (2026-12-25 问题 15)。
    uint64_t m_last_overlay_rev = 0;
    uint64_t m_last_target_rev = 0;        // 重定位器环境刷新也看匹配目标版本 (降格不改变点集版本)
    // 地图更新线程 -> 跟踪线程: 存储底座增量 (地图存储没有内部锁, 只能跟踪线程写)
    struct StoreBatch { CloudType::Ptr erase, insert; uint64_t target_rev = 0; };
    std::deque<StoreBatch> m_store_batches;
    void applyStoreBatches();
    std::mutex m_store_delta_mu;
    // volatility_mode = apply 时兜底分块与载图门隔离带 kVolatile 的点 (与维护器同一个开关)
    bool m_isolate_volatile = false;

    // 过桥(coasting)计数
    int m_coast_count = 0;
    // 注入位姿后的 Mahalanobis 门限放行帧数: reset 运动先验会丢掉
    // "3D 匹配 vs IMU 先验" 的固有 roll/pitch 偏置, 门限会每帧都拒且永远学不回来.
    int m_maha_bypass_frames = 0;
    // Escape 后强匹配渐进锚回帧数: 期间跳过 Mahalanobis/平移创新绝对门与融合 chi2,
    // 但仍走 ESKF 单帧修正上限, 把 "一次性跳 1~2m" 变成连续渐进收敛。
    int m_strong_anchor_frames = 0;

    // coast 重锚阈值: matcher 连续失败超过该帧数后, 匹配初值改用最后被接受
    // 的位姿(m_last_accepted)而不是跟着漂的先验, 给 ICP 一个干净起点
    int m_coast_reanchor_frames = 5;

    PlanarConstraint m_planar;   // 地面/平面约束 (第7层视觉约束, 可选)

    HypothesisManager m_hyp;     // 多假设跟踪 (aliasing)
    bool m_hyp_ambiguous_prev = false;   // 上一帧是否多假设 (只在进入时清一次会话图)
    int m_max_hypotheses = 4;
    double m_hyp_margin = 0.25;
    int m_hyp_stale = 10;
    int m_hyp_reseed_frames = 0; // 跟踪期: 连续未采纳 N 帧后重定位重播多假设 (0=关)
    int m_low_fit_frames = 0;

    FixedLagSmoother m_smoother; // 固定滞后平滑器 (L4)
    SmootherConfig m_smoother_cfg;

    // L19 绝对约束融合
    AbsoluteConfig m_abs_cfg;
    PoseStamped m_abs_pose;
    Eigen::Matrix<double, 6, 6> m_abs_cov = Eigen::Matrix<double, 6, 6>::Identity();
    double m_abs_time = -1.0;
    bool m_has_abs = false;
    // 本帧消费的绝对观测是否为 "强锚" (各方向可信, 位姿由它支撑; 见 localization_health.h).
    // 只在 onLidar 的跟踪线程里读写.
    bool m_abs_strong = false;
    // 本帧有电梯窗口内的 2D 辅助观测实际作用到位姿/估计器 (但不强): 已锁定时不计丢失 (E09),
    // 不能当锁定证据.
    bool m_abs_tracking = false;
    bool m_abs_trusted = true;
    double m_weak_abs_log_s = -1.0e9;        // 弱轴 2D 融合日志节流
    WeakAxisLongitudinalFilter m_weak_abs_filter;   // 长走廊纵向弱轴融合 (时序+运动一致性+限幅)

    // L8: 统一地图存储底座 (可选; 算法经 IMapStore 取数据)
    std::unique_ptr<IMapStore> m_store;
    std::string m_store_name = "none";   // none | pcd | voxel
    double m_store_leaf = 0.3;

    // s2m 残差接受判据的多帧一致性状态
    V3D m_corr_prev = V3D::Zero();
    bool m_corr_prev_valid = false;
    int m_consistent_cnt = 0;
    // 3D 匹配平移多帧一致性 (防沿廊两个局部解单帧交替)
    PlanarMatchConsensus m_match_consensus;
};

} // namespace rosiwit_slam
