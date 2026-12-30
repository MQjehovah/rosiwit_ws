// ============================================================================
// SlamAlgorithm —— 算法核心的唯一持有者 (计划 T4)
//
// 本类里的内容是从原 `rosiwit_slam_ros1_node.cpp` **原样搬出来**的:
//   核心 YAML 装载 -> SlamFactory::create -> init -> 输入订阅 -> 输出快照 -> 50Hz 泵
//
// 一个进程、一个核心实例、一个 ROS1 对外接口；**所有配置只来自一份 YAML**
// (不再读 legacy 的 slam_conf.json / sensor_config.json)。
// ============================================================================
#pragma once

#include <ros/ros.h>

#include <Eigen/Eigen>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>

#include <atomic>
#include <chrono>
#include <mutex>
#include <condition_variable>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "frame_utils.h"
#include "site_config.h"
#include "tracking_health.h"
#include "slam_core/i_slam_algorithm.h"
#include "slam_core/slam_base.h"
#include "slam_core/slam_types.h"
#include "slam_core/online_calibrator.h"
#include "slam_core/calibration_controller.h"

#include "rosiwit_common/channel.hpp"
#include "rosiwit_common/executor.hpp"
#include "rosiwit_common/periodic.hpp"
#include "rosiwit_common/snapshot.hpp"
#include "rosiwit_common/thread.hpp"


namespace rosiwit_slam_ros1 {

class SlamAlgorithm {
public:
    /// executor: 由组装根注入的通用执行器 (可为 nullptr——只做同步后台任务)。
    /// 约定: 本类不创建线程池, 只用注入的执行器; 自带的两条线程是
    ///       FrontEnd(帧序) 与 Tick(50Hz 发布), 属于"顺序执行器"。
    SlamAlgorithm(ros::NodeHandle& nh, ros::NodeHandle& pnh,
                  rosiwit_common::IExecutor* executor = nullptr);

    /// 启停 (由组装根控制): start() 起 FrontEnd+Tick 线程, shutdown() 逆序关停。
    void start();
    void shutdown();
    ~SlamAlgorithm();

    SlamAlgorithm(const SlamAlgorithm&) = delete;
    SlamAlgorithm& operator=(const SlamAlgorithm&) = delete;

    /// init 成功才为 true。为 false 时 core 可能为 nullptr, 调用方不应再建接口层。
    bool ok() const { return ok_; }
    rosiwit_slam::ISlamAlgorithm* algo() const { return algo_raw_; }
    /// 位姿融合诊断 (转发到核心; 用于 /slam/fusion_diag)
    std::string poseFusionDiagnostics() const {
        return algo_ ? algo_->poseFusionDiagnostics() : std::string();
    }
    /// 相对位姿观测透传 (下视VO): 只在 LOCALIZATION 模式由核心自行判定, 这里不做模式判断。
    void onRelative(const rosiwit_slam::PoseStamped& pose,
                    const Eigen::Matrix<double, 6, 6>& cov) {
        std::lock_guard<std::mutex> lk(core_mu_);
        if (algo_) algo_->onRelative(pose, cov);
    }
    /// 2D 激光高强回波点透传 (长走廊不标定强度 landmark)
    /// io 回调不能等 core_mu_ (跟踪帧可能整帧持锁), 先入小队列, 下一帧 lidar
    /// 处理前在 core_mu_ 内 flush 给核心, 避免扫描被拖旧/丢失.
    void onIntensityLandmarks(const std::vector<rosiwit_slam::IntensityLandmarkPoint>& pts,
                              double stamp) {
        if (pts.empty() || !(stamp == stamp) || stamp <= 0.0) return;
        IntLmScan scan;
        scan.stamp = stamp;
        scan.pts = pts;
        std::lock_guard<std::mutex> lk(lm2d_mu_);
        lm2d_q_.push_back(std::move(scan));
        while (lm2d_q_.size() > 16) lm2d_q_.pop_front();
    }
    rosiwit_slam::SlamBase* base() const { return base_; }

    const std::string& configPath() const { return config_path_; }

    /// 现场配置 (2026-12-06): 机器自带的覆盖文件叠在出厂默认上之后的情况 (供日志与调试状态话题用)。
    /// configPath() = 实际生效的文件 (有覆盖且落盘成功时是生成的那份, 否则就是出厂默认)。
    const SiteConfigReport& siteConfigReport() const { return site_report_; }
    const std::string& factoryConfigPath() const { return factory_config_path_; }
    const std::string& siteConfigLocation() const { return site_config_location_; }

    // ---- 帧名 / 话题名 ----
    const std::string& worldFrame() const { return cfg_.world_frame; }
    const std::string& bodyFrame() const { return cfg_.body_frame; }
    const std::string& imuTopic() const { return cfg_.imu_topic; }
    const std::string& lidarTopic() const { return cfg_.lidar_topic; }
    /// 位姿跳变序号 (单调递增). **单源**: applyInitPose(count_as_jump=true) 时 +1,
    /// 即切图 / /relocation 服务 / /initialpose; 内部 2D 小纠偏不计数。
    /// 消费端 (nav) 据此知道"计划里的位姿已经作废"。
    /// 取代接口层自己维护的 relocalize_count_。
    uint32_t poseJumpSeq() const { return pose_jump_seq_.load(); }

    // 这些原本来自 legacy JSON, 现在统一来自同一份 YAML
    double rtGridPublishHz() const { return cfg_.rt_grid_map_publish_hz; }
    /// 传感器输入队列的容量 (供 /slam/debug/state 报告积压上限)
    static constexpr size_t inputCapacity() { return kInputCapacity; }
    const std::string& slamInitType() const { return cfg_.slam_init_type; }
    bool debugPublish() const { return cfg_.debug_publish; }
    bool isDebug() const { return cfg_.is_debug; }
    bool useTf() const { return cfg_.use_tf; }

    /// 外部 VO 相对观测开关 (global.input.use_vo_odom / vo_odom_topic)。
    bool useVoOdom() const { return vo_odom_enabled_; }
    const std::string& voOdomTopic() const { return vo_odom_topic_; }
    /// 顶视鱼眼辅助 VO 独立开关 (global.input.use_fisheye_vo / fisheye_vo_topic)。
    bool useFisheyeVo() const { return fisheye_vo_enabled_; }
    const std::string& fisheyeVoOdomTopic() const { return fisheye_vo_topic_; }

    /// 可选输入是否启用 (由核心 YAML 决定); 订阅由 SlamRosNode 负责
    bool useVo() const { return vo_enabled_; }
    bool useAbsolute() const { return absolute_enabled_; }
    const std::string& voTopic() const { return cfg_.vo_topic; }
    const std::string& absoluteTopic() const { return cfg_.absolute_topic; }

    // ---- 输出/地图 快照 (线程安全) ----
    /// 有输出就拷到 out 返回 true。**不过滤** has_new_pose —— 调用方自己看
    /// (与重构前的 processCB 一致: 反复发布最后一份输出)。
    bool latestOutput(rosiwit_slam::SlamOutput& out) const;
    /// 丢掉最近一次核心输出快照 (切图时清掉上一张图的位姿，避免旧输出被重发)
    void clearLatestOutput();
    /// 跟踪线程最近一个 1 秒窗口的健康度 (供 /slam/debug/state)。还没结算过窗口时返回 false。
    bool trackingWindow(TrackingWindow& w, bool& overloaded) const;
    /// 注意: getGlobalMap() 是**无锁只读**(旧行为, 给诊断用);
    /// 结构操作/JIT 重建期间要读整图, 用 getCoreGlobalMap() (持结构锁)。
    bool getGlobalMap(rosiwit_slam::PointVec& out) const;
    /// 同上, 直接写进调用方复用的 CloudType (省整图中转拷贝)。
    bool getGlobalMap(rosiwit_slam::CloudType& out) const;
    bool getCoreGlobalMap(rosiwit_slam::PointVec& out);
    /// 实时栅格 (给实时 /map): 走核心 generateGridMap 路径 (逐帧观测 + 地面处理), 与存 pgm 同一条路径。
    /// 交出的是共享的不可变快照 (不拷贝整图)。**核心锁内只取句柄**, 等栅格线程 / 取快照都在锁外:
    /// 跟踪线程每个 IMU 都要那把锁, 以前整个过程都在锁里 (2026-12-05, 见 core_gateway.cpp)。
    bool getRealtimeGrid(double resolution, std::shared_ptr<const rosiwit_slam::GridInfo>& out);
    /// **唯一的初始位姿入口** (/initialpose 话题与 /switch_map、/relocation 服务都走这里)。
    /// 负责: ① insane 值归零(可选) ② z 归零(可选, 旧实现的 /switch_map 约定)
    ///       ③ 车身(base_link) -> 雷达 的安装变换换算 ④ setInitPose。
    /// zero_if_insane / force_z_zero 是旧实现里**两类调用方**的差异, 作为参数保留,
    /// 但换算逻辑只有这一份。
    ///
    /// count_as_jump: 是否把这次设位姿算成"对外位姿跳变"(poseJumpSeq +1)。
    ///   * true  —— 切图、/relocation 服务、/initialpose、手动重定位: 坐标系真的跳了,
    ///     消费端(nav)必须作废计划;
    ///   * false —— **内部小纠偏** (2D 平面约束把位姿拉回十几厘米): 位姿连续,
    ///     计划仍然有效, 不能算跳变, 否则 nav 会在窄通道里反复清计划/停车。
    void applyInitPose(const geometry_msgs::PoseWithCovarianceStamped& in,
                       bool zero_if_insane, bool force_z_zero = false,
                       bool count_as_jump = true);
    /// 按需触发一次全局重定位 (转发到核心的定位流水线)
    void requestRelocalization();
    /// 电梯状态 (应用层 lift_type=1): 2D 位姿期间同时锁 z/roll/pitch.
    void setElevatorActive(bool on) {
        if (algo_) algo_->setElevatorActive(on);
    }

    /// 高频位姿预测 (ESKF 传播到 t), 用于消除"等匹配结果"造成的输出滞后.
    bool getHighRatePose(double t, rosiwit_slam::PoseStamped& out);

    /// 地图自更新 overlay / 会话地图快照 (调试话题)
    bool getOverlayCloud(rosiwit_slam::PointVec& out);
    bool getSessionMapCloud(rosiwit_slam::PointVec& out);
    std::string motionQualityJson();
    std::string debugStatsJson();
    /// 统一工作图 (底图 0.3 + overlay, intensity=当前 w) 与 revision (调试话题限频重发)
    bool getWorkingMapCloud(rosiwit_slam::PointVec& out);
    /// 同上, 直接写进调用方复用的 CloudType。
    bool getWorkingMapCloud(rosiwit_slam::CloudType& out);
    /// 调试发布用轻量版 (x/y/z/intensity=w, 16 B/点)
    bool getWorkingMapCloudXI(pcl::PointCloud<pcl::PointXYZI>& out, float leaf = 0.3f);
    uint64_t workingMapRevision() const;

    // ==================== 核心结构操作 (线程安全入口) ====================
    // 为什么需要这一层: 接口层以前直接拿 algo() 裸指针调"会替换核心内部对象"的操作
    // (重建模块、装载定位地图、改流水线模式、导出/读整图), 而重建发生在 ROS 回调线程,
    // 装载发生在 disk_read lane —— 两条线程撞上就是 check-then-use / 悬垂指针。
    //
    // 锁序 (只有这一个方向, 违反就是死锁): core_excl_mu_ -> core_mu_
    //   core_mu_       : 输入热路径 (FE 的 onImu/onLidar/applyInitPose) 与指针读取
    //   core_excl_mu_  : 结构操作 (重建 / 装载地图 / 改模式 / 导出整图), 可能持续数秒
    //
    // generation: 每次 resetCore 成功 +1。装载地图这种"先解析 25s 再安装"的操作,
    // 必须拿解析前抓的 generation 来装, 期间被重建过就丢弃, 不能把旧图灌进新核心。

    uint64_t coreGeneration() const { return core_generation_.load(std::memory_order_acquire); }

    /// 装载定位地图 (替换核心的定位地图)。expect_generation 不匹配 -> 丢弃并返回 false。
    /// 会等 core_excl_mu_ (可能被同一时刻的重建/导出占住)。
    bool loadLocalizationMapData(const rosiwit_slam::MapData& data, uint64_t expect_generation);

    /// 改核心流水线模式。wait_ms=0 表示"拿不到就失败" (ROS 回调线程用, 不能挂住 spinner)。
    bool setCorePipelineMode(const std::string& mode, int wait_ms = 0);

    /// 取消正在进行的地图装配 (核心内部原子标志, 不加结构锁 —— 它就是为了打断装载)
    void cancelCoreMapLoad();

    /// 导出整图 / 读实时栅格 / 存栅格 / 换栅格生成器: 都会碰核心内部对象,
    /// 统一走 core_excl_mu_, 避免与 resetCore 竞争。
    bool exportCoreMapData(rosiwit_slam::MapData& out);
    bool getCoreGridMap(double resolution, rosiwit_slam::GridInfo& out);
    bool saveCoreGridMap(const std::string& pgm, const std::string& yaml, double resolution);
    bool setCoreGridMapGenerator(const std::string& name);
    /// 从磁盘装载地图 (PCD/xzmap), /update_map_operation 用
    bool loadCoreMap(const std::string& path);
    /// 多会话地图融合 (会重建栅格, 秒级)
    bool appendCoreMap(const std::string& path);

    // ---- 扩展建图 (App update_map_operation, 对齐厂商 expandMap) ----
    /// 以旧图为先验开一轮建图会话: 重建核心模块 + 记住旧图/初始位姿 (App 给的是
    /// base_footprint 位姿, 这里换算成核心 body), 核心切到 mapping。prior_grid 可为空。
    bool beginExtendMap(const rosiwit_slam::MapData& prior,
                        const rosiwit_slam::GridInfo& prior_grid,
                        const geometry_msgs::PoseWithCovarianceStamped& app_pose);
    /// 保存前把会话结果与旧图合并 (核心地图被替换成合并图)。幂等。
    bool finalizeExtendMap(rosiwit_slam::MapMergeStats& out);
    /// 当前核心是否处于扩展建图会话中。
    bool isExtending() const;
    /// 本轮建图会话是否已发散 (前端状态物理上不可能)。发散的扩展会话不会被并入旧图。
    bool isMappingDiverged(std::string* why = nullptr) const;
    /// 建图结束、存图之前: 批量回环精化 (全部关键帧两两匹配 + 鲁棒位姿图 + 最后一次优化,
    /// 地图按精化后的位姿重建; 见 batch_loop_refine.h)。耗时几分钟到十几分钟 (大图)。
    /// 只拿结构锁 (与 reset/装图互斥), 不拿热路径锁 core_mu_: 精化只碰回环库/后端/地图管理器
    /// 各自的锁, 与后端线程同类. 每轮建图只做一次; 回环模块不支持时返回 false, 什么也不发生.
    bool refineLoopsBeforeSave();
    /// 飞行记录仪手动落盘; 返回文件路径(空=无数据) —— /slam/dump_recorder 服务用
    std::string dumpFlightRecorder(const std::string& reason);
    bool getGridInfo(rosiwit_slam::GridInfo& out) const;
    bool getPoseCov(rosiwit_slam::PoseStamped& out, Eigen::Matrix<double, 6, 6>& cov) const;
    /// 定位匹配度 [0,1] (旧接口 slam/info.matching_degree); 非定位/未支持时为 0
    double getMatchingDegree() const;
    /// 运动先验的等效不确定度 (米/弧度); false = 未提供
    bool priorUncertainty(double& xy_sigma, double& yaw_sigma) const;
    /// 丢掉核心的建图状态并重建 (= 旧实现的"删掉建图实例再 new"), 用于进建图模式前清干净。
    bool resetCore();
    std::string pipelineMode() const;
    /// 核心定位健康状态（唯一权威），ROS 层只做协议映射。
    rosiwit_slam::ILocalization::Status localizationStatus() const;
    /// 在线时间偏移估计（只读；由上层决定是否写回配置）。
    rosiwit_slam::TimeCalibrationResult onlineTimeCalibration() const;
    /// 在线 yaw 外参估计（IMU 朝向 vs LIO 朝向；只读）。
    rosiwit_slam::YawCalibrationResult onlineYawCalibration() const;
    /// 闭环标定: 过门限/稳定窗口后应用时间偏移；异常回滚。
    rosiwit_slam::CalibrationDecision updateCalibration();

    // ---- 输入侧钩子 ----
    // 注: 原来的 50Hz tick/pub 两条 PeriodicThread 已删除 —— 发布改由 ROS 定时器
    // (io 线程, 20ms) 与线程池任务各自完成, 引擎不再负责"泵"。
    /// 摘掉输入侧钩子 (input_seen)。同样必须在接口层析构时调用。
    void clearInputHooks();    /// 每次核心产出时调用。**在核心自己的线程上执行**, 跨线程用要自己同步。
    void setOutputHook(std::function<void(const rosiwit_slam::SlamOutput&)> hook);
    /// [T6] 每收到一帧输入就调用 (`is_lidar=true` 表示雷达帧)。
    /// 旧接口用它复刻 legacy 的 `get_imu_data_`/`get_laser_data_` 门控 (legacy.cpp:351)。
    void setInputSeenHook(std::function<void(bool is_lidar)> hook);
    // ---- 输入 (公开给测试/其它接口复用) ----
    // ---- 输入入口: 由 SlamRosNode 订阅后转发 (本类不再自己 subscribe) ----
    // 只做入队: 真正的处理在 FrontEnd 线程 (frontendLoop -> processImu/processLidar),
    // 这样 ROS spinner 上不再做 PCL 转换与核心计算。
    void onImuMsg(const sensor_msgs::Imu::ConstPtr& msg);
    void onLidarMsg(const sensor_msgs::PointCloud2::ConstPtr& msg);
    void onOdomMsg(const nav_msgs::Odometry::ConstPtr& msg);
    void onInitialPoseMsg(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg);
    /// 丢掉输入队列里积压的帧 (重建核心/进建图前): 积压的旧 IMU 会让新前端
    /// 一启动就吃一整段历史, IMU 积分直接发散 (实机 2026-12-01)。
    void discardPendingInput();
    void onVoMsg(const nav_msgs::Odometry::ConstPtr& msg);
    void onAbsoluteMsg(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg);
    /// 不可信绝对观测 (2D AMCL 直接注入): 普通区域被门控忽略, 只在走廊弱轴/电梯模式生效.
    void onAbsoluteUntrustedMsg(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg);
    /// 电梯流程相位 (ElevatorHandoverPhase 整数值; 0 = 不在电梯流程): 交接由核心确认, ROS 侧据此决定 2D 是否继续提供.
    int elevatorPhase() const {
        std::lock_guard<std::mutex> core_lk(core_mu_);
        return algo_raw_ ? algo_raw_->elevatorPhase() : 0;
    }
    /// 电梯交接 / 绝对观测诊断计数 (接收/门控/实际作用/丢弃).
    rosiwit_slam::ElevatorDiag elevatorDiag() const {
        std::lock_guard<std::mutex> core_lk(core_mu_);
        return algo_raw_ ? algo_raw_->elevatorDiag() : rosiwit_slam::ElevatorDiag{};
    }

    /// 把任务投到注入的执行器 (lane 由使用方声明, 例如 "disk_read").
    /// 返回 false = 被拒绝 (池满/已关停/无执行器)。
    bool runOnLane(const std::string& lane, std::string name,
                   std::function<void(rosiwit_common::CancelToken)> job);
    /// 同上, 但带完成回调。**done 一定被调用一次** —— 执行完 / 被取消 / 被丢队列
    /// 都会回调, 所以"在途计数"必须挂在这里, 不能写在任务体里 (I4)。
    bool runOnLaneWithDone(const std::string& lane, std::string name,
                           std::function<void(rosiwit_common::CancelToken)> job,
                           std::function<void(bool ok)> done);

    rosiwit_common::IExecutor* executor() const { return executor_; }

    /// 投到 lane 并**等待完成** (给"服务必须同步返回结果"的重活用):
    /// 存图/载图/导出整图。返回 true = 任务执行完成且 job 内部成功。
    /// 只在 ROS 服务回调里用; 位姿/TF 发布在 tick 线程, 等待期间照常。
    /// 超时返回 false (任务可能仍在跑, 结果被丢弃)。
    bool runOnLaneAndWait(const std::string& lane, std::string name,
                          std::function<void(rosiwit_common::CancelToken)> job,
                          int timeout_ms = 180000);

private:
    // ---- 配置装配的三个入口 (实现在 config_bridge.cpp) ----
    void initCalibrationConfig();
    void loadInputConfig(bool & vo_enabled, bool & odom_enabled, bool & absolute_enabled);
    /// legacy JSON/YAML -> 输入话题/自过滤 -> 外参推导 -> 给核心写 override YAML
    void prepareCoreConfig();

    struct Cfg {
        std::string imu_topic = "/imu";
        std::string lidar_topic = "/velodyne_points";
        std::string body_frame = "base_link";
        std::string world_frame = "odom";
        // 可选输入话题 (与核心 YAML 的 odom_topic / absolute_topic / vision.vo_topic 对应)
        std::string odom_topic = "/odom";
        std::string vo_topic = "/visual_odometry";
        std::string absolute_topic = "/absolute_pose";
        float scan_period_ms = 100.0f;
        int lidar_filter_num = 3;
        double lidar_min_range = 0.5, lidar_max_range = 100.0;
        // 陀螺尖峰过滤: 任一轴 |gyro| 超过此值(rad/s)的 IMU 样本整包丢弃。
        // 万集 722 内置 IMU 实测间歇性吐 ±8~10 rad/s 尖峰 (静止机器物理不可能),
        // 会积分进航向造成幻影旋转/去畸变涂抹。<=0 关闭。
        double gyro_spike_max = 5.0;
        // 加速度合理性窗口 (m/s², 会先按 acc_scale 换算): 同一颗 IMU 还会吐 2~3g 尖峰
        // 甚至瞬时掉零。这种样本进 EKF 会把速度/零偏顶到 200 m/s² 量级, 位姿直接飞
        // (实机 2026-12-01 建图模式发散: v=1e4 m/s, z=289 km)。窗口外整包丢弃,
        // 空洞由 SlamBase 对 >30ms 的间隙做线性插值。与 ROS2 vanjee722.yaml 同口径。
        double imu_acc_min = 5.0;
        double imu_acc_max = 20.0;
        double acc_scale = 1.0;   // IMU 加速度单位换算 (g 单位 IMU 填 9.81)
        // 机身自过滤: 在 base_link 下按包围盒删除机体自身回波.
        // ---- 以下原本在 legacy JSON, 现在只从 YAML 读 ----
        double rt_grid_map_publish_hz = 1.0;    // mapping.rt_grid_map_publish_hz
        std::string slam_init_type = "idle";    // global.startup_mode (mapping|localization|idle)
        bool debug_publish = false;             // global.debug_publish
        bool is_debug = false;                  // global.is_debug
        bool use_tf = true;                     // frames.use_tf
        bool self_filter_enabled = false;
        double self_x_min = -0.45, self_x_max = 0.75;
        double self_y_min = -0.55, self_y_max = 0.55;
        double self_z_min = 0.05, self_z_max = 1.40;
    };

    static double getSec(const ros::Time& t) { return t.toSec(); }

    /// App/服务下发的初始位姿 (base_footprint) -> 核心 body(雷达/IMU) 位姿。
    /// applyInitPose 与 beginExtendMap 共用这一份换算 (insane 归零/缺省位姿/z 归零
    /// 与 base_footprint -> lidar 安装变换)。
    bool toCoreBodyPose(const geometry_msgs::PoseWithCovarianceStamped& in,
                        bool zero_if_insane, bool force_z_zero,
                        rosiwit_slam::PoseStamped& out);

    /// 与重构前逐字一致: 抽稀 + 去 NaN + 距离裁剪
    /// scan_period_ms > 0 且点云没有逐点 timestamp 字段时, 按方位角推导逐点时间 (去畸变用)
    static rosiwit_slam::CloudType::Ptr ros2Pcl(const sensor_msgs::PointCloud2::ConstPtr& msg,
                                               int filter_num, double min_r, double max_r,
                                               double scan_period_ms = 0.0);
    /// 真正干活的那一半 (调用方必须已持 mount_mu_)
    bool computeBaseFramesLocked(bool blocking);
    /// 删除 base_link 机身盒内的点 (输入点云仍为雷达系, 用 base_lidar 变换).
    void applySelfFilter(rosiwit_slam::CloudType::Ptr& cloud);
    /// 这个 base_link 坐标在不在本机机身盒里 (自车过滤与光束表共用同一判据).
    bool inSelfBox(const Eigen::Vector3d& q_base) const;
    /// 写图用的光束表 (2026-12-27): 在抽稀和过滤之前, 从整帧消息里取每束光的最近回波。
    /// 最近回波会被量程或自车过滤删掉的束标成作废 (不让后面的远点顶替成首回波)。
    std::shared_ptr<const rosiwit_slam::BeamTable> buildBeams(const sensor_msgs::PointCloud2::ConstPtr& msg) const;

    void processVoLocked(const nav_msgs::Odometry::ConstPtr& msg);
    void processAbsoluteLocked(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg, bool trusted);
    void onOutput(const rosiwit_slam::SlamOutput& out);
    /// 真正的帧处理 (只在跟踪线程 frontendLoop 上跑; **调用方已持 core_mu_**)
    void processImuLocked(const sensor_msgs::Imu::ConstPtr& msg);
    unsigned long gyro_spike_dropped_ = 0;   // 陀螺尖峰丢弃计数
    unsigned long imu_acc_dropped_ = 0;      // 加速度异常 (尖峰/掉零) 丢弃计数
    void processLidarLocked(const sensor_msgs::PointCloud2::ConstPtr& msg);
    void flushIntensityLandmarksLocked();
    void processOdomLocked(const nav_msgs::Odometry::ConstPtr& msg);
    /// 跟踪线程: 唯一消费帧的线程 (激光-惯性里程计在这里跑)。整机过载时它必须排在后台线程前面。
    void frontendLoop(rosiwit_common::CancelToken token);

    // 传感器输入队列: ROS 回调只入队, 重处理在独立线程串行执行。
    // 这样 Lidar 的 PCL 转换和核心 onLidar 不再阻塞 spinner/timer。
    enum class InputKind { IMU, LIDAR, ODOM, VO, ABSOLUTE };
    struct InputItem {
        InputKind kind;
        sensor_msgs::Imu::ConstPtr imu;
        sensor_msgs::PointCloud2::ConstPtr lidar;
        nav_msgs::Odometry::ConstPtr odom;
        uint64_t generation = 0;   // 入队时的核心地图代次; 切图后旧代次帧在消费端丢弃
        nav_msgs::Odometry::ConstPtr vo;
        geometry_msgs::PoseWithCovarianceStamped::ConstPtr absolute;
        bool trusted = true;
    };
    // 有界输入队列: 满时丢最旧 (过期帧对定位/建图没用), 计数在 Channel 里。
    static constexpr size_t kInputCapacity = 512;
    void enqueueInput(InputItem item);
    void logInputStats();

    ros::NodeHandle nh_, pnh_;
    Cfg cfg_;

    std::string config_path_;
    // 现场配置: 出厂默认的路径 / 参数 ~site_config (文件或目录) / 叠加结果 (见 engine/site_config.h)
    std::string factory_config_path_;
    std::string site_config_location_;
    SiteConfigReport site_report_;
    /// 确定出厂默认并把现场配置叠上去, 结果写进 config_path_。在 loadInputConfig() 最前面调用。
    void applySiteConfig();
    // 安装外参 (来源 URDF/TF/启动参数): 启动时解析一次, 建核心/重建核心后统一注入.
    // 禁止任何转换假设"雷达正装" —— 偏航轴 up_body 也由它推导 (slam_types.h: imuYawRate).
    Eigen::Matrix3d mount_r_bl_ = Eigen::Matrix3d::Identity();
    Eigen::Matrix3d mount_r_il_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d mount_t_il_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d mount_t_bl_ = Eigen::Vector3d::Zero();  // 杆臂: 原地自转轨道项
    bool mount_valid_ = false;
    void applyMountToCore();
    std::unique_ptr<rosiwit_slam::ISlamAlgorithm> algo_;
    rosiwit_slam::ISlamAlgorithm* algo_raw_ = nullptr;
    rosiwit_slam::SlamBase* base_ = nullptr;
    bool ok_ = false;
    bool online_calib_enabled_ = true;
    std::atomic<uint32_t> pose_jump_seq_{0};
    bool vo_enabled_ = false;
    bool vo_odom_enabled_ = false;
    std::string vo_odom_topic_ = "/slam/vo_odom";
    bool fisheye_vo_enabled_ = false;
    std::string fisheye_vo_topic_ = "/slam/fisheye_vo_odom";
    bool absolute_enabled_ = false;
    mutable std::mutex calib_mutex_;
    rosiwit_slam::OnlineTimeCalibrator online_time_calib_;
    rosiwit_slam::YawExtrinsicCalibrator yaw_calib_;
    rosiwit_slam::CalibrationController calib_controller_;
    std::atomic<double> imu_time_offset_{0.0};
    double last_imu_yaw_ = 0.0;
    double last_imu_stamp_ = -1.0;
    bool have_imu_yaw_ = false;

    rosiwit_common::IExecutor* executor_ = nullptr;

    mutable std::mutex core_mu_;         // 输入热路径 + 指针读取 (与 FE 串行)
    struct IntLmScan {
        double stamp = -1.0;
        std::vector<rosiwit_slam::IntensityLandmarkPoint> pts;
    };
    std::mutex lm2d_mu_;
    std::deque<IntLmScan> lm2d_q_;
    std::timed_mutex core_excl_mu_;      // 结构操作 (重建/装载/改模式/导出), 可等有超时
    std::atomic<uint64_t> core_generation_{0};   // 每次 resetCore 成功 +1
    // io 线程状态查询的非阻塞缓存 (2026-12-29): 存图/扩展建图/重建等结构操作会长时间持
    // core_mu_ (秒级~十几秒), 若心跳/发布线程也去排队等锁, TF/位姿/slam_info 会整段停发.
    // 这些查询 try_lock 失败时回退最近一次成功读到的值; 锁内只做 O(1) 状态读取, 不缓存重数据.
    mutable std::atomic<int> cached_pipeline_mode_{0};   // 0 idle/unknown, 1 mapping, 2 localization
    mutable std::atomic<int> cached_loc_status_{2};      // ILocalization::Status: 0 INIT, 1 LOCALIZED, 2 LOST (保守初值)
    mutable std::atomic<double> cached_matching_degree_{0.0};
    mutable std::mutex debug_json_mu_;
    mutable std::string cached_debug_json_;
    rosiwit_common::Channel<InputItem> input_{kInputCapacity,
      rosiwit_common::OverflowPolicy::kDropOldest};
    std::unique_ptr<rosiwit_common::Thread> frontend_;
    std::atomic<uint64_t> input_imu_in_{0};
    std::atomic<uint64_t> input_lidar_in_{0};
    std::atomic<uint64_t> input_imu_done_{0};
    std::atomic<uint64_t> input_lidar_done_{0};

    // 跟踪线程健康度 (2026-12-05): 一秒窗口的 丢帧/积压/等锁/处理/CPU, 打爆了打 WARN。
    // 只在跟踪线程 (frontendLoop -> logInputStats) 里读写。
    TrackingMeter fe_meter_;
    rosiwit_common::ChannelStats fe_prev_stats_;
    uint64_t fe_prev_imu_in_ = 0;
    uint64_t fe_prev_lidar_in_ = 0;
    bool fe_overloaded_ = false;
    std::chrono::steady_clock::time_point fe_last_log_{};
    std::chrono::steady_clock::time_point fe_last_alarm_{};
    // 最近一个窗口的快照 (跟踪线程写, 调试状态的发布线程读)
    mutable std::mutex fe_win_mu_;
    TrackingWindow fe_last_window_;
    bool fe_last_overloaded_ = false;
    bool fe_have_window_ = false;

    mutable std::mutex out_mutex_;
    rosiwit_slam::SlamOutput latest_;
    bool have_output_ = false;

    std::function<void(const rosiwit_slam::SlamOutput&)> output_hook_;
    std::function<void(bool)> input_seen_hook_;


    // legacy profile: 优先从 TF 推导 r_il/t_il (雷达-IMU 外参), 而不是写死在配置里
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    /// 推导 T_(imu <- lidar). 顺序: ① 两帧同名 -> 恒等; ② TF 里查得到 -> 用 TF;
    /// ③ 都没有 -> 回落到核心 YAML 里的值。source 说明用了哪一种。
    bool computeXz3dExtrinsic(Eigen::Matrix3d& R, Eigen::Vector3d& t, std::string& source);

public:
    /// base_link <- 核心 body(IMU) 与 base_link <- lidar 的安装变换.
    /// 行业标准: 算法估计 IMU body; ROS1 接口层负责 base_link 的输入/输出换算.
    /// blocking=true: 启动路径最多等 ~3s; false: 周期回调只试一次(2s 节流).
    bool computeBaseFrames(bool blocking = false);
    /// base_link <- imu / base_link <- lidar 的外参**快照**。
    /// 快照由 computeBaseFrames() 解析完成后发布, 读侧无锁 (tick/FE/服务线程都可能读)。
    RigidTransform baseImu() const {
        const auto p = base_imu_slot_.load();
        return p ? *p : RigidTransform();
    }
    RigidTransform baseLidar() const {
        const auto p = base_lidar_slot_.load();
        return p ? *p : RigidTransform();
    }
    // 初值、位姿话题和 TF 共用注入核心时的同一组安装外参。
    RigidTransform baseFootprintBody() {
        RigidTransform bf;
        if (mount_valid_) {
            bf.set(mount_r_bl_, mount_t_bl_);
        } else {
            // 启动时缺少 TF 时只读已到达的快照，不在发布线程阻塞查询。
            if (!computeBaseFrames(false)) return {};
            bf = baseLidar();
            if (mount_base_frame_ == "base_link") bf.t.z() += 0.07;
        }
        return bodyMount(bf, mount_r_il_, mount_t_il_);
    }
    /// T_base_footprint <- lidar，用于启动时解析传感器高度和安装外参。
    /// 由 TF(base_footprint <- lidar) 求得并缓存; 与 baseLidar() 只差那 7cm。
    RigidTransform baseFootprintLidar();
    /// baseFootprintLidar() 上一次的结果是不是 "base_link <- lidar + 0.07" 的回退估算 (TF 里没有 footprint 帧)。
    /// 回退值里那 7cm 是写死的, 不是 TF: 可以沿用它换算位姿 (输入/输出互逆, 自洽), 但不能当离地高度 ——
    /// 建图的 sensor_height 只来自真正的 TF 或配置 (2026-12-10)。
    bool baseFootprintLidarIsFallback() const { return fp_lidar_valid_ && fp_lidar_is_fallback_; }
    bool hasBaseImu() const { return base_imu_slot_.has_value(); }
    /// 把 odom/VO 的 child frame 换到核心 IMU body; 静态外参查询一次后缓存.
    bool imuFromChild(const std::string& child_frame, RigidTransform& out);

private:
    // 解析结果只通过快照槽对外提供; 解析过程本身由 mount_mu_ 串行
    rosiwit_common::SnapshotSlot<RigidTransform> base_imu_slot_;    // T_base_link_imu
    // 缓存 T_base_footprint <- lidar (车底 -> 雷达), 输入初值/输出位姿共用.
    RigidTransform fp_lidar_;
    bool fp_lidar_valid_ = false;
    bool fp_lidar_is_fallback_ = false;   // true = 来自 "base_link <- lidar + 0.07" 的回退估算, 不是 footprint 的 TF
    rosiwit_common::SnapshotSlot<RigidTransform> base_lidar_slot_;  // T_base_link_lidar
    std::timed_mutex mount_mu_;            // 保护 tf_buffer_/tf_listener_/mount_*_frame/child_to_imu_
    mutable std::mutex child_mu_;          // child_to_imu_ 缓存
    std::map<std::string, RigidTransform> child_to_imu_;   // T_imu_child
    std::map<std::string, ros::Time> child_fail_try_;      // 查不到的时刻 (2s 负缓存, 避免 50Hz 等 TF)
    ros::Time mount_last_try_;     // 上次尝试查询安装变换的时刻 (2s 节流)
    std::string mount_lidar_frame_ = "lidar";
    std::string mount_imu_frame_ = "lidar";
    std::string mount_base_frame_ = "base_link";
};

} // namespace rosiwit_slam_ros1
