// ============================================================================
// 旧 xz_3d_slam 接口的**发布侧** (计划 T5 / 设计文档 §5.2/§5.3)
//
// 只做"旧接口对外长什么样", 算法全部由 SlamAlgorithm 里的核心提供。
// 14 个话题的注册与发布条件逐条照抄 legacy.cpp:273-300 (initPub) 与
// 333-1110 (startPub / publishCurrScan / publishMappingPath / publishPointMap /
// publishRealtimeGridMap) 与 1112-1211 (publishCurrPose) 与 1823-1897
// (publishLocationInfo)。行号以 E:\workspace_slam\3d_slam 那份为准。
//
// 发布侧 / 订阅侧(T6) / 告警码(T7) / 服务(T8) / TF(T9) / 丢失上报(T11) 均已实现;
// 全部算法由 SlamAlgorithm 里的核心提供, 本类只负责复刻旧接口的对外形状与状态粘合。
// ============================================================================
#pragma once

#include <ros/ros.h>
#include <ros/callback_queue.h>

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/String.h>
#include <std_srvs/Empty.h>
#include <std_srvs/Trigger.h>
#include <visualization_msgs/MarkerArray.h>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <map>
#include <mutex>
#include <thread>
#include <string>
#include <vector>

#include <geometry_msgs/PoseArray.h>

#include "aux_jobs.h"
#include "debug_state.h"
#include "control_loop.h"
#include "slam_core/slam_types.h"
#include "localization/planar_scan_matcher.hpp"
#include "localization/amcl/amcl_localizer.h"
#include "algorithms/localization/ndt2d/ndt2d_localizer.h"
#include "algorithms/localization/elevator_2d_gate.h"
#include "algorithms/localization/elevator_handover.h"
#include "algorithms/localization/timed_odom_history.h"
#include "xzrobot_ros_dependency/CommonBoolService.h"
#include "xzrobot_ros_dependency/CommonIntRequestService.h"
#include "xzrobot_ros_dependency/Relocation.h"
#include "xzrobot_ros_dependency/SlamInfo.h"
#include "xzrobot_ros_dependency/SlamModeSwitchService.h"
#include "xzrobot_ros_dependency/StopMapOperation.h"
#include "xzrobot_ros_dependency/SwitchMap.h"
#include "xzrobot_ros_dependency/TagDetect.h"
#include "xzrobot_ros_dependency/UpdateMap.h"

#include <std_srvs/Empty.h>

#include <geometry_msgs/TransformStamped.h>
#include <memory>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include "lost_monitor.h"  // OdomConsistencyMonitor (LostMonitor 本身已不参与状态判定)
#include "realtime_grid.h"
#include "slam_algorithm.h"

namespace rosiwit_slam_ros1 {

/// 旧 `enum SLAMMODE { FREE, MAPPING, LOCALIZATION, UNKNOWN }`
/// (xz_slam_ros1_interface.h:92-97) —— **顺序照抄**, 旧实现有按整数比较的习惯。
enum class SlamMode { FREE, MAPPING, LOCALIZATION, UNKNOWN };

/// 旧实现的 xzSlamPose3D 里我们真正用到的那几项
struct Xz3dPose {
    double x = 0.0, y = 0.0, z = 0.0, yaw = 0.0;
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
};

class Ros1SlamInterface {
public:
    Ros1SlamInterface(ros::NodeHandle& nh, ros::NodeHandle& pnh, SlamAlgorithm& engine);
    ~Ros1SlamInterface();

    // ---- [T6] 订阅侧往这里喂数据 ----
    /// [T6] 记录"收到过 IMU / 激光" —— 旧实现建图分支要求两者都为真才发布 (legacy.cpp:351)
    void setInputSeen(bool imu, bool laser);

    // ---- [T8] 服务侧改模式 ----
    /// 旧实现改模式就是给 slam_mode_ 赋值, 然后靠 localiza_ptr_/mapping_ptr_ 是否为空决定行为。
    /// 我们只有**一个核心**, 所以这里同时把模式同步给核心 (FREE -> "idle")。
    /// 切换模式: 核心接受后才更新本层 slam_mode_ (核心是唯一权威).
    /// wait_ms > 0 时允许有界等待结构锁; 返回 false 表示核心没切过去.
    bool setModeFromConfig(SlamMode m, int wait_ms = 0);
    SlamMode slamMode() const { return slam_mode_; }
    /// 服务专用回调队列 (main.cpp 里单独起一个 AsyncSpinner 消费)
    ros::CallbackQueue* serviceQueue() { return &srv_queue_; }
    /// /initialpose 入口 (由 SlamRosNode 订阅): 先用 AMCL 似然校验, 明显错误的初始位姿不覆盖核心.
    void onInitialPoseMsg(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg);

    // ---- 发布侧 latch 的跨线程复位 (单一写者) ----
    // 切图/切模式/重定位发生在服务线程, 但 last_* / odom_mon_ / 状态位是
    // slam_pub 线程 50Hz 在用的。服务线程只置位掩码, 真正的复位由发布线程
    // 在自己的循环里做 —— 这样这些字段永远只有一个写者, 不会撕裂读。
    static constexpr uint32_t kPubResetPoseLatch    = 1u << 0;  // curr_pose_valid_ + 位姿/高频戳
    static constexpr uint32_t kPubResetLocStatus    = 1u << 1;  // last_core_loc_status_ + core_ever_localized_
    static constexpr uint32_t kPubResetOdomMon      = 1u << 2;  // odom_mon_ + odom_mon_wrong_prev_
    static constexpr uint32_t kPubResetPath         = 1u << 3;  // mapping_path_msg_ + 轨迹节流
    static constexpr uint32_t kPubResetPlanar       = 1u << 4;  // planar_field_/pending/ever_locked
    static constexpr uint32_t kPubResetInfoThrottle = 1u << 5;  // last_location_info_pub_
    static constexpr uint32_t kPubResetDebugFlags   = 1u << 6;  // debug_map_published_

    void requestPublishReset(uint32_t mask) { pub_reset_mask_.fetch_or(mask); }
    /// 只在 slam_pub 线程调用 (publishCurrPose 开头)
    void applyPublishResetIfRequested();

    // ---- [T8/T11] 地图与定位 latch ----
    /// 换图/进入定位/重定位时调 (旧实现: relocating_ = true)
    void resetLocalizationLatch();
    /// 旧 `curr_map_name_` (slam/info 的 map_name), 初值空串 (legacy.cpp:93)
    void setMapName(const std::string& name) {
        std::lock_guard<std::mutex> lk(map_name_mu_);
        curr_map_name_ = name;
    }

    /// [T8] /switch_map 里读完 `<map_base>.pgm/.yaml` 后调
    /// (对应旧实现 LocalizationSetGridMap, legacy.cpp:373-455)。
    /// 值先攒着, 等下一次 publishPointMap 时一次性发出并清标志 (legacy.cpp:926-946)。

    // ---- [T11] 告警码注入 ----
    /// 把码加进待报列表 (去重后由告警定时器统一发)。T11 用它上报 20003504(pose lost)。
    /// 核心**不暴露**任何告警码通道 (已确认 include/ 下没有 WarningCode 相关接口),
    /// 旧系统那个 20003504 是定位模块自己 push 出来的 (nano_gicp_localization.cpp:9403),
    /// 所以在我们这里只能由 LostMonitor 补报 —— 是"补上", 不是重复。
    void addWarningCode(int code);

    // ---- [T8] 告警抑制窗口 ----
    /// 复刻旧的 `warning_code_start_task_`: 初值 false, **只在 start_task 之后**置 true,
    /// 之后 100 个 tick 不发告警 (legacy.cpp:184 与 459-468)。启动时**不**抑制。
    void setWarningSuppression(bool on);

    // ---- [T7] 3 个 service client (外部服务不在时只 WARN, 不崩) ----
    /// get_charging_point; 失败时 charging_pile_json 为空串
    bool callTagDetect(std::string& charging_pile_json);
    /// set_detect_mode; 0.5s 超时 + 100ms 重试
    bool callSetDetectMode(int mode);
    /// switch_map_pro; 1.0s 超时
    bool callSwitchMapPro(xzrobot_ros_dependency::SwitchMap::Request& req);
    /// 旧的 "重定位进行中" 标志 (legacy.cpp:1843-1853 由 isRelocalization() 驱动)
    bool relocating() const { return relocating_; }

public:
    /// 接口层析构前主动停掉后台线程: 实时栅格的 worker 会回调进本对象,
    /// 必须比发布者/成员更早停, 否则就是 use-after-free。
    void stopBackgroundWork() { realtime_grid_.stop(); }

private:
    void initPub();        // legacy.cpp:273-300
    void initTimerPub();   // legacy.cpp:247-271
    void initSub();        // legacy.cpp:193-215 (只补引擎没覆盖的那几个)
    void initClients();    // legacy.cpp:243-244 + /switch_map_pro
    void initServer();     // legacy.cpp:229-245 (8 个 service server)

    // 定时器回调
    void timerPublishLocalCloudAndSubmap(const ros::TimerEvent&);  // 0.1s -> startPub()
    void timerPublishRealtimeGridMap(const ros::TimerEvent&);      // 1/rt_hz, 仅 MAPPING
    /// 20ms 心跳: 位姿 / TF / slam/info / 告警码 (都是小消息, 跑在 io 线程)
    void timerHeartbeat(const ros::TimerEvent&);

    // ---- 大消息: 构造 + 发布都在线程池 (见 publish_jobs.cpp) ----
    void startPub();                 // 0.1s 定时器 -> 投递, 不再直接转换
    void scheduleScanJob();
    void scheduleGridJob();
    void scheduleGlobalMapJob();
    void scheduleOverlayMapJob();
    void schedulePlanarJob();
    void scheduleAmclJob();
    // 池任务体: 构造并就地 publish
    void buildScanMessages();
    void buildGridMessage();
    void buildGlobalMapMessage();
    void buildOverlayMapMessage();   // 统一工作图 (当前 w) -> /slam/debug/overlay_map
    /// 析构前等在途池任务收尾 (任务体捕获 this)
    void waitForAuxJobs();
    void publishCurrPose();          // 位姿发布总入口 (只做模式分派/顺序)
    /// 定位分支的发布结果：需要丢弃整个 tick / 本 tick 不发 slam/info / 正常发
    enum class PoseTickResult { DropTick, NoInfo, Info };
    PoseTickResult publishLocalizationPose(const rosiwit_slam::SlamOutput& out, bool have_out);
    void publishMappingPose(const rosiwit_slam::SlamOutput& out, bool have_out);
    void publishSlamInfoThrottled();
    /// 发布当前地图路径 (map.yaml/map.pcd/目录均可), 供反光贴节点按地图加载标定.
    /// 换图开始时发空串, 让旧图反光贴立即失效.
    void publishCurrentMapDir(const std::string& dir);
    void publishCoreStatusIfChanged();
    void publishHighRateLocalizationPose(bool info_published);
    void publishLocationInfo();      // legacy.cpp:1823-1897
    /// LocalizationServer 对外契约: /localization/state (位姿+协方差+健康等级).
    /// C2b: 2D 激光约束. 只在 DEGRADED/LOST 且曾定位成功过时介入,
    /// 连续两次匹配一致才纠偏 (防止单帧误匹配把位姿拉飞).
    void planarConstraintStep();
    /// 2D 激光 AMCL (仓库自实现): /scan 对静态栅格的粒子滤波, 位姿经核心绝对约束通路进入流水线.
    /// 电梯期间 3D 匹配失效, 由它维持定位 (2026-12-05, 见 amcl_step.cpp).
    void amclStep();
    /// 切图/未定位阶段的零点位姿 slam/info (1 = INIT, 0,0,0)
    void publishZeroPoseInfo();
    /// 切图装载期间 (map_switch_busy_, 可达 25s) 每个发布心跳调用 (2026-12-25 E02): 位姿/TF 不发旧图
    /// 坐标, 但状态消息不能断流 (旧实现整个发布循环直接 return, 连 20ms 心跳都没了); 状态 = INIT +
    /// 零位姿, 明确表示"楼层坐标无效".
    void publishMapSwitchPending();
    ros::Time map_switch_info_pub_;            // 上面状态消息的节流戳 (发布线程写)

    SlamMode updateModeFromCore();   // 核心 pipeline mode -> 旧 SLAMMODE
    bool applyModeToCore(SlamMode m, int wait_ms = 0);

    // ---- [T6] 订阅回调 ----
    void laserScanCB(const sensor_msgs::LaserScan::ConstPtr& msg);   // 只做频率统计
    /// 3D 雷达点云压扁成虚拟 2D 扫描 (elevator.mode = ndt 时才订阅/处理, 2026-12-21 试验).
    void lidarCloudCB(const sensor_msgs::PointCloud2::ConstPtr& msg);
    void chassisOdomCB(const nav_msgs::Odometry::ConstPtr& msg);     // -> 核心 onOdom
    /// 视觉里程计 (相对观测): /slam/vo_odom -> 核心 onRelative (只有相对运动, 无绝对位置)
    void voOdomCB(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg);
    void liftStateCB(const std_msgs::String::ConstPtr& msg);         // 存字段(核心无此接口)
    void liftTypeCB(const std_msgs::String::ConstPtr& msg);          // 存字段 + 打日志

    // ---- [T7] 告警 ----
    void loadWarningCodeTable();   // 从**本包** share 读 config/warning_code.json
    void timerPublishWarningCode(const ros::TimerEvent&);   // legacy.cpp:457-553
    void tickFreqWindow(bool is_lidar);   // 1s 窗口频率判定 (legacy.cpp:629-637/740-748)

    // ---- [T8] 8 个 service server ----
    bool handleModeSwitch(xzrobot_ros_dependency::SlamModeSwitchService::Request& req,
                          xzrobot_ros_dependency::SlamModeSwitchService::Response& res);
    struct MapSwitchContext {
        std::string base;
        bool core_idle_ok = false;   // 核心真的进了 idle 才继续 (否则不能假装切图)
        bool detect_ok = false;
        bool pgm_ok = false;
        std::uint64_t gen = 0;       // 本次切换的加载代号 (switch_gen_): 栅格/初值/任务都带它 (E03)
    };
    /// 切图第一阶段：停旧核心/清旧输出/发预览/重置本层状态，服务可以立即返回。
    MapSwitchContext beginMapSwitch(const std::string& base,
                                    const xzrobot_ros_dependency::SwitchMap::Request& req);
    /// 通知 robot_move_base 载入全局地图 (/switch_map_pro)。
    /// nav 的全局地图**不是**订阅 /map, 而是这个服务; map_dir 必须是 `<base>.yaml`
    /// (传目录或 pgm 都会 "读取文件路径异常", 实机验证)。
    void notifyNavSwitchMap(const std::string& base,
                            const xzrobot_ros_dependency::SwitchMap::Request& in);
    /// 切图第二阶段：在**控制线程**上同步装载 (与存图/切模式串行)
    bool runMapLoadInline(const MapSwitchContext& ctx,
                          const geometry_msgs::PoseWithCovarianceStamped& init_pose);
    bool handleSwitchMap(xzrobot_ros_dependency::SwitchMap::Request& req,
                         xzrobot_ros_dependency::SwitchMap::Response& res);
    bool handleRelocation(xzrobot_ros_dependency::Relocation::Request& req,
                          xzrobot_ros_dependency::Relocation::Response& res);
    /// 内部入口: count_as_jump=false 供 2D 平面约束纠偏使用
    /// (位姿连续, 不算重定位; 否则 nav 会把常规纠偏当跳变, 反复清计划/停车)
    bool applyRelocation(xzrobot_ros_dependency::Relocation::Request& req,
                         xzrobot_ros_dependency::Relocation::Response& res,
                         bool count_as_jump);
    bool handleStopMap(xzrobot_ros_dependency::StopMapOperation::Request& req,
                       xzrobot_ros_dependency::StopMapOperation::Response& res);
    /// 存图主体 (跑在 disk_write lane 上)
    bool doStopMap(xzrobot_ros_dependency::StopMapOperation::Request& req,
                   xzrobot_ros_dependency::StopMapOperation::Response& res);
    bool handleGlobalLocalization(std_srvs::Empty::Request& req, std_srvs::Empty::Response& res);
    // 手动落盘飞行记录仪 (诊断, 2026-10-18 日志重构); LOST 翻转会自动落盘
    bool handleDumpRecorder(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res);
    bool handleFinishTask(xzrobot_ros_dependency::CommonBoolService::Request& req,
                          xzrobot_ros_dependency::CommonBoolService::Response& res);
    bool handleStartTask(xzrobot_ros_dependency::CommonBoolService::Request& req,
                         xzrobot_ros_dependency::CommonBoolService::Response& res);
    bool handleExpandMap(xzrobot_ros_dependency::UpdateMap::Request& req,
                         xzrobot_ros_dependency::UpdateMap::Response& res);
    /// 扩展建图主体 (跑在控制线程上): 载旧图 -> 开扩图会话 -> 切建图。
    bool doExpandMap(const std::string& map_dir, const std::string& base,
                     const geometry_msgs::PoseWithCovarianceStamped& init_pose,
                     std::string& err);

    /// 把 initial_pose 转成核心的 PoseStamped 并 setInitPose。    /// `zero_if_insane`: /switch_map 才有的 "|x| 或 |y| > 1e4 则全零" 逻辑
    /// (legacy.cpp 里只有换图那条路有; /relocation 没有)。两条路都 **z 强制 0**。
    /// count_as_jump=false 供内部 2D 平面约束纠偏使用 (位姿连续, 不算跳变)
    /// App \u4f4d\u59ff\u4e0d\u5408\u6cd5\u65f6\u7528\u6700\u8fd1\u4e00\u6b21\u5b9e\u9645\u4f4d\u59ff\u515c\u5e95 (2026-12-02 B-M2)
    /// App 初值不合法时用"最近一次实际位姿"兜底 —— 仅用于同图重设初值; 跨层切换不走这里 (E03).
    geometry_msgs::PoseWithCovarianceStamped effectiveInitPose(
        const geometry_msgs::PoseWithCovarianceStamped& init_pose);
    void applyInitPose(const geometry_msgs::PoseWithCovarianceStamped& in,
                       bool zero_if_insane, bool count_as_jump = true);

    /// 重建核心 + 同步清掉**本层**的缓存。
    /// 只重建核心是不够的: 我们的 RealtimeGrid 与 /map 的常驻对象/面积都还留着上一轮,
    /// 核心清空后 worker 取不到新栅格就会继续发旧的那张 -> 表现为"切回来还有残留"。
    /// **默认开启** (与旧实现语义一致): 旧 xz_3d_slam 每次切建图都重建实例, 不清会
    /// 在上一轮的旧图上做配准 -> 地图越跑越糊。`reset_on_mode_switch:=false` 仅用于 A/B。
    /// 返回 false 表示"核心没重建成功": 调用方必须把服务结果置 0, 不能对外报成功。
    bool resetCoreAndCaches();
    /// 只清本层缓存 (实时栅格/静态图/位姿/latch), 不动核心。
    /// resetCoreAndCaches 与扩图开始 (核心已由 beginExtendMap 重建过) 共用。
    void clearRuntimeCaches();
    /// 模式切换的执行体 (在 disk_write lane 上跑, 不再占用 ROS 服务线程)
    bool applyModeSwitch(int mode);

    // ---- [T9] 动态 map->odom TF ----
    void sendTransform();   // legacy.cpp:1899-1936, 更新并广播
    void broadcastMapOdom(); // 定位 LOST 时冻结最后有效 map->odom 并持续广播

    ros::NodeHandle nh_, pnh_;
    // 服务专用回调队列: 服务回调里有有界等待 (切图/切模式/存图), 不能和
    // 话题/定时器共用同一个 spinner 线程, 否则一次切图会让 IMU/雷达回调饿死。
    ros::CallbackQueue srv_queue_;
    ros::NodeHandle srv_nh_;
    SlamAlgorithm& engine_;
    const bool debug_publish_;       // 旧 debug_publish_ 开关
    const bool is_debug_;
    const bool use_tf_;

    // 位姿/TF 发布已挪到 slam_tick 线程 (§C3), 下面这些字段主线程与 tick 线程都会碰,
    // 因此: 标量用 atomic, 字符串/大消息用短锁。tick 独占的状态保持普通成员。
    std::atomic<SlamMode> slam_mode_{SlamMode::FREE};
    Xz3dPose curr_pose_;                    // tick 线程写, 其它线程用 currentPoseSnapshot()
    mutable std::mutex pose_mu_;
    Xz3dPose currentPoseSnapshot() const {
        std::lock_guard<std::mutex> lk(pose_mu_);
        return curr_pose_;
    }
    double last_pose_stamp_ = 0.0;         // 同帧去重 (legacy.cpp:1116/1121)

    // 输入钩子在 FrontEnd 线程写, 0.1s 发布定时器在 io 线程读 -> atomic
    std::atomic<bool> have_imu_{false}, have_laser_{false};   // legacy 的 get_imu_data_/get_laser_data_
    std::atomic<double> global_map_last_pub_wall_{0.0};   // /global_map 最后一次成功发布
    std::atomic<bool> debug_map_published_{false};            // 每进一次模式只发一次 global_map
    std::atomic<double> realtime_grid_map_area_{0.0};   // 主线程写(1Hz), tick 读
    std::atomic<bool> curr_pose_valid_{false};    // 用于定位高频重发
    std::atomic<int> core_state_{0};              // 最近一次核心输出状态 (SlamState, 高频路径用来判 LOST)
    ros::Time last_new_pose_ros_;
    ros::Time last_high_rate_pub_;
    ros::Time last_high_rate_tf_;
    geometry_msgs::TransformStamped last_map_odom_;  // 最后有效 map->odom
    bool have_map_odom_ = false;
    double next_debug_map_try_ = 0.0;   // global_map 失败重试节流 (墙钟秒)
    ros::Time last_map_odom_pub_;     // 最新广播的 odom 采样时间，含保持帧
    ros::Time last_tf_send_time_;    // 节流使用 ROS 当前时间
    ros::Time last_pose_pub_stamp_;  // 帧输出及高频输出共用的时间水位
    ros::Time last_tick_time_;
    // 只由 tick 派生: relocating_ = (核心状态 == INIT) || (服务请求的重定位还在窗口内).
    // 服务线程**不要**直接写 relocating_ (会被 tick 100ms 内覆盖); 用 relocating_until_.
    std::atomic<bool> relocating_{false};
    std::atomic<double> relocating_until_{0.0};   // 墙钟秒; 请求重定位后的展示窗口
    bool reset_on_mode_switch_ = true;              // 默认开: 与旧实现一致, 切建图即清空上一轮地图
    double grid_resolution_ = 0.05;                 // 存 pgm/yaml 用的分辨率 (= mapping.grid.resolution)
    double realtime_grid_resolution_ = 0.05;        // 实时 /map 分辨率 (= mapping.grid.realtime_resolution)

    // 静态/实时栅格: 生产方 (1Hz 栅格任务 / 切图) 构造一次不可变消息, 读者拿 shared_ptr。
    // **不做整体拷贝**: 一张 1600m 地图的 OccupancyGrid 是 640KB, 原来每读一次就拷一份
    // (兜底重发 1Hz + planar 最高 4Hz -> 最多 ~3MB/s 的无谓 memcpy + 分配)。
    using GridMsgPtr = std::shared_ptr<const nav_msgs::OccupancyGrid>;
    mutable std::mutex static_map_mu_;
    GridMsgPtr staticMapSnapshot() const {
        std::lock_guard<std::mutex> lk(static_map_mu_);
        return static_grid_msg_;
    }
    /// 快照 + 它对应的加载代号 (一次加锁同时取; E03: 代号不一致 = 换了图, 消费方必须丢弃旧状态).
    GridMsgPtr staticMapSnapshot(std::uint64_t& gen) const {
        std::lock_guard<std::mutex> lk(static_map_mu_);
        gen = static_grid_gen_;
        return static_grid_msg_;
    }
    bool hasStaticMap() const {
        std::lock_guard<std::mutex> lk(static_map_mu_);
        return static_grid_msg_ && !static_grid_msg_->data.empty();
    }
    void setStaticMap(GridMsgPtr msg) {
        std::lock_guard<std::mutex> lk(static_map_mu_);
        static_grid_msg_ = std::move(msg);
        static_grid_gen_ = switch_gen_.load();
    }
    void clearStaticMap() {
        std::lock_guard<std::mutex> lk(static_map_mu_);
        static_grid_msg_.reset();
        static_grid_gen_ = 0;
    }

    // 地图名: 服务线程写 (switch_map), tick 线程读 (slam/info、planar)
    std::string curr_map_name_;   // 只能经 mapName()/setMapName() 访问
    mutable std::mutex map_name_mu_;
    std::string mapName() const {
        std::lock_guard<std::mutex> lk(map_name_mu_);
        return curr_map_name_;
    }
    void setMapNameLocked(const std::string& name) {
        std::lock_guard<std::mutex> lk(map_name_mu_);
        curr_map_name_ = name;
    }
    nav_msgs::Path mapping_path_msg_;               // 建图轨迹 (累积后整条重发)
    mutable std::mutex path_mu_;                    // mapping_path_msg_ 跨线程 (tick 写 / 发布读)
    double last_mapping_path_time_ = -1.0;          // 轨迹去重: 同一个核心位姿不重复入队
    ros::Time last_mapping_path_pub_;               // 轨迹整条重发节流 (10Hz -> 1Hz)
    ros::Time last_location_info_pub_;              // slam/info 节流 (最高 20Hz, 0.05s)
    static constexpr size_t kMaxMappingPathPoses = 10000;

    // 定位状态唯一来源是核心 localizationStatus()；这里只保存上一帧用于 LOST 边沿告警。
    rosiwit_slam::ILocalization::Status last_core_loc_status_ =
        rosiwit_slam::ILocalization::INIT;
    bool core_ever_localized_ = false;
    // confidently-wrong 防线: 激光位姿位移 vs 轮式里程计位移 的窗口一致性
    OdomConsistencyMonitor odom_mon_;
    bool odom_mon_wrong_prev_ = false;            // tick 独占
    // /odom 回调在主线程写, tick 读 -> 原子
    std::atomic<double> last_odom_x_{0.0}, last_odom_y_{0.0};
    std::atomic<double> last_odom_t_{-1.0};
    RealtimeGrid realtime_grid_;    // T2

    // ---- 发布器 (legacy.cpp:282-297 的名字/类型/queue/latch 逐字照抄) ----
    ros::Publisher point_map_puber_;          // global_map        PointCloud2  1  latch
    // 整图发布复用缓冲 (2026-11-29): 原来每次发布要 3 份整图临时拷贝 (PointVec ->
    // CloudType -> makeShared), 2.6M 点约 370 MB churn, 是 glibc arena 膨胀的主因。
    // 2026-11-30: 两份降采样缓冲 (global_map_ds_ / overlay_map_ds_) 合成一份 map_ds_ ——
    //   两条发布都在 pool 线程上, 由 map_pub_mu_ 串行化, 同一时刻只有一条在用。
    //   2.6M 点的整图 DS 一份就是 124 MB, 合并省掉的正是这个。
    rosiwit_slam::CloudType::Ptr global_map_buf_;
    rosiwit_slam::CloudType::Ptr map_ds_;      // 降采样后要发的图 (/global_map 与 debug 共用)
    /// 调试话题复用的轻量云 (x/y/z/intensity=w, 16 B/点, 0.3m)
    std::shared_ptr<pcl::PointCloud<pcl::PointXYZI>> overlay_xi_buf_;
    std::mutex map_pub_mu_;   // /global_map 与 /slam/debug/overlay_map 共用整图缓冲
    ros::Publisher grip_map_puber_;
    ros::Publisher overlay_map_puber_;        // debug/overlay_map  地图自更新叠加层 (latched, 1Hz)
    ros::Publisher motion_quality_pub_;
    ros::Publisher debug_state_puber_;         // /slam/debug/state  调试状态 JSON (1Hz, 见 debug_state.h)
    ros::Publisher session_map_puber_;        // debug/session_map  会话地图       (latched, 1Hz)
    ros::Time last_aux_map_pub_;           // global_grid_map   OccupancyGrid 1 latch (/map 兼容别名, debug 才发一帧)
    ros::Publisher realtime_grid_map_puber_;  // /map              OccupancyGrid 10
    ros::Publisher pointcloud_puber_;         // curr_scan_point   PointCloud2  10
    ros::Publisher ros1_pointcloud_puber_;    // scan_f_map        PointCloud   10
    ros::Publisher submap_puber_;             // curr_submap_point PointCloud2  10 (D2 不发)
    ros::Publisher pose_puber_;               // curr_localization_pose PoseStamped 10
    ros::Publisher path_puber_;               // mapping_path      Path         10
    ros::Publisher slam_info_puber_;
    ros::Publisher current_map_dir_puber_;   // /slam/current_map_dir String latched
    double loc_sigma_xy_ = 0.05;               // 兜底位姿不确定度 (无 2D 匹配时)
    double loc_sigma_yaw_ = 0.03;
    float loc_degrade_matching_ = 0.65f;       // 低于此匹配度进入 DEGRADED

    // ---- C2b: 2D 激光平面约束 ----
    std::vector<rosiwit_slam::PlanarPoint> planar_pts_base_;  // base 系 2D 点
    ros::Time planar_pts_stamp_;
    // 扫描序号 (planar_mu_ 内): 激光回调每换一次点集 +1; 平面约束/AMCL 据此判断有没有新扫描
    uint64_t planar_scan_seq_ = 0;
    // planar 状态: 激光回调 (io 线程) 写点集, slam_pub 线程跑匹配/纠偏 -> 一把锁
    mutable std::mutex planar_mu_;
    ros::Time planar_last_try_;
    rosiwit_slam::PlanarGrid planar_grid_;
    std::vector<float> planar_field_;
    std::vector<int8_t> planar_grid_src_;      // 用于判断地图是否变化
    // 最近一次有效 2D 匹配 (供 /localization/state 用真实协方差)
    ros::Time planar_cov_stamp_;
    double planar_cov_xx_ = 0.0, planar_cov_yy_ = 0.0, planar_cov_yaw_ = 0.0;
    // 待确认的纠偏候选 (连续两帧一致才执行)
    bool planar_pending_ = false;
    double planar_px_ = 0.0, planar_py_ = 0.0, planar_pyaw_ = 0.0;
    ros::Time planar_pending_stamp_;
    // "本张地图上曾经定位成功过": 与 core_ever_localized_ 不同, 它不会被
    // /relocation 清掉 —— 手动拉偏后正需要 2D 约束把位姿拉回来.
    bool planar_ever_locked_ = false;
    // C2b 默认关闭: 核心的 seed 门限/accept 机制目前不接受外部位姿跳变
    // (apply 后下一帧被推回原处, 见计划文档 C2b 记录). 打开会变成反复纠偏.
    bool planar_constraint_enabled_ = false;
    ros::Time last_planar_applied_;
    double last_planar_x_ = 0.0, last_planar_y_ = 0.0;
    int planar_apply_repeats_ = 0;

    // ---- 2D 激光 AMCL (2026-12-05, 仓库自实现 algorithms/localization/amcl) ----
    // 电梯期间用 /scan 对静态栅格维持定位, 位姿经 SlamAlgorithm::onAbsoluteMsg (与 /absolute_pose
    // 同一入口) 交给核心. 配置在 localization.elevator (mode: amcl); 算法本体与状态只在池线程的 amclStep 里
    // 读写 (amcl_job_busy_ 保证同时只有一个), 输入来自三处缓存:
    //   扫描点  planar_mu_     (io 线程 laserScanCB 写)
    //   里程计  amcl_odom_mu_  (io 线程 chassisOdomCB 写)
    //   播种位姿 currentPoseSnapshot() (tick 写) + engine_.poseJumpSeq() (服务线程写, atomic)
    // 打开/关闭由应用层控制 (elevator_2d_gate.h): lift_type=1 (电梯前准备点) 打开, 0/-1 关闭;
    // 关闭后若 3D 还没恢复健康, 2D 位姿最多再提供 amcl_handover_timeout_ 秒等 3D 接管.
    // ---- AMCL / NDT 两条独立辅助定位线 (2026-12-28) ----
    //   localization.amcl.enabled: AMCL 线 (2D 激光 /scan + 粒子滤波)
    //   localization.ndt.enabled : NDT 线 (2D NDT 配准, source=2d_laser 或 3d_projection)
    //   localization.elevator.provider: none | amcl | amcl_primary | ndt, 场景内二选一.
    // 两条线都可以用于电梯/长走廊/全局辅助定位的 2D 观测; 运行时只启用 provider 选中的一条.
    // 打开/关闭的时机由应用层控制 (elevator_2d_gate.h): lift_type=1 (电梯前准备点) 打开, 0/-1 关闭;
    // 关闭只是"请求退出": 2D 位姿是否继续提供由核心的交接相位决定 (engine_.elevatorPhase(), 2026-12-25 E01),
    // 3D 连续稳定被核心确认接管后才停.
    std::string elevator_mode_;                 // 生效模式名 (none | amcl | amcl_primary | ndt; 诊断/日志用)
    bool aux2d_enabled_ = false;                // 生效 provider != none: 2D 定位步骤是否运行 (AMCL 或 NDT)
    double amcl_roi_radius_ = 50.0;             // AMCL 定位栅格 ROI 半径 (m): 大图只构建附近局部距离场; <=0 = 整图
    double amcl_handover_timeout_ = 3.0;        // 应用层关闭后等 3D 接管的参考时长 (s); 核心读同一个键判定交接超时, 这里只用于日志
    double amcl_init_sigma_xy_ = 0.3;        // 播种位置 sigma (m): 切图初值的位置精度
    double amcl_init_sigma_yaw_deg_ = 10.0;  // 播种航向 sigma (deg): 航向由上层给, 先验可信
    int amcl_min_updates_ = 5;               // 播种后至少更新这么多帧才向核心提供位姿
    double amcl_healthy_update_hz_ = 5.0;    // 3D 健康时滤波器更新频率上限 (省 CPU)
    double amcl_healthy_feed_hz_ = 1.0;      // 3D 健康时向核心提供位姿的频率上限
    double amcl_feed_min_trans_ = 0.15;      // 3D 健康时: 与核心位姿偏差超过它才提供 (m)
    double amcl_feed_min_yaw_ = 0.12;        //   同上 (rad)
    double amcl_min_explained_ = 0.4;        // 扫描被地图解释的程度低于它就不向核心提供 (位姿没有观测支撑)
    double amcl_min_cluster_weight_ = 0.20;  // 主簇权重过低 (粒子弥散/错锁到少簇) 不提供: 2026-12-17 回放 458s/288s 处 cw=0.007 仍强锚拉偏核心
    int amcl_max_particles_ = 3000;
    int amcl_min_particles_ = 500;
    // AMCL 算法参数 (elevator.amcl.*; 没配的用 AmclConfig 的默认值)
    double amcl_sigma_hit_ = -1.0;              // 似然场 sigma (m); <0 = 用默认 0.1
    int amcl_max_beams_ = 0;                    // 参与打分的束数上限; 0 = 用默认 60
    double amcl_odom_alpha_ = -1.0;             // 里程计模型噪声 alpha1..4 (同一个值); <0 = 用默认 0.2
    bool amcl_recovery_ = true;                 // 随机粒子恢复 (丢失后注入随机粒子)
    // 2D 位姿"可信"的口径, 与核心绝对强锚共用 localization.absolute.strong_* (单一来源)
    double amcl_strong_sigma_ = 0.15;
    double amcl_strong_yaw_sigma_ = 0.06;
    rosiwit_slam::AmclLocalizer amcl_;
    rosiwit_slam::AmclConfig amcl_cfg_;       // 建似然场时按配置生成, 交给 amcl_
    GridMsgPtr amcl_grid_msg_;               // 建似然场时的静态图快照: 指针变了 = 切图
    std::uint64_t amcl_grid_gen_ = 0;        // 该静态图的加载代号 (E03): 与当前代号不一致 = 换了图, 必须重建/重新播种
    std::uint64_t amcl_map_gen_ = 0;         // 定位器当前地图对应的加载代号 (g_amcl_api_mu 保护): initialpose 回滚保护只允许作用于当前图
    std::uint64_t amcl_missing_grid_gen_ = ~static_cast<std::uint64_t>(0);  // 已提示过"目标层栅格缺失"的加载代号 (每个代号只提示一次; 初值永不匹配)
    std::atomic<std::uint64_t> amcl_feed_sent_{0};   // 已投递给核心的 2D 位姿数 (诊断: 发送/接收/门控/实际作用)
    bool amcl_cfg_loaded_ = false;           // amcl_cfg_ / amcl_.configure 已初始化
    bool amcl_roi_valid_ = false;            // 当前 AMCL 距离场是否已按 ROI 构建
    bool amcl_roi_cropped_ = false;          // 当前距离场是否来自裁剪 ROI (false = 整图)
    double amcl_roi_cx_ = 0.0, amcl_roi_cy_ = 0.0;  // 当前 ROI 中心 (地图系)
    uint64_t amcl_scan_seq_ = 0;             // 已处理的扫描序号
    ros::Time amcl_scan_stamp_;
    bool amcl_seeded_ = false;               // 当前地图上已播种
    bool amcl_seed_need_ = false;            // 切图/重定位/换图后待播种
    double amcl_seed_wall_ = 0.0;            // 待播种的发现时刻 (墙钟秒): 等这之后发布的位姿
    uint32_t amcl_jump_seq_ = 0;             // 上次看到的 engine_.poseJumpSeq()
    int amcl_updates_ = 0;                   // 本次播种以来的滤波器更新次数
    int amcl_dev_streak_ = 0;                // 与核心位姿偏差连续超标的扫描数
    double amcl_last_feed_wall_ = 0.0;
    double amcl_last_update_wall_ = 0.0;
    double amcl_last_log_wall_ = 0.0;
    std::uint64_t amcl_last_logged_feed_ = 0;   // 上次打日志时的 2D 投递计数 (无窗口/无投递不刷屏)
    std::atomic<bool> amcl_job_busy_{false};
    std::atomic<double> amcl_pose_pub_wall_{0.0};   // tick 写: 最近一次发布定位位姿的墙钟时刻
    std::mutex amcl_odom_mu_;
    bool amcl_odom_valid_ = false;          // 收到过轮速里程计
    rosiwit_slam::TimedOdomHistory amcl_odom_hist_;   // 带时间戳的里程计 (E06): 2D 定位取扫描时刻的插值, 不用处理时刻的最新值
    int amcl_odom_fallback_n_ = 0;           // 里程计插值不到、回退到最新样本的次数 (诊断; 只在 amclStep 读写)
    // 开关 (应用层 lift_type): io 线程写, 池线程读/改
    std::mutex amcl_gate_mu_;
    rosiwit_slam::Elevator2dGate amcl_gate_;
    std::atomic<bool> amcl_want_seed_{false};          // 打开时请求重新播种 (下一次乘梯从当前位姿重新开始)
    std::atomic<double> amcl_want_seed_wall_{0.0};
    // /switch_map 的目标位姿 (base 系): 换层后 AMCL 用它播种, 不能用换图前的核心位姿.
    // 服务线程写, amcl 池线程读; 用完即清, 避免下一次乘梯误用旧图坐标.
    // switch_seed_gen_ 记录这份种子对应的加载代号 (E03): 上一次切换留下的种子不能播种到另一张图上.
    std::mutex switch_seed_mu_;
    bool switch_seed_valid_ = false;
    double switch_seed_x_ = 0.0, switch_seed_y_ = 0.0, switch_seed_yaw_ = 0.0;
    double switch_seed_wall_ = 0.0;
    std::uint64_t switch_seed_gen_ = 0;
    // ---- 长走廊不标定强度 landmark 的 2D 激光输入 (experimental.corridor_landmark) ----
    bool corridor_landmark_enabled_ = false;
    bool corridor_landmark_scan2d_ = false;
    double corridor_landmark_scan2d_intensity_min_ = 200.0;
    std::string corridor_landmark_lidar_frame_ = "lidar";
    // lift/state (JSON) 的三个布尔, 只用于诊断日志: -1 未知, 0 假, 1 真
    std::atomic<int> lift_is_current_floor_{-1}, lift_is_reach_{-1}, lift_valid_{-1};
    int amcl_area_type_ = -1;                 // 诊断日志用 (amclStep 里读)
    ros::Publisher amcl_particles_puber_;    // slam/debug/amcl_particles  PoseArray 1Hz (debug_publish)
    ros::Publisher amcl_pose_puber_;         // slam/debug/amcl_pose       PoseWithCovarianceStamped 每次更新

    // ---- NDT 辅助定位线 (localization.ndt.enabled / source) ----
    // source=3d_projection: 3D 雷达点云按高度带压扁成虚拟 2D 扫描 (lidarCloudCB -> ndt_pts_base_);
    // source=2d_laser     : 复用 /scan 缓存的平面点 (planar_pts_base_).
    // 匹配用 Ndt2dLocalizer. 其余 (lift_type 门控 / 播种 / 门控 / 喂入绝对约束) 与 amcl 共用 amclStep
    // 的同一套逻辑和 amcl_* 状态变量 (同一时刻只有一个 provider 生效).
    bool ndt_mode_ = false;                        // 生效模式 = ndt (且 localization.ndt.enabled 开)
    bool ndt_source_2d_laser_ = false;             // true = 2d_laser; false = 3d_projection (压扁 3D 点云)
    std::string ndt_lidar_frame_ = "lidar";        // TF 里的雷达帧 fallback (~lidar_frame; 点云 header 可能是驱动自己的名字)
    double ndt_resolution_ = 0.5;                  // NDT 格边长 (m)
    double ndt_min_score_ = 0.5;                   // 平均 NDT 响应下限 (收敛质量)
    ros::Subscriber lidar_scan_sub_;               // 仅 ndt 模式订阅 3D 雷达点云
    double ndt_z_min_ = 0.20;                      // 压扁高度带 (base_link z, m): 去掉地面/天花板
    double ndt_z_max_ = 2.20;
    double ndt_scan_min_range_ = 0.25;             // 虚拟扫描水平距离范围 (m, 从 3D 雷达原点算)
    double ndt_scan_max_range_ = 12.0;
    double ndt_scan_bin_rad_ = 0.5 * M_PI / 180.0; // 方位角分箱宽 (rad): 每箱取最近点, 像一帧 2D 激光
    // 自过滤: 与 mapping.frontend.self_filter 同一组数 (base_link 下机体盒, 去掉车体自身回波)
    bool ndt_self_filter_ = true;
    double ndt_self_x_min_ = -0.45, ndt_self_x_max_ = 0.75;
    double ndt_self_y_min_ = -0.55, ndt_self_y_max_ = 0.55;
    double ndt_self_z_min_ = 0.05, ndt_self_z_max_ = 1.40;
    std::mutex ndt_scan_mu_;                       // io 线程写, amclStep 读
    std::vector<rosiwit_slam::PlanarPoint> ndt_pts_base_;
    double ndt_sensor_x_ = 0.0, ndt_sensor_y_ = 0.0;
    ros::Time ndt_pts_stamp_;
    uint64_t ndt_scan_seq_ = 0;
    rosiwit_slam::Ndt2dLocalizer ndt_;             // 状态只在 amclStep 里读写 (同 amcl_)
    rosiwit_slam::Ndt2dConfig ndt_cfg_;
    bool ndt_cfg_loaded_ = false;
    ros::Publisher warning_code_puber_;       // slam_warning_code String       10 (T7)

    // "最新优先": 上一份还在算就丢掉本帧 (点云/栅格都是最新状态才有意义)
    std::atomic<bool> scan_job_busy_{false};
    std::atomic<bool> grid_job_busy_{false};
    std::atomic<bool> global_map_job_busy_{false};
    // ---- overlay_map (统一工作图) 限频重发 (2026-11-25 / 2026-11-30) ----
    std::atomic<bool> overlay_map_job_busy_{false};
    std::atomic<double> overlay_map_last_pub_wall_{0.0};  // 上次发布(或尝试)墙钟秒 (限频 60s)
    std::atomic<bool> planar_job_busy_{false};
    std::atomic<double> last_path_build_s_{0.0};   // 轨迹的 1Hz 构造节流
    AuxJobGuard aux_jobs_;                          // 析构时等在途任务
    ControlLoop control_;                           // 管理命令: 载图/切模式/存图

    ros::Timer point_cloud_mapping_timer_;    // 0.1s
    ros::Timer heartbeat_timer_;              // 20ms: 位姿/TF/slam_info

    ros::Timer realtime_grid_map_timer_;      // 1/rt_grid_map_publish_hz

    // 旧 /map 的那张"实时栅格"对象 (legacy.cpp 的 realtime_grid_map_):
    // 它是**常驻**的 —— 没有新数据时也照发上一张 (legacy.cpp:909 无条件 publish)
    GridMsgPtr static_grid_msg_;    // 不可变快照 (shared_ptr 交换, 零拷贝)
    std::uint64_t static_grid_gen_ = 0;   // 该栅格对应的加载代号 (switch_gen_; 0 = 无栅格). 受 static_map_mu_ 保护 (E03)

    // ---- [T6] 额外订阅 (引擎已覆盖 imu/lidar/initialpose, 这里补 legacy 剩下的 4 个) ----
    ros::Subscriber scan_sub_, chassis_odom_sub_, lift_state_sub_, lift_type_sub_;
    // 视觉里程计 (可选): vo_odom_topic 配置了才订阅
    ros::Subscriber vo_odom_sub_;
    std::string vo_odom_topic_;
    ros::Subscriber fisheye_vo_sub_;
    std::string fisheye_vo_topic_;
    int vo_msg_count_ = 0;
    // 2026-12-02: 关键帧局部地图需要载图时保留每个关键帧的点云 (否则只有位姿)。
    // 由 ROS 参数 keep_keyframe_clouds 控制, 默认 false (旧内存优化)。
    bool keep_keyframe_clouds_ = false;
    std::string lift_state_, lift_type_;   // 旧实现存字段; 核心没有对应接口 -> 不生效
    ros::Time scan_window_start_;
    int scan_count_ = 0;
    double scan_hz_ = 0.0;

    // ---- [T7] 告警 ----
    struct WarningInfo { std::string level, name, content; };
    std::map<int, WarningInfo> warning_code_table_;
    mutable std::mutex warning_code_mtx_;
    std::vector<int> pending_warning_codes_;
    bool warning_code_had_fault_ = false;   // 上一拍是否发过非空告警 (用于恢复后清 latched)
    // start_task (服务线程) 写, 1s 告警定时器 (io 线程) 读/清 -> atomic
    std::atomic<bool> warning_code_start_task_{false};   // 初值 false (xz_slam_ros1_interface.h:552)
    std::atomic<int> warning_code_suppress_ticks_{0};
    struct FreqWindow { ros::Time start; int count = 0; };
    FreqWindow imu_freq_, lidar_freq_;       // 旧实现 imu/lidar 各一个 1s 窗口
    ros::Timer warning_code_timer_;
    ros::ServiceClient tag_detect_client_, set_detect_mode_client_, switch_map_pro_client_;

    // ---- [T8] service server + 换图状态 ----
    ros::ServiceServer srv_mode_switch_, srv_switch_map_, srv_relocation_, srv_stop_map_,
                       srv_global_loc_, srv_finish_task_, srv_start_task_, srv_expand_map_,
                       srv_dump_recorder_;
    // 地图路径: 服务线程写 (switch_map), tick 线程读 (/slam/info) -> 必须加锁
    mutable std::mutex map_path_mu_;
    std::string curr_map_path_;   // 只能经 currentMapPath()/setCurrentMapPath() 访问
    std::string currentMapPath() const {
        std::lock_guard<std::mutex> lk(map_path_mu_);
        return curr_map_path_;
    }
    void setCurrentMapPath(const std::string& p) {
        std::lock_guard<std::mutex> lk(map_path_mu_);
        curr_map_path_ = p;
    }
    std::atomic<double> loaded_map_mtime_{0.0};   // 同名地图重存检测: 加载时 mtime
    // 保存前质量门限
    double map_quality_free_min_m2_ = 1.0;
    // 2026-12-01: 0.60 -> 0.85. 实测一次正常会话 (走几条过道) 的 unknown
    // 在观测包围盒内就有 72%: ray_casting 只把扫到的区域标 free, 走廊之间
    // 未扫到的大块区域本就是 unknown。用 60% 会把合格图全拒。
    // 防底由 free_area 门负责 (实测 556 m2), unknown 只防几乎全空。
    double map_quality_unknown_max_ = 0.85;
    double map_quality_occupied_min_m2_ = 1.0;   // 占据面积下限 (防空图/墙全断)    // 旧 curr_map_path_
    std::atomic<uint32_t> pub_reset_mask_{0};   // 见 kPubReset* 位定义 (服务线程置位)
    uint64_t pub_reset_seen_ = 0;               // 仅 slam_pub 线程访问
    // /switch_map 就绪信号 (后台加载任务写, 服务线程读)
    // /slam/mode_switch 异步执行状态 (服务线程只投递, lane 线程执行)
    // ROS 层兼容：大图 xzmap 解析/关键帧重建在 aarch64 上可达 25s，
    // 不能让 /switch_map 服务线程被拖到 App 超时。PGM 先同步发布，
    // 完整定位地图在后台串行加载。
    // 完整定位地图加载投到执行器的 "disk_read" lane (threads=1, 天然串行),
    // 不再自己 std::async —— 线程由组装根持有。
    // 在途计数用于析构等待: 任务体捕获了 this, 绝不能析构后还在跑。
    std::atomic<bool> map_switch_busy_{false};
    // 加载代号 (2026-12-25 E03): 每次 /switch_map 切图 +1. 静态栅格、切图初值、定位器状态和
    // 在途的 2D 任务都带它 —— 栅格/初值/估计/异步任务只在同一个代号内有效, 旧楼层的数据进不来.
    std::atomic<std::uint64_t> switch_gen_{0};
    // 单线程服务队列访问；控制线程闭包持有请求，覆盖排队及超时后的装载期。
    std::weak_ptr<const xzrobot_ros_dependency::SwitchMap::Request> pending_switch_;
    /// 扩展建图会话中 (App 的 update_map_operation 之后, 直到切走模式/存图完成)。
    std::atomic<bool> extending_{false};
    // 2026-12-01: 最后一次 LOCALIZATION 态的位姿 (core 系)。
    // 扩展建图时 App 常在"re已经在建图"的状态下重试调用, 那时当前输出是会话系,
    // 不能当初始位姿; 用这份缓存代替 App 传来的 (它的 yaw 会差 90°)。
    mutable std::mutex last_loc_mu_;
    rosiwit_slam::PoseStamped last_loc_pose_;
    std::atomic<double> last_loc_time_{0.0};
    // 2026-12-01: **任意模式**的最后位姿。建图存完后 App 切图时传空位姿,
    // 定位就从 (0,0,0) 开始 -> "保存完定位丢了/方向反了"。用这份兜底。
    rosiwit_slam::PoseStamped last_any_pose_;
    std::atomic<double> last_any_time_{0.0};
    /// 2026-12-01: 扩展建图时保存旧图 2D 栅格 (stop 时用它算"旧图范围内的 unknown")
    rosiwit_slam::GridInfo extend_prior_grid_;
    /// 扩展建图: 旧图 PGM 的 unknown 占比 (<0 = 不在扩图会话)。存图质量门限用它做
    /// 相对基准 —— 合并图的画布是 旧图∪会话, unknown 主要由旧图的大片空白边距贡献,
    /// 用固定 60% 会把一张合格的老图判成不合格 (实机 2026-12-01: 92%)。
    double extend_prior_unknown_frac_ = -1.0;

    /// 切图任务收尾 (在途计数--, 归零时唤醒析构)。任务体与提交失败路径都要调。

    // ---- [T9] TF ----
    // 旧实现: listener_ = new tf2_ros::TransformListener(tfBuffer_) (legacy.cpp:94)。
    // M5: 新接口那边在 legacy profile 下已经不发任何 TF (RosiwitInterface),
    // 所以 map->odom 只有这里一个发布者, 不会打架。
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    /// 核心估计 IMU body; 对外位姿在 ROS1 层由 base_link <- IMU 转出.
    /// 本函数只刷新 scan_ground_z_ (由 SlamAlgorithm::computeBaseFrames 提供).
    void computeLidarToBase();
    /// 地面在地图系里的 z。地图系原点=起始 IMU -> 地面 ≈ -IMU 安装高度。
    /// 只在 footprint TF 不可用时作为 scan_f_map 的**回退** z 参考。
    double scan_ground_z_ = -0.898;
    /// /scan_f_map 的高度带 (base_footprint 系, m), yaml: scan_f_map.z_min / z_max。
    /// 过滤用当前位姿的 T_map_base_footprint, 坡道/俯仰时跟着车体走 (2026-11-28)。
    double scan_f_z_min_ = 0.15;
    double scan_f_z_max_ = 2.5;
};

} // namespace rosiwit_slam_ros1
