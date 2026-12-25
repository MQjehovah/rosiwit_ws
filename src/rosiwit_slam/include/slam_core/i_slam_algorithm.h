// include/slam_core/i_slam_algorithm.h
#pragma once
#include <string>
#include <functional>
#include <vector>
#include "slam_core/slam_types.h"
#include "slam_core/map_data.h"
#include "slam_core/map_merge.h"
#include "slam_core/i_localization.h"
#include "slam_core/i_map_manager.h"
#include "algorithms/localization/landmark/intensity_landmark_map.h"
#include <cstdint>
#include <memory>

namespace rosiwit_common { class IExecutor; }

namespace rosiwit_slam {

class ISlamAlgorithm {
public:
    virtual ~ISlamAlgorithm() = default;

    virtual bool        init(const std::string& config_path) = 0;
    /// 可选: 注入执行器 (线程池). 注入后核心内部的后台重活改投池执行,
    /// 不再自己 new 线程; 不注入时保持原有行为 (ROS2 路径不受影响).
    virtual void        setExecutor(rosiwit_common::IExecutor* /*ex*/) {}

    /// 运行时注入安装外参 (雷达/IMU 安装姿态; 来源可以是 URDF / TF / 启动参数)。
    /// **所有坐标与偏航轴转换必须从这里取**, 禁止任何地方假设"雷达正装"。
    /// t_base_lidar: 雷达在 base 系的安装平移 (杆臂, 原地自转的轨道项)。
    /// 未注入时退回配置默认值 (仅用于无 ROS 环境的单测/仿真)。
    virtual void setMountExtrinsic(const Eigen::Matrix3d& /*r_base_lidar*/,
                                   const Eigen::Matrix3d& /*r_il*/,
                                   const Eigen::Vector3d& /*t_il*/,
                                   const Eigen::Vector3d& /*t_base_lidar*/) {}
    virtual void        onImu(const IMUSample& s) = 0;
    virtual void        onLidar(const LidarFrame& f) = 0;
    /// 图像输入（LIVO 前端使用；默认忽略，不影响纯 LIO 管线）。
    virtual void        onImage(const ImageFrame& /*f*/) {}
    virtual SlamState   state() const = 0;
    virtual std::string name() const = 0;

    using OutputCallback = std::function<void(const SlamOutput&)>;
    virtual void        setOutputCallback(OutputCallback cb) = 0;

    // 可选:周期性提取全局地图点(供 Node 发布 cloud_map)
    virtual bool getGlobalMap(PointVec& out_points) { (void)out_points; return false; }
    /// 同上, 直接写进调用方复用的 CloudType (省整图临时分配)。
    virtual bool getGlobalMap(CloudType& /*out*/) { return false; }

    // 管线控制接口 (默认空实现, 仅 SlamPipeline 覆写)
    /// 保存地图
    virtual bool saveMap(const std::string& /*path*/) { return false; }
    /// 加载地图用于定位
    virtual bool loadMap(const std::string& /*path*/) { return false; }
    virtual bool loadLocalizationMapData(const MapData& /*data*/) { return false; }
    virtual bool exportMapData(MapData& /*out*/) { return false; }
    /// 取消正在进行的异步地图加载（在阶段边界生效）。
    virtual void cancelMapLoad() {}
    /// 多会话建图: 把另一段地图追加到当前地图。
    virtual bool appendMap(const std::string& /*path*/) { return false; }
    /// 保存栅格地图 (PGM + YAML)
    virtual bool saveGridMap(const std::string& /*pgm_path*/, const std::string& /*yaml_path*/, double /*resolution*/) { return false; }
    /// [可选] 导出全量建图数据 (逐帧观测 + 全局点云 + meta) 供离线重导出
    virtual bool dumpMapData(const std::string& /*dir*/) { return false; }
    /// 生成并返回 2D 占据栅格 (与 saveGridMap 内部**同一条路径**: 逐帧观测 + 地面处理)。
    /// 供实时 /map 使用, 保证"实时看到的"与"存下来的 pgm"一致。
    virtual bool getRealtimeGrid(double /*resolution*/, rosiwit_slam::GridInfo& /*out*/) { return false; }
    /// 实时栅格的异步句柄 (2026-12-05)。调用方在**核心锁内**只做这一次调用 (O(1)),
    /// 之后的 setGridTransform / requestRealtimeGrid / pollRealtimeGrid 都拿着返回的强引用
    /// 在锁外做: 地图管理器在核心重建之后仍然存活, 不会读到被拆掉一半的对象。
    /// 以前取实时栅格的整个过程都在调用方的核心锁里等栅格线程、再按值拷贝整张图 ——
    /// 而跟踪线程每个 IMU 都要那把锁 (扩展建图一动车跟踪线程就停摆)。
    /// session_to_map (可空): 出栅格前要施加的 会话系 -> 地图系 变换。没有地图管理器时返回空。
    virtual std::shared_ptr<IMapManager> realtimeGridSource(Eigen::Affine3d* /*session_to_map*/) {
        return nullptr;
    }
    /// 按需触发一次全局重定位 (上层 /global_localization 调用)
    virtual void requestRelocalization() {}
    /// 电梯状态: 转发给定位流水线 (2D 位姿期间同时锁 z/roll/pitch). 默认忽略.
    virtual void setElevatorActive(bool /*on*/) {}
    /// 电梯流程相位 (ElevatorHandoverPhase 整数值, 0 = 不在电梯流程) 与诊断计数. 默认 0 / 空.
    virtual int elevatorPhase() const { return 0; }
    virtual ElevatorDiag elevatorDiag() const { return ElevatorDiag{}; }
    /// 运行时切换 2D 栅格生成策略 (GridMapFactory 注册名); 默认不支持
    virtual bool setGridMapGenerator(const std::string& /*name*/) { return false; }
    /// 设置管线模式: "idle" / "mapping" / "localization"
    virtual bool setPipelineMode(const std::string& /*mode*/) { return false; }
    /// 获取当前管线模式
    virtual std::string getPipelineMode() const { return "mapping"; }
    /// 定位健康状态（核心唯一权威）：ROS 层只做协议映射，不再二次判定。
    virtual ILocalization::Status localizationStatus() const { return ILocalization::LOST; }
    /// 运动先验的等效不确定度 (米/弧度); false = 未提供
    virtual bool priorUncertainty(double& /*xy_sigma*/, double& /*yaw_sigma*/) const {
        return false;
    }
    /// 设置初始位姿 (定位模式使用)
    virtual bool setInitPose(const PoseStamped& /*pose*/) { return false; }
    /// 获取栅格地图信息 (用于定位模式发布 grid_map)
    virtual GridInfo getGridInfo() const { return {}; }
    virtual uint64_t getRevision() const { return 0; }

    // 视觉松耦合 (route b, 默认空实现): 外部 VO 库输出注入
    /// VO 绝对里程计 (该帧时刻)
    virtual void onVisualOdometry(double /*time*/, const PoseStamped& /*vo_pose*/) {}
    /// 视觉回环约束
    virtual void onVisualLoop(const std::string& /*from_id*/, const std::string& /*to_id*/,
                              const PoseStamped& /*rel*/, double /*cov*/) {}
    /// 轮式里程计 (可选, 供定位运动先验; 默认忽略)
    virtual void onOdom(const PoseStamped& /*odom*/) {}

    /// 相对位姿观测 (LIO 里程计): 只表达增量。默认忽略。
    virtual void onRelative(const PoseStamped& /*pose*/,
                            const Eigen::Matrix<double, 6, 6>& /*cov*/) {}
    /// 高频预测位姿 (定位模式; 供高频输出/TF; 默认不支持)
    virtual bool getHighRatePose(double /*t*/, PoseStamped& /*out*/) { return false; }

    /// 地图自更新 overlay / 会话地图快照 (调试出口; 默认不支持)
    virtual bool getOverlayCloud(PointVec& /*out*/) { return false; }
    /// 统一工作图 (底图 0.3 体素 + overlay), intensity = **当前** w (含本会话提交)
    virtual bool getWorkingMapCloud(PointVec& /*out*/) { return false; }
    /// 同上, 直接写进调用方复用的 CloudType (零中间拷贝)。
    virtual bool getWorkingMapCloud(CloudType& /*out*/) { return false; }
    /// 调试发布用轻量版: 只出 x/y/z/intensity(=当前 w), 16 B/点 (leaf 默认 0.3m)。
    /// 259 万点的全字段云一次 124 MB, 而调试端只用得到 4 个字段 (2026-11-30)。
    virtual bool getWorkingMapCloudXI(pcl::PointCloud<pcl::PointXYZI>& /*out*/,
                                      float /*leaf*/ = 0.3f) {
        return false;
    }
    /// 工作图 revision: overlay 几何/权重有增删才 +1 (供调试话题限频重发)
    virtual uint64_t workingMapRevision() const { return 0; }
    virtual bool getSessionMapCloud(PointVec& /*out*/) { return false; }
    virtual std::string debugStatsJson() { return ""; }
    /// 位姿 + 协方差 (order [rot(3),trans(3)]; 默认不支持)
    virtual bool getPoseCov(PoseStamped& /*out*/, Eigen::Matrix<double, 6, 6>& /*cov*/) { return false; }
    /// 定位匹配度 [0,1] (定位模式下才有意义; 默认 0).
    /// 旧 xz_3d_slam 的 slam/info.matching_degree 就是它 —— 实机实测是真值(如 0.831), 不是 0.
    virtual double getMatchingDegree() const { return 0.0; }
    /// 丢掉当前建图结果并重建内部模块, 用于"退出建图后再进建图"**不残留上一轮地图**。
    /// 旧 xz_3d_slam 每次进建图都会 DELETE_PTR(mapping_ptr_) 重建实例; 我们是单核心实例,
    /// 只能用显式重建达到同样效果。默认不支持。
    virtual bool resetForNewMapping(const std::string& /*config_path*/) { return false; }

    // ---- 扩展建图 (App update_map_operation), 对齐厂商 expandMap ----
    /// 以旧图为先验开一轮建图会话: 重建模块 + 记住旧图/初始位姿, 新会话在自身坐标系
    /// 建图, 输出与保存时按 init_pose (map <- 会话) 叠加。prior_grid 为旧图 2D 栅格
    /// (可为空), 保存时用它补回旧区域的 free space。默认不支持。
    virtual bool beginExtendMapping(const MapData& /*prior*/, const GridInfo& /*prior_grid*/,
                                    const PoseStamped& /*init_pose*/,
                                    const std::string& /*config_path*/) {
        return false;
    }
    /// 保存前把会话结果与旧图合并 (点云/观测写回核心地图, 关键帧供导出)。默认不支持。
    virtual bool finalizeExtendMapping(MapMergeStats& /*out*/) { return false; }
    /// 当前是否处于扩展建图会话中。
    virtual bool isExtending() const { return false; }
    /// 建图会话是否已发散 (前端状态物理上不可能; 见 slam_core/mapping_sanity.h)。
    /// 发散的会话**不允许并入旧图**; why (可空) 带回一句原因。
    virtual bool isMappingDiverged(std::string* /*why*/ = nullptr) const { return false; }
    /// 建图结束、存图之前: 批量回环精化 (全部关键帧两两匹配 + 鲁棒位姿图 + 最后一次优化,
    /// 地图按精化后的位姿重建). 每轮建图只做一次; 回环模块不支持时什么也不发生. 默认不支持.
    virtual bool refineLoopsBeforeSave() { return false; }
    /// 有界等待后台线程退出 (进程退出前调用)。
    /// 后端的线程是"放弃(detach)"语义 —— 只持有 shared 状态, 对象析构安全, 但进程
    /// 退出时它们可能还在跑 (例如卡在一次 Ceres 优化里)。退出前给一个上限等一等,
    /// 避免在 libc/PCL/Ceres 静态对象析构时还有线程在用它们。
    virtual bool waitForBackgroundIdle(int /*timeout_ms*/) { return true; }

    /// 绝对约束输入 (地图系位姿 + 协方差; 默认忽略)
    virtual void onAbsolute(const PoseStamped& /*pose*/, const Eigen::Matrix<double, 6, 6>& /*cov*/,
                            bool /*trusted*/ = true) {}
    /// 2D 激光高强回波 (体质系, 已转 lidar 系; 供不标定强度 landmark 自学习/沿轴匹配; 默认忽略)
    virtual void onIntensityLandmarks(const std::vector<IntensityLandmarkPoint>& /*pts*/,
                                      double /*stamp*/) {}

    /// 位姿融合诊断 (JSON; 未启用融合/不支持时返回空串)
    virtual std::string poseFusionDiagnostics() const { return std::string(); }
};

} // namespace rosiwit_slam
