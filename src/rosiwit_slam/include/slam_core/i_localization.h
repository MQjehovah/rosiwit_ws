#pragma once
#include <Eigen/Eigen>
#include "slam_core/slam_types.h"
#include "slam_core/pipeline_types.h"
#include "slam_core/map_data.h"
#include "algorithms/localization/elevator_handover.h"
#include "algorithms/localization/landmark/intensity_landmark_map.h"

namespace rosiwit_common { class IExecutor; }

namespace rosiwit_slam {

class ILocalization {
public:
    /// 可选: 注入执行器 (线程池); 不注入时定位流水线保持自带线程
    virtual void setExecutor(rosiwit_common::IExecutor* /*ex*/) {}

    /// 运行时注入安装外参 (与 ISlamAlgorithm::setMountExtrinsic 同一来源).
    /// 定位链路的扫描变换与偏航轴 (up_body) 统一用它, 不假设雷达正装.
    /// t_base_lidar: 雷达在 base 系的安装平移 (杆臂, 原地自转的轨道项).
    virtual void setMountExtrinsic(const Eigen::Matrix3d& /*r_base_lidar*/,
                                   const Eigen::Matrix3d& /*r_il*/,
                                   const Eigen::Vector3d& /*t_il*/,
                                   const Eigen::Vector3d& /*t_base_lidar*/) {}

    /// 电梯状态 (应用层 lift_type=1): 2D 位姿为主的阶段, 同时把 z/roll/pitch 锁在进梯值.
    /// 默认忽略 —— 非定位实现或不需要该保护的实现不受影响.
    /// false 只是"请求退出": 交接是否完成由实现确认 (见 elevatorPhase), 默认实现不维护相位.
    virtual void setElevatorActive(bool /*on*/) {}

    /// 电梯流程相位 (algorithms/localization/elevator_handover.h 的 ElevatorHandoverPhase 整数值;
    /// 0 = 不在电梯流程). 交接由核心统一拥有 (2026-12-25 E01), ROS 侧据此决定 2D 位姿是否继续提供.
    virtual int elevatorPhase() const { return 0; }
    /// 电梯交接 / 绝对观测的诊断计数 (可从其它线程读).
    virtual ElevatorDiag elevatorDiag() const { return ElevatorDiag{}; }

    // 定位状态只有三种。原 RECOVERING 语义并入 INIT：未确认/重定位中。
    enum Status { INIT, LOCALIZED, LOST };
    virtual ~ILocalization() = default;
    virtual bool init(const std::string& config_path) = 0;
    virtual bool setMap(const std::string& map_name) = 0;
    /// 中立地图数据加载；ROS1 xzmap 适配层使用。
    virtual bool setMapData(const MapData& /*data*/) { return false; }
    /// 取消正在进行的 setMap；实现可在阶段间检查并提前返回。
    virtual void cancelSetMap() {}
    virtual void setInitPose(const PoseStamped& pose) = 0;
    virtual void onImu(const IMUSample& s) = 0;
    virtual void onLidar(const LidarFrame& f) = 0;
    // false 表示整帧已被入口丢弃，调用方不可将旧快照与本帧点云拼接发布。
    // 可选返回该帧去畸变后的完整 IMU 系扫描，避免发布层从原始点云重建。
    virtual bool processLidar(const LidarFrame& f, CloudType::Ptr* body = nullptr) {
        if (body) body->reset();
        onLidar(f);
        return true;
    }
    /// 可选: 轮式里程计 (运动先验, 默认忽略)
    virtual void onOdom(const PoseStamped& /*odom*/) {}
    /// 可选: 2D 激光高强回波点 (体质系, 已转 lidar 系; 默认忽略)
    virtual void onIntensityLandmarks(const std::vector<IntensityLandmarkPoint>& /*pts*/,
                                      double /*stamp*/) {}

    /// 相对位姿观测 (LIO 里程计): 只表达"相对上一帧走了多少", 不含绝对位置。
    /// 默认忽略 —— 非融合实现 (gicp/scan_context) 不受影响。
    virtual void onRelative(const PoseStamped& /*pose*/,
                            const Eigen::Matrix<double, 6, 6>& /*cov*/) {}

    /// 清空相对观测锚点 (重新进入定位模式时调用)
    virtual void resetRelativeAnchor() {}

    /// 当前融合实现名 ("direct" | "eskf"), 供上层判断 LIO 是否会被使用
    virtual std::string poseFusionName() const { return "direct"; }

    /// 是否支持轮式 odom (运动先验 / 位姿融合). 默认 false.
    /// 上层据此在 localization.odom_mode=fuse 但模块没有相应阶段时报警,
    /// 避免配置了 fuse 却静默不生效.
    virtual bool supportsOdom() const { return false; }
    virtual Status getStatus() = 0;
    virtual bool getPose(PoseStamped& out) = 0;

    /// 先验地图点云快照 (只读). 供 /global_map 等调试出口在定位模式下使用.
    /// 默认不支持; 支持的实现返回 false 时调用方应自行降级.
    virtual bool getMapCloud(PointVec& /*out*/) { return false; }
    /// 同上, 直接写进调用方复用的 CloudType (省 PointVec 中转 + makeShared 拷贝,
    /// 整图 124 MB 级的临时分配是堆碎片主因, 2026-11-29)。
    virtual bool getMapCloud(CloudType& /*out*/) { return false; }

    /// 地图自更新的 overlay 快照 / 会话地图快照 (调试出口, 默认不支持).
    virtual bool getOverlayCloud(PointVec& /*out*/) { return false; }
    virtual bool getSessionMapCloud(PointVec& /*out*/) { return false; }
    /// 1Hz 调试状态 (带格式的人可读 JSON): 状态/位姿/匹配/长走廊/开关/地图更新/内存。
    /// 供 /slam/debug/state 发布 —— 现场判断"当前拿什么图在匹配、哪些功能开着"用。
    virtual std::string debugStatsJson() { return ""; }
    /// 统一工作图 (底图 0.3 体素 + overlay), intensity = **当前** w (含本会话提交)
    virtual bool getWorkingMapCloud(PointVec& /*out*/) { return false; }
    /// 同上, 直接写进调用方复用的 CloudType (零中间拷贝)。
    virtual bool getWorkingMapCloud(CloudType& /*out*/) { return false; }
    /// 调试发布用的轻量版: 只出 x/y/z/intensity(=当前 w), 16 B/点。
    /// 统一工作图 (259 万点) 的 48 B 全字段云一次就 124 MB, 而调试端只用得到 4 个字段。
    virtual bool getWorkingMapCloudXI(pcl::PointCloud<pcl::PointXYZI>& /*out*/, float /*leaf*/ = 0.3f) {
        return false;
    }
    /// 工作图 revision: overlay 几何/权重有增删才 +1 (供调试话题限频重发)
    virtual uint64_t workingMapRevision() const { return 0; }

    /// 高频预测: 在 t 时刻给出位姿(基于最后校正 + 运动先验传播), 供高频输出.
    virtual bool predictAt(double /*t*/, PoseStamped& /*out*/) { return false; }

    /// 绝对约束 (GNSS/UWB/反光标/二维码): 地图系位姿 + 协方差 [rot(3),trans(3)]. 默认忽略.
    /// trusted=true 表示可信地标来源 (反光贴), 普通区域也允许弱轴/强锚修正.
    virtual void onAbsolute(const PoseStamped& /*pose*/, const Eigen::Matrix<double, 6, 6>& /*cov*/,
                            bool /*trusted*/ = true) {}

    /// 按需触发一次**全局重定位** (上层 /global_localization 用)。
    /// 默认空实现: 不支持全局检索的实现忽略即可。
    virtual void requestRelocalization() {}

    /// 运动先验的等效不确定度 (米/弧度). false = 实现未提供.
    /// 供上层把"估计器的不确定度"写进对外契约, 而不是用按状态分档的启发值.
    virtual bool priorUncertainty(double& /*xy_sigma*/, double& /*yaw_sigma*/) const {
        return false;
    }

    /// 位姿 + 协方差 (order: [rot(3), trans(3)]), 供下游(Nav2 等)使用.
    /// 默认实现忽略协方差, 返回 getPose.
    virtual bool getPoseWithCov(PoseStamped& out, Eigen::Matrix<double, 6, 6>& /*cov*/) {
        return getPose(out);
    }

    /// 匹配置信度/覆盖率 [0,1] (跨配准器统一口径). 默认 0 —— 不支持的实现可不管.
    /// 旧 xz_3d_slam 的 slam/info.matching_degree 就是这个 (等价于旧的 getFitness()).
    virtual double confidence() const { return 0.0; }

    /// 位姿融合诊断 (JSON; 未启用融合时返回空串)
    virtual std::string poseFusionDiagnostics() const { return std::string(); }
};

} // namespace rosiwit_slam
