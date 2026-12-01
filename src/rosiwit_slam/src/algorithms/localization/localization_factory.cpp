// src/algorithms/localization/localization_factory.cpp
#include "algorithms/localization/localization_factory.h"
#include "algorithms/localization/matcher/gicp_matcher.h"
#include "algorithms/localization/matcher/pp_icp_matcher.h"
#include "algorithms/localization/matcher/p2p_icp_matcher.h"
#include "algorithms/localization/matcher/vgicp_matcher.h"
#include "algorithms/localization/matcher/ndt2d_matcher.h"
#include "algorithms/localization/matcher/lio_matcher.h"
#include <pcl/registration/gicp.h>
#ifdef ROSIWIT_USE_FAST_GICP
#include <fast_gicp/gicp/fast_gicp.hpp>
#endif
#include "algorithms/localization/local_map/global_map_provider.h"
#include "algorithms/localization/local_map/radius_submap_provider.h"
#include "algorithms/localization/local_map/keyframe_submap_provider.h"
#include "algorithms/localization/motion_prior/constant_velocity_prior.h"
#include "algorithms/localization/motion_prior/imu_motion_prior.h"
#include "algorithms/localization/motion_prior/ekf_motion_prior.h"
#include "algorithms/localization/global/scan_context_global_localizer.h"
#include "algorithms/localization/global/bbs_global_localizer.h"
#include "algorithms/localization/global/fpfh_ransac_global_localizer.h"
#include "algorithms/localization/global/triangle_desc_global_localizer.h"
#include "algorithms/localization/monitor/threshold_monitor.h"
#include "algorithms/localization/monitor/windowed_monitor.h"
#include "algorithms/localization/maintainer/overlay_map_maintainer.h"
#include "algorithms/localization/fusion/direct_pose_fusion.h"
#include "algorithms/localization/fusion/ekf_pose_fusion.h"

namespace rosiwit_slam {

std::unique_ptr<IScanMatcher> LocalizationFactory::createMatcher(const std::string& name) {
    if (name == "gicp")
        return std::make_unique<GicpMatcher>(
            std::make_unique<pcl::GeneralizedIterativeClosestPoint<PointType, PointType>>(),
            "gicp");
#ifdef ROSIWIT_USE_FAST_GICP
    if (name == "fast_gicp") {
        // fast_gicp: OpenMP 并行的协方差估计与逐轮线性化; 8xA55 整机过载, 限 4 线程
        auto eng = std::make_unique<fast_gicp::FastGICP<PointType, PointType>>();
        eng->setNumThreads(4);
        return std::make_unique<GicpMatcher>(std::move(eng), "fast_gicp");
    }
#endif
    if (name == "pp_icp")  return std::make_unique<PpIcpMatcher>();
    if (name == "p2p_icp") return std::make_unique<P2pIcpMatcher>();
    if (name == "vgicp")   return std::make_unique<VgicpMatcher>();
    if (name == "ndt2d")   return std::make_unique<Ndt2dMatcher>();
    if (name == "lio")     return std::make_unique<LioMatcher>();
    return nullptr;
}

std::unique_ptr<ILocalMapProvider> LocalizationFactory::createLocalMapProvider(const std::string& name) {
    if (name == "global")          return std::make_unique<GlobalMapProvider>();
    if (name == "radius_submap")   return std::make_unique<RadiusSubmapProvider>();
    if (name == "keyframe_submap") return std::make_unique<KeyframeSubmapProvider>();
    return nullptr;
}

std::unique_ptr<IMotionPrior> LocalizationFactory::createMotionPrior(const std::string& name) {
    if (name == "constant_velocity") return std::make_unique<ConstantVelocityPrior>();
    if (name == "imu")               return std::make_unique<ImuMotionPrior>();
    if (name == "imu_ekf")           return std::make_unique<EkfMotionPrior>();
    return nullptr;
}

std::unique_ptr<IGlobalLocalizer> LocalizationFactory::createGlobalLocalizer(const std::string& name) {
    if (name == "none")         return std::make_unique<NoGlobalLocalizer>();
    if (name == "scan_context") return std::make_unique<ScanContextGlobalLocalizer>();
    if (name == "bbs")          return std::make_unique<BbsGlobalLocalizer>();
    if (name == "fpfh_ransac")  return std::make_unique<FpfhRansacGlobalLocalizer>();
    if (name == "triangle_desc") return std::make_unique<TriangleDescGlobalLocalizer>();
    return nullptr;
}

std::unique_ptr<ILocalizationMonitor> LocalizationFactory::createMonitor(const std::string& name) {
    if (name == "threshold") return std::make_unique<ThresholdMonitor>();
    if (name == "windowed")  return std::make_unique<WindowedMonitor>();
    return nullptr;
}

std::unique_ptr<IMapMaintainer> LocalizationFactory::createMapMaintainer(const std::string& name) {
    if (name == "overlay") return std::make_unique<OverlayMapMaintainer>();
    return nullptr;
}

std::unique_ptr<IPoseFusion> LocalizationFactory::createPoseFusion(const std::string& name) {
    if (name == "direct" || name == "none") return std::make_unique<DirectPoseFusion>();
    if (name == "eskf")                     return std::make_unique<EkfPoseFusion>();
    return nullptr;
}

std::vector<std::string> LocalizationFactory::listMatchers()          { return {"gicp", "fast_gicp", "lio", "pp_icp", "p2p_icp", "vgicp", "ndt2d"}; }
std::vector<std::string> LocalizationFactory::listLocalMapProviders() { return {"global", "radius_submap", "keyframe_submap"}; }
std::vector<std::string> LocalizationFactory::listMotionPriors()      { return {"constant_velocity", "imu", "imu_ekf"}; }
std::vector<std::string> LocalizationFactory::listGlobalLocalizers()  { return {"none", "scan_context", "bbs", "fpfh_ransac", "triangle_desc"}; }
std::vector<std::string> LocalizationFactory::listMonitors()          { return {"threshold", "windowed"}; }
std::vector<std::string> LocalizationFactory::listMapMaintainers()    { return {"overlay"}; }
std::vector<std::string> LocalizationFactory::listPoseFusions()       { return {"direct", "eskf"}; }

} // namespace rosiwit_slam
