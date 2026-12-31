// ============================================================================
// core_gateway.cpp — 与核心的唯一边界
//
// 单一职责: 所有"碰核心内部对象"的调用都从这里走, 并把锁语义收在一处:
//   * 输入热路径用 core_mu_; 结构操作 (重建/装载/改模式/导出) 用 core_excl_mu_;
//   * lane 投递 (runOnLane / runOnLaneWithDone / runOnLaneAndWait);
//   * 只读访问 (global map / grid / pose cov / matching ...) 的持锁版本。
// 调用方不应再直接使用 algo() 裸指针做结构操作。
// ============================================================================
#include "slam_algorithm.h"
#include "debug_json_cache.h"

#include <ros/package.h>

#include <yaml-cpp/yaml.h>
#include "slam_core/diagnostics.h"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/point_cloud2_iterator.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sys/stat.h>
#include <sys/types.h>
#include <thread>

#include "slam_core/slam_factory.h"
#include "slam_core/slam_pipeline.h"

namespace rosiwit_slam_ros1 {

using namespace rosiwit_slam;

namespace {
/// 结构锁的统一取法: wait_ms<0 阻塞; >=0 最多等这么久, 拿不到就放弃
bool lockExcl(std::timed_mutex& mu, int wait_ms, const char* what)
{
    if (wait_ms < 0) { mu.lock(); return true; }
    if (wait_ms == 0) {
        if (mu.try_lock()) return true;
    } else if (mu.try_lock_for(std::chrono::milliseconds(wait_ms))) {
        return true;
    }
    ROS_WARN("[slam_algo] core busy, '%s' skipped (structural op in progress)", what);
    return false;
}

/// core_mu_ 是**无超时**的互斥锁 (热路径只短暂持有, 但长操作占着它时原来的
/// lock_guard 会让调用线程无限等待)。结构操作一律有界获取, 拿不到就明确失败。
bool lockCore(std::mutex& mu, int wait_ms)
{
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(wait_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (mu.try_lock()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return mu.try_lock();
}
}  // namespace

bool SlamAlgorithm::runOnLane(
    const std::string& lane, std::string name,
    std::function<void(rosiwit_common::CancelToken)> job)
{
    if (!executor_) {
        ROS_WARN("[slam_algo] runOnLane('%s'): no executor injected", lane.c_str());
        return false;
    }
    rosiwit_common::JobOptions opt;
    opt.name = name;
    const rosiwit_common::JobId id =
        executor_->submit(lane, std::move(opt), std::move(job),
                          rosiwit_common::DoneFn());
    if (id == rosiwit_common::kInvalidJobId) {
        const auto st = executor_->stats();
        ROS_WARN("[slam_algo] runOnLane('%s', '%s') rejected: lane missing/full/stopping "
                 "(queued=%zu rejected=%lu)",
                 lane.c_str(), name.c_str(), st.queued,
                 static_cast<unsigned long>(st.rejected));
        return false;
    }
    return true;
}

bool SlamAlgorithm::runOnLaneWithDone(
    const std::string& lane, std::string name,
    std::function<void(rosiwit_common::CancelToken)> job,
    std::function<void(bool ok)> done)
{
    if (!executor_) {
        ROS_WARN("[slam_algo] runOnLaneWithDone('%s'): no executor injected", lane.c_str());
        if (done) done(false);
        return false;
    }
    rosiwit_common::JobOptions opt;
    opt.name = name;
    const rosiwit_common::JobId id = executor_->submit(
        lane, std::move(opt), std::move(job),
        [done = std::move(done)](rosiwit_common::JobId, bool ok) {
            if (done) done(ok);
        });
    if (id == rosiwit_common::kInvalidJobId) {
        const auto st = executor_->stats();
        ROS_WARN("[slam_algo] runOnLaneWithDone('%s','%s') rejected (queued=%zu rejected=%lu)",
                 lane.c_str(), name.c_str(), st.queued,
                 static_cast<unsigned long>(st.rejected));
        if (done) done(false);
        return false;
    }
    return true;
}

bool SlamAlgorithm::runOnLaneAndWait(
    const std::string& lane, std::string name,
    std::function<void(rosiwit_common::CancelToken)> job, int timeout_ms)
{
    if (!executor_) {
        ROS_WARN("[slam_algo] runOnLaneAndWait('%s'): no executor injected", lane.c_str());
        return false;
    }
    struct State {
        std::promise<bool> done;
        std::atomic<bool> body_ok{false};
    };
    auto st = std::make_shared<State>();
    auto fut = st->done.get_future();

    rosiwit_common::JobOptions opt;
    opt.name = name;
    const rosiwit_common::JobId id = executor_->submit(
        lane, std::move(opt),
        [st, job = std::move(job)](rosiwit_common::CancelToken token) {
            job(token);
            st->body_ok.store(true);
        },
        [st](rosiwit_common::JobId, bool ok) {
            // 执行完成/被取消/被丢弃 都会进这里, 保证等待方一定被唤醒
            try { st->done.set_value(ok); } catch (...) {}
        });
    if (id == rosiwit_common::kInvalidJobId) {
        const auto stats = executor_->stats();
        ROS_WARN("[slam_algo] runOnLaneAndWait('%s','%s') rejected (queued=%zu rejected=%lu)",
                 lane.c_str(), name.c_str(), stats.queued,
                 static_cast<unsigned long>(stats.rejected));
        return false;
    }
    if (fut.wait_for(std::chrono::milliseconds(timeout_ms)) != std::future_status::ready) {
        ROS_ERROR("[slam_algo] runOnLaneAndWait('%s','%s') timeout after %d ms",
                  lane.c_str(), name.c_str(), timeout_ms);
        return false;
    }
    return fut.get() && st->body_ok.load();
}

bool SlamAlgorithm::loadLocalizationMapData(const rosiwit_slam::MapData& data,
                                            uint64_t expect_generation) {
    std::lock_guard<std::timed_mutex> excl(core_excl_mu_);   // 允许等 (装载本来就是慢操作)
    std::lock_guard<std::mutex> lk(core_mu_);
    if (!algo_raw_) return false;
    if (expect_generation != core_generation_.load()) {
        ROS_WARN("[slam_algo] discard map load: core was reset during parse (gen %lu -> %lu)",
                 static_cast<unsigned long>(expect_generation),
                 static_cast<unsigned long>(core_generation_.load()));
        return false;
    }
    if (!algo_raw_->loadLocalizationMapData(data)) return false;
    // 装图成功后推进代次并清掉旧图排队帧; 已弹出等待 core_mu_ 的旧帧由
    // frontendLoop 持锁后按代次丢弃.
    discardPendingInput();
    ++core_generation_;
    return true;
}

namespace {
int pipelineModeCode(const std::string& mode) {
    if (mode == "mapping") return 1;
    if (mode == "localization") return 2;
    return 0;
}
}  // namespace

bool SlamAlgorithm::setCorePipelineMode(const std::string& mode, int wait_ms) {
    if (!lockExcl(core_excl_mu_, wait_ms, "setPipelineMode")) return false;
    std::lock_guard<std::timed_mutex> excl(core_excl_mu_, std::adopt_lock);
    std::lock_guard<std::mutex> lk(core_mu_);
    // 进建图 = 新会话: 丢掉积压输入, 别让新前端一启动就吃一整段历史 IMU。
    if (mode == "mapping") discardPendingInput();
    const bool ok = algo_raw_ && algo_raw_->setPipelineMode(mode);
    // 切图期间 core_mu_ 常被装载/重建长持: pipelineMode() 走缓存回退。这里必须同步
    // 更新缓存，否则切图刚结束的 20ms 心跳会把缓存的旧 "idle" 当成真实状态，
    // updateModeFromCore() 进而清空刚切好的 map_name/map_area。
    if (ok) cached_pipeline_mode_.store(pipelineModeCode(mode), std::memory_order_relaxed);
    return ok;
}

void SlamAlgorithm::cancelCoreMapLoad() {
    std::lock_guard<std::mutex> lk(core_mu_);
    if (algo_raw_) algo_raw_->cancelMapLoad();
}

bool SlamAlgorithm::exportCoreMapData(rosiwit_slam::MapData& out) {
    std::lock_guard<std::timed_mutex> excl(core_excl_mu_);
    std::lock_guard<std::mutex> lk(core_mu_);
    return algo_raw_ && algo_raw_->exportMapData(out);
}

bool SlamAlgorithm::getCoreGridMap(double resolution, rosiwit_slam::GridInfo& out) {
    std::lock_guard<std::timed_mutex> excl(core_excl_mu_);
    std::lock_guard<std::mutex> lk(core_mu_);
    return algo_raw_ && algo_raw_->getRealtimeGrid(resolution, out);
}

bool SlamAlgorithm::saveCoreGridMap(const std::string& pgm, const std::string& yaml,
                                    double resolution) {
    std::lock_guard<std::timed_mutex> excl(core_excl_mu_);
    std::lock_guard<std::mutex> lk(core_mu_);
    return algo_raw_ && algo_raw_->saveGridMap(pgm, yaml, resolution);
}

bool SlamAlgorithm::setCoreGridMapGenerator(const std::string& name) {
    std::lock_guard<std::timed_mutex> excl(core_excl_mu_);
    std::lock_guard<std::mutex> lk(core_mu_);
    return algo_raw_ && algo_raw_->setGridMapGenerator(name);
}

bool SlamAlgorithm::appendCoreMap(const std::string& path) {
    std::lock_guard<std::timed_mutex> excl(core_excl_mu_);
    std::lock_guard<std::mutex> lk(core_mu_);
    return algo_raw_ && algo_raw_->appendMap(path);
}

bool SlamAlgorithm::loadCoreMap(const std::string& path) {
    std::lock_guard<std::timed_mutex> excl(core_excl_mu_);
    std::lock_guard<std::mutex> lk(core_mu_);
    return algo_raw_ && algo_raw_->loadMap(path);
}

void SlamAlgorithm::requestRelocalization() {
    if (algo_raw_) algo_raw_->requestRelocalization();
}

bool SlamAlgorithm::getHighRatePose(double t, rosiwit_slam::PoseStamped& out) {
    if (algo_raw_) return algo_raw_->getHighRatePose(t, out);
    return false;
}

bool SlamAlgorithm::getOverlayCloud(rosiwit_slam::PointVec& out) {
    if (algo_raw_) return algo_raw_->getOverlayCloud(out);
    return false;
}

std::string SlamAlgorithm::motionQualityJson() {
    // io 线程的 0.1s 发布: 结构操作持锁期间不能排队, 本拍跳过即可.
    std::unique_lock<std::mutex> core_lk(core_mu_, std::try_to_lock);
    if (!core_lk.owns_lock()) return std::string();
    const auto* pipe = dynamic_cast<const rosiwit_slam::SlamPipeline*>(algo_raw_);
    return pipe ? pipe->motionQualityJson() : std::string();
}

std::string SlamAlgorithm::debugStatsJson() {
    // 持 core_mu_: 发布线程读核心对象期间, resetCore 可能正在换掉里面的模块 (原来不持锁, 是竞态)
    // 但这是调试输出, 不能用无限等待把 io 线程卡在存图/重建上; 忙时复用上一拍快照,
    // 不能返回空串 —— 否则 /slam/debug/state 会缺 localization/mapping, UI 显示成"定位中".
    std::string fresh;
    {
        std::unique_lock<std::mutex> core_lk(core_mu_, std::try_to_lock);
        if (core_lk.owns_lock() && algo_raw_) fresh = algo_raw_->debugStatsJson();
    }
    std::lock_guard<std::mutex> lk(debug_json_mu_);
    return keepLastCoreDebugJson(cached_debug_json_, fresh);
}

bool SlamAlgorithm::getSessionMapCloud(rosiwit_slam::PointVec& out) {
    std::unique_lock<std::mutex> core_lk(core_mu_, std::try_to_lock);
    if (!core_lk.owns_lock()) return false;
    if (algo_raw_) return algo_raw_->getSessionMapCloud(out);
    return false;
}

bool SlamAlgorithm::getWorkingMapCloud(rosiwit_slam::PointVec& out) {
    if (algo_raw_) return algo_raw_->getWorkingMapCloud(out);
    return false;
}

bool SlamAlgorithm::getWorkingMapCloud(rosiwit_slam::CloudType& out) {
    if (algo_raw_) return algo_raw_->getWorkingMapCloud(out);
    return false;
}

bool SlamAlgorithm::getWorkingMapCloudXI(pcl::PointCloud<pcl::PointXYZI>& out, float leaf) {
    if (algo_raw_) return algo_raw_->getWorkingMapCloudXI(out, leaf);
    return false;
}

uint64_t SlamAlgorithm::workingMapRevision() const {
    if (algo_raw_) return algo_raw_->workingMapRevision();
    return 0;
}

std::string SlamAlgorithm::dumpFlightRecorder(const std::string& reason) {
    return diag::FlightRecorder::instance().dump(reason);
}

bool SlamAlgorithm::getGlobalMap(PointVec& out) const {
    if (!algo_raw_) return false;
    return algo_raw_->getGlobalMap(out);
}

bool SlamAlgorithm::getGlobalMap(rosiwit_slam::CloudType& out) const {
    if (!algo_raw_) return false;
    return algo_raw_->getGlobalMap(out);
}

bool SlamAlgorithm::getGridInfo(GridInfo& out) const {
    if (!algo_raw_) return false;
    out = algo_raw_->getGridInfo();
    return true;
}

bool SlamAlgorithm::getCoreGlobalMap(PointVec& out) {
    std::lock_guard<std::timed_mutex> excl(core_excl_mu_);
    std::lock_guard<std::mutex> lk(core_mu_);
    return algo_raw_ && algo_raw_->getGlobalMap(out);
}

bool SlamAlgorithm::getRealtimeGrid(double resolution, std::shared_ptr<const GridInfo>& out) {
    // 2026-12-05 重写 (14004361 现场: 扩展建图一动车里程计发散)。
    // 以前: try_lock(core_excl_mu_) + lock(core_mu_) 把**整个过程**包住 ——
    //   里面要等栅格线程放锁 (mergeRealtimeWindow 持 m_grid_mu 拷整图)、再按值拷贝整张图
    //   (扩展建图 = 整张旧图 67 MB)。跟踪线程 (slam_fe) 每个 IMU 都要 core_mu_,
    //   于是每秒被这条线程锁住几百毫秒 -> 输入队列打满、IMU 成百地丢 (实测每秒只处理 28 个)。
    //   mode_switch(0) 里的 resetCore 只等 core_excl_mu_ 200ms, 也在这里失败过。
    // 现在: 核心锁内只取一个强引用句柄 (O(1)); 设变换 / 投请求 / 等结果全在锁外。
    //   句柄让地图管理器在核心重建之后仍存活; 重建过就按代号丢弃这一张 (旧会话的图, 不发)。
    std::shared_ptr<rosiwit_slam::IMapManager> mm;
    Eigen::Affine3d session_to_map = Eigen::Affine3d::Identity();
    uint64_t generation = 0;
    {
        std::lock_guard<std::mutex> core_lk(core_mu_);
        if (!algo_raw_) return false;
        generation = core_generation_.load();
        mm = algo_raw_->realtimeGridSource(&session_to_map);
    }
    if (!mm) return false;
    mm->setGridTransform(session_to_map);
    mm->requestRealtimeGrid(resolution);
    std::shared_ptr<const GridInfo> snap;
    if (!mm->pollRealtimeGrid(snap)) return false;
    if (generation != core_generation_.load()) return false;
    out = std::move(snap);
    return true;
}

bool SlamAlgorithm::getPoseCov(PoseStamped& out, Eigen::Matrix<double, 6, 6>& cov) const {
    std::lock_guard<std::mutex> core_lk(core_mu_);
    if (!algo_raw_) return false;
    return algo_raw_->getPoseCov(out, cov);
}

double SlamAlgorithm::getMatchingDegree() const {
    std::unique_lock<std::mutex> core_lk(core_mu_, std::try_to_lock);
    if (core_lk.owns_lock()) {
        const double v = algo_raw_ ? algo_raw_->getMatchingDegree() : 0.0;
        cached_matching_degree_.store(v, std::memory_order_relaxed);
        return v;
    }
    return cached_matching_degree_.load(std::memory_order_relaxed);
}

bool SlamAlgorithm::beginExtendMap(const MapData& prior, const GridInfo& prior_grid,
                                   const geometry_msgs::PoseWithCovarianceStamped& app_pose) {
    // App 给的是 base_footprint 位姿; 核心会话原点在 body(雷达/IMU), 先换算。
    PoseStamped init;
    if (!toCoreBodyPose(app_pose, /*zero_if_insane=*/true, /*force_z_zero=*/true, init)) return false;

    // 顺序很关键:
    //   1) resetCore() 重建模块并**注入安装外参** (applyMountToCore) —— 必须在
    //      切 mapping 之前, 否则前端拿未换算的点云初始化, 直接发散;
    //   2) 丢掉重建期间积压的输入帧;
    //   3) 挂旧图/初始位姿并切 mapping (核心内部还会再清一次同步缓存)。
    if (!resetCore()) {
        std::cout << "[slam_algo] beginExtendMap: resetCore failed" << std::endl;
        return false;
    }
    discardPendingInput();

    if (!lockExcl(core_excl_mu_, 5000, "beginExtendMap")) return false;
    std::lock_guard<std::timed_mutex> excl(core_excl_mu_, std::adopt_lock);
    if (!lockCore(core_mu_, 3000)) {
        std::cout << "[slam_algo] beginExtendMap: core_mu_ busy > 3s -> fail" << std::endl;
        return false;
    }
    std::lock_guard<std::mutex> core_lk(core_mu_, std::adopt_lock);
    if (!algo_raw_) return false;
    const bool ok = algo_raw_->beginExtendMapping(prior, prior_grid, init, config_path_);
    std::cout << "[slam_algo] beginExtendMap -> " << (ok ? "ok" : "failed")
              << " (init " << init.trans.x() << ", " << init.trans.y() << ")" << std::endl;
    return ok;
}


bool SlamAlgorithm::finalizeExtendMap(rosiwit_slam::MapMergeStats& out) {
    // 合并是"整图结构操作" (点云/关键帧重排 + 栅格作废), 与存图同一把结构锁。
    std::lock_guard<std::timed_mutex> excl(core_excl_mu_);
    std::lock_guard<std::mutex> core_lk(core_mu_);
    return algo_raw_ && algo_raw_->finalizeExtendMapping(out);
}

bool SlamAlgorithm::isExtending() const {
    std::lock_guard<std::mutex> core_lk(core_mu_);
    return algo_raw_ && algo_raw_->isExtending();
}

bool SlamAlgorithm::isMappingDiverged(std::string* why) const {
    std::lock_guard<std::mutex> core_lk(core_mu_);
    return algo_raw_ && algo_raw_->isMappingDiverged(why);
}

bool SlamAlgorithm::refineLoopsBeforeSave() {
    // 只拿结构锁: 批量精化可能持续十几分钟, 不能把前端热路径 (core_mu_) 一起挡住.
    std::lock_guard<std::timed_mutex> excl(core_excl_mu_);
    return algo_raw_ && algo_raw_->refineLoopsBeforeSave();
}

bool SlamAlgorithm::resetCore() {
    // 重建会替换核心内部对象: 必须与"装载地图/导出整图"互斥。
    // 200ms 拿不到就明确失败 (调用方是 ROS 服务线程, 不能在这里挂住 spinner)。
    if (!lockExcl(core_excl_mu_, 200, "resetCore")) return false;
    std::lock_guard<std::timed_mutex> excl(core_excl_mu_, std::adopt_lock);
    // core_mu_ 是**无超时**的互斥锁: 热路径只短暂持有, 但一旦有长操作占着它,
    // 原来的 lock_guard 会让调用线程无限等待 (设备上 /slam/mode_switch 卡死数分钟)。
    // 这里改成有界获取: 2s 拿不到就明确失败, 由调用方回报失败给 App。
    const bool core_locked = lockCore(core_mu_, 2000);
    if (!core_locked) {
        std::cout << "[slam_algo] resetCore: core_mu_ busy > 2s -> fail (不挂住调用线程)"
                  << std::endl;
        return false;
    }
    std::lock_guard<std::mutex> core_lk(core_mu_, std::adopt_lock);
    if (!algo_raw_) return false;
    ++core_generation_;   // 让"解析中"的地图装载作废
    // 先复位 latch/快照类状态, 免得重建后还带着上一轮的位姿
    {
        std::lock_guard<std::mutex> lk(out_mutex_);
        latest_ = SlamOutput();
        have_output_ = false;
    }
    {
        std::lock_guard<std::mutex> lk(debug_json_mu_);
        cached_debug_json_.clear();
    }
    // 旧实现切模式时会删掉建图/定位实例; 我们重建核心模块达到同样效果。
    const bool ok = algo_raw_->resetForNewMapping(config_path_);
    if (ok && mount_valid_) applyMountToCore();   // 重建后重新注入安装外参
    if (ok) cached_pipeline_mode_.store(0, std::memory_order_relaxed);
    std::cout << "[slam_algo] resetCore -> " << (ok ? "ok" : "unsupported/failed") << std::endl;
    return ok;
}

std::string SlamAlgorithm::pipelineMode() const {
    // 20ms 心跳调用: 结构操作长持 core_mu_ 时用缓存值, 不能把 io 线程卡住.
    std::unique_lock<std::mutex> core_lk(core_mu_, std::try_to_lock);
    if (core_lk.owns_lock()) {
        std::string m = algo_raw_ ? algo_raw_->getPipelineMode() : std::string();
        if (m != "mapping" && m != "localization") m = "idle";
        cached_pipeline_mode_.store(pipelineModeCode(m), std::memory_order_relaxed);
        return m;
    }
    switch (cached_pipeline_mode_.load(std::memory_order_relaxed)) {
        case 1: return "mapping";
        case 2: return "localization";
        default: return "idle";
    }
}

rosiwit_slam::ILocalization::Status SlamAlgorithm::localizationStatus() const {
    std::unique_lock<std::mutex> core_lk(core_mu_, std::try_to_lock);
    if (core_lk.owns_lock()) {
        const auto st = algo_raw_ ? algo_raw_->localizationStatus() : rosiwit_slam::ILocalization::LOST;
        cached_loc_status_.store(static_cast<int>(st), std::memory_order_relaxed);
        return st;
    }
    return static_cast<rosiwit_slam::ILocalization::Status>(
        cached_loc_status_.load(std::memory_order_relaxed));
}

bool SlamAlgorithm::priorUncertainty(double& xy_sigma, double& yaw_sigma) const {
    // 只用于日志展示: 锁忙返回 false 比阻塞 io 线程好.
    std::unique_lock<std::mutex> core_lk(core_mu_, std::try_to_lock);
    if (!core_lk.owns_lock() || !algo_raw_) return false;
    return algo_raw_->priorUncertainty(xy_sigma, yaw_sigma);
}

void SlamAlgorithm::applyMountToCore() {
    if (!algo_raw_ || !mount_valid_) return;
    algo_raw_->setMountExtrinsic(mount_r_bl_, mount_r_il_, mount_t_il_, mount_t_bl_);
}

} // namespace rosiwit_slam_ros1
