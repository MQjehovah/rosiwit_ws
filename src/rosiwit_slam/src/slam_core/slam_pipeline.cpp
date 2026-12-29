#include <pthread.h>
#include <sched.h>
#include <dirent.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <cstdlib>
#include <cstring>
#include "slam_core/slam_pipeline.h"
#include "algorithms/localization/motion_quality.h"
#include "slam_core/slam_factory.h"
#include "slam_core/debug_json.h"
#include "algorithms/map_store/voxel_map_store.h"
#include <yaml-cpp/yaml.h>
#include <iostream>
#include <fstream>
#include <algorithm>
#include <cmath>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <unordered_map>

#include "slam_core/point_xyzirgb.h"
#include "slam_core/voxel_downsample.h"
#include "slam_core/map_merge.h"

namespace rosiwit_slam {

namespace {
bool validLocalizationPose(const PoseStamped& pose) {
    return std::isfinite(pose.time) && pose.time >= 0.0 &&
           pose.trans.allFinite() && pose.rot.allFinite();
}

// SE3 组合/求逆: poseMul(a,b) = 先 b 后 a
PoseStamped poseMul(const PoseStamped& a, const PoseStamped& b) {
    PoseStamped c;
    c.time = b.time;
    c.rot = a.rot * b.rot;
    c.trans = a.rot * b.trans + a.trans;
    return c;
}
PoseStamped poseInv(const PoseStamped& p) {
    PoseStamped q;
    q.time = p.time;
    q.rot = p.rot.transpose();
    q.trans = -q.rot * p.trans;
    return q;
}
}  // namespace

// ==================== 后端 worker ====================

BackendWorker::BackendWorker(std::shared_ptr<IBackend> backend,
                             std::shared_ptr<IMapManager> map_mgr,
                             std::shared_ptr<ILoopClosure> loop,
                             std::shared_ptr<AnchorState> anchor)
    : m_backend(std::move(backend)),
      m_map_mgr(std::move(map_mgr)),
      m_loop(std::move(loop)),
      m_anchor(std::move(anchor)) {}

void BackendWorker::start() {
    if (m_thread) return;
    // body 捕获 self: 线程被放弃 (detach) 后, worker 状态仍由 shared_ptr 保活,
    // 不会出现"对象已析构、线程还在用 this"。
    auto self = shared_from_this();
    // 存活计数: stopAsync() 是 abandon 语义, 进程退出前要靠它做有界等待 (I6)
    auto inflight = &m_inflight;
    // 2026-12-05: 两条都是后台线程, 降优先级 —— 优化/入图/回环检测都不能和跟踪线程 (LIO) 平权
    m_thread.reset(new rosiwit_common::Thread("slam_be",
        [self, inflight](rosiwit_common::CancelToken token) {
            ++(*inflight);
            struct Dec {
                std::atomic<int>* p;
                ~Dec() { --(*p); }
            } dec{inflight};
            self->run(token);
        }, rosiwit_common::kNiceBackground));
    m_loop_thread.reset(new rosiwit_common::Thread("slam_be_loop",
        [self, inflight](rosiwit_common::CancelToken token) {
            ++(*inflight);
            struct Dec {
                std::atomic<int>* p;
                ~Dec() { --(*p); }
            } dec{inflight};
            self->runLoop(token);
        }, rosiwit_common::kNiceBackground));
}

void BackendWorker::push(BackendTask task, const KeyFrame& kf) {
    // 关键帧点云会进 transformPointCloud / ICP / 回环: 宽高必须有效 (见 ensureCloudDims)
    if (kf.cloud) ensureCloudDims(*kf.cloud);
    // 回环检测走独立队列/线程, 不进入主后端队列.
    if (task == BackendTask::LOOP_CLOSURE) {
        m_loop_queue.push(kf);   // 满时丢最旧 (Channel 内计数)
        return;
    }
    // OPTIMIZE 合并成一个 pending 标志; 只在从"未置位"变"置位"时投一条唤醒项,
    // 唤醒项本身不占语义 (worker 见到它只是继续循环, 队列空时再看标志).
    if (task == BackendTask::OPTIMIZE) {
        if (m_optimize_requested.exchange(true)) return;
        m_queue.push(BackendItem{BackendTask::OPTIMIZE, KeyFrame{}});
        return;
    }
    m_queue.push(BackendItem{task, kf});   // 满时丢最旧, 与历史行为一致
}

void BackendWorker::stopAsync() {
    // 不 join: 后端可能正卡在一次 optimize() 里, join 会把调用线程(ROS 服务线程)挂死。
    // abandon 会置取消位后 detach; 线程体只碰 shared 状态 (body 捕获了 self),
    // 所以这里可以安全地立刻返回。
    for (auto* th : {&m_thread, &m_loop_thread}) {
        if (*th) {
            (*th)->requestStop();
            (*th)->abandon();
            th->reset();     // 断开 "Thread -> body -> self -> Thread" 环
        }
    }
    m_queue.close();
    m_loop_queue.close();
}

void BackendWorker::run(rosiwit_common::CancelToken token) {
    // 每 10s 报一次队列增量: 上一次长优化期间丢了几个关键帧, 必须看得见 (I11)
    auto last_stats_log = std::chrono::steady_clock::now();
    rosiwit_common::ChannelStats prev_stats;
    while (!token.cancelled()) {
        // 5 分钟 checkpoint: 长航时/发散被杀时至少留下最近一段可恢复的地图。
        // 只在后端线程做, 不阻塞前端; saveMap 内部持地图锁, 与 addSubMap 串行。
        if (m_autosave_interval_s > 0.0 && m_map_mgr &&
            m_map_mgr->getRevision() > 0 && !m_autosave_path.empty()) {
            const auto now = std::chrono::steady_clock::now();
            const double elapsed =
                std::chrono::duration<double>(now - m_last_autosave).count();
            if (elapsed >= m_autosave_interval_s) {
                m_last_autosave = now;
                const bool ok = m_map_mgr->saveMap(m_autosave_path);
                std::cout << "[BackendWorker] autosave " << (ok ? "ok" : "FAILED")
                          << ": " << m_autosave_path
                          << " (interval=" << m_autosave_interval_s << "s)" << std::endl;
            }
        }
        auto item = m_queue.pop_for(std::chrono::milliseconds(10));
        if (item.has_value()) {
            if (item->task == BackendTask::ADD_KF && m_backend) {
                KeyFrame kf = item->kf;
                // 后端修正后, 新关键帧以原始前端位姿入队; 入图前叠加当前 frontier anchor,
                // 与已修正的旧关键帧/地图保持在同一个修正坐标系里.
                if (m_anchor) {
                    PoseStamped anchor;
                    bool have_anchor = false;
                    {
                        std::lock_guard<std::mutex> lk(m_anchor->mu);
                        if (m_anchor->have) { anchor = m_anchor->anchor; have_anchor = true; }
                    }
                    if (have_anchor) kf.pose = poseMul(anchor, kf.pose);
                }
                m_backend->addKeyFrame(kf);
                // 轮速因子开启时周期性优化: 原来只有回环接受才 requestOptimize,
                // 回环一关整个 pose graph (含轮速因子) 从不执行.
                if (m_backend->wantsPeriodicOptimize() &&
                    ++kf_since_optimize_ >= optimize_period_kf_) {
                    kf_since_optimize_ = 0;
                    m_optimize_requested.store(true);
                }
            } else if (item->task == BackendTask::MAP_SUBMAP && m_map_mgr) {
                m_map_mgr->addSubMap(item->kf);
            } else if (item->task == BackendTask::OPTIMIZE) {
                m_optimize_requested.store(true);
            }
            continue;   // 有新任务先消费, 保证 ADD_KF/MAP_SUBMAP 不因一次长时间优化而积压
        }
        if (m_queue.closed()) break;
        {
            const auto now = std::chrono::steady_clock::now();
            if (std::chrono::duration_cast<std::chrono::seconds>(now - last_stats_log).count() >= 10) {
                last_stats_log = now;
                const auto st = m_queue.stats();
                if (st.dropped_oldest != prev_stats.dropped_oldest ||
                    st.rejected_closed != prev_stats.rejected_closed) {
                    std::cout << "[BackendWorker] queue: dropped_oldest+"
                              << (st.dropped_oldest - prev_stats.dropped_oldest)
                              << " rejected+" << (st.rejected_closed - prev_stats.rejected_closed)
                              << " (total dropped=" << st.dropped_oldest << ")" << std::endl;
                }
                prev_stats = st;
            }
        }
        // 队列已空 (pop 超时): 这是唯一执行合并优化的地方
        if (m_optimize_requested.exchange(false)) {
            std::cout << "[BackendWorker] optimize (coalesced request)" << std::endl;
            optimizeAndPublishAnchor();
        }
    }
}

void BackendWorker::requestOptimize() { push(BackendTask::OPTIMIZE); }

void BackendWorker::runLoop(rosiwit_common::CancelToken token) {
    while (!token.cancelled()) {
        auto kf = m_loop_queue.pop_for(std::chrono::milliseconds(50));
        if (!kf.has_value()) {
            if (m_loop_queue.closed()) break;
            continue;
        }
        if (!m_loop) continue;

        // 与 optimize/anchor 更新互斥: 回环关键帧与回环库里的旧关键帧必须处于同一修正系.
        std::lock_guard<std::mutex> frame_lock(m_anchor_update_mu);
        PoseStamped backend_pose;
        if (m_backend && m_backend->getPoseById(kf->id, backend_pose)) {
            // 该帧已经进过后端(可能已被上一次优化修正): 直接用后端位姿,
            // 避免回环队列滞后时又按新 anchor 重建一次, 造成同一帧两套位姿.
            kf->pose = backend_pose;
        } else if (m_anchor) {
            PoseStamped anchor;
            bool have_anchor = false;
            {
                std::lock_guard<std::mutex> lk(m_anchor->mu);
                if (m_anchor->have) { anchor = m_anchor->anchor; have_anchor = true; }
            }
            if (have_anchor) kf->pose = poseMul(anchor, kf->pose);
        }

        // ScanContext 候选 + 2D 近距匹配验证只在这个线程里跑.
        m_loop->addKeyFrame(*kf);
        // 统一检测周期: 原来 30 kf 一次, 短暂回访/掉头环很容易在两次检测之间错过.
        // 15 kf 一次仍保持全局规则, 不针对任何区域.
        if (++m_loop_lc_keyframes % 15 != 0) continue;

        // 一次检测可以给出多个互相一致的回环约束 (同一回访的不同候选), 全部交给后端.
        bool any = false;
        std::vector<Constraint> loop_constraints = m_loop->detectConstraints(any);
        if (!any) {
            PoseStamped rel_pose;
            double cov = 0.0;
            std::string matched_id;
            if (m_loop->detect(rel_pose, cov, matched_id)) {
                Constraint c;
                c.from_kf = matched_id;
                c.to_kf = kf->id;
                c.relative_pose = rel_pose;
                c.cov = cov;
                loop_constraints.push_back(c);
                any = true;
            }
        }
        if (!any || !m_backend) continue;

        m_backend->addConstraints(loop_constraints);
        // 只请求优化, 由主 backend worker 串行执行 Ceres/map rebuild.
        requestOptimize();
    }
}

void BackendWorker::optimizeAndPublishAnchor() {
    std::lock_guard<std::mutex> frame_lock(m_anchor_update_mu);
    if (!m_backend) return;
    if (!m_backend->optimize()) return;
    std::vector<PoseStamped> corrected;
    if (!m_backend->getUpdatedPoses(corrected) || corrected.empty()) {
        // 优化已提交但取不到修正位姿时必须回滚，保持后端/地图/回环库同一坐标系。
        m_backend->rollbackLastOptimize();
        return;
    }
    if (!m_map_mgr) {
        m_backend->rollbackLastOptimize();
        return;
    }
    // 地图管理器可能因锚点跳变/时间匹配失败而拒绝本次修正. 只有它接受了重建, 才能把
    // 同一批修正位姿回写给 loop closure 和 anchor; 被拒绝时后端也回到优化前 ——
    // 后端/地图/回环库三方始终在同一坐标系, 下一次回环检测不会用两套位姿做匹配.
    const bool accepted = m_map_mgr->onBackendOptimized(corrected);
    if (!accepted) {
        m_backend->rollbackLastOptimize();
        return;
    }
    // 同一批修正位姿也要回写给 loop closure: 导出 xzmap 的关键帧位姿来自它,
    // 不回写就会和已修正的 map.pcd 不一致。
    if (m_loop) { m_loop->updatePoses(corrected); }
    PoseStamped anchor;
    if (m_map_mgr->getCorrectionAnchor(anchor) && m_anchor) {
        std::lock_guard<std::mutex> lk(m_anchor->mu);
        m_anchor->anchor = anchor;
        m_anchor->have = true;
    }
}

bool BackendWorker::refineAllLoops() {
    if (!m_loop || !m_backend || !m_map_mgr) return false;
    // 等回环队列排空: 回环线程把队列里的帧全部加进回环库 (有界等待, 超时也继续 ——
    // 批量精化用的是回环库里现有关键帧, 少几帧尾部的帧不影响)
    for (int i = 0; i < 600 && m_loop_queue.size() > 0; ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    // 与回环线程的加帧/检测、主后端线程的 optimize/anchor 更新互斥
    std::lock_guard<std::mutex> frame_lock(m_anchor_update_mu);
    const auto t0 = std::chrono::steady_clock::now();
    std::vector<Constraint> cons = m_loop->detectConstraintsBatch();
    if (cons.empty()) {
        std::cout << "[BackendWorker] batch loop refine: no consistent loops" << std::endl;
        return false;
    }
    std::cout << "[BackendWorker] batch loop refine: " << cons.size()
              << " consistent loops, final optimization" << std::endl;
    m_backend->addConstraints(cons);
    if (!m_backend->optimizeFinal()) {
        std::cout << "[BackendWorker] batch loop refine: final optimization FAILED, map unchanged" << std::endl;
        return false;
    }
    std::vector<PoseStamped> corrected;
    if (!m_backend->getUpdatedPoses(corrected) || corrected.empty()) {
        m_backend->rollbackLastOptimize();
        return false;
    }
    // 建图结束: 之后不再有新帧靠锚点续接, 这次修正不受单帧跳变门限限制
    if (!m_map_mgr->onBackendOptimized(corrected, /*final_pass=*/true)) {
        // 地图管理器拒绝重建时必须把后端位姿/约束回滚到优化前, 否则后端/地图/回环库
        // 长期处于两套坐标系 (普通优化路径在 optimizeAndPublishAnchor 已有同样处理)。
        m_backend->rollbackLastOptimize();
        std::cout << "[BackendWorker] batch loop refine: map manager rejected the rebuild, rolled back"
                  << std::endl;
        return false;
    }
    m_loop->updatePoses(corrected);
    PoseStamped anchor;
    if (m_map_mgr->getCorrectionAnchor(anchor) && m_anchor) {
        std::lock_guard<std::mutex> lk(m_anchor->mu);
        m_anchor->anchor = anchor;
        m_anchor->have = true;
    }
    std::cout << "[BackendWorker] batch loop refine done in "
              << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s"
              << std::endl;
    return true;
}

// 2026-12-02: Eigen .translate() 是**右乘**, `A.rotate(R); A.translate(t)` 得到的是
// x' = R(x+t) = Rx + Rt —— 平移被多旋一次。雷达安装 +90° 时, 扩展建图
// 的 initial_pose 平移被转了 90°, 点云/栅格相对位姿整体偏了米级 (AO3 实测 8 m)。
static Eigen::Affine3d rigidAffine(const Eigen::Matrix3d& R, const Eigen::Vector3d& t) {
    Eigen::Affine3d A = Eigen::Affine3d::Identity();
    A.linear() = R;
    A.translation() = t;
    return A;
}

SlamPipeline::~SlamPipeline() {
    if (m_backend_worker) m_backend_worker->stopAsync();
    stopLocalizationWorker();
}

bool SlamPipeline::waitForBackgroundIdle(int timeout_ms) {
    const std::shared_ptr<BackendWorker> worker = m_backend_worker;
    if (!worker) return true;
    // 顺序很重要: 先**叫停** (stopAsync 置取消位 + abandon, 不阻塞调用方),
    // 再在有限时间里等线程真的退出。以前只等不停 —— 线程在正常干活, 必然等满超时。
    worker->stopAsync();

    const auto t0 = std::chrono::steady_clock::now();
    const auto deadline = t0 + std::chrono::milliseconds(timeout_ms);
    while (worker->inflight() > 0) {
        if (std::chrono::steady_clock::now() > deadline) {
            std::cerr << "[SlamPipeline] backend still running after " << timeout_ms
                      << "ms (inflight=" << worker->inflight() << "), continue exit"
                      << std::endl;
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - t0).count();
    std::cout << "[SlamPipeline] backend idle after " << ms << " ms (clean exit)" << std::endl;
    return true;
}

void SlamPipeline::stopLocalizationWorker() {
    // 定位 worker 只处理帧, 不持有本对象之外的状态, 可以 join (最多等一个处理窗口)
    if (m_loc_worker) {
        m_loc_worker->requestStop();
        m_loc_worker->join();
        m_loc_worker.reset();
    }
    m_loc_buf.clear();
}

bool SlamPipeline::init(const std::string& config_path) {
    m_config_path = config_path;
    YAML::Node cfg;
    try {
        cfg = YAML::LoadFile(config_path);
    } catch (...) {
        return false;
    }

    const YAML::Node glob = cfg["global"];

    // 雷达 -> IMU 外参: 只从 global.extrinsics 读 (2026-12-09; 与建图前端、定位管线同一处配置,
    // 旧位置根节点 r_il/t_il 不再读)。外参一般从 TF 读取 (ROS2 层解析后写进 override YAML 的
    // 这一段), 没有 TF 时读到的是配置值。定位模式输出 body_cloud/world_cloud 时必须先把扫描
    // 转到 IMU 系, 否则倾斜安装的雷达会把点云/地图整体转歪 (实机 43 度倾斜安装就是这种情况)。
    const YAML::Node gext = glob ? glob["extrinsics"] : YAML::Node();
    const YAML::Node ext_r = gext ? gext["imu_lidar_rotation"] : YAML::Node();
    const YAML::Node ext_t = gext ? gext["imu_lidar_translation"] : YAML::Node();
    if (ext_r && ext_r.IsSequence() && ext_r.size() == 9) {
        Eigen::Matrix3d R;
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                R(r, c) = ext_r[r * 3 + c].as<double>();
            }
        }
        Eigen::Vector3d t = Eigen::Vector3d::Zero();
        if (ext_t && ext_t.IsSequence() && ext_t.size() == 3) {
            t << ext_t[0].as<double>(), ext_t[1].as<double>(),
                 ext_t[2].as<double>();
        }
        m_lidar_to_imu.setIdentity();
        m_lidar_to_imu.block<3, 3>(0, 0) = R.cast<float>();
        m_lidar_to_imu.block<3, 1>(0, 3) = t.cast<float>();
        m_lidar_to_imu_valid = true;
    }

    auto g = [&](const char* key) -> YAML::Node {
        if (glob && glob[key]) return glob[key];
        return cfg[key];
    };
    m_pipeline_name = g("pipeline").as<std::string>("custom_pipeline");
    // 默认由前端处理缺口标记；开启时由同步器提前丢弃缺口或覆盖不足的帧。
    setDropOnImuGap(g("drop_on_imu_gap").as<bool>(false));
    {
        const YAML::Node mapcfg = (glob && glob["map"]) ? glob["map"] : cfg["map"];
        if (mapcfg && mapcfg["enable_rgb"]) m_rgb_enabled = mapcfg["enable_rgb"].as<bool>(true);
    }

    const YAML::Node startup = g("startup_mode");
    const YAML::Node legacy_mode = g("pipeline_mode");
    std::string mode_str = (startup ? startup : legacy_mode).as<std::string>("idle");
    if (!startup && legacy_mode) {
        std::cerr << "[SlamPipeline] DEPRECATED: global.pipeline_mode; "
                     "use global.startup_mode" << std::endl;
    }
    if (mode_str == "mapping")          m_mode = PipelineMode::MAPPING;
    else if (mode_str == "localization") m_mode = PipelineMode::LOCALIZATION;
    // idle: 不建图也不定位 (接口层 SlamMode::FREE)。配置里请写 idle (mapping|localization|idle);
    // 历史配置里的 free 与 idle 同义, 解析器按"其它值一律 idle"处理。
    else                                m_mode = PipelineMode::IDLE;

    auto modules = (glob && glob["modules"]) ? glob["modules"] : cfg["modules"];
    if (!modules) return true;

    // ---- 定位模式: LIO 相对观测 (默认关闭 = 改造前行为) ----
    const YAML::Node lc = g("localization");
    if (lc) {
        m_use_lio_relative   = lc["use_lio_relative"].as<bool>(m_use_lio_relative);
        m_lio_rel_cov_trans  = lc["lio_rel_cov_trans"].as<double>(m_lio_rel_cov_trans);
        m_lio_rel_cov_rot    = lc["lio_rel_cov_rot"].as<double>(m_lio_rel_cov_rot);
        m_lio_frontend_hz    = lc["lio_frontend_hz"].as<double>(m_lio_frontend_hz);
    }

    std::string name;
    std::vector<std::string> module_errors;
    auto module_failed = [&](const std::string& key, const std::string& module_name) {
        module_errors.push_back(key + "=" + module_name);
        std::cerr << "[SlamPipeline] module '" << key << "' = '" << module_name
                  << "' unavailable or init failed" << std::endl;
    };

    auto createFrontend = [&](const std::string& key) {
        name = modules[key].as<std::string>("");
        if (name.empty()) return;
        m_frontend = SlamFactory::createFrontend(name);
        if (!m_frontend || !m_frontend->init(config_path)) {
            m_frontend.reset();
            module_failed(key, name);
        } else {
            m_frontend_name = name;
        }
    };
    auto createBackend = [&](const std::string& key) {
        name = modules[key].as<std::string>("");
        if (name.empty()) return;
        m_backend = std::shared_ptr<IBackend>(SlamFactory::createBackend(name));
        if (!m_backend || !m_backend->init(config_path)) {
            m_backend.reset();
            module_failed(key, name);
            return;
        }
        m_anchor = std::make_shared<AnchorState>();
        m_backend_worker = std::make_shared<BackendWorker>(m_backend, m_map_mgr, m_loop, m_anchor);
        if (m_mode == PipelineMode::MAPPING)
            m_backend_worker->setAutosave(300.0, "/tmp/rosiwit_slam_autosave_map.pcd");
        m_backend_worker->start();
    };
    auto createLoopClosure = [&](const std::string& key) {
        name = modules[key].as<std::string>("");
        if (name.empty()) return;
        auto loop = SlamFactory::createLoopClosure(name);
        if (!loop || !loop->init(config_path)) {
            module_failed(key, name);
            return;
        }
        m_loop = std::shared_ptr<ILoopClosure>(std::move(loop));
    };
    auto createLocalization = [&](const std::string& key) {
        name = modules[key].as<std::string>("");
        if (name.empty()) return;
        m_localization = SlamFactory::createLocalization(name);
        if (!m_localization || !m_localization->init(config_path)) {
            m_localization.reset();
            module_failed(key, name);
        }
    };
    auto createMapManager = [&](const std::string& key) {
        name = modules[key].as<std::string>("");
        if (name.empty()) return;
        m_map_mgr = std::shared_ptr<IMapManager>(SlamFactory::createMapManager(name));
        if (!m_map_mgr || !m_map_mgr->init(config_path)) {
            m_map_mgr.reset();
            module_failed(key, name);
        }
    };

    // map_manager 先建: 后端 worker 需要共享它.
    createMapManager("map_manager");
    createFrontend("frontend");
    // LIVO: IMU 直喂 + 不做 IMU 空洞丢帧 (前端自带 IMU 缓冲/预积分, 与上游行为一致)
    if (m_frontend && m_frontend_name == "fast_livo2_frontend") {
        m_direct_imu = true;
        setDropOnImuGap(false);
    }
    createLoopClosure("loop_closure");
    createLocalization("localization");
    // odom 单一开关只对带 motion_prior / pose_fusion 的实现有意义。
    // gicp_localization 只有 IMU 航迹推算, 配了 fuse 也不会生效 -> 明确告警
    // (不限定 startup_mode: 运行时 set_slam_mode 也能切到定位).
    if (m_localization && lc &&
        lc["odom_mode"] &&
        lc["odom_mode"].as<std::string>("none") == "fuse" &&
        !m_localization->supportsOdom()) {
        std::cerr << "[SlamPipeline] WARN: localization.odom_mode=fuse but the configured "
                     "localization module has no motion_prior/pose_fusion stage; use "
                     "modules.localization: localization_pipeline (or set odom_mode: none)"
                  << std::endl;
    }
    createBackend("backend");

    // 没有位姿图后端(例如数据集回放只开 map_manager)也要起 worker:
    // 关键帧的 MAP_SUBMAP 任务靠它送进 map_manager, 否则 /cloud_map 与 save_map 永远是空.
    if (!m_backend_worker && (m_backend || m_map_mgr)) {
        m_anchor = std::make_shared<AnchorState>();
        m_backend_worker = std::make_shared<BackendWorker>(m_backend, m_map_mgr, m_loop, m_anchor);
        if (m_mode == PipelineMode::MAPPING)
            m_backend_worker->setAutosave(300.0, "/tmp/rosiwit_slam_autosave_map.pcd");
        m_backend_worker->start();
    }
    // 建图模式: 自动检查点在 worker 启动前配置完成，避免首轮竞态。
    if (m_backend_worker && m_mode == PipelineMode::MAPPING) {
        std::cout << "[SlamPipeline] mapping autosave every 300s -> /tmp/rosiwit_slam_autosave_map.pcd"
                  << std::endl;
    }

    if (!module_errors.empty()) {
        std::cerr << "[SlamPipeline] init failed: configured module(s) could not be created:";
        for (const auto& e : module_errors) std::cerr << " " << e;
        std::cerr << std::endl;
        return false;
    }
    if (m_mode == PipelineMode::MAPPING && !m_frontend) {
        std::cerr << "[SlamPipeline] init failed: mapping mode requires modules.frontend" << std::endl;
        return false;
    }
    if (m_mode == PipelineMode::LOCALIZATION && (!m_localization || !m_map_mgr)) {
        std::cerr << "[SlamPipeline] init failed: localization mode requires "
                     "modules.localization and modules.map_manager" << std::endl;
        return false;
    }
    if (m_use_lio_relative) {
        if (!m_localization || m_localization->poseFusionName() == "direct") {
            std::cerr << "[SlamPipeline] WARN: localization.use_lio_relative=true but pose_fusion="
                      << (m_localization ? m_localization->poseFusionName() : std::string("none"))
                      << "; LIO observations would be ignored. Disabling LIO relative input."
                      << std::endl;
            m_use_lio_relative = false;
        } else if (m_frontend_name.empty()) {
            std::cerr << "[SlamPipeline] WARN: localization.use_lio_relative=true but "
                         "modules.frontend is not configured. Disabling LIO relative input."
                      << std::endl;
            m_use_lio_relative = false;
        }
    }
    if (m_use_lio_relative) {
        std::cout << "[SlamPipeline] localization LIO relative enabled: hz=" << m_lio_frontend_hz
                  << " cov_trans=" << m_lio_rel_cov_trans
                  << " cov_rot=" << m_lio_rel_cov_rot << std::endl;
        if (m_mode == PipelineMode::LOCALIZATION) createLioFrontend();
    }

    // Older standalone and ROS2 files still put vision at the root.
    const YAML::Node vision = glob && glob["vision"] ? glob["vision"] : cfg["vision"];
    if (vision && vision["enabled"].as<bool>(false)) {
        m_visual_cfg.enabled       = true;
        m_visual_cfg.assoc_dt = vision["assoc_dt"].as<double>(m_visual_cfg.assoc_dt);
        m_visual_cfg.vo_trans_noise = vision["vo_trans_noise"].as<double>(m_visual_cfg.vo_trans_noise);
        m_visual = std::make_unique<VisualConstraintSource>();
        m_visual->configure(m_visual_cfg);
        std::cout << "[SlamPipeline] vision loose-coupling enabled" << std::endl;
    }

    if (m_mode == PipelineMode::LOCALIZATION && m_map_mgr && m_localization) {
        std::string map_name = cfg["localization_map"].as<std::string>("");
        if (map_name.empty()) {
            std::cerr << "[SlamPipeline] localization mode requires localization_map" << std::endl;
            return false;
        }
        if (!map_name.empty()) {
            PoseStamped init; init.trans = V3D::Zero(); init.rot = M3D::Identity();
            init.time = -1.0;   // 无 init_pose 配置时走冷启动全局重定位
            if (cfg["init_pose"]) {
                auto p = cfg["init_pose"];
                init.time = 0.0;
                init.trans.x() = p["x"].as<double>(0.0);
                init.trans.y() = p["y"].as<double>(0.0);
                init.trans.z() = p["z"].as<double>(0.0);
            }
            if (!loadMapForLocalization(map_name, init)) return false;
        }
    }
    if (!m_loc_worker) {
        m_loc_buf.clear();   // 重建后不吃上一轮的残留帧
        m_loc_worker.reset(new rosiwit_common::Thread(
            "slam_loc", [this](rosiwit_common::CancelToken token) { localizationWorker(token); }));
    }
    return true;
}

void SlamPipeline::setMode(PipelineMode mode) {
    m_mode = mode;
    if (mode == PipelineMode::LOCALIZATION) {
        // 运行中从 mapping/free 切入定位时, 定位 worker 可能从未创建 (init 时
        // 只在启动即定位才建)。没有它, m_loc_buf 只进不出 —— 表现为永远 INIT。
        if (!m_loc_worker) {
            m_loc_worker.reset(new rosiwit_common::Thread(
                "slam_loc", [this](rosiwit_common::CancelToken token) {
                    localizationWorker(token);
                }));
            std::cout << "[SlamPipeline] localization worker started" << std::endl;
        }
        // 每一轮进入定位都用**新的** LIO 前端: 上一轮/建图留下的内部地图与位姿
        // 不能带进来 (plan Review Focus 5)。
        if (m_use_lio_relative) {
            createLioFrontend();
            // 跨模式的相对锚点必须显式清掉, 不能只靠跳变保护
            if (m_localization) m_localization->resetRelativeAnchor();
        }
        {
            std::lock_guard<std::mutex> lk(m_lio_imu_mu);
            m_lio_imu_buf.clear();
        }
        m_last_lio_feed_time = -1.0;
    } else {
        m_loc_buf.clear();
        {
            std::lock_guard<std::mutex> lk(m_lio_imu_mu);
            m_lio_imu_buf.clear();
        }
        m_last_lio_feed_time = -1.0;
        std::lock_guard<std::mutex> lk(m_lio_frontend_mu);
        m_lio_frontend.reset();
    }
}

void SlamPipeline::createLioFrontend() {
    std::lock_guard<std::mutex> lk(m_lio_frontend_mu);
    if (m_lio_frontend) return;
    if (m_frontend_name.empty() || m_config_path.empty()) {
        std::cerr << "[SlamPipeline] WARN: LIO frontend not configured; "
                     "localization LIO relative disabled" << std::endl;
        m_use_lio_relative = false;
        return;
    }
    auto fe = SlamFactory::createFrontend(m_frontend_name);
    if (!fe || !fe->init(m_config_path)) {
        std::cerr << "[SlamPipeline] WARN: LIO frontend '" << m_frontend_name
                  << "' init failed; localization LIO relative disabled" << std::endl;
        m_use_lio_relative = false;
        return;
    }
    m_lio_frontend = std::move(fe);
    std::cout << "[SlamPipeline] LIO frontend ready for localization ("
              << m_frontend_name << ")" << std::endl;
}

void SlamPipeline::onVisualOdometry(double time, const PoseStamped& vo_pose) {
    if (m_visual) m_visual->addVisualOdometry(time, vo_pose);
}

void SlamPipeline::onOdom(const PoseStamped& odom) {
    if (m_mode.load() == PipelineMode::LOCALIZATION && m_localization) m_localization->onOdom(odom);
    if (m_mode.load() == PipelineMode::MAPPING && m_frontend) m_frontend->onWheelOdom(odom);
}

void SlamPipeline::onRelative(const PoseStamped& pose,
                              const Eigen::Matrix<double, 6, 6>& cov) {
    if (m_mode.load() == PipelineMode::LOCALIZATION && m_localization) {
        auto* ground = dynamic_cast<GroundVoSink*>(m_localization.get());
        if (ground && ground->consumeGroundVo(pose, cov)) return;
        // LIO owns the legacy relative anchor when both streams are present.
        if (m_use_lio_relative) return;
        auto legacy = cov;
        if (legacy.isZero()) {
            legacy.topLeftCorner<3,3>().diagonal().setConstant(.035*.035);
            legacy.bottomRightCorner<3,3>().diagonal().setConstant(.05*.05);
        }
        m_localization->onRelative(pose, legacy);
    }
}

bool SlamPipeline::getHighRatePose(double t, PoseStamped& out) {
    if (m_mode.load() != PipelineMode::LOCALIZATION || !m_localization) return false;
    return m_localization_map_loaded.load() && m_localization->predictAt(t, out) &&
           validLocalizationPose(out);
}

bool SlamPipeline::getPoseCov(PoseStamped& out, Eigen::Matrix<double, 6, 6>& cov) {
    if (m_mode.load() != PipelineMode::LOCALIZATION || !m_localization) return false;
    return m_localization_map_loaded.load() && m_localization->getPoseWithCov(out, cov) &&
           validLocalizationPose(out);
}

void SlamPipeline::onAbsolute(const PoseStamped& pose, const Eigen::Matrix<double, 6, 6>& cov,
                              bool trusted) {
    if (m_mode.load() == PipelineMode::LOCALIZATION && m_localization) {
        m_localization->onAbsolute(pose, cov, trusted);
    }
}

void SlamPipeline::onIntensityLandmarks(const std::vector<IntensityLandmarkPoint>& pts,
                                        double stamp) {
    if (m_mode.load() == PipelineMode::LOCALIZATION && m_localization) {
        m_localization->onIntensityLandmarks(pts, stamp);
    }
}

void SlamPipeline::onVisualLoop(const std::string& from_id, const std::string& to_id,
                                const PoseStamped& rel, double cov) {
    if (!m_backend) return;
    m_backend->addConstraints({VisualConstraintSource::makeLoopConstraint(from_id, to_id, rel, cov)});
    pushBackendTask(BackendTask::OPTIMIZE);
}

bool SlamPipeline::loadMapForLocalization(const std::string& path, const PoseStamped& init_pose) {
    // 文件检查和地图管理器也可能提前失败，不能沿用上一张图的就绪状态。
    m_localization_map_loaded = false;
    if (!m_localization) return false;
    // 核心只接受 PCD/中立地图数据；xzmap 由 ROS1 适配层转成 MapData 后注入。
    std::ifstream pcd_probe(path);
    if (!pcd_probe.good()) {
        std::cout << "[SlamPipeline] no PCD map at " << path << std::endl;
        return false;
    }
    if (m_map_mgr && !m_map_mgr->loadMap(path)) {
        std::cout << "[SlamPipeline] PCD load failed: " << path << std::endl;
        return false;
    }
    if (!m_localization->setMap(path)) return false;
    // init_pose.time < 0 = "无初始位姿": 不 setInitPose, 走冷启动全局重定位。
    // (2026-10-17 实测: 这里曾无条件用伪造的 identity 位姿初始化 -> /switch_map
    //  不带 initpose 时从原点僵尸跟踪, fitness 0.74 既不判丢也不恢复)
    if (init_pose.time >= 0.0) {
        m_localization->setInitPose(init_pose);
    } else {
        std::cout << "[SlamPipeline] no init pose given: cold-start global relocalization"
                  << std::endl;
    }
    m_localization_map_loaded = true;
    return true;
}

void SlamPipeline::onImu(const IMUSample& s) {
    auto mode = m_mode.load();
    if (mode == PipelineMode::IDLE) return;
    if (mode == PipelineMode::LOCALIZATION) {
        // 定位模式: 融合层需要高频 IMU; LIO 前端也要 IMU, 但前端不是线程安全的,
        // 所以这里只入队, 由定位 worker 在喂雷达帧前消费 (只消费时刻不晚于本帧的样本)。
        if (m_localization) m_localization->onImu(s);
        if (m_use_lio_relative) {
            std::lock_guard<std::mutex> lk(m_lio_imu_mu);
            constexpr size_t kMaxImuBuffer = 2000;   // ~10s @200Hz
            if (m_lio_imu_buf.size() >= kMaxImuBuffer) m_lio_imu_buf.pop_front();
            m_lio_imu_buf.push_back(s);
        }
    } else {
        SlamBase::onImu(s);
        // LIVO 前端自己缓存/预积分 IMU: 像上游那样"收到就喂", 不要按包门控.
        // 门控会丢掉帧窗口覆盖不到的样本, 前端就可能整帧等 IMU 或吃陈旧 IMU.
        if (m_direct_imu && m_frontend) m_frontend->onImu(s);
    }
}

void SlamPipeline::onImage(const ImageFrame& f) {
    // 只转给前端；前端内部加锁缓存，后续在建图 worker 里与 LiDAR/IMU 同步。
    if (m_frontend) m_frontend->onImage(f);
}

void SlamPipeline::onLidar(const LidarFrame& f) {
    auto mode = m_mode.load();
    if (mode == PipelineMode::IDLE) return;
    if (mode == PipelineMode::LOCALIZATION) {
        // 只入队: GICP/重定位不能占用 sensor callback, 否则 IMU 会在 DDS/队列里
        // 积压, 匹配结束后再被积分一遍, 造成重复积分/过冲.
        m_loc_buf.push(LocFrame{std::move(f), std::chrono::steady_clock::now()});   // 满时丢最旧 (Channel 内计数)
        return;
    }
    SlamBase::onLidar(f);
}

namespace {
// 跟踪线程的实时优先级。systemd 单元用 LimitRTPRIO=40 放行 (xzrobot.service.d/10-slam-rt.conf, 见
// docs/runbooks/ros1_deploy_runbook.md §4.1); 没放行时 pthread_setschedparam 返回 EPERM。
constexpr int kTrackRTPriority = 40;

const char* schedPolicyName(int policy) {
    switch (policy) {
        case SCHED_FIFO: return "SCHED_FIFO";
        case SCHED_RR:   return "SCHED_RR";
        case SCHED_OTHER: return "SCHED_OTHER";
        case SCHED_BATCH: return "SCHED_BATCH";
        case SCHED_IDLE: return "SCHED_IDLE";
        default: return "unknown";
    }
}
} // namespace

void SlamPipeline::localizationWorker(rosiwit_common::CancelToken token) {
    // ★跟踪线程实时优先级 (2026-11-26): 整机 8 核过载 (load 10+, 相机/AI/录包),
    //   跟踪线程就绪后常被抢占 -> 单帧 200ms~1s、队列积压。它绝大多数时间在等雷达
    //   (条件变量阻塞), FIFO 只影响"它就绪时优先被调度", 不会空转饿死其他线程。
    //   结果**必须打日志** (2026-11-27): 之前失败是静默的 —— 单元 LimitRTPRIO=0,
    //   这段代码上线以来从来没生效过, 而日志里看不出来。以读回的调度策略为准。
    {
        sched_param sp{};
        sp.sched_priority = kTrackRTPriority;
        const int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
        int policy = -1;
        sched_param cur{};
        const bool have = (pthread_getschedparam(pthread_self(), &policy, &cur) == 0);
        if (have && (policy == SCHED_FIFO || policy == SCHED_RR)) {
            std::cout << "[SlamPipeline] tracking thread scheduling: " << schedPolicyName(policy)
                      << " prio=" << cur.sched_priority
                      << (rc == 0 ? "" : " (set call failed, thread was already realtime)") << std::endl;
        } else {
            sp.sched_priority = 0;
            pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
            nice(-5);
            std::cout << "[SlamPipeline] tracking thread scheduling: NOT realtime (pthread_setschedparam: "
                      << (rc != 0 ? std::strerror(rc) : std::string("no realtime policy read back"))
                      << "); need LimitRTPRIO>=" << kTrackRTPriority << " on the systemd unit"
                      << std::endl;
        }
    }
    while (!token.cancelled()) {
        // 有帧立即被唤醒; 超时只用来及时看到"模式变了/要停了"
        auto f = m_loc_buf.pop_for(std::chrono::milliseconds(50));
        if (!f.has_value()) {
            if (m_loc_buf.closed()) break;
            if (m_mode.load() != PipelineMode::LOCALIZATION) m_loc_buf.clear();
            continue;
        }
        if (m_mode.load() != PipelineMode::LOCALIZATION || !m_localization ||
            !m_localization_map_loaded.load()) continue;
        // 重定位/GICP 在 worker 线程执行，ROS spinner 仍能处理服务、TF、slam/info。
        handleLocalization(*f);
        // 跟踪线程创建的 OpenMP 工作线程**保持**继承来的实时优先级 (2026-11-27 修订): 它们是求解器
        // 并行队伍的成员, 降成普通调度后实时主线程就在栅栏处等一个非实时线程 —— 优先级白给
        // (num_threads=2 时一半的求解是它做的)。空闲时它们不会霸占 CPU: libgomp 默认是有限自旋后
        // futex 睡眠 (单元没有设 OMP_WAIT_POLICY=active / GOMP_SPINCOUNT=infinite)。
        // 跟踪线程不创建其它线程 (管线各线程都在初始化线程上建), 所以不会有别的线程继承实时优先级。
        // LIO 相对观测: 在输出之后跑, 避免把前端耗时压在本帧 S2M 输出路径上。
        updateLioRelative(f->frame);
    }
}

void SlamPipeline::updateLioRelative(const LidarFrame& f) {
    if (!m_use_lio_relative || !m_localization) return;
    if (m_mode.load() != PipelineMode::LOCALIZATION) return;
    if (!f.cloud || f.cloud->empty()) return;

    // 降频: 前端 CPU 超预算时只处理一部分帧 (默认 10 Hz = 与雷达同频)。
    // 用半周期容差, 避免 10Hz 雷达的正常时间抖动导致"隔帧丢弃"。
    if (m_lio_frontend_hz > 0.0 && m_last_lio_feed_time >= 0.0) {
        const double min_dt = 1.0 / m_lio_frontend_hz;
        if (f.end_time - m_last_lio_feed_time < 0.5 * min_dt) {
            ++m_lio_skipped;
            return;   // IMU 留在队列里, 下次喂帧时一起消费 (有界)
        }
    }
    std::lock_guard<std::mutex> fe_lk(m_lio_frontend_mu);
    if (!m_lio_frontend) return;

    const auto t0 = std::chrono::steady_clock::now();
    // 前端不是线程安全的: 所有调用都在本 worker 线程。
    // 只喂时刻 <= 本帧结束时刻的 IMU, 更晚的留给下一帧 (与建图路径同一时间窗约束)。
    {
        std::lock_guard<std::mutex> imu_lk(m_lio_imu_mu);
        while (!m_lio_imu_buf.empty() && m_lio_imu_buf.front().time <= f.end_time) {
            m_lio_frontend->onImu(m_lio_imu_buf.front());
            m_lio_imu_buf.pop_front();
        }
        // 防御: 时间戳异常/长时间无帧时也不能无界增长
        constexpr size_t kMaxImuBuffer = 2000;
        while (m_lio_imu_buf.size() > kMaxImuBuffer) m_lio_imu_buf.pop_front();
    }
    m_lio_frontend->onLidar(f);
    m_last_lio_feed_time = f.end_time;
    ++m_lio_feeds;

    PoseStamped lio;
    const bool have_lio = m_lio_frontend->getOdometry(lio);
    if (have_lio) {
        // 相对观测协方差: 顺序 rot3 -> trans3, 与 MatchResult::cov 一致
        Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Zero();
        cov.block<3, 3>(0, 0).diagonal().setConstant(m_lio_rel_cov_rot);
        cov.block<3, 3>(3, 3).diagonal().setConstant(m_lio_rel_cov_trans);
        // 时间基准: getOdometry 返回 m_last_lidar_time (即本帧 end_time), 不是"最新位姿"
        m_localization->onRelative(lio, cov);
    }
    {
        const double ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t0).count();
        static double ema = -1.0;
        ema = (ema < 0.0) ? ms : (0.9 * ema + 0.1 * ms);
        if (m_lio_feeds % 50 == 0) {
            std::cout << "[LioPerf] feeds=" << m_lio_feeds << " lio_ms_ema=" << ema
                      << " last_ms=" << ms << " odom_ok=" << (have_lio ? 1 : 0)
                      << " skipped=" << m_lio_skipped << " imu_pending=" << m_lio_imu_buf.size()
                      << std::endl;
        }
    }
}

void SlamPipeline::handleLocalization(const LocFrame& lf) {
    if (!m_localization) return;
    const LidarFrame& f = lf.frame;
    const auto t0 = std::chrono::steady_clock::now();
    // 帧龄: 这帧在 m_loc_buf 里等了多久 (入队 -> 开始处理)。≈0 = 跟得上; 接近/超过帧周期 = 在积压。
    const double age_ms = std::chrono::duration<double, std::milli>(t0 - lf.t_enqueue).count();
    if (!m_localization->processLidar(f)) return;
    // 单帧 S2M 端到端耗时 (含去畸变/局部图/配准/融合): 预算 100 ms
    {
        const double ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t0).count();
        static double ema = -1.0;
        static double age_ema = -1.0;
        static int n = 0;
        static uint64_t drop_seen = 0;   // 上次打印时的累计丢弃数
        ema = (ema < 0.0) ? ms : (0.9 * ema + 0.1 * ms);
        age_ema = (age_ema < 0.0) ? age_ms : (0.9 * age_ema + 0.1 * age_ms);
        if (++n % 50 == 0) {
            const rosiwit_common::ChannelStats st = m_loc_buf.stats();
            const uint64_t drop_total = st.dropped_oldest + st.dropped_newest;
            std::cout << "[LocPerf] frames=" << n << " s2m_ms_ema=" << ema
                      << " last_ms=" << ms << " queue=" << m_loc_buf.size()
                      << " age_ms_ema=" << age_ema
                      << " drop_total=" << drop_total << " drop_50=" << (drop_total - drop_seen) << std::endl;
            drop_seen = drop_total;
        }
    }

    if (!m_localization_map_loaded.load()) return;
    const ILocalization::Status st = m_localization->getStatus();
    const bool pose_usable = (st == ILocalization::LOCALIZED ||
                              st == ILocalization::INIT);

    // INIT 只有在已经取得有效快照时才输出；是否可信由核心
    // localizationStatus() 单独给出，ROS 层不再根据 state 二次猜健康状态。
    if (pose_usable) {
        SlamOutput out;
        if (!m_localization->getPose(out.pose) || !validLocalizationPose(out.pose)) return;
        out.state = SlamState::RUNNING;
        out.has_new_pose = true;
        if (f.cloud && !f.cloud->empty()) {
            CloudType::Ptr body_scan = f.cloud;
            if (m_lidar_to_imu_valid) {
                body_scan.reset(new CloudType());
                pcl::transformPointCloud(*f.cloud, *body_scan, m_lidar_to_imu);
            }
            CloudType::Ptr world_scan(new CloudType());
            Eigen::Affine3d T = Eigen::Affine3d::Identity();
            T.translate(out.pose.trans);
            T.rotate(out.pose.rot);
            pcl::transformPointCloud(*body_scan, *world_scan, T);
            out.world_cloud = world_scan;
            out.body_cloud = body_scan;
        }
        emitOutput(out);
        return;
    }

    // INIT/LOST: 仍输出最后有效位姿用于界面保持位置，避免“完全没数据”。
    SlamOutput loose;
    if (m_localization->getPose(loose.pose) && validLocalizationPose(loose.pose)) {
        loose.state = SlamState::LOST;
        loose.has_new_pose = true;
        if (f.cloud && !f.cloud->empty()) {
            CloudType::Ptr body_scan = f.cloud;
            if (m_lidar_to_imu_valid) {
                body_scan.reset(new CloudType());
                pcl::transformPointCloud(*f.cloud, *body_scan, m_lidar_to_imu);
            }
            CloudType::Ptr world_scan(new CloudType());
            Eigen::Affine3d T = Eigen::Affine3d::Identity();
            T.translate(loose.pose.trans);
            T.rotate(loose.pose.rot);
            pcl::transformPointCloud(*body_scan, *world_scan, T);
            loose.world_cloud = world_scan;
            loose.body_cloud = body_scan;
        }
        emitOutput(loose);
    }
}

bool SlamPipeline::onSyncedPackage(const SyncPackage& pkg, SlamOutput& out) {
    // 模式切换后, SlamBase 里可能还残留上一种模式已同步的包;
    // 定位模式绝不能继续喂建图前端.
    if (m_mode.load() != PipelineMode::MAPPING) return false;
    return handleMapping(pkg, out);
}

// ==================== 后端任务入口 ====================

void SlamPipeline::pushBackendTask(BackendTask task, const KeyFrame& kf) {
    if (m_backend_worker) { m_backend_worker->push(task, kf); return; }
    // 2026-12-02 诊断: 后台 worker 不在就会静默丢掉关键帧
    // -> 地图只有一帧、栅格全灰 (实测 obs=1 横盘)。
    const int n = ++m_backend_null_drop_n;
    if (n <= 5 || n % 200 == 0) {
        std::cerr << "[Map] backend worker NULL -> keyframe dropped (total=" << n << ")" << std::endl;
    }
}

// ==================== 建图管线 ====================

void SlamPipeline::noteMappingOdometry(const PoseStamped& odom) {
    // 前端状态物理上不可能 (速度超上限 / 非有限) -> 本会话锁存为发散, 只报警。
    // 现场教训 (14004361): 跟踪线程被打爆 -> IMU 断流 -> 末端速度 -1500 m/s, 位姿跑到 24 km 外。
    if (m_mapping_latch.feed(odom)) {
        std::cerr << "[SlamPipeline] MAPPING DIVERGED: " << m_mapping_latch.describe()
                  << " | 本会话的位姿/点云不可信, 不会并入旧图 (扩展建图保存将被拒绝)" << std::endl;
    }
}

bool SlamPipeline::isMappingDiverged(std::string* why) const {
    if (!m_mapping_latch.diverged()) return false;
    if (why) *why = m_mapping_latch.describe();
    return true;
}

bool SlamPipeline::handleMapping(const SyncPackage& pkg, SlamOutput& out) {
    if (!m_frontend) return false;
    // m_direct_imu: IMU 已在 onImu 里实时喂给前端 (LIVO), 这里不能再喂一遍.
    if (!m_direct_imu) {
        for (const auto& imu : pkg.imus) m_frontend->onImu(imu);
    }
    m_frontend->onLidar(pkg.frame);

    PoseStamped odom;
    if (!m_frontend->getOdometry(odom)) return false;
    noteMappingOdometry(odom);
    // 扩展建图: 首帧标定 map<-会话 并注入旧图关键帧, 必须早于本会话关键帧入回环/后端
    if (m_extending.load()) {
        PoseStamped session_pose_world = odom;
        if (m_anchor) {
            std::lock_guard<std::mutex> lk(m_anchor->mu);
            if (m_anchor->have) session_pose_world = poseMul(m_anchor->anchor, odom);
        }
        seedExtendPriorKeyFrames(session_pose_world);
    }

    KeyFrame kf;
    if (m_frontend->getKeyFrame(kf)) {
        // 长航时/末端积压时, 极少数关键帧会带明显发散的位姿; 一帧就能把
        // 地图拉出几千米. 入后端/地图前做一次物理门限过滤.
        // 2026-12-16: 会话一旦被锁存为发散 (noteMappingOdometry: 速度超物理上限), 之后再出的关键帧
        // 一律不入后端/回环库/地图. 以前只靠 "与上一帧相距 <= 5m" 过滤, 而发散后前端以 5m/s
        // 匀速漂移、每帧 3m, 全部通过了过滤: 140004361 末尾 IMU 断流后的 ~200 个关键帧
        // 带着真实点云被放到几百米外, 存图前的批量回环精化又把它们往回拉, 整段末端轨迹被带偏.
        const bool pose_sane = !m_mapping_latch.diverged() &&
                               kf.pose.trans.allFinite() && kf.pose.rot.allFinite() &&
                               std::fabs(kf.pose.trans.z()) <= 50.0;
        bool kf_ok = pose_sane;
        bool stale_gate_reject = false;
        if (kf_ok && m_have_map_kf) {
            const double dp = (kf.pose.trans - m_last_map_kf.trans).norm();
            const double dr = Eigen::AngleAxisd(
                kf.pose.rot * m_last_map_kf.rot.transpose()).angle();
            // 关键帧按距离生成, 正常相邻关键帧步长 1.0~1.1 m (整包 p99.9 = 1.12 m); 前端漂移时
            // 每步 3 m 也能通过原来的 5 m 门限, 这里收紧到 2.5 m.
            if (dp > 2.5 || dr > 1.2) { kf_ok = false; stale_gate_reject = true; }
        }
        if (!kf_ok) {
            // 每轮会话重新计数 (原来是函数级 static: 跑久了"前 10 条"额度用光后
            // 再也不打印, 设备上关键帧全被丢却一条日志都没有)
            if (++m_kf_skip_log <= 10 || m_kf_skip_log % 50 == 0) {
                std::cerr << "[Map] skip divergent keyframe z=" << kf.pose.trans.z()
                          << " p=" << kf.pose.trans.transpose()
                          << " (total=" << m_kf_skip_log << ")" << std::endl;
            }
            // 一次关键帧跳变后 m_last_map_kf 不更新, 后续正常帧会一直超过 2.5m 被永久拒绝
            // (v2 实测丢了尾段 150 帧). 若未触发发散锁存且连续 5 帧都是参考帧过期,
            // 重设参考帧到当前帧, 防止后续关键帧被饿死.
            if (stale_gate_reject && pose_sane && ++m_kf_stale_reject >= 5) {
                std::cerr << "[Map] re-seed last map keyframe after "
                          << m_kf_stale_reject << " consecutive stale-gate rejections"
                          << std::endl;
                m_last_map_kf = kf.pose;
                m_have_map_kf = true;
                m_kf_stale_reject = 0;
            }
        } else {
            m_kf_stale_reject = 0;
            m_last_map_kf = kf.pose;
            m_have_map_kf = true;
            ++m_frame_count;
            // 后端: 异步入队, 不阻塞前端
            if (m_backend) pushBackendTask(BackendTask::ADD_KF, kf);
            // 地图管理 + ScanContext/ICP 全部移到 backend worker:
            // 前端 work 组只负责传感器/前端/TF, 不能被地图锁或 ICP 拖住.
            if (m_map_mgr) pushBackendTask(BackendTask::MAP_SUBMAP, kf);
            // 视觉松耦合: 关键帧注册 + 相邻关键帧 VO between 因子入图
            if (m_visual) {
                m_visual->addKeyframe(kf.id, kf.timestamp);
                std::vector<Constraint> vcs = m_visual->popBetweenConstraints();
                if (!vcs.empty() && m_backend) m_backend->addConstraints(vcs);
            }

            // 回环检测 + ICP 在 backend worker 中异步执行, 每 30 个关键帧检测一次.
            if (m_loop) pushBackendTask(BackendTask::LOOP_CLOSURE, kf);
        }
    }

    // 不再按关键帧数周期性触发后端优化/整图重建。
    // 无回环时 Ceres 优化不会改变任何位姿 (loop=0, cost≈0, max_dt=0), 但
    // PcdMapManager::onBackendOptimized 会用全部 submaps_ 重建整张地图
    // (O(N)、持地图锁), 长图到 300+ 关键帧时会卡住前端, 在空地导致失锁。
    // 回环线程检测到真实回环时会自己 requestOptimize() (见 BackendWorker::runLoop)。
    // 关键帧点云仍由 MAP_SUBMAP 任务增量并入 global_map_, 不影响 save_map。

    out.body_cloud = out.world_cloud = nullptr;
    out.rgb_world_cloud.reset();
    m_frontend->getClouds(out.body_cloud, out.world_cloud);
    if (out.body_cloud) ensureCloudDims(*out.body_cloud);
    if (out.world_cloud) ensureCloudDims(*out.world_cloud);
    if (m_frontend) {
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr rgb;
        if (m_frontend->getRGBCloud(rgb)) {
            out.rgb_world_cloud = rgb;
            if (out.rgb_world_cloud) ensureCloudDims(*out.rgb_world_cloud);
        }
    }

    // 实时回环修正: 后端优化后, 把输出位姿/轨迹与 world_cloud 平移到修正坐标系(A∘R),
    // 使 odom/tf/path 与重建后的地图一致, 回环瞬间可看到"拉回"。
    PoseStamped anchor;
    bool have_anchor = false;
    if (m_anchor) {
        std::lock_guard<std::mutex> lock(m_anchor->mu);
        if (m_anchor->have) { anchor = m_anchor->anchor; have_anchor = true; }
    }
    out.pose = poseMul(anchor, odom);
    out.pose.vel = anchor.rot * odom.vel;
    out.odom_pose = odom;
    out.map_T_odom = anchor;
    out.has_odom_pose = true;
    if (have_anchor && out.world_cloud && !out.world_cloud->empty()) {
        Eigen::Affine3d T = Eigen::Affine3d::Identity();
        T = rigidAffine(anchor.rot, anchor.trans);
        CloudType::Ptr w(new CloudType());
        pcl::transformPointCloud(*out.world_cloud, *w, T);
        out.world_cloud = w;
        if (out.rgb_world_cloud && !out.rgb_world_cloud->empty()) {
            pcl::PointCloud<pcl::PointXYZRGB>::Ptr rgb_anchor(new pcl::PointCloud<pcl::PointXYZRGB>());
            pcl::transformPointCloud(*out.rgb_world_cloud, *rgb_anchor, T);
            out.rgb_world_cloud = rgb_anchor;
        }
    }
    out.state = SlamState::RUNNING;
    out.has_new_pose = true;
    // 扩展建图: 新会话在自身坐标系建图 (前端没有"从给定位姿开始"的接口),
    // 对外统一叠加 (map <- 会话) 变换, 让 App/RViz 看到的位姿/点云与旧图同系。
    // 第一帧位姿未必是单位阵 (前端世界系可能重力对齐/带安装姿态), 用
    // init ∘ first^{-1} 标定一次, 保证第一帧对外就是 App 给的初始位姿。
    if (m_extending.load()) {
        PoseStamped T;
        {
            std::lock_guard<std::mutex> lk(m_extend_mu);
            if (!m_extend_have_corr) {
                m_extend_corr = poseMul(m_extend_init, poseInv(out.pose));
                m_extend_have_corr = true;
                std::cout << "[SlamPipeline] extend mapping: session->map calibrated: init=("
                          << m_extend_init.trans.x() << ", " << m_extend_init.trans.y()
                          << ") first=(" << out.pose.trans.x() << ", " << out.pose.trans.y()
                          << ", " << std::atan2(out.pose.rot(1, 0), out.pose.rot(0, 0))
                          << " rad)" << std::endl;
            }
            T = m_extend_corr;
        }
        out.pose = poseMul(T, out.pose);
        out.pose.vel = T.rot * out.pose.vel;
        out.map_T_odom = poseMul(T, out.map_T_odom);
        Eigen::Affine3d A = Eigen::Affine3d::Identity();
        A = rigidAffine(T.rot, T.trans);
        if (out.world_cloud && !out.world_cloud->empty()) {
            CloudType::Ptr w(new CloudType());
            pcl::transformPointCloud(*out.world_cloud, *w, A);
            out.world_cloud = w;
        }
        if (out.rgb_world_cloud && !out.rgb_world_cloud->empty()) {
            pcl::PointCloud<pcl::PointXYZRGB>::Ptr rgb(new pcl::PointCloud<pcl::PointXYZRGB>());
            pcl::transformPointCloud(*out.rgb_world_cloud, *rgb, A);
            out.rgb_world_cloud = rgb;
        }
    }
    // 只有真正带色的前端 (LIVO) 才累积彩色图; 纯 LIO 前端没有颜色,
    // 不能在运行期把每帧 world_cloud 都当灰度点攒起来 (见 accumulateRgbMap 注释).
    if (out.rgb_world_cloud && !out.rgb_world_cloud->empty()) {
        accumulateRgbMap(out.rgb_world_cloud);
    } else if (m_rgb_enabled) {
        m_rgb_gray_fallback.store(true);
    }
    return true;
}

void SlamPipeline::resetRgbMap() {
    std::lock_guard<std::mutex> lock(m_rgb_map_mu);
    m_rgb_acc.reset();
    m_rgb_map_raw = 0;
    m_rgb_map_frames = 0;
    m_rgb_gray_fallback.store(false);
}

void SlamPipeline::accumulateRgbMap(const pcl::PointCloud<pcl::PointXYZRGB>::Ptr & rgb) {
    if (!m_rgb_enabled || !rgb || rgb->empty()) return;
    constexpr float kMaxAbs = 1000.0f;   // 丢弃明显跑飞的点 (发散早期)
    // 增量并入彩色体素表: 每帧只 O(本帧点数), 不再保留原始点云/全图降采样.
    // 之前每 0.5Hz 追加 world_cloud (12k 点), 攒到 6M~12M 后在跟踪线程持 core_mu_
    // 做整图 hash 重建, ARM 上 4~6s -> 队列丢 600+ 帧 IMU -> 建图发散.
    static int rgb_call = 0;
    if (++rgb_call % 20 != 0) return;   // 0.5Hz, 与旧累积节奏一致
    std::lock_guard<std::mutex> lock(m_rgb_map_mu);
    if (!m_rgb_acc) m_rgb_acc.reset(new VoxelAccumulatorRGB(kRgbMapLeaf));
    size_t added = 0;
    for (const auto & p : rgb->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {continue;}
        if (std::fabs(p.x) > kMaxAbs || std::fabs(p.y) > kMaxAbs || std::fabs(p.z) > kMaxAbs) {
            continue;
        }
        m_rgb_acc->addPoint(p.x, p.y, p.z, p.r, p.g, p.b);
        ++added;
    }
    if (added == 0) return;
    m_rgb_map_raw += added;
    ++m_rgb_map_frames;
}

// 2026-12-01 修复: w 轻量云一直没有转发到定位管线 (基类默认返回 false),
// 现场后果: /slam/debug/overlay_map 永远走 getGlobalMap fallback, intensity ≠ w。
bool SlamPipeline::getWorkingMapCloudXI(pcl::PointCloud<pcl::PointXYZI>& out, float leaf) {
    if (m_localization) return m_localization->getWorkingMapCloudXI(out, leaf);
    return false;
}

bool SlamPipeline::getGlobalMap(PointVec& out) {
    // 扩展建图会话中: 旧图 + 变换后的会话图 (未 finalize 时 map_manager 里只有会话图)
    if (m_extending.load()) {
        CloudType::Ptr merged;
        bool finalized = false;
        { std::lock_guard<std::mutex> lk(m_extend_mu); finalized = m_extend_finalized; }
        if (finalized) { out.clear(); return m_map_mgr->getGlobalMap(out) && !out.empty(); }   // 2026-12-02 B-I1
        if (buildExtendedPreviewCloud(merged) && merged && !merged->empty()) {
            out.clear();
            out.reserve(merged->size());
            for (const auto& p : merged->points) out.push_back(p);
            return true;
        }
    }
    if (m_mode == PipelineMode::LOCALIZATION) {
        // 定位模式: map_manager 里只有建图期缓存, 先验图在定位管线里
        if (m_map_mgr && m_map_mgr->getGlobalMap(out) && !out.empty()) return true;
        if (m_localization && m_localization->getMapCloud(out) && !out.empty()) return true;
        return false;
    }
    // mapping: 优先发布后端修正版全局地图(map_manager 关键帧重建), 使回环修正实时可见
    if (m_mode == PipelineMode::MAPPING && m_map_mgr) {
        PointVec m;
        if (m_map_mgr->getGlobalMap(m) && !m.empty()) {
            if (m_extending.load()) {
                // 扩展建图: map_manager 里只有**会话系**的图, 对外必须变换到地图系,
                // 否则与 /slam/debug/overlay_map (地图系) 对不上 (2026-12-01 实测)。
                PoseStamped T;
                {
                    std::lock_guard<std::mutex> lk(m_extend_mu);
                    T = m_extend_have_corr ? m_extend_corr : m_extend_init;
                }
                Eigen::Affine3d A = Eigen::Affine3d::Identity();
                A = rigidAffine(T.rot, T.trans);
                out.clear();
                out.reserve(m.size());
                for (const auto& p : m) {
                    const V3D w = A * V3D(p.x, p.y, p.z);
                    PointType q;
                    q.x = static_cast<float>(w.x());
                    q.y = static_cast<float>(w.y());
                    q.z = static_cast<float>(w.z());
                    out.push_back(q);
                }
                return true;
            }
            out = std::move(m);
            return true;
        }
    }

    if (m_frontend) return m_frontend->getGlobalMap(out);
    if (m_map_mgr) return m_map_mgr->getGlobalMap(out);
    return false;
}

bool SlamPipeline::getOverlayCloud(PointVec& out) {
    if (m_mode.load() != PipelineMode::LOCALIZATION || !m_localization) return false;
    return m_localization->getOverlayCloud(out);
}

bool SlamPipeline::getWorkingMapCloud(PointVec& out) {
    if (m_mode.load() != PipelineMode::LOCALIZATION || !m_localization) return false;
    return m_localization->getWorkingMapCloud(out);
}

bool SlamPipeline::getGlobalMap(CloudType& out) {
    // 定位模式: 直接拷进调用方复用的 CloudType (省 PointVec 中转 + makeShared 拷贝)
    if (m_mode.load() == PipelineMode::LOCALIZATION && m_localization &&
        m_localization->getMapCloud(out) && !out.empty()) {
        return true;
    }
    // 建图模式 / 不支持共享出口: 退回 PointVec 路径 (一次性, 建图期本来就在变)
    PointVec pts;
    if (!getGlobalMap(pts) || pts.empty()) return false;
    out.points = std::move(pts);
    out.width = static_cast<uint32_t>(out.points.size());
    out.height = 1;
    out.is_dense = true;
    return !out.empty();
}

bool SlamPipeline::getWorkingMapCloud(CloudType& out) {
    if (m_mode.load() != PipelineMode::LOCALIZATION || !m_localization) return false;
    return m_localization->getWorkingMapCloud(out);
}

uint64_t SlamPipeline::workingMapRevision() const {
    return m_localization ? m_localization->workingMapRevision() : 0;
}

std::string SlamPipeline::motionQualityJson() const {
    if (m_mode.load() != PipelineMode::LOCALIZATION) return {};
    const auto* source = dynamic_cast<const GroundVoSink*>(m_localization.get());
    return source ? source->motionQualityJson() : std::string();
}

std::string SlamPipeline::debugStatsJson() {
    // /slam/debug/state 的核心部分 (2026-12-06): { "localization": {...}, "mapping": {...} }。
    // 接口层用 reindentJson(..., unwrap=true) + JsonWriter::rawMembers 把它的成员并进顶层文档。
    // 未 init 时也输出完整结构 (localization 为空对象), 不再返回空串。
    JsonWriter w;
    w.beginObject();
    w.beginObject("localization");
    if (m_localization) {
        const std::string loc = m_localization->debugStatsJson();
        std::string frag;
        if (!loc.empty() && reindentJson(loc, w.memberLevel() - 1, true, frag)) {
            w.rawMembers(frag);
        } else if (!loc.empty()) {
            w.str("error", "unparseable localization stats");
        }
    }
    w.endObject();
    w.beginObject("mapping");
    w.integer("keyframes", m_frame_count);                    // 本会话接受的关键帧数 (诊断读取不加锁)
    w.boolean("extend_session", m_extending.load());
    w.boolean("diverged", m_mapping_latch.diverged());        // 见 slam_core/mapping_sanity.h
    w.endObject();
    w.endObject();
    return w.str();
}

bool SlamPipeline::getSessionMapCloud(PointVec& out) {
    if (m_mode.load() != PipelineMode::LOCALIZATION || !m_localization) return false;
    return m_localization->getSessionMapCloud(out);
}

SlamState SlamPipeline::state() const {
    if (m_mode == PipelineMode::IDLE) return SlamState::READY;
    return SlamState::RUNNING;
}

bool SlamPipeline::loadLocalizationMapData(const MapData& data) {
    m_localization_map_loaded = false;
    if (!m_localization) return false;
    if (!m_localization->setMapData(data)) return false;
    m_localization_map_loaded = true;
    std::cout << "[SlamPipeline] localization MapData loaded: "
              << data.meta.map_id << " kfs=" << data.keyframes.size() << std::endl;
    return true;
}

bool SlamPipeline::exportMapData(MapData& out) {
    if (!m_map_mgr) return false;
    PointVec pts;
    if (!m_map_mgr->getGlobalMap(pts) || pts.empty()) return false;
    CloudType::Ptr cloud(new CloudType());
    cloud->reserve(pts.size());
    for (const auto& p : pts) cloud->push_back(p);
    cloud->width = static_cast<uint32_t>(cloud->size());
    cloud->height = 1;
    auto store = std::make_shared<VoxelMapStore>(0.3);
    store->buildFromCloud(cloud);
    out.points = store;
    if (m_loop) m_loop->getKeyframes(out.keyframes);
    // 扩展建图: xzmap 的关键帧 = 旧图关键帧 + 变换后的会话关键帧 (finalize 时算好)
    {
        std::lock_guard<std::mutex> lk(m_extend_mu);
        if (m_extending.load() && m_extend_finalized) out.keyframes = m_extend_merged_kfs;
    }
    out.grid = m_map_mgr->getGridInfo();
    out.meta.map_id = "";
    out.meta.frame_id = "map";
    out.meta.resolution = out.grid.resolution;
    out.meta.origin_x = out.grid.origin_x;
    out.meta.origin_y = out.grid.origin_y;
    out.meta.revision = m_map_mgr->getRevision();
    return true;
}

void SlamPipeline::cancelMapLoad() {
    if (m_localization) m_localization->cancelSetMap();
}

bool SlamPipeline::refineLoopsBeforeSave() {
    if (m_mode != PipelineMode::MAPPING || m_batch_refined || !m_backend_worker) return false;
    m_batch_refined = true;
    return m_backend_worker->refineAllLoops();
}

bool SlamPipeline::saveMap(const std::string& path) {
    if (!m_map_mgr) return false;

    // 建图结束: 存图前做一次批量回环精化 (见 refineLoopsBeforeSave). 每轮建图只做一次;
    // 回环模块不支持 / 未启用时什么也不发生.
    refineLoopsBeforeSave();

    // 只产出一个地图文件. 先让 map_manager 按它自己的口径落盘
    // (动态点过滤 + save_voxel 重采样 + 体素重建), 这一步的副作用后面还要用.
    bool ok = m_map_mgr->saveMap(path);
    if (ok && m_loop) m_loop->saveDatabase(path + ".scdb");
    if (!ok) return false;

    // 前端有彩色输出时, 把颜色并回同一个 map.pcd (x,y,z,intensity,rgb).
    // 颜色按体素查表: 3M 点建表 ~0.3 s, 比 KD-tree 逐点最近邻(几秒)更适合保存路径.
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr rgb_map;
    size_t frames = 0;
    size_t raw = 0;
    bool gray_fallback = false;
    {
        std::lock_guard<std::mutex> lock(m_rgb_map_mu);
        frames = m_rgb_map_frames;
        raw = m_rgb_map_raw;
        if (m_rgb_acc && !m_rgb_acc->empty()) {
            rgb_map.reset(new pcl::PointCloud<pcl::PointXYZRGB>());
            m_rgb_acc->emit(*rgb_map);
        }
        gray_fallback = m_rgb_gray_fallback.load();
    }
    if ((!rgb_map || rgb_map->empty()) && !gray_fallback) {
        std::cerr << "[SlamPipeline] map saved (xyz+intensity): " << path << std::endl;
        return true;
    }

    PointVec pts;
    if (!m_map_mgr->getGlobalMap(pts) || pts.empty()) {
        std::cerr << "[SlamPipeline] map saved (xyz+intensity, no map cloud): " << path << std::endl;
        return true;
    }

    constexpr double kColorLeaf = 0.20;   // 颜色查表体素: 与 save_voxel 同量级
    const double inv = 1.0 / kColorLeaf;
    std::unordered_map<int64_t, uint32_t> color_of;
    if (rgb_map && !rgb_map->empty()) {
        color_of.reserve(rgb_map->size() * 2 + 1);
        for (const auto& p : rgb_map->points) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            const int64_t ix = static_cast<int64_t>(std::floor(p.x * inv));
            const int64_t iy = static_cast<int64_t>(std::floor(p.y * inv));
            const int64_t iz = static_cast<int64_t>(std::floor(p.z * inv));
            const uint32_t packed = (static_cast<uint32_t>(p.r) << 16) |
                                    (static_cast<uint32_t>(p.g) << 8) |
                                    static_cast<uint32_t>(p.b);
            color_of.emplace(voxel_detail::voxelKey(ix, iy, iz), packed);
        }
    }

    pcl::PointCloud<PointXYZIRGB> merged;
    merged.reserve(pts.size());
    size_t colored = 0;
    for (const auto& p : pts) {
        PointXYZIRGB q;
        q.x = p.x;
        q.y = p.y;
        q.z = p.z;
        q.intensity = p.intensity;
        q.rgb = 0.0f;
        if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
            const int64_t ix = static_cast<int64_t>(std::floor(p.x * inv));
            const int64_t iy = static_cast<int64_t>(std::floor(p.y * inv));
            const int64_t iz = static_cast<int64_t>(std::floor(p.z * inv));
            const auto it = color_of.find(voxel_detail::voxelKey(ix, iy, iz));
            if (it != color_of.end()) {
                const uint32_t c = it->second;
                q.r = static_cast<uint8_t>((c >> 16) & 0xFF);
                q.g = static_cast<uint8_t>((c >> 8) & 0xFF);
                q.b = static_cast<uint8_t>(c & 0xFF);
                ++colored;
            } else {
                q.r = q.g = q.b = 190;   // 没拍到颜色的点用中性灰
            }
        }
        merged.push_back(q);
    }
    merged.width = static_cast<uint32_t>(merged.size());
    merged.height = 1;
    merged.is_dense = false;

    // 颜色版本同样原子覆盖：先写临时文件再 rename，失败保留 map_manager 已写好的
    // xyz+intensity 正式地图，不留下截断的 RGB 文件。
    const std::string tmp = path + ".rgb.tmp." + std::to_string(static_cast<long long>(::getpid()));
    int ret = pcl::io::savePCDFileBinary(tmp, merged);
    if (ret == 0 && std::rename(tmp.c_str(), path.c_str()) != 0) ret = -1;
    if (ret != 0) std::remove(tmp.c_str());
    std::cerr << "[SlamPipeline] map saved (xyz+intensity+rgb): " << path
              << " points=" << merged.size() << " colored=" << colored << "/" << merged.size()
              << " (rgb frames=" << frames << ", raw=" << raw
              << (gray_fallback ? ", gray_fallback" : "") << ")"
              << (ret == 0 ? "" : " FAILED") << std::endl;
    return ret == 0;
}

bool SlamPipeline::loadMap(const std::string& path) {
    if (!m_map_mgr) return false;
    // 无初始位姿 (time<0 标记): 加载后由冷启动全局重定位接管, 不再伪造 identity 起点
    PoseStamped init;
    init.trans = V3D::Zero();
    init.rot = M3D::Identity();
    init.time = -1.0;
    if (!loadMapForLocalization(path, init)) return false;
    m_map_mgr->generateGridMap(0.05);
    return true;
}

bool SlamPipeline::appendMap(const std::string& path) {
    if (!m_map_mgr) return false;
    if (!m_map_mgr->appendMap(path)) return false;
    m_map_mgr->generateGridMap(0.05);
    return true;
}

bool SlamPipeline::resetForNewMapping(const std::string& config_path) {
    // 旧 xz_3d_slam 每次切建图都 DELETE_PTR(mapping_ptr_) 再 new 一个, 所以上一轮绝不残留;
    // 我们是单核心实例, 只能显式重建内部模块达到同样效果。
    //
    // 0) 普通建图 = 不带旧图先验; 扩展建图在 reset 之后再显式打开。
    clearExtendState();
    // 0b) 停定位 worker，避免 reset 模块时 worker 仍持有 m_localization。
    stopLocalizationWorker();
    // 0b) 先把模式置为 IDLE 并清掉 LIO 队列/前端, 否则重建期间传感器线程还会
    //     把旧 IMU 灌进新前端 (reset 完成得比一帧 IMU 慢)。
    m_mode = PipelineMode::IDLE;
    {
        std::lock_guard<std::mutex> lk(m_lio_imu_mu);
        m_lio_imu_buf.clear();
    }
    {
        std::lock_guard<std::mutex> lk(m_lio_frontend_mu);
        m_lio_frontend.reset();
    }
    m_last_lio_feed_time = -1.0;
    m_frontend_name.clear();
    // 关键帧发散门的参考必须是**本轮会话内**上一个被接受的关键帧。这两个字段是
    // pipeline 成员而不是模块, 重建模块不会清; 不清就会拿上一轮建图(另一张图的
    // 坐标系)的最后一个关键帧来比, 新会话所有关键帧全被判发散丢掉 -> submap=0,
    // 实时栅格没观测 -> /map 一直回放载图时的旧图 (实测 AO3 12-03 第二次新建图)。
    m_have_map_kf = false;
    m_last_map_kf = PoseStamped();
    m_kf_skip_log = 0;
    m_mapping_latch.reset();   // 发散锁存是按会话算的
    m_batch_refined = false;   // 结束时的批量回环精化每轮建图做一次
    resetRgbMap();             // 彩色图/灰度标记按会话清空, 不能跨会话累积 (旧代码没清, 会话叠加更快撞 6M 卡 5s)
    //
    // 1) 停后端 worker: stopAsync() 只置停止并 detach, 不 join (后端可能正卡在 optimize).
    //    worker 只持有自己的 shared_ptr<IBackend/IMapManager/AnchorState>, 不会访问本对象,
    //    所以旧线程晚于新实例退出也不会串数据/悬空。
    if (m_backend_worker) {
        m_backend_worker->stopAsync();
        m_backend_worker.reset();
        std::cout << "[SlamPipeline] backend worker stopped (detached, no join)" << std::endl;
    }

    // 2a) 丢掉同步层缓存: 旧 IMU/雷达帧不能进新一轮的前端初始化
    clearBuffers();

    // 2) 丢掉所有模块 + 锚点状态 (= "删掉建图实例")
    m_frontend.reset();
    m_backend.reset();
    m_loop.reset();
    m_localization.reset();
    m_map_mgr.reset();
    m_visual.reset();
    m_anchor.reset();

    // 先置 IDLE 再 init: 否则 init() 里那段 "m_mode == LOCALIZATION 就自动载图" 会误触发
    m_mode = PipelineMode::IDLE;
    m_localization_map_loaded = false;
    m_frame_count = 0;

    // 3) 重建 (与启动时同一条路径)
    const bool ok = init(config_path);
    std::cout << "[SlamPipeline] resetForNewMapping: modules rebuilt (" << (ok ? "ok" : "FAILED")
              << ")" << std::endl;
    return ok;
}

void SlamPipeline::clearExtendState() {
    std::lock_guard<std::mutex> lk(m_extend_mu);
    m_extending.store(false);
    m_extend_finalized = false;
    m_extend_init = PoseStamped();
    m_extend_corr = PoseStamped();
    m_extend_have_corr = false;
    m_extend_prior_seeded = false;
    m_extend_prior = MapData();
    m_extend_prior_cloud.reset();
    m_extend_merged_kfs.clear();
    m_extend_stats = MapMergeStats();
}

void SlamPipeline::seedExtendPriorKeyFrames(const PoseStamped& session_pose_world) {
    PoseStamped corr;
    std::vector<KeyFrame> prior_kfs;
    bool do_seed = false;
    {
        std::lock_guard<std::mutex> lk(m_extend_mu);
        if (!m_extending.load()) return;
        if (!m_extend_have_corr) {
            m_extend_corr = poseMul(m_extend_init, poseInv(session_pose_world));
            m_extend_have_corr = true;
            std::cout << "[SlamPipeline] extend mapping: session->map calibrated: init=("
                      << m_extend_init.trans.x() << ", " << m_extend_init.trans.y()
                      << ") first=(" << session_pose_world.trans.x() << ", "
                      << session_pose_world.trans.y() << ", "
                      << std::atan2(session_pose_world.rot(1, 0), session_pose_world.rot(0, 0))
                      << " rad)" << std::endl;
        }
        if (!m_extend_prior_seeded) {
            m_extend_prior_seeded = true;
            do_seed = true;
            corr = m_extend_corr;
            prior_kfs = m_extend_prior.keyframes;
        }
    }
    if (!do_seed) return;
    if (!m_loop || !m_backend) return;
    const PoseStamped inv_corr = poseInv(corr);   // map -> session world
    std::vector<KeyFrame> prior_seed;
    prior_seed.reserve(prior_kfs.size());
    size_t prior_seq = 0;
    for (const auto& kf : prior_kfs) {
        ++prior_seq;
        if (!kf.cloud || kf.cloud->empty()) continue;
        KeyFrame pk = kf;
        pk.id = "prior:" + (kf.id.empty() ? std::to_string(prior_seq) : kf.id);
        pk.pose = poseMul(inv_corr, kf.pose);
        m_backend->addPriorPose(pk.id, pk.pose);
        prior_seed.push_back(std::move(pk));
    }
    if (!prior_seed.empty()) {
        m_loop->addPriorKeyFrames(prior_seed);
        std::cout << "[SlamPipeline] extend mapping: seeded " << prior_seed.size()
                  << " prior keyframes into loop closure (session frame calibrated)\n";
    } else {
        std::cout << "[SlamPipeline] extend mapping: prior map has no keyframe clouds; "
                     "cross-session loop closure unavailable\n";
    }
}

bool SlamPipeline::beginExtendMapping(const MapData& prior, const GridInfo& prior_grid,
                                      const PoseStamped& init_pose,
                                      const std::string& config_path) {
    (void)config_path;   // 调用方已用同一份配置重建过核心
    if (!m_map_mgr || !m_frontend) {
        std::cerr << "[SlamPipeline] extend mapping: core not ready (reset first)" << std::endl;
        return false;
    }
    if (m_extending.load()) {
        std::cerr << "[SlamPipeline] extend mapping: previous session still active" << std::endl;
        return false;
    }
    // 旧图点云: 优先用 store; store 为空 (单关键帧 PCD 图) 时从关键帧拼。
    CloudType::Ptr prior_cloud;
    if (prior.points) prior_cloud = prior.points->exportCloud();
    if (!prior_cloud || prior_cloud->empty()) {
        prior_cloud.reset(new CloudType());
        for (const auto& kf : prior.keyframes) {
            if (!kf.cloud || kf.cloud->empty()) continue;
            Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
            T.block<3, 3>(0, 0) = kf.pose.rot.cast<float>();
            T.block<3, 1>(0, 3) = kf.pose.trans.cast<float>();
            CloudType::Ptr w(new CloudType());
            pcl::transformPointCloud(*kf.cloud, *w, T);
            *prior_cloud += *w;
        }
    }
    if (!prior_cloud || prior_cloud->empty()) {
        std::cerr << "[SlamPipeline] extend mapping: prior map is empty" << std::endl;
        return false;
    }
    // 2026-12-01 增量实时栅格: 旧图先灌进去 (旧图系), 之后每个关键帧按
    // initial_pose 变换后再盖进去 -> 预览栅格与旧图同一个坐标系。

    // 旧图 2D 栅格: 出栅格时补回旧区域 (射线证据只有本会话的帧)
    if (!prior_grid.data.empty()) m_map_mgr->setPriorGrid(prior_grid);

    {
        std::lock_guard<std::mutex> lk(m_extend_mu);
        m_extend_prior = prior;
        m_extend_init = init_pose;
        m_extend_corr = PoseStamped();
        m_extend_have_corr = false;
        m_extend_prior_seeded = false;
        m_extend_prior_cloud = prior_cloud;
        m_extend_finalized = false;
        m_extend_merged_kfs.clear();
        m_extend_stats = MapMergeStats();
        m_extending.store(true);   // 最后置位: 读者看到 true 时其余字段已就绪
    }
    // 扩展建图跨会话回环: 旧图关键帧不能直接用 inv(init_pose) 变换 ——
    // 会话核心世界系第一帧位姿 W0 未必是单位阵 (前端重力对齐/安装姿态带来 roll/pitch/yaw),
    // 真正的 map<-会话世界系 变换是 m_extend_corr = init_pose * inv(W0), 要等首帧到达才标定。
    // 因此这里只登记旧图, 等 handleMapping 第一帧标定完 m_extend_corr 后再注入回环/后端
    // (见 seedExtendPriorKeyFrames), 且注入先于任何本会话关键帧入回环库。
    std::cout << "[SlamPipeline] extend mapping: " << prior.keyframes.size()
              << " prior keyframes pending session calibration\n";
    // 进入建图 (setPipelineMode 会丢掉重建期间攒下的同步缓存)
    if (!setPipelineMode("mapping")) {
        clearExtendState();
        return false;
    }
    // 发散步门只在本轮会话内比较 (同 resetForNewMapping; 扩展会话的第一帧不能拿
    // 上一轮会话的最后一个关键帧当参考)
    m_have_map_kf = false;
    m_last_map_kf = PoseStamped();
    m_kf_skip_log = 0;
    m_mapping_latch.reset();   // 新会话: 上一轮的发散不带到这一轮
    std::cout << "[SlamPipeline] extend mapping started: prior pts=" << prior_cloud->size()
              << " kfs=" << prior.keyframes.size() << " init=(" << init_pose.trans.x() << ", "
              << init_pose.trans.y() << ", " << std::atan2(init_pose.rot(1, 0), init_pose.rot(0, 0))
              << " rad)" << std::endl;
    return true;
}

bool SlamPipeline::finalizeExtendMapping(MapMergeStats& out) {
    if (!m_extending.load() || !m_map_mgr) return false;

    {   // 发散的会话: 只留记录, 不再拒绝合并 (2026-12-07 用户口径: 发散后报警即可, 不阻挡落盘)。
        // 现场 (14004361) 的教训是"发散要报出来"; 是否采用这张图由现场看告警决定。
        const bool finalized = [this] {
            std::lock_guard<std::mutex> lk(m_extend_mu);
            return m_extend_finalized;
        }();
        std::string why;
        if (!finalized && isMappingDiverged(&why)) {
            std::cerr << "[SlamPipeline] extend map merge with a DIVERGED session: " << why
                      << " | 按现场要求照常合并, 地图内容不可信" << std::endl;
        }
    }

    MapData prior;
    PoseStamped init;
    CloudType::Ptr prior_cloud;
    {
        std::lock_guard<std::mutex> lk(m_extend_mu);
        if (m_extend_finalized) {   // 幂等: 重复保存直接回上次结果
            out = m_extend_stats;
            return true;
        }
        prior = m_extend_prior;
        init = m_extend_have_corr ? m_extend_corr : m_extend_init;
        prior_cloud = m_extend_prior_cloud;
    }

    // 会话数据 (自身坐标系)
    CloudType::Ptr session_cloud(new CloudType());
    PointVec pts;
    if (m_map_mgr->getGlobalMap(pts) && !pts.empty()) {
        session_cloud->reserve(pts.size());
        for (const auto& p : pts) session_cloud->push_back(p);
        session_cloud->width = static_cast<uint32_t>(session_cloud->size());
        session_cloud->height = 1;
    }
    if (session_cloud->empty()) {
        // 车没动 / 前端没出关键帧: 仍然允许保存 (结果就是原图)。因为"没扫到新东西"
        // 不该让 App 的存图失败, 但要留日志以便现场判断是不是真的没动。
        std::cout << "[SlamPipeline] extend mapping: session map is empty -> save prior map only"
                  << std::endl;
    }
    std::vector<KeyFrame> session_kfs;
    if (m_loop) m_loop->getKeyframes(session_kfs);
    // 回环库/后端里的本会话关键帧位姿已经是修正后的会话世界系 (BackendWorker 入队时叠加
    // frontier anchor, 后端优化后 updatePoses 回写), 与 map_manager 重建点云同一坐标系。
    // 这里不能再叠加 m_anchor, 否则批量精化/在线回环后会被二次变换, xzmap 关键帧与
    // 点云/栅格错位, 重访区域叠图。
    {   // 关键帧轨迹物理上走不出来 (时间窗内平均速度超限 / 非有限): 只留记录, 不拒绝合并
        // (2026-12-07 用户口径: 发散后报警即可, 不阻挡落盘; 告警由 ROS 层报 20003013)。
        std::vector<PoseStamped> traj;
        traj.reserve(session_kfs.size());
        for (const auto& kf : session_kfs) traj.push_back(kf.pose);
        std::string why;
        if (!trajectoryIsPlausible(traj, m_mapping_sanity, &why)) {
            std::cerr << "[SlamPipeline] extend map merge with an IMPLAUSIBLE trajectory: " << why
                      << " (" << traj.size()
                      << " keyframes) | 按现场要求照常合并, 地图内容不可信" << std::endl;
        }
    }
    std::vector<Observation> session_obs;
    m_map_mgr->getObservations(session_obs);

    // 旧关键帧没有点云时 (PCD 图 / 载图没保点云), 用整张旧图合成一个关键帧 ——
    // 否则 xzmap 只写得出新会话, 旧区域下一次定位就没有底图了。
    std::vector<KeyFrame> prior_kfs = prior.keyframes;
    bool any_prior_cloud = false;
    for (const auto& kf : prior_kfs) {
        if (kf.cloud && !kf.cloud->empty()) { any_prior_cloud = true; break; }
    }
    if (!any_prior_cloud && prior_cloud && !prior_cloud->empty()) {
        KeyFrame kf;
        kf.id = "prior";
        kf.pose.time = -1.0;
        kf.cloud = prior_cloud;
        prior_kfs.assign(1, kf);
    }

    CloudType::Ptr merged_cloud;
    std::vector<KeyFrame> merged_kfs;
    std::vector<Observation> merged_obs;
    const MapMergeStats st = mergeExtendedMap(
        merged_cloud, merged_kfs, merged_obs,
        prior_cloud, prior_kfs, prior.observations,
        session_cloud, session_kfs, session_obs, init, /*voxel=*/0.10f);
    if (!st.ok) return false;
    // 点云/观测写回 map_manager: 之后的存图栅格、/global_map 都直接来自合并图。
    if (!m_map_mgr->replaceMap(merged_cloud, merged_obs)) return false;

    {
        std::lock_guard<std::mutex> lk(m_extend_mu);
        m_extend_merged_kfs = std::move(merged_kfs);
        m_extend_stats = st;
        m_extend_finalized = true;
    }
    out = st;
    std::cout << "[SlamPipeline] extend map merged: prior " << st.prior_pts << " + new "
              << st.new_pts << " -> " << st.merged_pts << " pts, kfs " << st.prior_kf << " + "
              << st.new_kf << " (dropped kf " << st.dropped_kf << ", obs " << st.dropped_obs << ")" << std::endl;
    return true;
}

bool SlamPipeline::buildExtendedPreviewCloud(CloudType::Ptr& out) {
    CloudType::Ptr prior;
    PoseStamped init;
    {
        std::lock_guard<std::mutex> lk(m_extend_mu);
        if (!m_extending.load() || m_extend_finalized) return false;
        prior = m_extend_prior_cloud;
        init = m_extend_have_corr ? m_extend_corr : m_extend_init;
    }
    if (!prior || prior->empty() || !m_map_mgr) return false;
    PointVec pts;
    if (!m_map_mgr->getGlobalMap(pts) || pts.empty()) return false;

    CloudType::Ptr session(new CloudType());
    session->reserve(pts.size());
    for (const auto& p : pts) session->push_back(p);
    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    T.block<3, 3>(0, 0) = init.rot.cast<float>();
    T.block<3, 1>(0, 3) = init.trans.cast<float>();
    CloudType::Ptr world(new CloudType());
    pcl::transformPointCloud(*session, *world, T);

    // 本次会话关键帧覆盖的区域用新图替换旧图; 预览也遵循与最终合并相同的规则,
    // 否则重访区域一直叠加旧点云, 现场看到的就是"叠图".
    CoverageGrid cover;
    std::vector<KeyFrame> session_kfs;
    if (m_loop && m_loop->getKeyframes(session_kfs)) {
        cover.cells.reserve(session_kfs.size() * 2 + 16);
        for (const auto& kf : session_kfs) {
            const Eigen::Vector3d p = init.rot * kf.pose.trans + init.trans;
            addCoverage(cover, p.x(), p.y(), 1.0);
        }
    }
    out.reset(new CloudType());
    out->reserve(prior->size() + world->size());
    // 点云覆盖区: 不能只看关键帧位置附近 1.5m 条带, 否则重访走廊两侧/远处墙面
    // 的旧点不会被替换, 新旧墙同时保留仍会叠图。这里把本会话已观测到的点也加入覆盖网格,
    // 旧图点若落在新会话观测点邻近网格内则用新点替换 (旧图未观测区仍保留)。
    CoverageGrid point_cover;
    if (world && !world->empty()) {
        point_cover.cells.reserve(world->size() / 8 + 16);
        for (const auto& p : world->points) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            addCoverage(point_cover, p.x, p.y, 1.0);
        }
    }
    for (const auto& p : prior->points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        if (isCovered(cover, p.x, p.y) || isCovered(point_cover, p.x, p.y)) continue;
        out->push_back(p);
    }
    *out += *world;
    out->width = static_cast<uint32_t>(out->size());
    out->height = 1;
    return true;
}

bool SlamPipeline::saveGridMap(const std::string& pgm_path, const std::string& yaml_path, double resolution) {
    if (!m_map_mgr) return false;
    return m_map_mgr->saveGridMap(pgm_path, yaml_path, resolution);
}

bool SlamPipeline::dumpMapData(const std::string& dir) {
    if (!m_map_mgr) return false;
    return m_map_mgr->dumpMapData(dir);
}

void SlamPipeline::setExecutor(rosiwit_common::IExecutor* ex)
{
    if (m_localization) m_localization->setExecutor(ex);
}

void SlamPipeline::setMountExtrinsic(const Eigen::Matrix3d& r_base_lidar,
                                     const Eigen::Matrix3d& r_il,
                                     const Eigen::Vector3d& t_il,
                                     const Eigen::Vector3d& t_base_lidar) {
    if (m_localization) m_localization->setMountExtrinsic(r_base_lidar, r_il, t_il, t_base_lidar);
}

void SlamPipeline::setElevatorActive(bool on) {
    if (m_localization) m_localization->setElevatorActive(on);
}

int SlamPipeline::elevatorPhase() const {
    return m_localization ? m_localization->elevatorPhase() : 0;
}

ElevatorDiag SlamPipeline::elevatorDiag() const {
    return m_localization ? m_localization->elevatorDiag() : ElevatorDiag{};
}

bool SlamPipeline::getLidarToImu(Eigen::Matrix4f& out) const {
    if (!m_lidar_to_imu_valid) return false;
    out = m_lidar_to_imu;
    return true;
}

void SlamPipeline::requestRelocalization() {
    if (m_localization) m_localization->requestRelocalization();
}

std::shared_ptr<IMapManager> SlamPipeline::realtimeGridSource(Eigen::Affine3d* session_to_map) {
    if (!m_map_mgr) return nullptr;
    if (session_to_map) {
        *session_to_map = Eigen::Affine3d::Identity();
        if (m_extending.load()) {
            bool finalized = false;
            PoseStamped T;
            { std::lock_guard<std::mutex> lk(m_extend_mu); finalized = m_extend_finalized; T = m_extend_have_corr ? m_extend_corr : m_extend_init; }
            if (!finalized) *session_to_map = rigidAffine(T.rot, T.trans);
        }
    }
    return m_map_mgr;
}

bool SlamPipeline::getRealtimeGrid(double resolution, rosiwit_slam::GridInfo& out) {
    // 持锁版 (存图前的质量统计在用): 结果按值拷贝给调用方。
    // 实时 /map **不走这里** —— 调用方是在核心锁里调的, 而这里要等栅格线程放锁;
    // 2026-12-05 起实时路径用 realtimeGridSource(), 在锁外等、按共享快照取。
    Eigen::Affine3d A;
    const std::shared_ptr<IMapManager> mm = realtimeGridSource(&A);
    if (!mm) return false;
    mm->setGridTransform(A);
    mm->requestRealtimeGrid(resolution);
    std::shared_ptr<const rosiwit_slam::GridInfo> snap;
    if (!mm->pollRealtimeGrid(snap)) return false;   // 没有已完成的图时, 发布层保留上一帧
    out = *snap;
    return true;
}

bool SlamPipeline::setGridMapGenerator(const std::string& name) {
    if (!m_map_mgr) return false;
    return m_map_mgr->setGridMapGenerator(name);
}

bool SlamPipeline::setPipelineMode(const std::string& mode) {
    if (mode == "mapping") {
        if (!m_frontend) { std::cerr << "[SlamPipeline] mapping unavailable: frontend missing" << std::endl; return false; }
        if (m_mode.load() != PipelineMode::MAPPING) {
            // 刚重建/刚从别的模式进来: 丢掉期间攒下的同步缓存 (旧 IMU/雷达帧),
            // 否则前端一启动就被灌一整段历史, IMU 积分直接发散 (实机 2026-12-01)。
            clearBuffers();
        }
        setMode(PipelineMode::MAPPING);
        // 2026-12-01: 新建图会话 -> 实时栅格重建 (扩展会话在 beginExtendMapping 里已灌入旧图)
        if (m_map_mgr && !m_extending.load()) m_map_mgr->unlockForMapping();   // 2026-12-02 B-I2
        std::cout << "[SlamPipeline] pipeline mode -> mapping" << std::endl;
        return true;
    }
    if (mode == "localization") {
        if (!m_localization) { std::cerr << "[SlamPipeline] localization unavailable: module missing" << std::endl; return false; }
        if (!m_localization_map_loaded.load()) {
            std::cerr << "[SlamPipeline] localization requires load_map first (map not loaded)" << std::endl;
            return false;
        }
        clearExtendState();   // 离开建图 = 扩展建图会话结束 (未保存的会话丢弃)
        setMode(PipelineMode::LOCALIZATION);
        std::cout << "[SlamPipeline] pipeline mode -> localization" << std::endl;
        return true;
    }
    if (mode == "idle") {
        clearExtendState();
        setMode(PipelineMode::IDLE);
        std::cout << "[SlamPipeline] pipeline mode -> idle" << std::endl;
        return true;
    }
    return false;
}

std::string SlamPipeline::getPipelineMode() const {
    switch (m_mode.load()) {
        case PipelineMode::MAPPING:       return "mapping";
        case PipelineMode::LOCALIZATION:  return "localization";
        default:                          return "idle";
    }
}

ILocalization::Status SlamPipeline::localizationStatus() const {
    if (!m_localization || !m_localization_map_loaded.load()) return ILocalization::LOST;
    return m_localization->getStatus();
}

bool SlamPipeline::setInitPose(const PoseStamped& pose) {
    if (!m_localization) return false;
    m_localization->setInitPose(pose);
    return true;
}

GridInfo SlamPipeline::getGridInfo() const {
    if (!m_map_mgr) return {};
    return m_map_mgr->getGridInfo();
}

uint64_t SlamPipeline::getRevision() const {
    if (!m_map_mgr) return 0;
    return m_map_mgr->getRevision();
}

double SlamPipeline::getMatchingDegree() const {
    // 定位匹配度: 透传定位流水线的 confidence() (= m_last_match.fitness, 覆盖率 [0,1]).
    // 旧 xz_3d_slam 的 slam/info.matching_degree = localiza.getFitness(), 实机实测为 0.83 这种真值
    // (不是 0) —— 所以这里必须给出真值, 否则监控端看到的匹配度永远是 0.
    return m_localization ? m_localization->confidence() : 0.0;
}

bool SlamPipeline::priorUncertainty(double& xy_sigma, double& yaw_sigma) const {
    if (!m_localization) return false;
    return m_localization->priorUncertainty(xy_sigma, yaw_sigma);
}

std::string SlamPipeline::poseFusionDiagnostics() const {
    if (!m_localization) return std::string();
    return m_localization->poseFusionDiagnostics();
}

} // namespace rosiwit_slam
