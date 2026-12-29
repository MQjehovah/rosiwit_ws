#include "algorithms/pcd_map_manager/pcd_map_manager.h"
#include "algorithms/grid_map/grid_map_factory.h"
#include "algorithms/grid_map/grid_map_io.h"
#include <iostream>
#include <atomic>
#include <chrono>
#include <fstream>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <malloc.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <unordered_map>
#include <cstdio>

// [可移植性] gcc 7 / Ubuntu 18.04 (机器人 bionic) 没有 <filesystem>，
// 这里用 POSIX mkdir 递归创建目录，替代 std::filesystem::create_directories。
namespace {
inline void createDirectoriesPortable(const std::string& path) {
    if (path.empty()) return;
    std::string cur;
    cur.reserve(path.size());
    for (size_t i = 0; i < path.size(); ++i) {
        const char ch = path[i];
        cur += ch;
        if (ch != '/' && i + 1 != path.size()) continue;
        if (cur == "/" || cur.empty()) continue;
        std::string d = cur;
        if (d.back() == '/') d.pop_back();
        if (d.empty()) continue;
        ::mkdir(d.c_str(), 0755);   // 已存在返回 EEXIST，忽略
    }
}
} // namespace

#include "slam_core/voxel_downsample.h"
#include "slam_core/grid_merge.h"
#include "rosiwit_common/thread.hpp"
#include <unordered_set>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>
#include <pcl/registration/icp.h>

#ifndef YAML_CPP_DISABLED
#include <yaml-cpp/yaml.h>
#endif

namespace rosiwit_slam {

// 2026-12-01: 画布裁剪 (定义在文件后部, 这里先声明)
static void cropToKnown(rosiwit_slam::GridInfo& g, int margin = 20);

namespace {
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

PcdMapManager::PcdMapManager()
    : global_map_(new CloudType()) {
    m_grid_thread = std::thread(&PcdMapManager::gridWorker, this);
}

PcdMapManager::~PcdMapManager() {
    {
        std::lock_guard<std::mutex> lk(m_grid_mu);
        m_grid_stop = true;
    }
    m_grid_cv.notify_all();
    if (m_grid_thread.joinable()) m_grid_thread.join();
}

// 体素 key: 与 VoxelGrid 的 leaf 网格一致 (21bit x 3).
int64_t PcdMapManager::voxelKey(float x, float y, float z, double leaf) {
    const double l = leaf > 0.0 ? leaf : 0.3;
    const int64_t ix = static_cast<int64_t>(std::floor(x / l)) & 0x1FFFFF;
    const int64_t iy = static_cast<int64_t>(std::floor(y / l)) & 0x1FFFFF;
    const int64_t iz = static_cast<int64_t>(std::floor(z / l)) & 0x1FFFFF;
    return (ix << 42) | (iy << 21) | iz;
}

// 把一帧点云并入 global_map_ 的体素累积 (单帧 O(点数), 不再重滤整图).
void PcdMapManager::accumulateCloud(const CloudType& cloud, double leaf) {
    if (!global_map_) global_map_.reset(new CloudType());
    for (const auto& p : cloud.points) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        const int64_t k = voxelKey(p.x, p.y, p.z, leaf);
        auto it = map_voxels_.find(k);
        if (it == map_voxels_.end()) {
            VoxelAcc acc;
            acc.index = global_map_->size();
            acc.count = 1;
            map_voxels_.emplace(k, acc);
            global_map_->push_back(p);
        } else {
            // 滑动平均 = 该体素内所有点的 centroid (与 VoxelGrid 的默认行为一致)
            PointType& q = global_map_->points[it->second.index];
            const float n = static_cast<float>(it->second.count + 1);
            q.x += (p.x - q.x) / n;
            q.y += (p.y - q.y) / n;
            q.z += (p.z - q.z) / n;
            ++it->second.count;
        }
    }
    global_map_->width = static_cast<uint32_t>(global_map_->size());
    global_map_->height = 1;
    global_map_->is_dense = false;
}

// global_map_ 被整体替换 (load/append/重建/动态点剔除) 后重建索引.
void PcdMapManager::rebuildVoxels(double leaf) {
    map_voxels_.clear();
    if (!global_map_) return;
    // 只多留 25% 余量: 以前 *2, 大图 (千万点) 会多占上亿个桶 (~GB 级)。
    map_voxels_.reserve(global_map_->size() + global_map_->size() / 4 + 1);
    for (size_t i = 0; i < global_map_->size(); ++i) {
        const auto& p = global_map_->points[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        VoxelAcc acc;
        acc.index = i;
        acc.count = 1;
        map_voxels_.emplace(voxelKey(p.x, p.y, p.z, leaf), acc);
    }
}

bool PcdMapManager::init(const std::string& config_path) {
    std::ifstream fin(config_path);
    if (!fin.good()) {
        std::cerr << "[PcdMapManager] Config not found: " << config_path
                  << ", using defaults" << std::endl;
        map_dir_ = ".";
        grid_gen_ = GridMapFactory::create("height_projection");
        initialized_ = true;
        return true;
    }

#ifndef YAML_CPP_DISABLED
    try {
        YAML::Node config = YAML::LoadFile(config_path);
        // mapping.grid.* 是标准层级；旧配置仍从根节点 grid_* 读取。
        const YAML::Node grid =
            (config["mapping"] && config["mapping"]["grid"])
                ? config["mapping"]["grid"] : YAML::Node();
        auto gv = [&](const char* key) -> YAML::Node {
            if (grid && grid[key]) return grid[key];
            const std::string legacy = (std::string(key) == "generator")
                                           ? "grid_map_generator"
                                           : (std::string("grid_") + key);
            return config[legacy];
        };
        const YAML::Node gmap = (config["global"] && config["global"]["map"])
                                    ? config["global"]["map"] : YAML::Node();
        // 后端修正量保护阈值: 标准位置 mapping.map_manager.*; 兼容根节点同名键.
        const YAML::Node mm = (config["mapping"] && config["mapping"]["map_manager"])
                                  ? config["mapping"]["map_manager"] : config["map_manager"];
        auto mv = [&](const char* key) -> YAML::Node {
            if (mm && mm[key]) return mm[key];
            return config[key];
        };
        if (mv("max_correction_trans_m")) {
            const double v = mv("max_correction_trans_m").as<double>();
            if (std::isfinite(v) && v > 0.0) m_max_correction_trans_m = v;
        }
        if (mv("max_correction_rot_deg")) {
            const double v = mv("max_correction_rot_deg").as<double>();
            if (std::isfinite(v) && v > 0.0)
                m_max_correction_rot_rad = v * M_PI / 180.0;
        } else if (mv("max_correction_rot_rad")) {
            const double v = mv("max_correction_rot_rad").as<double>();
            if (std::isfinite(v) && v > 0.0) m_max_correction_rot_rad = v;
        }
        if (mv("dynamic_min_views")) {
            const int v = mv("dynamic_min_views").as<int>();
            if (v > 0) dynamic_min_views_ = v;
        }
        if (mv("max_observation_points")) {
            const int v = mv("max_observation_points").as<int>();
            if (v > 0) max_observation_points_ = static_cast<size_t>(v);
        }
        if (mv("ground_posegraph_enable")) {
            ground_posegraph_enable_ = mv("ground_posegraph_enable").as<bool>();
        }
        if (mv("max_submap_points")) {
            const int v = mv("max_submap_points").as<int>();
            if (v > 0) max_submap_points_ = static_cast<size_t>(v);
        }
        std::cout << "[PcdMapManager] correction limits: trans=" << m_max_correction_trans_m
                  << "m rot=" << m_max_correction_rot_rad * 180.0 / M_PI << "deg" << std::endl;
        // 地图目录只从 mapping.map_manager.directory 读 (2026-12-09; 原根节点 map_directory 不再读)。
        // 相对路径的地图名按它拼接; ROS1 的地图读写传绝对路径, 出厂配置把它置成 "/"。
        const YAML::Node map_dir_node =
            (config["mapping"] && config["mapping"]["map_manager"])
                ? config["mapping"]["map_manager"]["directory"] : YAML::Node();
        if (map_dir_node)
            map_dir_ = map_dir_node.as<std::string>();
        if (gmap && gmap["save_voxel"])
            save_voxel_ = gmap["save_voxel"].as<double>();
        else if (grid && grid["save_voxel"])
            save_voxel_ = grid["save_voxel"].as<double>();
        else if (config["map_save_voxel"])
            save_voxel_ = config["map_save_voxel"].as<double>();
        if (gv("generator")) grid_gen_name_ = gv("generator").as<std::string>();
        if (gv("min_height")) grid_cfg_.min_height = gv("min_height").as<double>();
        if (gv("max_height")) grid_cfg_.max_height = gv("max_height").as<double>();
        if (gv("occupied_thresh")) grid_cfg_.occupied_thresh = gv("occupied_thresh").as<int>();
        if (gv("dilate_radius")) grid_cfg_.dilate_radius = gv("dilate_radius").as<int>();
        if (gv("max_range")) grid_cfg_.max_range = gv("max_range").as<double>();
        if (gv("ground_z")) grid_cfg_.ground_z = gv("ground_z").as<double>();
        if (gv("ground_method")) grid_cfg_.ground_method = gv("ground_method").as<std::string>();
        if (gv("ransac_dist_thr")) grid_cfg_.ransac_dist_thr = gv("ransac_dist_thr").as<double>();
        if (gv("ransac_max_iter")) grid_cfg_.ransac_max_iter = gv("ransac_max_iter").as<int>();
        if (gv("min_hits")) grid_cfg_.min_hits = gv("min_hits").as<int>();
        if (gv("min_misses")) grid_cfg_.min_misses = gv("min_misses").as<int>();
        if (gv("occlusion_filter")) grid_cfg_.occlusion_filter = gv("occlusion_filter").as<bool>();
        if (gv("dynamic_clear")) grid_cfg_.dynamic_clear = gv("dynamic_clear").as<bool>();
        if (gv("mark_radius")) grid_cfg_.mark_radius = gv("mark_radius").as<int>();
        // ---- 2D 后处理管道 ----
        if (gv("post_pipeline")) grid_post_cfg_.pipeline = parsePostPipeline(gv("post_pipeline").as<std::string>());
        if (gv("min_component_cells")) grid_post_cfg_.min_component_cells = gv("min_component_cells").as<int>();
        if (gv("connectivity")) grid_post_cfg_.connectivity = gv("connectivity").as<int>();
        if (gv("no_info_is_obstacle")) grid_post_cfg_.no_info_is_obstacle = gv("no_info_is_obstacle").as<bool>();
        if (gv("close_radius")) grid_post_cfg_.close_radius = gv("close_radius").as<int>();
        if (gv("open_radius")) grid_post_cfg_.open_radius = gv("open_radius").as<int>();
        if (gv("fill_max_hole_cells")) grid_post_cfg_.max_hole_cells = gv("fill_max_hole_cells").as<int>();
        if (gv("unknown_free_max_cells")) grid_post_cfg_.unknown_free_max_cells = gv("unknown_free_max_cells").as<int>();
        if (gv("dilate_radius")) grid_post_cfg_.dilate_radius = gv("dilate_radius").as<int>();
        if (gv("skeleton_width")) grid_post_cfg_.skeleton_width = gv("skeleton_width").as<int>();
        if (gv("line_min_len_m")) grid_post_cfg_.line_min_len_m = gv("line_min_len_m").as<double>();
        if (gv("axis_snap")) grid_post_cfg_.axis_snap = gv("axis_snap").as<bool>();

        // 实时 /map: 默认继承最终图参数, 但允许单独覆盖.
        // 0.3m 实时图若沿用 0.05m 的 30 格去噪/3 格骨架, 会删掉整段墙并压成粗线.
        grid_realtime_post_cfg_ = grid_post_cfg_;
        if (gv("realtime_post_pipeline")) {
            grid_realtime_post_cfg_.pipeline =
                parsePostPipeline(gv("realtime_post_pipeline").as<std::string>());
        }
        if (gv("realtime_min_component_cells")) {
            grid_realtime_post_cfg_.min_component_cells =
                gv("realtime_min_component_cells").as<int>();
        }
        if (gv("realtime_close_radius")) {
            grid_realtime_post_cfg_.close_radius = gv("realtime_close_radius").as<int>();
        }
        if (gv("realtime_dilate_radius")) {
            grid_realtime_post_cfg_.dilate_radius = gv("realtime_dilate_radius").as<int>();
        }
        if (gv("realtime_skeleton_width")) {
            grid_realtime_post_cfg_.skeleton_width = gv("realtime_skeleton_width").as<int>();
        }
        // 2026-12-03: 实时 /map 局部窗口 (m, 半径; 0 = 全量重建)。每次只重推机器人周围
        // R+2m 内的观测, 结果并进常驻整图; 落盘仍是全量。ARM 上全量随关键帧数线性涨。
        if (gv("realtime_window_m")) {
            realtime_window_m_ = gv("realtime_window_m").as<double>();
            if (!(realtime_window_m_ > 0.0)) realtime_window_m_ = 0.0;
        }
    } catch (const std::exception& e) {
        std::cerr << "[PcdMapManager] Config parse error: " << e.what() << std::endl;
        return false;
    }
    grid_gen_ = GridMapFactory::create(grid_gen_name_);
    if (!grid_gen_) {
        std::cerr << "[PcdMapManager] Unknown grid_map_generator '" << grid_gen_name_
                  << "', fallback to height_projection" << std::endl;
        grid_gen_name_ = "height_projection";
        grid_gen_ = GridMapFactory::create(grid_gen_name_);
    }
#else
    (void)config_path;
    grid_gen_ = GridMapFactory::create(grid_gen_name_);
#endif

    if (map_dir_.empty()) map_dir_ = ".";
    initialized_ = true;
    return true;
}

void PcdMapManager::trimSubmaps()
{
    if (max_submap_points_ == 0 || submaps_.empty()) return;
    size_t total = 0;
    for (const auto& sm : submaps_) total += sm.cloud ? sm.cloud->size() : 0;
    if (total <= max_submap_points_) return;

    // 不在运行期丢弃旧关键帧: onBackendOptimized 依赖完整 submaps_ 才能按回环修正位姿
    // 重建整图; 一旦截断就会永久拒绝重建, 之后所有回环修正都被回滚 -> 地图持续漂移/叠图.
    // keyframe 点云与回环库共享 shared_ptr, 这里只多保留容器引用, 几乎不增加内存.
    static size_t cap_log_count = 0;
    if (++cap_log_count <= 3 || cap_log_count % 500 == 0) {
        std::cout << "[PcdMapManager] submap points " << total << " exceed cap "
                  << max_submap_points_ << "; keep all keyframes for loop-closure rebuild ("
                  << submaps_.size() << " kfs)" << std::endl;
    }
}


void PcdMapManager::buildObservationsFromSubmaps(const std::vector<Submap>& submaps,
                                                 std::vector<Observation>& out) const {
    out.clear();
    out.reserve(submaps.size());
    for (const auto& sm : submaps) {
        if (!sm.cloud || sm.cloud->empty()) continue;
        Observation ob;
        ob.origin = sm.world_pose.trans;
        CloudType::Ptr c(new CloudType());
        Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
        T.block<3, 3>(0, 0) = sm.world_pose.rot.cast<float>();
        T.block<3, 1>(0, 3) = sm.world_pose.trans.cast<float>();
        pcl::transformPointCloud(*sm.cloud, *c, T);
        c->width = static_cast<uint32_t>(c->size());
        c->height = 1;
        c->is_dense = false;
        ob.cloud = c;
        out.push_back(std::move(ob));
    }
}

void PcdMapManager::trimObservations()
{
    if (max_observation_points_ == 0 || observations_.empty()) return;
    size_t total = 0;
    for (const auto& ob : observations_) {
        total += ob.cloud ? ob.cloud->size() : 0;
    }
    if (total <= max_observation_points_) return;

    size_t drop = 0;
    while (drop + 1 < observations_.size() && total > max_observation_points_) {
        total -= observations_[drop].cloud ? observations_[drop].cloud->size() : 0;
        ++drop;
    }
    observations_.erase(observations_.begin(), observations_.begin() + drop);
    observations_truncated_ = true;
    // 限频: 达到上限后每帧都会触发 trim, 逐帧打印会刷屏(实测长会话日志被此占满)
    static size_t trim_log_count = 0;
    if (++trim_log_count <= 3 || trim_log_count % 500 == 0) {
        std::cout << "[PcdMapManager] observations trimmed: dropped " << drop
                  << " oldest frames (cap " << max_observation_points_
                  << " pts, " << observations_.size() << " frames left; log every 500th); "
                  << "保存时将跳过动态点过滤" << std::endl;
    }
}

bool PcdMapManager::saveMap(const std::string& name) {
    std::lock_guard<std::mutex> lock(m_mutex_);
    if (!global_map_ || global_map_->empty()) {
        std::cerr << "[PcdMapManager] Nothing to save" << std::endl;
        return false;
    }

    // 全部过滤/纠偏在局部工作副本上完成；只有写临时文件并成功 rename 后才提交到
    // global_map_，写盘失败不破坏当前会话正在使用的地图。
    CloudType::Ptr work(new CloudType(*global_map_));
    // 动态点剔除: 统计每个体素在多少帧观测里出现过, 只保留 >= dynamic_min_views 的.
    // 单帧瞬态(行人/门/反光)在多帧统计里会被自然淘汰; 静态结构在多帧里重复出现.
    if (dynamic_min_views_ > 1 && observations_truncated_) {
        std::cout << "[PcdMapManager] WARN observations 已被截断, 跳过动态点过滤 "
                     "(否则会按『未观测』误删老静态点)" << std::endl;
    }
    // ground_posegraph_applied_: 地面位姿图已把 global_map_ 平移过, 但 observations_ 还是
    // 平移前的坐标; 再按观测体素过滤会把整张图按"未观测"误删, 所以已应用后跳过过滤.
    if (dynamic_min_views_ > 1 && !observations_.empty() && !observations_truncated_ &&
        !ground_posegraph_applied_) {
        const float leaf = static_cast<float>(std::max(0.10, save_voxel_ * 2.0));
        std::unordered_map<int64_t, uint8_t> hits;
        hits.reserve(static_cast<size_t>(work->size()) * 2 + 1);
        auto vkey = [&](float x, float y, float z) -> int64_t {
            const int64_t ix = static_cast<int64_t>(std::floor(x / leaf)) & 0x1FFFFF;
            const int64_t iy = static_cast<int64_t>(std::floor(y / leaf)) & 0x1FFFFF;
            const int64_t iz = static_cast<int64_t>(std::floor(z / leaf)) & 0x1FFFFF;
            return (ix << 42) | (iy << 21) | iz;
        };
        for (const auto& ob : observations_) {
            if (!ob.cloud) continue;
            // 每个**帧**对同一体素最多 +1。以前按点数累加: 同一帧里一个行人几十个点
            // 就能越过 dynamic_min_views(=2), 语义("在 >=N 帧里出现过")完全失效。
            std::unordered_set<int64_t> seen;
            seen.reserve(ob.cloud->size() * 2 + 1);
            for (const auto& p : ob.cloud->points) {
                if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
                const int64_t k = vkey(p.x, p.y, p.z);
                if (!seen.insert(k).second) continue;
                uint8_t& h = hits[k];
                if (h < 255) ++h;
            }
        }
        CloudType::Ptr filtered(new CloudType());
        filtered->reserve(work->size());
        size_t removed = 0;
        for (const auto& p : work->points) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            const auto it = hits.find(vkey(p.x, p.y, p.z));
            // 观测表里没有的点 (载入/合并的旧图、append 的底图等) 不是"单帧动态点",
            // 必须保留; 只有确实被观测到但帧数不足的点才剔除.
            if (it == hits.end() || it->second >= dynamic_min_views_) {
                filtered->push_back(p);
            } else {
                ++removed;
            }
        }
        filtered->width = static_cast<uint32_t>(filtered->size());
        filtered->height = 1;
        filtered->is_dense = false;
        work = filtered;
        std::cout << "[PcdMapManager] dynamic filter: kept "
                  << work->size() << ", removed " << removed
                  << " single-view points (min_views=" << dynamic_min_views_ << ")" << std::endl;
    }

    // [开关] 手持建图: 保存前用后端 z-only 地面位姿图把地面锁到 z=0.
    bool ground_applied_now = false;
    if (ground_posegraph_enable_ && !ground_posegraph_applied_ && !observations_.empty()) {
        if (applyGroundPosegraph(observations_, work)) ground_applied_now = true;
    }

    // 服务接口文档允许绝对路径; 之前无条件拼 map_dir_ 会把
    // /tmp/map.pcd 变成 ./tmp/map.pcd 这类错误路径.
    const std::string path = (!name.empty() && name[0] == '/')
        ? name : map_dir_ + "/" + name;
    // 原子保存: 先写唯一临时文件，成功后 rename 覆盖目标；失败不截断正式地图。
    const std::string tmp = path + ".tmp." + std::to_string(static_cast<long long>(::getpid()));
    if (pcl::io::savePCDFileBinary(tmp, *work) == -1) {
        std::remove(tmp.c_str());
        std::cerr << "[PcdMapManager] Save failed: " << path << std::endl;
        return false;
    }
    if (std::rename(tmp.c_str(), path.c_str()) != 0) {
        std::remove(tmp.c_str());
        std::cerr << "[PcdMapManager] Save rename failed: " << path << std::endl;
        return false;
    }
    global_map_ = work;
    rebuildVoxels(save_voxel_);
    if (ground_applied_now) ground_posegraph_applied_ = true;
    std::cout << "[PcdMapManager] Saved: " << path
              << " (" << global_map_->size() << " pts)" << std::endl;
    return true;
}

void PcdMapManager::unlockForMapping() {
    std::lock_guard<std::mutex> lock(m_mutex_);
    final_map_locked_ = false;   // 2026-12-02 B-I2: finalize 锁死后, 下一个建图会话开始时解锁
}

bool PcdMapManager::loadMap(const std::string& name) {
    resetRealtimeGridCache();   // 2026-12-03: 换了地图, 常驻整图/上次结果作废
    final_map_locked_ = false;   // 2026-12-02 B-I2: 载图 = 新会话, 上个扩展会话的锁不能带过来
    // 2026-12-01: 换图/载图 -> 实时栅格累加器必须重建, 否则新老图混在一张栅格里
    const std::string path = (!name.empty() && name[0] == '/')
        ? name : map_dir_ + "/" + name;
    CloudType::Ptr cloud(new CloudType());
    if (pcl::io::loadPCDFile(path, *cloud) == -1) {
        std::cerr << "[PcdMapManager] Load failed: " << path << std::endl;
        return false;
    }
    std::lock_guard<std::mutex> lock(m_mutex_);
    global_map_ = cloud;
    rebuildVoxels(save_voxel_);
    observations_.clear();   // 纯 PCD 无逐帧原点, 射线类策略退回整体点云
    ground_posegraph_applied_ = false;
    // 换图必须丢弃旧建图关键帧/锚点, 否则后续 addSubMap/backend 会
    // 把上一张地图的关键帧重新拼回来.
    submaps_.clear();
    m_frontier_anchor_ = PoseStamped{};
    m_grid_data.clear();
    m_grid_w = 0;
    m_grid_h = 0;
    m_grid_revision = 0;
    ++m_revision_;
    std::cout << "[PcdMapManager] Loaded: " << path
              << " (" << global_map_->size() << " pts)" << std::endl;
    return true;
}

bool PcdMapManager::appendMap(const std::string& name) {
    resetRealtimeGridCache();   // 2026-12-03
    final_map_locked_ = false;   // 2026-12-02 B-I2
    PoseStamped identity;
    identity.time = -1.0;
    return appendMap(name, identity, true, 1.0);
}

bool PcdMapManager::appendMap(const std::string& name, const PoseStamped& initial,
                              bool align, double max_fitness) {
    const std::string path = (!name.empty() && name[0] == '/')
        ? name : map_dir_ + "/" + name;
    CloudType::Ptr source(new CloudType());
    if (pcl::io::loadPCDFile(path, *source) == -1 || source->empty()) {
        std::cerr << "[PcdMapManager] Append load failed: " << path << std::endl;
        return false;
    }

    std::lock_guard<std::mutex> lock(m_mutex_);
    if (!global_map_) global_map_.reset(new CloudType());

    Eigen::Matrix4f guess = Eigen::Matrix4f::Identity();
    if (initial.time >= 0.0) {
        guess.block<3,3>(0,0) = initial.rot.cast<float>();
        guess.block<3,1>(0,3) = initial.trans.cast<float>();
    }
    Eigen::Matrix4f final_tf = guess;

    if (align && !global_map_->empty() && source->size() > 50) {
        const double leaf = std::max(0.05, save_voxel_);
        CloudType::Ptr target_ds(new CloudType());
        CloudType::Ptr source_ds(new CloudType());
        voxelDownsampleXYZI(*global_map_, leaf, *target_ds);
        voxelDownsampleXYZI(*source, leaf, *source_ds);

        pcl::IterativeClosestPoint<PointType, PointType> icp;
        icp.setMaximumIterations(60);
        icp.setMaxCorrespondenceDistance(1.0);
        icp.setTransformationEpsilon(1e-6);
        icp.setEuclideanFitnessEpsilon(1e-6);
        icp.setInputSource(source_ds);
        icp.setInputTarget(target_ds);
        CloudType::Ptr aligned(new CloudType());
        icp.align(*aligned, guess);
        if (!icp.hasConverged()) {
            std::cerr << "[PcdMapManager] Session alignment did not converge: " << path << std::endl;
            return false;
        }
        const double fitness = icp.getFitnessScore();
        if (fitness > max_fitness) {
            std::cerr << "[PcdMapManager] Reject session map: fitness=" << fitness
                      << " > " << max_fitness << std::endl;
            return false;
        }
        final_tf = icp.getFinalTransformation();
        std::cout << "[PcdMapManager] Session aligned: fitness=" << fitness
                  << " t=" << final_tf.block<3,1>(0,3).transpose() << std::endl;
    }

    CloudType::Ptr transformed(new CloudType());
    pcl::transformPointCloud(*source, *transformed, final_tf);
    *global_map_ += *transformed;

    const double leaf = std::max(0.02, save_voxel_);
    CloudType::Ptr filtered(new CloudType());
    voxelDownsampleXYZI(*global_map_, leaf, *filtered);
    global_map_ = filtered;
    rebuildVoxels(leaf);
    observations_.clear();
    ground_posegraph_applied_ = false;
    ++m_revision_;
    std::cout << "[PcdMapManager] Appended: " << path
              << " (" << source->size() << " pts, total " << global_map_->size() << ")" << std::endl;
    return true;
}

bool PcdMapManager::getGlobalMap(PointVec& out) {
    const auto t0 = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(m_mutex_);
    if (!global_map_ || global_map_->empty()) return false;
    out.clear();
    out.reserve(global_map_->size());
    for (const auto& pt : *global_map_) {
        out.push_back(pt);
    }
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0).count();
    if (ms > 50.0) {
        // 2026-12-08 性能观测: 这次拷贝全程持 m_mutex_, 超过 50ms 会挡住入图/取锚点。
        std::cout << "[PcdMapManager] getGlobalMap " << out.size() << " pts in "
                  << ms << " ms (map lock held)" << std::endl;
    }
    return true;
}

bool PcdMapManager::addSubMap(const KeyFrame& kf) {
    if (!kf.cloud || kf.cloud->empty()) return false;
    if (final_map_locked_) return false;   // 合并图已锁定 (扩展建图存图后)

    // PCL 的宽高契约: width*height == points.size().
    // 关键帧点云多是 push_back 拼出来的 (width/height 还是 0), 而
    // pcl::transformPointCloud 会算 height = size/width —— width 为 0 时
    // 整数除零直接 SIGFPE (实测崩在 BackendWorker -> addSubMap -> transformPointCloud).
    if (kf.cloud->width == 0 || kf.cloud->width * kf.cloud->height != kf.cloud->size()) {
        static std::atomic<int> warned{0};
        if (warned.fetch_add(1) < 3) {
            std::cerr << "[PcdMapManager] keyframe cloud dims w=" << kf.cloud->width
                      << " h=" << kf.cloud->height << " n=" << kf.cloud->size()
                      << " -> normalized to w=n,h=1" << std::endl;
        }
        kf.cloud->width = static_cast<uint32_t>(kf.cloud->size());
        kf.cloud->height = 1;
        kf.cloud->is_dense = false;
    }

    std::lock_guard<std::mutex> lock(m_mutex_);
    Submap sm;
    sm.pose = kf.pose;
    sm.world_pose = poseMul(m_frontier_anchor_, kf.pose);
    sm.cloud = kf.cloud;
    submaps_.push_back(sm);

    // 若后端已发生过回环修正, 新关键帧也要平移到修正坐标系下, 保证与重建后的地图连续
    const PoseStamped eff_pose = sm.world_pose;

    CloudType::Ptr transformed(new CloudType());
    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    T.block<3,3>(0,0) = eff_pose.rot.cast<float>();
    T.block<3,1>(0,3) = eff_pose.trans.cast<float>();
    pcl::transformPointCloud(*kf.cloud, *transformed, T);

    // 增量体素累积: 只处理这一帧的新点, 不再对整张累积图重跑 VoxelGrid。
    // (以前在第 N 个关键帧上要重滤 N 帧的点, 建图越久单帧越慢, 直接拖慢 SLAM 位姿/TF。)
    accumulateCloud(*transformed, save_voxel_);
    // 2026-12-01: 增量实时栅格 --- 只把本帧新加的点盖进去 (与全量重推相比 O(帧点数) vs O(全图))

    // 保存逐帧观测(原点=修正后位置), 供射线投射类栅格策略使用
    Observation ob;
    ob.origin = eff_pose.trans;
    ob.cloud = transformed;
    observations_.push_back(ob);
    trimSubmaps();
    trimObservations();

    ++m_revision_;
    // 2026-12-02 诊断: 每合入一个关键帧打一次 (前 5 次 + 每 20 次),
    // 用来判断"后端到底有没有在合并关键帧"
    {
        // 2026-12-03: 原来是函数级 static (整个进程共用), 换 map manager 后计数不归零,
        // 新会话的前几个子图根本不打印, 排障时误以为"没有子图"。改成按实例计数。
        const int n = ++m_submap_log_n;
        if (n <= 5 || n % 20 == 0) {
            std::cout << "[PcdMapManager] submap #" << n << " pts=" << transformed->size()
                      << " obs=" << observations_.size() << std::endl;
        }
    }
    return true;
}

bool PcdMapManager::onBackendOptimized(const std::vector<PoseStamped>& corrected, bool final_pass) {
    if (corrected.empty()) return false;
    if (final_map_locked_) return false;   // 合并图已锁定 (扩展建图存图后)

    std::lock_guard<std::mutex> lock(m_mutex_);
    if (submaps_.empty()) return false;
    if (submaps_truncated_) {
        std::cout << "[PcdMapManager] WARN submaps 已截断, 跳过后端重建 "
                     "(保留增量 global_map_, 避免用不完整关键帧重建丢图)" << std::endl;
        return false;
    }

    // ⚠ **必须按帧对齐, 不能按下标**: 后端是异步的、可能只消化了前 k 个关键帧,
    // 而 submaps_ 是本地全部关键帧。按下标配对会把"第 i 个后端位姿"套到"第 i 个本地点云"上,
    // 一旦后端滞后几帧, 第 i 个其实不是同一帧 -> 整张图错位/旋转叠加。
    // 实机症状正是: 平时正常, **一触发重建就突然全糊、像全部旋转叠加**(重建前后 anchor 跳 5~36m)。
    // 每个关键帧的 pose.time 唯一, 用时间戳匹配 (容差 0.2s)。
    std::vector<int> kf_of_corr(corrected.size(), -1);
    for (size_t i = 0; i < corrected.size(); ++i) {
        int best = -1;
        double best_dt = 1e9;
        for (size_t j = 0; j < submaps_.size(); ++j) {
            const double dt = std::fabs(submaps_[j].pose.time - corrected[i].time);
            if (dt < best_dt) { best_dt = dt; best = static_cast<int>(j); }
        }
        if (best >= 0 && best_dt <= 0.2) kf_of_corr[i] = best;
    }
    // 匹配上的帧数太少 -> 说明本地/后端两套数据没法对齐, 宁可不重建也不能出错图
    size_t matched = 0;
    for (int v : kf_of_corr) if (v >= 0) ++matched;
    if (matched < 2) {
        std::cout << "[PcdMapManager] skip rebuild: only " << matched
                  << "/" << corrected.size() << " backend poses matched local keyframes by time"
                  << std::endl;
        return false;
    }

    // 前沿锚点 A = G_last * P_last^{-1} (同一帧!), 供 pipeline 把之后的新位姿换到修正系
    const int last_matched_kf = [&]() {
        for (size_t i = corrected.size(); i-- > 0;)
            if (kf_of_corr[i] >= 0) return kf_of_corr[i];
        return -1;
    }();
    if (last_matched_kf < 0) return false;
    // 取该帧在后端结果里的修正位姿 (used[] 还没填, 直接用 corrected)
    PoseStamped last_corrected;
    for (size_t i = 0; i < corrected.size(); ++i) {
        if (kf_of_corr[i] == last_matched_kf) { last_corrected = corrected[i]; break; }
    }
    const PoseStamped& raw_last = submaps_[last_matched_kf].pose;
    PoseStamped anchor_new = poseMul(last_corrected, poseInv(raw_last));

    // 每个本地关键帧的最终位姿: 必须**全部**在修正坐标系里。
    //   匹配上后端的帧 -> 用后端修正位姿 G;
    //   后端还没消化的帧 -> 用 A ∘ P_raw (与 addSubMap 的增量累积同一套变换)。
    // 以前未匹配的帧直接用 P_raw (odom 系), 与 G 混在一张图里 -> 重建后出现整体错位,
    // 表现就是"一回环地图反而更差"(新旧两段各在一个坐标系里, 墙变成双线)。
    std::vector<PoseStamped> used(submaps_.size());
    size_t backfilled = 0;
    for (size_t j = 0; j < submaps_.size(); ++j) {
        used[j] = poseMul(anchor_new, submaps_[j].pose);
        ++backfilled;
    }
    for (size_t i = 0; i < corrected.size(); ++i) {
        if (kf_of_corr[i] >= 0) {
            used[kf_of_corr[i]] = corrected[i];
            if (backfilled > 0) --backfilled;
        }
    }

    // 兜底: 相邻两帧之间的真实修正量不应有多大。超过阈值说明对齐/后端出了问题,
    // 保留上一次的锚点并告警, 避免把整张图瞬间平移旋转出去 (这才是"突然全糊"的直接表现)。
    // 注意要比较"最新关键帧在修正前后的位姿跳变", 不能比较 anchor.trans 的
    // 绝对差: anchor 包含累计旋转, 它作用在远离原点的平移上会放大出虚假的大跳变
    // (实测位姿只修正 2.67m 时 anchor.trans 差了 4.41m, 导致真回环被误拒并留下接缝).
    const PoseStamped prev_frontier_pose = poseMul(m_frontier_anchor_, raw_last);
    const double dt_anchor = (last_corrected.trans - prev_frontier_pose.trans).norm();
    const Eigen::AngleAxisd aa(last_corrected.rot * prev_frontier_pose.rot.transpose());
    // 建图结束时的批量回环精化 (final_pass): 之后不再有新帧靠锚点续接, 最新帧的位移可以超过门限
    if (!final_pass &&
        (dt_anchor > m_max_correction_trans_m || std::fabs(aa.angle()) > m_max_correction_rot_rad)) {
        std::cout << "[PcdMapManager] WARN reject correction: d_trans=" << dt_anchor
                  << "m d_rot=" << std::fabs(aa.angle()) * 180.0 / M_PI
                  << "deg (limits " << m_max_correction_trans_m << "m/"
                  << m_max_correction_rot_rad * 180.0 / M_PI << "deg); keep previous anchor"
                  << std::endl;
        return false;
    }
    m_frontier_anchor_ = anchor_new;
    // 记录每个关键帧在当前修正坐标系下的位姿: 观测截断时最终栅格用完整 submaps_ 重建
    for (size_t j = 0; j < submaps_.size(); ++j) {
        submaps_[j].world_pose = (j < used.size()) ? used[j]
                                                   : poseMul(anchor_new, submaps_[j].pose);
    }

    // 旧 observations_ 马上会被重建结果整体替换; 先释放, 降低长图全量重建的峰值内存.
    observations_.clear();
    observations_.shrink_to_fit();

    // 尾部未匹配的本地帧用原始位姿占位 (见上)
    (void)raw_last;

    // 流式体素累加: 不物化整张拼接点云 (35M 点 ≈ 1.7GB), 每个关键帧变换后直接累加,
    // 峰值内存省掉这一份; 结果与先拼接再体素滤波完全一致.
    size_t total_pts = 0;
    for (const auto& sm : submaps_) total_pts += sm.cloud->size();
    VoxelAccumulatorXYZI acc(std::max(0.02, save_voxel_));
    acc.reserve(total_pts);
    std::vector<Observation> rebuilt_obs;
    rebuilt_obs.reserve(submaps_.size());
    for (size_t i = 0; i < submaps_.size(); ++i) {
        const PoseStamped* pose = (i < used.size()) ? &used[i] : &submaps_[i].pose;
        Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
        T.block<3,3>(0,0) = pose->rot.cast<float>();
        T.block<3,1>(0,3) = pose->trans.cast<float>();
        CloudType::Ptr transformed(new CloudType());
        pcl::transformPointCloud(*submaps_[i].cloud, *transformed, T);
        acc.add(*transformed);

        Observation ob;
        ob.origin = pose->trans;
        ob.cloud = transformed;
        rebuilt_obs.push_back(ob);
    }
    observations_ = std::move(rebuilt_obs);
    observations_truncated_ = false;   // 重建后是完整的一批
    trimObservations();

    // 注意: 这里必须用 int64 版本. 关键帧堆出来的图跨度大且含少量远点,
    // pcl::VoxelGrid 的 int32 索引会溢出并静默返回原始点云 (实测 10.1 M 点原样写盘).
    CloudType::Ptr filtered(new CloudType());
    acc.emit(*filtered);
    global_map_ = filtered;
    rebuildVoxels(save_voxel_);

    std::cout << "[PcdMapManager] Rebuilt map from backend poses: " << used.size() << " kfs"
              << " (matched " << matched << "/" << corrected.size() << " backend poses, "
              << backfilled << " anchor-filled)"
              << " (" << global_map_->size() << " pts), anchor trans="
              << m_frontier_anchor_.trans.norm() << " m" << std::endl;
    ++m_revision_;
    return true;
}

bool PcdMapManager::getCorrectionAnchor(PoseStamped& out) {
    std::lock_guard<std::mutex> lock(m_mutex_);
    out = m_frontier_anchor_;
    return true;
}







// 把 local 的已知格 (free/occupied) 并入 full: 画布不够就先扩 (旧内容搬到新位置,
// 其余 unknown), local 的 unknown 不覆盖 full 的旧值。与实时 /map 局部窗口同一语义:
// 局部/最近窗口重建没看到的格子不代表地图上未知, 不能整块覆盖 ——
// 新的 free 仍清旧 occupied, 新的 occupied 盖旧 free。
static void mergeKnownCells(rosiwit_slam::GridInfo& full,
                            const rosiwit_slam::GridInfo& local) {
    if (local.data.empty() || local.width <= 0 || local.height <= 0) return;
    if (full.data.empty()) { full = local; return; }
    const double res = local.resolution;
    if (std::abs(full.resolution - res) > 1e-9) return;   // 调用方保证同分辨率
    // 整图需要覆盖的世界范围 = 旧整图 ∪ 本次局部结果
    const double lx0 = local.origin_x, ly0 = local.origin_y;
    const double lx1 = lx0 + local.width * res, ly1 = ly0 + local.height * res;
    const double fx0 = std::min(full.origin_x, lx0), fy0 = std::min(full.origin_y, ly0);
    const double fx1 = std::max(full.origin_x + full.width * res, lx1);
    const double fy1 = std::max(full.origin_y + full.height * res, ly1);
    if (fx0 < full.origin_x - 1e-9 || fy0 < full.origin_y - 1e-9 ||
        fx1 > full.origin_x + full.width * res + 1e-9 ||
        fy1 > full.origin_y + full.height * res + 1e-9) {
        // 整图 bbox 不够: 重新分配, 旧内容搬到新位置, 其余 unknown(-1)
        rosiwit_slam::GridInfo nf;
        nf.resolution = res;
        nf.origin_x = fx0;
        nf.origin_y = fy0;
        nf.width = static_cast<int>(std::ceil((fx1 - fx0) / res - 1e-9));
        nf.height = static_cast<int>(std::ceil((fy1 - fy0) / res - 1e-9));
        nf.data.assign(static_cast<size_t>(nf.width) * nf.height, -1);
        const int oox = static_cast<int>(std::lround((full.origin_x - fx0) / res));
        const int ooy = static_cast<int>(std::lround((full.origin_y - fy0) / res));
        for (int y = 0; y < full.height; ++y) {
            const int ty = y + ooy;
            if (ty < 0 || ty >= nf.height) continue;
            for (int x = 0; x < full.width; ++x) {
                const int tx = x + oox;
                if (tx < 0 || tx >= nf.width) continue;
                nf.data[static_cast<size_t>(ty) * nf.width + tx] =
                    full.data[static_cast<size_t>(y) * full.width + x];
            }
        }
        full = std::move(nf);
    }
    const int offx = static_cast<int>(std::lround((lx0 - full.origin_x) / res));
    const int offy = static_cast<int>(std::lround((ly0 - full.origin_y) / res));
    for (int y = 0; y < local.height; ++y) {
        const int ty = y + offy;
        if (ty < 0 || ty >= full.height) continue;
        for (int x = 0; x < local.width; ++x) {
            const int8_t v = local.data[static_cast<size_t>(y) * local.width + x];
            if (v < 0) continue;
            const int tx = x + offx;
            if (tx < 0 || tx >= full.width) continue;
            full.data[static_cast<size_t>(ty) * full.width + tx] = v;
        }
    }
}

// 生成/保存的 2D 图以常驻整图 (实时 /map 的底图) 为底, 只并入 info 的已知格。
// 长时建图观测点超过 max_observation_points 后, 磁盘上的最终重建只看得见最近一批
// 关键帧; 不垫上整图, 最早走过的区域会在保存的 pgm 里变灰 (2026-12-07 14003AO7)。
void PcdMapManager::overlayRealtimeBase(GridInfo& info) {
    std::shared_ptr<const GridInfo> base;
    {
        std::lock_guard<std::mutex> lk(m_grid_mu);
        if (!m_rt_full || m_rt_full->data.empty() ||
            std::abs(m_rt_full->resolution - info.resolution) > 1e-9) {
            return;   // 没建过实时图 (或分辨率不同): 退回只用本次重建
        }
        base = std::make_shared<GridInfo>(*m_rt_full);   // 常驻整图归栅格线程写, 持锁拷一份
    }
    GridInfo merged = *base;
    mergeKnownCells(merged, info);
    info = std::move(merged);
}

bool PcdMapManager::generateGridMap(double resolution) {
    // 地图生成不再全程持有 m_mutex_: 先快照观测/点云, 在锁外重建栅格,
    // 最后只短暂加锁写回. 否则 0.05m 栅格重建会阻塞前端 addSubMap,
    // 进而阻塞 SLAM 位姿/TF 发布, 表现成 TF 断树、只看到 costmap.
    std::vector<Observation> observations;
    CloudType::Ptr global_map;
    GridMapConfig cfg;
    GridPostConfig post;
    std::string gen_name;
    double save_voxel = 0.3;
    uint64_t build_revision = 0;
    std::vector<Submap> submaps_snap;
    bool obs_truncated = false;
    {
        std::lock_guard<std::mutex> lock(m_mutex_);
        // 同一地图 revision + 同分辨率直接复用缓存, 避免保存/查询重复跑
        // 全量 RANSAC/栅格化.
        if (m_grid_w > 0 && std::abs(m_grid_res - resolution) < 1e-9 &&
            m_grid_revision == m_revision_) {
            return true;
        }
        build_revision = m_revision_;
        if (!global_map_ || global_map_->empty()) return false;
        observations = observations_;
        obs_truncated = observations_truncated_;
        if (obs_truncated) submaps_snap = submaps_;
        global_map = global_map_;
        if (observations.empty() && global_map) {
            global_map.reset(new CloudType(*global_map));
        }
        cfg = grid_cfg_;
        post = grid_realtime_post_cfg_;   // 实时分辨率不能用最终 0.05 的骨架/大去噪
        gen_name = grid_gen_name_;
        save_voxel = save_voxel_;
    }
    // 观测被截断 (丢最旧帧) 时不能只用最近的残片重建栅格, 否则存出的 pgm 只含最近一段轨迹;
    // 用完整 submaps_ (当前修正位姿) 重建全量逐帧观测。
    if (obs_truncated && !submaps_snap.empty()) {
        buildObservationsFromSubmaps(submaps_snap, observations);
    }

    auto gen = GridMapFactory::create(gen_name);
    if (!gen) gen = GridMapFactory::create("height_projection");
    if (!gen) return false;

    cfg.resolution = resolution;
    cfg.point_spacing = save_voxel;

    GridInfo info;
    const bool ok = !observations.empty()
        ? gen->buildFromObservations(observations, Eigen::Vector3d::Zero(), cfg, info)
        : gen->build(global_map, Eigen::Vector3d::Zero(), cfg, info);
    if (!ok) return false;

    post.resolution = info.resolution;
    post.point_spacing = save_voxel;
    applyGridPostProcess(info, post);
    overlayPriorGrid(info);   // 扩展建图: 旧区域 free space 用旧图补
    overlayRealtimeBase(info);   // 观测被上限截断时, 常驻整图补回最近窗口之外

    {
        std::lock_guard<std::mutex> lock(m_mutex_);
        m_grid_data = info.data;
        m_grid_w = info.width;
        m_grid_h = info.height;
        m_grid_res = info.resolution;
        m_grid_ox = info.origin_x;
        m_grid_oy = info.origin_y;
        m_grid_revision = build_revision;
    }
    std::cout << "[PcdMapManager] Generated grid map (" << gen->name() << "): "
              << info.width << "x" << info.height << std::endl;
    return true;
}

bool PcdMapManager::saveGridMap(const std::string& pgm_path, const std::string& yaml_path,
                                  double resolution) {
    return saveGridMap(pgm_path, yaml_path, resolution, "map");
}

bool PcdMapManager::saveGridMap(const std::string& pgm_path, const std::string& yaml_path,
                                  double resolution, const std::string& frame_id) {
    // 快照 + 锁外构建: 以前整段 (栅格化 + RANSAC 后处理 + 写 PGM/YAML) 都持 m_mutex_,
    // 保存一张 0.05m 地图期间前端 addSubMap 全被阻塞 -> SLAM 位姿/TF 停发, App 端表现为"卡死"。
    // 现在只在取快照/写回结果时持锁, 与 generateGridMap 的做法一致。
    std::vector<Observation> observations;
    CloudType::Ptr global_map;
    GridMapConfig cfg;
    GridPostConfig post;
    std::string gen_name;
    double save_voxel = 0.3;
    std::vector<Submap> submaps_snap;
    bool obs_truncated = false;
    {
        std::lock_guard<std::mutex> lock(m_mutex_);
        if (!global_map_ || global_map_->empty()) return false;
        observations = observations_;
        obs_truncated = observations_truncated_;
        if (obs_truncated) submaps_snap = submaps_;
        global_map = global_map_;
        if (observations.empty() && global_map) {
            // 锁外使用: 不能和写入方共享同一份点云
            global_map.reset(new CloudType(*global_map));
        }
        cfg = grid_cfg_;
        post = grid_post_cfg_;
        gen_name = grid_gen_name_;
        save_voxel = save_voxel_;
    }
    // 观测被截断时用完整 submaps_ 重建全量逐帧观测, 保证落盘 PGM 覆盖完整轨迹
    if (obs_truncated && !submaps_snap.empty()) {
        buildObservationsFromSubmaps(submaps_snap, observations);
    }

    auto gen = GridMapFactory::create(gen_name);
    if (!gen) gen = GridMapFactory::create("height_projection");
    if (!gen) return false;

    cfg.resolution = resolution;
    cfg.point_spacing = save_voxel;

    GridInfo info;
    const bool ok = !observations.empty()
        ? gen->buildFromObservations(observations, Eigen::Vector3d::Zero(), cfg, info)
        : gen->build(global_map, Eigen::Vector3d::Zero(), cfg, info);
    if (!ok) return false;

    post.resolution = info.resolution;
    post.point_spacing = save_voxel;
    applyGridPostProcess(info, post);
    // 扩展建图: 存盘图同样要和旧图并集 (画布 + free space), 否则 pgm 只有本会话大小
    // (实机 2026-12-01: 只补了质量门限那张图, 存出来的 pgm 是 60m 见方).
    overlayPriorGrid(info);
    // 落盘图的底 = 常驻整图 (实时 /map 用的同一份): max_observation_points 截断后,
    // 最终质量重建只覆盖最近一批观测; 只并入它的已知格, 早先走过的区域不会缺片区。
    overlayRealtimeBase(info);
    cropToKnown(info);        // 与实时 /map 同一裁剪口径

    if (!saveGridMapPGM(info, pgm_path, yaml_path, frame_id)) return false;

    {
        std::lock_guard<std::mutex> lock(m_mutex_);
        m_grid_data = info.data;
        m_grid_w = info.width;
        m_grid_h = info.height;
        m_grid_res = info.resolution;
        m_grid_ox = info.origin_x;
        m_grid_oy = info.origin_y;
    }
    std::cout << "[PcdMapManager] Grid map saved (" << gen->name() << "): " << pgm_path
              << " (" << info.width << "x" << info.height << ")" << std::endl;
    return true;
}

// 2026-12-01: 把栅格画布裁到"已知格子 (自由+占据) 的包围盒 + margin"。
// 实测: 一次新建图, ray 射到 40m 外但只有几万格有效 ->
// 画布被拉到 1364x1348 (68x67m), 93.9% 是从未观测的灰格。
// 裁剪后与 nav 的 map.pgm 形态一致。
static void cropToKnown(rosiwit_slam::GridInfo& g, int margin) {
    if (g.width <= 0 || g.height <= 0 || g.data.empty()) return;
    int x0 = g.width, x1 = -1, y0 = g.height, y1 = -1;
    for (int y = 0; y < g.height; ++y) {
        for (int x = 0; x < g.width; ++x) {
            if (g.data[static_cast<size_t>(y) * g.width + x] >= 0) {
                if (x < x0) x0 = x;
                if (x > x1) x1 = x;
                if (y < y0) y0 = y;
                if (y > y1) y1 = y;
            }
        }
    }
    if (x1 < x0 || y1 < y0) return;
    x0 = std::max(0, x0 - margin);
    y0 = std::max(0, y0 - margin);
    x1 = std::min(g.width - 1, x1 + margin);
    y1 = std::min(g.height - 1, y1 + margin);
    const int w = x1 - x0 + 1;
    const int h = y1 - y0 + 1;
    if (w == g.width && h == g.height) return;
    rosiwit_slam::GridInfo out;
    out.width = w;
    out.height = h;
    out.resolution = g.resolution;
    out.origin_x = g.origin_x + x0 * g.resolution;
    out.origin_y = g.origin_y + y0 * g.resolution;
    out.data.resize(static_cast<size_t>(w) * h, static_cast<int8_t>(-1));
    for (int y = 0; y < h; ++y) {
        const size_t src = static_cast<size_t>(y + y0) * g.width + x0;
        std::copy(g.data.begin() + src, g.data.begin() + src + w,
                  out.data.begin() + static_cast<size_t>(y) * w);
    }
    g = out;
}

void PcdMapManager::setGridTransform(const Eigen::Affine3d& T) {
    // 独立小锁 (2026-12-05): 不和 addSubMap / 旧图栅格争 m_mutex_。
    std::lock_guard<std::mutex> lock(m_grid_T_mu_);
    m_grid_T_ = T;
}

Eigen::Affine3d PcdMapManager::gridTransform() const {
    std::lock_guard<std::mutex> lock(m_grid_T_mu_);
    return m_grid_T_;
}

// 锁外构建 (只用快照数据): T 非单位时把会话观测变换到地图系, 再 ray cast + 后处理 + 旧图联合 + 裁剪。
bool PcdMapManager::buildGridLockedFree(const std::vector<Observation>& observations_in,
                                        const GridMapConfig& cfg_in, const GridPostConfig& post,
                                        const std::string& gen_name, double save_voxel,
                                        const Eigen::Affine3d& T, const GridInfo& prior, bool has_prior,
                                        GridInfo& out) const {
    std::vector<Observation> observations = observations_in;
    auto gen = GridMapFactory::create(gen_name);
    if (!gen) gen = GridMapFactory::create("height_projection");
    if (!gen) return false;
    GridMapConfig cfg = cfg_in;
    // 地面: 保持 cfg.ground_z = NaN -> fitGround() 每帧 "2% 分位先验 + 薄层 RANSAC" (ROS2 同一份代码)
    // 没有观测就不出图 (切图空窗期从 (0,0,0) 发射线会得到全灰怪图, 2026-12-02)
    if (observations.empty()) return false;
    if (!T.isApprox(Eigen::Affine3d::Identity(), 1e-9)) {
        for (auto& ob : observations) {
            if (!ob.cloud || ob.cloud->empty()) continue;
            CloudType::Ptr c(new CloudType());
            pcl::transformPointCloud(*ob.cloud, *c, Eigen::Affine3f(T));
            c->width = static_cast<uint32_t>(c->size());
            c->height = 1;
            ob.cloud = c;
            ob.origin = T * ob.origin;
        }
    }
    GridInfo info;
    if (!gen->buildFromObservations(observations, Eigen::Vector3d::Zero(), cfg, info)) return false;
    GridPostConfig post2 = post;
    post2.resolution = info.resolution;
    post2.point_spacing = save_voxel;
    applyGridPostProcess(info, post2);
    if (has_prior && !prior.data.empty()) {
        GridInfo merged = info;
        // 与 overlayPriorGrid 同义: 扩画布 + 旧图合进 unknown 格
        rosiwit_slam::unionGrid(merged, prior);
        info = merged;
    }
    cropToKnown(info);
    out = info;
    return out.width > 0 && out.height > 0;
}

bool PcdMapManager::buildFinalGridLike(double resolution, GridInfo& out) {
    std::vector<Observation> observations;
    GridMapConfig cfg;
    GridPostConfig post;
    std::string gen_name;
    double save_voxel = 0.3;
    std::shared_ptr<const GridInfo> prior;
    bool has_prior = false;
    std::vector<Submap> submaps_snap;
    bool obs_truncated = false;
    {
        // 地图锁只在这里短暂持有 (拷观测列表 = 一堆 shared_ptr; 旧图栅格是共享快照, 不拷贝)
        std::lock_guard<std::mutex> lock(m_mutex_);
        if (!global_map_ || global_map_->empty()) return false;
        observations = observations_;
        obs_truncated = observations_truncated_;
        if (obs_truncated) submaps_snap = submaps_;
        cfg = grid_cfg_;
        post = grid_post_cfg_;
        gen_name = grid_gen_name_;
        save_voxel = save_voxel_;
        has_prior = m_has_prior_grid_;
        prior = m_prior_grid_;
    }
    if (obs_truncated && !submaps_snap.empty()) {
        buildObservationsFromSubmaps(submaps_snap, observations);
    }
    const Eigen::Affine3d T = gridTransform();
    cfg.resolution = resolution;
    cfg.point_spacing = save_voxel;
    if (!buildGridLockedFree(observations, cfg, post, gen_name, save_voxel, T,
                             prior ? *prior : GridInfo(), has_prior, out)) {
        return false;
    }
    // 与 saveGridMap 同一口径: 以常驻整图为底, 只并入本次最终重建的已知格。
    overlayRealtimeBase(out);
    cropToKnown(out);
    return out.width > 0 && out.height > 0;
}

bool PcdMapManager::requestRealtimeGrid(double resolution) {
    {
        std::lock_guard<std::mutex> lk(m_grid_mu);
        if (m_grid_stop) return false;
        // 正在建的那张已经过时 -> 不重复排队, 记下最新分辨率即可
        m_grid_pending = true;
        m_grid_pending_res = resolution;
    }
    m_grid_cv.notify_one();
    return true;
}

bool PcdMapManager::pollRealtimeGrid(std::shared_ptr<const GridInfo>& out) {
    std::lock_guard<std::mutex> lk(m_grid_mu);
    if (!m_grid_result) return false;
    out = m_grid_result;   // 共享不可变快照: 只拷指针
    return true;
}

void PcdMapManager::gridWorker() {
    // 重活线程: 认得出名字、排在跟踪线程后面 (2026-12-05)
    rosiwit_common::setCurrentThreadName("slam_grid");
    rosiwit_common::setCurrentThreadNice(rosiwit_common::kNiceHeavyBackground);
    for (;;) {
        double res = 0.05;
        {
            std::unique_lock<std::mutex> lk(m_grid_mu);
            m_grid_cv.wait(lk, [this] { return m_grid_stop || m_grid_pending; });
            if (m_grid_stop) return;
            m_grid_pending = false;
            res = m_grid_pending_res;
        }
        std::vector<Observation> observations;
        GridMapConfig cfg;
        GridPostConfig post;
        std::string gen_name;
        double save_voxel = 0.3;
        std::shared_ptr<const GridInfo> prior;
        bool has_prior = false;
        uint64_t revision = 0;
        {
            // 地图锁只在这里短暂持有 (拷观测列表 = 一堆 shared_ptr)。
            // 2026-12-05 以前这里还按值拷贝旧图栅格: 扩展建图 = 在地图锁里拷 67 MB,
            // 关键帧入图 (addSubMap) 与取栅格变换的线程全被它挡住。
            std::lock_guard<std::mutex> lock(m_mutex_);
            if (!global_map_ || global_map_->empty() || observations_.empty()) continue;
            observations = observations_;
            revision = m_revision_.load();
            cfg = grid_cfg_;
            post = grid_post_cfg_;
            gen_name = grid_gen_name_;
            save_voxel = save_voxel_;
            has_prior = m_has_prior_grid_;
            prior = m_prior_grid_;
        }
        const Eigen::Affine3d T = gridTransform();
        cfg.resolution = res;
        cfg.point_spacing = save_voxel;

        // ---- 2026-12-03 局部窗口: 只重推机器人(最新观测)周围 R+2m 内的观测 ----
        // 全量重推的代价随关键帧数线性涨 (ARM 上一张整站图每次数秒), 1Hz 跟不上。
        // 窗口内仍是同一套 ray cast + 后处理, 结果并进常驻整图, 窗口外保留上次值。
        // 2026-12-08 14003AO7: 之前只限制了"选哪些观测", ray cast 仍用全量 max_range
        // (40m), 0.05m 下局部画布能到 ~5M 格, 单次构建 1s+, 和建图前端抢 CPU。
        // 实时图只需要机器人附近: 射线范围也收在窗口+余量, 半径外保留旧网格、随移动再补;
        // 最终存图 (saveGridMap/buildFinalGridLike) 仍用完整 max_range, 不受影响。
        const bool windowed = realtime_window_m_ > 0.0;
        if (windowed && cfg.max_range > 0.0) {
            const double local_range = realtime_window_m_ + 10.0;
            if (cfg.max_range > local_range) cfg.max_range = local_range;
        }
        std::vector<Observation> sel;
        Eigen::Vector3d center = Eigen::Vector3d::Zero();
        if (windowed) {
            center = observations.back().origin;
            const double r = realtime_window_m_ + 2.0;
            const double r2 = r * r;
            sel.reserve(observations.size());
            for (const auto& ob : observations) {
                const double dx = ob.origin.x() - center.x();
                const double dy = ob.origin.y() - center.y();
                if (dx * dx + dy * dy <= r2) sel.push_back(ob);
            }
            if (sel.empty()) sel = observations;
        } else {
            sel = observations;
        }
        // 地图版本/分辨率/变换都没变 (车静止、没新关键帧): 结果不会变, 不重推
        {
            std::lock_guard<std::mutex> lk(m_grid_mu);
            if (m_grid_result && m_rt_built_revision == revision &&
                std::abs(m_rt_built_res - res) < 1e-9 && m_rt_built_T.isApprox(T, 1e-9)) {
                continue;
            }
        }

        GridInfo info;
        const auto t_build0 = std::chrono::steady_clock::now();
        if (!buildGridLockedFree(sel, cfg, post, gen_name, save_voxel, T,
                                 prior ? *prior : GridInfo(), has_prior, info))
            continue;
        const auto t_build1 = std::chrono::steady_clock::now();
        const int info_w = info.width;
        const int info_h = info.height;
        std::shared_ptr<const GridInfo> done;
        if (windowed) {
            done = mergeRealtimeWindow(info, T * center, realtime_window_m_);
        } else {
            done = std::make_shared<const GridInfo>(std::move(info));
        }
        const auto t_done = std::chrono::steady_clock::now();
        // 性能观测 (2026-12-08): 一行一次局部重建, 现场可直接看出画布/构建/合并耗时。
        {
            using ms_t = std::chrono::duration<double, std::milli>;
            std::cout << "[GridWorker] local " << info_w << "x" << info_h
                      << " cells=" << (static_cast<long long>(info_w) * info_h)
                      << " build_ms=" << std::chrono::duration_cast<ms_t>(t_build1 - t_build0).count()
                      << " merge_ms=" << std::chrono::duration_cast<ms_t>(t_done - t_build1).count()
                      << " obs=" << sel.size() << "/" << observations.size()
                      << " max_range=" << cfg.max_range
                      << " res=" << res << std::endl;
        }
        {
            std::lock_guard<std::mutex> lk(m_grid_mu);
            m_grid_result = done;
            m_rt_built_revision = revision;
            m_rt_built_res = res;
            m_rt_built_T = T;
        }
        // 每轮重建都会临时分配 10~40 MB (data/hits/miss/frame_hit/后处理标签),
        // 主动归还给 OS, 不要留在本线程的 arena 里 (2026-12-07, 14003AO7 内存)。
        malloc_trim(0);
    }
}

// 把局部重建结果整块并进常驻整图 (bbox 自动扩, 本次没覆盖到的格子保留旧值)。
// 返回整图快照。2026-12-05 写时复制: 快照就是常驻整图本身 (共享, 不拷贝);
// 下一轮要改它而上一轮的快照还有人拿着时, 先复制一份再改 —— 交出去的永远不可变。
//   以前每轮都 make_shared 拷一份整图: 扩展建图 = 每秒在 m_grid_mu 里拷 67 MB。
std::shared_ptr<const GridInfo> PcdMapManager::mergeRealtimeWindow(
    const GridInfo& local, const Eigen::Vector3d& center, double R) {
    (void)center; (void)R;   // 窗口只用来选观测; 选中的观测能看到的范围整块并入
    std::lock_guard<std::mutex> lk(m_grid_mu);
    const double res = local.resolution;
    if (!m_rt_full || std::abs(m_rt_full->resolution - res) > 1e-9 || m_rt_full->data.empty()) {
        m_rt_full = std::make_shared<GridInfo>(local);   // 首帧: 整个局部结果作为底图
        return m_rt_full;
    }
    // 写时复制: 常驻整图可能就是上一轮交付出去的快照。引用里除了自己 (m_rt_full) 和结果槽
    // (m_grid_result, 上一轮交付的是同一个对象) 还有别人 -> 外面有读者还拿着它, 先复制再改。
    const long self_refs = (m_grid_result.get() == m_rt_full.get()) ? 2 : 1;
    if (static_cast<long>(m_rt_full.use_count()) > self_refs) {
        m_rt_full = std::make_shared<GridInfo>(*m_rt_full);
    }
    GridInfo& full = *m_rt_full;
    mergeKnownCells(full, local);
    return m_rt_full;
}

void PcdMapManager::resetRealtimeGridCache() {
    std::lock_guard<std::mutex> lk(m_grid_mu);
    m_grid_result.reset();
    m_rt_full.reset();
    m_rt_built_revision = ~static_cast<uint64_t>(0);
}

bool PcdMapManager::generateGridFromCloud(const CloudType::Ptr& cloud, double resolution,
                                          GridInfo& out, bool final_quality,
                                          bool use_prior_grid) {
    if (!cloud || cloud->empty()) return false;
    GridMapConfig cfg;
    GridPostConfig post;
    std::string gen_name;
    double save_voxel = 0.3;
    {
        std::lock_guard<std::mutex> lock(m_mutex_);
        cfg = grid_cfg_;
        post = final_quality ? grid_post_cfg_ : grid_realtime_post_cfg_;
        gen_name = grid_gen_name_;
        save_voxel = save_voxel_;
    }
    auto gen = GridMapFactory::create(gen_name);
    if (!gen) gen = GridMapFactory::create("height_projection");
    if (!gen) return false;

    cfg.resolution = resolution;
    cfg.point_spacing = save_voxel;
    if (!gen->build(cloud, Eigen::Vector3d::Zero(), cfg, out)) return false;
    post.resolution = out.resolution;
    post.point_spacing = save_voxel;
    applyGridPostProcess(out, post);
    if (use_prior_grid) overlayPriorGrid(out);   // 旧图覆盖到的区域补回 free space
    return out.width > 0 && out.height > 0;
}

bool PcdMapManager::getObservations(std::vector<Observation>& out) {
    std::lock_guard<std::mutex> lock(m_mutex_);
    out = observations_;
    return !out.empty();
}

bool PcdMapManager::replaceMap(const CloudType::Ptr& cloud,
                               const std::vector<Observation>& obs) {
    if (!cloud || cloud->empty()) return false;
    resetRealtimeGridCache();   // 2026-12-03: 扩展合并后的新整图, 实时缓存作废
    double voxel = 0.3;
    {
        std::lock_guard<std::mutex> lock(m_mutex_);
        voxel = std::max(0.02, save_voxel_);
        // 会话已结束: 不能再让 addSubMap 往合并图上叠新帧, 也不能让后端用
        // 本会话的 submaps 重建 (那会把旧图整块丢掉)。
        final_map_locked_ = true;
        submaps_.clear();
        submaps_truncated_ = true;
        m_frontier_anchor_ = PoseStamped();
        observations_ = obs;
        observations_truncated_ = false;
    }
    CloudType::Ptr filtered(new CloudType());
    voxelDownsampleXYZI(*cloud, voxel, *filtered);
    {
        std::lock_guard<std::mutex> lock(m_mutex_);
        global_map_ = filtered;
        rebuildVoxels(voxel);
        trimObservations();
        m_grid_w = 0;          // 栅格缓存作废, 下次按合并图重建
        m_grid_h = 0;
        ++m_revision_;
    }
    std::cout << "[PcdMapManager] replaceMap: " << cloud->size() << " -> "
              << filtered->size() << " pts, obs=" << obs.size() << std::endl;
    return true;
}

bool PcdMapManager::setPriorGrid(const GridInfo& grid) {
    if (grid.data.empty() || grid.width <= 0 || grid.height <= 0 || grid.resolution <= 0.0) {
        return false;
    }
    {
        // 锁内只做一次整图拷贝 (交给地图的那一份从此不可变); 之后出栅格取它都是 O(1)
        auto snap = std::make_shared<const GridInfo>(grid);
        std::lock_guard<std::mutex> lock(m_mutex_);
        m_prior_grid_ = std::move(snap);
        m_has_prior_grid_ = true;
        m_grid_w = 0;   // 栅格缓存作废 (下次重建会叠上旧图)
        m_grid_h = 0;
        ++m_revision_;
    }
    std::cout << "[PcdMapManager] prior grid set: " << grid.width << "x" << grid.height
              << " res=" << grid.resolution << std::endl;
    return true;
}

void PcdMapManager::overlayPriorGrid(GridInfo& info) {
    std::shared_ptr<const GridInfo> prior;
    {
        std::lock_guard<std::mutex> lock(m_mutex_);
        if (!m_has_prior_grid_ || !m_prior_grid_ || m_prior_grid_->data.empty()) return;
        prior = m_prior_grid_;   // 共享快照: 锁内不拷贝, 旧图栅格本身不会被改写
    }
    // unionGrid: 画布先扩到 旧图 ∪ 本会话 的世界范围, 再把旧图补到 unknown 格上。
    // 只 overlay 不扩画布会把存出来的图缩成"新扫区域"大小 (实机 2026-12-01).
    const size_t copied = rosiwit_slam::unionGrid(info, *prior);
    if (copied) {
        std::cout << "[PcdMapManager] prior grid merged: " << copied << " cells (" << info.width
                  << "x" << info.height << ")" << std::endl;
    }
}

bool PcdMapManager::loadGridMap(const std::string& pgm_path, const std::string& yaml_path) {
    GridInfo info;
    if (!loadGridMapPGM(pgm_path, yaml_path, info)) return false;
    std::lock_guard<std::mutex> lock(m_mutex_);
    m_grid_data = info.data;
    m_grid_w = info.width;
    m_grid_h = info.height;
    m_grid_res = info.resolution;
    m_grid_ox = info.origin_x;
    m_grid_oy = info.origin_y;
    m_grid_revision = m_revision_ + 1;
    ++m_revision_;
    return true;
}

GridInfo PcdMapManager::getGridInfo() const {
    std::lock_guard<std::mutex> lock(m_mutex_);
    GridInfo info;
    info.width = m_grid_w;
    info.height = m_grid_h;
    info.resolution = m_grid_res;
    info.origin_x = m_grid_ox;
    info.origin_y = m_grid_oy;
    info.data = m_grid_data;
    return info;
}

bool PcdMapManager::setGridMapGenerator(const std::string& name) {
    std::lock_guard<std::mutex> lock(m_mutex_);
    auto gen = GridMapFactory::create(name);
    if (!gen) {
        std::cerr << "[PcdMapManager] Unknown grid generator: " << name << std::endl;
        return false;
    }
    grid_gen_ = std::move(gen);
    grid_gen_name_ = name;
    std::cout << "[PcdMapManager] grid generator -> " << name << std::endl;
    return true;
}


bool PcdMapManager::dumpMapData(const std::string& dir)
{
    std::vector<Observation> observations;
    CloudType::Ptr global_map;
    GridMapConfig cfg;
    std::string gen;
    double save_voxel = 0.3;
    bool truncated = false;
    {
        std::lock_guard<std::mutex> lock(m_mutex_);
        if (!global_map_ || global_map_->empty()) return false;
        observations = observations_;
        global_map.reset(new CloudType(*global_map_));
        cfg = grid_cfg_;
        gen = grid_gen_name_;
        save_voxel = save_voxel_;
        truncated = observations_truncated_;
    }

    createDirectoriesPortable(dir + "/obs");
    if (::access((dir + "/obs").c_str(), F_OK) != 0) return false;

    std::ofstream idx(dir + "/observations.txt");
    if (!idx) return false;
    idx << "# index origin_x origin_y origin_z points file\n";

    size_t total_points = 0, saved = 0;
    for (size_t i = 0; i < observations.size(); ++i) {
        const auto& ob = observations[i];
        if (!ob.cloud || ob.cloud->empty()) continue;
        char name[64];
        std::snprintf(name, sizeof(name), "obs/%06zu.pcd", i);
        if (pcl::io::savePCDFileBinary(dir + "/" + name, *ob.cloud) != 0) continue;
        idx << i << " " << ob.origin.x() << " " << ob.origin.y() << " "
            << ob.origin.z() << " " << ob.cloud->size() << " " << name << "\n";
        total_points += ob.cloud->size();
        ++saved;
    }
    idx.close();

    if (pcl::io::savePCDFileBinary(dir + "/global_map.pcd", *global_map) != 0) return false;

    std::ofstream meta(dir + "/meta.txt");
    meta << "generator " << gen << "\n"
         << "resolution " << cfg.resolution << "\n"
         << "min_height " << cfg.min_height << "\n"
         << "max_height " << cfg.max_height << "\n"
         << "ground_method " << cfg.ground_method << "\n"
         << "ransac_dist_thr " << cfg.ransac_dist_thr << "\n"
         << "save_voxel " << save_voxel << "\n"
         << "observation_frames " << saved << "\n"
         << "observation_points " << total_points << "\n"
         << "observations_truncated " << (truncated ? 1 : 0) << "\n";

    std::cout << "[PcdMapManager] dumpMapData: " << saved << " frames, "
              << total_points << " pts -> " << dir
              << (truncated ? " (WARN: observations were trimmed)" : "") << std::endl;
    return true;
}

} // namespace rosiwit_slam
