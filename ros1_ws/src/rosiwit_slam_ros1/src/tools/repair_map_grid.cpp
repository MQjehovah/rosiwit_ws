// ============================================================================
// repair_map_grid —— 把旧 xzmap 重新生成为带 unknown(-1) 的 PGM。
//
// 旧 height_projection 地图把所有未观测格写成 free，导致全白；本工具从
// <map_dir>/map.xzmap 的关键帧重建逐帧观测，用 ray_casting 生成：
//   0=free(白), 100=occupied(黑), -1=unknown(灰)
// 输出写 <map_dir>/map.repaired.pgm/.yaml，不覆盖原文件。
// ============================================================================
#include <Eigen/Geometry>
#include <pcl/common/transforms.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

#include "algorithms/grid_map/grid_map_io.h"
#include "algorithms/grid_map/grid_map_postprocess.h"
#include "algorithms/grid_map/ray_casting_grid_map.h"
#include "xzmap_reader.h"
#include "slam_core/slam_types.h"

using namespace rosiwit_slam;

namespace {
void cropToKnown(GridInfo& g, int margin = 20) {
    if (g.width <= 0 || g.height <= 0 || g.data.empty()) return;
    int x0 = g.width, x1 = -1, y0 = g.height, y1 = -1;
    for (int y = 0; y < g.height; ++y)
        for (int x = 0; x < g.width; ++x)
            if (g.data[static_cast<size_t>(y) * g.width + x] >= 0) {
                x0 = std::min(x0, x); x1 = std::max(x1, x);
                y0 = std::min(y0, y); y1 = std::max(y1, y);
            }
    if (x1 < x0 || y1 < y0) return;
    x0 = std::max(0, x0 - margin); y0 = std::max(0, y0 - margin);
    x1 = std::min(g.width - 1, x1 + margin); y1 = std::min(g.height - 1, y1 + margin);
    const int w = x1 - x0 + 1, h = y1 - y0 + 1;
    if (w == g.width && h == g.height) return;
    GridInfo out;
    out.width = w; out.height = h; out.resolution = g.resolution;
    out.origin_x = g.origin_x + x0 * g.resolution;
    out.origin_y = g.origin_y + y0 * g.resolution;
    out.data.assign(static_cast<size_t>(w) * h, -1);
    for (int y = 0; y < h; ++y)
        std::copy(g.data.begin() + static_cast<size_t>(y + y0) * g.width + x0,
                  g.data.begin() + static_cast<size_t>(y + y0) * g.width + x0 + w,
                  out.data.begin() + static_cast<size_t>(y) * w);
    g = out;
}

void loadGridConfig(const std::string& cfg_path, GridMapConfig& cfg, GridPostConfig& post) {
    if (cfg_path.empty()) return;
    const YAML::Node root = YAML::LoadFile(cfg_path);
    const YAML::Node mg = root["mapping"];
    const YAML::Node grid = mg ? mg["grid"] : YAML::Node();
    if (!grid) return;
    auto has = [&](const char* k) { return grid[k] && grid[k].IsScalar(); };
    if (has("min_height")) cfg.min_height = grid["min_height"].as<double>();
    if (has("max_height")) cfg.max_height = grid["max_height"].as<double>();
    if (has("occupied_thresh")) cfg.occupied_thresh = grid["occupied_thresh"].as<int>();
    if (has("max_range")) cfg.max_range = grid["max_range"].as<double>();
    if (has("ground_z")) cfg.ground_z = grid["ground_z"].as<double>();
    if (has("ground_method")) cfg.ground_method = grid["ground_method"].as<std::string>();
    if (has("ransac_dist_thr")) cfg.ransac_dist_thr = grid["ransac_dist_thr"].as<double>();
    if (has("ransac_max_iter")) cfg.ransac_max_iter = grid["ransac_max_iter"].as<int>();
    if (has("min_hits")) cfg.min_hits = grid["min_hits"].as<int>();
    if (has("min_misses")) cfg.min_misses = grid["min_misses"].as<int>();
    if (has("occlusion_filter")) cfg.occlusion_filter = grid["occlusion_filter"].as<bool>();
    if (has("dynamic_clear")) cfg.dynamic_clear = grid["dynamic_clear"].as<bool>();
    if (has("mark_radius")) cfg.mark_radius = grid["mark_radius"].as<int>();
    if (has("post_pipeline")) post.pipeline = parsePostPipeline(grid["post_pipeline"].as<std::string>());
    if (has("min_component_cells")) post.min_component_cells = grid["min_component_cells"].as<int>();
    if (has("connectivity")) post.connectivity = grid["connectivity"].as<int>();
    if (has("no_info_is_obstacle")) post.no_info_is_obstacle = grid["no_info_is_obstacle"].as<bool>();
    if (has("close_radius")) post.close_radius = grid["close_radius"].as<int>();
    if (has("open_radius")) post.open_radius = grid["open_radius"].as<int>();
    if (has("fill_max_hole_cells")) post.max_hole_cells = grid["fill_max_hole_cells"].as<int>();
    if (has("unknown_free_max_cells")) post.unknown_free_max_cells = grid["unknown_free_max_cells"].as<int>();
    if (has("dilate_radius")) post.dilate_radius = grid["dilate_radius"].as<int>();
    if (has("skeleton_width")) post.skeleton_width = grid["skeleton_width"].as<int>();
    if (has("line_min_len_m")) post.line_min_len_m = grid["line_min_len_m"].as<double>();
    if (has("axis_snap")) post.axis_snap = grid["axis_snap"].as<bool>();
}
}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "usage: repair_map_grid <map_dir> [resolution] [config.yaml]\n";
        return 1;
    }
    const std::string dir = argv[1];
    const std::string base = dir + "/map";
    double resolution = (argc >= 3) ? std::atof(argv[2]) : 0.05;
    if (resolution <= 0.0) resolution = 0.05;
    const std::string cfg_path = (argc >= 4) ? argv[3] : "";

    std::vector<io::XzMapKeyframe> kfs;
    if (!io::readXzMap(base + ".xzmap", kfs) || kfs.empty()) {
        std::cerr << "[repair_map_grid] cannot read " << base << ".xzmap\n";
        return 2;
    }

    std::vector<Observation> obs;
    obs.reserve(kfs.size());
    long long total_pts = 0;
    for (const auto& kf : kfs) {
        if (kf.points.empty()) continue;
        const Eigen::AngleAxisd rz(kf.pose.yaw, Eigen::Vector3d::UnitZ());
        const Eigen::AngleAxisd ry(kf.pose.pitch, Eigen::Vector3d::UnitY());
        const Eigen::AngleAxisd rx(kf.pose.roll, Eigen::Vector3d::UnitX());
        Eigen::Affine3d T = Eigen::Affine3d::Identity();
        T.translate(Eigen::Vector3d(kf.pose.x, kf.pose.y, kf.pose.z));
        T.rotate(rz * ry * rx);

        Observation ob;
        ob.origin = Eigen::Vector3d(kf.pose.x, kf.pose.y, kf.pose.z);
        ob.cloud.reset(new CloudType());
        ob.cloud->reserve(kf.points.size());
        for (const auto& p : kf.points) {
            if (!std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.z())) continue;
            const Eigen::Vector3d w = T * Eigen::Vector3d(p.x(), p.y(), p.z());
            PointType q;
            q.x = static_cast<float>(w.x());
            q.y = static_cast<float>(w.y());
            q.z = static_cast<float>(w.z());
            ob.cloud->push_back(q);
        }
        total_pts += static_cast<long long>(ob.cloud->size());
        obs.push_back(std::move(ob));
    }
    if (obs.empty()) {
        std::cerr << "[repair_map_grid] no points in xzmap\n";
        return 3;
    }

    // 默认与 default.yaml 的最终图口径一致: 0.15~2.0m 投影, 关闭动态擦除避免静态
    // 障碍被 2D 自由射线清掉, 去噪只删 1~2 格噪点.
    GridMapConfig cfg;
    cfg.resolution = resolution;
    cfg.min_height = 0.15;
    cfg.max_height = 2.0;
    cfg.ground_method = "ransac";
    cfg.max_range = 40.0;
    cfg.min_hits = 1;
    cfg.occlusion_filter = true;
    cfg.dynamic_clear = false;
    cfg.point_spacing = resolution;
    GridPostConfig post;
    post.pipeline = parsePostPipeline("unknown_free,denoise,close");
    post.min_component_cells = 3;
    post.close_radius = 1;
    post.unknown_free_max_cells = 30;
    try {
        loadGridConfig(cfg_path, cfg, post);
    } catch (const std::exception& e) {
        std::cerr << "[repair_map_grid] config parse failed: " << e.what() << "\n";
    }
    cfg.resolution = resolution;
    cfg.point_spacing = resolution;

    GridInfo info;
    RayCastingGridMap gen;
    if (!gen.buildFromObservations(obs, Eigen::Vector3d::Zero(), cfg, info)) {
        std::cerr << "[repair_map_grid] ray casting failed\n";
        return 4;
    }

    post.resolution = info.resolution;
    post.point_spacing = resolution;
    applyGridPostProcess(info, post);
    cropToKnown(info);

    const std::string out_pgm = base + ".repaired.pgm";
    const std::string out_yaml = base + ".repaired.yaml";
    if (!saveGridMapPGM(info, out_pgm, out_yaml, "map")) {
        std::cerr << "[repair_map_grid] save failed\n";
        return 5;
    }
    long long unknown = 0, free = 0, occupied = 0;
    for (int8_t v : info.data) {
        if (v < 0) ++unknown;
        else if (v == 0) ++free;
        else ++occupied;
    }
    std::cout << "[repair_map_grid] kfs=" << obs.size() << " pts=" << total_pts
              << " size=" << info.width << "x" << info.height
              << " free=" << free << " unknown=" << unknown
              << " occupied=" << occupied << "\n"
              << "output: " << out_pgm << " / " << out_yaml << std::endl;
    return 0;
}
