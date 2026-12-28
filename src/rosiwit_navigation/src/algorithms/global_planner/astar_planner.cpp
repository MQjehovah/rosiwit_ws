#include "rosiwit_navigation/nav_core/logger.hpp"
// ============================================================
// Diffbot Navigation - A* 规划器实现
// ============================================================

#include "astar_planner.hpp"
#include "path_smoother.hpp"
#include "rosiwit_navigation/nav_core/costmap_layer.hpp"
#include "rosiwit_navigation/nav_core/exceptions.hpp"

#include <algorithm>
#include <cmath>
#include <thread>

namespace rosiwit_navigation
{
namespace planners
{

AStarPlanner::AStarPlanner()
    : planner_name_("astar")
    , logger_(core::Logger("astar_planner"))
    , planning_active_(false)
    , nx_(0), ny_(0)
    , max_iterations_(AStarConstants::kDefaultMaxIterations)
    , planning_timeout_seconds_(AStarConstants::kDefaultTimeoutSeconds)
    , iterations_(0)
    , use_weighted_heuristic_(false)
{
    // 超时和迭代次数使用 AStarConstants 默认值，
    // 可通过 configure(Config) 或 ROS2 参数在运行时调整
}

AStarPlanner::~AStarPlanner()
{
}

bool AStarPlanner::initialize(const core::PlannerConfig& config)
{
    config_ = config;
    planner_name_ = config.name.empty() ? "astar" : config.name;
    // 这里必须把 ROS 层传入的迭代/超时限制落到搜索实际使用的成员;
    // 之前只保存 config_, plan() 一直使用默认 50000, 参数完全无效.
    if (config.max_iterations > 0) {
        max_iterations_ = config.max_iterations;
    }
    if (config.timeout > 0.0) {
        planning_timeout_seconds_ = config.timeout;
    }
    if (config.heuristic_weight > 0.0) {
        heuristic_weight_ = config.heuristic_weight;
    }
    simple_config_.max_iterations = max_iterations_;
    simple_config_.timeout_seconds = planning_timeout_seconds_;
    LOG_INFO(logger_, "A* planner initialized");
    return true;
}

void AStarPlanner::setCostmap(const core::Costmap& costmap)
{
    if (!costmap.grid) {
        costmap_.reset();
        LOG_ERROR(logger_, "Invalid costmap provided");
        return;
    }

    const auto& info = costmap.grid->info;
    const uint64_t cells = static_cast<uint64_t>(info.width) * info.height;
    if (!std::isfinite(info.resolution) || info.resolution <= 0.0 ||
        !std::isfinite(info.origin.position.x) || !std::isfinite(info.origin.position.y) ||
        cells == 0 || cells > std::numeric_limits<int>::max() ||
        (costmap.data.size() != cells && costmap.grid->data.size() != cells)) {
        LOG_ERROR(logger_, "Invalid A* costmap dimensions or data");
        costmap_.reset();
        return;
    }
    // Compare against the owned, pre-inflation bytes, not a possibly
    // mutated shared grid. Always adopt the current origin and smoothing grid.
    const auto& raw = costmap.data.size() == cells ? costmap.data : costmap.grid->data;
    const bool reuse = inflation_valid_ && costmap_ && nx_ == info.width && ny_ == info.height &&
                       costmap_->resolution == costmap.resolution && costmap_->data == raw;
    costmap_ = std::make_shared<core::Costmap>(costmap);
    if (costmap_->data.size() != cells) costmap_->data = raw;
    nx_ = info.width;
    ny_ = info.height;
    if (!reuse) refreshInflation();

    // 大网格（>100K 节点）启用加权启发式加速收敛
    use_weighted_heuristic_ = (nx_ * ny_ > 100000);

    LOG_INFO(logger_, "Costmap set: %dx%d, weighted_heuristic=%s",
        nx_, ny_, use_weighted_heuristic_ ? "true" : "false");
}

void AStarPlanner::setInflationRadius(double radius_meters)
{
    if (radius_meters != inflation_radius_) inflation_valid_ = false;
    inflation_radius_ = radius_meters;
}

void AStarPlanner::refreshInflation()
{
    inflation_valid_ = false;
    if (!costmap_) return;
    costmap_data_ = costmap_->data;
    if (inflation_radius_ > 0.0) inflateCostmap();
    inflation_valid_ = true;
}

void AStarPlanner::inflateCostmap()
{

    double res = costmap_->resolution;
    if (res <= 0.0) res = 0.05;

    int radius_cells = static_cast<int>(std::ceil(inflation_radius_ / res));
    if (radius_cells < 1) return;

    // 安全缓冲区：障碍物往外 safety_cells 格标为 lethal（强制绕行）
    // 原 0.15m 太小，路径会贴着障碍物走；加大到 0.5m 让路径明显偏离障碍物
    int safety_cells = std::max(0, static_cast<int>(std::ceil(robot_radius_ / res)));

    // BFS: 从所有障碍物格子出发计算距离
    std::vector<float> dist(nx_ * ny_, std::numeric_limits<float>::max());
    std::queue<std::pair<int, int>> q;

    for (unsigned int y = 0; y < ny_; ++y) {
        for (unsigned int x = 0; x < nx_; ++x) {
            // 只从真实占据格膨胀. unknown(-1) 只阻断搜索, 不作为膨胀源,
            // 否则紧邻未知区域的前沿目标会被膨胀成不可达.
            if (costmap_data_[y * nx_ + x] >= core::kCostLethal) {
                dist[y * nx_ + x] = 0.0f;
                q.push({x, y});
            }
        }
    }

    const int dx[4] = {-1, 0, 1, 0};
    const int dy[4] = {0, -1, 0, 1};

    while (!q.empty()) {
        auto [cx, cy] = q.front(); q.pop();
        float cd = dist[cy * nx_ + cx];
        float nd = cd + 1.0f;

        if (nd > radius_cells) continue;

        for (int i = 0; i < 4; ++i) {
            int nx = cx + dx[i];
            int ny = cy + dy[i];
            if (nx >= 0 && nx < static_cast<int>(nx_) &&
                ny >= 0 && ny < static_cast<int>(ny_)) {
                size_t idx = static_cast<size_t>(ny) * nx_ + static_cast<size_t>(nx);
                if (nd < dist[idx]) {
                    dist[idx] = nd;
                    q.push({nx, ny});
                }
            }
        }
    }

    // 根据距离设置膨胀代价
    const int8_t lethal = AStarConstants::kObstacleThreshold;
    const float inv_radius = 1.0f / std::max(1, radius_cells - safety_cells);

    for (size_t i = 0; i < nx_ * ny_; ++i) {
        if (costmap_data_[i] < 0 || costmap_data_[i] >= lethal) continue;

        float d = dist[i];
        if (d <= safety_cells) {
            // 安全缓冲区不能写成 lethal(100): 机器人在窄走廊/墙边起步时
            // 自身就落在安全区内, 会被误判成 Start in obstacle.
            // 保持高代价(99)让 A* 可以离开, 真实墙仍是 100.
            costmap_data_[i] = std::max(costmap_data_[i],
                static_cast<int8_t>(lethal - 1));
        } else if (d <= radius_cells) {
            // 膨胀区 → 梯度代价（靠近障碍物越高）
            float ratio = 1.0f - (d - safety_cells) * inv_radius;
            costmap_data_[i] = std::max(costmap_data_[i],
                static_cast<int8_t>(ratio * (lethal - 1)));
        }
    }

    LOG_INFO(logger_,
        "Costmap inflated: radius=%.2fm (%d cells), safety=%d cells (robot=%.2fm)",
        inflation_radius_, radius_cells, safety_cells, robot_radius_);
}

core::Result<core::Path> AStarPlanner::plan(
    const core::Pose2D& start, const core::Pose2D& goal)
{
    if (!costmap_) {
        return core::Result<core::Path>::error(
            core::ErrorCode::NOT_INITIALIZED, "Costmap not set");
    }

    if (!inflation_valid_) refreshInflation();
    clearSearchData();
    planning_active_ = true;
    iterations_ = 0;
    planning_start_time_ = std::chrono::steady_clock::now();

    // 确保 costmap 已设置
    if (!costmap_ || !costmap_->grid) {
        planning_active_ = false;
        LOG_ERROR(logger_, "Costmap not initialized");
        return core::Result<core::Path>::error(
            core::ErrorCode::PLANNING_FAILED, "Costmap not initialized");
    }

    float resolution = costmap_->grid->info.resolution;
    float origin_x = costmap_->grid->info.origin.position.x;
    float origin_y = costmap_->grid->info.origin.position.y;

    int start_x = static_cast<int>(std::floor((start.x - origin_x) / resolution));
    int start_y = static_cast<int>(std::floor((start.y - origin_y) / resolution));
    int goal_x = static_cast<int>(std::floor((goal.x - origin_x) / resolution));
    int goal_y = static_cast<int>(std::floor((goal.y - origin_y) / resolution));

    // 检查边界
    if (!isValid(start_x, start_y) || !isValid(goal_x, goal_y)) {
        planning_active_ = false;
        return core::Result<core::Path>::error(
            core::ErrorCode::START_IN_OBSTACLE, "Start or goal invalid");
    }

    // 起点在硬障碍内时直接失败. 行业实现(Nav2 NavFn/global_planner)通常
    // 不在全局规划器里把障碍格改成自由格; 那会让路径从被挖掉的墙里穿出.
    // 起步位置若因定位/膨胀落入致命区, 应由恢复行为或局部 footprint 清除处理,
    // 而不是污染全局 costmap.
    if (isObstacle(start_x, start_y)) {
        planning_active_ = false;
        LOG_ERROR(logger_,
            "Start in obstacle: start=(%d,%d) cost=%d world=(%.2f,%.2f)",
            start_x, start_y, static_cast<int>(getCost(start_x, start_y)),
            start.x, start.y);
        return core::Result<core::Path>::error(
            core::ErrorCode::START_IN_OBSTACLE, "Start in obstacle");
    }
    if (isObstacle(goal_x, goal_y)) {
        // 目标点在障碍里: 先按 nav2_navfn_planner 的 tolerance 语义, 在
        // goal_tolerance 半径内找最近的 free 格; 找不到才失败.
        int sx2 = goal_x;
        int sy2 = goal_y;
        if (!snapGoalToFree(goal_x, goal_y, sx2, sy2)) {
            planning_active_ = false;
            LOG_ERROR(logger_,
                "Goal in obstacle: goal=(%d,%d) cost=%d world=(%.2f,%.2f), no free cell within %.2fm",
                goal_x, goal_y, static_cast<int>(getCost(goal_x, goal_y)),
                goal.x, goal.y, config_.goal_tolerance);
            return core::Result<core::Path>::error(
                core::ErrorCode::GOAL_IN_OBSTACLE, "Goal in obstacle");
        }
        LOG_WARN(logger_,
            "Goal in obstacle: goal=(%d,%d) cost=%d; snapped to (%d,%d) dist=%.2fm",
            goal_x, goal_y, static_cast<int>(getCost(goal_x, goal_y)),
            sx2, sy2,
            std::hypot(static_cast<double>(sx2 - goal_x),
                       static_cast<double>(sy2 - goal_y)) * resolution);
        goal_x = sx2;
        goal_y = sy2;
    }

    // 起点=终点时直接返回
    if (start_x == goal_x && start_y == goal_y) {
        planning_active_ = false;
        core::Path path;
        core::PathPoint pt;
        pt.pose = start;
        pt.velocity_x = 1.0;   // 前进 (0 = 旋转段标记, 见 trajectory_parameterizer)
        path.points.push_back(pt);
        return core::Result<core::Path>::ok(path);
    }

    // 初始化起点
    const int start_cell = start_y * nx_ + start_x;
    records_.push_back({start_cell, -1, 0.0});
    slots_[start_cell] = 1;
    AStarNode start_node;
    start_node.x = start_x;
    start_node.y = start_y;
    start_node.g_cost = 0;
    start_node.h_cost = heuristic(start_x, start_y, goal_x, goal_y);
    start_node.f_cost = start_node.g_cost + start_node.h_cost;
    start_node.parent_x = -1;
    start_node.parent_y = -1;

    open_list_.push(start_node);

    // A*搜索（带迭代限制和超时保护）
    while (!open_list_.empty() && planning_active_) {
        // 检查迭代次数限制
        if (++iterations_ > max_iterations_) {
            planning_active_ = false;
            LOG_WARN(logger_, "A* exceeded max iterations (%d)", max_iterations_);
            return core::Result<core::Path>::error(
                core::ErrorCode::TIMEOUT, "Planning iteration limit exceeded");
        }

        // 检查超时
        auto elapsed = std::chrono::steady_clock::now() - planning_start_time_;
        if (std::chrono::duration<double>(elapsed).count() > planning_timeout_seconds_) {
            planning_active_ = false;
            LOG_WARN(logger_, "A* planning timeout (%.2fs)", planning_timeout_seconds_);
            return core::Result<core::Path>::error(
                core::ErrorCode::TIMEOUT, "Planning timeout exceeded");
        }

        AStarNode current = open_list_.top();
        open_list_.pop();

        // 标准 A*: 弹出时才关闭节点. 之前"入队即关闭"会让先入队的高代价
        // 节点永远无法被更优路径更新, 结果就是贴着障碍物内侧走.
        const int current_idx = current.y * nx_ + current.x;
        const int slot = slots_[current_idx];
        if (slot <= 0) continue;
        const int current_record = slot - 1;
        if (current.g_cost > records_[current_record].cost + 1e-9) continue;
        slots_[current_idx] = -1;

        // 到达目标
        if (current.x == goal_x && current.y == goal_y) {
            core::Path path;
            reconstructPath(current_record, path);
            // 平滑属于规划算法层；A* 的栅格折线在这里处理一次,
            // ROS 接口层不再重复修改路径.
            if (path.points.size() >= 3 && costmap_) {
                path = smoothPath(path, costmap_->grid, SmootherConfig());
            }
            planning_active_ = false;
            return core::Result<core::Path>::ok(path);
        }

        // 扩展8个方向邻居
        const int dx[] = {-1, 0, 1, 0, -1, 1, -1, 1};
        const int dy[] = {0, -1, 0, 1, -1, -1, 1, 1};

        for (int i = 0; i < 8; ++i) {
            int nx = current.x + dx[i];
            int ny = current.y + dy[i];

            if (!isValid(nx, ny) || slots_[ny * nx_ + nx] < 0 || isObstacle(nx, ny)) {
                continue;
            }

            // 斜向移动不能从两个障碍物的夹角里切过去, 否则 RViz 中
            // 两点连线会穿过紫色格. 要求两个正交邻格都可行.
            if (i >= 4 &&
                (isObstacle(current.x + dx[i], current.y) ||
                 isObstacle(current.x, current.y + dy[i]))) {
                continue;
            }

            // 计算代价
            double move_cost = (i < 4) ? AStarConstants::kStraightCost : AStarConstants::kDiagonalCost;
            // 注意: getCost/kMaxCost 都是整型, 先转 double, 否则 1..99 的
            // 蓝色代价会因整数除法全部变成 0, A* 实际完全不看膨胀代价.
            double cost_factor = 1.0 +
                static_cast<double>(getCost(nx, ny)) /
                static_cast<double>(AStarConstants::kMaxCost) *
                AStarConstants::kCostFactorScale;

            const int cell = ny * nx_ + nx;
            int& next = slots_[cell];
            const double new_g_cost = current.g_cost + move_cost * cost_factor;
            if (next == 0 || new_g_cost < records_[next - 1].cost) {
                if (next == 0) {
                    records_.push_back({cell, current_record, new_g_cost});
                    next = static_cast<int>(records_.size());
                } else {
                    records_[next - 1] = {cell, current_record, new_g_cost};
                }
                AStarNode neighbor;
                neighbor.x = nx;
                neighbor.y = ny;
                neighbor.g_cost = new_g_cost;
                neighbor.h_cost = heuristic(nx, ny, goal_x, goal_y);
                neighbor.f_cost = neighbor.g_cost + heuristic_weight_ * neighbor.h_cost;
                neighbor.parent_x = current.x;
                neighbor.parent_y = current.y;

                open_list_.push(neighbor);
            }
        }
    }

    planning_active_ = false;
    return core::Result<core::Path>::error(
        core::ErrorCode::NO_VALID_PATH, "No valid path found");
}

void AStarPlanner::planAsync(
    const core::Pose2D& start, const core::Pose2D& goal,
    std::function<void(const core::Result<core::Path>&)> callback)
{
    std::thread([this, start, goal, callback]() {
        auto result = plan(start, goal);
        callback(result);
    }).detach();
}

void AStarPlanner::cancel()
{
    planning_active_ = false;
}

bool AStarPlanner::isPlanning() const
{
    return planning_active_;
}

std::string AStarPlanner::getName() const
{
    return planner_name_;
}

std::string AStarPlanner::getVersion() const
{
    return "1.0.0";
}

void AStarPlanner::reset()
{
    planning_active_ = false;
    clearSearchData();
}

double AStarPlanner::heuristic(int x1, int y1, int x2, int y2) const
{
    int dx = std::abs(x2 - x1);
    int dy = std::abs(y2 - y1);
    double h;

    if (simple_config_.use_diagonal_moves) {
        // 八分距离（无 sqrt，适合网格搜索）
        double diag = static_cast<double>(std::min(dx, dy));
        double straight = static_cast<double>(std::max(dx, dy) - std::min(dx, dy));
        h = diag * AStarConstants::kDiagonalCost + straight * AStarConstants::kStraightCost;
    } else {
        // 曼哈顿距离（无 sqrt）
        h = static_cast<double>(dx + dy);
    }

    // 大网格加权启发式：使用可配置权重加速搜索
    if (use_weighted_heuristic_) {
        h *= simple_config_.heuristic_weight;
    }
    return h;
}

bool AStarPlanner::isValid(int x, int y) const
{
    return x >= 0 && x < static_cast<int>(nx_) &&
           y >= 0 && y < static_cast<int>(ny_);
}

bool AStarPlanner::isObstacle(int x, int y) const
{
    const int8_t c = getCost(x, y);
    return c < 0 || c >= AStarConstants::kObstacleThreshold;
}

int8_t AStarPlanner::getCost(int x, int y) const
{
    if (!isValid(x, y)) {
        return -1;   // 界外 = 不可通行
    }
    return costmap_data_[y * nx_ + x];
}

bool AStarPlanner::snapGoalToFree(int gx, int gy, int& ox, int& oy) const
{
    const double tol = std::max(0.0, config_.goal_tolerance);
    if (tol <= 0.0 || !costmap_ || !costmap_->grid) return false;
    double res = costmap_->grid->info.resolution;
    if (res <= 0.0) res = 0.05;
    const int r = std::max(1, static_cast<int>(std::ceil(tol / res)));
    const int r2 = r * r;
    double best_d2 = 1e9;
    int best_cost = 1000;
    bool found = false;
    for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
            const int d2 = dx * dx + dy * dy;
            if (d2 > r2) continue;
            const int x = gx + dx;
            const int y = gy + dy;
            if (!isValid(x, y) || isObstacle(x, y)) continue;
            const int c = static_cast<int>(getCost(x, y));
            // 最近优先; 同距离时优先代价更低 (free 优先于 99 膨胀带) 的格
            if (d2 < best_d2 || (d2 == best_d2 && c < best_cost)) {
                best_d2 = d2;
                best_cost = c;
                ox = x;
                oy = y;
                found = true;
            }
        }
    }
    return found;
}

void AStarPlanner::reconstructPath(int goal_record, core::Path& path)
{
    float resolution = costmap_->grid->info.resolution;
    float origin_x = costmap_->grid->info.origin.position.x;
    float origin_y = costmap_->grid->info.origin.position.y;

    path.points.clear();
    for (int i = goal_record; i >= 0; i = records_[i].parent) {
        const int x = records_[i].cell % nx_;
        const int y = records_[i].cell / nx_;
        float world_x = origin_x + x * resolution;
        float world_y = origin_y + y * resolution;
        core::Pose2D pose(world_x, world_y, 0.0);
        core::PathPoint pp(pose);
        // A* 只有前进: 必须标 +1. 否则 trajectory_parameterizer 把
        // |velocity_x|<0.1 当成旋转段, 整条轨迹速度全 0 (rpp 爬行/不动).
        pp.velocity_x = 1.0;
        path.points.push_back(pp);
    }
    std::reverse(path.points.begin(), path.points.end());
}

void AStarPlanner::clearSearchData()
{
    open_list_ = std::priority_queue<AStarNode>();
    const size_t cells = static_cast<size_t>(nx_) * ny_;
    if (slots_.size() != cells) {
        slots_.assign(cells, 0);
    } else if (records_.size() > cells / 8) {
        std::fill(slots_.begin(), slots_.end(), 0);
    } else {
        // Includes queued cells left behind by success, timeout or cancellation.
        for (const auto& record : records_) slots_[record.cell] = 0;
    }
    records_.clear();
}

void AStarPlanner::configure(const Config& config)
{
    Config temp = config;
    // 栅格分辨率安全下限
    if (temp.grid_resolution <= 0.0) {
        temp.grid_resolution = AStarConstants::kDefaultGridResolution;
        LOG_WARN(logger_,
            "grid_resolution=%.6f 非法，重置为默认值 %.3f",
            config.grid_resolution, temp.grid_resolution);
    }

    // 同步运行时可调整参数
    max_iterations_ = temp.max_iterations;
    planning_timeout_seconds_ = temp.timeout_seconds;

    // 栅格分辨率变更时触发重新初始化
    if (std::abs(temp.grid_resolution - simple_config_.grid_resolution) > 1e-9) {
        LOG_INFO(logger_,
            "Grid resolution changed: %.4f → %.4f, reinitializing",
            simple_config_.grid_resolution, temp.grid_resolution);
        nx_ = 0;
        ny_ = 0;
        slots_.clear();
        records_.clear();
        costmap_.reset();
        costmap_data_.clear();
    }

    simple_config_ = temp;
}

AStarResult AStarPlanner::plan(
    const std::shared_ptr<OccupancyGrid>& grid,
    const PathPoint& start,
    const PathPoint& goal)
{
    AStarResult result;
    result.success = false;

    // 边界检查：网格为空
    if (!grid || grid->data.empty()) {
        LOG_ERROR(logger_, "A* plan(): null or empty occupancy grid");
        return result;
    }

    const unsigned int nx = grid->info.width;
    const unsigned int ny = grid->info.height;
    const double resolution = grid->info.resolution;
    const double origin_x = grid->info.origin.x;
    const double origin_y = grid->info.origin.y;

    // 世界坐标转网格坐标
    auto worldToGrid = [&](double wx, double wy) -> std::pair<int, int> {
        int gx = static_cast<int>((wx - origin_x) / resolution);
        int gy = static_cast<int>((wy - origin_y) / resolution);
        return {gx, gy};
    };

    auto grid_start = worldToGrid(start.x, start.y);
    int sx = grid_start.first;
    int sy = grid_start.second;
    auto grid_goal = worldToGrid(goal.x, goal.y);
    int gx = grid_goal.first;
    int gy = grid_goal.second;

    // 边界检查：起点/终点越界
    if (sx < 0 || sx >= static_cast<int>(nx) || sy < 0 || sy >= static_cast<int>(ny)) {
        LOG_WARN(logger_,
            "A* plan(): start (%d, %d) out of bounds [0-%u, 0-%u]", sx, sy, nx, ny);
        return result;
    }
    if (gx < 0 || gx >= static_cast<int>(nx) || gy < 0 || gy >= static_cast<int>(ny)) {
        LOG_WARN(logger_,
            "A* plan(): goal (%d, %d) out of bounds [0-%u, 0-%u]", gx, gy, nx, ny);
        return result;
    }

    // 起点 = 终点 → 返回单点路径
    if (sx == gx && sy == gy) {
        result.success = true;
        result.iterations = 0;
        result.elapsed_ms = 0.0;
        PathPoint p;
        p.x = start.x;
        p.y = start.y;
        p.theta = 0.0;
        result.path = {p};
        return result;
    }

    // 障碍物检测：起点或终点在障碍物上
    const int obstacle_threshold = simple_config_.obstacle_cost_threshold;
    auto isObstacleGrid = [&](int x, int y) -> bool {
        if (x < 0 || x >= static_cast<int>(nx) || y < 0 || y >= static_cast<int>(ny)) return true;
        return grid->data[y * nx + x] >= obstacle_threshold;
    };

    if (isObstacleGrid(sx, sy)) {
        LOG_WARN(logger_, "A* plan(): start (%d, %d) is on obstacle", sx, sy);
        return result;
    }
    if (isObstacleGrid(gx, gy)) {
        LOG_WARN(logger_, "A* plan(): goal (%d, %d) is on obstacle", gx, gy);
        return result;
    }

    // ===================================================================
    // A* 核心搜索
    // ===================================================================
    const int max_iter = simple_config_.max_iterations;
    const double timeout = simple_config_.timeout_seconds;
    const double h_weight = simple_config_.heuristic_weight;
    const bool use_diag = simple_config_.use_diagonal_moves;

    auto start_time = std::chrono::steady_clock::now();

    // 预分配节点数组（用 vector 代替 unordered_map 提升性能）
    struct SearchNode {
        double g = std::numeric_limits<double>::infinity();
        double f = std::numeric_limits<double>::infinity();
        int parent_x = -1;
        int parent_y = -1;
        bool closed = false;
    };

    std::vector<SearchNode> search_nodes(nx * ny);

    auto heuristic = [&](int x, int y) -> double {
        int dx = std::abs(x - gx);
        int dy = std::abs(y - gy);
        if (use_diag) {
            if (dx > dy) return h_weight * (AStarConstants::kDiagonalCost * dy + (dx - dy));
            else return h_weight * (AStarConstants::kDiagonalCost * dx + (dy - dx));
        } else {
            return h_weight * (dx + dy);
        }
    };

    // 使用索引对优先队列（小顶堆，按 f 值排序）
    struct OpenNode {
        int x, y;
        double f;
        bool operator>(const OpenNode& other) const { return f > other.f; }
    };
    std::priority_queue<OpenNode, std::vector<OpenNode>, std::greater<OpenNode>> open_set;

    // 初始化起点
    search_nodes[sy * nx + sx].g = 0.0;
    search_nodes[sy * nx + sx].f = heuristic(sx, sy);
    open_set.push({sx, sy, search_nodes[sy * nx + sx].f});

    int iter = 0;
    bool found = false;

    // 移动方向：8邻域
    const int dx_diag[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    const int dy_diag[8] = {0, 1, 1, 1, 0, -1, -1, -1};
    const double cost_diag[8] = {1.0, 1.414, 1.0, 1.414, 1.0, 1.414, 1.0, 1.414};
    const int dir_count = use_diag ? 8 : 4;

    while (!open_set.empty() && iter < max_iter) {
        // 超时检查（每 1000 次迭代检查一次）
        if (iter % 1000 == 0) {
            auto now = std::chrono::steady_clock::now();
            double elapsed = std::chrono::duration<double, std::milli>(now - start_time).count();
            if (elapsed > timeout * 1000.0) {
                LOG_WARN(logger_, "A* timeout after %d iterations (%.1f ms)", iter, elapsed);
                break;
            }
        }

        OpenNode current = open_set.top();
        open_set.pop();

        SearchNode& cur_node = search_nodes[current.y * nx + current.x];
        if (cur_node.closed) continue;
        cur_node.closed = true;

        if (current.x == gx && current.y == gy) {
            found = true;
            break;
        }

        for (int d = 0; d < dir_count; ++d) {
            int nx2 = current.x + dx_diag[d];
            int ny2 = current.y + dy_diag[d];

            if (nx2 < 0 || nx2 >= static_cast<int>(nx) ||
                ny2 < 0 || ny2 >= static_cast<int>(ny)) continue;

            if (isObstacleGrid(nx2, ny2)) continue;

            // 对角线移动需要检查相邻格无障碍
            if (d % 2 == 1) {
                if (isObstacleGrid(current.x + dx_diag[d], current.y) ||
                    isObstacleGrid(current.x, current.y + dy_diag[d])) {
                    continue;
                }
            }

            double new_g = cur_node.g + cost_diag[d] * resolution;
            SearchNode& neighbor = search_nodes[ny2 * nx + nx2];

            if (new_g < neighbor.g) {
                neighbor.g = new_g;
                neighbor.f = new_g + heuristic(nx2, ny2);
                neighbor.parent_x = current.x;
                neighbor.parent_y = current.y;
                open_set.push({nx2, ny2, neighbor.f});
            }
        }
        ++iter;
    }

    // ===================================================================
    // 构建返回结果
    // ===================================================================
    result.iterations = iter;

    auto end_time = std::chrono::steady_clock::now();
    result.elapsed_ms = std::chrono::duration<double, std::milli>(end_time - start_time).count();

    if (!found) {
        LOG_INFO(logger_,
            "A* plan(): no path found after %d iterations (%.1f ms)", iter, result.elapsed_ms);
        return result;
    }

    // 回溯路径
    std::vector<std::pair<int, int>> grid_path;
    int cx = gx, cy = gy;
    while (cx != sx || cy != sy) {
        grid_path.push_back({cx, cy});
        SearchNode& node = search_nodes[cy * nx + cx];
        int px = node.parent_x;
        int py = node.parent_y;
        if (px < 0 || py < 0) break;
        cx = px;
        cy = py;
    }
    grid_path.push_back({sx, sy});

    // 反转（起点→终点）并转为世界坐标
    for (auto it = grid_path.rbegin(); it != grid_path.rend(); ++it) {
        PathPoint p;
        p.x = origin_x + it->first * resolution + resolution * 0.5;
        p.y = origin_y + it->second * resolution + resolution * 0.5;
        p.theta = 0.0;
        result.path.push_back(p);
    }

    result.success = true;
    LOG_INFO(logger_,
        "A* plan(): found path length=%zu after %d iterations (%.1f ms)",
        result.path.size(), iter, result.elapsed_ms);

    return result;
}

}  // namespace planners
}  // namespace rosiwit_navigation
