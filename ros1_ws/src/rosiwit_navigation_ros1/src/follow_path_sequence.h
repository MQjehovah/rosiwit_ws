// follow_path_sequence.h — navi_cmd=3 多段路径的纯逻辑 (无 ROS, 可单测)
//
// path.json 的 "path" 是若干段. 厂商节点在一段结束后用 A* 连到下一段起点,
// 再把"连接 + 下一段"作为一条路径继续跟. 这里只放拼接/接头去重这类纯计算.
#ifndef ROSIWIT_NAVIGATION_ROS1__FOLLOW_PATH_SEQUENCE_H_
#define ROSIWIT_NAVIGATION_ROS1__FOLLOW_PATH_SEQUENCE_H_

#include <algorithm>
#include <cmath>
#include <vector>

#include "rosiwit_navigation/nav_core/types.hpp"

namespace rosiwit_navigation
{
namespace movebase
{

/// 段的初始朝向: 前两点切线; 点不足时用点自带 theta.
inline double segmentStartYaw(const std::vector<core::Pose2D> & segment)
{
  if (segment.size() >= 2) {
    const double dx = segment[1].x - segment[0].x;
    const double dy = segment[1].y - segment[0].y;
    if (std::hypot(dx, dy) > 1e-6) { return std::atan2(dy, dx); }
  }
  return segment.empty() ? 0.0 : segment.front().theta;
}

/// 拼接"到下一段起点的连接路径"与"下一段" (保留每点的 velocity_x 方向).
/// 接头处距离 < dedup_dist 的点丢掉, 避免最近点索引在接头来回跳.
inline core::Path composePathConnection(
  const core::Path & route,
  const core::Path & segment,
  double dedup_dist = 0.05)
{
  if (segment.points.empty()) { return route; }
  core::Path out = route;
  const core::Pose2D & s0 = segment.points.front().pose;
  while (!out.points.empty()) {
    const core::Pose2D & q = out.points.back().pose;
    if (std::hypot(q.x - s0.x, q.y - s0.y) < dedup_dist) {
      out.points.pop_back();
    } else {
      break;
    }
  }
  out.points.insert(out.points.end(), segment.points.begin(), segment.points.end());
  return out;
}

/// 多段路径的"整条路径"进度 (app 的 execution_index / execution_percent).
///
/// 以前这两项都是**段内**的: 控制器给的是当前段路径的进度, execution_index 是
/// 控制器在当前段路径上的下标, 每换一段就从 0 重新开始. app 看到的是"每段
/// 各自 0->100%". 这里把各路段的**原始点**串成一条整路径:
///   * global_index = 本段之前的点数 + 段内下标
///   * percent      = (本段之前的弧长 + 段内弧长) / 整条路径弧长
/// 段内下标只向前搜索 (折返/相邻行不会把下标吸到后面); 车离开原始路径太远
/// (段间连接 / 绕行) 时下标原地保持, 不往前猜.
class WholePathProgress
{
public:
  void setSegments(const std::vector<std::vector<core::Pose2D>> & segments)
  {
    segments_ = segments;
    index_offset_.assign(segments_.size(), 0);
    len_offset_.assign(segments_.size(), 0.0);
    total_len_ = 0.0;
    total_points_ = 0;
    const auto segLen = [](const std::vector<core::Pose2D> & s) {
      double acc = 0.0;
      for (size_t i = 1; i < s.size(); ++i) {
        acc += std::hypot(s[i].x - s[i - 1].x, s[i].y - s[i - 1].y);
      }
      return acc;
    };
    for (size_t i = 0; i < segments_.size(); ++i) {
      index_offset_[i] = total_points_;
      len_offset_[i] = total_len_;
      total_points_ += segments_[i].size();
      total_len_ += segLen(segments_[i]);
    }
    cur_segment_ = 0;
    local_index_ = 0;
    local_s_ = 0.0;
    global_index_ = segments_.empty() ? 0 : index_offset_[0];
    percent_ = 0.0;
  }

  void clear() { setSegments({}); }

  /// 切换当前段 (beginFollowPath / startNextFollowSegment 时调用).
  /// local_start: 段内起始下标 (goal 的 path_index 切片语义).
  void beginSegment(size_t index, size_t local_start = 0)
  {
    if (segments_.empty()) { return; }
    cur_segment_ = std::min(index, segments_.size() - 1);
    const auto & seg = segments_[cur_segment_];
    local_index_ = seg.empty() ? 0 : std::min(local_start, seg.size() - 1);
    local_s_ = arcTo(cur_segment_, local_index_);
    global_index_ = index_offset_[cur_segment_] + local_index_;
    percent_ = total_len_ > 1e-6 ? (len_offset_[cur_segment_] + local_s_) / total_len_ : 0.0;
    percent_ = std::min(1.0, std::max(0.0, percent_));
  }

  bool active() const { return !segments_.empty() && total_len_ > 1e-6; }
  size_t segment() const { return cur_segment_; }
  size_t localIndex() const { return local_index_; }
  size_t globalIndex() const { return global_index_; }
  double percent() const { return percent_; }
  double totalLength() const { return total_len_; }

  /// 按车位姿推进. max_search_dist: 每次只向前搜这么多弧长; on_path_dist:
  /// 离原始路径超过它认为"不在路径上"(连接段/绕行), 下标保持.
  void update(const core::Pose2D & robot, double max_search_dist = 3.0,
              double on_path_dist = 0.8, double wide_search_dist = 40.0)
  {
    if (!active()) { return; }
    const auto & seg = segments_[cur_segment_];
    const size_t n = seg.size();
    if (n < 2) { return; }
    if (local_index_ >= n - 1) {
      // 已经到最后一点: 只更新百分比 (含亚点插值)
      local_s_ = std::max(local_s_, arcTo(cur_segment_, n - 1));
      updateGlobal();
      return;
    }
    const auto dist2 = [&](size_t i) {
      const double dx = seg[i].x - robot.x;
      const double dy = seg[i].y - robot.y;
      return std::hypot(dx, dy);
    };
    size_t best = local_index_;
    double best_d = dist2(best);
    double acc = 0.0;
    for (size_t i = local_index_; i + 1 < n; ++i) {
      acc += std::hypot(seg[i + 1].x - seg[i].x, seg[i + 1].y - seg[i].y);
      if (acc > max_search_dist) { break; }
      const double d = dist2(i + 1);
      if (d < best_d) { best_d = d; best = i + 1; }
    }
    if (best_d > on_path_dist) {
      // 绕行/连接段走得比较远: 放宽搜索 (整段剩余), 只在明显更近时才接受,
      // 防止相邻行/回折段把下标"吸"过去.
      double acc2 = 0.0;
      for (size_t i = best + 1; i < n; ++i) {
        acc2 += std::hypot(seg[i].x - seg[i - 1].x, seg[i].y - seg[i - 1].y);
        if (acc2 > wide_search_dist) { break; }
        const double d = dist2(i);
        if (d < best_d - 0.15) { best_d = d; best = i; }
        if (best_d <= on_path_dist * 0.5) { break; }
      }
      if (best_d > on_path_dist) {
        // 不在原始路径上 (段间连接/大绕行): 保持下标, 只刷新显示
        updateGlobal();
        return;
      }
    }
    // 亚点插值: 在 [best, best+1) 上投影; 只允许向前 (单调).
    double s = arcTo(cur_segment_, best);
    if (best + 1 < n) {
      const double ex = seg[best + 1].x - seg[best].x;
      const double ey = seg[best + 1].y - seg[best].y;
      const double l2 = ex * ex + ey * ey;
      if (l2 > 1e-12) {
        double t = ((robot.x - seg[best].x) * ex + (robot.y - seg[best].y) * ey) / l2;
        t = std::min(1.0, std::max(0.0, t));
        s += t * std::sqrt(l2);
      }
    }
    local_index_ = best;
    local_s_ = std::max(local_s_, s);
    updateGlobal();
  }

private:
  double arcTo(size_t seg, size_t index) const
  {
    if (seg >= segments_.size()) { return 0.0; }
    const auto & s = segments_[seg];
    const size_t last = std::min(index, s.empty() ? 0 : s.size() - 1);
    double acc = 0.0;
    for (size_t i = 0; i < last; ++i) {
      acc += std::hypot(s[i + 1].x - s[i].x, s[i + 1].y - s[i].y);
    }
    return acc;
  }

  void updateGlobal()
  {
    global_index_ = index_offset_[cur_segment_] + local_index_;
    if (total_len_ > 1e-6) {
      percent_ = (len_offset_[cur_segment_] + local_s_) / total_len_;
    } else {
      percent_ = 0.0;
    }
    percent_ = std::min(1.0, std::max(0.0, percent_));
  }

  std::vector<std::vector<core::Pose2D>> segments_;
  std::vector<size_t> index_offset_;
  std::vector<double> len_offset_;
  size_t total_points_ = 0;
  double total_len_ = 0.0;
  size_t cur_segment_ = 0;
  size_t local_index_ = 0;
  double local_s_ = 0.0;
  size_t global_index_ = 0;
  double percent_ = 0.0;
};

}  // namespace movebase
}  // namespace rosiwit_navigation

#endif  // ROSIWIT_NAVIGATION_ROS1__FOLLOW_PATH_SEQUENCE_H_
