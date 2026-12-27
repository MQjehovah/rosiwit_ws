#pragma once

#include "rosiwit_navigation/nav_core/costmap_layers.hpp"

#include <cmath>
#include <utility>
#include <vector>

namespace rosiwit_navigation
{
namespace core
{

// Only the full-map static + keepout view is reusable. Call reset on every layout,
// map or policy change. Never put time-dependent sensor layers in this cache.
class PlannerViewCache
{
public:
  void reset(const LayerConfig & cfg, std::vector<int8_t> base)
  {
    cfg_ = cfg;
    base_ = std::move(base);
    valid_ = false;
  }

  // Return true iff the caller needs to rebuild planner and inflated views.
  // Compare exact changed cells, not pose: moving across free space is a hit.
  // Losing TF removes the previous disk and restores the static costs.
  bool refresh(bool have_pose, double cx, double cy, double radius, std::vector<int8_t> & view)
  {
    next_.clear();
    if (have_pose && cfg_.valid() && base_.size() == static_cast<size_t>(cfg_.width) * cfg_.height) {
      const int r = static_cast<int>(std::ceil(radius / cfg_.resolution));
      const int gx = static_cast<int>((cx - cfg_.map_origin_x) / cfg_.resolution);
      const int gy = static_cast<int>((cy - cfg_.map_origin_y) / cfg_.resolution);
      for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          if (dx * dx + dy * dy > r * r) { continue; }
          const int x = gx + dx, y = gy + dy;
          if (x < 0 || y < 0 || x >= static_cast<int>(cfg_.width) ||
              y >= static_cast<int>(cfg_.height)) { continue; }
          const size_t i = static_cast<size_t>(y) * cfg_.width + x;
          if (base_[i] > 0) { next_.push_back(i); }
        }
      }
    }
    if (valid_ && next_ == cleared_) { return false; }
    view = base_;
    for (size_t i : next_) { view[i] = kCostFree; }
    cleared_.swap(next_);
    valid_ = true;
    return true;
  }

private:
  LayerConfig cfg_;
  std::vector<int8_t> base_;
  std::vector<size_t> next_, cleared_;
  bool valid_ = false;
};

}  // namespace core
}  // namespace rosiwit_navigation
