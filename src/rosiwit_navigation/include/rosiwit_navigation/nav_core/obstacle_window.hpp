#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace rosiwit_navigation
{
namespace core
{

// Scratch grid for one local obstacle clustering pass. All external coordinates
// are global cell indices, including scan samples just outside the clipped window.
class ObstacleWindow
{
public:
  ObstacleWindow(int width, int height, int cx, int cy, int half)
  : map_width_(width), x0_(std::max(0, cx - half)), y0_(std::max(0, cy - half)),
    x1_(std::min(width - 1, cx + half)), y1_(std::min(height - 1, cy + half)),
    stride_(std::max(0, x1_ - x0_ + 1)),
    cells_(stride_ * std::max(0, y1_ - y0_ + 1), Empty) {}

  void markScan(int x, int y, int radius)
  {
    // Clip after dilation, otherwise a scan just across the boundary can be lost.
    for (int j = std::max(y0_, y - radius); j <= std::min(y1_, y + radius); ++j) {
      for (int i = std::max(x0_, x - radius); i <= std::min(x1_, x + radius); ++i) {
        cells_[index(i, j)] = Scan;
      }
    }
  }

  // Call only after marking all fresh scan points. Both BFS seeds and neighbors
  // pass through this gate so no obstacle is enqueued twice.
  bool claim(int x, int y, const std::vector<int8_t> & map)
  {
    if (x < x0_ || x > x1_ || y < y0_ || y > y1_) { return false; }
    auto & cell = cells_[index(x, y)];
    if (cell == Visited || (cell != Scan && map[static_cast<size_t>(y) * map_width_ + x] < 100)) {
      return false;
    }
    cell = Visited;
    return true;
  }

private:
  enum State : uint8_t { Empty, Scan, Visited };
  size_t index(int x, int y) const { return (y - y0_) * stride_ + (x - x0_); }
  int map_width_, x0_, y0_, x1_, y1_;
  size_t stride_;
  std::vector<State> cells_;
};

}  // namespace core
}  // namespace rosiwit_navigation
