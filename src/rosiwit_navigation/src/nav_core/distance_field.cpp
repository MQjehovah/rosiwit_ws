// src/nav_core/distance_field.cpp
#include "rosiwit_navigation/nav_core/distance_field.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rosiwit_navigation
{
namespace core
{

std::vector<float> euclideanDistanceCells(
    const std::vector<uint8_t> & lethal, unsigned int width, unsigned int height)
{
  const size_t n = static_cast<size_t>(width) * height;
  if (!n || lethal.size() != n) { return std::vector<float>(n, 0.0f); }
  if (std::none_of(lethal.begin(), lethal.end(), [](uint8_t c) { return c != 0; })) {
    return std::vector<float>(n, 1e6f);
  }

  // Binary sources: two contiguous sweeps give exact vertical distances.
  // Height is an unreachable distance, including for columns with no source.
  std::vector<unsigned int> vertical(n);
  for (unsigned int x = 0; x < width; ++x) {
    vertical[x] = lethal[x] ? 0 : height;
  }
  for (size_t i = width; i < n; ++i) {
    const auto prev = vertical[i - width];
    vertical[i] = lethal[i] ? 0 : prev + (prev < height);
  }

  struct Site
  {
    double x;
    double dy2;
    double start;
  };
  std::vector<Site> hull(width);
  std::vector<float> out(n);
  for (size_t end = n; end != 0; end -= width) {
    const size_t row = end - width;
    if (end < n) {
      for (unsigned int x = 0; x < width; ++x) {
        auto & d = vertical[row + x];
        const auto below = vertical[end + x];
        d = std::min(d, below + (below < height));
      }
    }

    // Lower envelope of (q-x)^2 + dy^2. Empty columns contribute no site.
    size_t count = 0;
    for (unsigned int x = 0; x < width; ++x) {
      const auto dy = vertical[row + x];
      if (dy == height) { continue; }
      const double dy2 = static_cast<double>(dy) * dy;
      double start = -std::numeric_limits<double>::infinity();
      while (count) {
        const Site & last = hull[count - 1];
        start = 0.5 * (static_cast<double>(x) + last.x + (dy2 - last.dy2) / (x - last.x));
        if (start > last.start) { break; }
        --count;
      }
      hull[count++] = {static_cast<double>(x), dy2, start};
    }
    size_t k = 0;
    for (unsigned int x = 0; x < width; ++x) {
      while (k + 1 < count && hull[k + 1].start < x) { ++k; }
      const double dx = static_cast<double>(x) - hull[k].x;
      out[row + x] = static_cast<float>(std::sqrt(dx * dx + hull[k].dy2));
    }
  }
  return out;
}

}  // namespace core
}  // namespace rosiwit_navigation
