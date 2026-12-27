// Build against an old implementation renamed with -DeuclideanDistanceCells=oldDistance.
// This executable is deliberately outside the navigation node and test suite.
#include "rosiwit_navigation/nav_core/distance_field.hpp"
#include <algorithm>
#include <chrono>
#include <iostream>
#include <random>
#include <stdexcept>

namespace rosiwit_navigation
{
namespace core
{
std::vector<float> oldDistance(const std::vector<uint8_t> &, unsigned, unsigned);
}
}

int main()
{
  using namespace rosiwit_navigation::core;
  std::mt19937 rng(3588);
  std::cout << "width,old_median_ms,new_median_ms\n";
  for (int dim : {160, 1024, 2048}) {
    std::vector<uint8_t> mask(dim * dim);
    for (int y = 0; y < dim; ++y) {
      for (int x = 0; x < dim; ++x) {
        mask[y * dim + x] = x % 79 == 10 || y % 199 == 34 || rng() % 100 < 3;
      }
    }
    const auto ref = oldDistance(mask, dim, dim);
    std::vector<double> times[2];
    for (int i = 0; i < 12; ++i) {
      for (int j = 0; j < 2; ++j) {
        const int index = j ^ (i & 1);
        const auto fn = index ? euclideanDistanceCells : oldDistance;
        const auto start = std::chrono::steady_clock::now();
        const auto result = fn(mask, dim, dim);
        const auto elapsed = std::chrono::steady_clock::now() - start;
        if (result != ref) { throw std::runtime_error("distance field mismatch"); }
        if (i) { times[index].push_back(std::chrono::duration<double, std::milli>(elapsed).count()); }
      }
    }
    std::cout << dim;
    for (auto & samples : times) {
      std::sort(samples.begin(), samples.end());
      std::cout << ',' << samples[samples.size() / 2];
    }
    std::cout << '\n';
  }
}
