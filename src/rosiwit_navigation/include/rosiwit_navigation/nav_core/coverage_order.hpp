#pragma once
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <vector>
#include "rosiwit_navigation/nav_core/types.hpp"

namespace rosiwit_navigation { namespace core {

struct CleaningEstimate {
  double new_area=0, overlap_area=0, transit_m=0, seconds=0;
  size_t pivots=0, starts=0;
};

struct OrderReport {
  CleaningEstimate cleaning;
  int variant=-1, candidates=0;
  bool budget_reached=false;
  double planning_ms=0;
  size_t partitions = 0;
  double elapsed_ms = 0, cost = 0;
  bool selected = false, timeout = false, fallback = false;
};

// Open tour, one directed traversal per partition. The start is a separate
// source. The DP is exact on the supplied candidates, not on arbitrary curves.
struct Traversal {
  size_t group;
  std::vector<std::pair<Pose2D,Pose2D>> rows;
  double internal = 0;
};

template<class Link, class Expired>
std::vector<size_t> chooseTraversals(const Pose2D & start, size_t groups,
    const std::vector<Traversal> & options, Link link, Expired expired, double & cost)
{
  const size_t n = options.size();
  if (!groups || groups>9 || !n || n>108) return {};
  const size_t all = (size_t(1)<<groups)-1;
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<double> dp((all+1)*n,inf), transfer(n*n,inf);
  std::vector<size_t> parent(dp.size(),n);
  for (const auto & o : options) if (o.group>=groups || o.rows.empty()) return {};
  for (size_t j=0; j<n; ++j) {
    const auto & to = options[j];
    if (expired()) return {};
    dp[(size_t(1)<<to.group)*n+j] = link(start,to.rows.front().first)+to.internal;
  }
  for (size_t i=0; i<n; ++i) {
    for (size_t j=0; j<n; ++j) {
      const auto & to = options[j];
      if (to.group == options[i].group) continue;
      if (expired()) return {};
      transfer[i*n+j] = link(options[i].rows.back().second,to.rows.front().first)+to.internal;
    }
  }
  for (size_t mask=1; mask<all; ++mask) {
    if (expired()) return {};
    for (size_t i=0; i<n; ++i) {
      const double here = dp[mask*n+i];
      if (!std::isfinite(here)) continue;
      for (size_t j=0; j<n; ++j) {
        const size_t bit = size_t(1)<<options[j].group;
        if (mask & bit) continue;
        const size_t at = (mask|bit)*n+j;
        const double next = here+transfer[i*n+j];
        if (next < dp[at]) { dp[at]=next; parent[at]=i; }
      }
    }
  }
  const auto last = std::min_element(dp.begin()+all*n,dp.end());
  if (expired() || !std::isfinite(*last)) return {};
  cost = *last;
  size_t at = static_cast<size_t>(last-dp.begin())%n;
  std::vector<size_t> order;
  for (size_t mask=all; mask;) {
    order.push_back(at);
    const size_t old = at;
    at = parent[mask*n+old];
    mask ^= size_t(1)<<options[old].group;
  }
  std::reverse(order.begin(),order.end());
  return order;
}

}}
