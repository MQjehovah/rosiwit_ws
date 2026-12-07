// ============================================================================
// zone_partition.cpp — 见 include/coverage_planner/zone_partition.hpp
// ============================================================================
#include "coverage_planner/zone_partition.hpp"

#include <algorithm>
#include <queue>
#include <utility>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace coverage_planner {

namespace {

cv::Mat ellipseKernel(int radius) {
  const int r = std::max(0, radius);
  return cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(2 * r + 1, 2 * r + 1));
}

void computeMeta(Zone & z, const cv::Mat & labels, int label, const GridGeometry & geom) {
  z.mask = cv::Mat::zeros(labels.rows, labels.cols, CV_8U);
  z.x0 = labels.cols;
  z.y0 = labels.rows;
  z.x1 = -1;
  z.y1 = -1;
  double sx = 0.0, sy = 0.0;
  long count = 0;
  for (int y = 0; y < labels.rows; ++y) {
    const int * row = labels.ptr<int>(y);
    uchar * mrow = z.mask.ptr<uchar>(y);
    for (int x = 0; x < labels.cols; ++x) {
      if (row[x] != label) continue;
      mrow[x] = 255;
      z.x0 = std::min(z.x0, x);
      z.x1 = std::max(z.x1, x);
      z.y0 = std::min(z.y0, y);
      z.y1 = std::max(z.y1, y);
      const Vec2 w = geom.cellToWorld(x, y);
      sx += w.x;
      sy += w.y;
      ++count;
    }
  }
  z.area = static_cast<double>(count) * geom.resolution * geom.resolution;
  z.centroid = count > 0 ? Vec2{sx / count, sy / count} : Vec2{0.0, 0.0};
}

}  // namespace

cv::Mat ZonePartitioner::makeReachable(const cv::Mat & free_mask, double half_width,
                                       double resolution) {
  cv::Mat reach;
  if (free_mask.empty()) return reach;
  const int r = std::max(1, static_cast<int>(std::lround(half_width / resolution)));
  cv::erode(free_mask, reach, ellipseKernel(r));
  return reach;
}

std::vector<Zone> ZonePartitioner::partition(const cv::Mat & reachable,
                                             const ZoneConfig & config) const {
  std::vector<Zone> zones;
  if (reachable.empty() || reachable.type() != CV_8U) return zones;

  const int W = reachable.cols;
  const int H = reachable.rows;
  const int splitPx = std::max(0, geom_.metersToCells(config.split_radius));
  const double cell_area = geom_.resolution * geom_.resolution;

  cv::Mat labels(reachable.rows, reachable.cols, CV_32SC1, cv::Scalar(0));
  int maxLabel = 0;

  if (splitPx <= 0) {
    for (int y = 0; y < H; ++y) {
      for (int x = 0; x < W; ++x) {
        if (reachable.at<uchar>(y, x)) labels.at<int>(y, x) = 1;
      }
    }
    maxLabel = 1;
  } else {
    cv::Mat seed;
    cv::erode(reachable, seed, ellipseKernel(splitPx));
    cv::Mat sl, stats, cent;
    const int n = cv::connectedComponentsWithStats(seed, sl, stats, cent, 8);
    if (n <= 1) {
      for (int y = 0; y < H; ++y) {
        for (int x = 0; x < W; ++x) {
          if (reachable.at<uchar>(y, x)) labels.at<int>(y, x) = 1;
        }
      }
      maxLabel = 1;
    } else {
      maxLabel = n - 1;
      std::queue<cv::Point> q;
      for (int y = 0; y < H; ++y) {
        for (int x = 0; x < W; ++x) {
          if (seed.at<uchar>(y, x) && reachable.at<uchar>(y, x)) {
            labels.at<int>(y, x) = sl.at<int>(y, x);
            q.push(cv::Point(x, y));
          }
        }
      }
      const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
      const int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
      while (!q.empty()) {
        const cv::Point c = q.front();
        q.pop();
        const int lab = labels.at<int>(c.y, c.x);
        for (int k = 0; k < 8; ++k) {
          const int nx = c.x + dx[k];
          const int ny = c.y + dy[k];
          if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
          if (!reachable.at<uchar>(ny, nx) || labels.at<int>(ny, nx) != 0) continue;
          labels.at<int>(ny, nx) = lab;
          q.push(cv::Point(nx, ny));
        }
      }
    }
  }

  // ---- 小碎块合并到相邻大分区 (union-find) ----
  const int n = maxLabel + 1;
  std::vector<int> parent(n);
  std::vector<double> area(n, 0.0);
  for (int i = 0; i < n; ++i) parent[i] = i;
  for (int y = 0; y < H; ++y) {
    for (int x = 0; x < W; ++x) {
      const int lab = labels.at<int>(y, x);
      if (lab > 0) area[lab] += cell_area;
    }
  }
  auto findRoot = [&](int a) {
    while (parent[a] != a) {
      parent[a] = parent[parent[a]];
      a = parent[a];
    }
    return a;
  };
  for (int lab = 1; lab < n; ++lab) {
    if (area[findRoot(lab)] >= config.min_area) continue;
    std::vector<std::pair<int, int>> adj;  // root label, boundary count
    auto bump = [&](int other) {
      if (other <= 0) return;
      const int ro = findRoot(other);
      for (auto & a : adj) {
        if (a.first == ro) { ++a.second; return; }
      }
      adj.push_back({ro, 1});
    };
    for (int y = 0; y < H; ++y) {
      for (int x = 0; x < W; ++x) {
        if (labels.at<int>(y, x) != lab) continue;
        if (x > 0) bump(labels.at<int>(y, x - 1));
        if (x + 1 < W) bump(labels.at<int>(y, x + 1));
        if (y > 0) bump(labels.at<int>(y - 1, x));
        if (y + 1 < H) bump(labels.at<int>(y + 1, x));
      }
    }
    int bestLab = -1;
    int bestCnt = 0;
    for (const auto & a : adj) {
      if (a.first == findRoot(lab)) continue;
      if (a.second > bestCnt) { bestCnt = a.second; bestLab = a.first; }
    }
    if (bestLab >= 0) parent[findRoot(lab)] = findRoot(bestLab);
  }

  // ---- 生成合并后的 1-based zone label map ----
  std::vector<int> rootToIndex(n, -1);
  std::vector<int> labToZone(n, -1);
  int nextId = 0;
  for (int lab = 1; lab < n; ++lab) {
    const int root = findRoot(lab);
    if (rootToIndex[root] < 0) rootToIndex[root] = nextId++;
    labToZone[lab] = rootToIndex[root];
  }
  cv::Mat zoneLabels(H, W, CV_32SC1, cv::Scalar(0));
  for (int y = 0; y < H; ++y) {
    const int * src = labels.ptr<int>(y);
    int * dst = zoneLabels.ptr<int>(y);
    for (int x = 0; x < W; ++x) {
      if (src[x] > 0 && src[x] < n && labToZone[src[x]] >= 0) {
        dst[x] = labToZone[src[x]] + 1;  // 1-based
      }
    }
  }

  // ---- 计算 meta, 过滤过小分区 ----
  std::vector<Zone> raw(nextId);
  for (int id = 0; id < nextId; ++id) {
    Zone z;
    z.id = id;
    computeMeta(z, zoneLabels, id + 1, geom_);
    raw[id] = std::move(z);
  }
  std::vector<int> remap(nextId, -1);
  for (int id = 0; id < nextId; ++id) {
    if (raw[id].area < config.drop_area) continue;
    remap[id] = static_cast<int>(zones.size());
    zones.push_back(std::move(raw[id]));
  }
  for (size_t i = 0; i < zones.size(); ++i) zones[i].id = static_cast<int>(i);

  // ---- 最终 label map (1-based 最终 id), 用于邻接关系 ----
  cv::Mat finalLabels(H, W, CV_32SC1, cv::Scalar(0));
  for (int y = 0; y < H; ++y) {
    const int * src = zoneLabels.ptr<int>(y);
    int * dst = finalLabels.ptr<int>(y);
    for (int x = 0; x < W; ++x) {
      const int v = src[x];
      if (v > 0 && remap[v - 1] >= 0) dst[x] = remap[v - 1] + 1;
    }
  }

  // ---- 邻接关系 (4 邻接) ----
  std::vector<std::vector<int>> nb(zones.size());
  auto addNb = [&](int a, int b) {
    if (a < 0 || b < 0 || a == b) return;
    if (std::find(nb[a].begin(), nb[a].end(), b) == nb[a].end()) nb[a].push_back(b);
  };
  for (int y = 0; y < H; ++y) {
    const int * row = finalLabels.ptr<int>(y);
    for (int x = 0; x < W; ++x) {
      const int id = row[x];
      if (id <= 0) continue;
      if (x + 1 < W) {
        const int o = row[x + 1];
        if (o > 0) {
          addNb(id - 1, o - 1);
          addNb(o - 1, id - 1);
        }
      }
      if (y + 1 < H) {
        const int o = finalLabels.at<int>(y + 1, x);
        if (o > 0) {
          addNb(id - 1, o - 1);
          addNb(o - 1, id - 1);
        }
      }
    }
  }
  for (size_t i = 0; i < zones.size(); ++i) zones[i].neighbors = nb[i];
  return zones;
}

}  // namespace coverage_planner
