# mapB 全覆盖规划（离线验证）

日期：2026-12-07（2026-12-08 拆分为分区/规划两项能力）
输入：`C:\Users\mqjeh\Desktop\mapB\map.{pgm,yaml}`（809×592，0.05 m，origin -10.7551/-15.629）

## 能力拆分

| 能力 | 文件 | 输入 → 输出 |
|---|---|---|
| 分区 | `include/coverage_planner/zone_partition.hpp` + `src/zone_partition.cpp` | 车心可达区 mask + 栅格几何 → `vector<Zone>`（mask/面积/bbox/质心/邻接） |
| 规划 | `include/coverage_planner/zone_coverage_planner.hpp` + `src/zone_coverage_planner.cpp` | 分区 + 可达区 + 扫宽 → 有序 `Pose2D[]` + 每区/总计指标 |
| 多边形规划（规则区域） | `include/coverage_planner/polygon_coverage_planner.hpp` | 多边形+孔洞 → 覆盖路径 |
| 工具 | `tools/map_coverage_plan.cpp` | PGM → 预处理 → 分区 → 规划 → CSV/图/指标 |

两项能力均不依赖 ROS，可独立调用：

```cpp
coverage_planner::GridGeometry geom{res, ox, oy, height};
coverage_planner::ZonePartitioner partitioner(geom);
auto zones = partitioner.partition(reachable, zone_cfg);

coverage_planner::ZoneCoveragePlanner planner(geom);
auto result = planner.planZones(zones, reachable, plan_cfg);
// result.poses / result.zones / result.order / result.stats
```

## 分区规则（zone_partition）

1. 可达区按门洞宽度腐蚀 `split_radius`（默认 0.25 m）→ 连通域作种子；
2. 多源 BFS 把每个可达格归属到最近种子；
3. 面积 < `min_area`（默认 2 m²）的碎块按邻接合并到相邻大分区；
4. 过滤 < `drop_area`（默认 1 m²）残余，输出邻接关系。

mapB 分出 7 个区：61.0 / 4.0 / 16.9 / 30.6 / 16.9 / 67.6 / 1.1 m²。

## 规划规则（zone_coverage_planner）

1. 每区 0°/90° 两种扫掠方向都规划，取 `len + turn_penalty×turns` 更短者；
2. 行距 = `sweep×(1-overlap)`（0.5 × 0.95 = 0.475 m）；
3. 行内被障碍切开的段按最近端贪心连接；
4. 跨障碍在分区内做栅格 BFS（8 邻接 + 视线捷径）；
5. 分区之间最近邻排序，用全局可达区连接；
6. 小角度转向边走边转，只在换行/换区时原地转。

## 结果

| 指标 | v1 poly | v2 分区+规划 |
|---|---:|---:|
| 车心可通行区 | 197.0 m² | 198.1 m² |
| 分区 | — | **7** |
| 路径长度 | 1009.6 m | **709.1 m** |
| 行 / 行内段 | 972 swath | 104 / 182 |
| 原地转 | 914 | **188** |
| 行进转向 | — | 275 |
| 带宽覆盖率 | 98.06% | **98.46%** |
| 路径在 free 内 | 100% | 99.3% |
| 估算用时 | ~55 min | **~28–33 min** |

## 单测

- `test_polygon_coverage_planner.cpp`：7 个（规则/凹区/孔洞/5L/加权）
- `test_zone_partition.cpp`：3 个（单区、窄门洞分 2 区、1 m² 碎块合并）
- `test_zone_coverage_planner.cpp`：2 个（矩形长行+覆盖率、两区排序+门洞连接）

本次验证 12/12 通过；mapB 输出与拆分前一致（709.1 m）。

## 风险

- 地图墙外激光扇面伪自由按原样覆盖，正式作业需 ROI 边界。
- 车心离墙 0.31 m、扫宽 0.5 m，墙边约 6 cm 带未覆盖；实车边刷会更好。
- `path_in_free` 99.3%：0.7% 为路径点/栅格取整，不是穿墙。
- 路径尚未转成 app `path.json`，未实车验证。

## 复现

见 `C:\Users\mqjeh\Desktop\mapB\coverage\README.md`：

```bash
g++ -std=c++14 -O2 -I include \
  tools/map_coverage_plan.cpp src/polygon_coverage_planner.cpp \
  src/zone_partition.cpp src/zone_coverage_planner.cpp \
  $(pkg-config --cflags --libs opencv) -o map_coverage_plan
MAPCOV_METHOD=rows MAPCOV_ROOM_SPLIT=0.25 ./map_coverage_plan map.pgm out \
  0.5 0.31 0.25 0.20 2.0 1 -10.7551 -15.629 0.05
```
