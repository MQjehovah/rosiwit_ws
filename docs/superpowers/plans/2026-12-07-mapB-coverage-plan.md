# mapB 全覆盖规划（离线验证）

日期：2026-12-07
输入：`C:\Users\mqjeh\Desktop\mapB\map.{pgm,yaml}`（809×592，0.05 m，origin -10.7551/-15.629）

## 目的

验证 `PolygonCoveragePlanner` 在真实 SLAM 栅格地图上的可用性，并给出 mapB 的
全覆盖路径与指标，作为后续“覆盖规划升级”上车前的离线基线。

## 做法

新增离线工具 `src/rosiwit_coverage_planner/tools/map_coverage_plan.cpp`：

1. PGM → 自由空间（`v>=250`），形态学开运算（0.20 m）去掉激光细射线伪自由；
2. 自由空间连通域，取面积 ≥2 m² 的区域；
3. 按车体半宽 0.31 m 腐蚀 → 车心可通行区；腐蚀后按连通块分别规划；
4. OpenCV 轮廓（外边界 + 内部孔洞，`approxPolyDP` 0.15 m）→ `PolygonRegion`；
5. `PolygonCoveragePlanner` 生成路径（sweep 0.5 m、5% 重叠、headland 0、
   圆弧掉头半径 ≤0.25 m）；
6. 输出 CSV（x,y,theta,piece）、叠加 PNG、覆盖带、summary；
7. 用清理后的 free 栅格对路径逐 0.05 m 采样，校验 `path_in_free`。

`PolygonCoverageConfig` 增加 `require_inside_region`（默认 true，保持既有
测试语义）。栅格地图轮廓简化后可能出现自交，工具设 false，改由真实 free
栅格做碰撞校验；5L 等规则区域仍走严格模式。

## 结果

| 指标 | 值 |
|---|---|
| 原始 free | 346.2 m² |
| 开运算后 free | 316.9 m² |
| 主体连通区 | 296.4 m² |
| 车心可通行区 | 197.0 m²（180.1 + 16.9 两块） |
| 路径长度 | 1009.6 m（21511 点 @0.05 m） |
| 转弯 / 圆弧掉头 | 781 / 521 |
| swath / 单元 | 972 / 142 |
| 覆盖率（车心可通行区，规划器） | 99.85% / 100% |
| 覆盖率（栅格复核） | 97.9% |
| 覆盖率（原始 free） | 69.4% |
| `path_in_free` | 100% |

产物（桌面，不入库）：
`C:\Users\mqjeh\Desktop\mapB\coverage\{mapB_coverage_plan.csv,mapB_coverage_plan.png,
mapB_coverage_covered.png,mapB_coverage_summary.txt,README.md}`

## 结论与风险

- 算法在真实地图上可用：1 张 809×592 图，规划耗时 <1 s/块。
- 覆盖率对“车心可通行区”接近满覆盖；原始 free 的差额来自：
  1) 车心离墙 0.31 m、扫宽 0.5 m → 墙边约 0.06 m 带；
  2) SLAM 激光射线在墙外形成的“扇面伪自由”。
- mapB 的 free 大量紧邻 unknown（free 346 m² vs unknown 838 m²），
  用 `MAPCOV_UNKNOWN_CLEAR=0.3` 裁剪未知邻域会把中心窄走廊一起裁掉，
  因此默认不裁；正式作业应由 app/人工给出区域边界（ROI）。
- 路径尚未转成 app `path.json` 分段格式，未实车验证。
- 转弯 781 次偏多，主要来自地图中家具/孔洞把单元切碎；若要更顺，
  可增大 `MAPCOV_MIN_HOLE` / 提高 `sweep_width`，或先做房间级分区。

## 复现

见 `C:\Users\mqjeh\Desktop\mapB\coverage\README.md` 或：

```bash
cd src/rosiwit_coverage_planner
g++ -std=c++14 -O2 -I include tools/map_coverage_plan.cpp \
  src/polygon_coverage_planner.cpp $(pkg-config --cflags --libs opencv) \
  -o map_coverage_plan
./map_coverage_plan map.pgm out 0.5 0.31 0.25 0.20 2.0 1 \
  -10.7551 -15.629 0.05
```
