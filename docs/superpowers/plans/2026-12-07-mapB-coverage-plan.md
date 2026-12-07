# mapB 全覆盖规划（离线验证）

日期：2026-12-07
输入：`C:\Users\mqjeh\Desktop\mapB\map.{pgm,yaml}`（809×592，0.05 m，origin -10.7551/-15.629）

## 目的

验证覆盖规划在真实 SLAM 栅格地图上的分区与规划效果，并给出 mapB 的全覆盖路径与
指标，作为后续“覆盖规划升级”上车前的离线基线。

## 两版方法

### v1 `poly`：多边形单元分解（`PolygonCoveragePlanner`）

PGM → free → 开运算 → 腐蚀车心可达区 → 外轮廓 + 孔洞 → x-monotone 单元分解 →
每单元选长边方向生成 swath → 单元最近邻 + 圆弧掉头。

问题：真实地图轮廓/孔洞多，被切成 128 个单元；每个单元单独选方向、单独掉头，
产生 972 条 swath、640 段（中位数 0.35 m）的碎路径，路径 1009.6 m、原地转 914 次。

### v2 `rows`：房间分割 + 整房间弓字（默认）

1. free 开运算去激光细射线；
2. 车心可达区（腐蚀 0.31 m）；
3. **分区**：按门洞腐蚀 0.25 m 断开 → 连通域作种子 → 多源 BFS 归属；
   面积 <2 m² 的碎块合并到相邻大房间；
4. **每区**：0°/90° 两种方向都算，取 `len + 0.4×turns` 更短者；行内被障碍切开的
   段按最近端贪心连接，跨障碍用栅格 BFS；
5. **区之间**：最近邻排序 + 全局可达区连接；
6. 小角度转向边走边转，只在换行/换区原地转。

实现：
- `src/rosiwit_coverage_planner/tools/rows_coverage.hpp`
- `src/rosiwit_coverage_planner/tools/map_coverage_plan.cpp`（`MAPCOV_METHOD=rows`）
- 单测 `test/test_rows_coverage.cpp`：矩形长行 + 覆盖率；窄门洞分成 2 区。

## 结果（mapB）

| 指标 | v1 poly | v2 rows |
|---|---:|---:|
| 车心可通行区 | 197.0 m² | 198.1 m² |
| 分区 | — | **7**（61.0/4.0/16.9/30.6/16.9/67.6/1.1 m²） |
| 路径长度 | 1009.6 m | **721.8 m** |
| 行 / 行内段 | 972 swath | 103 / 177 |
| 原地转 | 914 | **182** |
| 带宽覆盖率（可达区） | 98.06% | **98.26%** |
| 路径在 free 内 | 100% | 99.3% |
| 扫宽 | 0.5 m | 0.5 m |
| 估算用时 | ~55 min | **~30–35 min** |

分区结果：7 个区，边界落在门洞/窄通道；右侧长走廊、竖向走廊、左上/左下大房间
各自独立扫掠，方向按房间长边自动选择。

## 结论与风险

- 分区 + 整房间弓字把路径缩短 28.5%、原地转减少 80%，带宽覆盖率不降反略升。
- 覆盖率仍受“车心离墙 0.31 m + 扫宽 0.5 m”限制（墙边约 6 cm 带）；
  实车边刷外伸会更高，或把 `half_width` 降到 0.26–0.28（需现场确认安全）。
- 地图墙外有激光扇面伪自由，按原样覆盖；正式作业需 ROI 边界。
- `path_in_free` 99.3%：0.7% 是路径点/栅格取整造成，不是穿墙。
- 路径尚未转成 app `path.json` 分段格式，未实车验证。

## 复现

见 `C:\Users\mqjeh\Desktop\mapB\coverage\README.md`，核心命令：

```bash
cd src/rosiwit_coverage_planner
g++ -std=c++14 -O2 -I include tools/map_coverage_plan.cpp \
  src/polygon_coverage_planner.cpp $(pkg-config --cflags --libs opencv) \
  -o map_coverage_plan
MAPCOV_METHOD=rows MAPCOV_ROOM_SPLIT=0.25 ./map_coverage_plan map.pgm out \
  0.5 0.31 0.25 0.20 2.0 1 -10.7551 -15.629 0.05
```
