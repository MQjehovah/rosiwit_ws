# 反光板对观测插件（独立节点，不耦合核心）

反光板两两水平并排，中心间距 10/20/30/40 cm **就是 ID**。这个插件把"认板对、
记观测"从核心 SLAM 里拿出来，做成一个可以随时开关的独立节点。

## 为什么是插件

| | 核心节点 `reflector_absolute_node.py` | 插件 `reflector_observe_node.py` |
|---|---|---|
| 职责 | 反光板 → `/absolute_pose` | 板对 → 观测账本（+ 可选独立位姿话题） |
| 依赖 | 被融合层消费 | 不被任何模块 import |
| 关掉 | 定位少了绝对约束 | **对 SLAM 零影响** |
| 坐标 | map 系（跟着当时位姿走） | base_footprint 系（位姿变了可重算） |

插件不 import 核心、也不被核心 import。逻辑放在纯 Python 库
`scripts/reflector_pairs.py`（无 ROS），节点只是薄胶水，方便单测和将来移植 C++。

## 三类能力

1. **间距编码认身份**：间距在 lidar 系直接量，不经过位姿。
   沿廊漂移 20 m 也不会把 A-1 认成 B-2 —— 这正是旧实现（盲配准 + map 系聚类）
   在 8 点近距离下撞错、歪 yaw 的根因。
2. **观测账本**：每行是 body 系 `(x, y, z, yaw, sep)`，JSONL 追加写。
   坐标不写死，后端重优化后用 `tools/landmark_map` 重算一次即可。
3. **可选绝对位姿**：`publish_absolute: true` 才解算，发到
   `/absolute_pose_reflector_pair`，**不占** `/absolute_pose`。

## 运行

```bash
# 只记观测（建图/巡检，默认）
roslaunch rosiwit_slam_ros1 reflector_observe.launch session:=corridor_a

# 只跑某一段，输出到指定文件
rosrun rosiwit_slam_ros1 reflector_observe_node.py \
    _observation_log:=/tmp/obs.jsonl _session:=test

# 打开绝对位姿（需要先填 pairwise landmarks）
roslaunch rosiwit_slam_ros1 reflector_observe.launch publish_absolute:=true
```

观测示例（`~/.ros/reflector_observations.jsonl`）：

```json
{"t": 1796.1, "session": "corridor_a", "type": "reflector_pair", "key": "A-1",
 "x": 1.79, "y": -2.19, "z": 0.0, "yaw": -0.1, "sep": 0.20, "sep_err": 0.001,
 "sigma_xy": 0.05, "sigma_yaw": 0.245, "meta": {"code": 0.2}}
```

`t` 用来和后端关键帧位姿按时间对齐；`x,y,yaw` 都在 body 系，**没有 map 坐标**。

## 现场必须注意的两条

1. **`cluster_link_dist` 必须小于最小对间距**。默认 0.08 m；
   用核心的 0.20 会把间距 0.199 m 的那一对连成一个簇，间距编码直接消失。
   这条有回归测试（`test_link_distance_must_be_smaller_than_the_pair_gap`）。
2. **只看到一对时 yaw 很弱**。一对 20 cm 板，板轴 yaw 噪声 ≈ atan2(0.05, 0.20)
   ≈ 14°，插件会如实写进 `covariance[35]`，融合层按 sigma 采纳。要看准 yaw 得
   同时看到两对（质心长基线）。

## 与后处理的衔接

```
建图/巡检 -> observations.jsonl (body 系)
后端 PGO/BA -> 优化后的关键帧位姿
后处理     -> landmarks.yaml (map 系, 可反复重算)
```

后处理在 `tools/landmark_map/`（观测账本 + Huber 稳健聚合 + pose-landmark 联合优化）。
实测结论：**纯链式里程计 + 少量板对压不住沿廊漂移，必须有回环**；
加了回环后位姿误差 < 0.10 m。

## 测试

```bash
cd ros1_ws/src/rosiwit_slam_ros1/test
python3 -m unittest test_reflector_pairs test_reflector_observe_node -v
```

- `test_reflector_pairs.py`：聚类/间距编码/轴归一/body 变换/配准/门限/账本（23 项）
- `test_reflector_observe_node.py`：桩掉 ROS 的端到端（4 项）

## 核心侧修复（2026-12-09）

`reflector_absolute_node.detect()` 的 numpy 快路径（实机在跑的那条）原来只在**相邻格**
之间并查集，同一格内的点从不相连。整个簇落在一个 0.2 m 格子里时会退化成单点、被
`min_pts` 全部滤掉——大约四分之一的帧直接丢检测。旧单测没抓到，因为测试桩没有
`fields` 字段，`detect()` 一直走 Python 回退路径。

已修：同格内也按距离并查（注意"同格"不等于"同簇"，格内最远可达 `link*sqrt(3)`）。

用 `F:\remap_14004361_reflator_20261205.bag` 验证
（`tools/detector_bench/compare_detect.py`，脚本里原样复刻了修复前的算法）：

| 阈值 | 帧数 | 点/帧 | 簇/帧 修复前 | 簇/帧 修复后 | 修复前 0 个、修复后 ≥1 |
|---|---|---|---|---|---|
| 120 | 800 | 13 | 0.45 | 0.82 | **23.4%** |
| 60 | 500 | 310 | 11.77 | 15.24 | 0（本来就有簇） |

- 修复后与 O(n²) 参考实现（`_detect_py`）**完全一致**，平均质心差 0.0000 m
- 代价：强度 60 时 15.0 → 18.3 ms/帧（+22%）；强度 120 时 0.55 → 0.59 ms/帧
- 回归测试：`test_numpy_fast_path_keeps_cluster_inside_one_cell` 等 3 项
