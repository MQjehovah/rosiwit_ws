# landmark_map —— 建图时记观测，后处理出反光贴/二维码坐标

第 1 层（不改后端）：**观测存关键帧系，坐标是优化后位姿的派生量**。
第 2 层：把观测当 pose-landmark 因子进图，一起优化。

## 为什么

建图时走廊里的位姿会漂，后端 PGO/BA 之后位姿还会变。检测当下把 map 坐标写死，
优化后就对不上了。正确做法：

```
建图:   Observation { kf, p_body, type, key, sigma }   # 不写 map
后处理: p_map = T_kf* · p_body                         # 用优化后的位姿现算
```

位姿再变，重新 build 一次即可；观测本身不变。

## 数据

`observations.jsonl` 每行：

```json
{"session":"bag14004361","kf":12,"t":1796.5,"type":"reflector",
 "key":"A-1:0.10:A","x":0.31,"y":0.05,"z":0.2,
 "sigma_xy":0.05,"sigma_z":0.1,"meta":{"sep":0.11,"range":6.2}}
```

- 反光贴：`key = 位置:对编码:成员(A/B)`；二维码：`key = payload`。
- `x,y,z` 是 keyframe(body) 系，不是 map。

`poses.csv`：`kf,t,x,y,yaw,session`（建图/优化后的关键帧位姿）。

观测账本由 **插件节点** `reflector_observe_node.py` 现场产出
（`type=reflector_pair`，带 `yaw`），见 `docs/archive/details/localization/reflector_pair_plugin.md`。

## 工具

| 文件 | 作用 |
|---|---|
| `landmark_observations.py` | 数据结构、body<->map、JSONL/CSV IO、Huber 稳健聚合 |
| `extract_bag_pairs.py` | 从 bag 抽 A-1(10cm)/B-2(40cm) 成对观测（demo） |
| `build_from_obs.py` | 观测 + 位姿 → `landmarks.yaml`；`--shift dx,dy` 模拟后端改位姿 |
| `optimize_landmarks.py` | 第 2 层：pose-landmark 联合优化（Gauss-Newton + Huber），可带回环边 |
| `test_landmark_observations.py` | 坐标往返、位姿变化后坐标跟随、离群抑制、按 key 分组 |
| `test_optimize_landmarks.py` | 无噪声复原、回环修漂移、只有 landmark 压不干净、Huber 抑制离群 |

## 多楼层/多地图

反光贴坐标是相对某一张地图的，多楼层必须按 `map_id` 分开：

```bash
# 每层单独跑；--map-dir 会把结果写到该层地图目录
python3 build_from_obs.py <outdir> --map-dir /opt/xzrobot/maps/<map_id>
# -> /opt/xzrobot/maps/<map_id>/reflectors.yaml
```

运行时 ROS1 会发布 `/slam/current_map_dir`；`reflector_absolute_node.py` 和
`reflector_observe_node.py` 会据此加载 `<map_dir>/reflectors.yaml`，换图时旧图
反光贴立即失效。标定观测的 `session` 也应使用该层的 `map_id`，不要跨层混用。

## 实测（14004361，`remap_20261205.bag`）

```bash
python3 extract_bag_pairs.py <bag> <outdir>
python3 build_from_obs.py   <outdir>
python3 optimize_landmarks.py <outdir> --sigma-lm 0.30
```

第 1 层：

- 134 条观测 / 67 个关键帧
- A-1：两块中心距 **0.11 m**（10 cm 对）→ x=-109.09, y=-113.22
- B-2：两块中心距 **0.44 m**（40 cm 对）→ x=-141.66, y=-150.60
- 与现场标定值（A-1 -108.90/-113.08、B-2 -141.52/-150.47）差 **0.19~0.24 m**，
  方向正好沿走廊——这是这条包用**定位位姿**当关键帧的沿廊漂移，不是观测错。

`--shift 2,0` 后所有 landmark 平移到 x+2，验证"位姿变了坐标跟着变、观测不动"。

第 2 层（`--sigma-lm 0.30`，与实际观测离散度一致）：

- 关键帧位姿最多动 **0.79 m**，landmark 落在 A-1 (-109.03,-113.17)、B-2 (-142.36,-150.14)
- 与标定值差 0.16 m / 0.85 m，仍受这份包沿廊漂移限制

**sigma 必须和真实观测噪声一致**：`--sigma-lm 0.05` 时 landmark 因子远强于里程计，
会把轨迹拽弯 6.8 m（这是错用，不是算法错）。

## 限制

- 这份包是**定位**录包，不是带关键帧和全局优化的建图包；真实建图应把
  **优化后的关键帧位姿**喂给 `build_from_obs.py`，沿廊误差会显著小于 0.2 m。
- **纯链式里程计 + 少量板对压不掉沿廊漂移**：0.54 m 只能压到 0.18 m；
  带回环边才降到 0.10 m 以内。有单测固化这个结论。
- 10/20 cm 对在远距离会并簇；要稳定区分需要成对签名 + 近距离/多帧。
- 二维码需要相机节点产出 `type=qr` 的观测（payload + 角点），本工具已支持。

## 下一步

1. 在真实建图 bag 上跑：优化后关键帧位姿 → obs → build。
2. 把 landmark 因子接进 C++ 后端（GTSAM/Ceres），与回环一起进图。
3. 二维码相机节点接入；多会话按 payload / 间距编码合并。
