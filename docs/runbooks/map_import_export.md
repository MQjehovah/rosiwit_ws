# 地图导出与导入 Runbook（robot xz_3d_slam）

> 合并自原 `docs/runbooks/map_import_export.md` 与 `docs/runbooks/map_import_export.md`，最后更新：2026-12-19。
>
> 适用范围：把 `rosiwit_slam` 手持/车载建图结果导入机器人（`xz_3d_slam`，数据目录 `/opt/xzrobot`）。
> 本文约定均在真机验证；任何一条不满足，典型现象是“界面激光贴墙，但定位一直丢失”，日志
> `inlier/fitness_score_` 只有 0.4~0.75，正常应 > 0.89。

## 1. 总体流程

```mermaid
flowchart LR
    A[rosiwit_slam 建图产物<br/>map.pcd/map.pgm/map.yaml] --> B{是否有 map.xzmap?}
    B -->|有| D[打包 4 个文件]
    B -->|无| C[按最终点云 + 最终关键帧位姿<br/>生成 map.xzmap]
    C --> D
    D --> E[传输到设备 /tmp]
    E --> F[import_map.py 写入<br/>/opt/xzrobot/maps/uuid + database.db]
    F --> G[App 选图或 /switch_map]
    G --> H[看 xz_3d_slam.log<br/>fitness_score_ > 0.89]
```

设备侧需要的 4 个地图文件：

- `map.pcd`：3D 点云（世界坐标）
- `map.pgm`：2D 栅格（0=占据，205=未知，254=自由）
- `map.yaml`：`image` 用绝对路径，`resolution: 0.05`，`occupied_thresh: 0.65`，`free_thresh: 0.25`
- `map.xzmap`：定位用的关键帧地图

## 2. 设备侧目录与数据库

```text
/opt/xzrobot/maps/<uuid>/
    map.pgm            2D 栅格
    map.yaml           绝对路径 image + origin/resolution
    map.pcd            3D 点云
    map.xzmap          关键帧定位地图
    map.jpg / thumb.png / map_origin.*   界面预览
```

`/opt/xzrobot/database.db` 表 `map` 关键字段：

| 字段 | 说明 |
|---|---|
| `name` / `uuid` | 地图名 / 目录名（通常毫秒时间戳） |
| `originX/Y/Z` | 取自 `map.yaml` 的 origin |
| `resolution` | `0.05` |
| `md5` | `md5(map.pgm)` |
| `floor` / `building` | 可空 |

常用路径：

- 设备 SLAM 日志：`/opt/xzrobot/logs/xzrobot_3d_slam/xz_3d_slam.log`（10 MB 轮转，注意 `.1.log`）
- 设备 App 日志：`/opt/xzrobot/logs/xzrobot_app2/_<日期>`
- 地图配置：`/opt/ros/melodic/share/xz_3d_slam/conf/localization_conf.json`、`mapping_conf.json`
- 操作方式：通过平台 terminal MCP 连接设备（不要将账号密码写入仓库或文档；凭据由运维环境提供）

## 3. 导出（两条渠道）

导出实现同一套约定，核心实现在
`ros2_ws/src/rosiwit_slam_ros2/src/io/robot_map_export.cpp`（在线 `/save_robot_map` 与离线
`offline_map_export` 共用）。

### 3.1 在线 `/save_robot_map`

同时导出 `pcd + pgm + yaml + xzmap`：

```bash
ros2 service call /save_robot_map rosiwit_slam_ros2/srv/SaveRobotMap \
  "{dir: '/output', name: 'map', resolution: 0.05, kf_step: 1.0}"
```

> 注意：`m_pose_track` 是按输出时刻追加的轨迹；长航时地图如果有回环修正，落盘前要确认轨迹/关键帧
> 使用的是最终优化后的位姿。需要完整回环后的最终结果时，优先用最终 `map.pcd` + 最终关键帧位姿重建
> `map.xzmap`（见 §4）。

### 3.2 离线 `offline_map_export`

`dump_dir` 需要：`global_map.pcd`、`observations.txt` + `obs/*.pcd`、`traj.csv`、`meta.txt`。

```bash
offline_map_export <dump_dir> <out_dir> \
  --res 0.05 --kf-step 1.0 --generator ray_casting \
  --post denoise,close,dilate --close 3 --dilate 1 --min-comp 30 \
  --min-height 0.1 --max-height 2.0
```

`run_dir` 只有 `map.pcd + odom_bag` 时也可以用：

```bash
python3 scripts/export_robot_map.py <run_dir> --kf-step 1.0 --zip map.zip
```

### 3.3 自检日志（必须检查）

```text
[robot_map_export] .../map.xzmap kf=1492 pts=2741871 step=1m
   ground_z=-1.53762 (origin) pts/kf_med=1796 gap@kf_filter2 med=0.15 max=1.14m
```

| 字段 | 期望 | 不满足的后果 |
|---|---|---|
| `(origin)` | 必须是 `origin` | 出现 `global` = 原点附近点太少，z 锚点会错 |
| `ground_z` | 原点附近地面高度 | 见 §3.1 |
| `pts/kf_med` | **> 1000** | < 400 会 WARN，隔帧后地图出现 1 m 空洞，fitness 卡 0.75 |
| `gap@kf_filter2 max` | 远小于 2×8 m | > 3 m WARN，覆盖不足 |

## 4. xzmap 格式约定（真机逐条验证）

`map.xzmap` 为自研 JSON 格式，包含 `map_name`、`points_size`、`key_frame_size`、
`kf_frame_poses`、`key_frame_points`、`key_frame_points_2d`。硬约定：

| # | 约定 | 代码依据 | 违反后的现象 |
|---|---|---|---|
| 1 | `key_frame_point` 是**关键帧局部坐标** | `map_updater.cpp` 存 `T⁻¹`；`nano_gicp_localization.cpp` 载入 `local2global` | 子图被二次变换，inlier≈0.38 |
| 2 | 角度单位是**毫弧度**（rad×1000） | `pose_6d.yaw(rad)*1000`; 读取 `tf.yaw*0.001` 后给 `pcl::getTransformation` | 点按 1/57 旋转，inlier≈0.75 |
| 3 | 位姿扁平：`z=0, roll=0, pitch=0`，只留 `yaw` | `mapping_conf.json: fix_z/fix_rotation` | 与机器人 z/姿态基准不一致 |
| 4 | 地图 z 以**原点附近 12 m 内地面 = 0** | 只能按原点定锚，不能取全图最低峰 | 整体高/低 1.5 m 以上，inlier 永远到不了 0.89 |
| 5 | **每个关键帧带整片点云**（半径 8 m，自适应体素压到 ≤2400 点） | 机器人 `kf_map_filter_num=2` 隔一个丢一个关键帧 | 覆盖掉 ~49%，fitness 卡 0.75 |
| 6 | 关键帧间距参考 1.0 m | `keyframeMeterGap = 1.0 m` | 影响子图密度 |
| 7 | `json` 数值为整数（mm / mrad），`id` 从 1 连续编号，`key_frame_points_2d` 可为空数组 | 设备解析器 | 解析失败/丢帧 |

### 4.1 为什么 z 锚点不能用“全局最低强峰”

2026-11-19 的 `genz` 图（1252 s、1598 m、含 ~35 m z 漂移）实测：`detectFloorZ` 全局直方图取到
`-3.93`，整图被抬高 3.93 m，原点地面变成 `+2.36`，重定位 fitness 只有 0.68。
正确做法：**第一个关键帧附近 12 m 内点云 z 的 2% 分位**（该图 `-1.54`）平移使原点地面回 0。
设备上所有可用地图原点地面都在 `+0.06…+0.16`。

### 4.2 关键帧必须带“整片”点云

机器人定位端 `localization_conf.json` 的 `kf_map_filter_num = 2` 会隔一帧丢弃关键帧。
旧导出按最近关键帧切 1 m 薄片，隔帧后在 0.1 m 格子上覆盖从 278.8 m² 掉到 141.5 m²（−49.2%），
fitness 卡 0.75~0.79；改为每帧取 8 m 半径整片点云（自适应体素 ≤2400 点）后，
每帧点云中位 ~1796，真机 fitness **0.960**、inlier **0.996**。

### 4.3 从已有 `map.pcd + map.pcd.scdb` 重建 xzmap（2026-12-18 v7 实测）

长航时建图 `/save_map` 只落 `map.pcd/map.pgm/map.yaml/map.pcd.scdb` 时，可按与
`exportRobotXzMap` 相同的规则从最终点云 + `.scdb` 中回环修正后的关键帧位姿重建：

1. 关键帧按轨迹按 1.0 m 距离抽稀（不要用优化前轨迹配最终 `map.pcd`）；
2. 取首个关键帧附近 12 m 内点云 z 的 2% 分位作为 `ground_z`；
3. 每个关键帧取半径 8 m 内世界点，自适应体素（leaf 0.3 m 起步，每次 ×1.35）压到 ≤2400 点；
4. 转到关键帧局部坐标（仅 yaw 旋转 + 平移），`z` 减 `ground_z`，全部 ×1000 取整；
5. 写 `key_frame_id` 连续从 1、`z/roll/pitch=0`、`key_frame_points_2d=[]`。

本次 v7 结果：`kf=585`、`pts=1,078,043`、`pts/kf_med=1812`、`gap@kf_filter2 max=1.656 m`，
并通过 JSON 逐帧解析与 `z∈[0.12,2.0]` 高度带检查。

## 5. 打包、传输与设备导入

### 5.1 打包

zip 只放 4 个文件：`map.pcd`、`map.pgm`、`map.yaml`、`map.xzmap`。
传输可使用公司 OSS 或设备可访问的内网/临时通道；大文件不要只靠终端粘贴。
设备测试端与固定内网服务器不互通时，使用 HTTPS 临时文件中转并在设备下载后校验 SHA256；
传输敏感地图时建议先本地加密（例如 `openssl enc -aes-256-cbc -pbkdf2`），设备解密后再导入。
不要把设备密码、OSS AK/SK 写进仓库或日志。

### 5.2 设备侧导入（`import_map.py`）

导入脚本做以下事情：

1. 复制 `map.pgm / map.pcd / map.xzmap` 到 `/opt/xzrobot/maps/<uuid>/`；
2. 重写 `map.yaml`：`image: /opt/xzrobot/maps/<uuid>/map.pgm`，保留源 origin，`occupied_thresh: 0.65`、`free_thresh: 0.25`；
3. 用 ImageMagick `convert` 生成 `map.jpg`、`thumb.png`、`map_origin.jpg`、`map_origin.pgm`；
4. 计算 `md5 = md5(map.pgm)`，向 `/opt/xzrobot/database.db` 的 `map` 表插入
   `name, uuid, originX/Y/Z, resolution, md5`；
5. 校验目录内文件 SHA256 与源包一致。

2026-12-19 在设备 `14004950` 已实测导入 `scan_20261218_v7`：

- `uuid=1797625446465`，数据库 `map.id=13`
- 文件 SHA256 与本地 `map.pgm / map.pcd / map.xzmap` 完全一致
- 未自动切换当前运行地图；在 App 选图或调用 `/switch_map` 才生效

## 6. 切图与验证

### 6.1 切换地图

方式 A（推荐）：App 里选图并给初始位姿。

方式 B（命令行，注意 `map_dir` 必须是 `.../map.yaml`，传目录会报 yaml-cpp bad file）：

```bash
source /opt/ros/melodic/setup.bash
rosservice call /switch_map "{map_name: '<name>', map_dir: '/opt/xzrobot/maps/<uuid>/map.yaml',
  map_resolution: 0.05, map_origin: [ox, oy, 0.0], map_negate: false,
  map_occupied_thresh: 0.65, map_free_thresh: 0.25,
  initial_pose: {header: {frame_id: 'map'}, pose: {pose: {position: {x: X, y: Y, z: 0.0},
  orientation: {x: 0.0, y: 0.0, z: QZ, w: QW}}, covariance: [0,0,0,0,0,0,0,0,0,0,0,0,
  0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]}}}"
```

切换到新图后日志必须出现新的：

```text
setKfMap(), kf_map_filter_num_ is 2, kf_points.size() is <N>
```

### 6.2 定位判定

```text
inlier(fitness_score_) = 命中点数 / 落在 [fitness_floor_cut=0, fitness_roof_cut=5.0] 的地图系 z 内的点数
命中条件：到最近地图点距离 <= sqrt(vf_scan_res) ≈ 0.447 m
放行：fitness > th_fitness_relocalization = 0.89
```

日志过滤：

```bash
grep -a 'fitness_score_ is' /opt/xzrobot/logs/xzrobot_3d_slam/xz_3d_slam.log | tail -5
grep -a 'overlap final_fitness is' /opt/xzrobot/logs/xzrobot_3d_slam/xz_3d_slam.log | tail -5
grep -ac 'localization_lost' /opt/xzrobot/logs/xzrobot_3d_slam/xz_3d_slam.log
grep -a 'NO ENCOUGN' /opt/xzrobot/logs/xzrobot_3d_slam/xz_3d_slam.log   # 扫描点被 z 带切光
```

正常参考值：fitness ≥ 0.95、inlier ≥ 0.99；0.68~0.79 通常是导出问题，不是环境问题。

## 7. 已知限制与注意事项

1. **2D 图天花板问题（未修）**：`min_height/max_height` 是相对每帧 RANSAC 地面的高度带；
   手持 Mid-360 竖直 FOV 较窄，脚下无地面点时 2% 分位取到远处地面，带子被抬高，天花板可能进障碍层。
   修法是改为“按位置的地面场”，重跑 PGM。
2. **长图 z 漂移**：`ground_posegraph_enable` 只在保存时按地面帧做 z 修正，不反馈前端；
   长航时手持建图需关注 `ground_z` 与 `map.pcd` 最终 z 范围，xzmap 只能在导出阶段按原点地面定锚。
3. **关键帧整片点云**：`kf_map_filter_num=2` 决定每帧点数和半径是硬指标，不能为了缩小文件把每帧压到 400 点以下。
4. **地图切换**：替换/新增文件后必须重新 `switch_map`，否则节点内存里仍是旧图。
5. **凭据安全**：设备登录密码、OSS AK/SK 不写入文档；旧文档中的明文凭据已移除。
6. 旧文档 `map_import_runbook.md` / `robot_map_export.md` 的内容已合并到本文，历史验证数据保留在
   §4/§7；仓库内引用统一改为本文路径。
