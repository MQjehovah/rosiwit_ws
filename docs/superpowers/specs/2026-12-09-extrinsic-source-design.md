# 外参来源显式化（`global.extrinsics.source`）— 设计

日期：2026-12-09　状态：待实现；不部署、不出包

## 背景与动机

- **判读难**：现场/回放时无法一眼看出本次运行的外参来自 TF 还是配置值；两套 ROS 层的日志措辞不同。
- **ROS1 今天两套外参**：定位匹配用 TF（`setMountExtrinsic` 运行时注入），建图前端只读配置值
  （`SlamPipeline::init` / `fast_lio2` 前端）。同一台车上可能"建图一套、定位另一套"。
- **第三来源**：`mapping.extrin_calib.lidar_imu_*`（LIVO 前端先读，再被 `global.extrinsics` 覆盖）。
- 实机以 TF/URDF 为主来源；仿真/录包希望完全用参数、结果可复现。

## 目标

1. 配置里**显式声明**外参来源；不写这个键 = 老行为。
2. 整条链路（建图前端 / 定位匹配 / 输出点云变换 / BBS 安装旋转）用**同一份**外参；**启动时定一次**。
3. 启动打**一行**日志自证：实际来源 + 最终数值 + 依据（TF 帧名 / 配置位置 / 回退原因）。
4. 去掉第三来源：LIVO 的雷达–IMU 只看 `global.extrinsics`（相机–雷达外参不动）。

## 非目标

- 不改标定流程与数值。
- 不做运行中跟随 TF 变化（启动后冻结）。
- 不动 `mapping.extrin_calib.camera_lidar_*`。
- 不改 `estimate_imu_lidar_extrinsic` 的在线估计语义（ROS 层注入时仍写 false）。
- 不部署、不出包。

## 语义（用户已确认）

`global.extrinsics.source`：

| 值 | 行为 |
|---|---|
| `auto`（缺省；老配置不带此键即此值） | 启动窗口内查 TF：查得到用 TF，查不到用 `global.extrinsics` 配置值，日志注明回退原因 |
| `tf` | 必须有 TF；启动窗口内拿不到 → 节点初始化失败（不静默回退） |
| `config` | **完全不查 TF**，只用 `global.extrinsics`（录包/仿真，可复现） |
| 其它/拼错 | 初始化失败（不静默） |

- **启动窗口 3 s**（沿用现 ROS2 行为）；`config` 不等待。
- **同 frame**（`imu_frame == lidar_frame`，共轴）：TF 只能是 identity → 视为配置来源；
  `auto` 下不告警，日志注明 `share frame`；`tf` 下直接通过（无需查）。
- **启动时定一次**：`auto`/`tf` 下启动后才出现的 TF 不生效，只记一次 info。
- `source` 管的是 ROS 层要注入的全部外参派生值：`imu_lidar_rotation/translation`、
  `bbs_mount_r`（base←lidar 安装旋转）、`init_z`。`config` 模式下这些不查 TF（用配置值/默认值）。
  `bbs_mount_r` / `init_z` 在 `auto`/`tf` 下仍是"TF 有则用、没有则配置/默认"（不因 `tf` 模式而失败）。
  > 2026-12-10 更新：`init_z` 已被 `mapping.frontend.planar.sensor_height` 取代（ROS2 现在写这个键，不再写根节点
  > `init_z`；取的是 `base_footprint ← imu_frame` 的 z，且与 imu/lidar 是否同帧无关），已随
  > `2026-12-10-config-naming-align-design.md` 落地。这份设计落地时，注入契约按新键名走。

## 实现（按层）

### 核心（`src/rosiwit_slam`）

- `fast_livo2/parse_config.cpp`：删除 `mapping.extrin_calib.lidar_imu_r/t` 的读取
  （保留 `camera_lidar_*`、`Rcl`/`Pcl`）。LIVO 的雷达→IMU 只从 `global.extrinsics` 读。
- 新增共享头 `include/slam_core/extrinsic_yaml.h`：override YAML 的文本规则
  （契约 = 现 ROS2 `extrinsic_override.hpp`：删任何位置的旧键；值写 `global.extrinsics`；
  `init_z` 写根节点（2026-12-10 起改为 `mapping.frontend.planar.sensor_height`，见上）；其余行/注释原样；CRLF 跟随；每个键只出现一次），供 ROS1/ROS2 共用、
  由核心 standalone 单测覆盖。
- 核心**不读** `source`（TF 只在 ROS 层）。

### ROS1（`rosiwit_slam_ros1`）

- 启动时（`algo_raw_->init()` 之前）按 `source` 解析一次：
  - `config`：直接读 `global.extrinsics`；
  - `auto`/`tf`：3 s 内查 `T_imu←lidar`（同 frame 跳过），`tf` 缺失 → init 失败；
  - 用共享头写 override yaml（`imu_lidar_*`、`estimate_imu_lidar_extrinsic: false`、
    `bbs_mount_r`、`init_z`），以该路径 `init()`。
- 复写现有死代码 `writeXz3dOverrideYaml`（原写根节点 `r_il/t_il`，无调用点）→ 改用共享头；
  `config_bridge` 负责读 `source` / `global.extrinsics` / `global.frames`。
- 运行时 `setMountExtrinsic`：`auto`/`tf` 启动后不再调用（冻结）；`config` 从不调用。
  启动后出现的 TF 只记一次 info（不生效）。
- 现场 JSON 配置：`source` 走现有 site-config 覆盖机制（未知键告警沿用）。

### ROS2（`rosiwit_slam_ros2`）

- `SlamNode` 初始化读 `source`：`config` → 跳过 TF 查询与 override（不查帧名）；
  `tf` → 缺 TF 即走现有 `Init failed`；`auto` → 现行为。
- `writeExtrinsicOverride` 改用核心共享头；删除本地 `extrinsic_override.hpp`，测试迁到核心。
- 启动日志统一为下面的契约行。

### 统一日志（契约）

启动时一行（stdout；ROS 层可再包一层 INFO）：

```
[extrinsic] source=tf     t=[0.000 0.000 0.000] rpy(deg)=[0.00 0.00 0.00] (T_imu_link_lidar from TF)
[extrinsic] source=config t=[0.000 0.000 0.000] rpy(deg)=[0.00 0.00 0.00] (global.extrinsics)
[extrinsic] source=config t=[0.000 0.000 0.000] rpy(deg)=[0.00 0.00 0.00] (auto: T_imu_link_lidar unavailable)
[extrinsic] source=config t=[0.000 0.000 0.000] rpy(deg)=[0.00 0.00 0.00] (share frame 'lidar')
```

- `source=` 报**实际来源**（`tf` / `config`），不是配置里写的模式；括号里给依据。
- 数值 `%.3f`；rpy 用 `eulerAngles(2,1,0)`（与现有 `[FLIO2] extrinsic(used)` 日志一致）。
- 失败路径（`tf` 缺失、未知值）打印 ERROR 后初始化失败。

### 配置

| 文件 | `source` | 备注 |
|---|---|---|
| `ros1_ws/.../config/default.yaml` | `auto` | 实机出厂 |
| `ros1_ws/.../config/simulation.yaml` | `config` | 仿真可复现 |
| `ros2_ws/.../config/default.yaml` | `auto` | 实机 |
| `ros2_ws/.../config/simulator.yaml`、`simulator_localization.yaml` | `config` | 仿真可复现 |
| `ros2_ws/.../config/livox.yaml`、`vanjee722.yaml` | `auto` | 真实雷达/实机 |

- ROS2 `default.yaml`：删除 `mapping.extrin_calib.lidar_imu_t/r`（解析器不再读），保留 `camera_lidar_*`。
- 注释写明三值含义与"启动时定一次"。

## 兼容与影响

- 老现场配置（无 `source`）= `auto` = 老行为。
- 但"统一"对 ROS1 是行为变化：分 frame 且 TF 可用的实机上，建图前端从"配置值"变为"TF 值"
  （这是本次要修的不一致）。共轴同 frame（如 AO7）不查 TF，行为不变。
- ROS1 `tf` 模式在 TF 缺失时不再启动（新语义，只影响显式写 `tf` 的配置）。
- ROS2 `config` 模式即使有旧 TF 也不采用。

## 验证

- 核心 standalone 全量：共享头单测（从 ROS2 迁移 + 扩展）、LIVO 测试改为"extrin_calib.lidar_imu_* 不读"、
  既有套件（既有失败单列）。
- ROS2：`colcon test`；e2e 四场景（`auto` 无 TF / `auto` 有 TF / `config` 有 TF 必须忽略 /
  `tf` 无 TF 必须失败）+ 日志行断言。
- ROS1：melodic 容器全量编译 + 既有测试；节点三种 `source` 的启动日志与 override 生效
  （用 `static_transform_publisher` 造 TF）。
- 不部署、不出包。

## 实现者的决定（未与用户逐条讨论）

1. 键名 `global.extrinsics.source`，值 `auto|tf|config`（与"外参唯一位置"一致）。
2. `tf` 缺失 / 未知值 = 初始化失败。
3. 启动窗口 3 s（沿用 ROS2 现状）。
4. 共享 YAML 头放在核心（`slam_core/extrinsic_yaml.h`），替代 ROS2 本地实现。
5. 启动后冻结（"悄悄变"比"报错"更难查）。
6. 同 frame 视为配置来源（TF 必然 identity）。
7. `init_z` / `bbs_mount_r` 在 `auto`/`tf` 下仍是"TF 有则用、没有则配置/默认"。
