# 建图 / 定位配置键名对齐（以定位命名为准）— 设计

日期：2026-12-10　状态：设计已定稿（待用户批准后出实施计划）；不部署、不出包

## 背景

同一个意思的参数，建图和定位两边键名不一样，有的名字几乎一样但意思不同：

| 概念 | 建图（`mapping.frontend` / `global.input`） | 定位（`localization.planar` 等） | 问题 |
|---|---|---|---|
| 地面/姿态约束 | `planar_lock_enable`(bool) + `ground_follow_z`(bool) | `mode: none / lock_zrp / ground_plane / …` | 一个是两个布尔开关，一个是枚举 |
| 目标高度 | `planar_lock_z`（≤0 用 `init_z`） | `z` | 同义不同名 |
| 传感器离地高度 | `init_z` | `sensor_height` | 同义不同名 |
| 锁 roll/pitch | `planar_lock_roll_pitch`（锁状态的 roll/pitch） | `lock_roll_pitch`（给匹配器的猜测是否带地图倾斜量） | **同名不同义** |
| IMU 静止标定样本数 | `imu_init_samples`（别名 `imu_init_num`） | `motion_prior.imu_calib_samples` | 同义不同名 |
| 轮速差分窗口时距 | `wheel_min_span` / `wheel_max_span` | `motion_prior.odom_vel_min_span` / `odom_vel_max_span` | 同义不同名 |

建图侧这些键今天还能出现在三处（`mapping.frontend`、`global.input`、根节点，按这个顺序查找）。

现场背景：出厂配置里建图不锁地面（`planar_lock_enable` 默认 false、`init_z` 默认 0），定位默认 `lock_zrp`
（footprint 贴 z=0、车体在安装高度）。底图的地面因此不在 z=0 / 局部翘曲，定位只能改 `none` 去迁就地图。

## 用户口径（已确认）

1. **两边分别配置**，不合并成一个键；值可以不同。
2. **键名对齐到定位侧的名称**（`planar.mode` 等），便于理解。
3. 地面约定：**地面在 z=0，footprint 坐标系**。
4. 没有坡道用 `lock_zrp`，有坡道用另一个枚举值。
5. **`sensor_height` 按 TF 推导**（它是安装外参的一部分：`base_footprint ← 传感器` 的平移 z）；
   没有 TF 时才用配置值。

## 目标

1. 建图侧改用定位侧的键名与枚举值：`planar.mode`（`none | lock_zrp | ground_plane`）、`planar.z`、
   `planar.sensor_height`。
2. 建图侧删除同义旧键：`planar_lock_enable`、`planar_lock_z`、`planar_lock_roll_pitch`、`ground_follow_z`、
   `init_z`；不做新旧位置回退。
3. 其它同义不同名的两组，建图侧改成定位侧的名字：
   `imu_init_samples` → `imu_calib_samples`（别名 `imu_init_num` 一并删除）；
   `wheel_min_span` / `wheel_max_span` → `odom_vel_min_span` / `odom_vel_max_span`。
4. 出厂配置里每份 yaml 的建图模式与定位模式取同一个值（见"配置"）。

## 非目标

- 不改定位侧任何键名、含义、行为：`localization.planar.*`（含 `lock_roll_pitch`、`tilt_*`、
  `mount_lock`、`scan_plane`）、`localization.motion_prior.*` 原样保留。
- 不改两侧 `ground_plane` 各自的算法行为（两边机制不同，见"语义"）。
- 不改 `gravity_align`、`flat_z_max`、`ground_*`（`ground_vz_sigma` / `ground_min_range` /
  `ground_max_range` / `ground_min_height`）——它们是建图地面估计器自己的参数，定位侧没有同义项。
- 不迁移现有地图；不出包、不装机。
- 不处理 `global.input` 这个别名层本身（只保证这次涉及的键不再从那里读）。

## 语义

### 建图：`mapping.frontend.planar.*`（新）

| 键 | 取值 | 行为 |
|---|---|---|
| `mode` | `lock_zrp` | 每帧 `z := planar.z + planar.sensor_height`、`v.z = 0`、roll/pitch 换回首帧平地姿态（保留 yaw）。即现有 `planar_lock_enable` + `planar_lock_roll_pitch: true` 的行为。平地假设，坡道被压平 |
| | `ground_plane` | 现有 `ground_follow_z: true` 的行为：估计脚下地面法向，约束"沿地面平行移动"（`n·v = 0`，软量测）。保留坡度；不锁高度 |
| | `none` | 不约束 |
| | 其它（含 `mount_lock` / `scan_plane` / 拼错） | 解析报错，建图前端 init 失败（不静默当作 `none`） |
| `z` | double，默认 `0.0` | footprint 相对脚下地面的目标高度 |
| `sensor_height` | double，默认 `0.0` | 传感器（IMU body）离地高度。**有 TF 时不用这个值**，由 ROS 层按 TF 推导后注入（见下） |

初始化（所有模式）：IMU body 初始世界 z `= planar.z + planar.sensor_height`（取代原来的 `init_z`）。

#### `sensor_height` 的来源：TF 推导，配置值只做无 TF 时的兜底

它是安装外参的一部分（`base_footprint ← 传感器` 的平移 z），**随机型变，不能写成常量**
（BP6 实机 URDF 是 1.044，仿真 URDF 是 0.968，14003AO7 的文档记录是 0.914）。

- TF 可用：ROS 层取 `base_footprint ← 传感器` 的平移 z，注入 `mapping.frontend.planar.sensor_height`，
  覆盖 yaml 里的值。
  - ROS1：写进启动时生成的那份生效配置（出厂默认 + 现场覆盖 + TF 推导值；TF 推导值优先级最高）。
    定位侧本来就是这么拿高度的（`slam_algorithm.cpp` 用 `baseFootprintLidar()` 给初始位姿的 z）。
  - ROS2：写进它本来就有的 override yaml。**改两处现状**：现在写的是根节点 `init_z: base←imu 的 z`，
    改写到 `mapping.frontend.planar.sensor_height`；现在只在 imu/lidar 两帧不同时才写 override，
    而 `sensor_height` 的注入**与两帧是否同帧无关**（BP6 这类共轴机型两帧相同，照样要注入）。
- TF 不可用（没有 `/tf` 的离线包）：用 yaml 里的 `planar.sensor_height`（出厂 0.0 = 与旧行为一致，从 z=0 起算）。
- 启动日志打一行：`[planar] sensor_height=1.044 (TF base_footprint<-lidar)` 或 `(config)` / `(none)`。
- 核心只读配置，不查 TF（TF 只存在于 ROS 层）。

**生效范围**：只有 `fast_lio2_frontend` 施加这些约束。`fast_livo2_frontend` 有自己的解析器、不读这些键
（ROS2 `default.yaml` 用的就是 LIVO —— 那份配置里的建图 planar 键只是命名占位，运行时不生效）。
`point_lio_frontend` 与 fast_lio2 共用解析器但不施加约束：`mode` 不是 `none` 时解析报错，不静默忽略。

**手持建图**：`planar.mode: none`（前端不锁——设备会俯仰、离地高度会变，`lock_zrp` 和 `ground_plane`
的前提都不成立）**＋ 现有的后端地面位姿图** `map_manager.ground_posegraph_enable: true`：保存地图前
`applyGroundPosegraph()`（`slam_core/ground_posegraph.h`）用 z-only 位姿图把地面锁到 z=0（只修 z，
不动 xy/yaw）。ROS2 `livox.yaml`（手持采图仪）已经是这个配置；本设计不新增能力，也不改这个开关。
车载建图用 `lock_zrp`，前端已经保证地面在 z=0，不需要开它。

`mode: lock_zrp` 且 `planar.z + planar.sensor_height <= 0`：解析报错（无 TF 又没在配置里给高度）。
否则车体被锁在 z=0，地面落在"−安装高度"，与定位的 `lock_zrp`（车体在安装高度）差一个安装高度。

### 定位：`localization.planar.*`（不变）

`mode: lock_zrp` 把车体锁在"`z` + 安装高度"、roll/pitch 锁死；`ground_plane` 用车体系地面拟合对齐姿态并
贴到地图地面；`none` 不约束。`sensor_height` 仅 `scan_plane` 用（0 = 首帧自动标定）。

### 两组改名（建图侧，行为不变）

| 旧键 | 新键 | 默认 | 含义 |
|---|---|---|---|
| `imu_init_samples`（别名 `imu_init_num`） | `imu_calib_samples` | 20 | IMU 静止初始化样本数 |
| `wheel_min_span` | `odom_vel_min_span` | 0.10 | 轮速差分窗口最短时距 (s) |
| `wheel_max_span` | `odom_vel_max_span` | 0.20 | 轮速差分窗口最长时距 (s) |

## 键位

- 建图：`mapping.frontend.planar.{mode, z, sensor_height}`；`mapping.frontend.imu_calib_samples`、
  `mapping.frontend.odom_vel_min_span`、`mapping.frontend.odom_vel_max_span`。
  这些键只从 `mapping.frontend` 读，不再从 `global.input` / 根节点找。
- 定位：不变。

## 配置（7 份出厂 yaml）

| yaml | 建图 `mapping.frontend.planar` | 定位 `localization.planar.mode` | 说明 |
|---|---|---|---|
| ROS1 `default.yaml` | `mode: lock_zrp`, `z: 0.0`, `sensor_height: 0.0` | `lock_zrp`（不变） | 实机由 TF 推导（BP6 实测 1.044）；`sensor_height` 只是无 TF 时的兜底 |
| ROS1 `simulation.yaml` | `mode: ground_plane` | `ground_plane`（不变） | 仿真有坡 |
| ROS2 `default.yaml` | `mode: ground_plane` | `ground_plane`（不变） | 过坡机型。这份 yaml 选的是 `fast_livo2_frontend`，建图 planar 键对它不生效——**只对齐名称**（已确认） |
| ROS2 `simulator_localization.yaml` | `mode: ground_plane` | `ground_plane`（不变） | 仿真有坡；传感器高度由仿真的 TF（URDF）给出 |
| ROS2 `livox.yaml` / `simulator.yaml` / `vanjee722.yaml` | `mode: none` | （未配置 / 代码默认） | 保持今天的建图行为（两个开关都是关的）。`livox.yaml` 是手持采图仪配置：靠 `map_manager.ground_posegraph_enable: true` 在保存时把地面锁到 z=0 |

所有 yaml：删除旧键（`init_z`、`ground_follow_z`、`planar_lock_enable`、`planar_lock_z`、
`planar_lock_roll_pitch`、`imu_init_samples`、`wheel_min_span`、`wheel_max_span`）。

## 影响

- ROS1 出厂：建图从"不锁"变成 `lock_zrp` → **新建的图**地面在 z=0 且水平，定位 `lock_zrp` 可以直接用；
  现有地图不变（地面不在 0 的旧图仍需 `none`）。
- 有坡道的站点：建图、定位分别把 `mode` 改成 `ground_plane`（两边各自改，出厂默认不替他们决定）。
- 现场配置里若还写着旧键：不读取；建图解析器打一条 WARN 指出旧键已废弃、新键是什么。

## 验证

- 单测（先红后绿）：
  - 建图配置解析：新键读到；三处旧键都不读；枚举外的值报错；`lock_zrp` 且高度 ≤ 0 报错；
    初始 z = z + sensor_height；两组改名键生效；`point_lio_frontend` 对非 `none` 报错。
  - 行为不变：`lock_zrp` 的逐帧约束 == 旧 `planar_lock_enable`；`ground_plane` == 旧 `ground_follow_z`；
    `none` 两者都不做。
  - 配置契约：7 份 yaml 都含新键、不含旧键；上表四份里建图模式 == 定位模式。
  - ROS1 注入：TF 给出的高度进入生效配置并覆盖 yaml 值；无 TF 时保留 yaml 值。
  - ROS2 注入：`test_extrinsic_override` 里"根节点 `init_z`"的断言改成
    `mapping.frontend.planar.sensor_height`；共轴同帧的配置也要注入高度。
- standalone 全量；ROS1 melodic 容器全量编译 + 既有测试；节点启动回显里打印建图 `planar.mode` 与
  `sensor_height` 的来源。
- ROS2：`colcon build` + `colcon test`；启动一次节点，确认 override yaml 里的
  `mapping.frontend.planar.sensor_height` 等于 TF 的高度、根节点不再有 `init_z`。

## 与 2026-12-09《外参来源显式化》设计的关系

那份设计（尚未实现）把"ROS2 往根节点写 `init_z`"写进了注入契约。本设计取代其中的 `init_z` 部分：
高度改写到 `mapping.frontend.planar.sensor_height`。两份设计谁后落地，谁按这个键名对齐。
`global.extrinsics.source`（auto / tf / config）落地后，`sensor_height` 的来源跟随同一个开关。

## 待用户确认

无。以下三条已确认（2026-12-10）：

- 手持建图：用现有的 `map_manager.ground_posegraph_enable`，本次不新增能力。
- ROS2 `default.yaml`（`fast_livo2_frontend`）：只对齐名称，这些键在 LIVO 下不生效即可。
- ROS2 `livox` / `simulator` / `vanjee722` 三份建图保持 `none`。

## 实现者的决定（未与用户逐条讨论）

1. 建图新块放在 `mapping.frontend.planar`（键名尾巴与定位的 `planar.mode` 一致；建图前端其它键都在
   `mapping.frontend` 下）。
2. 枚举外的值一律解析报错，不静默降级。
3. 定位侧完全不动，包括出厂配置没用到的 `mount_lock` / `scan_plane`。
4. 建图的 `planar_lock_roll_pitch` 不保留：`lock_zrp` 恒锁 roll/pitch（出厂一直是 true，行为不变）。
5. 旧键残留只 WARN 一条，不读取。
6. `gravity_align` / `flat_z_max` / `ground_*` 不改名。
7. `sensor_height` 的 TF 注入只走"配置文件"这一条路（ROS 层写进核心要读的那份 yaml），不给核心加
   运行时接口——核心保持"只读配置"。
8. ROS2 不再往根节点写 `init_z`（原来写的是 `base←imu` 的 z），改写到 `mapping.frontend.planar.sensor_height`。
