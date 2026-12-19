# 建图 / 定位配置键名对齐（以定位命名为准）— 设计

日期：2026-12-10　状态：**已实现并通过整条分支审查**（提交 `1b7d46eb` `1c546b12` `8dec3d69` `e267e838` `c3279f89` `820e3fd7`
`7208dab6` `565ea3fd` 及评审后修复 `b7d62b83` `b80437d4` `8a21ec32`，验证见文末）；未部署、未出包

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
| `mode` | `lock_zrp` | 每帧 `z := planar.z + planar.sensor_height`、`v.z = 0`、roll/pitch 换回首帧平地姿态（保留 yaw）。即现有 `planar_lock_enable` + `planar_lock_roll_pitch: true` 的行为。平地假设，坡道被压平。没有可用高度时告警并按 `none` 处理（见下） |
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
`point_lio_frontend` 与 fast_lio2 共用解析器但不施加约束：`mode` 不是 `none` 时 `init` 失败，不静默忽略。

**手持建图**：`planar.mode: none`（前端不锁——设备会俯仰、离地高度会变，`lock_zrp` 和 `ground_plane`
的前提都不成立）**＋ 现有的后端地面位姿图** `map_manager.ground_posegraph_enable: true`：保存地图前
`applyGroundPosegraph()`（`slam_core/ground_posegraph.h`）用 z-only 位姿图把地面锁到 z=0（只修 z，
不动 xy/yaw）。ROS2 `livox.yaml`（手持采图仪）已经是这个配置；本设计不新增能力，也不改这个开关。
车载建图用 `lock_zrp`，前端已经保证地面在 z=0，不需要开它。

`mode: lock_zrp` 且 `planar.z + planar.sensor_height <= 0`（无 TF 又没在配置里给高度）：**打一条醒目告警，按 `none`
处理，不挡启动**。照锁会把车体锁在 z=0、地面落在"−安装高度"，与定位的 `lock_zrp`（车体在安装高度）差一个安装高度，
所以不能照锁。

> 设计初稿写的是"解析报错"。实施时在 ROS1 容器里实测（2026-12-10）：`SlamPipeline::init` 一启动就把配置的模块
> 全部创建一遍、与启动模式无关，建图前端解析失败 → `init failed: configured module(s) could not be created:
> frontend=fast_lio2_frontend` → **整条 pipeline（连定位）起不来**；没有 TF 的环境（单测、离线回放、没有 footprint
> 帧的车型、TF 比 SLAM 晚到）用出厂配置就起不了节点。用户据此决定改成"告警 + 降级为 none"。
> 代价：这类环境下建图与改动前一样不锁地面，要靠日志发现——`[FastLio2 Config] WARN: ... 按 none 处理` 和
> `[planar] sensor_height=config (TF ... unavailable)` 两行。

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
- 没有 TF 高度的环境（出厂建图 `lock_zrp`）：建图告警并按 `none`（与改动前一样不锁地面），节点照常启动、定位不受
  影响；日志有 `[FastLio2 Config] WARN: … 按 none 处理` 和 `[planar] sensor_height=config (TF … unavailable)`
  两行可查。要锁地面：修好 TF，或在建图配置里给 `mapping.frontend.planar.sensor_height`。
- 现场配置里的旧键不再生效（按出厂值走）：升级前要按对照表改名（见 `docs/runbooks/ros1_deploy_runbook.md` §17）。
- 现场配置里若还写着旧键：不读取；建图解析器打一条 WARN 指出旧键已废弃、新键是什么。

## 验证

- 单测（先红后绿）：
  - 建图配置解析：新键读到；三处旧键都不读；枚举外的值报错；`lock_zrp` 且高度 ≤ 0 告警并降级为 `none`；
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

无。以下四条已确认（2026-12-10）：

- 手持建图：用现有的 `map_manager.ground_posegraph_enable`，本次不新增能力。
- ROS2 `default.yaml`（`fast_livo2_frontend`）：只对齐名称，这些键在 LIVO 下不生效即可。
- ROS2 `livox` / `simulator` / `vanjee722` 三份建图保持 `none`。
- `lock_zrp` 没有可用高度时：告警并按 `none`，不挡启动（容器实测整条 pipeline 会起不来之后改定，见"语义"一节）。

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

## 实施记录与验证（2026-12-10，inline 执行）

### 提交（`master`，本地）

| 任务 | 提交 | 内容 |
|---|---|---|
| 1 | `1b7d46eb` | 建图侧改名：`imu_calib_samples`、`odom_vel_min_span` / `odom_vel_max_span`；旧键告警 |
| 2 | `1c546b12` | `mapping.frontend.planar.{mode, z, sensor_height}`；删 5 个旧键；消费点；`point_lio` 拒绝非 `none` |
| 3 | `8dec3d69` | ROS2：按 TF 注入 `sensor_height`，不再写根节点 `init_z` |
| 4 | `e267e838` | ROS1：按 TF 注入生效配置 |
| 追加 | `c3279f89` | **计划外**（用户决定）：`lock_zrp` 没有可用高度 → 告警 + 按 `none`，见"语义"一节 |
| 5 | `820e3fd7` | ROS1 出厂 yaml（`default.yaml` / `simulation.yaml`）+ 配置契约测试 |
| 6 | `7208dab6` | ROS2 出厂 yaml（5 份）+ 配置契约测试 |
| 7 | `565ea3fd` | runbook §17、两份设计文档的实施说明 |
| 评审 1 | `b7d62b83` | 核心解析加固：非有限值（`.nan` / `.inf`）、`planar` 块形状不对、放错位置 |
| 评审 2 | `b80437d4` | ROS1：只用真正的 footprint TF（回退估算不注入）；`engine/sensor_height.h`；高度范围 0.05 ~ 5 m |
| 评审 3 | `8a21ec32` | ROS2：`core_override_check.hpp` + 单测；高度范围 0.05 ~ 5 m |
| 评审 4 | 文档提交 | yaml 注释更正、runbook §17 补充、本节 |

### 与设计初稿的其它偏差

1. `z` / `sensor_height` 写成非数字或非有限值（`nan` / `inf` / `.nan` / `.inf` / 文字 / 空）时解析报错并**指明键名**
   （原解析器吞掉异常、静默返回失败）。注意 yaml-cpp 0.7 能解开 YAML 原生的 `.nan` / `.inf` / `-.inf`（不带点的
   `nan` / `inf` 才抛异常；它的 emitter 输出非有限 double 用的就是带点的写法），所以核心自己加了 `isfinite` 守卫；
   用例 `NonNumericPlanarValuesFailToParse` 把两种写法都钉住。
2. ROS2 高度取的是 `TF base_footprint ← imu_frame`（核心状态原点是 IMU body），不是 `body_frame`（多为 `base_link`，
   不在地面上；以前写的 `init_z` 取的正是 `body_frame ← imu`）。`writeCoreOverride` 写完会校验（能解析、要注入的键在、
   值对；`core_override_check.hpp`），高度写不进去（行内写法的配置）时退回只含外参的版本。文本注入只保证"仓库里那种
   块风格"（键名不带引号、冒号紧跟键名、行首无 BOM / 文档标记）；其它写法可能造出重复键或非法 YAML，靠这道校验兜底。
3. ROS1 高度 = (`footprint ← lidar`) · (`imu ← lidar`)⁻¹ 的 z（`engine/sensor_height.h`；外参是默认的单位阵时就是
   `base_footprint ← lidar` 的 z），**只用真正的 footprint TF**：`baseFootprintLidar()` 在没有 `base_footprint` 帧时会
   退回 "base_link ← lidar + 0.07" 的估算，那个写死的 7 cm 可以沿用去换算位姿（输入/输出互逆），但不当作离地高度。
   基底就是生效配置文件时先写 `.tmp` 再改名。
4. ROS2 `simulator_localization.yaml` 的建图按配置表从"事实上的 `none`"变成 `ground_plane`。
5. 已知限制：高度只在节点启动时推导一次（之后切建图重建核心，读的还是启动时写的那份配置）。BP6 整栈重启实测
   `robot_state_publisher` 比 SLAM 早约 6 s 起，SLAM 构造时 TF 已在；TF 没赶上时建图按 `none`，日志两行可查。
6. `planar` 块的形状不对（标量 / 序列）→ 报错并指明键（不处理的话外层 catch 吞掉异常文本，现场只看到 `init failed`）；
   放错位置（`global.input.planar`、根节点或根节点 `frontend` 下的 `planar`）→ 不读，但告警指出该放哪。空块按默认。
7. 可注入的高度范围是 0.05 ~ 5 m（两侧同一组数）：更小的正值是 URDF 画错，注入后会绕过核心 "<= 0 按 `none`"的保护，
   把车体锁在 ~0；上界防 TF 接错帧。范围外的值不注入，日志说明。
8. `localization.use_lio_relative: true` 时 `SlamPipeline` 会用同一份配置再建一个前端，此时
   `mapping.frontend.planar.mode` 也会约束定位期间的 LIO 来源（出厂为 `false`，不受影响）。

### 验证

| 环境 | 结果 |
|---|---|
| 核心 standalone 全量 | 57 个测试程序、477 个用例通过（比基线多 23 个，即本次新增）；唯一失败的 `test_grid_map_generator`（3 个用例）是基线就有的；`test_localization_debug_state` 在该环境缺宏编不过（既有）。本次相关：`test_mapping_frontend_config` 28、`test_lidar_ground` 9、`test_lidar_wheel_fusion` 2、`test_ieskf_planar` |
| ROS1 melodic 容器全量（x86 构建机） | 全量编译通过；`test_site_config` 43、`test_mapping_frontend_config` 28、`test_localization_debug_state` 5、`test_mapping_sanity` 13 等全过；4 个含 fast_lio2 头文件的测试因容器缺 `fmt/format.h` 编不过（既有）。节点（切建图三种场景）：无 TF → 照常启动，`[planar] sensor_height=config (TF base_footprint <- lidar unavailable)` + 降级告警 + `[FLIO2] planar mode=none z=0 sensor_height=0`，`mode 1 -> ok`；有 TF（static `base_footprint ← lidar` z=1.044）→ `[planar] sensor_height=1.044 (TF base_footprint<-lidar)`、`[FLIO2] planar mode=lock_zrp z=0 sensor_height=1.044`，生效配置里 `sensor_height: 1.044`；只有 `base_link ← lidar` 的 TF → 回退估算不注入，日志写明原因，建图按 `none` |
| ROS2（Humble，`colcon build` + `colcon test`） | 37 tests，0 errors，0 failures（`test_extrinsic_override` 32）。起节点 7 个场景：`vanjee722.yaml` + TF z=0.968 → override 里 `planar.sensor_height` 原地替换为 `0.968000`、`[FLIO2] planar mode=none z=0 sensor_height=0.968`；`simulator.yaml` + 两条 TF → 外参与高度（IMU 帧 0.900）写进同一份 override；无 TF → 不写 override、日志 `config`；TF 给 −0.3 或 0.03 → 不注入、日志给出 0.05 ~ 5 m 的范围；`lock_zrp` 副本：有 TF → `planar mode=lock_zrp ... sensor_height=0.968`，无 TF → 照常启动、告警、按 `none`；`planar` 是行内写法（高度写不进去）→ 保留外参、放弃高度并打 ERROR |
| 出厂 yaml 叶子核对 | 7 份相对改动前逐叶子对比：只删旧键、改名（值不变）、新增 `planar.{mode, z, sensor_height}`；**0 个叶子改值** |

现场配置巡查（2026-12-10，只读）：14003AO3 有 `imu_init_samples: 400`、14003AO7 有 `planar_lock_enable: true` +
`planar_lock_z: 0.0`，升级前要按 `docs/runbooks/ros1_deploy_runbook.md` §17 处理；14003BP6 无旧键；14004361 / 14004861 没有现场配置文件。

### 评审后修复（2026-12-10，整条分支的独立审查之后）

审查结论：无 Critical；4 个 Important、若干 Minor。每条都先对照代码核实再处理：

| 审查意见 | 核实 | 处理 | 提交 |
|---|---|---|---|
| ROS1 把 `baseFootprintLidar()` 的 "base_link + 0.07" 回退估算当成 TF 高度注入，日志还写 `(TF …)` | 成立，容器里复现（只给 `base_link ← lidar` 的 TF：注入 0.974 + 0.07 并锁上） | 回退估算不注入，日志如实写明；`baseFootprintLidarIsFallback()` | `b80437d4` |
| YAML 原生的 `.nan` / `.inf` 能通过解析，非有限值进状态 | 成立（本文件此前"yaml-cpp 不解 nan/inf"的说法只对不带点的写法成立） | `readDouble` 加 `isfinite` 守卫；用例补全两种写法 | `b7d62b83` |
| `planar` 块是标量 / 序列时静默失败；放错位置（`global.input.planar` 等）静默不读 | 成立 | 形状不对报错并指明键；放错位置告警指出该放哪 | `b7d62b83` |
| ROS 层纯逻辑没有自动化测试 | 成立 | ROS2：校验函数抽成 `core_override_check.hpp`（5 个用例）；ROS1：高度公式与范围抽成 `engine/sensor_height.h`（3 个用例）；节点级补 4 个场景 | `8a21ec32` `b80437d4` |
| 7 份 yaml 注释"地面锁在 z = planar.z"语义写反 | 成立（`planar.z` 是 footprint 的高度，地面在 z = 0） | 改正 | 文档提交 |
| runbook 对 `planar_lock_z` 的说法自相矛盾 | 成立 | 改正（旧键 = 新的 `z + sensor_height`，一般直接删） | 文档提交 |
| 实施计划正文仍是旧口径 | 成立 | 顶部提示 + Global Constraints / Review Focus 3 改正 | 文档提交 |
| 高度下限太松（`> 0`） | 成立（极小的正值能绕过核心的降级保护） | 两侧统一 0.05 ~ 5 m | `b80437d4` `8a21ec32` |
| `.tmp` 写失败不清理；生效目录存在但不可写时不退回 `/tmp` | 成立 | 已修 | `b80437d4` |
| 文本注入对带引号键 / 冒号前空格 / BOM / 文档标记不保证 | 成立（探针复现：会追加第二个 `mapping` 或产出非法 YAML） | **不扩展解析器**：这些写法仓库里没有，节点写完的校验已证明能把它们全部拒绝；头文件注释写明边界，用例钉住 | `8a21ec32` |

未采纳（保持现状，理由）：

- ROS2 的 `base_footprint` 帧名写死（ROS1 是 `base_frame` 参数可配）：目前没有机型用别的名字；需要时再加
  `global.frames.footprint_frame`。
- 生成的生效文件不清理：既有行为（按 pid 命名，`/dev/shm` 重启即清）；这次只是多了"有 TF 的车型也会留一份"。
- 降级后 `planar_z` / `planar_sensor_height` 原样保留：出厂是 0 + 0，与旧行为一致；只有显式写了负的 `planar.z` 才会从负高度起算。
- `materializeEffectiveConfig` 的非原子写、解析器外层 catch 吞掉**其它键**的异常文本、同一个 `Config` 重复解析沿用旧值：
  既有问题，不在本次范围（后两条值得单独立项）。
- 2026-12-06 轮速融合设计文档里的旧键名：加了一条键名更新说明，正文不改（算法与实测记录仍然有效）。
