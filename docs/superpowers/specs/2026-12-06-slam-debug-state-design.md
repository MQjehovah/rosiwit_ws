# `/slam/debug/state` 调试状态 + 现场配置覆盖 + debug_hmi 插件 — 设计

日期：2026-12-06　状态：已实现（见文末"验证"）；**尚未部署到任何设备**

## 背景

- `/slam/debug/loc_stats` 是一行压缩 JSON：键名缩写（`fit`、`tratio`、`canchor`）、布尔是 0/1、状态是数字，现场没法直接看。
- 包里的 `default.yaml` 是出厂默认，随版本覆盖。现场调参（14004361 有 15 处）只能直接改安装目录里的 `default.yaml`，
  每次升级都要人工做三方合并，合错就丢调参。

## 一、`/slam/debug/state`

### 决定（均为实现者的默认决定）

| 事项 | 决定 | 理由 |
|---|---|---|
| 话题名 | `/slam/debug/state`，**移除** `/slam/debug/loc_stats` | 仓库里没有程序订阅旧话题；不留兼容别名 |
| 类型 / 频率 | `std_msgs/String`，1 Hz，有订阅者且 `global.debug_publish` 为 true 才发 | 与原话题相同；几 KB/s |
| 格式 | 2 空格缩进；键名带单位的英文全称；枚举用单词；布尔 `true/false`；数字最多 3 位小数、去掉尾零；非有限值 → `null` | 人可读，同时仍是合法 JSON |
| 开关的口径 | 报**实际生效**的值，不照抄配置 | 例：`maintainer.enabled` 这个配置键核心根本不读 |
| JSON 生成 | 核心提供 `slam_core/debug_json.h`（写入器 + 把压缩 JSON 重新缩进），核心与 ROS 层共用 | 格式只有一份实现；纯函数可单测 |
| 分层 | 核心给 `{localization, mapping}` 一整块；ROS 层写顶层（stamp/mode/map/tracking/features/config）后把它并进来 | 各管各的来源，接口只有 `debugStatsJson()` |

### JSON 结构（契约，v1）

```jsonc
{
  "stamp": 1796487345.596,              // ROS 时间 (秒)
  "mode": "localization",               // idle | mapping | localization (核心流水线模式)
  "map": "1122地图终版",                 // 当前地图名
  "tracking": {                          // 跟踪线程 (跑激光-惯性里程计) 最近 1 秒; 第一个窗口结算后才有
    "overloaded": false,                 // 丢帧或积压到容量 1/4
    "dropped_frames": 0,
    "backlog": 3, "backlog_capacity": 512, "backlog_peak": 7,
    "core_lock_wait_ms": 0.4,           // 本秒合计 (等核心锁 = 别的线程占着核心)
    "core_lock_wait_ms_max": 0.2,
    "busy_ms": 18.3, "busy_ms_max": 9.1, // 处理耗时 (含被抢占)
    "cpu_ms": 15.2,                     // 本线程真正用到的 CPU; busy 远大于 cpu = 抢不到 CPU
    "imu_processed": 200, "lidar_processed": 10
  },
  "features": {                          // 接口层生效的功能
    "elevator_2d": "amcl",              // none | amcl
    "absolute": true, "visual_odom": false
  },
  "config": {                            // 这台机器实际生效的配置 (见第二节)
    "factory_defaults": "/opt/ros/melodic/share/rosiwit_slam_ros1/config/default.yaml",
    "site_config_location": "/opt/xzrobot/config/rosiwit_slam",
    "site_state": "applied",            // none | applied | invalid
    "site_file": "/opt/xzrobot/config/rosiwit_slam/config.json",
    "overrides_applied": 15,
    "unknown_keys": ["..."],            // 出厂默认里没有的键 (可能有拼写错误); 空则省略
    "rejected_keys": ["..."],           // 类型不相容、没有应用的键; 空则省略
    "ignored_files": ["..."],           // 同目录下被忽略的其它候选文件; 空则省略
    "error": "...",                     // 现场文件解析失败的原因; 没有则省略
    "effective_config": "/dev/shm/rosiwit_slam/config.effective.5576.yaml"
  },
  "localization": {                      // 核心定位流水线 (建图模式下为 {} 或占位值)
    "status": "LOCALIZED",              // INIT | LOCALIZED | LOST
    "pose": { "x_m": 1.2, "y_m": 3.4, "z_m": 0, "yaw_deg": 91.2 },
    "switches": {                        // 实际生效值
      "session_submap": true,           // localization.session_map.enabled
      "submap_bridge_active": false,    // 桥接请求，实际目标见 match.target_source
      "self_update": true,              // 配了地图维护器且不是影子模式
      "self_update_shadow": false,
      "map_maintainer": "overlay",      // none | overlay | ...
      "corridor_relock": true, "corridor_blocks_map_write": true, "corridor_base_only": true,
      "dynamic_removal": false,
      "pose_fusion": "eskf",            // direct | eskf
      "relocalizer": "fpfh_ransac", "absolute": true
    },
    "match": {
      "fitness": 0.934, "fitness_base": 0.912,   // 当前帧匹配度 / 最新有效的纯底图支撑，缺失或过期为 null
      "visible_points": 15234, "correspondences": 14000, "inliers": 13120,
      "static_support": 0.81,           // 位姿被已确认结构支撑的比例
      "degenerate": false,
      "trans_ratio": 0.42,              // 平移可观测性 (越小越退化)
      "trans_weak_dir": [0.98, -0.2], "trans_sigma_axis_m": 0.35,
      "target_source": "working_map",   // working_map | joint
      "target_points": 2598320, "session_map_points": 0
    },
    "corridor": {
      "state": "Corridor",              // Normal | Suspect | Corridor
      "in_long_corridor": true, "base_only_target": true,
      "axis_travel_m": 12.3, "since_anchor_m": 3.2
    },
    "anchor": { "reanchor_valid": true, "weak_streak": 0, "ok_streak": 34 },
    "fusion": {                          // 位姿融合诊断: accepted / rejected_* / relative_* / absolute_updates /
      "accepted": 120                   // gain_* / applied_* / last_* / dir_gain_* 等, 见 localization_pipeline.cpp
    },
    "map_update": {
      "events": { "save_requested": 12, "save_ok": 12, "save_failed": 0, "last_save_error": "",
                  "flushed_keyframes": 12, "settled_on_leaving": 0, "settled_on_anchor": 5,
                  "settled_on_session_end": 0, "settled_on_map_switch": 0,
                  "grid_ok": 3, "grid_failed": 0, "stale_jobs": 0, "map_generations": 1 },
      "map_version": { "geometry": 3, "weight": 5, "evidence": 7 }
    },
    "memory": {                          // 估算占用, 看趋势不看绝对值
      "model": { "points": 2598320, "meta_mb": 12.3, "points_mb": 124.7 },
      "store": { "points": 2598320, "points_mb": 124.7 },
      "maintainer": {}, "local_map": {}, "relocalizer": {}   // 各子系统 memStatsJson 的原样键值
    }
  },
  "mapping": { "keyframes": 123, "extend_session": true, "diverged": false }
}
```

约定：子系统不存在时对应对象为 `{}`；`null` 只表示"没有值 / 非有限"；核心给的状态块解析不了时输出 `"core_error"` 说明，顶层仍合法。

现场判断子图是否参与配准时，联合查看以下两项。`switches.submap_bridge_active` 表示跟踪线程是否请求子图桥接，`match.target_source` 表示匹配目标的来源。

| 桥接请求 | 目标来源 | 现场含义 |
| --- | --- | --- |
| false | working_map | 常规纯底图匹配 |
| true | working_map | 联合目标尚未就绪，或走廊强制使用纯底图 |
| true | joint | 使用工作图和会话子图联合匹配 |
| false | joint | 刚退出桥接，等待后台换回纯底图。这一帧的联合匹配分数不能用于认定已锚回底图 |

位姿、`match.fitness` 和目标来源随定位帧一起刷新。`match.fitness_base` 由后台独立发布，表示探测输入位姿的纯底图支撑。尚未采纳的候选优化分数不能替代它。切换跟踪段、底图目标版本变化或探测超时后，旧分数失效。出现 `null` 时先检查扫描是否持续到达、打滑和随车遮挡保护是否生效，再检查探测线程。

旧键名对照：`fit`→`match.fitness`、`on_submap`→`switches.submap_bridge_active`、`corridor`(数字)→`corridor.state`(单词)、
`ctravel`→`corridor.axis_travel_m`、`canchor`→`corridor.since_anchor_m`、`w_support`→`match.static_support`、
`tratio`→`match.trans_ratio`、`tweak_x/y`→`match.trans_weak_dir`、`sigma_axis`→`match.trans_sigma_axis_m`、
`session_map_size`→`match.session_map_points`、`evt`→`map_update.events`、`mem`→`memory`。

顺带修掉的问题：发布线程读 `debugStatsJson()` 原来不持 `core_mu_`（`resetCore` 换模块期间是竞态）；`map_merge.h` 的
`poseToMatrix` 与另一个头文件同名、两个头一起包含时歧义（库里恰好没有源文件同时包含）。

## 二、现场配置（随机器走，不随版本刷掉）

### 决定

| 事项 | 决定 |
|---|---|
| 位置 | `/opt/xzrobot/config/rosiwit_slam/` 下的 **`config.yaml` / `config.yml` / `config.json` 任选一个**（按此顺序取第一个存在的，其余的提示被忽略）；参数 `~site_config` 可指定别的文件或目录，设为空串 = 不用 |
| 格式 | YAML 或 JSON（JSON 是合法 YAML，同一个解析器 yaml-cpp） |
| 合并 | 深合并：两边都是映射就递归；其余**整体替换**（数组不合并） |
| 出厂默认里没有的键 | 照常写入（核心读缺失键时用的是代码里的缺省值，新键可能是有意加的），但打 WARN 提示可能有拼写错误 |
| 类型不相容 | "相容" = 按读取方（yaml-cpp）的转换规则，现场值能读成出厂值的类型（yaml-cpp 不区分带不带引号，`"0.4"` 与 `0.4` 等价）。不相容的键**不应用**（保留出厂值），打 ERROR；否则节点会在第一次读到它时抛异常 |
| 现场文件写坏了 | 节点照常启动，用出厂默认，打 ERROR；`/slam/debug/state` 的 `config.site_state` 为 `invalid` |
| 生效方式 | 出厂默认 ⊕ 现场配置 → 写成一份 YAML（`/dev/shm/rosiwit_slam/config.effective.<pid>.yaml`，建不出来退回 `/tmp/rosiwit_slam`）→ 核心和接口层都读它。没有覆盖时不生成文件，直接读出厂默认 |

实现：`ros1_ws/src/rosiwit_slam_ros1/src/engine/site_config.h`（无 ROS，可单测），在引擎 `loadInputConfig()` 最前面调用，
之后所有读取（引擎输入配置、核心 `init` / `resetForNewMapping`、接口层的电梯/绝对约束开关）自然都指向生效文件。

启动日志（`std::cout`，现场靠它确认"到底生效了什么"）：

```
[slam_algo] config: factory=<出厂默认> | site=<现场文件|(none)> state=applied|none|INVALID applied=15 unknown=0 rejected=0 -> effective=<实际读的文件>
[slam_algo] config: site key not in factory defaults (typo?): <键路径>
[slam_algo] config: site key rejected, factory value kept: <键路径>: expected <类型>, got <值>
[slam_algo] config: more than one site config file, ignored: <文件>
[slam_algo] config: site config is INVALID (<文件>): <原因> -> using factory defaults
```

### 14004361 的迁移（**未执行**，等设备空出来）

候选文件：`%LOCALAPPDATA%\Temp\opencode\deploy_14004361_1206\config.json`（15 项，由"设备现装配置 vs 出厂默认 (HEAD)"语义比对生成，
自检通过；`local_map.radius` 已与出厂默认相同故不在其中；上游已删的 `absolute.max_trans` 没写）。
步骤见部署手册 §11。

## 三、debug_hmi 插件

- 左栏「插件」新增 **SLAM 状态** 卡片（`/slam/debug/state`，默认不订阅，订阅后 1 Hz），可拖到画布。
- 内容自上而下：徽章（模式 / 定位状态 / 匹配度 / 长走廊 / 跟踪线程被打爆 / 建图发散）→ 位姿 → 开关指示 → 匹配度曲线（最近 3 分钟，
  没有值的秒数断开）→ 匹配明细 → 跟踪线程 → 建图 / 地图更新 / 内存 → 生效配置（含未知键、被拒的键）→ 可折叠的原始 JSON。
- 解析在 `src/ros/slamState.ts`（纯函数，显式逐字段映射；缺的段是 `undefined`，缺的数值是 `null`），卡片正文在
  `src/components/plugins/SlamStateBody.vue`（不往已有 580 行的 `PluginCard.vue` 里堆）。

## 非目标

- 不改任何定位/建图算法行为；不改 `/slam/info`（App 依赖的旧接口）。
- 不做配置的热加载（改了现场文件要重启节点）。
- 不给 HMI 加历史回放/落盘；不做建图栅格的耗时统计（另议）。
- ROS2 接口层不用 `debugStatsJson`，本轮不改。

## 验证

- ROS（x86 WSL，catkin）：新增 `test_debug_json` 19、`test_site_config` 28、`test_localization_debug_state` 5、`test_debug_state` 10，
  全部先看到失败再实现（`test_site_config` 里最后加的两条是对已实现功能的回归护栏：真实出厂默认 + 14004361 真实现场配置
  15 项全部生效；整份出厂默认经"叠加 → 重新生成 → 读回"后每个叶子值与预期完全一致）。
  `test_fitness_base_background` 4/4（它解析 `fitness_base` 的辅助函数随新格式更新）。
  全量结果见提交说明。
- HMI（Windows，Node 22）：`tests/slamstate.test.mjs` 42 项 + 原有 `ros`/`pcd`/`navgoal` 51 项全过；`vue-tsc --noEmit` 与生产构建通过。
- **没有验证到的**：话题在真机上的实际发布（需要设备）、HMI 连真机显示效果（只做了类型检查/构建/单测，没有在浏览器里对着真数据看）。
- 顺带发现并纠正的自身错误：
  - 我曾判定 `test_fitness_base_background` 的旧辅助函数"把 -1 读成 +1、测试空转通过"，这是数错键长的误判 ——
    旧函数对旧格式是正确的；真正出错的是我改出的新函数（偏移量差一位），已修正。
  - `ConcurrentWritesAndLockFreeReads`（`test_map_update_worker`）在全量并行时偶发失败：读线程在十几毫秒的窗口里
    一次都没被调度到。与本次改动无关（单独跑 20/20）；给用例加了有界等待（读线程至少读过一次再停，最多 5 s）。
