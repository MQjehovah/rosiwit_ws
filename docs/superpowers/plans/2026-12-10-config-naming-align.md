# 建图 / 定位配置键名对齐 实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

> **已执行完毕（2026-12-10）。照这份计划重跑之前先读文末《执行记录》**：正文保留的是设计初稿的写法，下面几处已被取代 ——
> 1) "`lock_zrp` 没有可用高度"现为**告警 + 按 `none`**，不再是"解析报错 / 返回 `false` / 建图前端启动报错"
>    （Global Constraints、Review Focus 3、Task 2 的 `LockZrpWithoutHeightFailsToParse` 用例、Task 5 Step 5 的预期）；
> 2) Task 5 Step 5 的"定位不受影响"是错的：解析失败会让整条 pipeline 起不来；
> 3) 整条分支审查后的修复（解析器加固、ROS1 回退估算不注入等）见设计文档的"评审后修复"一节。

**Goal:** 建图侧改用定位侧的键名（`mapping.frontend.planar.mode / z / sensor_height`、`imu_calib_samples`、
`odom_vel_min_span / odom_vel_max_span`），删掉同义旧键；`sensor_height` 由 ROS 层按 TF 推导注入。

**Architecture:** 核心的建图配置解析器（`parseFastLio2Config`）只从 `mapping.frontend.planar` 读新键，旧键只告警不读，
枚举外的值解析报错；建图前端的消费点按 `planar_mode` 分支，行为与旧开关一一对应。两侧 ROS 层各自把 TF 推导的
传感器离地高度写进核心要读的那份 yaml（ROS1 走生效配置，ROS2 走 override），核心不查 TF。定位侧不动。

**Tech Stack:** C++17 / Eigen 3.3（melodic）/ yaml-cpp / gtest；ROS1 Melodic（容器）、ROS2 Humble + colcon（本机）。

**Spec:** `docs/superpowers/specs/2026-12-10-config-naming-align-design.md`

## Global Constraints

- 两边**分别配置**：只改建图侧键名，`localization.planar.*`、`localization.motion_prior.*` 一个字符都不改。
- 建图只从 `mapping.frontend.planar` 读 `mode` / `z` / `sensor_height`；旧键 `planar_lock_enable`、`planar_lock_z`、
  `planar_lock_roll_pitch`、`ground_follow_z`、`init_z` 不读、不回退，只在解析时 WARN 一条并给出新键名。
- 枚举值只有 `none | lock_zrp | ground_plane`；其它值（含 `mount_lock` / `scan_plane` / 拼错）→ `parseFastLio2Config`
  返回 `false`。
- `mode: lock_zrp` 且 `planar.z + planar.sensor_height <= 0` → `parseFastLio2Config` 打一条醒目告警并按 `none` 处理
  （**执行中改定**：初稿是"返回 `false`"，容器实测会让整条 pipeline 连定位一起起不来，用户决定降级；见文末执行记录）。
- 所有模式下 IMU body 初始世界 z `= planar.z + planar.sensor_height`。
- `sensor_height` 是 `base_footprint ← 传感器` 的平移 z：ROS 层按 TF 推导后注入；**非正或非有限值不注入**；
  没有 TF 时核心用 yaml 里的值。
- 只有 `fast_lio2_frontend` 施加约束；`point_lio_frontend` 对非 `none` 的 `mode` init 失败；
  `fast_livo2_frontend` 不读这些键（ROS2 `default.yaml` 用它，那一份只对齐名称）。
- 不迁移现有地图；不部署、不出包、不推送。
- 工作区里有他人未提交的改动（导航、`ros1_ws/.../scripts/reflector_absolute_node.py`）：不碰、不带入提交。
  提交只按显式路径，从 Windows 侧执行：`cd E:\rosiwit_ws; git add -- <paths>; git commit --no-verify -F <msgfile>`
  （`msgfile` 为 UTF-8，首行形如 `refactor(config): ...`，正文中文）。
- 每个任务先写失败测试、看它红、再实现、看它绿、再提交。
- 验证脚本都在 WSL 的 `~/slam_tools/`，统一用 `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/<脚本>` 调用：

  | 脚本 | 用途 |
  |---|---|
  | `rs_sync_build.sh <相对 src/rosiwit_slam 的文件>... -- <测试目标>...` | 同步到 standalone 源码副本并编/跑指定测试（不同步直接编会跑到旧代码） |
  | `rs_full.sh` | 核心 standalone 全量（同步 + 全编 + 逐个跑） |
  | `cfgfull.sh` | ROS1 melodic 容器全量（编译 + 既有测试 + 节点启动回显） |
  | `wrapper_unit_test.sh ros2` / `ros1` | ROS 包里不依赖 ROS 的 gtest，本机 g++ 直编直跑 |
  | `ros2_colcon.sh` | ROS2 包在临时工作区 `~/ros2_verify` 编译 + `colcon test` |
  | `ros2_node_check.sh [yaml]` | 起静态 TF + ROS2 节点，看 `[planar]` 日志和 override yaml |
  | `ros1_planar_tf_check.sh` | 在容器里起静态 TF + ROS1 节点，看 TF 分支的注入结果 |
  | `yaml_leaf_diff.sh <yaml>...` | 出厂 yaml 相对 HEAD 的叶子 diff（删 / 增 / 改值） |

  （脚本源码备份在 `C:\Users\mqjeh\AppData\Local\Temp\opencode\slam_tools\`，丢了用其中的 `install_tools.sh` 重装。）
- 已知既有缺口（与本次无关，出现不算失败）：`test_grid_map_generator` 的 3 个用例在 HEAD 上就失败；
  `test_localization_debug_state` 在 standalone 里缺 `ROSIWIT_ROS1_CONFIG_DIR` 编不过；容器里 4 个含 fast_lio2
  头文件的测试因缺 `fmt/format.h` 编不过。

## Review Focus

1. TF 给出的高度 ≤ 0 / NaN（URDF 写反、帧名对错）→ 不注入、不写坏配置，日志说明用了 yaml 值。
   → Task 3 `SensorHeightGuardRejectsUnusableValues`、Task 4 `NonPositiveSensorHeightIsNotInjected`。
2. 注入时基底 yaml 缺 `mapping:` 段、`frontend` 下已有/没有 `planar:` → 结果仍可解析且只有目标键变。
   → Task 3 `SensorHeightCreatesMissingPlanarBlock` / `SensorHeightReplacesExistingValue` /
   `SensorHeightCreatesMissingMappingBlock` / `SensorHeightRealConfigsKeepOtherLeaves`。
3. 配了 `lock_zrp` 但既没有 TF、yaml 里 `sensor_height` 也是 0 → 醒目告警并按 `none`，不把地面建在"−安装高度"，
   也不挡启动（**执行中改定**，初稿写的是"启动报错"）。
   → Task 2 `LockZrpWithoutHeightDegradesToNone`（初稿名 `...FailsToParse`）；Task 5 Step 5 在容器里看到降级告警。
4. 现场配置里还写着旧键（`planar_lock_enable: true` 等）→ 行为不变、告警里有新键名。
   → Task 1 `LegacyNamesWarnWithReplacement`、Task 2 `LegacyPlanarKeysWarnWithReplacement`。
5. 共轴机型（`imu_frame == lidar_frame`）在 ROS2 上以前不写 override → 高度照样注入。
   → Task 3 Step 6（`simulator.yaml` 两帧相同，节点日志出现 `sensor_height=0.968 (TF ...)`）。

---

### Task 1: 建图侧改名 —— `imu_calib_samples`、`odom_vel_min_span` / `odom_vel_max_span`

**Files:**
- Modify: `src/rosiwit_slam/src/algorithms/fast_lio2/map_builder/commons.h:55,92-93`
- Modify: `src/rosiwit_slam/src/algorithms/fast_lio2/map_builder/commons.cpp:44,86-87,143`
- Modify: `src/rosiwit_slam/src/algorithms/fast_lio2/map_builder/imu_processor.cpp:23`
- Modify: `src/rosiwit_slam/src/algorithms/fast_lio2/map_builder/lidar_processor.cpp:36-37`
- Modify: `src/rosiwit_slam/src/algorithms/point_lio/point_lio_frontend.cpp:236,245`
- Test: `src/rosiwit_slam/test/test_mapping_frontend_config.cpp`, `src/rosiwit_slam/test/test_lidar_wheel_fusion.cpp:33-34`

**Interfaces:**
- Produces: `int Config::imu_calib_samples = 20;`、`double Config::odom_vel_min_span = 0.10;`、
  `double Config::odom_vel_max_span = 0.20;`（旧字段 `imu_init_num` / `wheel_min_span` / `wheel_max_span` 删除）。
  yaml 键 `mapping.frontend.imu_calib_samples` / `odom_vel_min_span` / `odom_vel_max_span`。
- Produces（Task 2 复用）：`commons.cpp` 解析函数里的 lambda `warnDeprecated(const char* key, const char* replacement)`。

- [x] **Step 1: 写失败的测试**（`test_mapping_frontend_config.cpp`）

把 `ReadsOdomModeAndWheelKeys` 里的 `wheel_min_span: 0.12` / `wheel_max_span: 0.3` 改成
`odom_vel_min_span: 0.12` / `odom_vel_max_span: 0.3`，断言改成 `cfg.odom_vel_min_span` / `cfg.odom_vel_max_span`；
`DefaultsWhenAbsent` 里两行断言同样改名（期望 0.1 / 0.2）。`test_lidar_wheel_fusion.cpp:33-34` 改成
`cfg.odom_vel_min_span = 0.05; cfg.odom_vel_max_span = 0.5;`。新增：

```cpp
TEST(MappingFrontendConfig, ReadsRenamedImuAndWheelKeys) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_new_names.yaml",
        "mapping:\n  frontend:\n    imu_calib_samples: 77\n"
        "    odom_vel_min_span: 0.12\n    odom_vel_max_span: 0.3\n"), cfg));
    EXPECT_EQ(cfg.imu_calib_samples, 77);
    EXPECT_DOUBLE_EQ(cfg.odom_vel_min_span, 0.12);
    EXPECT_DOUBLE_EQ(cfg.odom_vel_max_span, 0.3);
}

// 旧键名 (与定位同义不同名) 不读, 取代码默认
TEST(MappingFrontendConfig, LegacyImuAndWheelNamesAreNotRead) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_legacy_names.yaml",
        "mapping:\n  frontend:\n    imu_init_samples: 50\n    imu_init_num: 50\n"
        "    wheel_min_span: 0.3\n    wheel_max_span: 0.4\n"), cfg));
    EXPECT_EQ(cfg.imu_calib_samples, 20);
    EXPECT_DOUBLE_EQ(cfg.odom_vel_min_span, 0.1);
    EXPECT_DOUBLE_EQ(cfg.odom_vel_max_span, 0.2);
}

// 旧键名残留: 告警里给出新键名
TEST(MappingFrontendConfig, LegacyNamesWarnWithReplacement) {
    Config cfg;
    testing::internal::CaptureStderr();
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_legacy_warn.yaml",
        "mapping:\n  frontend:\n    imu_init_samples: 50\n    wheel_min_span: 0.3\n"), cfg));
    const std::string err = testing::internal::GetCapturedStderr();
    EXPECT_NE(err.find("imu_init_samples"), std::string::npos) << err;
    EXPECT_NE(err.find("mapping.frontend.imu_calib_samples"), std::string::npos) << err;
    EXPECT_NE(err.find("mapping.frontend.odom_vel_min_span"), std::string::npos) << err;
}
```

- [x] **Step 2: 跑测试确认失败**

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/rs_sync_build.sh test/test_mapping_frontend_config.cpp test/test_lidar_wheel_fusion.cpp -- test_mapping_frontend_config test_lidar_wheel_fusion`
Expected: `BUILD FAILED -> test binaries NOT run`，日志里有 `‘imu_calib_samples’ was not declared` 之类的编译错误。

- [x] **Step 3: 改字段、解析与消费点**

- `commons.h`：三个字段改名（保留原注释，补一句"键名与定位的 `motion_prior.imu_calib_samples` /
  `odom_vel_min_span` 对齐 (2026-12-10)"）。
- `commons.cpp`：`get_input` 定义之后加：

```cpp
        // 旧键 (与定位同义不同名, 2026-12-10 已废弃): 只告警, 不读取。
        auto warnDeprecated = [&](const char* key, const char* replacement) {
            if ((frontend && frontend[key]) || (gin && gin[key]) || config[key]) {
                std::cerr << "[FastLio2 Config] WARN: 旧键 '" << key << "' 已废弃, 不读取; 改用 "
                          << replacement << std::endl;
            }
        };
        warnDeprecated("imu_init_samples", "mapping.frontend.imu_calib_samples");
        warnDeprecated("imu_init_num", "mapping.frontend.imu_calib_samples");
        warnDeprecated("wheel_min_span", "mapping.frontend.odom_vel_min_span");
        warnDeprecated("wheel_max_span", "mapping.frontend.odom_vel_max_span");
```

  三个键的读取改成只认新名：`get("imu_calib_samples")`、`get("odom_vel_min_span")`、`get("odom_vel_max_span")`。
- `imu_processor.cpp:23`、`point_lio_frontend.cpp:236,245`：`imu_init_num` → `imu_calib_samples`。
- `lidar_processor.cpp:36-37`：`wo.min_span = m_config.odom_vel_min_span; wo.max_span = m_config.odom_vel_max_span;`

- [x] **Step 4: 跑测试确认通过**

Run: 同 Step 2。
Expected: 两个目标 `rc=0`；`test_mapping_frontend_config` 14 个全过。

- [x] **Step 5: Commit** —— `refactor(config): 建图侧 IMU 标定样本数 / 轮速差分窗口键名对齐定位 (imu_calib_samples, odom_vel_min/max_span)`

---

### Task 2: 建图 `mapping.frontend.planar.{mode, z, sensor_height}`

**Files:**
- Modify: `src/rosiwit_slam/src/algorithms/fast_lio2/map_builder/commons.h:81-82,100-117`
- Modify: `src/rosiwit_slam/src/algorithms/fast_lio2/map_builder/commons.cpp:92-93,104-112,161`
- Modify: `src/rosiwit_slam/src/algorithms/fast_lio2/map_builder/imu_processor.cpp:108`
- Modify: `src/rosiwit_slam/src/algorithms/fast_lio2/map_builder/lidar_processor.cpp:510-531`
- Modify: `src/rosiwit_slam/src/algorithms/fast_lio2/fast_lio2_frontend.cpp:21`
- Modify: `src/rosiwit_slam/src/algorithms/point_lio/point_lio_frontend.cpp:29-31`
- Test: `src/rosiwit_slam/test/test_mapping_frontend_config.cpp`, `src/rosiwit_slam/test/test_lidar_ground.cpp:33,64-68`

**Interfaces:**
- Consumes: Task 1 的 `warnDeprecated`。
- Produces: `std::string Config::planar_mode = "none";`、`double Config::planar_z = 0.0;`、
  `double Config::planar_sensor_height = 0.0;`、`inline double planarBodyZ(const Config& c)`
  （`= c.planar_z + c.planar_sensor_height`，定义在 `struct Config` 之后）。
  删除字段：`init_z`、`ground_follow_z`、`planar_lock_enable`、`planar_lock_z`、`planar_lock_roll_pitch`。

- [x] **Step 1: 写失败的测试**

`test_mapping_frontend_config.cpp` 顶部加 `#include "slam_core/slam_factory.h"`，新增：

```cpp
TEST(MappingFrontendConfig, PlanarDefaultsWhenAbsent) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_planar_absent.yaml",
        "mapping:\n  frontend:\n    gravity_align: true\n"), cfg));
    EXPECT_EQ(cfg.planar_mode, "none");
    EXPECT_DOUBLE_EQ(cfg.planar_z, 0.0);
    EXPECT_DOUBLE_EQ(cfg.planar_sensor_height, 0.0);
}

TEST(MappingFrontendConfig, PlanarBlockIsRead) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_planar.yaml",
        "mapping:\n  frontend:\n    planar:\n      mode: lock_zrp\n      z: 0.0\n      sensor_height: 1.044\n"), cfg));
    EXPECT_EQ(cfg.planar_mode, "lock_zrp");
    EXPECT_DOUBLE_EQ(cfg.planar_z, 0.0);
    EXPECT_DOUBLE_EQ(cfg.planar_sensor_height, 1.044);
    EXPECT_DOUBLE_EQ(planarBodyZ(cfg), 1.044);
}

// 旧键在三个旧位置 (mapping.frontend / global.input / 根节点) 都不读
TEST(MappingFrontendConfig, LegacyPlanarKeysAreNotRead) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_planar_legacy.yaml",
        "planar_lock_enable: true\ninit_z: 3.0\n"
        "global:\n  input:\n    ground_follow_z: true\n    init_z: 2.0\n"
        "mapping:\n  frontend:\n    planar_lock_enable: true\n    planar_lock_z: 1.5\n"
        "    planar_lock_roll_pitch: true\n    ground_follow_z: true\n    init_z: 1.0\n"), cfg));
    EXPECT_EQ(cfg.planar_mode, "none");
    EXPECT_DOUBLE_EQ(cfg.planar_sensor_height, 0.0);
}

TEST(MappingFrontendConfig, UnknownPlanarModeFailsToParse) {
    for (const char* bad : {"mount_lock", "scan_plane", "lock", ""}) {
        Config cfg;
        EXPECT_FALSE(parseFastLio2Config(writeTempYaml("fl2_planar_bad.yaml",
            std::string("mapping:\n  frontend:\n    planar:\n      mode: '") + bad + "'\n"
            "      sensor_height: 1.044\n"), cfg)) << bad;
    }
}

// lock_zrp 必须有正的离地高度, 否则地面会建在 "-安装高度"
TEST(MappingFrontendConfig, LockZrpWithoutHeightFailsToParse) {
    Config cfg;
    EXPECT_FALSE(parseFastLio2Config(writeTempYaml("fl2_lock_noheight.yaml",
        "mapping:\n  frontend:\n    planar:\n      mode: lock_zrp\n"), cfg));
    EXPECT_FALSE(parseFastLio2Config(writeTempYaml("fl2_lock_negsum.yaml",
        "mapping:\n  frontend:\n    planar:\n      mode: lock_zrp\n      z: -2.0\n      sensor_height: 1.044\n"), cfg));
    // ground_plane / none 不要求高度
    EXPECT_TRUE(parseFastLio2Config(writeTempYaml("fl2_gp_noheight.yaml",
        "mapping:\n  frontend:\n    planar:\n      mode: ground_plane\n"), cfg));
}

TEST(MappingFrontendConfig, LegacyPlanarKeysWarnWithReplacement) {
    Config cfg;
    testing::internal::CaptureStderr();
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_planar_warn.yaml",
        "mapping:\n  frontend:\n    planar_lock_enable: true\n"), cfg));
    const std::string err = testing::internal::GetCapturedStderr();
    EXPECT_NE(err.find("planar_lock_enable"), std::string::npos) << err;
    EXPECT_NE(err.find("mapping.frontend.planar.mode"), std::string::npos) << err;
}

// point_lio 共用解析器但不施加约束: mode 不是 none 时 init 失败, 不静默忽略
TEST(MappingFrontendConfig, PointLioRejectsNonNonePlanarMode) {
    auto fe = SlamFactory::createFrontend("point_lio_frontend");
    ASSERT_TRUE(fe);
    EXPECT_FALSE(fe->init(writeTempYaml("fl2_pointlio_lock.yaml",
        "mapping:\n  frontend:\n    planar:\n      mode: lock_zrp\n      sensor_height: 1.0\n")));
    EXPECT_TRUE(fe->init(writeTempYaml("fl2_pointlio_none.yaml",
        "mapping:\n  frontend:\n    planar:\n      mode: none\n")));
}
```

`test_lidar_ground.cpp`：夹具 `GroundScene::setup` 签名改成 `setup(bool ground_on, double slope,
const char* planar_mode = nullptr, double sensor_height = 0.0)`，其中 `cfg.ground_follow_z = ground_on;` 换成
`cfg.planar_mode = planar_mode ? planar_mode : (ground_on ? "ground_plane" : "none"); cfg.planar_sensor_height = sensor_height;`；
`DisabledByDefault` 里 `EXPECT_FALSE(cfg.ground_follow_z);` 换成 `EXPECT_EQ(cfg.planar_mode, "none");`。新增：

```cpp
// lock_zrp: 每帧把车体 z 固定到 planar.z + sensor_height, v.z 清零 (取代旧的 planar_lock_enable)
TEST(LidarGround, LockZrpFixesBodyHeightEveryFrame) {
    GroundScene fx;
    fx.setup(false, 0.0, "lock_zrp", 1.25);
    fx.kf->x().t_wi.z() = 7.0;
    fx.run(0.2, fx.last_cloud);
    EXPECT_DOUBLE_EQ(fx.kf->x().t_wi.z(), 1.25);
    EXPECT_DOUBLE_EQ(fx.kf->x().v.z(), 0.0);
}

TEST(LidarGround, NoneLeavesBodyHeightToTheEstimator) {
    GroundScene fx;
    fx.setup(false, 0.0, "none", 1.25);
    fx.kf->x().t_wi.z() = 7.0;
    fx.run(0.2, fx.last_cloud);
    EXPECT_NE(fx.kf->x().t_wi.z(), 1.25);
}
```

- [x] **Step 2: 跑测试确认失败**

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/rs_sync_build.sh test/test_mapping_frontend_config.cpp test/test_lidar_ground.cpp -- test_mapping_frontend_config test_lidar_ground`
Expected: `BUILD FAILED -> test binaries NOT run`（`planar_mode` 等未声明）。

- [x] **Step 3: 实现**

- `commons.h`：删 5 个旧字段，加 3 个新字段与 `planarBodyZ`。字段注释写明：键名与定位的
  `localization.planar.*` 一致、两边分别配置；`sensor_height` 由 ROS 层按 TF 注入、无 TF 时用配置值。
- `commons.cpp`：删掉 `ground_follow_z` / `planar_lock_*` / `init_z` 的读取；Task 1 的四条 `warnDeprecated` 之后追加：

```cpp
        warnDeprecated("planar_lock_enable", "mapping.frontend.planar.mode: lock_zrp");
        warnDeprecated("planar_lock_z", "mapping.frontend.planar.z (+ sensor_height)");
        warnDeprecated("planar_lock_roll_pitch", "mapping.frontend.planar.mode: lock_zrp (恒锁 roll/pitch)");
        warnDeprecated("ground_follow_z", "mapping.frontend.planar.mode: ground_plane");
        warnDeprecated("init_z", "mapping.frontend.planar.sensor_height");
        // 地面/姿态约束: 键名与定位的 localization.planar.* 一致 (2026-12-10)。只读 mapping.frontend.planar。
        const YAML::Node planar = (config["mapping"] && config["mapping"]["frontend"] &&
                                   config["mapping"]["frontend"]["planar"])
                                      ? config["mapping"]["frontend"]["planar"] : YAML::Node();
        if (planar && planar["mode"]) out_cfg.planar_mode = planar["mode"].as<std::string>();
        if (planar && planar["z"]) out_cfg.planar_z = planar["z"].as<double>();
        if (planar && planar["sensor_height"]) out_cfg.planar_sensor_height = planar["sensor_height"].as<double>();
        if (out_cfg.planar_mode != "none" && out_cfg.planar_mode != "lock_zrp" &&
            out_cfg.planar_mode != "ground_plane") {
            std::cerr << "[FastLio2 Config] mapping.frontend.planar.mode '" << out_cfg.planar_mode
                      << "' 不认识 (可选 none | lock_zrp | ground_plane)" << std::endl;
            return false;
        }
        if (out_cfg.planar_mode == "lock_zrp" && planarBodyZ(out_cfg) <= 0.0) {
            std::cerr << "[FastLio2 Config] mapping.frontend.planar.mode=lock_zrp 要求 z + sensor_height > 0 "
                         "(传感器离地高度; 实机由 ROS 层按 TF 注入, 无 TF 时在配置里给)" << std::endl;
            return false;
        }
```

- `imu_processor.cpp:108`：`m_kf->x().t_wi.z() = planarBodyZ(m_config);`（注释：footprint 在 `planar.z`，
  取代旧键 `init_z`）。
- `lidar_processor.cpp:515-531`：平面锁块改成 `if (m_config.planar_mode == "lock_zrp") { ... m_kf->updatePlanar(planarBodyZ(m_config), m_planar_r_flat, /*lock_roll_pitch=*/true); }`；
  `if (m_config.ground_follow_z)` 改成 `if (m_config.planar_mode == "ground_plane")`；两处注释按新语义改写。
- `fast_lio2_frontend.cpp`：`init` 里解析成功后加一行
  `std::cout << "[FLIO2] planar mode=" << m_config.planar_mode << " z=" << m_config.planar_z << " sensor_height=" << m_config.planar_sensor_height << std::endl;`
- `point_lio_frontend.cpp`：解析成功后加
  `if (m_config.planar_mode != "none") { std::cerr << "[PointLioFrontend] 不支持地面/姿态约束 mapping.frontend.planar.mode='" << m_config.planar_mode << "' (只支持 none)" << std::endl; return false; }`

- [x] **Step 4: 跑测试确认通过**

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/rs_sync_build.sh -- test_mapping_frontend_config test_lidar_ground test_lidar_wheel_fusion test_ieskf_planar`
Expected: 四个目标全部 `rc=0`；`test_mapping_frontend_config` 21 个、`test_lidar_ground` 全过。

- [x] **Step 5: Commit** —— `refactor(config): 建图地面/姿态约束改用定位键名 mapping.frontend.planar.mode|z|sensor_height; 删 planar_lock_*/ground_follow_z/init_z`

> 注意：本任务之后、Task 3 完成之前，ROS2 运行时写在根节点的 `init_z` 不再被核心读取（会有一条废弃告警）。
> 两个任务连续提交，不要在这里停留。

---

### Task 3: ROS2 —— 按 TF 注入 `sensor_height`，不再写根节点 `init_z`

**Files:**
- Modify: `ros2_ws/src/rosiwit_slam_ros2/include/ros_interface/extrinsic_override.hpp`
- Modify: `ros2_ws/src/rosiwit_slam_ros2/src/ros_interface/slam_node.cpp:129-158,385-436`
- Modify: `ros2_ws/src/rosiwit_slam_ros2/include/ros_interface/slam_node.h:147-151`
- Test: `ros2_ws/src/rosiwit_slam_ros2/test/test_extrinsic_override.cpp`

**Interfaces:**
- Produces（`rosiwit_slam_ros2` 命名空间，头文件内联，不依赖 ROS）：
  - `bool usableSensorHeight(double h);` —— `std::isfinite(h) && h > 0.0 && h < 5.0`。
  - `std::string injectSensorHeight(const std::string& yaml_text, double sensor_height);` —— 把
    `mapping.frontend.planar.sensor_height` 设成 `sensor_height`（文本处理）。
  - `SlamNode::writeCoreOverride(const std::string& base_yaml, bool write_extrinsics, const RigidTransform& imu_lidar,
    const RigidTransform& base_lidar, bool has_sensor_height, double sensor_height)` —— 取代 `writeExtrinsicOverride`。
  - `ExtrinsicInjection` 去掉 `init_z` 字段；`makeExtrinsicOverrideYaml` 不再删、不再写 `init_z`。

- [x] **Step 1: 写失败的测试**（`test_extrinsic_override.cpp`；加 `#include <cmath>`、`#include <limits>`）

- 改现有：删 `inj.init_z = 0.5;` 与 `EXPECT_DOUBLE_EQ(n["init_z"]...)`；"每个键只出现一次"的键列表去掉
  `"init_z:"`；`ReplacesLegacyRootKeys` 加一行 `EXPECT_DOUBLE_EQ(n["init_z"].as<double>(), 9.0);`
  （注入函数不再处理 `init_z`）；`RealConfigsLoseOnlyTheExtrinsicKeys` 里对 `init_z` 叶子的豁免删掉；
  文件头注释里"init_z 不是外参, 仍写根节点"改成"`init_z` 已废弃（2026-12-10），注入函数不写不删"。
- 新增：

```cpp
TEST(ExtrinsicOverride, NoRootInitZIsWritten) {
    const std::string out = makeExtrinsicOverrideYaml(kBase, sampleInjection());
    EXPECT_EQ(count(out, "init_z:"), 0) << out;
}

TEST(ExtrinsicOverride, SensorHeightGuardRejectsUnusableValues) {
    EXPECT_TRUE(usableSensorHeight(1.044));
    EXPECT_FALSE(usableSensorHeight(0.0));
    EXPECT_FALSE(usableSensorHeight(-0.3));
    EXPECT_FALSE(usableSensorHeight(std::nan("")));
    EXPECT_FALSE(usableSensorHeight(std::numeric_limits<double>::infinity()));
}

// 基底没有 mapping.frontend.planar: 建块并写入, 其余叶子不变
TEST(ExtrinsicOverride, SensorHeightCreatesMissingPlanarBlock) {
    const std::string out = injectSensorHeight(kBase, 1.044);
    const YAML::Node n = YAML::Load(out);
    ASSERT_TRUE(n["mapping"]["frontend"]["planar"]);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 1.044);
    std::map<std::string, std::string> before, after;
    flatten(YAML::Load(kBase), "", &before);
    flatten(n, "", &after);
    after.erase("mapping.frontend.planar.sensor_height.");
    EXPECT_EQ(after, before) << out;
}

// 已有 planar 块 (含旧值和别的键): 只换 sensor_height, 且只出现一次
TEST(ExtrinsicOverride, SensorHeightReplacesExistingValue) {
    const std::string base =
        "mapping:\n"
        "  frontend:\n"
        "    scan_voxel: 0.3\n"
        "    planar:\n"
        "      mode: lock_zrp\n"
        "      z: 0.0\n"
        "      sensor_height: 0.0\n"
        "global:\n"
        "  startup_mode: mapping\n";
    const std::string out = injectSensorHeight(base, 1.044);
    const YAML::Node n = YAML::Load(out);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 1.044);
    EXPECT_EQ(n["mapping"]["frontend"]["planar"]["mode"].as<std::string>(), "lock_zrp");
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["z"].as<double>(), 0.0);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["scan_voxel"].as<double>(), 0.3);
    EXPECT_EQ(count(out, "sensor_height:"), 1) << out;
}

// 连 mapping: 段都没有: 末尾补出
TEST(ExtrinsicOverride, SensorHeightCreatesMissingMappingBlock) {
    const std::string out = injectSensorHeight("global:\n  startup_mode: idle\n", 0.968);
    const YAML::Node n = YAML::Load(out);
    ASSERT_TRUE(n["mapping"]["frontend"]["planar"]);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 0.968);
    EXPECT_EQ(n["global"]["startup_mode"].as<std::string>(), "idle");
}

// 只动 sensor_height, 同在 mapping.frontend 下的其它键 (含旧位置的外参键) 不碰
TEST(ExtrinsicOverride, SensorHeightDoesNotTouchOtherFrontendKeys) {
    const std::string out = injectSensorHeight(kBase, 1.044);
    const YAML::Node n = YAML::Load(out);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["imu_lidar_translation"][2].as<double>(), 7.0);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["imu_lidar_rotation"][5].as<double>(), 0.0);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 1.044);
}

// 5 份真实配置: 注入后除目标键外逐叶子不变
TEST(ExtrinsicOverride, SensorHeightRealConfigsKeepOtherLeaves) {
    const std::string dir = std::string(ROSIWIT_SLAM_ROS2_CONFIG_DIR) + "/";
    for (const char* f : {"default.yaml", "livox.yaml", "simulator.yaml",
                          "simulator_localization.yaml", "vanjee722.yaml"}) {
        const std::string base = fileText(dir + f);
        std::map<std::string, std::string> before, after;
        flatten(YAML::Load(base), "", &before);
        const std::string out = injectSensorHeight(base, 1.044);
        const YAML::Node n = YAML::Load(out);
        SCOPED_TRACE(f);
        ASSERT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 1.044);
        flatten(n, "", &after);
        after.erase("mapping.frontend.planar.sensor_height.");
        EXPECT_EQ(after, before);
    }
}
```

（`flatten` / `count` / `fileText` / `kBase` / `sampleInjection` 是该文件匿名命名空间里已有的辅助函数。）

- [x] **Step 2: 跑测试确认失败**

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/wrapper_unit_test.sh ros2`
Expected: `build_rc=1`，`‘usableSensorHeight’ was not declared`。

- [x] **Step 3: 实现头文件**

- `ExtrinsicInjection` 删 `init_z`；`extrinsic_override_detail::isExtrinsicKeyLine` 去掉 `init_z`；
  `makeExtrinsicOverrideYaml` 删末尾写 `init_z` 的 4 行；文件头注释同步。
- 加 `usableSensorHeight`（需 `#include <cmath>`、`<limits>`）。
- 加 `injectSensorHeight`：复用文件里已有的 `strip` / `bareKey` / `startsWithKey` 和"顶层键 → 直接子项缩进 →
  目标子项"的扫描方式（同 `makeExtrinsicOverrideYaml` 找 `global:` / `extrinsics:`），逐级找
  `mapping:` → `frontend:` → `planar:` → `sensor_height:`：
  - 层级按缩进判断（只有与父级其它子项同缩进的键才算直接子项），跟随基底的缩进宽度（2 / 4 空格都行）；
  - 找到 `sensor_height:` 行就整行替换；`planar:` 存在但没有该键就在 `planar:` 行之后插入；
    缺 `planar:` / `frontend:` / `mapping:` 就在父级行之后补出缺的那几级；顶层连 `mapping:` 都没有就在文件末尾追加；
  - 插入的行写成 `sensor_height: <%.6f>   # from TF (injected by ROS2 layer)`，换行风格跟随基底，其余行原样。
- `slam_node.h/.cpp`：`writeExtrinsicOverride` 改名 `writeCoreOverride` 并按新签名实现：读基底 →
  `write_extrinsics` 时先过 `makeExtrinsicOverrideYaml` → `has_sensor_height` 时再过 `injectSensorHeight` →
  写 `/tmp/rosiwit_slam_ros2_core_extrinsic.yaml`。调用点（`slam_node.cpp:425-436`）换成：

```cpp
    RigidTransform foot_imu;
    const bool have_foot_imu = lookupMount("base_footprint", m_cfg.imu_frame, foot_imu, 0.2);
    const double sensor_height = have_foot_imu ? foot_imu.t.z() : 0.0;
    const bool inject_height = usableSensorHeight(sensor_height);
    const bool write_extr = (m_cfg.imu_frame != m_cfg.lidar_frame) && have_imu_lidar_tf;
    if (m_cfg.imu_frame == m_cfg.lidar_frame) {
        RCLCPP_INFO(get_logger(),
            "IMU/LiDAR share frame '%s'; keeping configured extrinsics (global.extrinsics)",
            m_cfg.imu_frame.c_str());
    }
    if (write_extr || inject_height) {
        config_path = writeCoreOverride(config_path, write_extr, imu_lidar, m_base_lidar,
                                        inject_height, sensor_height);
    } else if (!write_extr) {
        RCLCPP_INFO(get_logger(),
            "no TF override written; core keeps extrinsics from config (global.extrinsics)");
    }
    RCLCPP_INFO(get_logger(), "[planar] sensor_height=%.3f (%s)", sensor_height,
                inject_height ? ("TF base_footprint<-" + m_cfg.imu_frame).c_str() : "config");
```

- [x] **Step 4: 跑测试确认通过**

Run: 同 Step 2。
Expected: `run_rc=0 [  PASSED  ] 19 tests.`（原 12 个 + 新增 7 个）

- [x] **Step 5: colcon 编译 + 测试**

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/ros2_colcon.sh`
Expected: `colcon_build_rc=0`；`colcon_test_rc=0`；`0 errors, 0 failures`。

- [x] **Step 6: 启动一次节点，确认注入**

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/ros2_node_check.sh`
Expected: 节点日志 `IMU/LiDAR share frame 'lidar'` + `[planar] sensor_height=0.968 (TF base_footprint<-lidar)`；
override 里有 `mapping:` / `frontend:` / `planar:` / `sensor_height: 0.968000`，没有根节点 `init_z`。

- [x] **Step 7: Commit** —— `feat(ros2): 建图传感器离地高度按 TF 注入 mapping.frontend.planar.sensor_height; 不再写根节点 init_z`

---

### Task 4: ROS1 —— 按 TF 注入 `sensor_height`

**Files:**
- Modify: `ros1_ws/src/rosiwit_slam_ros1/src/engine/site_config.h:267-294`
- Modify: `ros1_ws/src/rosiwit_slam_ros1/src/engine/config_bridge.cpp:399-410`
- Test: `ros1_ws/src/rosiwit_slam_ros1/test/test_site_config.cpp`

**Interfaces:**
- Produces（`rosiwit_slam_ros1` 命名空间，`site_config.h` 内联，不依赖 ROS）：
  - `std::string site_config_detail::effectiveConfigPath(const std::string& writableDir, std::string& error);`
    —— 目录建不出来退回 `kSiteConfigFallbackDir`，返回 `<dir>/config.effective.<pid>.yaml`；两级都建不出来返回空串，
    原因在 `error`。`materializeEffectiveConfig` 改为调用它（行为不变）。
  - `std::string materializeConfigWithSensorHeight(const std::string& baseYaml, double sensorHeight,
    const std::string& writableDir, std::string& error);` —— 读 `baseYaml`，设
    `mapping.frontend.planar.sensor_height = sensorHeight`，写到 `effectiveConfigPath()` 返回的文件。
    返回核心应该读的文件：成功 = 写出的文件；`sensorHeight <= 0`、读不了、写不了 = `baseYaml`（原因在 `error`）。

- [x] **Step 1: 写失败的测试**（`test_site_config.cpp`；文件里已有夹具 `Fixture`（成员 `dir`）、`writeFile`、
  `flatten(const YAML::Node&, const std::string& pre, std::map<std::string, std::string>& out)`）

```cpp
// 建图传感器离地高度 (ROS1 层按 TF 推导) 写进核心要读的配置: 只改这一个叶子
TEST(SiteConfig, SensorHeightIsInjectedIntoEffectiveConfig) {
    Fixture fx;
    const std::string base = fx.dir + "/base.yaml";
    writeFile(base, "global:\n  startup_mode: mapping\nmapping:\n  frontend:\n    planar:\n      mode: lock_zrp\n      sensor_height: 0.0\n");
    std::string error = "stale";
    const std::string out = materializeConfigWithSensorHeight(base, 1.044, fx.dir, error);
    EXPECT_TRUE(error.empty()) << error;
    EXPECT_NE(out, base);
    const YAML::Node n = YAML::LoadFile(out);
    EXPECT_DOUBLE_EQ(n["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 1.044);
    EXPECT_EQ(n["mapping"]["frontend"]["planar"]["mode"].as<std::string>(), "lock_zrp");
    EXPECT_EQ(n["global"]["startup_mode"].as<std::string>(), "mapping");
}

TEST(SiteConfig, SensorHeightInjectionCreatesMissingPlanarBlock) {
    Fixture fx;
    const std::string base = fx.dir + "/base.yaml";
    writeFile(base, "global:\n  startup_mode: idle\n");
    std::string error;
    const std::string out = materializeConfigWithSensorHeight(base, 0.968, fx.dir, error);
    ASSERT_TRUE(error.empty()) << error;
    ASSERT_DOUBLE_EQ(YAML::LoadFile(out)["mapping"]["frontend"]["planar"]["sensor_height"].as<double>(), 0.968);
}

// 非正高度不注入 (TF 写反/帧名对错): 原样返回基底路径
TEST(SiteConfig, NonPositiveSensorHeightIsNotInjected) {
    Fixture fx;
    const std::string base = fx.dir + "/base.yaml";
    writeFile(base, "global:\n  startup_mode: idle\n");
    std::string error;
    for (double h : {0.0, -1.0}) {
        EXPECT_EQ(materializeConfigWithSensorHeight(base, h, fx.dir, error), base);
        EXPECT_FALSE(error.empty());
    }
}

TEST(SiteConfig, UnwritableDirFallsBackToTmpForSensorHeight) {
    Fixture fx;
    const std::string base = fx.dir + "/base.yaml";
    writeFile(base, "global:\n  startup_mode: idle\n");
    std::string error;
    const std::string out = materializeConfigWithSensorHeight(base, 1.044, "/dev/null/sub", error);
    ASSERT_TRUE(error.empty()) << error;
    EXPECT_EQ(out.find(std::string(kSiteConfigFallbackDir) + "/config.effective."), 0u) << out;
}
```

- [x] **Step 2: 跑测试确认失败**

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/wrapper_unit_test.sh ros1`
Expected: `build_rc=1`，`‘materializeConfigWithSensorHeight’ was not declared`。

- [x] **Step 3: 实现**

- `site_config.h`：抽出 `effectiveConfigPath`；在其后加 `materializeConfigWithSensorHeight`（校验 `sensorHeight > 0`
  → `YAML::LoadFile` → 设嵌套键 → `writeConfigYaml`），注释写明：高度是 `base_footprint ← 传感器` 的平移 z，
  优先于 yaml 里的值；`baseYaml` 本身就是生效配置文件名时原地覆盖（已整体读入后再写）。
- `config_bridge.cpp` `prepareCoreConfig()`：`const RigidTransform bf = baseFootprintLidar();`（405 行）之后加：

```cpp
        // 建图 planar.sensor_height 按 TF 推导 (2026-12-10): base_footprint <- lidar 的离地高度写进核心要读的
        // 配置, 优先于 yaml 里的值。没有 TF (或高度非正) 时不写, 核心用 mapping.frontend.planar.sensor_height。
        {
            std::string lidar_frame = "lidar", base_frame = "base_footprint";
            pnh_.param<std::string>("lidar_frame", lidar_frame, lidar_frame);
            pnh_.param<std::string>("base_frame", base_frame, base_frame);
            const double h = bf.valid ? bf.t.z() : 0.0;
            std::cout << "[planar] sensor_height=";
            if (h > 0.0) {
                std::string inject_err;
                const std::string injected =
                    materializeConfigWithSensorHeight(base, h, "/dev/shm/rosiwit_slam", inject_err);
                if (inject_err.empty()) config_path_ = injected;
                std::cout << h << " (TF " << base_frame << "<-" << lidar_frame << ")";
                if (!inject_err.empty()) std::cout << " WARN: 注入失败 (" << inject_err << "), 核心用 yaml 里的值";
            } else if (bf.valid) {
                std::cout << "config (TF " << base_frame << " <- " << lidar_frame << " 的高度非正: "
                          << bf.t.z() << ", 不注入)";
            } else {
                std::cout << "config (TF " << base_frame << " <- " << lidar_frame << " unavailable)";
            }
            std::cout << std::endl;
        }
```

- [x] **Step 4: 跑测试确认通过**

Run: 同 Step 2。
Expected: `run_rc=0 [  PASSED  ] 33 tests.`

- [x] **Step 5: 容器里确认节点行为（无 TF / 有 TF 两条分支）**

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/cfgfull.sh`
Expected: `build_all_rc=0`，既有测试通过，节点启动日志里有
`[planar] sensor_height=config (TF base_footprint <- lidar unavailable)`（容器里没有 TF）。

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/ros1_planar_tf_check.sh`
Expected: `[planar] sensor_height=1.044 (TF base_footprint<-lidar)`；生效配置里
`sensor_height: 1.044…`。

- [x] **Step 6: Commit** —— `feat(ros1): 建图传感器离地高度按 TF 注入生效配置 mapping.frontend.planar.sensor_height`

---

### Task 5: ROS1 出厂 yaml（`default.yaml` / `simulation.yaml`）+ 配置契约测试

**Files:**
- Modify: `ros1_ws/src/rosiwit_slam_ros1/config/default.yaml:124-138,202-220,270`
- Modify: `ros1_ws/src/rosiwit_slam_ros1/config/simulation.yaml:51-52,69`
- Test: `ros1_ws/src/rosiwit_slam_ros1/test/test_site_config.cpp`

- [x] **Step 1: 写失败的测试**

```cpp
// 出厂配置键名对齐 (2026-12-10): 同一个意思两边用同一个键名。出厂 yaml 里不再有建图侧旧键;
// mapping.frontend.planar.mode 是合法枚举值, 且与 localization.planar.mode 取同一个值 (出厂默认一致)。
TEST(SiteConfig, FactoryConfigsUseAlignedMappingPlanarKeys) {
    for (const char* f : {"default.yaml", "simulation.yaml"}) {
        const YAML::Node n = YAML::LoadFile(std::string(ROSIWIT_ROS1_CONFIG_DIR) + "/" + f);
        SCOPED_TRACE(f);
        std::map<std::string, std::string> leaves;
        flatten(n, "", leaves);
        for (const auto& kv : leaves) {
            for (const char* legacy : {"init_z", "ground_follow_z", "planar_lock_enable", "planar_lock_z",
                                       "planar_lock_roll_pitch", "imu_init_samples", "imu_init_num",
                                       "wheel_min_span", "wheel_max_span"}) {
                EXPECT_EQ(kv.first.find(legacy), std::string::npos) << "旧键仍在出厂配置里: " << kv.first;
            }
        }
        const YAML::Node planar = n["mapping"]["frontend"]["planar"];
        ASSERT_TRUE(planar) << "缺 mapping.frontend.planar";
        ASSERT_TRUE(planar["mode"]);
        const std::string mm = planar["mode"].as<std::string>();
        EXPECT_TRUE(mm == "none" || mm == "lock_zrp" || mm == "ground_plane") << mm;
        EXPECT_EQ(mm, n["localization"]["planar"]["mode"].as<std::string>());
        EXPECT_TRUE(planar["z"]);
        EXPECT_TRUE(planar["sensor_height"]);
    }
}
```

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/wrapper_unit_test.sh ros1`
Expected: FAIL —— `缺 mapping.frontend.planar`，且报出 `init_z` 等旧键。

- [x] **Step 2: 改 `default.yaml`**

- `global.input`（124-138 行）：删 `ground_follow_z: false`（132）；124-131 的注释是 ground_plane 的实验记录，
  把"出厂仍为 false"改成"建图是否启用见 `mapping.frontend.planar.mode`"，其余保留。
- `mapping.frontend`（`gravity_align` 之后，203 行后）插入：

```yaml
    # ---- 地面/姿态约束 (2026-12-10; 键名与定位的 localization.planar.* 一致, 两边分别配置) ----
    #   lock_zrp:     锁 z + roll/pitch, 保留 yaw (平地假设, 坡道会被压平)。地面锁在 z = planar.z, footprint 坐标系。
    #   ground_plane: 跟地面走 (地面法向速度约束 n·v = 0), 保留坡度, 不锁高度。参数见 global.input.ground_*。
    #   none:         不约束。手持建图用这个, 保存时由 map_manager.ground_posegraph_enable 把地面锁到 z=0。
    # sensor_height = 传感器离地高度: 实机由 ROS 层按 TF (base_footprint <- 传感器) 推导并注入, 不用在这里填;
    # 只有没有 TF (离线包) 时才用这里的值。lock_zrp 要求 z + sensor_height > 0, 否则启动报错。
    planar:
      mode: lock_zrp
      z: 0.0
      sensor_height: 0.0
```

- 212 行注释里的 `wheel_min_span / wheel_max_span` 改成 `odom_vel_min_span / odom_vel_max_span`；
  217-218 两个键改名（值 0.10 / 0.20 不变）。
- 270 行 `imu_init_samples: 100` → `imu_calib_samples: 100`。

- [x] **Step 3: 改 `simulation.yaml`**

- `gravity_align` 之后插入同样的注释块 + `planar:`，`mode: ground_plane`。
- 69 行 `imu_init_samples: 20` → `imu_calib_samples: 20`。

- [x] **Step 4: 跑测试确认通过 + 叶子核对**

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/wrapper_unit_test.sh ros1`
Expected: `[  PASSED  ] 34 tests.`

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/yaml_leaf_diff.sh ros1_ws/src/rosiwit_slam_ros1/config/default.yaml ros1_ws/src/rosiwit_slam_ros1/config/simulation.yaml`
Expected: 每份的差异只有——删 `global.input.ground_follow_z`（仅 default）、`imu_init_samples` 改名、
`wheel_min_span` / `wheel_max_span` 改名（仅 default）、新增 `mapping.frontend.planar.{mode, z, sensor_height}`
三个叶子；末行 `VALUE-CHANGED total: 0`。

- [x] **Step 5: 容器全量**

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/cfgfull.sh`
Expected: `build_all_rc=0`；既有测试通过。节点回显里新增 `[planar] sensor_height=config (TF base_footprint <- lidar unavailable)`
和建图前端的报错 `mapping.frontend.planar.mode=lock_zrp 要求 z + sensor_height > 0`——**这是预期的保护行为**
（容器没有 TF、出厂 yaml 里高度是 0）：此时建图前端不可用，定位不受影响。回显与旧基线的 diff 会多出这两行。
把这个结论写进 Task 7 的 runbook 说明。

- [x] **Step 6: Commit** —— `refactor(config): ROS1 出厂配置改用对齐后的建图键名; 建图默认 lock_zrp (平地, 地面 z=0)`

---

### Task 6: ROS2 出厂 yaml（5 份）+ 配置契约测试

**Files:**
- Modify: `ros2_ws/src/rosiwit_slam_ros2/config/default.yaml:36-37,51-53,73-74,93`
- Modify: `ros2_ws/src/rosiwit_slam_ros2/config/livox.yaml:29-30,44-46,64-65,81`
- Modify: `ros2_ws/src/rosiwit_slam_ros2/config/simulator.yaml:29-30,44-46,68-69,86`
- Modify: `ros2_ws/src/rosiwit_slam_ros2/config/simulator_localization.yaml:29-30,44-46,68-69,86`
- Modify: `ros2_ws/src/rosiwit_slam_ros2/config/vanjee722.yaml:55,68-70,96-110,133`
- Test: `ros2_ws/src/rosiwit_slam_ros2/test/test_extrinsic_override.cpp`

- [x] **Step 1: 写失败的测试**

```cpp
// 出厂配置键名对齐 (2026-12-10): 5 份 yaml 里不再有建图侧旧键; mapping.frontend.planar.mode 合法,
// 且与 localization.planar.mode (若配置了) 取同一个值。
TEST(ExtrinsicOverride, RealConfigsUseAlignedMappingPlanarKeys) {
    const std::string dir = std::string(ROSIWIT_SLAM_ROS2_CONFIG_DIR) + "/";
    for (const char* f : {"default.yaml", "livox.yaml", "simulator.yaml",
                          "simulator_localization.yaml", "vanjee722.yaml"}) {
        const YAML::Node n = YAML::LoadFile(dir + f);
        SCOPED_TRACE(f);
        std::map<std::string, std::string> leaves;
        flatten(n, "", &leaves);
        for (const auto& kv : leaves) {
            for (const char* legacy : {"init_z", "ground_follow_z", "planar_lock_enable", "planar_lock_z",
                                       "planar_lock_roll_pitch", "imu_init_samples", "imu_init_num",
                                       "wheel_min_span", "wheel_max_span"}) {
                EXPECT_EQ(kv.first.find(legacy), std::string::npos) << "旧键仍在出厂配置里: " << kv.first;
            }
        }
        const YAML::Node planar = n["mapping"]["frontend"]["planar"];
        ASSERT_TRUE(planar) << "缺 mapping.frontend.planar";
        ASSERT_TRUE(planar["mode"]);
        const std::string mm = planar["mode"].as<std::string>();
        EXPECT_TRUE(mm == "none" || mm == "lock_zrp" || mm == "ground_plane") << mm;
        if (n["localization"] && n["localization"]["planar"] && n["localization"]["planar"]["mode"]) {
            EXPECT_EQ(mm, n["localization"]["planar"]["mode"].as<std::string>());
        }
    }
}
```

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/wrapper_unit_test.sh ros2`
Expected: FAIL（`缺 mapping.frontend.planar`；报出 `init_z` 等旧键）。

- [x] **Step 2: 改 5 份 yaml**

每份：删 `global.input` 里的 `init_z`、`ground_follow_z`、`planar_lock_enable`、`planar_lock_z`、
`planar_lock_roll_pitch`；`mapping.frontend` 的 `gravity_align` 之后插入 `planar:` 块（注释同 Task 5 Step 2 的那段）；
`imu_init_samples` 改名，值不变。

| yaml | `planar.mode` | 注释里再加一句 |
|---|---|---|
| `default.yaml` | `ground_plane` | 本文件选的是 `fast_livo2_frontend`，这些键对 LIVO 不生效，仅与定位键名对齐 |
| `livox.yaml` | `none` | 手持采图仪：前端不锁，保存时由 `map_manager.ground_posegraph_enable` 把地面锁到 z=0 |
| `simulator.yaml` | `none` | 保持原有建图行为（两个旧开关都是关的） |
| `simulator_localization.yaml` | `ground_plane` | 仿真有坡；传感器高度由仿真的 TF（URDF）给出 |
| `vanjee722.yaml` | `none` | 保持原有建图行为；108 行 `mapping.frontend.ground_follow_z` 一并删 |

`planar:` 块统一写 `mode` / `z: 0.0` / `sensor_height: 0.0` 三个键。`ground_vz_sigma` / `flat_z_max` 等不动。

- [x] **Step 3: 跑测试确认通过 + 叶子核对**

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/wrapper_unit_test.sh ros2`
Expected: `[  PASSED  ] 20 tests.`

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/yaml_leaf_diff.sh ros2_ws/src/rosiwit_slam_ros2/config/default.yaml ros2_ws/src/rosiwit_slam_ros2/config/livox.yaml ros2_ws/src/rosiwit_slam_ros2/config/simulator.yaml ros2_ws/src/rosiwit_slam_ros2/config/simulator_localization.yaml ros2_ws/src/rosiwit_slam_ros2/config/vanjee722.yaml`
Expected: 每份的差异只有删键、`imu_init_samples` 改名、新增 3 个叶子；`VALUE-CHANGED total: 0`。

- [x] **Step 4: colcon 编译 + 测试 + 启动**

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/ros2_colcon.sh`，然后
`wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/ros2_node_check.sh`
Expected: `0 errors, 0 failures`；节点日志与 override 内容同 Task 3 Step 6。

- [x] **Step 5: Commit** —— `refactor(config): ROS2 出厂配置改用对齐后的建图键名`

---

### Task 7: 文档与收尾验证

**Files:**
- Modify: `docs/runbooks/ros1_deploy_runbook.md`
- Modify: `docs/superpowers/specs/2026-12-09-extrinsic-source-design.md`（补一句 `init_z` 部分已被取代）
- Modify: `docs/superpowers/specs/2026-12-10-config-naming-align-design.md`（状态行 + 文末验证记录）

- [x] **Step 1: 更新 runbook**

`git grep -nE 'planar_lock_enable|planar_lock_z|ground_follow_z|init_z|imu_init_samples|wheel_min_span' -- docs/runbooks/ros1_deploy_runbook.md`
逐处换成新键名；补一段"升级注意"：
- ROS1 出厂建图默认 `mapping.frontend.planar.mode: lock_zrp`（地面锁在 z=0，footprint 坐标系）；
- `sensor_height` 实机由 TF（`base_footprint ← 传感器`）推导，启动日志看 `[planar] sensor_height=… (TF …)`；
- **没有 TF 又要建图**（离线回放不含 `/tf` 的包）必须在配置里给 `mapping.frontend.planar.sensor_height`，
  否则建图前端启动报错、建图不可用（定位不受影响）；
- 现有地图不用重扫，但只有新建的图地面才在 z=0；有坡道的站点把建图、定位的 `mode` 分别改成 `ground_plane`；
- 手持建图用 `mode: none` + `map_manager.ground_posegraph_enable: true`。

- [x] **Step 2: 三套全量**

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/rs_full.sh`
Expected: 除 Global Constraints 列出的既有缺口外全部通过；`test_mapping_frontend_config` 21 个、
`test_lidar_ground` 全过、`test_session_map` 18 个。

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/cfgfull.sh`
Expected: `build_all_rc=0`，既有测试通过，节点日志含 `[planar] sensor_height=…` 与 Task 5 Step 5 列出的预期报错。

Run: `wsl -d Ubuntu-22.04 -- bash /home/jmq/slam_tools/ros2_colcon.sh`
Expected: `0 errors, 0 failures`。

- [x] **Step 3: 两份设计文档**

`2026-12-09-extrinsic-source-design.md` 的"统一日志/实现"里 `init_z` 那句后面加：
"（2026-12-10 更新：`init_z` 已被 `mapping.frontend.planar.sensor_height` 取代，见
`2026-12-10-config-naming-align-design.md`）"。
`2026-12-10-config-naming-align-design.md` 状态行改成"已实现（见文末验证）；尚未部署"，文末追加三套验证的关键数字。

- [x] **Step 4: Commit** —— `docs: 建图/定位键名对齐后的 runbook 说明与验证记录`

---

## 执行记录（2026-12-10，inline 执行）

7 个任务全部完成并提交（`master`；未出包、未部署）。台账：
`.superpowers/sdd/2026-12-10-config-naming-align/progress.md`（不入库）。

| 任务 | 提交 | 与计划的出入 |
|---|---|---|
| 1 | `1b7d46eb` | 无 |
| 2 | `1c546b12` | 多做了"`z` / `sensor_height` 非数字时报错并指明键名"（原解析器静默失败） |
| 3 | `8dec3d69` | 高度取 `TF base_footprint ← imu_frame`；`writeCoreOverride` 写完校验，写不进去时退回只含外参的版本 |
| 4 | `e267e838` | 高度按 IMU body 算（右乘 `(imu ← lidar)⁻¹`，外参为单位阵时即 lidar 高度）；原地覆盖走 `.tmp` + rename |
| 追加 | `c3279f89` | **计划外，用户决定。** Task 5 Step 5 写的"此时建图前端不可用，定位不受影响"是错的：容器实测 `SlamPipeline::init` 一启动就创建全部配置的模块，前端解析失败 → 整条 pipeline `init failed` → 节点 FATAL 退出，定位也没有。改为告警 + 按 `none`；测试 `LockZrpWithoutHeightFailsToParse` 相应改成 `LockZrpWithoutHeightDegradesToNone` |
| 5 | `820e3fd7` | Step 5 的预期按上面更正：无 TF 时节点照常启动，`[FLIO2] planar mode=none z=0 sensor_height=0`，切建图 `mode 1 -> ok` |
| 6 | `7208dab6` | `SensorHeightRealConfigsKeepOtherLeaves` 改成与"基底里有没有该键"无关（出厂配置现在有了）；契约测试按设计表钉死每份的 `mode` |
| 7 | 文档提交 | runbook §17（含现场配置巡查结果）；两份设计文档的实施说明；三套全量的数字见设计文档"实施记录与验证" |

验证汇总：

- 核心 standalone 全量：57 个测试程序、475 个用例通过（比基线多 21 个 = 本次新增）；唯一失败的
  `test_grid_map_generator`（3 个用例）是基线就有的。
- ROS1 melodic 容器全量：编译通过，既有测试全过；节点无 TF / 有 TF → 切建图两条路径实测。
- ROS2（Humble）：colcon 32 tests / 0 failures；起节点 6 个场景实测（同帧有 TF / 两帧有 TF / 无 TF / TF 给负值 /
  `lock_zrp` 有 TF / `lock_zrp` 无 TF）。
- 7 份出厂 yaml 相对改动前逐叶子对比：只删旧键、改名、新增三个叶子，0 个叶子改值。
