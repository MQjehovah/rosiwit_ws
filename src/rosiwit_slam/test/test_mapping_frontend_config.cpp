// test/test_mapping_frontend_config.cpp
//
// 建图前端的配置键 (docs/superpowers/specs/2026-12-06-wheel-odometry-mapping-design.md D4/D6):
//   mapping.odom_mode: none | fuse | factor  (gate 已删除 -> 报错并按 none)
//   mapping.frontend.wheel_* / scale_lidar_noise_by_residuals / genz_p2p_cov_scale
//
// 键名对齐 (docs/superpowers/specs/2026-12-10-config-naming-align-design.md): 建图与定位是同一个意思的键
// 用同一个名字 —— imu_calib_samples、odom_vel_min_span / odom_vel_max_span (与定位的 motion_prior.* 同名)。
// 同义不同名的旧键 (imu_init_samples / imu_init_num / wheel_min_span / wheel_max_span) 不读, 只告警。
#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <string>

#include "algorithms/fast_lio2/map_builder/commons.h"
#include "algorithms/fast_lio2/map_builder/imu_processor.h"
#include "slam_core/slam_factory.h"

namespace {

std::string writeTempYaml(const std::string& name, const std::string& content) {
    const std::string path = std::string("/tmp/") + name;
    std::ofstream f(path);
    f << content;
    return path;
}

const char* kWheelYaml = R"(
mapping:
  odom_mode: fuse
  frontend:
    wheel_speed_sigma: 0.08
    wheel_zero_sigma: 0.02
    odom_vel_min_span: 0.12
    odom_vel_max_span: 0.3
    wheel_stop_span: 0.4
    wheel_min_speed: 0.08
    scale_lidar_noise_by_residuals: false
    genz_p2p_cov_scale: 0.2
)";

}  // namespace

TEST(MappingFrontendConfig, ReadsOdomModeAndWheelKeys) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_wheel.yaml", kWheelYaml), cfg));
    EXPECT_EQ(cfg.odom_mode, "fuse");
    EXPECT_TRUE(cfg.odom_fuse);
    EXPECT_DOUBLE_EQ(cfg.wheel_speed_sigma, 0.08);
    EXPECT_DOUBLE_EQ(cfg.wheel_zero_sigma, 0.02);
    EXPECT_DOUBLE_EQ(cfg.odom_vel_min_span, 0.12);
    EXPECT_DOUBLE_EQ(cfg.odom_vel_max_span, 0.3);
    EXPECT_DOUBLE_EQ(cfg.wheel_stop_span, 0.4);
    EXPECT_DOUBLE_EQ(cfg.wheel_min_speed, 0.08);
    EXPECT_FALSE(cfg.scale_lidar_noise_by_residuals);
    EXPECT_DOUBLE_EQ(cfg.genz_p2p_cov_scale, 0.2);
}

// 配置里没写: 轮速融合关 (手持建图仪这类没有 /odom 的设备), 激光噪声定标开, 窗口取设计值,
// λ_po 取 GenZ-LIO 的默认值 (GenZ 路径下非平面点的点到点残差没有开关, 见 test_lidar_genz_p2p).
TEST(MappingFrontendConfig, DefaultsWhenAbsent) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_empty.yaml", "global:\n  input:\n    lidar_min_range: 0.5\n"), cfg));
    EXPECT_EQ(cfg.odom_mode, "none");
    EXPECT_FALSE(cfg.odom_fuse);
    EXPECT_DOUBLE_EQ(cfg.wheel_speed_sigma, 0.05);
    EXPECT_DOUBLE_EQ(cfg.wheel_zero_sigma, 0.03);
    EXPECT_DOUBLE_EQ(cfg.odom_vel_min_span, 0.1);
    EXPECT_DOUBLE_EQ(cfg.odom_vel_max_span, 0.2);
    EXPECT_DOUBLE_EQ(cfg.wheel_stop_span, 0.25);
    EXPECT_EQ(cfg.imu_calib_samples, 20);
    EXPECT_DOUBLE_EQ(cfg.wheel_min_speed, 0.05);
    EXPECT_TRUE(cfg.scale_lidar_noise_by_residuals);
    EXPECT_DOUBLE_EQ(cfg.genz_p2p_cov_scale, 0.05);
}

TEST(MappingFrontendConfig, RemovedGateModeFallsBackToNone) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_gate.yaml", "mapping:\n  odom_mode: gate\n"), cfg));
    EXPECT_EQ(cfg.odom_mode, "none");
    EXPECT_FALSE(cfg.odom_fuse);
}

TEST(MappingFrontendConfig, UnknownModeFallsBackToNone) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_typo.yaml", "mapping:\n  odom_mode: fused\n"), cfg));
    EXPECT_EQ(cfg.odom_mode, "none");
    EXPECT_FALSE(cfg.odom_fuse);
}

// 配置里没写 odom_mode (旧配置 / 没有轮速的设备) 是合法的: 静默按 none, 不报错.
TEST(MappingFrontendConfig, AbsentOdomModeIsSilentlyNone) {
    Config cfg;
    testing::internal::CaptureStderr();
    const bool ok = parseFastLio2Config(writeTempYaml("fl2_absent.yaml", "mapping:\n  frontend:\n    lidar_min_range: 0.5\n"), cfg);
    const std::string err = testing::internal::GetCapturedStderr();
    ASSERT_TRUE(ok);
    EXPECT_EQ(cfg.odom_mode, "none");
    EXPECT_EQ(err.find("odom_mode"), std::string::npos) << err;
}

// 写错的取值要报出来 (现场配置改错时能从日志看到).
TEST(MappingFrontendConfig, UnknownModeIsReported) {
    Config cfg;
    testing::internal::CaptureStderr();
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_typo2.yaml", "mapping:\n  odom_mode: fused\n"), cfg));
    const std::string err = testing::internal::GetCapturedStderr();
    EXPECT_NE(err.find("fused"), std::string::npos) << err;
}

// factor = 只给后端加因子, 前端不用轮速.
TEST(MappingFrontendConfig, FactorModeDoesNotFuseInFrontend) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_factor.yaml", "mapping:\n  odom_mode: factor\n"), cfg));
    EXPECT_EQ(cfg.odom_mode, "factor");
    EXPECT_FALSE(cfg.odom_fuse);
}

// ---- 键名对齐 (2026-12-10): imu_calib_samples / odom_vel_min_span / odom_vel_max_span ----
TEST(MappingFrontendConfig, ReadsRenamedImuAndWheelKeys) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_new_names.yaml",
        "mapping:\n  frontend:\n    imu_calib_samples: 77\n"
        "    odom_vel_min_span: 0.12\n    odom_vel_max_span: 0.3\n"), cfg));
    EXPECT_EQ(cfg.imu_calib_samples, 77);
    EXPECT_DOUBLE_EQ(cfg.odom_vel_min_span, 0.12);
    EXPECT_DOUBLE_EQ(cfg.odom_vel_max_span, 0.3);
}

// 旧键名 (与定位同义不同名) 不读: 三个旧位置 (mapping.frontend / global.input / 根节点) 都不读, 取代码默认.
TEST(MappingFrontendConfig, LegacyImuAndWheelNamesAreNotRead) {
    Config cfg;
    testing::internal::CaptureStderr();   // 旧键会告警 (见 LegacyNamesWarnWithReplacement), 这里不关心
    const bool ok = parseFastLio2Config(writeTempYaml("fl2_legacy_names.yaml",
        "imu_init_samples: 50\nimu_init_num: 50\nwheel_min_span: 0.3\nwheel_max_span: 0.4\n"
        "global:\n  input:\n    imu_init_samples: 50\n    imu_init_num: 50\n"
        "    wheel_min_span: 0.3\n    wheel_max_span: 0.4\n"
        "mapping:\n  frontend:\n    imu_init_samples: 50\n    imu_init_num: 50\n"
        "    wheel_min_span: 0.3\n    wheel_max_span: 0.4\n"), cfg);
    testing::internal::GetCapturedStderr();
    ASSERT_TRUE(ok);
    EXPECT_EQ(cfg.imu_calib_samples, 20);
    EXPECT_DOUBLE_EQ(cfg.odom_vel_min_span, 0.1);
    EXPECT_DOUBLE_EQ(cfg.odom_vel_max_span, 0.2);
}

// 旧键名残留 (现场配置里可能还有): 不报错, 但告警里给出新键名.
TEST(MappingFrontendConfig, LegacyNamesWarnWithReplacement) {
    Config cfg;
    testing::internal::CaptureStderr();
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_legacy_warn.yaml",
        "mapping:\n  frontend:\n    imu_init_samples: 50\n    wheel_min_span: 0.3\n"
        "    wheel_max_span: 0.4\n"), cfg));
    const std::string err = testing::internal::GetCapturedStderr();
    EXPECT_NE(err.find("imu_init_samples"), std::string::npos) << err;
    EXPECT_NE(err.find("mapping.frontend.imu_calib_samples"), std::string::npos) << err;
    EXPECT_NE(err.find("wheel_min_span"), std::string::npos) << err;
    EXPECT_NE(err.find("mapping.frontend.odom_vel_min_span"), std::string::npos) << err;
    EXPECT_NE(err.find("mapping.frontend.odom_vel_max_span"), std::string::npos) << err;
    // 告警归告警, 旧键的值不进配置
    EXPECT_EQ(cfg.imu_calib_samples, 20);
    EXPECT_DOUBLE_EQ(cfg.odom_vel_min_span, 0.1);
}

// 配置里没有旧键时不产生告警 (新写的配置不该被刷屏).
TEST(MappingFrontendConfig, NoWarningWithoutLegacyNames) {
    Config cfg;
    testing::internal::CaptureStderr();
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_new_names_clean.yaml",
        "mapping:\n  frontend:\n    imu_calib_samples: 77\n    odom_vel_min_span: 0.12\n"
        "    planar:\n      mode: lock_zrp\n      z: 0.0\n      sensor_height: 1.044\n"), cfg));
    const std::string err = testing::internal::GetCapturedStderr();
    EXPECT_EQ(err.find("已废弃"), std::string::npos) << err;
    EXPECT_EQ(err.find("WARN"), std::string::npos) << err;
}

// ---- 地面/姿态约束 mapping.frontend.planar.{mode, z, sensor_height} (2026-12-10) ----
// 键名与定位的 localization.planar.* 一致 (两边分别配置, 定位侧不动); 取代旧的 planar_lock_enable /
// planar_lock_z / planar_lock_roll_pitch / ground_follow_z / init_z 五个键.
//   lock_zrp:     每帧 z := planar.z + planar.sensor_height, v.z = 0, roll/pitch 锁到首帧平地姿态 (保留 yaw)
//   ground_plane: 跟地面走 (n·v = 0 软量测), 保留坡度, 不锁高度
//   none:         不约束
TEST(MappingFrontendConfig, PlanarDefaultsWhenAbsent) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_planar_absent.yaml",
        "mapping:\n  frontend:\n    gravity_align: true\n"), cfg));
    EXPECT_EQ(cfg.planar_mode, "none");
    EXPECT_DOUBLE_EQ(cfg.planar_z, 0.0);
    EXPECT_DOUBLE_EQ(cfg.planar_sensor_height, 0.0);
    EXPECT_DOUBLE_EQ(planarBodyZ(cfg), 0.0);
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

TEST(MappingFrontendConfig, PlanarGroundPlaneModeIsRead) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_planar_gp.yaml",
        "mapping:\n  frontend:\n    planar:\n      mode: ground_plane\n      z: 0.2\n      sensor_height: 1\n"), cfg));
    EXPECT_EQ(cfg.planar_mode, "ground_plane");
    EXPECT_DOUBLE_EQ(cfg.planar_z, 0.2);
    EXPECT_DOUBLE_EQ(cfg.planar_sensor_height, 1.0);
    EXPECT_DOUBLE_EQ(planarBodyZ(cfg), 1.2);
}

// 旧键在三个旧位置 (根节点 / global.input / mapping.frontend) 都不读: 不做新旧位置回退.
TEST(MappingFrontendConfig, LegacyPlanarKeysAreNotRead) {
    Config cfg;
    testing::internal::CaptureStderr();   // 旧键会告警 (见 LegacyPlanarKeysWarnWithReplacement), 这里不关心
    const bool ok = parseFastLio2Config(writeTempYaml("fl2_planar_legacy.yaml",
        "planar_lock_enable: true\nplanar_lock_z: 3.0\ninit_z: 3.0\n"
        "global:\n  input:\n    planar_lock_enable: true\n    planar_lock_z: 2.0\n    init_z: 2.0\n"
        "    ground_follow_z: true\n"
        "mapping:\n  frontend:\n    planar_lock_enable: true\n    planar_lock_z: 1.5\n"
        "    planar_lock_roll_pitch: true\n    ground_follow_z: true\n    init_z: 1.0\n"), cfg);
    testing::internal::GetCapturedStderr();
    ASSERT_TRUE(ok);
    EXPECT_EQ(cfg.planar_mode, "none");
    EXPECT_DOUBLE_EQ(cfg.planar_z, 0.0);
    EXPECT_DOUBLE_EQ(cfg.planar_sensor_height, 0.0);
}

// 新块只从 mapping.frontend.planar 读: 放到 global.input.planar 下不算。
TEST(MappingFrontendConfig, PlanarBlockIsNotReadFromGlobalInput) {
    Config cfg;
    testing::internal::CaptureStderr();
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_planar_gin.yaml",
        "global:\n  input:\n    planar:\n      mode: lock_zrp\n      sensor_height: 1.0\n"), cfg));
    EXPECT_EQ(cfg.planar_mode, "none");
    EXPECT_DOUBLE_EQ(cfg.planar_sensor_height, 0.0);
    // 不读, 但要告警指出该放哪 —— 旧键以前就住在 global.input, 放错是很自然的失误, 不能让人以为锁了地面
    const std::string err = testing::internal::GetCapturedStderr();
    EXPECT_NE(err.find("global.input"), std::string::npos) << err;
    EXPECT_NE(err.find("mapping.frontend.planar"), std::string::npos) << err;
}

// 同理: 根节点下的 planar / frontend.planar 也不读, 同样告警
TEST(MappingFrontendConfig, MisplacedPlanarBlockAtRootWarns) {
    for (const std::string where : {std::string("planar:\n  mode: lock_zrp\n  sensor_height: 1.0\n"),
                                    std::string("frontend:\n  planar:\n    mode: lock_zrp\n    sensor_height: 1.0\n")}) {
        Config cfg;
        testing::internal::CaptureStderr();
        ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_planar_root.yaml", where), cfg)) << where;
        EXPECT_EQ(cfg.planar_mode, "none") << where;
        EXPECT_DOUBLE_EQ(cfg.planar_sensor_height, 0.0) << where;
        const std::string err = testing::internal::GetCapturedStderr();
        EXPECT_NE(err.find("planar"), std::string::npos) << where << "\n" << err;
        EXPECT_NE(err.find("mapping.frontend.planar"), std::string::npos) << where << "\n" << err;
    }
}

// 枚举外 (含定位侧才有、建图不支持的 mount_lock / scan_plane, 以及拼错 / 空值) 一律解析报错,
// 不静默当成 none. 否则现场以为锁了地面, 实际没锁.
TEST(MappingFrontendConfig, UnknownPlanarModeFailsToParse) {
    for (const char* bad : {"mount_lock", "scan_plane", "lock", "Lock_Zrp", "''"}) {
        Config cfg;
        EXPECT_FALSE(parseFastLio2Config(writeTempYaml("fl2_planar_bad.yaml",
            std::string("mapping:\n  frontend:\n    planar:\n      mode: ") + bad + "\n"
                        "      sensor_height: 1.044\n"), cfg)) << bad;
    }
    Config fresh;
    EXPECT_FALSE(parseFastLio2Config(writeTempYaml("fl2_planar_noval.yaml",
        "mapping:\n  frontend:\n    planar:\n      mode:\n"), fresh));
    // 报错信息里带上不认识的值
    Config cfg;
    testing::internal::CaptureStderr();
    EXPECT_FALSE(parseFastLio2Config(writeTempYaml("fl2_planar_bad2.yaml",
        "mapping:\n  frontend:\n    planar:\n      mode: mount_lock\n"), cfg));
    const std::string err = testing::internal::GetCapturedStderr();
    EXPECT_NE(err.find("mount_lock"), std::string::npos) << err;
    EXPECT_NE(err.find("mapping.frontend.planar.mode"), std::string::npos) << err;
}

// lock_zrp 需要正的离地高度。没有可用的 (z + sensor_height <= 0: 没有 TF、配置里也没给) 时不能照锁 ——
// 否则 IMU body 被锁在 z<=0, 地面建在 "-安装高度", 与定位的 lock_zrp (车体在安装高度) 差一个安装高度。
// 也不报错: pipeline 一启动就创建建图前端, 解析失败会让整条 pipeline (连定位) 起不来 (2026-12-10 容器实测;
// 用户决定) —— 打一条醒目告警, 按 none 处理。
TEST(MappingFrontendConfig, LockZrpWithoutHeightDegradesToNone) {
    const char* head = "mapping:\n  frontend:\n    planar:\n";
    auto parses = [&](const char* body, Config* c) {
        *c = Config();   // 每次都用干净的 Config: 解析器以传入值的现有内容为默认, 复用会串
        return parseFastLio2Config(writeTempYaml("fl2_lock.yaml", std::string(head) + body), *c);
    };
    Config c;
    // 没有可用的高度: 解析成功, 告警说明原因, 按 none
    for (const char* body : {"      mode: lock_zrp\n",
                             "      mode: lock_zrp\n      z: 0.0\n      sensor_height: 0.0\n",
                             "      mode: lock_zrp\n      z: -2.0\n      sensor_height: 1.044\n"}) {
        testing::internal::CaptureStderr();
        const bool ok = parses(body, &c);
        const std::string err = testing::internal::GetCapturedStderr();
        ASSERT_TRUE(ok) << body << err;
        EXPECT_EQ(c.planar_mode, "none") << body;
        EXPECT_NE(err.find("lock_zrp"), std::string::npos) << body << "\n" << err;
        EXPECT_NE(err.find("sensor_height"), std::string::npos) << body << "\n" << err;
        EXPECT_NE(err.find("按 none"), std::string::npos) << body << "\n" << err;
    }
    // 只要 z + sensor_height > 0 就是 lock_zrp, 且没有降级告警 (两项都给, 或只给其中一项)
    for (const char* body : {"      mode: lock_zrp\n      z: 0.0\n      sensor_height: 1.044\n",
                             "      mode: lock_zrp\n      z: 1.2\n"}) {
        testing::internal::CaptureStderr();
        const bool ok = parses(body, &c);
        const std::string err = testing::internal::GetCapturedStderr();
        ASSERT_TRUE(ok) << body << err;
        EXPECT_EQ(c.planar_mode, "lock_zrp") << body;
        EXPECT_EQ(err.find("按 none"), std::string::npos) << body << "\n" << err;
    }
    // ground_plane / none 不要求高度, 也不降级
    for (const char* body : {"      mode: ground_plane\n", "      mode: none\n"}) {
        testing::internal::CaptureStderr();
        const bool ok = parses(body, &c);
        const std::string err = testing::internal::GetCapturedStderr();
        ASSERT_TRUE(ok) << body << err;
        EXPECT_NE(c.planar_mode, "lock_zrp") << body;
        EXPECT_EQ(err.find("按 none"), std::string::npos) << body << "\n" << err;
    }
}

// z / sensor_height 不是数字: 这个值每帧直接写进状态, 坏值会把整个状态带坏 -> 解析报错, 且信息里指明是哪个键。
// 注意 YAML 原生写法 (.nan / .inf / -.inf, yaml-cpp 的 emitter 输出非有限 double 用的就是它) 在 yaml-cpp 0.7 里
// 能被 as<double>() 解开, 所以核心自己要挡 (nan / inf 不带点的写法是 yaml-cpp 抛异常)。
TEST(MappingFrontendConfig, NonNumericPlanarValuesFailToParse) {
    for (const char* mode : {"none", "lock_zrp", "ground_plane"}) {
        for (int bad = 0; bad < 2; ++bad) {          // 0 = z 坏, 1 = sensor_height 坏
            for (const char* val : {"nan", "inf", "-inf", "abc", "''", ".nan", ".NaN", ".inf", ".Inf", "-.inf"}) {
                const std::string z = (bad == 0) ? val : "0.0";
                const std::string h = (bad == 1) ? val : "1.0";
                Config cfg;
                testing::internal::CaptureStderr();
                const bool ok = parseFastLio2Config(writeTempYaml("fl2_planar_badnum.yaml",
                    std::string("mapping:\n  frontend:\n    planar:\n      mode: ") + mode +
                    "\n      z: " + z + "\n      sensor_height: " + h + "\n"), cfg);
                const std::string err = testing::internal::GetCapturedStderr();
                EXPECT_FALSE(ok) << mode << " z=" << z << " sensor_height=" << h << "\n" << err;
                // 报错里指明是哪个键
                EXPECT_NE(err.find(std::string("mapping.frontend.planar.") + (bad == 0 ? "z" : "sensor_height")),
                          std::string::npos)
                    << mode << " z=" << z << " sensor_height=" << h << "\n" << err;
            }
        }
    }
    for (const char* key : {"z", "sensor_height"}) {
        Config cfg;
        testing::internal::CaptureStderr();
        EXPECT_FALSE(parseFastLio2Config(writeTempYaml("fl2_planar_badnum2.yaml",
            std::string("mapping:\n  frontend:\n    planar:\n      ") + key + ": abc\n"), cfg)) << key;
        const std::string err = testing::internal::GetCapturedStderr();
        EXPECT_NE(err.find(std::string("mapping.frontend.planar.") + key), std::string::npos)
            << key << "\n" << err;
    }
}

// planar 块的形状不对 (标量 / 序列): 报错并指明键。解析器的外层 catch 会吞掉异常文本 —— 不处理的话
// 现场看到的是 "init failed" 却不知道是哪个键, 整条 pipeline (连定位) 起不来。
TEST(MappingFrontendConfig, MalformedPlanarBlockFailsToParse) {
    for (const char* body : {"    planar: lock_zrp\n", "    planar: none\n",
                             "    planar: [lock_zrp]\n", "    planar:\n      - lock_zrp\n"}) {
        Config cfg;
        testing::internal::CaptureStderr();
        const bool ok = parseFastLio2Config(writeTempYaml("fl2_planar_shape.yaml",
            std::string("mapping:\n  frontend:\n") + body), cfg);
        const std::string err = testing::internal::GetCapturedStderr();
        EXPECT_FALSE(ok) << body;
        EXPECT_NE(err.find("mapping.frontend.planar"), std::string::npos) << body << "\n" << err;
    }
    // 空块 (planar: 后面什么都没写) = 什么都没配: 按默认 (none), 不报错也不告警
    Config cfg;
    testing::internal::CaptureStderr();
    EXPECT_TRUE(parseFastLio2Config(writeTempYaml("fl2_planar_emptyblk.yaml",
        "mapping:\n  frontend:\n    planar:\n"), cfg));
    EXPECT_EQ(testing::internal::GetCapturedStderr().find("planar"), std::string::npos);
    EXPECT_EQ(cfg.planar_mode, "none");
}

// 旧键残留 (现场配置里可能还有): 不报错, 但告警里给出新键名.
TEST(MappingFrontendConfig, LegacyPlanarKeysWarnWithReplacement) {
    Config cfg;
    testing::internal::CaptureStderr();
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_planar_warn.yaml",
        "init_z: 1.0\nmapping:\n  frontend:\n    planar_lock_enable: true\n    planar_lock_z: 1.5\n"
        "    planar_lock_roll_pitch: true\n    ground_follow_z: false\n"), cfg));
    const std::string err = testing::internal::GetCapturedStderr();
    for (const char* old : {"planar_lock_enable", "planar_lock_z", "planar_lock_roll_pitch",
                            "ground_follow_z", "init_z"}) {
        EXPECT_NE(err.find(old), std::string::npos) << old << "\n" << err;
    }
    EXPECT_NE(err.find("mapping.frontend.planar.mode"), std::string::npos) << err;
    EXPECT_NE(err.find("mapping.frontend.planar.z"), std::string::npos) << err;
    EXPECT_NE(err.find("mapping.frontend.planar.sensor_height"), std::string::npos) << err;
    // 告警归告警, 旧键的值不进配置
    EXPECT_EQ(cfg.planar_mode, "none");
    EXPECT_DOUBLE_EQ(cfg.planar_sensor_height, 0.0);
}

// 建图前端 (fast_lio2) 的 init 跟着解析结果走: lock_zrp 可用; 没有高度时降级为 none 照常起来 (只有枚举外的值才失败).
TEST(MappingFrontendConfig, FastLio2FrontendInitFollowsPlanarConfig) {
    const char* head = "mapping:\n  frontend:\n    planar:\n";
    {
        auto fe = rosiwit_slam::SlamFactory::createFrontend("fast_lio2_frontend");
        ASSERT_TRUE(fe);
        EXPECT_TRUE(fe->init(writeTempYaml("fl2_fe_lock.yaml",
            std::string(head) + "      mode: lock_zrp\n      z: 0.0\n      sensor_height: 1.044\n")));
    }
    {
        auto fe = rosiwit_slam::SlamFactory::createFrontend("fast_lio2_frontend");
        ASSERT_TRUE(fe);
        EXPECT_FALSE(fe->init(writeTempYaml("fl2_fe_bad.yaml", std::string(head) + "      mode: mount_lock\n")));
    }
    {
        // 没有可用的高度: 不挡启动 (pipeline 一启动就建前端, 失败会连定位一起带倒), 降级为 none
        auto fe = rosiwit_slam::SlamFactory::createFrontend("fast_lio2_frontend");
        ASSERT_TRUE(fe);
        testing::internal::CaptureStderr();
        EXPECT_TRUE(fe->init(writeTempYaml("fl2_fe_noheight.yaml", std::string(head) + "      mode: lock_zrp\n")));
        EXPECT_NE(testing::internal::GetCapturedStderr().find("按 none"), std::string::npos);
    }
}

// point_lio 与 fast_lio2 共用解析器但不施加这些约束: mode 不是 none 时 init 失败, 不静默忽略.
TEST(MappingFrontendConfig, PointLioRejectsNonNonePlanarMode) {
    const char* head = "mapping:\n  frontend:\n    planar:\n";
    for (const char* mode : {"lock_zrp", "ground_plane"}) {
        auto fe = rosiwit_slam::SlamFactory::createFrontend("point_lio_frontend");
        ASSERT_TRUE(fe);
        EXPECT_FALSE(fe->init(writeTempYaml("fl2_pointlio_lock.yaml",
            std::string(head) + "      mode: " + mode + "\n      sensor_height: 1.0\n"))) << mode;
    }
    auto fe = rosiwit_slam::SlamFactory::createFrontend("point_lio_frontend");
    ASSERT_TRUE(fe);
    EXPECT_TRUE(fe->init(writeTempYaml("fl2_pointlio_none.yaml", std::string(head) + "      mode: none\n")));
}

// 旧配置位置 (global.input.odom_mode) 仍兼容.
TEST(MappingFrontendConfig, LegacyLocationStillRead) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_legacy.yaml", "global:\n  input:\n    odom_mode: fuse\n"), cfg));
    EXPECT_EQ(cfg.odom_mode, "fuse");
    EXPECT_TRUE(cfg.odom_fuse);
}

// 已删除的键留在配置文件里不报错 (现场配置里可能还有). genz_point_to_point 被忽略后的行为见
// test_lidar_genz_p2p 的 StalePointToPointKeyIsIgnored.
TEST(MappingFrontendConfig, RemovedKeysAreIgnored) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_oldkeys.yaml", R"(
mapping:
  frontend:
    odom_sigma_pos: 0.02
    odom_velocity_sigma: 0.15
    odom_speed_sigma: 0.1
    zupt_sigma: 0.03
    genz_point_to_point: false
)"), cfg));
    EXPECT_EQ(cfg.odom_mode, "none");
    EXPECT_DOUBLE_EQ(cfg.genz_p2p_cov_scale, 0.05);
}

// ---- 雷达->IMU 外参: 只从 global.extrinsics 读 (2026-12-09) ----
// 安装外参是建图前端 / 定位管线 / livo 共享的标定量, 标准位置是 global.extrinsics;
// 不做"先读新位置、没有再读旧位置"的回退: 旧位置 (根节点 r_il/t_il/esti_il,
// mapping.frontend 下同名键) 一律不读, 改了旧位置不会生效。
TEST(MappingFrontendConfig, ExtrinsicIsReadFromGlobalExtrinsics) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_ext.yaml", R"(
global:
  extrinsics:
    imu_lidar_rotation: [0, 0, 1, 0, 1, 0, -1, 0, 0]
    imu_lidar_translation: [0.1, 0.2, 0.3]
    estimate_imu_lidar_extrinsic: true
)"), cfg));
    EXPECT_DOUBLE_EQ(cfg.r_il(0, 2), 1.0);
    EXPECT_DOUBLE_EQ(cfg.r_il(2, 0), -1.0);
    EXPECT_DOUBLE_EQ(cfg.r_il(0, 0), 0.0);
    EXPECT_DOUBLE_EQ(cfg.t_il.x(), 0.1);
    EXPECT_DOUBLE_EQ(cfg.t_il.y(), 0.2);
    EXPECT_DOUBLE_EQ(cfg.t_il.z(), 0.3);
    EXPECT_TRUE(cfg.esti_il);
}

TEST(MappingFrontendConfig, ExtrinsicIsNotReadFromLegacyLocations) {
    Config cfg;
    ASSERT_TRUE(parseFastLio2Config(writeTempYaml("fl2_ext_legacy.yaml", R"(
r_il: [0, 0, 1, 0, 1, 0, -1, 0, 0]
t_il: [9.0, 8.0, 7.0]
esti_il: true
mapping:
  frontend:
    imu_lidar_rotation: [0, 0, 1, 0, 1, 0, -1, 0, 0]
    imu_lidar_translation: [5.0, 5.0, 5.0]
    estimate_imu_lidar_extrinsic: true
)"), cfg));
    // 旧位置都不读: 保持默认 (单位阵 / 零 / 不在线估计)
    EXPECT_DOUBLE_EQ(cfg.r_il(0, 0), 1.0);
    EXPECT_DOUBLE_EQ(cfg.r_il(0, 2), 0.0);
    EXPECT_DOUBLE_EQ(cfg.t_il.norm(), 0.0);
    EXPECT_FALSE(cfg.esti_il);
}

TEST(MappingImu, PropagationResumesAtFirstSampleAfterOutage) {
    Config cfg;
    cfg.undistort_enable = false;
    cfg.imu_calib_samples = 3;
    auto kf = std::make_shared<IESKF>();
    IMUProcessor processor(cfg, kf);
    SyncPackage init;
    init.cloud_end_time = 10.0;
    const V3D gravity(0, 0, 9.81);
    for (double t : {9.98, 9.99, 10.0})
        init.imus.emplace_back(gravity, V3D::Zero(), t);
    ASSERT_TRUE(processor.initialize(init));

    // 缺口 400 ms，之后 100 ms 以 1 rad/s 转动，预积分应只覆盖后者。
    SyncPackage after;
    after.cloud_start_time = 10.4;
    after.cloud_end_time = 10.5;
    for (double t : {10.4, 10.45, 10.5})
        after.imus.emplace_back(gravity, V3D::UnitZ(), t);
    processor.undistort(after);
    const auto& rot = kf->x().r_wi;
    EXPECT_NEAR(std::atan2(rot(1, 0), rot(0, 0)), 0.1, 1e-6);
}

TEST(MappingImu, SplitsLookaheadIntervalAtScanEnd) {
    Config cfg;
    cfg.undistort_enable = false;
    cfg.imu_calib_samples = 3;
    auto kf = std::make_shared<IESKF>();
    IMUProcessor processor(cfg, kf);
    const V3D gravity(0, 0, 9.81);
    SyncPackage init;
    init.cloud_end_time = 10.0;
    for (double t : {9.98, 9.99, 10.0})
        init.imus.emplace_back(gravity, V3D::Zero(), t);
    ASSERT_TRUE(processor.initialize(init));

    // 角速度从 0 线性增加至 2 rad/s。10.02 的前瞻样本也会出现在第二包。
    SyncPackage frame;
    frame.cloud_start_time = 10.0;
    frame.cloud_end_time = 10.015;
    for (double t : {10.0, 10.01, 10.02})
        frame.imus.emplace_back(gravity, V3D(0, 0, 50.0 * (t - 10.0)), t);
    processor.undistort(frame);
    const auto& rot = kf->x().r_wi;
    EXPECT_NEAR(std::atan2(rot(1, 0), rot(0, 0)), 25.0 * 0.015 * 0.015, 1e-8);

    frame.cloud_start_time = frame.cloud_end_time;
    frame.cloud_end_time = 10.04;
    frame.imus.clear();
    for (double t : {10.02, 10.03, 10.04})
        frame.imus.emplace_back(gravity, V3D(0, 0, 50.0 * (t - 10.0)), t);
    processor.undistort(frame);
    EXPECT_NEAR(std::atan2(rot(1, 0), rot(0, 0)), 0.04, 1e-8);
}

TEST(MappingImu, DeskewsEachTimedReturnOnceIncludingZeroAndUnsortedPoints) {
    Config cfg;
    cfg.imu_calib_samples = 3;
    cfg.undistort_enable = true;
    auto kf = std::make_shared<IESKF>();
    IMUProcessor processor(cfg, kf);
    SyncPackage init;
    init.cloud_end_time = 10.;
    const V3D gravity(0, 0, 9.81);
    for (double t : {9.98, 9.99, 10.})
        init.imus.emplace_back(gravity, V3D::Zero(), t);
    ASSERT_TRUE(processor.initialize(init));
    kf->x().r_il = M3D::Identity();
    kf->x().t_il.setZero();
    kf->x().v = V3D::UnitX();
    for (int i = 0; i < 3; ++i) {
        SyncPackage frame;
        frame.cloud_start_time = 10. + .1*i;
        frame.cloud_end_time = 10. + .1*(i+1);
        for (int j = 1; j <= 5; ++j) {
            double t = frame.cloud_start_time + .02*j;
            frame.imus.emplace_back(gravity, V3D::Zero(), t);
        }
        frame.cloud.reset(new CloudType);
        for (float ms : {i == 0 ? 0.f : 75.f, 85.f, 20.f, 100.f}) {
            PointType p{};
            p.curvature = i == 2 ? 0.f : ms;
            p.x = i == 2 ? 3.f : 3.f - ms/1000.f;
            frame.cloud->push_back(p);
        }
        processor.undistort(frame);
        for (const auto& p : frame.cloud->points)
            EXPECT_NEAR(p.x, i == 2 ? 3. : 2.9, 1e-5) << "frame " << i << ", t_ms=" << p.curvature;
    }
}

TEST(MappingImu, DeskewUsesLidarLeverAndRotationThroughFrameEnd) {
    Config cfg;
    cfg.imu_calib_samples = 3;
    cfg.undistort_enable = true;
    auto kf = std::make_shared<IESKF>();
    IMUProcessor processor(cfg, kf);
    SyncPackage init;
    init.cloud_end_time = 10.;
    const V3D gravity(0, 0, 9.81);
    for (double t : {9.98, 9.99, 10.})
        init.imus.emplace_back(gravity, V3D::Zero(), t);
    ASSERT_TRUE(processor.initialize(init));
    const M3D mount = Eigen::AngleAxisd(.7, V3D::UnitY()).toRotationMatrix();
    const V3D lever(.25, .1, .8), target(4., .7, 1.);
    kf->x().r_il = mount;
    kf->x().t_il = lever;
    SyncPackage f;
    f.cloud_start_time = 10.;
    f.cloud_end_time = 10.1;
    f.cloud.reset(new CloudType);
    for (double t : {10., 10.02, 10.04, 10.06, 10.08})
        f.imus.emplace_back(gravity, V3D::UnitZ(), t);
    const auto lidarPoint = [&](double t) -> V3D {
        return mount.transpose() * (Eigen::AngleAxisd(-t, V3D::UnitZ()) * target - lever);
    };
    for (float ms : {0.f, 10.f, 95.f, 50.f, 100.f}) {
        const auto q = lidarPoint(ms * .001);
        PointType p{};
        p.x = q.x(); p.y = q.y(); p.z = q.z(); p.curvature = ms;
        f.cloud->push_back(p);
    }
    processor.undistort(f);
    for (const auto& p : f.cloud->points)
        EXPECT_LT((V3D(p.x,p.y,p.z) - lidarPoint(.1)).norm(), 1e-5) << p.curvature;
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
