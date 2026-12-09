// ============================================================================
// extrinsic_override.hpp — ROS2 层写给核心的外参 override YAML (纯文本处理, 不依赖 ROS)
//
// 安装外参在配置里只有一个位置: 顶层 global: -> extrinsics: (2026-12-09, 与 ROS1 一致)。
// 这里做两件事:
//   1) 把基底 YAML 里任何位置的外参键整行删掉 —— 根节点 r_il / t_il / esti_il / bbs_mount_r (ROS2
//      以前写在这里), mapping.frontend 与 global.extrinsics 下的 imu_lidar_* / estimate_imu_lidar_extrinsic;
//   2) 把 ROS2 层从 TF 解析出的值写进 global.extrinsics (基底里已有这一段就写进这一段, 没有就在
//      顶层 global: 下新建; 连 global: 都没有就在文件末尾新建一个)。
// override 文件里每个外参键因此只出现一次, 不会出现"同一个键写两遍, 取哪份未定义"的问题
// (yaml-cpp 遇到重复键取第一个, 写重了等于静默丢弃)。
// init_z 不是外参: 仍写根节点 (核心从根节点读它)。
// 其余内容 (含注释) 逐行原样保留。只处理块风格 (block style) 的 YAML —— 仓库里的配置都是。
// ============================================================================
#pragma once

#include <cstdio>
#include <sstream>
#include <string>
#include <vector>

namespace rosiwit_slam_ros2 {

struct ExtrinsicInjection {
    double imu_lidar_rot[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};   // IMU <- lidar 旋转 (行优先)
    double imu_lidar_trans[3] = {0, 0, 0};                     // IMU <- lidar 平移 (m)
    bool has_base_lidar_rot = false;
    double base_lidar_rot[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};   // base_link <- lidar 旋转 (BBS 车体系投影用)
    double init_z = 0.0;                                       // IMU body 的世界 z 初值
};

namespace extrinsic_override_detail {

/// t 是 "key: ..." 形式 (冒号紧跟键名, 后面可跟值/空白/注释)
inline bool startsWithKey(const std::string& t, const char* key) {
    const std::string k = std::string(key) + ":";
    return t.compare(0, k.size(), k) == 0;
}

/// 键名之后只剩空白或注释 ("global:" / "global:   # ..."): 即这个键的值在下面的块里
inline bool bareKey(const std::string& t, const char* key) {
    if (!startsWithKey(t, key)) return false;
    const size_t r = t.find_first_not_of(" \t", std::string(key).size() + 1);
    return r == std::string::npos || t[r] == '#';
}

/// 去掉行首空白与行尾的 \\r / 空白: t = 内容, indent = 缩进列数
inline void strip(const std::string& raw, std::string* t, size_t* indent) {
    const size_t b = raw.find_first_not_of(" \t");
    *indent = (b == std::string::npos) ? raw.size() : b;
    size_t e = raw.size();
    while (e > *indent && (raw[e - 1] == '\r' || raw[e - 1] == ' ' || raw[e - 1] == '\t')) --e;
    *t = raw.substr(*indent, e - *indent);
}

/// 外参键 (新旧位置的键名都算) 与 init_z: 基底里的这些行一律删掉, 由注入值取代
inline bool isExtrinsicKeyLine(const std::string& t) {
    static const char* kKeys[] = {
        "r_il", "t_il", "esti_il", "bbs_mount_r",
        "imu_lidar_rotation", "imu_lidar_translation", "estimate_imu_lidar_extrinsic",
    };
    for (const char* k : kKeys)
        if (startsWithKey(t, k)) return true;
    return startsWithKey(t, "init_z");
}

}  // namespace extrinsic_override_detail

/// 基底 YAML 文本 + 注入值 -> override YAML 文本 (见文件头)。
inline std::string makeExtrinsicOverrideYaml(const std::string& base_text, const ExtrinsicInjection& inj) {
    using namespace extrinsic_override_detail;
    const std::string nl = base_text.find("\r\n") != std::string::npos ? "\r\n" : "\n";

    // ---- 1) 逐行过基底: 删外参键, 记住顶层 global: 及其直接子项 extrinsics: 的位置 ----
    std::vector<std::string> lines;        // 保留的行 (不带换行符)
    long global_line = -1;                 // 顶层 "global:" 所在的保留行
    long extrinsics_line = -1;             // global 的直接子项 "extrinsics:" 所在的保留行
    size_t global_child_indent = 0;        // global 第一个子项的缩进列数 (0 = global 下还没有子项)
    size_t extrinsics_indent = 0;
    bool in_global = false;
    {
        std::istringstream in(base_text);
        std::string raw;
        while (std::getline(in, raw)) {
            std::string t;
            size_t ind = 0;
            strip(raw, &t, &ind);
            const bool blank = t.empty();
            const bool comment = !blank && t[0] == '#';
            // 顶层 (缩进为 0) 的非注释行决定当前是否在 global 段内
            if (!blank && !comment && ind == 0) in_global = bareKey(t, "global");
            if (isExtrinsicKeyLine(t)) continue;
            if (in_global && !blank && !comment) {
                if (ind == 0) {
                    if (global_line < 0) global_line = static_cast<long>(lines.size());
                } else if (global_line >= 0) {
                    // 层级按缩进判断: 只有与 global 其它子项同缩进的 extrinsics: 才是目标,
                    // 更深一层碰巧同名的键 (如 global.input.extrinsics) 不算
                    if (global_child_indent == 0) global_child_indent = ind;
                    if (extrinsics_line < 0 && ind == global_child_indent && bareKey(t, "extrinsics")) {
                        extrinsics_line = static_cast<long>(lines.size());
                        extrinsics_indent = ind;
                    }
                }
            }
            std::string kept = raw;
            if (!kept.empty() && kept.back() == '\r') kept.pop_back();
            lines.push_back(kept);
        }
    }

    // ---- 2) 注入值 (不带缩进与换行) ----
    char buf[512];
    std::vector<std::string> values;
    std::snprintf(buf, sizeof(buf),
                  "imu_lidar_rotation: [%.8f, %.8f, %.8f, %.8f, %.8f, %.8f, %.8f, %.8f, %.8f]"
                  "   # IMU<-lidar, from TF (injected by ROS2 layer)",
                  inj.imu_lidar_rot[0], inj.imu_lidar_rot[1], inj.imu_lidar_rot[2],
                  inj.imu_lidar_rot[3], inj.imu_lidar_rot[4], inj.imu_lidar_rot[5],
                  inj.imu_lidar_rot[6], inj.imu_lidar_rot[7], inj.imu_lidar_rot[8]);
    values.push_back(buf);
    std::snprintf(buf, sizeof(buf), "imu_lidar_translation: [%.8f, %.8f, %.8f]",
                  inj.imu_lidar_trans[0], inj.imu_lidar_trans[1], inj.imu_lidar_trans[2]);
    values.push_back(buf);
    values.push_back("estimate_imu_lidar_extrinsic: false   # ROS layer feeds IMU body; never estimate extrinsic online");
    if (inj.has_base_lidar_rot) {
        std::snprintf(buf, sizeof(buf),
                      "bbs_mount_r: [%.8f, %.8f, %.8f, %.8f, %.8f, %.8f, %.8f, %.8f, %.8f]"
                      "   # base<-lidar rotation for BBS car-frame projection",
                      inj.base_lidar_rot[0], inj.base_lidar_rot[1], inj.base_lidar_rot[2],
                      inj.base_lidar_rot[3], inj.base_lidar_rot[4], inj.base_lidar_rot[5],
                      inj.base_lidar_rot[6], inj.base_lidar_rot[7], inj.base_lidar_rot[8]);
        values.push_back(buf);
    }
    const auto pad = [](size_t n) { return std::string(n, ' '); };
    // global 子项的缩进: 跟随基底 (2 空格 / 4 空格都行), global 下还没有子项时用 2 空格
    const size_t child_indent = global_child_indent ? global_child_indent : 2;

    // ---- 3) 输出: 原有行 + 写进 global.extrinsics 的值 ----
    std::string out;
    for (size_t i = 0; i < lines.size(); ++i) {
        out += lines[i];
        out += nl;
        const bool at_extrinsics = extrinsics_line >= 0 && static_cast<long>(i) == extrinsics_line;
        const bool at_global = extrinsics_line < 0 && global_line >= 0 && static_cast<long>(i) == global_line;
        if (at_extrinsics) {
            for (const auto& v : values) out += pad(extrinsics_indent + 2) + v + nl;
        } else if (at_global) {
            out += pad(child_indent) + "extrinsics:" + nl;
            for (const auto& v : values) out += pad(child_indent + 2) + v + nl;
        }
    }
    if (global_line < 0) {
        // 基底没有顶层 global 段: 新建一个, 只装 extrinsics
        if (!out.empty()) out += nl;
        out += "# --- installed extrinsics, injected by ROS2 layer (the base has no global section) ---" + nl;
        out += "global:" + nl;
        out += pad(2) + "extrinsics:" + nl;
        for (const auto& v : values) out += pad(4) + v + nl;
    }
    std::snprintf(buf, sizeof(buf), "init_z: %.8f   # IMU body 世界 z 初值, 使 base_footprint 在地面 z=0", inj.init_z);
    out += buf;
    out += nl;
    return out;
}

}  // namespace rosiwit_slam_ros2
