// ============================================================================
// extrinsic_override.hpp — ROS2 层写给核心的 override YAML (纯文本处理, 不依赖 ROS)
//
// 安装外参在配置里只有一个位置: 顶层 global: -> extrinsics: (2026-12-09, 与 ROS1 一致)。
// 这里做两件事:
//   1) 把基底 YAML 里任何位置的外参键整行删掉 —— 根节点 r_il / t_il / esti_il / bbs_mount_r (ROS2
//      以前写在这里), mapping.frontend 与 global.extrinsics 下的 imu_lidar_* / estimate_imu_lidar_extrinsic;
//   2) 把 ROS2 层从 TF 解析出的值写进 global.extrinsics (基底里已有这一段就写进这一段, 没有就在
//      顶层 global: 下新建; 连 global: 都没有就在文件末尾新建一个)。
// override 文件里每个外参键因此只出现一次, 不会出现"同一个键写两遍, 取哪份未定义"的问题
// (yaml-cpp 遇到重复键取第一个, 写重了等于静默丢弃)。
//
// 建图传感器离地高度 (2026-12-10): injectSensorHeight 把 TF base_footprint <- IMU 的 z 写进
// mapping.frontend.planar.sensor_height (核心的状态原点是 IMU body, lock_zrp 把它锁在 z + sensor_height)。
// 只动这一个叶子, 缺哪一级 (mapping / frontend / planar / sensor_height) 就补哪一级。
// 旧键 init_z 已被它取代: 这里不写也不删 (核心读到会打废弃告警)。
//
// 其余内容 (含注释) 逐行原样保留。只处理块风格 (block style) 的 YAML —— 仓库里的配置都是: 键名不带引号、
// 冒号紧跟键名 (key: ...)、行首没有 BOM / 文档标记。碰到行内写法 (key: {...}) 的 mapping / frontend / planar
// 时 injectSensorHeight 插不进去, 原样返回, 不造出重复键。
// 其它写法 (带引号的 "mapping":、冒号前有空格的 mapping :、带 BOM 或 --- 的行) 这里**不保证** —— 可能认不出
// 已有的键而追加第二个, 或产出非法 YAML。所以节点写完必须用 core_override_check.hpp 校验写出的文件。
// ============================================================================
#pragma once

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

namespace rosiwit_slam_ros2 {

struct ExtrinsicInjection {
    double imu_lidar_rot[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};   // IMU <- lidar 旋转 (行优先)
    double imu_lidar_trans[3] = {0, 0, 0};                     // IMU <- lidar 平移 (m)
    bool has_base_lidar_rot = false;
    double base_lidar_rot[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};   // base_link <- lidar 旋转 (BBS 车体系投影用)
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

/// 外参键 (新旧位置的键名都算): 基底里的这些行一律删掉, 由注入值取代
inline bool isExtrinsicKeyLine(const std::string& t) {
    static const char* kKeys[] = {
        "r_il", "t_il", "esti_il", "bbs_mount_r",
        "imu_lidar_rotation", "imu_lidar_translation", "estimate_imu_lidar_extrinsic",
    };
    for (const char* k : kKeys)
        if (startsWithKey(t, k)) return true;
    return false;
}

/// 块结构里的一个键 (见 findChild)
struct BlockKey {
    long line = -1;                // 键所在行 (-1 = 没找到)
    size_t indent = 0;             // 键自己的缩进列
    long end = -1;                 // 块结束行 (不含)
    bool has_children = false;     // 块里已有子项
    size_t child_indent = 0;       // 第一个子项的缩进列
    bool inline_value = false;     // 键存在, 但是 "key: {...}" 行内写法 (文本处理插不进去)
};

/// 在 [begin, end) 里找缩进恰为 indent 的裸键 "key:" —— 父块的直接子项; 更深一层碰巧同名的键不算。
/// 空行 / 注释行不参与层级。找到时同时给出它的子项缩进与块结束行。
inline BlockKey findChild(const std::vector<std::string>& lines, size_t begin, size_t end,
                          size_t indent, const char* key) {
    BlockKey k;
    for (size_t i = begin; i < end; ++i) {
        std::string t;
        size_t ind = 0;
        strip(lines[i], &t, &ind);
        if (t.empty() || t[0] == '#') continue;
        if (ind > indent) continue;
        if (ind < indent) break;
        if (!startsWithKey(t, key)) continue;
        if (!bareKey(t, key)) {
            k.inline_value = true;
            return k;
        }
        k.line = static_cast<long>(i);
        k.indent = indent;
        size_t j = i + 1;
        for (; j < end; ++j) {
            std::string u;
            size_t jnd = 0;
            strip(lines[j], &u, &jnd);
            if (u.empty() || u[0] == '#') continue;
            if (jnd <= indent) break;
            if (!k.has_children) {
                k.has_children = true;
                k.child_indent = jnd;
            }
        }
        k.end = static_cast<long>(j);
        return k;
    }
    return k;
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
    return out;
}

/// TF 推导出的离地高度能不能用 (范围见下面的常量): 只把可信的高度写进配置。
///   下限 0.05 m: 更小的正值是 URDF 画错 (比如把雷达画在底盘上)。注入它会绕过核心 "z + sensor_height <= 0 按 none 处理"
///                的保护, 把车体锁在 ~0、地面建在 -安装高度。
///   上限 5 m:    清洁机器人的传感器不会更高; 超出说明 TF 接错了帧。
/// (与 ROS1 的 engine/sensor_height.h 同一组数。)
constexpr double kMinSensorHeight = 0.05;
constexpr double kMaxSensorHeight = 5.0;

inline bool usableSensorHeight(double h) {
    return std::isfinite(h) && h >= kMinSensorHeight && h < kMaxSensorHeight;
}

/// 把 mapping.frontend.planar.sensor_height 设成 sensor_height (m), 其余内容原样 (见文件头)。
/// 基底里已有这个键就整行替换 (出现几次换几次); 缺 planar / frontend / mapping 的哪一级就在父级行之后
/// 补出缺的那几级, 缩进跟随基底 (2 / 4 空格都行); 顶层连 mapping: 都没有就在文件末尾追加。
inline std::string injectSensorHeight(const std::string& base_text, double sensor_height) {
    using namespace extrinsic_override_detail;
    const std::string nl = base_text.find("\r\n") != std::string::npos ? "\r\n" : "\n";
    const bool final_newline = base_text.empty() || base_text.back() == '\n';

    std::vector<std::string> lines;        // 不带换行符
    {
        std::istringstream in(base_text);
        std::string raw;
        while (std::getline(in, raw)) {
            if (!raw.empty() && raw.back() == '\r') raw.pop_back();
            lines.push_back(raw);
        }
    }
    const size_t n = lines.size();
    char val[160];
    std::snprintf(val, sizeof(val), "sensor_height: %.6f   # from TF (injected by ROS2 layer)", sensor_height);
    const auto pad = [](size_t c) { return std::string(c, ' '); };
    // 在第 after 行之后插入 to_insert (已带缩进, 从最外层到最内层)
    const auto insertAfter = [&](long after, const std::vector<std::string>& to_insert) {
        lines.insert(lines.begin() + after + 1, to_insert.begin(), to_insert.end());
    };

    const BlockKey mapping = findChild(lines, 0, n, 0, "mapping");
    if (mapping.inline_value) return base_text;
    if (mapping.line < 0) {
        // 基底没有顶层 mapping 段: 末尾补出
        std::string out;
        for (const auto& l : lines) out += l + nl;
        if (!out.empty()) {
            if (out.back() != '\n') out += nl;
            out += nl;
        }
        out += "mapping:" + nl;
        out += pad(2) + "frontend:" + nl;
        out += pad(4) + "planar:" + nl;
        out += pad(6) + val + nl;
        return out;
    }
    // 子项缩进: 块里已有子项就跟随, 还没有就按上一级的缩进宽度往下推一级 (量不出来时用 2 空格)
    const auto childIndent = [](const BlockKey& k, size_t parent_indent, size_t fallback_unit) {
        if (k.has_children) return k.child_indent;
        const size_t unit = k.indent > parent_indent ? k.indent - parent_indent : fallback_unit;
        return k.indent + unit;
    };
    const size_t map_ci = mapping.has_children ? mapping.child_indent : 2;
    const BlockKey frontend = findChild(lines, static_cast<size_t>(mapping.line) + 1,
                                        static_cast<size_t>(mapping.end), map_ci, "frontend");
    if (frontend.inline_value) return base_text;
    if (frontend.line < 0) {
        // mapping 下没有 frontend: 补出 frontend + planar + sensor_height
        const size_t unit = map_ci - mapping.indent;
        insertAfter(mapping.line, {pad(map_ci) + "frontend:", pad(map_ci + unit) + "planar:",
                                   pad(map_ci + 2 * unit) + val});
    } else {
        const size_t fe_ci = childIndent(frontend, mapping.indent, map_ci - mapping.indent);
        const BlockKey planar = findChild(lines, static_cast<size_t>(frontend.line) + 1,
                                          static_cast<size_t>(frontend.end), fe_ci, "planar");
        if (planar.inline_value) return base_text;
        if (planar.line < 0) {
            // frontend 下没有 planar: 补出 planar + sensor_height
            const size_t unit = fe_ci - frontend.indent;
            insertAfter(frontend.line, {pad(fe_ci) + "planar:", pad(fe_ci + unit) + val});
        } else {
            const size_t pl_ci = childIndent(planar, frontend.indent, fe_ci - frontend.indent);
            bool replaced = false;
            for (long i = planar.line + 1; i < planar.end; ++i) {
                std::string t;
                size_t ind = 0;
                strip(lines[static_cast<size_t>(i)], &t, &ind);
                // 只认 planar 的直接子项 (同缩进); 更深一层的同名键是别的块的
                if (ind == pl_ci && startsWithKey(t, "sensor_height")) {
                    lines[static_cast<size_t>(i)] = pad(pl_ci) + val;
                    replaced = true;
                }
            }
            if (!replaced) insertAfter(planar.line, {pad(pl_ci) + val});
        }
    }

    std::string out;
    for (const auto& l : lines) out += l + nl;
    if (!final_newline && !out.empty()) out.erase(out.size() - nl.size());
    return out;
}

}  // namespace rosiwit_slam_ros2
