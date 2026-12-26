// test/legacy_working_map_fixture.h
//
// 旧格式工作图的独立写入器（仅测试）。直接拼二进制 PCD 的文件头和逐点原始字节，
// 不经过生产代码 working_map_io —— 任务书 7.1：禁止用新版 writer 自产的文件冒充旧格式。
//
// 三代格式（任务书 3.1）：
//   L0：只有早期字段，intensity 承载 0~255 的 W
//   L1：多 float w 与 uint8 flags
//   U2：再多 float v 与 uint8 wm_version（全为 2）
//
// 需要非法文件（缺字段、类型不符、只带部分新字段）时，自己拼一份字段表传给 writeRaw。
#pragma once

#include <cmath>
#include <cstdint>
#include <fstream>
#include <string>
#include <vector>

namespace legacy_wm_fixture {

// PCL 的字段类型码：pcl::PCLPointField::FLOAT32 / UINT8
constexpr std::uint8_t kF32 = 7;
constexpr std::uint8_t kU8 = 2;

// PCD 头里 TYPE 行的写法。PCL 的读法是：单字符令牌按字母解释（F＝浮点，U＝无符号整数，I＝有符号整数），
// 字节数另看 SIZE。写成单字符的数字（如 7）会被当成未知字母，字段类型变成无效值。
inline const char* typeLetter(std::uint8_t type) {
    if (type == kF32) return "F";
    if (type == kU8) return "U";
    return "I";
}

struct Pt {
    float x = 0.0f, y = 0.0f, z = 0.0f;
    float intensity = 0.0f;                   // L0 里它就是 W
    float nx = 0.0f, ny = 0.0f, nz = 0.0f;    // normal_x / normal_y / normal_z
    float curvature = 0.0f;
    float w = 0.0f;
    float v = 0.5f;
    std::uint8_t flags = 0;
    std::uint8_t wm_version = 2;
};

struct Field {
    const char* name;
    std::uint8_t type;   // kF32 或 kU8
    std::uint8_t size;   // 该字段在文件里占的字节数
};

inline const std::vector<Field> kL0 = {
    {"x", kF32, 4},        {"y", kF32, 4},        {"z", kF32, 4}, {"intensity", kF32, 4},
    {"normal_x", kF32, 4}, {"normal_y", kF32, 4}, {"normal_z", kF32, 4}, {"curvature", kF32, 4}};

inline const std::vector<Field> kL1 = [] {
    std::vector<Field> f = kL0;
    f.push_back({"w", kF32, 4});
    f.push_back({"flags", kU8, 1});
    return f;
}();

inline const std::vector<Field> kU2 = [] {
    std::vector<Field> f = kL1;
    f.push_back({"v", kF32, 4});
    f.push_back({"wm_version", kU8, 1});
    return f;
}();

// 点里某个字段的值；点没有的字段返回 0。
inline float valueOf(const Pt& p, const char* name) {
    const std::string n(name);
    if (n == "x") return p.x;
    if (n == "y") return p.y;
    if (n == "z") return p.z;
    if (n == "intensity") return p.intensity;
    if (n == "normal_x") return p.nx;
    if (n == "normal_y") return p.ny;
    if (n == "normal_z") return p.nz;
    if (n == "curvature") return p.curvature;
    if (n == "w") return p.w;
    if (n == "v") return p.v;
    if (n == "flags") return static_cast<float>(p.flags);
    if (n == "wm_version") return static_cast<float>(p.wm_version);
    return 0.0f;
}

// 写一份二进制 PCD：头部按字段表生成，数据区逐点按字段顺序紧凑排列（小端）。
inline bool writeRaw(const std::string& path, const std::vector<Field>& fields,
                     const std::vector<Pt>& pts) {
    std::ofstream f(path, std::ios::binary | std::ios::trunc);
    if (!f.good()) return false;
    int step = 0;
    for (const auto& fl : fields) step += fl.size;
    std::string h = "# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS";
    for (const auto& fl : fields) h += std::string(" ") + fl.name;
    h += "\nSIZE";
    for (const auto& fl : fields) h += " " + std::to_string(fl.size);
    h += "\nTYPE";
    for (const auto& fl : fields) h += std::string(" ") + typeLetter(fl.type);
    h += "\nCOUNT";
    for (size_t i = 0; i < fields.size(); ++i) h += " 1";
    h += "\nWIDTH " + std::to_string(pts.size()) + "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " +
         std::to_string(pts.size()) + "\nDATA binary\n";
    f << h;
    for (const Pt& p : pts) {
        for (const auto& fl : fields) {
            if (fl.type == kF32 && fl.size == 4) {
                const float v = valueOf(p, fl.name);
                f.write(reinterpret_cast<const char*>(&v), 4);
            } else if (fl.type == kU8 && fl.size == 1) {
                const std::uint8_t b = static_cast<std::uint8_t>(std::lround(valueOf(p, fl.name)));
                f.write(reinterpret_cast<const char*>(&b), 1);
            } else {
                const char zero[8] = {};
                f.write(zero, fl.size);
            }
        }
    }
    return f.good();
}

}  // namespace legacy_wm_fixture
