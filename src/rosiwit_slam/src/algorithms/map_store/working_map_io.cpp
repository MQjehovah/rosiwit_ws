// src/algorithms/map_store/working_map_io.cpp
//
// 工作图文件读写。格式与识别规则见同名头文件。
// 这一层只管文件：字节布局、字段校验、死亡记录剔除。策略（资格、V 的学习）不在这里。
#include "algorithms/map_store/working_map_io.h"

#include <pcl/PCLPointCloud2.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <cmath>
#include <exception>
#include <fstream>
#include <iostream>
#include <sstream>
#include <sys/stat.h>
#include <string>
#include <vector>

namespace rosiwit_slam {

/// L1 的点（只用于读）：标准字段 + w + flags，磁盘上的 w 是 0～255。
struct EIGEN_ALIGN16 MapPointLegacyW {
    PCL_ADD_POINT4D;
    float intensity = 0.0f;
    float normal_x = 0.0f;
    float normal_y = 0.0f;
    float normal_z = 0.0f;
    float curvature = 0.0f;
    float w = 0.0f;
    std::uint8_t flags = 0;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

/// U2 的点：标准字段 + w + flags + v + wm_version。字段顺序 = L1 的布局再追加两个字段，
/// 所以 U2 记录的前半段与 L1 相同。只写这一种格式。
struct EIGEN_ALIGN16 MapPointW {
    PCL_ADD_POINT4D;
    float intensity = 0.0f;
    float normal_x = 0.0f;
    float normal_y = 0.0f;
    float normal_z = 0.0f;
    float curvature = 0.0f;
    float w = 0.0f;
    std::uint8_t flags = 0;
    float v = 0.5f;
    std::uint8_t wm_version = 0;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

}  // namespace rosiwit_slam

POINT_CLOUD_REGISTER_POINT_STRUCT(
    rosiwit_slam::MapPointLegacyW,
    (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)
        (float, normal_x, normal_x)(float, normal_y, normal_y)
        (float, normal_z, normal_z)(float, curvature, curvature)
            (float, w, w)(std::uint8_t, flags, flags))

POINT_CLOUD_REGISTER_POINT_STRUCT(
    rosiwit_slam::MapPointW,
    (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)
        (float, normal_x, normal_x)(float, normal_y, normal_y)
        (float, normal_z, normal_z)(float, curvature, curvature)
            (float, w, w)(std::uint8_t, flags, flags)
                (float, v, v)(std::uint8_t, wm_version, wm_version))

namespace rosiwit_slam {
namespace {

using map_evidence::isUnitW;

constexpr std::uint8_t kF32 = static_cast<std::uint8_t>(pcl::PCLPointField::FLOAT32);
constexpr std::uint8_t kU8 = static_cast<std::uint8_t>(pcl::PCLPointField::UINT8);
constexpr std::uint8_t kWorkingMapVersion = 2;
constexpr float kOldScale = 255.0f;   // L0 / L1 文件里的 W 刻度上限

// 旧格式 (L1) 的 flags 只含原有的位; 新增的占空状态位与易变标记读旧文件时清零。
constexpr std::uint8_t kLegacyFlagsMask =
    static_cast<std::uint8_t>(~(VoxelMeta::kOccStateMask | VoxelMeta::kVolatile));

struct FieldSpec {
    const char* name;
    std::uint8_t datatype;
};

const std::vector<FieldSpec>& baseFields() {
    static const std::vector<FieldSpec> f = {
        {"x", kF32},        {"y", kF32},        {"z", kF32}, {"intensity", kF32},
        {"normal_x", kF32}, {"normal_y", kF32}, {"normal_z", kF32}, {"curvature", kF32}};
    return f;
}

const std::vector<FieldSpec>& l1Fields() {
    static const std::vector<FieldSpec> f = [] {
        std::vector<FieldSpec> v = baseFields();
        v.push_back({"w", kF32});
        v.push_back({"flags", kU8});
        return v;
    }();
    return f;
}

const std::vector<FieldSpec>& u2Fields() {
    static const std::vector<FieldSpec> f = [] {
        std::vector<FieldSpec> v = l1Fields();
        v.push_back({"v", kF32});
        v.push_back({"wm_version", kU8});
        return v;
    }();
    return f;
}

const pcl::PCLPointField* findField(const pcl::PCLPointCloud2& blob, const char* name) {
    for (const auto& f : blob.fields) {
        if (f.name == name) return &f;
    }
    return nullptr;
}

bool hasField(const pcl::PCLPointCloud2& blob, const char* name) { return findField(blob, name) != nullptr; }

/// 整套字段齐备、类型与 COUNT 都正确（顺序不限，多出的字段忽略）。否则 detail 写第一个有问题的字段。
bool fieldsMatch(const pcl::PCLPointCloud2& blob, const std::vector<FieldSpec>& spec, std::string* detail) {
    for (const auto& want : spec) {
        const auto* f = findField(blob, want.name);
        if (!f) {
            if (detail) *detail = std::string(want.name) + " 字段缺失";
            return false;
        }
        if (f->datatype != want.datatype || f->count != 1) {
            if (detail) *detail = std::string(want.name) + " 字段类型不符";
            return false;
        }
    }
    return true;
}

bool finiteXyz(const PointType& p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

/// 死亡记录：读入时剔除，防止重启后复活。
bool deadRecord(const VoxelMeta& m) {
    return !(m.w > 0.0f) || (m.flags & static_cast<std::uint8_t>(VoxelMeta::kDrop | VoxelMeta::kDead)) != 0;
}

template <typename T>
PointType toPointType(const T& p) {
    PointType q;
    q.x = p.x;
    q.y = p.y;
    q.z = p.z;
    q.intensity = p.intensity;
    q.normal_x = p.normal_x;
    q.normal_y = p.normal_y;
    q.normal_z = p.normal_z;
    q.curvature = p.curvature;
    return q;
}

/// 自己从 PCD 头读出的信息 (不经过 PCL)。
struct PcdHeaderInfo {
    bool has_header = false;          // 读到了完整的头 (到 DATA 行)
    bool binary = false;
    std::uint64_t points = 0;
    std::uint64_t point_step = 0;     // 每点字节 (SIZE × COUNT 之和)
    std::uint64_t data_offset = 0;    // 数据区起点 (DATA 行之后的第一个字节)
};

/// 读 PCD 头 (到 DATA 行)。返回空串表示头读到了 (或根本不是 PCD, 交给 PCL 去报错);
/// 返回原因表示文件存在但打不开。
std::string readPcdHeader(const std::string& path, PcdHeaderInfo& h) {
    std::ifstream f(path, std::ios::binary);
    if (!f.good()) return "文件存在但打不开, 检查权限或属主";
    std::string line;
    std::vector<std::uint64_t> sizes, counts;
    std::size_t nfields = 0;
    while (std::getline(f, line)) {
        const std::uint64_t offset = static_cast<std::uint64_t>(f.tellg());   // 这一行连同换行已读走
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty() || line[0] == '#') continue;
        std::istringstream ls(line);
        std::string key;
        ls >> key;
        if (key == "FIELDS" || key == "FIELD") {
            std::string name;
            nfields = 0;
            while (ls >> name) ++nfields;
        } else if (key == "SIZE" || key == "COUNT") {
            std::vector<std::uint64_t>& dst = (key == "SIZE") ? sizes : counts;
            std::uint64_t v = 0;
            dst.clear();
            while (ls >> v) dst.push_back(v);
        } else if (key == "POINTS") {
            ls >> h.points;
        } else if (key == "DATA") {
            std::string kind;
            ls >> kind;
            h.binary = (kind == "binary");
            h.has_header = true;
            h.data_offset = offset;
            break;
        }
        if (offset > (1ull << 20)) break;   // 头部异常长: 不再往下读, 交给 PCL
    }
    if (h.has_header && h.binary && !sizes.empty() && sizes.size() == nfields) {
        if (counts.size() != sizes.size()) counts.assign(sizes.size(), 1);
        h.point_step = 0;
        for (std::size_t i = 0; i < sizes.size(); ++i) h.point_step += sizes[i] * counts[i];
    }
    return std::string();
}

}  // namespace

bool loadWorkingMap(const std::string& path, CloudType& points, std::vector<VoxelMeta>& meta,
                    WorkingMapLoadResult* info) {
    points.clear();
    meta.clear();
    if (info) *info = WorkingMapLoadResult{};
    WorkingMapLoadResult r;   // 失败时也带上已经知道的格式与计数 (例如 Empty 时文件里有多少点)

    const auto fail = [path, info, &points, &meta, &r](WorkingMapStatus status, const std::string& detail) {
        r.status = status;
        r.detail = detail;
        if (info) *info = r;
        std::cerr << "[map_io] cannot load " << path << ": " << detail << std::endl;
        points.clear();
        meta.clear();
        return false;
    };

    // ---- 存在性与可读性 ----
    // "不存在"只能由 stat 判定。文件在、但打不开 (属主不是本进程 / 没有读权限) 必须归"读不了":
    // 报成"不存在"会让流水线当成首次生成, 用重新生成的图把它覆盖掉 (2026-11-25 现场: 工作图属主 root)。
    struct stat sb {};
    if (::stat(path.c_str(), &sb) != 0) return fail(WorkingMapStatus::NotFound, "文件不存在");
    if (!S_ISREG(sb.st_mode)) return fail(WorkingMapStatus::Unreadable, "不是普通文件");

    // ---- 调 PCL 之前先自己读文件头, 核对声明的数据长度 ----
    // melodic 自带的 PCL 1.8.1 对被截断的二进制 PCD 会读出映射区之外而崩溃 (Bus error),
    // 进程在能给文件分类之前就死了; "读不了 -> 拒绝 -> 只读定位"的保护必须在设备上也成立。
    PcdHeaderInfo hdr;
    const std::string why = readPcdHeader(path, hdr);
    if (!why.empty()) return fail(WorkingMapStatus::Unreadable, why);
    if (hdr.has_header) {
        if (hdr.points == 0) return fail(WorkingMapStatus::Empty, "文件里没有点");
        if (hdr.binary && hdr.point_step > 0) {
            const std::uint64_t size = static_cast<std::uint64_t>(sb.st_size);
            const std::uint64_t avail = size > hdr.data_offset ? size - hdr.data_offset : 0;
            if (hdr.points > avail / hdr.point_step)
                return fail(WorkingMapStatus::Unreadable,
                            "文件长度不够: 头部声明 " + std::to_string(hdr.points) + " 个点、每点 " +
                                std::to_string(hdr.point_step) + " 字节, 文件只有 " + std::to_string(size) +
                                " 字节 (被截断?)");
        }
    }
    pcl::PCLPointCloud2 blob;
    try {
        if (pcl::io::loadPCDFile(path, blob) != 0)
            return fail(WorkingMapStatus::Unreadable, "不是可读的 PCD 文件");
    } catch (const std::exception& e) {
        return fail(WorkingMapStatus::Unreadable, std::string("读取失败: ") + e.what());
    } catch (...) {
        return fail(WorkingMapStatus::Unreadable, "读取失败 (PCL 抛出了异常)");
    }

    // ---- 识别：只看有哪些字段，不看 W 的数值 ----
    const bool has_w = hasField(blob, "w");
    const bool has_v = hasField(blob, "v");
    const bool has_ver = hasField(blob, "wm_version");
    WorkingMapFormat format = WorkingMapFormat::Unsupported;
    if (!has_w && !has_v && !has_ver) {
        format = WorkingMapFormat::IntensityWeight;
    } else if (has_w && !has_v && !has_ver) {
        format = WorkingMapFormat::FloatW;
    } else if (has_w && has_v && has_ver) {
        format = WorkingMapFormat::U2;
    } else {
        std::string present;
        if (has_w) present += " w";
        if (has_v) present += " v";
        if (has_ver) present += " wm_version";
        return fail(WorkingMapStatus::Unsupported,
                    "只带部分新增字段:" + present + " (w、v、wm_version 必须齐备)");
    }

    r.format = format;
    // ---- 字段齐备且类型正确，再解码 ----
    std::string detail;
    const std::vector<FieldSpec>& spec =
        format == WorkingMapFormat::IntensityWeight ? baseFields()
                                                     : (format == WorkingMapFormat::FloatW ? l1Fields() : u2Fields());
    if (!fieldsMatch(blob, spec, &detail)) return fail(WorkingMapStatus::Unsupported, detail);

    try {
        if (format == WorkingMapFormat::IntensityWeight) {
            pcl::PointCloud<pcl::PointXYZINormal> tmp;
            pcl::fromPCLPointCloud2(blob, tmp);
            points.reserve(tmp.size());
            meta.reserve(tmp.size());
            for (const auto& p : tmp.points) {
                PointType q = toPointType(p);
                const float w = p.intensity / kOldScale;
                q.intensity = 0.0f;                  // 反射率不可恢复：不把 W 留在 intensity 里
                VoxelMeta m;
                m.w = w;
                m.flags = 0;
                m.v = 0.5f;
                points.push_back(q);
                meta.push_back(m);
            }
        } else if (format == WorkingMapFormat::FloatW) {
            pcl::PointCloud<MapPointLegacyW> tmp;
            pcl::fromPCLPointCloud2(blob, tmp);
            points.reserve(tmp.size());
            meta.reserve(tmp.size());
            for (const auto& p : tmp.points) {
                VoxelMeta m;
                m.w = p.w / kOldScale;               // 旧刻度的 1 是一格 (1/255)
                m.flags = static_cast<std::uint8_t>(p.flags & kLegacyFlagsMask);
                m.v = 0.5f;                          // 未知
                points.push_back(toPointType(p));
                meta.push_back(m);
            }
        } else {
            pcl::PointCloud<MapPointW> tmp;
            pcl::fromPCLPointCloud2(blob, tmp);
            for (size_t i = 0; i < tmp.size(); ++i) {
                if (tmp.points[i].wm_version != kWorkingMapVersion)
                    return fail(WorkingMapStatus::Unsupported,
                                "wm_version 不一致或未知 (第 " + std::to_string(i) + " 个点是 " +
                                    std::to_string(static_cast<int>(tmp.points[i].wm_version)) + ", 只认 " +
                                    std::to_string(kWorkingMapVersion) + ")");
            }
            points.reserve(tmp.size());
            meta.reserve(tmp.size());
            for (const auto& p : tmp.points) {
                VoxelMeta m;
                m.w = p.w;
                m.flags = p.flags;
                m.v = p.v;
                points.push_back(toPointType(p));
                meta.push_back(m);
            }
        }
    } catch (const std::exception& e) {
        return fail(WorkingMapStatus::Unreadable, std::string("解码失败: ") + e.what());
    }

    // ---- 校验 ----
    r.legacy = (format == WorkingMapFormat::IntensityWeight);
    r.needs_rewrite = (format != WorkingMapFormat::U2);
    r.points = points.size();
    for (const auto& p : points.points) {
        if (finiteXyz(p)) ++r.finite;
    }
    // W 非法：整份拒绝。不能拿新底图补种这些点，那会把一张损坏的图当成没观测过。
    for (size_t i = 0; i < meta.size(); ++i) {
        if (!isUnitW(meta[i].w))
            return fail(WorkingMapStatus::Invalid,
                        "第 " + std::to_string(i) + " 个点的 w 非法 (" + std::to_string(meta[i].w) +
                            ", 应在 0 到 1 之间)");
    }
    // V 非法：只把这个点降级成未知，撤销状态位与易变标记（它不能带着这些标记当锚）。
    for (auto& m : meta) {
        if (isUnitW(m.v)) continue;
        m.v = 0.5f;
        m.flags = static_cast<std::uint8_t>(m.flags & ~VoxelMeta::kOccStateMask);
        ++r.bad_v;
    }
    // 剔除：坐标非有限、w<=0、带 kDead 或 kDrop 的记录不进内存。
    size_t keep = 0;
    for (size_t i = 0; i < points.size(); ++i) {
        if (!finiteXyz(points.points[i]) || deadRecord(meta[i])) continue;
        if (keep != i) {
            points.points[keep] = points.points[i];
            meta[keep] = meta[i];
        }
        ++keep;
    }
    points.points.resize(keep);
    points.width = static_cast<std::uint32_t>(keep);
    points.height = 1;
    meta.resize(keep);
    r.kept = keep;
    if (keep == 0)
        return fail(WorkingMapStatus::Empty,
                    "没有有效的点 (文件里 " + std::to_string(r.points) + " 个)");
    r.status = WorkingMapStatus::Ok;
    if (info) *info = r;
    return true;
}

bool saveWorkingMap(const std::string& path, const CloudType& points,
                    const std::vector<VoxelMeta>& meta, std::string* error) {
    const auto refuse = [path, error](const std::string& why) {
        if (error) *error = why;
        std::cerr << "[map_io] refuse to write " << path << ": " << why << std::endl;
        return false;
    };
    if (meta.size() != points.size())
        return refuse("meta/points size mismatch (" + std::to_string(meta.size()) + " vs " +
                      std::to_string(points.size()) + ")");
    if (points.empty()) return refuse("empty model");

    pcl::PointCloud<MapPointW> out;
    out.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto& p = points.points[i];
        if (!finiteXyz(p))
            return refuse("point " + std::to_string(i) + " has non-finite coordinates");
        if (!isUnitW(meta[i].w))
            return refuse("point " + std::to_string(i) + " has invalid w (" + std::to_string(meta[i].w) + ")");
        MapPointW q;
        q.x = p.x; q.y = p.y; q.z = p.z;
        q.intensity = p.intensity;
        q.normal_x = p.normal_x; q.normal_y = p.normal_y;
        q.normal_z = p.normal_z; q.curvature = p.curvature;
        q.w = meta[i].w;
        q.wm_version = kWorkingMapVersion;
        if (isUnitW(meta[i].v)) {
            q.v = meta[i].v;
            q.flags = meta[i].flags;
        } else {
            // Unknown occupancy cannot lift an existing volatile quarantine.
            q.v = 0.5f;
            q.flags = static_cast<std::uint8_t>(meta[i].flags & ~VoxelMeta::kOccStateMask);
        }
        out.push_back(q);
    }
    out.width = static_cast<std::uint32_t>(out.size());
    out.height = 1;
    out.is_dense = false;
    // 必须二进制: w、v 是 float, ASCII 往返会有精度损失
    if (pcl::io::savePCDFileBinary(path, out) != 0)
        return refuse(std::string("cannot write ") + path);
    PcdHeaderInfo header;
    struct stat sb{};
    if (!readPcdHeader(path, header).empty() || !header.has_header || !header.binary ||
        header.points != out.size() || !header.point_step || ::stat(path.c_str(), &sb) != 0 ||
        static_cast<uint64_t>(sb.st_size) < header.data_offset ||
        (static_cast<uint64_t>(sb.st_size) - header.data_offset) / header.point_step < header.points)
        return refuse("incomplete binary PCD after write");
    return true;
}

}  // namespace rosiwit_slam
