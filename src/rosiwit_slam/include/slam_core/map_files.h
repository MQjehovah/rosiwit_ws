// include/slam_core/map_files.h
//
// 地图目录里的三个文件 (同目录、同 <base>):
//   <base>.pcd           底图点云 (保存时写)
//   <base>.xzmap         底图 + 关键帧 (保存时写)
//   <base>.overlay.pcd   工作图 = 底图(0.3) + 自更新 (定位时 1h 落盘)
// 加载时的选择: 工作图不比底图旧 -> 用工作图 (保留 w); 否则用底图重建。
// 这两个判断 ROS1 接口层 (存图后让旧工作图失效) 和定位管道 (加载) 都要用, 放在一起。
#pragma once

#include <string>
#include <sys/stat.h>

namespace rosiwit_slam {

/// 工作图路径: "x/map" / "x/map.pcd" -> "x/map.overlay.pcd" (已是工作图路径则原样)
inline std::string workingMapPath(const std::string& map_path) {
    const std::string suffix = ".pcd";
    const std::string work_suffix = ".overlay.pcd";
    if (map_path.size() > work_suffix.size() &&
        map_path.compare(map_path.size() - work_suffix.size(), work_suffix.size(),
                         work_suffix) == 0) {
        return map_path;
    }
    if (map_path.size() > suffix.size() &&
        map_path.compare(map_path.size() - suffix.size(), suffix.size(), suffix) == 0) {
        return map_path.substr(0, map_path.size() - suffix.size()) + work_suffix;
    }
    return map_path + work_suffix;
}

/// 静态强度 landmark 地图路径: 与底图同目录同 <base>, 后缀 .landmarks。
inline std::string landmarkMapPath(const std::string& map_path) {
    std::string base = map_path;
    const std::string suffixes[] = {".overlay.pcd", ".pcd", ".xzmap", ".yaml"};
    for (const auto& s : suffixes) {
        if (base.size() > s.size() &&
            base.compare(base.size() - s.size(), s.size(), s) == 0) {
            base.erase(base.size() - s.size());
            break;
        }
    }
    return base + ".landmarks";
}

/// 定位会话自学习 landmark 缓存: 与底图同目录, 后缀 .landmarks.cache。
/// 静态 .landmarks 存在时只读加载; 不存在时可读写该缓存, 使走廊反光贴地图
/// 在重启/丢定位/重定位后不丢失, 并允许继续增量学习。
inline std::string landmarkCachePath(const std::string& map_path) {
    return landmarkMapPath(map_path) + ".cache";
}

/// 工作图是否"不比底图旧" (加载时用工作图的判据)。
///
/// 2026-12-02 现场修复: 原来拿 map_id (= <base>, 无后缀) 去 stat —— 磁盘上只有
///   <base>.pcd / <base>.xzmap, 没有叫 <base> 的文件, has_map 永远 false ->
///   只要 map.overlay.pcd 存在就一律加载它。扩展建图保存把 map.pcd 写新了也没用:
///   定位加载的还是扩展前 1h 落盘的旧工作图 (只有旧范围), /global_map 看不到新区,
///   新区定位没有底图; 1h 后再把旧范围写回工作图, 扩展结果从此被持久地忽略。
/// 底图 = <base>.pcd, 没有则 <base>.xzmap (纯 xzmap 的老目录)。两者都没有而工作图
///   存在 -> 只能用工作图。
inline bool workingMapIsFresh(const std::string& map_path) {
    const std::string work = workingMapPath(map_path);
    struct stat sb_work{}, sb_map{};
    if (::stat(work.c_str(), &sb_work) != 0) return false;   // 没有工作图
    std::string base = map_path;
    const std::string work_suffix = ".overlay.pcd";
    if (base.size() > work_suffix.size() &&
        base.compare(base.size() - work_suffix.size(), work_suffix.size(), work_suffix) == 0) {
        base.erase(base.size() - work_suffix.size());
    } else if (base.size() > 4 && base.compare(base.size() - 4, 4, ".pcd") == 0) {
        base.erase(base.size() - 4);
    }
    if (::stat((base + ".pcd").c_str(), &sb_map) == 0 ||
        ::stat((base + ".xzmap").c_str(), &sb_map) == 0) {
        return sb_work.st_mtime >= sb_map.st_mtime;   // 同秒 = 落盘在保存之后, 视为新鲜
    }
    return true;   // 没有任何底图文件: 只能用工作图
}

}  // namespace rosiwit_slam
