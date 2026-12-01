// include/algorithms/map_store/grid_map_io.h
// 栅格地图持久化 (2026-12-01): 2D 占据栅格也是"地图", 用和点云同一套落盘时机、
// 同一份目录、同一份原子写 (tmp + rename)。
//
// 格式选的是 map_server 兼容的 PGM(P5) + YAML 旁车:
//   <dir>/map.grid.pgm    单通道 8bit, 205=unknown, 0=占据, 254=空闲
//   <dir>/map.grid.yaml   image / resolution / origin / negate / occupied_thresh / free_thresh
// 这样 rviz / nav2 / map_server 能直接读, 不必再写一个自家格式的转换器。
//
// 为什么钉在核心层而不是 ROS 接口层: 栅格是从**统一地图模型**导出的派生物,
// 和点云共用"什么时候该写盘"的判据; 放在接口层就会又变成一条独立的落盘路径
// (正是这次重构要收掉的东西)。
#pragma once
#include <string>

#include "slam_core/slam_types.h"

namespace rosiwit_slam {

/// 栅格地图读写 (PGM + YAML)。
/// data 约定: 100 = 占据, 1~99 = 软占据, 0 = 空闲, -1 = 未知。
struct GridMapIo {
    static constexpr int kUnknownPgm = 205;
    static constexpr int kFreePgm = 254;
    static constexpr int kOccupiedPgm = 0;

    /// 写 <pgm_path> 与其同名 .yaml (pgm_path 里 .pgm 换成 .yaml)。
    /// 先写 .tmp 再 rename, 中途掉电不会留下半个文件。
    static bool save(const GridInfo& grid, const std::string& pgm_path);

    /// 读回 (先读 yaml 拿 resolution/origin, 再读 pgm)。缺 yaml 时按默认值读。
    static bool load(const std::string& pgm_path, GridInfo& grid);

    /// 单格占用值 -> PGM 灰度 (测试/工具用)
    static int toPgm(int8_t cell);
    /// PGM 灰度 -> 单格占用值
    static int8_t fromPgm(int gray);

    /// pgm 路径 -> yaml 路径 ("a/b.pgm" -> "a/b.yaml"; 其他后缀直接加 ".yaml")
    static std::string yamlPathOf(const std::string& pgm_path);
};

}  // namespace rosiwit_slam
