// include/slam_core/map_version.h
// 地图版本号 (2026-12-01): 把"地图变了"的三种语义分开表达。
//
// 为什么需要: 原来只有一个 revision(), 它同时承担了两件事 ——
//   1) 配准目标缓存失效 (几何增删点);
//   2) 要不要落盘 (任何值得持久化的变化, 包括纯 w 投票)。
// 结果: 因为 1) 的要求, 判死/命中这种"只改 w"的操作**不能**碰 revision()
// (碰了就是每帧重建目标, 实测把位姿输出拖到 10Hz); 于是 2) 永远看不到 w 变化,
// AO7 现场跑 21 小时、map.overlay.pcd 停在 11-27 从未被重写。
//
// 语义约定 (消费者各取所需, 不要混用):
//   geo      —— 点集增删 (append / 删除 / 载入 / 压缩)。**唯一**可用于目标缓存失效。
//   weight   —— meta.w 变化 (命中投票 / free 衰减 / 判死 / 载入播种)。落盘触发用。
//   evidence —— 证据记账次数 (命中+衰减的累计操作数)。诊断/节奏观察用, 不参与决策。
//
// 三个计数都只增不减 (uint64, 单调), 允许溢出后回绕 —— 比较一律用 !=, 不做大小判断。
#pragma once
#include <cstdint>

namespace rosiwit_slam {

struct MapVersion {
    uint64_t geo      = 0;   // 几何版本: 点的增删
    uint64_t weight   = 0;   // 权重版本: w / flags 变化
    uint64_t evidence = 0;   // 证据版本: 累计投票/衰减次数 (诊断)

    bool operator==(const MapVersion& o) const {
        return geo == o.geo && weight == o.weight && evidence == o.evidence;
    }
    bool operator!=(const MapVersion& o) const { return !(*this == o); }
    /// 只要有任意一份数据变化 (落盘判据)
    bool anyChanged(const MapVersion& o) const {
        return geo != o.geo || weight != o.weight;
    }
};

}  // namespace rosiwit_slam
