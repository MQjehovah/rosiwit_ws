// include/algorithms/localization/maintainer/voxel_trace.h
//
// 指定体素的逐项追踪（任务书 7.3；2026-12-27，W / V 升级的回放工具）。
//
// 回放时对最多 16 个体素打印它们经历每一次证据事件的全部字段：观测身份、计票单位、访问（块与已关闭访问数）、
// 表面代号、判定与拒绝原因、投影距离（横距 d、投影 s）、票强度、W / V / 状态 / 匹配资格的前后、版本（几何、落盘）
// 的前后。常态只保留汇总与有界抽样：没有指定体素时什么都不做、什么都不打；有指定体素时每次观测最多
// kMaxLinesPerObs 行，超出的只记一条 truncated。
//
// 只依赖标准库。维护器在证据落地的几处调用它；输出 sink 可替换（测试用）。
#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <unordered_set>
#include <vector>

namespace rosiwit_slam {
namespace voxel_trace {

struct Event {
    const char* kind = "";          // obs | evidence | hit | free | kill | new | eligibility | rejected
    int64_t vk = 0;                 // 体素键（维护器的编码）；没有具体体素时为 0
    uint32_t sid = 0;               // 表面代号
    uint32_t unit = 0;              // 计票单位的值
    uint64_t visit = 0;             // 已关闭的访问数（访问号：块 + 这个计数）
    int32_t block_x = 0, block_y = 0;   // 访问块（地图坐标）
    uint64_t map_gen = 0;           // 观测身份 (map_generation, session_id, sensor_id, scan_seq)
    uint32_t session = 0;
    uint16_t sensor = 0;
    uint32_t scan_seq = 0;
    double stamp = 0.0;             // 采集时间
    bool trusted = false;           // 采集时的准入结论
    const char* label = "";         // 判定: HIT | FREE | NEW | - （按 kind）
    float lateral = -1.0f;          // 横距 d（m）
    float along = -1.0f;            // 投影 s（m）
    int ticks = 0;                  // 这次应用的票强度（格，带符号）
    float w_before = -1.0f, w_after = -1.0f;
    float v_before = -1.0f, v_after = -1.0f;
    uint8_t state_before = 0xFF, state_after = 0xFF;   // 状态位（0x30 掩码）
    bool promoted_before = false, promoted_after = false;
    uint64_t rev_before = 0, rev_after = 0;             // 几何版本
    uint64_t save_before = 0, save_after = 0;           // 落盘版本
    const char* reason = "";        // 拒绝原因 / 附注
};

class VoxelTrace {
public:
    static constexpr int kMaxVoxels = 16;
    static constexpr int kMaxLinesPerObs = 64;

    /// 指定要追踪的体素键（最多 kMaxVoxels 个，多出的忽略）。空 = 关。
    void setKeys(const std::vector<int64_t>& keys);
    bool enabled() const { return !order_.empty(); }
    bool watching(int64_t vk) const { return enabled() && keys_.count(vk) > 0; }
    const std::vector<int64_t>& keys() const { return order_; }

    /// 新的一次观测：行数预算重新起算。
    void beginObservation();
    /// 记一条（有界）。关着时什么都不做。
    void record(const Event& e);
    /// 输出 sink；空 = 标准输出。
    void setSink(std::function<void(const std::string&)> sink) { sink_ = std::move(sink); }

    int lines() const { return lines_; }
    int truncated() const { return truncated_; }

    /// 把一条事件格式化成一行（不带换行）。纯函数。
    static std::string format(const Event& e);

private:
    std::unordered_set<int64_t> keys_;
    std::vector<int64_t> order_;
    std::function<void(const std::string&)> sink_;
    int lines_ = 0;
    int truncated_ = 0;
    bool truncation_logged_ = false;
};

}  // namespace voxel_trace
}  // namespace rosiwit_slam
