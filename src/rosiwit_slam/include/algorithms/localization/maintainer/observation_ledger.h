// include/algorithms/localization/maintainer/observation_ledger.h
//
// 观测台账（2026-12-26，任务书 4.2；持久工作图设计 6.2）。
//
// 每帧扫描有一个唯一身份，在采集端分配。实时写入与子图结算带的是同一个身份，所以同一观测
// 只记一次：已经入队、聚合或提交过的再投都是重复。队列丢弃要有回执；被丢弃且采集时受信的
// 观测最多补交一次；采集时没有通过准入的观测任何时候都不能补交（离开覆盖、任务结束、
// 手动保存、强制清理都不能补发授权）。记录有界，水位表示“比它早的观测都已处理完”，
// 水位之前的迟到观测直接作废。
//
// 只依赖标准库和计票单位的键。
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>

#include "slam_core/verified_area.h"
#include "algorithms/localization/maintainer/view_voting.h"

namespace rosiwit_slam {
namespace obs_ledger {

// 原始扫描的身份，采集端分配。
struct ObservationId {
    uint64_t map_generation = 0;
    uint32_t session_id = 0;
    uint16_t sensor_id = 0;
    uint32_t scan_seq = 0;

    friend bool operator==(const ObservationId& a, const ObservationId& b) {
        return a.map_generation == b.map_generation && a.session_id == b.session_id &&
               a.sensor_id == b.sensor_id && a.scan_seq == b.scan_seq;
    }

    struct Hash {
        size_t operator()(const ObservationId& id) const {
            size_t h = std::hash<uint64_t>()(id.map_generation);
            h = h * 13154239177u + std::hash<uint32_t>()(id.session_id);
            h = h * 13154239177u + std::hash<uint16_t>()(id.sensor_id);
            h = h * 13154239177u + std::hash<uint32_t>()(id.scan_seq);
            return h;
        }
    };
};

// 实时写入与子图结算共用的观测引用。
struct ObservationRef {
    ObservationId id;
    double stamp = 0;            // 采集时间（帧末）
    view_voting::UnitKey unit;   // 采集时的计票单位，不因结算重新编号
    bool trusted = false;        // 采集时的准入结论：全局可信且过了写图门
    VerifiedAreaPtr area;        // 空指针为原写门，桥接授权必须携带非空的已核验区域
};

enum class ObsState : uint8_t { Unknown, Enqueued, Aggregated, Committed, VoidDropped };

enum class SubmitResult : uint8_t {
    Accepted,              // 应当处理这一帧
    Duplicate,             // 已经入队、聚合或提交过：不再处理
    VoidUntrusted,         // 采集时没有通过准入：不能补交
    VoidBeyondWatermark,   // 比它早的观测都已处理完，无法保证顺序
    VoidStaleGeneration,   // 属于旧的地图代号或会话
    LateSealedUnit,        // 它的计票单位已经封存（视角持续太久没变）：迟到的证据不再处理
};

// 单写线程的唯一入口配合一张有界的观测记录。内部有一把互斥锁：丢弃回执来自跟踪线程，
// 其余调用来自地图更新线程。可移动，不可拷贝。
class ObservationLedger {
public:
    static constexpr size_t kMaxRecords = 4096;

    ObservationLedger();
    ~ObservationLedger();
    ObservationLedger(ObservationLedger&&) noexcept;
    ObservationLedger& operator=(ObservationLedger&&) noexcept;

    // 换图：清空一切，之后旧代号、旧会话的身份都是过期的。
    void reset(uint64_t map_generation, uint32_t session_id);
    // 单写线程：唯一入口。
    SubmitResult submit(const ObservationRef& obs);
    // 任意线程：队列丢弃的回执。
    void noteDropped(const ObservationId& id);
    void noteAggregated(const ObservationId& id);               // 单写线程
    void noteCommitted(const ObservationId& id);                // 单写线程
    ObsState state(const ObservationId& id) const;
    uint32_t watermark() const;
    size_t size() const;
    // 已处理水位 (2026-12-27): 所有序号 <= 它的观测都已提交或作废, 没有在途的。
    // 判断"一个计票单位的观测是不是都处理完了"用它, 不用裁剪记录的 watermark()。
    uint32_t settledWatermark() const;
    // [lo, hi] 里处于"已作废-被丢弃"的观测数。一个单位的序号区间里有被丢弃的观测, 它的证据就不完整。
    uint32_t countDropped(uint32_t lo, uint32_t hi) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace obs_ledger
}  // namespace rosiwit_slam
