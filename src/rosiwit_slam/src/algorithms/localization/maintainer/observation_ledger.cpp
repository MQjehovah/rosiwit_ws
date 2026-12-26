// src/algorithms/localization/maintainer/observation_ledger.cpp
#include "algorithms/localization/maintainer/observation_ledger.h"

#include <algorithm>
#include <iterator>
#include <mutex>
#include <unordered_map>
#include <utility>

namespace rosiwit_slam {
namespace obs_ledger {

struct ObservationLedger::Impl {
    std::mutex mu;
    uint64_t map_generation = 0;
    uint32_t session_id = 0;
    std::unordered_map<uint32_t, ObsState> records;   // scan_seq → 状态，只留水位之上的
    uint32_t watermark = 0;
    uint32_t newest_seq = 0;

    bool isCurrent(const ObservationId& id) const {
        return id.map_generation == map_generation && id.session_id == session_id;
    }

    // 记录超界：把水位提到“最新序号 − 容量”，丢掉水位及以下的记录。
    void trimLocked() {
        if (records.size() <= kMaxRecords) return;
        if (newest_seq > static_cast<uint32_t>(kMaxRecords)) {
            const uint32_t target = newest_seq - static_cast<uint32_t>(kMaxRecords);
            if (target > watermark) watermark = target;
        }
        for (auto it = records.begin(); it != records.end();) {
            it = it->first <= watermark ? records.erase(it) : std::next(it);
        }
    }
};

ObservationLedger::ObservationLedger() : impl_(new Impl) {}
ObservationLedger::~ObservationLedger() = default;
ObservationLedger::ObservationLedger(ObservationLedger&&) noexcept = default;
ObservationLedger& ObservationLedger::operator=(ObservationLedger&&) noexcept = default;

void ObservationLedger::reset(uint64_t map_generation, uint32_t session_id) {
    std::lock_guard<std::mutex> lk(impl_->mu);
    impl_->map_generation = map_generation;
    impl_->session_id = session_id;
    impl_->records.clear();
    impl_->watermark = 0;
    impl_->newest_seq = 0;
}

SubmitResult ObservationLedger::submit(const ObservationRef& obs) {
    std::lock_guard<std::mutex> lk(impl_->mu);
    if (!impl_->isCurrent(obs.id)) return SubmitResult::VoidStaleGeneration;
    const uint32_t seq = obs.id.scan_seq;
    impl_->newest_seq = std::max(impl_->newest_seq, seq);

    const auto it = impl_->records.find(seq);
    if (it != impl_->records.end()) {
        switch (it->second) {
            case ObsState::Enqueued:
            case ObsState::Aggregated:
            case ObsState::Committed:
                return SubmitResult::Duplicate;
            case ObsState::VoidDropped:
                // 被丢弃过：采集时受信、仍在水位内的才允许补交一次
                if (!obs.trusted) return SubmitResult::VoidUntrusted;
                if (seq <= impl_->watermark) return SubmitResult::VoidBeyondWatermark;
                it->second = ObsState::Enqueued;
                return SubmitResult::Accepted;
            default:
                break;
        }
    }
    if (!obs.trusted) return SubmitResult::VoidUntrusted;        // 没有通过准入的观测不能补交
    if (seq <= impl_->watermark) return SubmitResult::VoidBeyondWatermark;
    impl_->records[seq] = ObsState::Enqueued;
    impl_->trimLocked();
    return SubmitResult::Accepted;
}

void ObservationLedger::noteDropped(const ObservationId& id) {
    std::lock_guard<std::mutex> lk(impl_->mu);
    if (!impl_->isCurrent(id)) return;                           // 旧地图、旧会话的回执
    const uint32_t seq = id.scan_seq;
    if (seq <= impl_->watermark) return;
    impl_->newest_seq = std::max(impl_->newest_seq, seq);
    ObsState& st = impl_->records[seq];
    if (st == ObsState::Unknown || st == ObsState::Enqueued) st = ObsState::VoidDropped;
    impl_->trimLocked();
}

void ObservationLedger::noteAggregated(const ObservationId& id) {
    std::lock_guard<std::mutex> lk(impl_->mu);
    if (!impl_->isCurrent(id)) return;
    const auto it = impl_->records.find(id.scan_seq);
    if (it != impl_->records.end()) it->second = ObsState::Aggregated;
}

void ObservationLedger::noteCommitted(const ObservationId& id) {
    std::lock_guard<std::mutex> lk(impl_->mu);
    if (!impl_->isCurrent(id)) return;
    const auto it = impl_->records.find(id.scan_seq);
    if (it != impl_->records.end()) it->second = ObsState::Committed;
}

ObsState ObservationLedger::state(const ObservationId& id) const {
    std::lock_guard<std::mutex> lk(impl_->mu);
    if (!impl_->isCurrent(id)) return ObsState::Unknown;
    const auto it = impl_->records.find(id.scan_seq);
    return it == impl_->records.end() ? ObsState::Unknown : it->second;
}

uint32_t ObservationLedger::watermark() const {
    std::lock_guard<std::mutex> lk(impl_->mu);
    return impl_->watermark;
}

size_t ObservationLedger::size() const {
    std::lock_guard<std::mutex> lk(impl_->mu);
    return impl_->records.size();
}

uint32_t ObservationLedger::settledWatermark() const {
    std::lock_guard<std::mutex> lk(impl_->mu);
    uint32_t w = impl_->newest_seq;
    for (const auto& rec : impl_->records) {
        if (rec.second == ObsState::Enqueued || rec.second == ObsState::Aggregated) {
            if (rec.first == 0) return 0;
            w = std::min(w, rec.first - 1);
        }
    }
    return w;
}

uint32_t ObservationLedger::countDropped(uint32_t lo, uint32_t hi) const {
    std::lock_guard<std::mutex> lk(impl_->mu);
    uint32_t n = 0;
    for (const auto& rec : impl_->records)
        if (rec.second == ObsState::VoidDropped && rec.first >= lo && rec.first <= hi) ++n;
    return n;
}

}  // namespace obs_ledger
}  // namespace rosiwit_slam
