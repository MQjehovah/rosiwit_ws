// src/algorithms/localization/maintainer/voxel_trace.cpp
#include "algorithms/localization/maintainer/voxel_trace.h"

#include <cstdio>
#include <iostream>

namespace rosiwit_slam {
namespace voxel_trace {

namespace {

// 浮点：-1 = 没有这个值，打成 -。
void appendF(std::string& out, const char* key, float v, int prec = 4) {
    out += key;
    out += '=';
    if (v < 0.0f) {
        out += '-';
        return;
    }
    char buf[48];
    std::snprintf(buf, sizeof(buf), "%.*f", prec, static_cast<double>(v));
    out += buf;
}

// “前后”对：key=before->after。
void appendFPair(std::string& out, const char* key, float before, float after) {
    appendF(out, key, before);
    out += "->";
    if (after < 0.0f) out += '-';
    else {
        char buf[48];
        std::snprintf(buf, sizeof(buf), "%.4f", static_cast<double>(after));
        out += buf;
    }
}

void appendU(std::string& out, const char* key, unsigned long long v) {
    char buf[48];
    std::snprintf(buf, sizeof(buf), "%s=%llu", key, v);
    out += buf;
}

void appendUPair(std::string& out, const char* key, unsigned long long before, unsigned long long after) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%s=%llu->%llu", key, before, after);
    out += buf;
}

void appendS(std::string& out, const char* key, const char* v) {
    out += key;
    out += '=';
    out += (v && *v) ? v : "-";
}

}  // namespace

void VoxelTrace::setKeys(const std::vector<int64_t>& keys) {
    keys_.clear();
    order_.clear();
    for (const int64_t k : keys) {
        if (static_cast<int>(order_.size()) >= kMaxVoxels) break;
        if (keys_.insert(k).second) order_.push_back(k);
    }
    lines_ = truncated_ = 0;
    truncation_logged_ = false;
}

void VoxelTrace::beginObservation() {
    lines_ = 0;
    truncated_ = 0;
    truncation_logged_ = false;
}

void VoxelTrace::record(const Event& e) {
    if (!enabled()) return;
    if (lines_ >= kMaxLinesPerObs) {
        ++truncated_;
        if (!truncation_logged_) {
            truncation_logged_ = true;
            const std::string line = std::string("[trace] truncated: more than ") + std::to_string(kMaxLinesPerObs) +
                                     " events for one observation";
            if (sink_) sink_(line); else std::cout << line << std::endl;
        }
        return;
    }
    ++lines_;
    const std::string line = format(e);
    if (sink_) sink_(line); else std::cout << line << std::endl;
}

std::string VoxelTrace::format(const Event& e) {
    std::string out = "[trace] ";
    appendS(out, "kind", e.kind);
    if (e.vk != 0) {
        char buf[48];
        std::snprintf(buf, sizeof(buf), " vk=%lld", static_cast<long long>(e.vk));
        out += buf;
    }
    if (e.sid != 0) appendU(out, " sid", e.sid);
    if (e.unit != 0) appendU(out, " unit", e.unit);
    if (e.kind && (std::string(e.kind) == "obs" || std::string(e.kind) == "voxel")) {   // 访问号 = 块 + 已关闭访问数
        appendU(out, " visit", e.visit);
        char buf[48];
        std::snprintf(buf, sizeof(buf), " block=%d,%d", e.block_x, e.block_y);
        out += buf;
    }
    if (e.scan_seq != 0 || e.map_gen != 0 || e.session != 0) {
        char buf[96];
        std::snprintf(buf, sizeof(buf), " obs=%llu/%u/%u/%u", static_cast<unsigned long long>(e.map_gen), e.session,
                      static_cast<unsigned>(e.sensor), e.scan_seq);
        out += buf;
        if (e.stamp > 0.0) {
            std::snprintf(buf, sizeof(buf), "@%.3f", e.stamp);
            out += buf;
        }
        out += e.trusted ? " trusted=1" : " trusted=0";
    }
    if (e.label && *e.label) {
        appendS(out, " label", e.label);
        appendF(out, " d", e.lateral, 3);
        appendF(out, " s", e.along, 3);
    }
    if (e.ticks != 0) {
        char buf[32];
        std::snprintf(buf, sizeof(buf), " ticks=%d", e.ticks);
        out += buf;
    }
    if (e.w_before >= 0.0f || e.w_after >= 0.0f) appendFPair(out, " w", e.w_before, e.w_after);
    if (e.v_before >= 0.0f || e.v_after >= 0.0f) appendFPair(out, " v", e.v_before, e.v_after);
    if (e.state_before != 0xFF || e.state_after != 0xFF) {
        char buf[48];
        std::snprintf(buf, sizeof(buf), " state=0x%02x->0x%02x", e.state_before, e.state_after);
        out += buf;
    }
    if (e.w_before >= 0.0f || e.w_after >= 0.0f) {
        out += e.promoted_before ? " promoted=1" : " promoted=0";
        out += e.promoted_after ? "->1" : "->0";
    }
    if (e.rev_after != 0 || e.save_after != 0) {
        appendUPair(out, " rev", e.rev_before, e.rev_after);
        appendUPair(out, " save", e.save_before, e.save_after);
    }
    if (e.reason && *e.reason) appendS(out, " reason", e.reason);
    return out;
}

}  // namespace voxel_trace
}  // namespace rosiwit_slam
