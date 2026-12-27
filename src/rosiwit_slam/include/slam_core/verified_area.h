#pragma once
#include <array>
#include <cmath>
#include <memory>
#include <set>

namespace rosiwit_slam {
// Immutable per-scan authorization in world coordinates. A beam may cross
// several cells, so every affected surface (not just its endpoint) is checked.
class VerifiedArea {
    using Cell = std::array<int, 3>;
    static Cell cell(double x, double y, double z) {
        return {{int(std::floor(x / 2.)), int(std::floor(y / 2.)), int(std::floor(z / 2.))}};
    }
    std::set<Cell> supported_;
public:
    void add(double x, double y, double z) { supported_.insert(cell(x,y,z)); }
    bool contains(double x, double y, double z) const {
        return std::isfinite(x) && std::isfinite(y) && std::isfinite(z) &&
               supported_.count(cell(x,y,z)) != 0;
    }
    bool empty() const { return supported_.empty(); }
};
using VerifiedAreaPtr = std::shared_ptr<const VerifiedArea>;
}  // namespace rosiwit_slam
