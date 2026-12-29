#pragma once

#include <algorithm>
#include <cmath>

namespace rosiwit_navigation {
namespace core {

// Cap a turn so that two control periods of actuation delay plus braking
// fit inside the remaining angle: |w| * delay + w^2 / (2*a) <= |error|.
inline double angularBrakeLimit(double error, double acceleration, double dt)
{
  const double a = std::max(0.0, acceleration);
  const double lag = 2.0 * std::max(0.0, dt) * a;
  return std::sqrt(lag * lag + 2.0 * a * std::fabs(error)) - lag;
}

}  // namespace core
}  // namespace rosiwit_navigation
