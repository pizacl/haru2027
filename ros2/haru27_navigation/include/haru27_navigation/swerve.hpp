#pragma once

#include "drive.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace haru27_navigation {

// Steering axes in base_link [m]. All module arrays use FL, FR, RL, RR.
struct ModulePosition { double x, y; };
inline constexpr double kModuleOffset = 0.210;
inline constexpr double kModuleRadius = kModuleOffset * 1.4142135623730951;
inline constexpr std::array<ModulePosition, 4> kModulePositions{{
    {kModuleOffset, kModuleOffset}, {kModuleOffset, -kModuleOffset},
    {-kModuleOffset, kModuleOffset}, {-kModuleOffset, -kModuleOffset},
}};

struct ModuleCommand {
  double steering;  // Continuous steering target [rad].
  double speed;     // Signed wheel surface speed [m/s].
};

// Bound the error applied to the 27 N m/rad position servo. The drive
// speed still uses the current measured direction (even during pre-steering).
inline double steering_target(double requested, double measured) {
  return measured + std::clamp(requested - measured, -0.22, 0.22);
}

// Body frame: +x forward, +y left, positive yaw counterclockwise.
// Both arrays use FL, FR, RL, RR order. Steering zero points forward.
inline std::array<ModuleCommand, 4> swerve(
    double vx, double vy, double yaw_rate,
    const std::array<double, 4>& measured_steering) {
  constexpr double kStopSpeed = 1e-8;
  constexpr double kPi = 3.14159265358979323846;

  std::array<ModuleCommand, 4> result{};
  double peak = 0.0;
  for (std::size_t i = 0; i < kModulePositions.size(); ++i) {
    const double x = vx - yaw_rate * kModulePositions[i].y;
    const double y = vy + yaw_rate * kModulePositions[i].x;
    const double magnitude = std::hypot(x, y);
    const double measured = measured_steering[i];
    if (magnitude < kStopSpeed) {
      result[i] = {measured, 0.0};
      continue;
    }
    peak = std::max(peak, magnitude);

    // Keep the nearest unwrapped steering target. Beyond 90 degrees the
    // projection below automatically reverses the drive direction.
    double delta = std::remainder(std::atan2(y, x) - measured, 2.0 * kPi);
    if (delta > kPi / 2.0) {
      delta -= kPi;
    } else if (delta < -kPi / 2.0) {
      delta += kPi;
    }
    result[i] = {measured + delta, x * std::cos(measured) + y * std::sin(measured)};
  }

  // Use the requested vector norms so steering lag cannot hide saturation.
  if (peak > drive::kMaxSpeed) {
    const double scale = drive::kMaxSpeed / peak;
    for (auto& command : result) {
      command.speed *= scale;
    }
  }
  return result;
}

}  // namespace haru27_navigation
