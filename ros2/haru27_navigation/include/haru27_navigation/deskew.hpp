#pragma once

#include "scan_matcher.hpp"

#include <cmath>
#include <vector>

namespace haru27_navigation {

// Motion-compensate both ends of every ray. A common origin for all rays
// would give incorrect visibility near a corner during rapid motion.
class Sweep {
 public:
  void clear() { points_.clear(); }

  void add(Pose at_ray, double offset_x, double offset_y, double angle, double range) {
    if (!(range > 0) || !std::isfinite(range)) return;
    const double c = std::cos(at_ray.yaw), s = std::sin(at_ray.yaw);
    const double x = at_ray.x + c*offset_x - s*offset_y;
    const double y = at_ray.y + s*offset_x + c*offset_y;
    points_.push_back({x + range*std::cos(at_ray.yaw + angle),
                       y + range*std::sin(at_ray.yaw + angle), x, y});
  }

  const std::vector<ScanPoint>& finish(Pose reference) {
    const double c = std::cos(reference.yaw), s = std::sin(reference.yaw);
    const auto inverse = [&](double& x, double& y) {
      const double dx = x - reference.x, dy = y - reference.y;
      x = c*dx + s*dy;
      y = -s*dx + c*dy;
    };
    for (auto& p : points_) {
      inverse(p.x, p.y);
      inverse(p.ox, p.oy);
    }
    return points_;
  }

 private:
  std::vector<ScanPoint> points_;
};

}  // namespace haru27_navigation
