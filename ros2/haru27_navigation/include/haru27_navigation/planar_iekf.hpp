#pragma once

#include "scan_matcher.hpp"

#include <array>
#include <cstdint>
#include <memory>
#include <vector>

namespace haru27_navigation {

struct ScanUpdate {
  bool accepted{};
  int iterations{}, inliers{};
  double rms{};
};

// Planar inertial navigation in a known field. The update uses one fixed
// predicted distribution per sweep, including when associations change.
class PlanarIekf {
 public:
  explicit PlanarIekf(std::vector<Segment2> walls);
  ~PlanarIekf();
  void reset(Pose start, double time = 0);
  // Interval-mean specific force and yaw rate, timestamp at interval end.
  void predict(double time, double ax, double ay, double wz);
  void wheels(Velocity body, double residual_mps);
  // Optional mask reports the actual associations of the closing iteration.
  ScanUpdate correct(const std::vector<ScanPoint>& points,
                     std::vector<std::uint8_t>* inliers = nullptr);
  Pose pose(double extrapolate_seconds = 0) const;
  Velocity body_velocity() const;
  double time() const;
  double range_bias() const;
  // x, y, yaw, world vx, world vy, accelerometer biases x/y, gyro bias z,
  // common LiDAR range offset in metres.
  std::array<double, 9> variances() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace haru27_navigation
