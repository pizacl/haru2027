#pragma once

#include "swerve.hpp"
#include "trajectory.hpp"

#include <array>
#include <cmath>
#include <cstddef>

namespace haru27_navigation {

// Encoder-only odometry. Steering angles may wrap; drive angles must be
// cumulative wheel-shaft radians. The four encoders must share a timestamp.
class SwerveOdometry {
 public:
  using Angles = std::array<double, 4>;

  void reset(Pose initial, const Angles& steering, const Angles& drive) {
    pose_ = initial;
    previous_steering_ = steering;
    previous_drive_ = drive;
    velocity_ = {};
    residual_ = 0;
    initialized_ = true;
  }

  void update(double dt, const Angles& steering, const Angles& drive) {
    if (!(dt > 0) || !std::isfinite(dt)) return;
    if (!initialized_) {
      reset({}, steering, drive);
      return;
    }
    Samples wheels{};
    std::size_t count = 0;
    for (std::size_t i = 0; i < wheels.size(); ++i) {
      const double delta = std::remainder(steering[i] - previous_steering_[i],
                                          6.283185307179586);
      const double angle = previous_steering_[i] + 0.5 * delta;
      const double speed = drive::kWheelRadius * (drive[i] - previous_drive_[i]) / dt;
      if (!std::isfinite(angle) || !std::isfinite(speed)) continue;
      wheels[i] = {speed * std::cos(angle), speed * std::sin(angle), true};
      ++count;
    }
    // Do not attribute travel spanning a bad encoder sample to one timestep.
    previous_steering_ = steering;
    previous_drive_ = drive;
    if (count < 3) {
      velocity_ = {};
      residual_ = 0;
      return;
    }

    auto result = fit(wheels);
    if (count == 4) {
      // Reject at most one slipping module, only when the other three agree.
      // Retain its error in the reported RMS so a fault remains observable.
      Fit best = result;
      std::size_t omitted = 0;
      for (std::size_t i = 0; i < wheels.size(); ++i) {
        const auto candidate = fit(wheels, i);
        if (candidate.error2 < best.error2) {
          best = candidate;
          omitted = i;
        }
      }
      const double outside = error2(wheels[omitted], omitted, best.velocity);
      if (outside > 0.05 * 0.05 && outside > 36 * best.error2 / 3) {
        result = best;
        result.error2 += outside;
      }
    }
    residual_ = std::sqrt(result.error2 / count);
    velocity_ = result.velocity;

    // SE(2) exponential of a constant body twist. The sinc form also works
    // for a straight line without subtracting nearly equal cosines.
    const double half = 0.5 * dt * velocity_.w;
    const double scale = dt * (std::abs(half) < 1e-6 ? 1 - half * half / 6 : std::sin(half) / half);
    const double c = std::cos(pose_.yaw + half), s = std::sin(pose_.yaw + half);
    pose_.x += scale * (c * velocity_.vx - s * velocity_.vy);
    pose_.y += scale * (s * velocity_.vx + c * velocity_.vy);
    pose_.yaw += 2 * half;
  }

  Pose pose() const { return pose_; }
  Velocity body_velocity() const { return velocity_; }
  double residual_mps() const { return residual_; }

 private:
  struct Sample { double x{}, y{}; bool valid{}; };
  using Samples = std::array<Sample, 4>;
  struct Fit { Velocity velocity{}; double error2{}; };

  static double error2(Sample wheel, std::size_t i, Velocity v) {
    const auto& p = kModulePositions[i];
    const double dx = wheel.x - (v.vx - p.y * v.w);
    const double dy = wheel.y - (v.vy + p.x * v.w);
    return dx * dx + dy * dy;
  }

  // Minimize sum ||wheel_i - (v + yaw_rate * [-y_i, x_i])||^2.
  // Centering the positions eliminates translation even when a wheel is missing.
  static Fit fit(const Samples& wheels, std::size_t omit = 4) {
    double x = 0, y = 0, u = 0, v = 0, n = 0;
    for (std::size_t i = 0; i < wheels.size(); ++i) {
      if (i == omit || !wheels[i].valid) continue;
      x += kModulePositions[i].x;
      y += kModulePositions[i].y;
      u += wheels[i].x;
      v += wheels[i].y;
      ++n;
    }
    x /= n;
    y /= n;
    u /= n;
    v /= n;
    double cross = 0, radius2 = 0;
    for (std::size_t i = 0; i < wheels.size(); ++i) {
      if (i == omit || !wheels[i].valid) continue;
      const auto& p = kModulePositions[i];
      cross += (p.x - x) * (wheels[i].y - v) - (p.y - y) * (wheels[i].x - u);
      radius2 += (p.x - x) * (p.x - x) + (p.y - y) * (p.y - y);
    }
    const double w = cross / radius2;
    Fit result{{u + w * y, v - w * x, w}, 0};
    for (std::size_t i = 0; i < wheels.size(); ++i) {
      if (i != omit && wheels[i].valid) result.error2 += error2(wheels[i], i, result.velocity);
    }
    return result;
  }

  Angles previous_steering_{}, previous_drive_{};
  Pose pose_{};
  Velocity velocity_{};
  double residual_{};
  bool initialized_{};
};

}  // namespace haru27_navigation
