#pragma once

#include "trajectory.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace haru27_navigation {

// Track a jerk-limited S curve or a blended route. Positions and velocities use the world frame.
// Call update once per 10 ms, including after duration() to settle at the goal.
class Motion {
 public:
  void plan(Pose start, Pose goal, double vmax, double amax) {
    plan_route(start, {goal}, vmax, amax);
  }

  void plan_route(Pose start, const std::vector<Pose>& points, double vmax, double amax,
                  const Trajectory::Corridor& clear = {}, double jmax = Trajectory::linear_jerk) {
    if (clear) trajectory_.fastest(start, points, vmax, amax, clear, jmax);
    else trajectory_.plan(start, points, vmax, amax, {}, jmax);
    start_ = start;
    path_ = trajectory_.at(trajectory_.duration()).p;
    vmax_ = vmax;
    amax_ = amax;
    initialized_ = false;
    linear_lag_ = angular_lag_ = 0.0;
  }

  double duration() const { return trajectory_.duration(); }
  Pose reference(double t) const { return trajectory_.reference(t); }
  Velocity tangent(double t) const {
    const auto v = trajectory_.at(t).v;
    return {v[0], v[1], v[2]};
  }

  Velocity update(double elapsed, Pose actual, Velocity measured_world) {
    const Vec v{measured_world.vx, measured_world.vy, measured_world.w};
    Vec p{actual.x - start_.x, actual.y - start_.y, actual.yaw - start_.yaw};
    const auto now = trajectory_.at(elapsed);
    const double yaw_ref = now.p[2];
    p[2] = yaw_ref + wrap(p[2] - yaw_ref);

    Horizon target_p{}, target_v{}, nominal{};
    auto prev_velocity = now.v;
    for (std::size_t i = 0; i < kN; ++i) {
      const auto ref = trajectory_.at(elapsed + (i + 1) * kStep);
      for (int j = 0; j < 3; ++j) {
        target_p[i][j] = ref.p[j];
        target_v[i][j] = ref.v[j];
        nominal[i][j] = (ref.v[j] - prev_velocity[j]) / kStep;
      }
      prev_velocity = ref.v;
    }
    // Shift the last solution half a prediction step for the next 100 Hz tick.
    for (std::size_t i = 0; i < kN; ++i) {
      for (int j = 0; j < 3; ++j) {
        inputs_[i][j] = initialized_ && i + 1 < kN
                            ? 0.5 * (inputs_[i][j] + inputs_[i + 1][j])
                            : nominal[i][j];
      }
    }
    solve(p, v, target_p, target_v, nominal);

    // Integrate only the first acceleration. Retain the previous setpoint
    // across the wheel servo lag, but bound its lead during steering or slip.
    Vec lead{};
    if (initialized_) {
      for (int j = 0; j < 3; ++j) {
        lead[j] = command_[j] - v[j];
      }
      limit(lead, 0.04 * amax_, 0.04 * kYawAccel);
    }
    Vec next{};
    for (int j = 0; j < 3; ++j) {
      next[j] = v[j] + lead[j] + kTick * inputs_[0][j];
    }
    // A delayed chassis can be behind the time reference but already close
    // to its stopping distance. Reserve room for one tick and servo lag.
    const double distance = std::hypot(p[0] - path_[0], p[1] - path_[1]);
    const double angle = std::abs(p[2] - path_[2]);
    // Preserve the lag estimate across the drive/brake sign change.
    linear_lag_ = std::max(0.95 * linear_lag_, std::hypot(lead[0], lead[1]));
    angular_lag_ = std::max(0.95 * angular_lag_, std::abs(lead[2]));
    // Compensate part of the drive time constant with the change in
    // reference acceleration, then enforce command speed and slew bounds.
    constexpr double kDriveLead = 0.012;
    const auto future = trajectory_.at(elapsed + kTick);
    for (int j = 0; j < 2; ++j) next[j] += kDriveLead * (future.a[j] - now.a[j]);
    const double brake = braking_speed(distance, amax_, 0.5 * linear_lag_);
    const double turn = braking_speed(angle, kYawAccel, angular_lag_);
    if (elapsed >= duration()) {
      // The remaining error can be transverse to the wheel direction. Do not
      // accumulate a velocity lead while the modules steer into that error.
      for (int j = 0; j < 3; ++j) next[j] = 7.0 * (path_[j] - p[j]);
    }
    limit(next, std::min(vmax_, brake), std::min(kYawRate, turn));
    const double wheel_bound = std::hypot(next[0], next[1]) + kRadius * std::abs(next[2]);
    if (wheel_bound > kWheelSpeed) {
      for (auto& x : next) {
        x *= kWheelSpeed / wheel_bound;
      }
    }
    if (elapsed >= duration() && distance < 0.0008 && angle < 0.001 &&
        std::hypot(v[0], v[1]) < 0.01 && std::abs(v[2]) < 0.01) {
      next = {};
    }
    // Braking and lag compensation can change the raw setpoint faster than
    // the acceleration bound. Interpolate within the convex speed limits.
    if (initialized_) {
      Vec delta{next[0] - command_[0], next[1] - command_[1], next[2] - command_[2]};
      const double ratio = std::max({1.0, std::hypot(delta[0], delta[1]) / (kTick * amax_),
                                     std::abs(delta[2]) / (kTick * kYawAccel)});
      for (int j = 0; j < 3; ++j) {
        next[j] = command_[j] + delta[j] / ratio;
      }
    }
    command_ = next;
    initialized_ = true;
    return {command_[0], command_[1], command_[2]};
  }

 private:
  using Vec = std::array<double, 3>;
  static constexpr std::size_t kN = 25;
  using Horizon = std::array<Vec, kN>;
  static constexpr double kTick = 0.01, kStep = 0.02;
  static constexpr double kYawRate = 4.0, kYawAccel = 8.0;
  static constexpr double kRadius = kModuleRadius, kWheelSpeed = drive::kMaxSpeed;

  static double wrap(double angle) { return std::remainder(angle, 6.283185307179586); }

  static double braking_speed(double distance, double accel, double lag_speed) {
    const double reserve = kTick * accel + lag_speed;
    return std::sqrt(2 * accel * distance + reserve * reserve) - reserve;
  }

  static void limit(Vec& x, double linear, double angular) {
    const double norm_sq = x[0] * x[0] + x[1] * x[1];
    if (norm_sq > linear * linear) {
      const double scale = linear / std::sqrt(norm_sq);
      x[0] *= scale;
      x[1] *= scale;
    }
    x[2] = std::clamp(x[2], -angular, angular);
  }

  // Accelerated projected gradient on the complete input sequence. The
  // double-integrator rollout and its adjoint evaluate the gradient in O(N).
  void solve(const Vec& p0, const Vec& v0, const Horizon& target_p,
             const Horizon& target_v, const Horizon& nominal) {
    constexpr double q_p = 180.0, q_v = 3.0, r = 0.012;
    constexpr double half_h2 = 0.5 * kStep * kStep;
    // An upper bound for the Hessian norm is its largest absolute row
    // sum (the first acceleration influences every subsequent state).
    constexpr double lipschitz = [=] {
      double sum = r;
      for (std::size_t k = 1; k <= kN; ++k) {
        sum += q_p * (2 * k - 1) * half_h2 * k * k * half_h2 + q_v * k * kStep * kStep;
      }
      return sum;
    }();
    const double momentum = (std::sqrt(lipschitz) - std::sqrt(r)) /
                            (std::sqrt(lipschitz) + std::sqrt(r));
    Horizon trial = inputs_, ep{}, ev{};
    for (int iteration = 0; iteration < 16; ++iteration) {
      Vec p = p0, v = v0;
      for (std::size_t i = 0; i < kN; ++i) {
        for (int j = 0; j < 3; ++j) {
          p[j] += kStep * v[j] + half_h2 * trial[i][j];
          v[j] += kStep * trial[i][j];
          ep[i][j] = q_p * (p[j] - target_p[i][j]);
          ev[i][j] = q_v * (v[j] - target_v[i][j]);
        }
      }
      Vec dp{}, dv{};
      for (std::size_t i = kN; i-- > 0;) {
        Vec next{};
        for (int j = 0; j < 3; ++j) {
          dp[j] += ep[i][j];
          dv[j] += ev[i][j];
          const double gradient = r * (trial[i][j] - nominal[i][j]) + half_h2 * dp[j] + kStep * dv[j];
          next[j] = trial[i][j] - gradient / lipschitz;
          dv[j] += kStep * dp[j];
        }
        limit(next, amax_, kYawAccel);
        for (int j = 0; j < 3; ++j) {
          trial[i][j] = next[j] + momentum * (next[j] - inputs_[i][j]);
        }
        inputs_[i] = next;
      }
    }
  }

  Pose start_{};
  Vec path_{}, command_{};
  Horizon inputs_{};
  Trajectory trajectory_;
  double vmax_{}, amax_{};
  double linear_lag_{}, angular_lag_{};
  bool initialized_{};
};

}  // namespace haru27_navigation
