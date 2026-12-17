#pragma once

#include "planar_lidar.hpp"
#include "scan_recorder.hpp"
#include "virtual_imu.hpp"

#include <haru27_navigation/deskew.hpp>
#include <haru27_navigation/odometry.hpp>
#include <haru27_navigation/planar_iekf.hpp>

#include <array>
#include <cmath>
#include <memory>
#include <random>

namespace haru27_sim {

struct SensorConfig {
  unsigned seed{27};
  double mask_deg{};  // extra blind sector centred on the rear of the robot
  double range_bias_mm{};
  double noise_scale{1.};
};

struct ScanReport {
  unsigned sequence{};
  double start{}, reference{};
  std::size_t returns{};
  haru27_navigation::ScanUpdate update;
};

// Only the two virtual sensor models see mjData. The estimator receives
// inertial samples, wheel velocity, measured ranges and a fixed rail map.
class MujocoFusion {
  using Pose = haru27_navigation::Pose;

 public:
  MujocoFusion(const mjModel& model, SensorConfig sensors)
      : imu_(model), lidar_(model), filter_(lidar_.walls()), sensors_(sensors),
        half_step_(model.opt.integrator == mjINT_IMPLICITFAST ? .5*model.opt.timestep : 0) {
    if (!(sensors.mask_deg >= 0 && sensors.mask_deg <= 270) ||
        !std::isfinite(sensors.range_bias_mm) || !std::isfinite(sensors.noise_scale) ||
        sensors.noise_scale < 0 || sensors.noise_scale > 5)
      throw std::invalid_argument("invalid LiDAR mask or range bias");
  }

  void reset(const mjData& d, Pose start) {
    imu_.reset(d);
    filter_.reset(start, d.time);
    now_ = scan_start_ = d.time;
    previous_ = start;
    next_ray_ = 0;
    report_ = {};
    sweep_.clear();
    random_.seed(sensors_.seed);
    normal_.reset();
  }

  void record_scans(const std::string& path) { recorder_ = std::make_unique<ScanRecorder>(path); }
  const SensorConfig& config() const { return sensors_; }

  void update(const mjData& d, const haru27_navigation::SwerveOdometry& wheels) {
    imu_.update(d, [&](const ImuSample& s) {
      // Assumed, reproducible sensor errors. These constants are unknown to
      // the filter. In particular, do not subtract the simulated biases.
      const double ax = s.ax + .010 + .030 * sensors_.noise_scale * normal_(random_);
      const double ay = s.ay - .008 + .030 * sensors_.noise_scale * normal_(random_);
      const double wz = s.wz + .0012 + .0015 * sensors_.noise_scale * normal_(random_);
      filter_.predict(s.time, ax, ay, wz);
    });
    filter_.wheels(wheels.body_velocity(), wheels.residual_mps());
    const double begin = now_;
    now_ = d.time;
    const Pose end = pose();
    const int first = next_ray_;
    while (next_ray_ < rays && scan_start_ + next_ray_*interval <= now_ + 1e-10)
      ++next_ray_;
    if (first != next_ray_) {
      lidar_.sample(d, first, next_ray_, ranges_.data(),
                    scan_start_ + first*interval - begin, interval);
      for (int i = first; i < next_ray_; ++i) {
        if (!std::isfinite(ranges_[i])) continue;
        const double range = std::round(1000 * (ranges_[i] + .006 * sensors_.noise_scale * normal_(random_))
                                        + sensors_.range_bias_mm) / 1000;
        if (sensors_.mask_deg > 0 && std::abs(i - 540) <= 2 * sensors_.mask_deg) continue;
        if (range < .100 || range > 30.) continue;
        const double t = (scan_start_ + i*interval - begin) / (now_ - begin);
        // Yaw is continuous throughout inertial propagation.
        const Pose at_ray{previous_.x + t*(end.x - previous_.x),
                          previous_.y + t*(end.y - previous_.y),
                          previous_.yaw + t*(end.yaw - previous_.yaw)};
        sweep_.add(at_ray, lidar_.x(), lidar_.y(), lidar_.angle(i), range);
      }
    }
    if (next_ray_ == rays) {
      const auto& points = sweep_.finish(filter_.pose());
      auto* mask = recorder_ ? &recorder_->inliers : nullptr;
      report_ = {report_.sequence + 1, scan_start_, filter_.time(),
                 points.size(), filter_.correct(points, mask)};
      if (recorder_) {
        recorder_->write(d.time, filter_.time(), filter_.pose(), filter_.range_bias(), points);
      }
      sweep_.clear();
      next_ray_ = 0;
      scan_start_ += period;
    }
    previous_ = pose();
  }

  Pose pose() const {
    // implicitfast uses v_end * dt for displacement. Relative to the
    // trapezoidal IMU integral from rest this adds dt/2 * v_end. Only apply
    // this conversion at the simulation boundary, including ray timestamps.
    // The virtual gyro already integrates post-step angular rates.
    const double dt = now_ - filter_.time();
    auto p = filter_.pose(dt + half_step_);
    p.yaw = filter_.pose(dt).yaw;
    return p;
  }
  haru27_navigation::Velocity body_velocity() const { return filter_.body_velocity(); }
  const ScanReport& report() const { return report_; }
  const auto& walls() const { return lidar_.walls(); }
  double range_bias() const { return filter_.range_bias(); }

 private:
  static constexpr int rays = 1081;
  // A revolution is 25 ms. Only 270 degrees of it produce measurements.
  static constexpr double period = .025, interval = period / 1440;
  VirtualImu imu_;
  PlanarLidar lidar_;
  haru27_navigation::PlanarIekf filter_;
  SensorConfig sensors_;
  double half_step_;
  std::mt19937 random_;
  std::normal_distribution<double> normal_;
  std::array<double, rays> ranges_{};
  haru27_navigation::Sweep sweep_;
  std::unique_ptr<ScanRecorder> recorder_;
  double now_{}, scan_start_{};
  int next_ray_{};
  Pose previous_{};
  ScanReport report_{};
};

}  // namespace haru27_sim
