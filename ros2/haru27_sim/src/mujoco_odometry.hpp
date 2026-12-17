#pragma once

#include "mujoco_fusion.hpp"

#include <haru27_navigation/odometry.hpp>
#include <mujoco/mujoco.h>

#include <array>
#include <optional>
#include <stdexcept>
#include <string>

namespace haru27_sim {

enum class PoseSource { Swerve, Iekf, GroundTruth };

inline PoseSource pose_source(const std::string& name) {
  if (name == "swerve") return PoseSource::Swerve;
  if (name == "iekf") return PoseSource::Iekf;
  if (name == "ground_truth") return PoseSource::GroundTruth;
  throw std::invalid_argument("odometry_source must be iekf, swerve or ground_truth");
}

// Sample the wheel output angles at physics rate, independently of the
// command stream and of the ROS publication rate.
class MujocoOdometry {
 public:
  MujocoOdometry(const mjModel& model, PoseSource source, SensorConfig sensors = {})
      : dt_(model.opt.timestep) {
    if (source == PoseSource::Iekf) fusion_.emplace(model, sensors);
    auto address = [&](const std::string& name) {
      const int id = mj_name2id(&model, mjOBJ_JOINT, name.c_str());
      if (id < 0 || model.jnt_type[id] != mjJNT_HINGE)
        throw std::runtime_error("Missing encoder hinge: " + name);
      return model.jnt_qposadr[id];
    };
    int i = 0;
    for (const std::string leg : {"fl", "fr", "rl", "rr"}) {
      steer_[i] = address(leg + "_steer");
      drive_[i++] = address(leg + "_drive");
    }
  }

  void reset(const mjData& data, haru27_navigation::Pose start = {-3.112, 0, 0}) {
    estimate_.reset(start, sample(data, steer_), sample(data, drive_));
    if (fusion_) fusion_->reset(data, start);
  }

  void update(const mjData& data) {
    estimate_.update(dt_, sample(data, steer_), sample(data, drive_));
    if (fusion_) fusion_->update(data, estimate_);
  }

  haru27_navigation::Pose pose() const { return fusion_ ? fusion_->pose() : estimate_.pose(); }
  haru27_navigation::Velocity body_velocity() const {
    return fusion_ ? fusion_->body_velocity() : estimate_.body_velocity();
  }
  double residual_mps() const { return estimate_.residual_mps(); }
  const auto& wheels() const { return estimate_; }
  const auto& fusion() const { return fusion_; }
  void record_scans(const std::string& path) {
    if (!fusion_) throw std::invalid_argument("Scan recording requires iekf odometry");
    fusion_->record_scans(path);
  }

 private:
  static std::array<double, 4> sample(const mjData& d, const std::array<int, 4>& indices) {
    return {d.qpos[indices[0]], d.qpos[indices[1]], d.qpos[indices[2]], d.qpos[indices[3]]};
  }

  double dt_;
  std::array<int, 4> steer_{}, drive_{};
  haru27_navigation::SwerveOdometry estimate_;
  std::optional<MujocoFusion> fusion_;
};

}  // namespace haru27_sim
