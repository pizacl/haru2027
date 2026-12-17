#pragma once

#include "mujoco_odometry.hpp"

#include <haru27_navigation/drive.hpp>
#include <haru27_navigation/motion.hpp>
#include <haru27_navigation/swerve.hpp>
#include <mujoco/mujoco.h>

#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

namespace haru27_sim {
using haru27_navigation::Motion;
using haru27_navigation::Pose;
using haru27_navigation::Velocity;

inline void require(bool ok, const std::string& what) {
  if (!ok) throw std::runtime_error(what);
}

// Read only positions/velocities; the only inputs during a run are actuator commands.
class Arena {
 public:
  explicit Arena(const std::string& scene, haru27_navigation::drive::Supply supply = {},
                 PoseSource source = PoseSource::Iekf, SensorConfig sensors = {})
      : supply_(supply), source_(source) {
    supply_.validate();
    char error[2048]{};
    model.reset(mj_loadXML(scene.c_str(), nullptr, error, sizeof(error)));
    require(model != nullptr, std::string("MJCF: ") + error);
    data.reset(mj_makeData(model.get()));
    require(data != nullptr, "mj_makeData");
    require(std::abs(model->opt.timestep - 0.002) < 1e-10, "expected 2 ms physics");
    mj_forward(model.get(), data.get());
    encoders_.emplace(*model, source, sensors);
    encoders_->reset(*data);
    const int base = id(mjOBJ_JOINT, "base_free");
    pos_ = model->jnt_qposadr[base];
    vel_ = model->jnt_dofadr[base];
    int i = 0;
    for (const std::string wheel : {"fl", "fr", "rl", "rr"}) {
      wheels_[i++] = {model->jnt_qposadr[id(mjOBJ_JOINT, wheel + "_steer")],
                      model->jnt_dofadr[id(mjOBJ_JOINT, wheel + "_drive")],
                      id(mjOBJ_ACTUATOR, wheel + "_steer_cmd"),
                      id(mjOBJ_ACTUATOR, wheel + "_drive_cmd")};
    }
  }

  int id(mjtObj type, const std::string& name) const {
    const int n = mj_name2id(model.get(), type, name.c_str());
    require(n >= 0, "Missing " + name);
    return n;
  }
  const mjtNum* xyz(int body) const { return data->xpos + 3 * body; }
  double& motor(const std::string& name) { return data->ctrl[id(mjOBJ_ACTUATOR, name)]; }
  double joint(const std::string& name) const {
    return data->qpos[model->jnt_qposadr[id(mjOBJ_JOINT, name)]];
  }
  const MujocoOdometry& odometry() const { return *encoders_; }
  void record_scans(const std::string& path) { encoders_->record_scans(path); }
  Pose truth_pose() const {
    const auto* q = data->qpos + pos_;
    return {q[0], q[1], std::atan2(2 * (q[3] * q[6] + q[4] * q[5]),
                                    1 - 2 * (q[5] * q[5] + q[6] * q[6]))};
  }
  Velocity truth_velocity() const {
    const auto* v = data->qvel + vel_;
    return {v[0], v[1], v[5]};
  }
  Pose pose() const {
    return source_ == PoseSource::GroundTruth ? truth_pose() : odometry().pose();
  }
  Velocity velocity() const {
    if (source_ == PoseSource::GroundTruth) return truth_velocity();
    const auto v = odometry().body_velocity();
    const double yaw = odometry().pose().yaw;
    const double c = std::cos(yaw), s = std::sin(yaw);
    return {c*v.vx - s*v.vy, s*v.vx + c*v.vy, v.w};
  }
  bool stopped() const {
    const auto v = velocity();
    return std::hypot(v.vx, v.vy) < 0.012 && std::abs(v.w) < 0.015;
  }
  const haru27_navigation::drive::Setpoints& drives() const { return drives_; }
  void advance(Velocity cmd, Velocity preview = {}) {
    const double yaw = pose().yaw;
    const double c = std::cos(yaw), s = std::sin(yaw);
    std::array<double, 4> steering{};
    for (int i = 0; i < 4; ++i) steering[i] = data->qpos[wheels_[i].angle];
    const auto setpoints = haru27_navigation::swerve(
        c * cmd.vx + s * cmd.vy, -s * cmd.vx + c * cmd.vy, cmd.w, steering);
    const auto aim = haru27_navigation::swerve(
        c * preview.vx + s * preview.vy, -s * preview.vx + c * preview.vy, preview.w, steering);
    const bool align = std::hypot(preview.vx, preview.vy) > 0.0001;
    haru27_navigation::drive::Wheels requested{}, measured{};
    for (int i = 0; i < 4; ++i) {
      const double desired = align ? aim[i].steering : setpoints[i].steering;
      data->ctrl[wheels_[i].steer] = haru27_navigation::steering_target(desired, steering[i]);
      requested[i] = setpoints[i].speed;
      measured[i] = data->qvel[wheels_[i].velocity];
    }
    drives_ = haru27_navigation::drive::setpoints(requested, measured, supply_);
    for (int i = 0; i < 4; ++i) data->ctrl[wheels_[i].drive] = drives_.velocity[i];
    mj_step(model.get(), data.get());
    encoders_->update(*data);
    for (const auto& warning : data->warning) {
      if (warning.number) throw std::runtime_error("MuJoCo numerical warning");
    }
  }

  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data{nullptr, mj_deleteData};

 private:
  struct Wheel { int angle, velocity, steer, drive; };
  haru27_navigation::drive::Supply supply_;
  PoseSource source_;
  std::optional<MujocoOdometry> encoders_;
  haru27_navigation::drive::Setpoints drives_{{}, {}, supply_.voltage};
  std::array<Wheel, 4> wheels_{};
  int pos_{}, vel_{};
};

}  // namespace haru27_sim
