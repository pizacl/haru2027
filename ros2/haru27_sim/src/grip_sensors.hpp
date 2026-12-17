#pragma once

#include <haru27_perception/grip_detector.hpp>

#include <mujoco/mujoco.h>

#include <random>
#include <stdexcept>
#include <string>

namespace haru27_sim {
using haru27_perception::GripDetector;
using haru27_perception::GripSample;

// Virtual three-axis load cells on the two complete gripper jaws. The
// external resultant includes the pad and both lips, regardless of what
// touches them. Sensor readings never depend on a contact partner's ID.
class GripSensors : public GripDetector {
 public:
  explicit GripSensors(const mjModel& model, unsigned seed = 27, double noise = 1.)
      : model_(model),
        left_(jaw("gripper_left")), right_(jaw("gripper_right")),
        lift_(model.jnt_qposadr[id(mjOBJ_JOINT, "gripper_lift")]),
        rng_(seed ^ 0x47524950u), noise_(noise) {
    if (!std::isfinite(noise) || noise < 0.) throw std::invalid_argument("Invalid grip noise");
  }

  // Call once after mj_step. Post-constraint RNE fills derived wrench data;
  // it does not advance time or change positions, velocities or actuators.
  void update(mjData& data) {
    const double dt = model_.opt.timestep;
    if (data.time == last_) return;
    if (std::abs((data.time - last_) - dt) > .5 * dt) begin_grasp();
    last_ = data.time;
    mj_rnePostConstraint(&model_, &data);
    mjtNum left[3], right[3];
    auto force = [&](const Jaw& sensor, mjtNum* result) {
      mju_mulMatTVec3(result, data.xmat + 9*sensor.body, data.cfrc_ext + 6*sensor.body + 3);
      // Independent readout noise per axis before combining the two cells.
      // Assumed at nominal scale: 0.03 N RMS and 0.01 N resolution.
      if (noise_ > 0.) {
        for (int i = 0; i < 3; ++i)
          result[i] = std::round((result[i] + noise_ * noise_n_(rng_)) * 100.) / 100.;
      }
    };
    force(left_, left);
    force(right_, right);
    GripDetector::update({left[1], -right[1], -left[2] - right[2],
                          data.qpos[lift_], data.qpos[left_.pos], data.qpos[right_.pos],
                          data.qvel[left_.vel], data.qvel[right_.vel],
                          std::max(mju_norm3(left), mju_norm3(right))}, dt);
  }

 private:
  struct Jaw { int body, pos, vel; };
  int id(mjtObj type, const std::string& name) const {
    const int result = mj_name2id(&model_, type, name.c_str());
    if (result < 0) throw std::invalid_argument("Missing grip sensor attachment " + name);
    return result;
  }
  Jaw jaw(const std::string& name) const {
    const int joint = id(mjOBJ_JOINT, name);
    return {id(mjOBJ_BODY, name + "_jaw"), model_.jnt_qposadr[joint], model_.jnt_dofadr[joint]};
  }

  const mjModel& model_;
  Jaw left_, right_;
  int lift_;
  std::mt19937 rng_;
  std::normal_distribution<double> noise_n_{0., .03};
  double noise_;
  double last_{-1.};
};

}  // namespace haru27_sim
