#pragma once

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace haru27_sim {

// Mean specific force [m/s^2] and angular rate [rad/s] over the 1.25 ms
// interval ending at time [s]. The sensor axes coincide with base_link.
struct ImuSample {
  double time, ax, ay, wz;
};

// Resample 500 Hz MuJoCo dynamics onto an 800 Hz IMU clock. Splitting the
// physics increments preserves their integrals without adding bandwidth.
class VirtualImu {
 public:
  explicit VirtualImu(const mjModel& m) {
    const int base = mj_name2id(&m, mjOBJ_BODY, "base_link");
    const int joint = mj_name2id(&m, mjOBJ_JOINT, "base_free");
    if (base < 0 || joint < 0 || m.jnt_bodyid[joint] != base ||
        m.jnt_type[joint] != mjJNT_FREE) {
      throw std::invalid_argument("IMU requires base_link with free joint base_free");
    }
    orientation_ = m.jnt_qposadr[joint] + 3;
    velocity_ = m.jnt_dofadr[joint];
    if (!(m.opt.disableflags & mjDSBL_GRAVITY)) mju_copy3(gravity_, m.opt.gravity);
  }

  void reset(const mjData& d) {
    last_ns_ = timestamp(d);
    next_ns_ = last_ns_ + period_ns;
    mju_copy3(previous_velocity_, d.qvel + velocity_);
    pending_ = {};
  }

  template <typename Emit>
  void update(const mjData& d, Emit emit) {
    const auto now = timestamp(d);
    if (next_ns_ == 0 || now < last_ns_) {
      reset(d);
      return;
    }
    if (now == last_ns_) return;

    // Right after mj_step the free joint is current. Cached body kinematics
    // can still belong to the start of the step. The free joint gives the
    // origin's linear velocity in world axes and angular rate in body axes.
    const auto* v = d.qvel + velocity_;
    const auto* omega = v + 3;
    mjtNum force[3];
    mju_sub3(force, v, previous_velocity_);
    mju_scl3(force, force, 1e9 / (now - last_ns_));
    mju_subFrom3(force, gravity_);

    // implicitfast advances attitude with the post-step angular rate. Rotate
    // world specific force at the midpoint of each overlapping interval.
    for (auto begin = last_ns_; begin < now;) {
      const auto end = std::min(now, next_ns_);
      const double dt_mid = ((begin - now) + 0.5 * (end - begin)) * 1e-9;
      mjtNum q[4], inverse[4], local[3];
      mju_copy4(q, d.qpos + orientation_);
      mju_quatIntegrate(q, omega, dt_mid);
      mju_negQuat(inverse, q);
      mju_rotVecQuat(local, force, inverse);
      const double weight = static_cast<double>(end - begin) / period_ns;
      pending_.ax += weight * local[0];
      pending_.ay += weight * local[1];
      pending_.wz += weight * omega[2];
      begin = end;
      if (end == next_ns_) {
        pending_.time = next_ns_ * 1e-9;
        emit(pending_);
        pending_ = {};
        next_ns_ += period_ns;
      }
    }
    mju_copy3(previous_velocity_, v);
    last_ns_ = now;
  }

 private:
  static constexpr std::int64_t period_ns = 1'250'000;
  static std::int64_t timestamp(const mjData& d) { return std::llround(d.time * 1e9); }
  int orientation_, velocity_;
  std::int64_t last_ns_{}, next_ns_{};
  mjtNum gravity_[3]{}, previous_velocity_[3]{};
  ImuSample pending_{};
};

}  // namespace haru27_sim
