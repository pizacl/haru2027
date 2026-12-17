#include "../src/virtual_imu.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using haru27_sim::ImuSample;
using haru27_sim::VirtualImu;

void check(bool ok, const std::string& message) {
  if (!ok) throw std::runtime_error(message);
}

int id(const mjModel& m, mjtObj type, const std::string& name) {
  const int index = mj_name2id(&m, type, name.c_str());
  check(index >= 0, "Missing model element " + name);
  return index;
}

void test_resampling(const mjModel& m, mjData& d) {
  VirtualImu imu(m);
  const int base = id(m, mjOBJ_JOINT, "base_free");
  auto* q = d.qpos + m.jnt_qposadr[base] + 3;
  auto* v = d.qvel + m.jnt_dofadr[base];
  std::vector<ImuSample> samples;
  const auto collect = [&](ImuSample s) { samples.push_back(s); };

  // At +90 degrees yaw, world (2, 3) and (-1, -1) become (3, -2)
  // and (-1, 1). The second IMU interval spans 0.75 and 0.50 ms.
  q[0] = q[3] = std::sqrt(0.5);
  imu.reset(d);
  d.time = 0.002;
  v[0] = 0.004;
  v[1] = 0.006;
  imu.update(d, collect);
  imu.update(d, collect);
  check(samples.size() == 1, "Repeated time must not duplicate a sample");
  d.time = 0.004;
  v[0] = 0.002;
  v[1] = 0.004;
  imu.update(d, collect);
  check(samples.size() == 3, "Expected three IMU intervals in 4 ms");
  check(std::abs(samples[0].ax - 3) < 1e-10 && std::abs(samples[0].ay + 2) < 1e-10 &&
        std::abs(samples[1].ax - 1.4) < 1e-10 && std::abs(samples[1].ay + 0.8) < 1e-10 &&
        std::abs(samples[2].ax + 1) < 1e-10 && std::abs(samples[2].ay - 1) < 1e-10,
        "Incorrect body projection or overlap weights");

  // Reset at nonzero time and velocity. The unfinished 0.25 ms must vanish.
  const mjtNum roll_axis[] = {1, 0, 0};
  mju_axisAngle2Quat(q, roll_axis, std::acos(-1.0) / 6);
  imu.reset(d);
  d.time += 0.002;
  imu.update(d, collect);
  check(samples.size() == 4 && std::abs(samples.back().time - 0.00525) < 1e-12 &&
        std::abs(samples.back().ax) < 1e-10 &&
        std::abs(samples.back().ay + 0.5 * m.opt.gravity[2]) < 1e-10,
        "Reset phase or gravity projection is incorrect");

  // Follow the floating-point physics clock over a full match. Rounding down
  // when a timestamp is just below a shared boundary would delay that sample.
  mj_resetData(&m, &d);
  imu.reset(d);
  int count = 0;
  for (int step = 1; step <= 90'000; ++step) {
    d.time += m.opt.timestep;
    imu.update(d, [&](ImuSample) { ++count; });
    check(count == step * 8 / 5, "IMU clock drift over 180 seconds");
  }
}

void test_motion(const mjModel& m, mjData& d) {
  mj_resetData(&m, &d);
  VirtualImu imu(m);
  imu.reset(d);
  const auto* q = d.qpos + m.jnt_qposadr[id(m, mjOBJ_JOINT, "base_free")] + 3;
  std::array<int, 4> steer{}, drive{};
  int i = 0;
  for (const std::string leg : {"fl", "fr", "rl", "rr"}) {
    steer[i] = id(m, mjOBJ_ACTUATOR, leg + "_steer_cmd");
    drive[i++] = id(m, mjOBJ_ACTUATOR, leg + "_drive_cmd");
  }

  int count = 0;
  double turn = 0, gyro = 0, peak_accel = 0;
  for (int step = 0; step < 500; ++step) {
    for (int j = 0; j < 4; ++j) {
      const double side = j % 2 ? 1 : -1;
      d.ctrl[steer[j]] = step < 100 ? 0 : side * (j < 2 ? 0.785 : -0.785);
      d.ctrl[drive[j]] = step < 100 ? 6 : side * 5;
    }
    mjtNum before[4], rotation[3];
    mju_copy4(before, q);
    mj_step(&m, &d);
    mju_subQuat(rotation, q, before);
    turn += rotation[2];
    imu.update(d, [&](const ImuSample& sample) {
      ++count;
      check(std::abs(sample.time - count / 800.0) < 1e-12, "Irregular IMU sample time");
      check(std::isfinite(sample.ax) && std::isfinite(sample.ay), "Invalid acceleration");
      peak_accel = std::max(peak_accel, std::hypot(sample.ax, sample.ay));
      gyro += sample.wz / 800;
    });
    check(count == (step + 1) * 8 / 5, "Wrong number of samples at physics boundary");
  }
  check(peak_accel > 0.5 && turn > 0.1, "Robot did not accelerate and turn");
  check(std::abs(gyro - turn) < 1e-9, "Gyro integration lost part of the body rotation");
}
}  // namespace

int main(int argc, char** argv) {
  try {
    check(argc == 2, "Usage: test_virtual_imu SCENE.xml");
    char error[1024]{};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m(
        mj_loadXML(argv[1], nullptr, error, sizeof(error)), mj_deleteModel);
    check(m != nullptr, error);
    std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(m.get()), mj_deleteData);
    check(d != nullptr, "mj_makeData failed");
    test_resampling(*m, *d);
    test_motion(*m, *d);
    std::cout << "Virtual IMU tests passed\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
