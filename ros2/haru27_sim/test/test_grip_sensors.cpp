#include "../src/grip_sensors.hpp"

#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>

namespace {
using namespace haru27_sim;

void check(bool value, const char* what) {
  if (!value) throw std::runtime_error(what);
}

void test_detector() {
  GripDetector grip;
  GripSample s{11., 0., 0., 0., .033, .033};
  auto feed = [&](int count) {
    while (count-- > 0) grip.update(s, .002);
  };
  feed(10);
  check(grip.touching() && !grip.clamped(), "one-sided contact");
  s.right_n = 11.;
  s.left_mps = .02;
  feed(10);
  check(!grip.clamped(), "moving jaw");
  s.left_mps = 0.;
  feed(5);
  check(!grip.clamped(), "early confirmation");
  feed(1);
  check(grip.clamped() && !grip.grounded(), "initial clamp");
  s.load_n = 7.4;
  feed(10);
  check(!grip.airborne(), "load without lift");
  s.lift_m = .016;
  s.load_n = 0.;
  feed(10);
  check(!grip.airborne(), "empty lift");
  s.load_n = 7.4;
  feed(3);
  check(grip.airborne(), "supported lift");
  s.load_n = -12.;
  feed(8);
  check(!grip.grounded(), "downward acceleration at height");
  s.lift_m = .001;
  feed(3);
  check(!grip.grounded(), "single landing transient");
  feed(1);
  check(grip.grounded() && !grip.airborne(), "load transferred");
  s = {};
  s.peak_n = 2.;
  feed(8);
  check(!grip.released(), "obstruction while opening");
  s.peak_n = 0.;
  feed(4);
  check(grip.released() && grip.grounded(), "released after landing");
  grip.begin_grasp();
  check(!grip.grounded(), "previous landing leaked into a new grasp");
  s = {10., 10., 0., 0., .033, .033};
  feed(6);
  s.lift_m = .020;
  s.load_n = 7.4;
  feed(3);
  s.left_n = s.right_n = s.load_n = 0.;
  feed(6);
  check(!grip.airborne() && !grip.grounded(), "lost payload counted as placed");
  s.left_n = std::numeric_limits<double>::quiet_NaN();
  feed(1);
  check(!grip.touching() && !grip.released(), "invalid sensor sample");
}

void test_fixture(const mjModel& model, bool empty) {
  std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(&model), mj_deleteData);
  check(bool(d), "mj_makeData");
  auto id = [&](mjtObj type, const char* name) {
    const int index = mj_name2id(&model, type, name);
    check(index >= 0, name);
    return index;
  };
  auto control = [&](const char* name, double value) {
    d->ctrl[id(mjOBJ_ACTUATOR, name)] = value;
  };
  // Start at the nominal stop, or stop short of the fixture for the empty
  // trial. No object poses or contact partners are read, set or tracked.
  const int base = model.jnt_qposadr[id(mjOBJ_JOINT, "base_free")];
  d->qpos[base] = empty ? -1.1 : -.53;
  d->qpos[base + 1] = -1.;
  d->qpos[model.jnt_qposadr[id(mjOBJ_JOINT, "gripper_reach")]] = .3;
  control("gripper_reach_cmd", .3);
  mj_forward(&model, d.get());
  GripSensors grip(model);
  GripSensors same(model, 27), other(model, 28), ideal(model, 27, 0.);
  bool independent = false;
  auto advance = [&](int steps) {
    for (int i = 0; i < steps; ++i) {
      mj_step(&model, d.get());
      grip.update(*d);
      if (d->time < .05) {
        same.update(*d);
        other.update(*d);
        ideal.update(*d);
        const auto& s = grip.sample();
        check(s.left_n == same.sample().left_n && s.load_n == same.sample().load_n,
              "non-repeatable sensor noise");
        independent |= s.left_n != other.sample().left_n;
        check(std::abs(100*s.left_n - std::round(100*s.left_n)) < 1e-9, "force quantization");
        check(ideal.sample().peak_n == 0., "ideal open jaw reading");
      }
      if (empty) check(!grip.clamped() && !grip.airborne() && !grip.grounded(), "empty grasp");
    }
  };
  advance(100);
  check(independent, "ignored noise seed");
  check(grip.released(), "open at start");
  grip.begin_grasp();
  control("gripper_left_cmd", 1.);
  control("gripper_right_cmd", 1.);
  advance(220);
  check(empty || grip.clamped(), "bilateral clamp");
  control("gripper_lift_cmd", .035);
  advance(220);
  const auto& s = grip.sample();
  std::cout << "empty=" << empty << " left_N=" << s.left_n << " right_N=" << s.right_n
            << " load_N=" << s.load_n << " lift_m=" << s.lift_m << '\n';
  check(s.lift_m > .030, "lift stroke");
  if (empty) check(std::abs(s.load_n) < .5, "tare");
  else check(grip.airborne() && std::abs(s.load_n - .750 * 9.81) < 1., "lifted weight");
  control("gripper_lift_cmd", 0.);
  advance(135);
  check(empty || grip.grounded(), "landing");
  control("gripper_left_cmd", 0.);
  control("gripper_right_cmd", 0.);
  advance(200);
  check(grip.released() && !grip.touching(), "release");
}
}  // namespace

int main(int argc, char** argv) {
  try {
    check(argc == 2, "expected a match scene XML");
    test_detector();
    char error[1024]{};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
        mj_loadXML(argv[1], nullptr, error, sizeof(error)), mj_deleteModel);
    check(bool(model), error);
    test_fixture(*model, true);
    test_fixture(*model, false);
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
  return 0;
}
