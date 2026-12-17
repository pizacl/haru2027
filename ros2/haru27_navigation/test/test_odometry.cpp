#include <haru27_navigation/odometry.hpp>

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {

using haru27_navigation::SwerveOdometry;
using haru27_navigation::Velocity;
using Angles = SwerveOdometry::Angles;
constexpr double kPi = 3.14159265358979323846;

void check(double actual, double expected, const char* label) {
  if (!std::isfinite(actual) || std::abs(actual - expected) > 1e-10) {
    std::cerr << label << ": expected " << expected << ", got " << actual << '\n';
    throw std::runtime_error("odometry check failed");
  }
}

void check_twist(const SwerveOdometry& odom, Velocity expected) {
  const auto v = odom.body_velocity();
  check(v.vx, expected.vx, "body vx");
  check(v.vy, expected.vy, "body vy");
  check(v.w, expected.w, "body yaw rate");
}

void test_offsets_and_reset() {
  SwerveOdometry odom;
  const Angles steering{0, kPi, -kPi, 2 * kPi};
  const Angles start{-30, 20, 40, 5}, end{-10, 0, 20, 25};
  odom.reset({1, 2, kPi / 2}, steering, start);
  odom.update(0, steering, end);  // A duplicate time must not consume counts.
  odom.update(0.5, steering, end);
  check_twist(odom, {2, 0, 0});
  check(odom.pose().x, 1, "map x");
  check(odom.pose().y, 3, "map y");
  odom.update(0.25, steering, start);
  check_twist(odom, {-4, 0, 0});
  check(odom.pose().y, 2, "reverse travel");
  odom.reset({-3.112, 0, 0}, {}, end);
  check_twist(odom, {});
  check(odom.residual_mps(), 0, "reset residual");
  odom.update(0.01, steering, end);
  check(odom.pose().x, -3.112, "steering alone does not translate");
}

void test_midpoint_and_wrap() {
  SwerveOdometry odom;
  Angles before{}, after{};
  before.fill(kPi - 0.03);
  after.fill(-kPi + 0.03);
  odom.reset({}, before, {});
  odom.update(0.1, after, {2, 2, 2, 2});
  check_twist(odom, {-1, 0, 0});
  before.fill(4 * kPi + kPi / 2 - 0.2);
  after.fill(4 * kPi + kPi / 2 + 0.2);
  odom.reset({}, before, {});
  odom.update(0.1, after, {2, 2, 2, 2});
  check_twist(odom, {0, 1, 0});
}

// Generate ideal, signed wheel travel independently of the command code.
void encode(Velocity v, double dt, Angles& steering, Angles& drive) {
  for (int i = 0; i < 4; ++i) {
    const double u = v.vx - v.w * (i % 2 ? -0.21 : 0.21);
    const double w = v.vy + v.w * (i < 2 ? 0.21 : -0.21);
    steering[i] = std::atan2(w, u);
    drive[i] = dt * std::hypot(u, w) / 0.05;
  }
}

void test_se2() {
  SwerveOdometry odom;
  Angles steering{}, drive{};
  encode({0, 0, -2}, 0.5, steering, drive);
  odom.reset({1, -2, 0}, steering, {});
  odom.update(0.5, steering, drive);
  check_twist(odom, {0, 0, -2});
  check(odom.pose().x, 1, "pure yaw x");
  check(odom.pose().y, -2, "pure yaw y");
  check(odom.pose().yaw, -1, "pure yaw");
  const Velocity arc{1.2, -0.3, kPi / 2};
  encode(arc, 1, steering, drive);
  odom.reset({}, steering, {});
  odom.update(1, steering, drive);
  check_twist(odom, arc);
  check(odom.pose().x, (arc.vx - arc.vy) / arc.w, "quarter-circle x");
  check(odom.pose().y, (arc.vx + arc.vy) / arc.w, "quarter-circle y");
  check(odom.pose().yaw, kPi / 2, "quarter-circle yaw");
  check(odom.residual_mps(), 0, "ideal wheels");
}

void test_least_squares_and_slip() {
  SwerveOdometry odom;
  odom.reset({}, {}, {});
  odom.update(0.05, {}, {1.02, 1, 1, 1});
  check_twist(odom, {1.005, 0, -0.02 / (8 * 0.21)});
  check(odom.residual_mps(), 0.02 * std::sqrt(5.0 / 32), "four-wheel RMS");

  const Velocity arc{0.7, 0.5, -1.1};
  for (int faulty = 0; faulty < 4; ++faulty) {
    Angles steering{}, drive{};
    encode(arc, 0.05, steering, drive);
    odom.reset({}, steering, {});
    drive[faulty] += 0.8;
    odom.update(0.05, steering, drive);
    check_twist(odom, arc);
    check(odom.residual_mps(), 0.4, "slipping wheel remains visible");
  }
}

void test_dropout() {
  SwerveOdometry odom;
  odom.update(0.05, {}, {4, 4, 4, 4});  // first sample establishes a baseline
  odom.update(0.05, {}, {5, 5, std::numeric_limits<double>::quiet_NaN(), 5});
  check_twist(odom, {1, 0, 0});
  odom.update(0.05, {}, {6, 6, 6, 6});
  check_twist(odom, {1, 0, 0});
  check(odom.pose().x, 0.1, "dropout recovery");
}

}  // namespace

int main() {
  test_offsets_and_reset();
  test_midpoint_and_wrap();
  test_se2();
  test_least_squares_and_slip();
  test_dropout();
}
