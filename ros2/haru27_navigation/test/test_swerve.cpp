#include <haru27_navigation/drive.hpp>
#include <haru27_navigation/swerve.hpp>

#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {

using haru27_navigation::swerve;
namespace drive = haru27_navigation::drive;
using Angles = std::array<double, 4>;
constexpr double kPi = 3.14159265358979323846;

void check(double actual, double expected, const char* label, double tolerance = 1e-10) {
  if (!std::isfinite(actual) || std::abs(actual - expected) > tolerance) {
    std::cerr << label << " expected " << expected << ", got " << actual << '\n';
    throw std::runtime_error("swerve check failed");
  }
}

void test_stop_and_reverse() {
  const Angles measured{0.3, -1.2, -13.5, 22.2};
  const auto stopped = swerve(0.0, 0.0, 0.0, measured);
  for (std::size_t i = 0; i < stopped.size(); ++i) {
    check(stopped[i].steering, measured[i], "hold steering at rest");
    check(stopped[i].speed, 0.0, "zero speed at rest");
  }
  // A nonzero body twist can still leave one module at the pivot.
  const auto pivot = swerve(0.21, -0.21, 1.0, measured);
  check(pivot[0].steering, measured[0], "pivot steering");
  check(pivot[0].speed, 0.0, "pivot speed");
  for (const auto& command : swerve(-2.0, 0.0, 0.0, {})) {
    check(command.steering, 0.0, "reverse steering");
    check(command.speed, -2.0, "reverse speed");
  }
}

void test_strafe_and_projection() {
  const double half_pi = kPi / 2.0;
  const Angles measured{0.0, half_pi, -half_pi, kPi / 6.0};
  const auto commands = swerve(0.0, 2.0, 0.0, measured);
  const Angles expected_angles{half_pi, half_pi, -half_pi, half_pi};
  const std::array<double, 4> expected_speeds{0.0, 2.0, -2.0, 1.0};
  for (std::size_t i = 0; i < commands.size(); ++i) {
    check(commands[i].steering, expected_angles[i], "strafe steering");
    check(commands[i].speed, expected_speeds[i], "projected speed");
  }
}

void test_rotation() {
  const double a = kPi / 4.0;
  const Angles aligned{-a, a, a, -a};
  const auto turning = swerve(0.0, 0.0, 2.0, aligned);
  const double speed = std::hypot(0.42, 0.42);
  for (std::size_t i = 0; i < turning.size(); ++i) {
    check(turning[i].steering, aligned[i], "rotation steering");
    check(turning[i].speed, i % 2 == 0 ? -speed : speed, "rotation speed");
  }
}

void test_saturation() {
  // At 5 rad/s each wheel gets a 1.05 m/s component along both axes.
  const double peak = std::hypot(8.05, 1.05);
  const double scale = 6.5 / peak;
  const auto lagging = swerve(7.0, 0.0, 5.0, {});
  check(lagging[0].speed, 5.95 * scale, "common scale, left");
  check(lagging[1].speed, 8.05 * scale, "common scale, right");
  const double left = std::atan2(1.05, 5.95);
  const double right = std::atan2(1.05, 8.05);
  const auto aligned = swerve(7.0, 0.0, 5.0, {left, right, -left, -right});
  check(aligned[1].speed, 6.5, "peak speed");
  check(aligned[2].speed, std::hypot(5.95, 1.05) * scale, "scaled rear left");
}

void test_drive_limits() {
  check(drive::kKt, 0.0238732414637843, "SI torque constant");
  check(22.2 / (drive::kKt * drive::kReduction) * drive::kWheelRadius,
        7.749261878854823, "nominal no-load speed");
  check(drive::velocity_target(1.0, 19.0), 20.0, "unsaturated servo");
  check(drive::velocity_target(8.0, 129.0), 130.0, "surface speed cap");
  for (const double sign : {-1.0, 1.0}) {
    const double stall = drive::velocity_target(sign * 6.5, 0);
    check(stall * drive::kServoGain, sign * 7.305211887918, "60 A wheel torque");
    const double omega = sign * 116;
    const double emf = 116 * 6 * drive::kKt;
    const double target = drive::velocity_target(sign * 6.5, omega, 20.0);
    check((target - omega) * drive::kServoGain / drive::kTorquePerAmp,
          sign * (20.0 - emf) / 0.060, "voltage-limited current");
    const double braking = drive::velocity_target(0, omega, 20.0);
    check((braking - omega) * drive::kServoGain / drive::kTorquePerAmp,
          -sign * 60.0, "braking current at speed");
    const double overspeed = drive::velocity_target(0, sign * 160, 20.0, 30.0);
    check((overspeed - sign * 160) * drive::kServoGain / drive::kTorquePerAmp,
          -sign * 30.0, "reduced current even when externally oversped");
  }
}

void test_shared_supply() {
  const drive::Wheels target{6.5, -6.5, 6.5, -6.5}, omega{116, -116, 116, -116};
  const auto full = drive::setpoints(target, omega, {25.2, 60, 0});
  check(full.voltage, 25.2, "fixed supply voltage");
  check(full.velocity[0], 130, "full battery supports requested speed");
  // All four motors at 100% duty. Solve the series resistance analytically.
  const auto loaded = drive::setpoints(target, omega);
  const double current = (22.2 - 116 * 6 * drive::kKt) / (0.060 + 4 * 0.010);
  check(loaded.voltage, 22.2 - 4 * 0.010 * current, "shared voltage sag", 0.0003);
  for (std::size_t i = 0; i < 4; ++i) {
    check(loaded.current[i], i % 2 ? -current : current, "coupled current", 0.005);
  }
  const auto stalled = drive::setpoints(target, {}, {22.2, 30.0, 0.010});
  check(stalled.current[0], 30.0, "configurable short-term limit");
  check(stalled.bus_current, 4 * 30 * 30 * 0.060 / stalled.voltage, "battery draw");
  check(stalled.voltage, 22.2 - 0.010 * 4 * 30 * 30 * 0.060 / stalled.voltage,
        "PWM battery current at stall", 0.0003);
  check(drive::setpoints({}, omega).voltage, 22.2, "braking does not charge the source");
  bool rejected = false;
  try {
    drive::Supply{22.2, 61.0, 0.01}.validate();
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  if (!rejected) throw std::runtime_error("accepted current above MJCF torque cap");
}

void test_continuous_steering() {
  const Angles measured{kPi - 0.01, -kPi - 0.01, 8 * kPi - 0.01, -6 * kPi - 0.01};
  const auto commands = swerve(-std::cos(0.02), -std::sin(0.02), 0.0, measured);
  for (std::size_t i = 0; i < commands.size(); ++i) {
    check(commands[i].steering - measured[i], 0.03, "wrap crossing");
    check(commands[i].speed, (i < 2 ? 1.0 : -1.0) * std::cos(0.03), "wrapped speed");
  }
}

}  // namespace

int main() {
  test_stop_and_reverse();
  test_strafe_and_projection();
  test_rotation();
  test_saturation();
  test_drive_limits();
  test_shared_supply();
  test_continuous_steering();
}
