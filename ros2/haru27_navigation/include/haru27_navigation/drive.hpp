#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace haru27_navigation::drive {

// C5055 equivalent-DC approximation. Only the 400 rpm/V rating is specified.
// ESC, battery and motor parameters below are simulation assumptions.
inline constexpr double kMotorKv = 400.0;  // rpm/V
inline constexpr double kKt = 60.0 / (2.0 * 3.14159265358979323846 * kMotorKv);
inline constexpr double kReduction = 6.0;
inline constexpr double kEfficiency = 0.85;
inline constexpr double kWheelRadius = 0.05;    // m
inline constexpr double kMaxSpeed = 6.5;        // commanded surface speed [m/s]
inline constexpr double kMaxCurrent = 60.0;     // A per motor, short-duration cap
inline constexpr double kResistance = 0.060;    // ohm, motor and ESC
inline constexpr double kServoGain = 0.5;       // N m / (rad/s), matches robot.xml
inline constexpr double kTorquePerAmp = kKt * kReduction * kEfficiency;

struct Supply {
  double voltage = 22.2;       // V before shared battery and cable losses
  double current_limit = kMaxCurrent;
  double resistance = 0.010;   // ohm, common to all four drives

  void validate() const {
    if (!std::isfinite(voltage) || !std::isfinite(current_limit) || !std::isfinite(resistance) ||
        voltage <= 0 || current_limit <= 0 || current_limit > kMaxCurrent || resistance < 0 ||
        voltage <= 4 * current_limit * resistance) {
      throw std::invalid_argument("Invalid drive supply, current limit or source resistance");
    }
  }
};

// Translate the admissible signed current interval into a velocity-servo
// target. A reversing motor may brake harder than it can accelerate.
inline double velocity_target(double target_mps, double measured_rad_s,
                              double bus_voltage = 22.2, double current_limit = kMaxCurrent) {
  const double emf = kKt * kReduction * measured_rad_s;
  const auto bound = [&](double voltage) {
    const double current = std::clamp((voltage - emf) / kResistance, -current_limit, current_limit);
    return measured_rad_s + current * kTorquePerAmp / kServoGain;
  };
  const double desired = std::clamp(target_mps, -kMaxSpeed, kMaxSpeed) / kWheelRadius;
  return std::clamp(desired, bound(-bus_voltage), bound(bus_voltage));
}

using Wheels = std::array<double, 4>;
struct Setpoints {
  Wheels velocity{};  // MuJoCo velocity servo targets [rad/s]
  Wheels current{};   // signed equivalent motor currents [A]
  double voltage{};   // shared DC bus [V]
  double bus_current{};  // total draw of all four drives at the DC bus [A]
};

// Supply is validated once when the simulator starts. Solve V = Voc - R*Ibus
// at every physics step. PWM input current follows positive terminal power,
// so 60 A motor current at low duty does not imply 60 A at the battery.
inline Setpoints setpoints(const Wheels& requested_mps, const Wheels& measured_rad_s,
                           const Supply& supply = {}) {
  Setpoints out;
  auto evaluate = [&](double voltage) {
    out.voltage = voltage;
    double bus_current = 0;
    for (std::size_t i = 0; i < out.velocity.size(); ++i) {
      const double omega = measured_rad_s[i];
      out.velocity[i] = velocity_target(requested_mps[i], omega, voltage, supply.current_limit);
      const double current = (out.velocity[i] - omega) * kServoGain / kTorquePerAmp;
      out.current[i] = current;
      const double terminal = kKt * kReduction * omega + kResistance * current;
      bus_current += std::max(0.0, terminal * current / voltage);  // no regeneration credit
    }
    out.bus_current = bus_current;
    return bus_current;
  };
  double hi = supply.voltage;
  if (evaluate(hi) == 0 || supply.resistance == 0) return out;
  double lo = hi - 4 * supply.current_limit * supply.resistance;
  for (int i = 0; i < 12; ++i) {
    const double mid = (lo + hi) / 2;
    if (mid + supply.resistance * evaluate(mid) > supply.voltage) hi = mid;
    else lo = mid;
  }
  evaluate((lo + hi) / 2);
  return out;
}

}  // namespace haru27_navigation::drive
