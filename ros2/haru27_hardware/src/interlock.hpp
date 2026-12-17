#pragma once

#include "mcu.hpp"

namespace haru27_hardware {

using Packet = std::array<std::uint8_t, 4>;
enum Mode : unsigned { Hold, Manual, Auto, Reset };

inline Packet packet(std::uint32_t value) {
  Packet p{};
  for (auto& byte : p) {
    byte = value & 255;
    value >>= 8;
  }
  return p;
}

inline bool fresh(Time now, Time stamp, unsigned ms) {
  return stamp != Time{} && now >= stamp && now - stamp < std::chrono::milliseconds(ms);
}

// No ROS/sim clock dependency. A stale source must revoke permission even if
// a fresh packet arrives in the first iteration after a scheduling gap.
class Interlock {
 public:
  bool enabled() const { return enabled_; }
  unsigned mode() const { return mode_; }
  bool mcu_ready(Time now) const { return fresh(now, feedback_, 50); }

  void disable() {
    enabled_ = false;
    radio_ = {};
    mode_ = Hold;
    clear();
  }

  bool enable(Time now) {
    if (mode_ != Hold || !healthy(now)) return false;
    enabled_ = true;
    return true;
  }

  void check(Time now) {
    if (!enabled_) return;
    if (!healthy(now) ||
        (mode_ == Auto && (!fresh(now, velocity_ == Time{} ? entered_ : velocity_, 100) ||
                           (axes_ != Time{} && !fresh(now, axes_, 100)) ||
                           (valves_ != Time{} && !fresh(now, valves_, 100))))) disable();
  }

  void feedback(bool ready, Time now) {
    if (!ready) disable();
    feedback_ = ready ? now : Time{};
  }

  void invalidate_pose() {
    odom_ = {};
    disable();
  }

  void pose(double x, double y, double yaw, Time now) {
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) {
      invalidate_pose();
      return;
    }
    auto coord = [](double v) {
      return static_cast<unsigned>(std::lround(std::clamp(v*250 + 1024, 0., 2047.)));
    };
    const unsigned a = std::lround(std::remainder(yaw, 2*kPi) * 64 / kPi) & 127;
    position_ = (coord(x) << 3) | (coord(y) << 14) | (a << 25);
    odom_ = now;
  }

  void radio(const Packet& p, Time now) {
    const unsigned mode = p[0] & 3, seq = p[0] >> 3;
    const bool deadman = p[0] & 4;
    if ((mode != Manual && deadman) || (!deadman && (p[1] || p[2] || p[3])) ||
        p[1] == 128 || p[2] == 128 || p[3] == 128 || mode == Reset) {
      disable();
      return;
    }
    const auto delta = (seq - sequence_) & 31;
    if (mode != Hold && (!enabled_ || !fresh(now, radio_, 250))) {
      disable();
      return;
    }
    if (fresh(now, radio_, 250) && (delta == 0 || delta >= 16)) {
      if (mode == Hold || (mode == Manual && !deadman)) disable();
      return;
    }
    sequence_ = seq;
    radio_ = now;
    if (mode_ != mode) {
      clear();
      mode_ = mode;
      entered_ = now;
    }
    if (mode == Manual) {
      const auto axis = [](int x) { return (x >= 128 ? x - 256 : x) / 127.; };
      const double x = axis(p[1]), y = axis(p[2]);
      const double scale = 1.5 / std::max(1., std::hypot(x, y));
      intent_ = {};
      intent_.motors = deadman;
      intent_.vx = x * scale;
      intent_.vy = y * scale;
      intent_.w = axis(p[3]) * 2.;
    }
  }

  void velocity(double x, double y, double w, Time now) {
    if (mode_ != Auto) return;
    if (!std::isfinite(std::hypot(x, y)) || !std::isfinite(w) ||
        std::hypot(x, y) > haru27_navigation::drive::kMaxSpeed || std::abs(w) > 10) {
      disable();
      return;
    }
    velocity_ = now;
    intent_.motors = true;
    intent_.vx = x;
    intent_.vy = y;
    intent_.w = w;
  }

  void axes(const Axes& positions, Time now) {
    if (mode_ != Auto || now < entered_) return;
    if (!in_range(positions)) {
      disable();
      return;
    }
    intent_.axes = positions;
    intent_.axes_enabled = true;
    axes_ = now;
  }

  void valves(unsigned mask, Time now) {
    if (mode_ != Auto) return;
    if (mask > 15) {
      disable();
      return;
    }
    intent_.valves = mask;
    intent_.valves_enabled = true;
    valves_ = now;
  }

  void status(std::uint32_t word, Time now) {
    if (mode_ != Auto) return;
    // Stages 23..26 are wait, withdrawal, reroute and possession.
    if ((word & 7) != 7 || ((word >> 3) & 31) > 26 ||
        ((word >> 8) & 7) > 4 || ((word >> 11) & 7) > 4) {
      status_ = {};
      return;
    }
    status_word_ = word;
    status_ = now;
  }

  Output command(Time now) {
    check(now);
    return enabled_ && intent_.motors ? intent_ : Output{};
  }

  Packet telemetry(bool status_slot, Time now) const {
    if (!status_slot) return packet(position_ | (healthy(now) ? mode_ : 5u));
    if (mode_ == Auto && fresh(now, status_, 250)) return packet(status_word_);
    // No scoring source or stale data. Never infer a win from gripper state.
    const unsigned stage = mode_ == Manual ? 1 : mode_ == Hold ? 0 : 31;
    return packet(7u | (stage << 3));
  }

 private:
  void clear() {
    intent_ = {};
    entered_ = velocity_ = axes_ = valves_ = status_ = {};
  }

  bool healthy(Time now) const {
    return fresh(now, radio_, 250) && mcu_ready(now) && fresh(now, odom_, 100);
  }

  bool enabled_{};
  unsigned mode_{}, sequence_{};
  Time radio_{}, feedback_{}, odom_{}, entered_{}, velocity_{}, axes_{}, valves_{}, status_{};
  Output intent_{};
  std::uint32_t position_{}, status_word_{};
};

}  // namespace haru27_hardware
