#pragma once

#include <haru27_navigation/swerve.hpp>
#include <linux/can.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>

namespace haru27_hardware {

using Clock = std::chrono::steady_clock;
using Time = Clock::time_point;
using Axes = std::array<double, 4>;
constexpr Axes kLower{0., -.160, 0., 0.};
constexpr Axes kUpper{.340, .243, .300, .035};
constexpr double kPi = 3.14159265358979323846;

inline bool in_range(const Axes& axes) {
  for (unsigned i = 0; i < 4; ++i)
    if (!(axes[i] >= kLower[i] && axes[i] <= kUpper[i])) return false;
  return true;
}

struct Feedback {
  Axes steering{}, drive{}, axes{}, jaws{};
  std::uint8_t valves{}, fault{};
  std::uint16_t millivolts{}, kpa{};
  bool ready{};
};

struct Output {
  bool motors{}, axes_enabled{}, valves_enabled{};
  double vx{}, vy{}, w{};
  Axes axes{};
  std::uint8_t valves{};
};

inline std::uint16_t u16(const std::uint8_t* p) {
  return p[0] | (p[1] << 8);
}

inline int i16(const std::uint8_t* p) {
  return static_cast<int>(u16(p)) - ((p[1] & 128) ? 65536 : 0);
}

inline void put16(std::uint8_t* p, int v) {
  const auto bits = static_cast<std::uint16_t>(v);
  p[0] = bits & 255;
  p[1] = bits >> 8;
}

// All seven frames belong to one MCU sampling instant. Never mix epochs
// when a wheel frame is lost, duplicated, delayed or delivered out of order.
class FeedbackBatch {
 public:
  explicit FeedbackBatch(canid_t base) : base_(base + 16) {}

  std::optional<Feedback> receive(const can_frame& frame, Time now) {
    const unsigned index = frame.can_id - base_;
    if (index >= 7 || frame.can_dlc != 8) return {};
    const auto* p = frame.data;
    const auto seq = p[0];
    if (!seen_ || seq != seq_) {
      const unsigned delta = (seq - seq_) & 255;
      if (seen_ && delta >= 128 && now - first_ < std::chrono::milliseconds(50)) return {};
      seen_ = true;
      seq_ = seq;
      mask_ = 0;
      first_ = now;
      next_ = Feedback{};
      next_.ready = true;
    }
    if (now - first_ >= std::chrono::milliseconds(20) || (mask_ & (1u << index))) return {};
    mask_ |= 1u << index;
    next_.ready &= p[1] == 1;
    if (index < 4) {
      next_.steering[index] = i16(p + 2) / 10000.;
      next_.drive[index] = (65536. * i16(p + 6) + u16(p + 4)) / 1000.;
      next_.ready &= std::abs(i16(p + 2)) <= 31416;
    } else if (index < 6) {
      const unsigned k = (index - 4) * 2;
      for (unsigned j = 0; j < 2; ++j) {
        next_.axes[k+j] = i16(p + 2 + 2*j) / 10000.;
        next_.jaws[k+j] = p[6+j] / 5000.;
      }
    } else {
      next_.valves = p[2];
      next_.fault = p[3];
      next_.millivolts = u16(p + 4);
      next_.kpa = u16(p + 6);
      next_.ready &= p[2] <= 15 && p[3] == 0;
    }
    if (mask_ != 127) return {};
    next_.ready &= in_range(next_.axes);
    return next_;
  }

 private:
  canid_t base_;
  Feedback next_{};
  Time first_{};
  unsigned mask_{};
  std::uint8_t seq_{};
  bool seen_{};
};

// Stage targets first. Only the final frame can enable the outputs.
// A stop needs just that frame, even if a previous batch was incomplete.
template<class Write>
void transmit(Write write, canid_t base, std::uint8_t seq, const Output& out,
              const Axes& steering, unsigned current_ca) {
  auto frame = [&](unsigned index) {
    can_frame f{};
    f.can_id = base + index;
    f.can_dlc = 8;
    f.data[0] = seq;
    return f;
  };
  if (out.motors) {
    const auto commands = haru27_navigation::swerve(out.vx, out.vy, out.w, steering);
    for (unsigned i = 0; i < commands.size(); ++i) {
      auto f = frame(i);
      const auto target = haru27_navigation::steering_target(commands[i].steering, steering[i]);
      put16(f.data + 2, std::lround(std::remainder(target, 2*kPi) * 10000));
      put16(f.data + 4, std::lround(commands[i].speed * 1000));
      put16(f.data + 6, current_ca);
      write(f);
    }
    if (out.axes_enabled) {
      for (unsigned i = 0; i < 2; ++i) {
        auto f = frame(4+i);
        put16(f.data + 2, std::lround(out.axes[2*i] * 10000));
        put16(f.data + 4, std::lround(out.axes[2*i+1] * 10000));
        write(f);
      }
    }
  }
  auto commit = frame(6);
  if (out.motors) {
    commit.data[1] = 1 | (out.axes_enabled << 1) | (out.valves_enabled << 2);
    if (out.valves_enabled) commit.data[2] = out.valves;
  }
  write(commit);
}

}  // namespace haru27_hardware
