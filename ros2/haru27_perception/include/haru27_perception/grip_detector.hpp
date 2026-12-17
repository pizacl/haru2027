#pragma once

#include <algorithm>
#include <cmath>

namespace haru27_perception {

// Forces in the jaws' local frames after taring. Positive left/right means
// compression, positive load is the weight supported by both jaws together.
struct GripSample {
  double left_n{}, right_n{}, load_n{};
  double lift_m{}, left_m{}, right_m{};
  double left_mps{}, right_mps{};
  double peak_n{};  // largest resultant, including contacts along the approach
};

class GripDetector {
 public:
  const GripSample& sample() const { return sample_; }
  bool touching() const { return touching_; }
  bool clamped() const { return clamp_s_ >= .012; }
  bool airborne() const { return airborne_; }
  bool grounded() const { return grounded_; }
  bool released() const { return open_s_ >= .008; }

  // Start the confirmation window after the approach, even if the free
  // stroke was taken up while braking. A missed grasp cannot certify landing.
  void begin_grasp() {
    acquired_ = airborne_ = grounded_ = false;
    clamp_s_ = support_s_ = unload_s_ = open_s_ = lost_s_ = 0.;
  }

  void update(const GripSample& s, double dt) {
    if (!(dt > 0 && dt <= .010) ||
        !std::isfinite(s.left_n + s.right_n + s.load_n + s.lift_m + s.left_m +
                       s.right_m + s.left_mps + s.right_mps + s.peak_n)) {
      *this = GripDetector{};
      return;
    }
    sample_ = s;
    const auto dwell = [dt](double& timer, bool present) {
      timer = present ? std::min(.1, timer + dt) : 0.;
    };
    touching_ = std::max({std::abs(s.left_n), std::abs(s.right_n),
                          std::abs(s.load_n), s.peak_n}) > .5;
    const double widest = std::max(s.left_m, s.right_m);
    const bool bilateral = std::min(s.left_n, s.right_n) >= 1.5 &&
                           std::min(s.left_m, s.right_m) >= .029 && widest <= .048;
    dwell(open_s_, !touching_ && widest < .025);
    dwell(clamp_s_, bilateral && std::max(std::abs(s.left_mps), std::abs(s.right_mps)) <= .012);
    if (clamped() && s.lift_m < .002 && !grounded_) acquired_ = true;

    // A short interruption can occur when the rim slips onto the lips.
    // Sustained loss at height is not a successful placement.
    dwell(lost_s_, !bilateral);
    if (lost_s_ >= .012 || released()) acquired_ = airborne_ = false;

    // A 750 g basket transfers about 7.4 N at rest. Bottom contact during
    // closing or changing acceleration alone must not count as a lift.
    dwell(support_s_, acquired_ && bilateral && s.lift_m > .004 && s.load_n > 3.5);
    if (support_s_ >= .006) airborne_ = true;
    // Near the bottom the floor takes the weight and may push back on the
    // descending jaws. Retain the completed landing through jaw opening.
    dwell(unload_s_, airborne_ && bilateral && s.lift_m < .002 && s.load_n < 3.5);
    if (unload_s_ >= .008) {
      airborne_ = acquired_ = false;
      grounded_ = true;
    }
  }

 private:
  GripSample sample_{};
  bool touching_{}, acquired_{}, airborne_{}, grounded_{};
  double clamp_s_{}, support_s_{}, unload_s_{}, open_s_{}, lost_s_{};
};

}  // namespace haru27_perception
