#pragma once

#include "rgbd_detector.hpp"

#include <array>
#include <cmath>
#include <vector>

namespace haru27_perception {

// A close-focus RGB-D module on the translating boom, independent of the
// forward camera. Only calibrated pixels and encoder-derived priors enter here.
struct DropFrame {
  double top{};  // estimated highest red surface relative to the floor [m]
  int red{}, sectors{};
};

inline DropFrame observe_drop(const RgbdImageView& image, double cx, double cy, double rim_z) {
  // Coordinates in the hand frame. Optical axis points inward 27 degrees
  // from vertical. X follows the robot and Z is measured up from the floor.
  constexpr double c = .8910065241883679, s = .45399049973954675;
  std::array<int,12> rim{};
  std::vector<double> red;
  for (int i = 0; i < image.width*image.height; ++i) {
    const double zcam = image.depth[i]*image.depth_scale;
    if (zcam < .065 || zcam > .55) continue;
    const double up = (image.cy - i/image.width)*zcam/image.fy;
    const double x = (i%image.width - image.cx)*zcam/image.fx;
    const double y = -.096 + c*up + s*zcam, z = .504 + s*up - c*zcam;
    const double r = std::hypot(x-cx, y-cy);
    const auto* rgb = image.rgb+3*i;
    const auto lo = std::min({rgb[0],rgb[1],rgb[2]});
    const auto hi = std::max({rgb[0],rgb[1],rgb[2]});
    if (lo >= 70 && hi < 1.35*lo && std::abs(z-rim_z) < .016 &&
        r > .128 && r < .157) {
      const double az = std::atan2(y-cy,x-cx);
      ++rim[std::clamp(int((az+3.141592653589793)*6/3.141592653589793),0,11)];
    }
    // The open gripper is orange. Its green/blue ratio separates it from red.
    // Reject balls already at the bottom and anything outside the drop column.
    if (rgb[0] > 95 && rgb[0] > 1.6*std::max(rgb[1],rgb[2]) && rgb[2] > .55*rgb[1] &&
        z > .150 && z < .485 && r < .095 && x*x+y*y < .055*.055)
      red.push_back(z);
  }
  DropFrame frame{};
  for (int hits : rim) if (hits >= 4) ++frame.sectors;
  frame.red = static_cast<int>(red.size());
  if (frame.red >= 18) {
    auto top = red.begin()+static_cast<int>(.98*(red.size()-1));
    std::nth_element(red.begin(),top,red.end());
    frame.top = *top;
  }
  return frame;
}

// One observer per release. Confirm the *same* falling red object crossing
// the visible rim, rather than counting open jaws or a previously stored ball.
class DropObserver {
 public:
  bool update(const DropFrame& f, double rim_z, double time, bool jaws_open) {
    if (time <= last_) return false;
    if (time-last_ > .045 || f.sectors < 3 || f.red < 18 || !std::isfinite(f.top)) {
      above_ = false;
      below_ = 0;
    }
    const bool valid = f.sectors >= 3 && f.red >= 18 && std::isfinite(f.top);
    if (valid && f.top > rim_z+.032) above_ = true;
    if (valid && above_ && jaws_open && f.top < rim_z-.008 && f.top > .17 &&
        f.top < previous_-.004 && previous_-f.top < .080) {
      ++below_;
    } else {
      below_ = 0;
    }
    previous_ = f.top;
    last_ = time;
    return below_ >= 2;
  }
 private:
  bool above_{};
  int below_{};
  double previous_{}, last_ = -1;
};

}  // namespace haru27_perception
