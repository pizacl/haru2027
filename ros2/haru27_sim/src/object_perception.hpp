#pragma once

#include <haru27_perception/rgbd_detector.hpp>
#include <mujoco/mujoco.h>
#include <random>

namespace haru27_sim {
using haru27_perception::RgbdDetector;
using haru27_perception::ObjectXY;
using haru27_perception::RgbdImageView;

// CPU pinhole RGB-D source. Geometry IDs are private to the renderer, used
// only to shade the first intersection. The detector gets aligned pixels.
template<int width, int height>
class RgbdCamera {
  static constexpr int count = width*height;
  static constexpr double cx = (width-1)*.5, cy = (height-1)*.5;
 public:
  RgbdCamera(const mjModel& model, const char* name, double focal, double near_z,
             double far_z, unsigned seed, double noise)
      : model_(model), random_(seed), noise_(noise), focal_(focal), near_(near_z), far_(far_z) {
    if (!std::isfinite(noise) || noise < 0)
      throw std::invalid_argument("invalid RGB-D noise multiplier");
    camera_ = mj_name2id(&model, mjOBJ_CAMERA, name);
    if (camera_ < 0) throw std::invalid_argument("missing onboard rgbd camera");
    local_.resize(3*count);
    for (int i = 0; i < count; ++i) {
      double* dir = local_.data()+3*i;
      dir[0] = (i%width-cx)/focal;
      dir[1] = (cy-i/width)/focal;
      dir[2] = -1.;
      mju_normalize3(dir);
    }
  }

  struct Image {
    std::vector<std::uint8_t> rgb;
    std::vector<std::uint16_t> depth;
    double focal;
    RgbdImageView view() const {
      return {width,height,focal,focal,cx,cy,rgb.data(),depth.data()};
    }
  };

  Image capture(mjData& data) const {
    const auto* pos = data.cam_xpos + 3*camera_;
    const auto* rot = data.cam_xmat + 9*camera_;
    Image image;
    image.focal = focal_;
    image.rgb.resize(3*count);
    image.depth.resize(count);
    std::vector<double> rays(3*count), ranges(count);
    std::vector<int> hits(count);
    for (int i = 0; i < count; ++i)
      mju_mulMatVec3(rays.data()+3*i, rot, local_.data()+3*i);
    mj_multiRay(&model_, &data, pos, rays.data(), nullptr, true, -1, hits.data(),
                ranges.data(), nullptr, count, 3.);
    std::normal_distribution<double> unit;
    std::bernoulli_distribution missing(.02);
    for (int i = 0; i < count; ++i) {
      const int g = hits[i];
      double depth = -local_[3*i+2]*ranges[i];
      if (g < 0 || depth < near_ || depth > far_) continue;
      const int mat = model_.geom_matid[g];
      const auto* rgba = mat < 0 ? model_.geom_rgba+4*g : model_.mat_rgba+4*mat;
      for (int c = 0; c < 3; ++c)
        image.rgb[3*i+c] = std::lround(255*std::clamp(double(rgba[c]), 0., 1.));
      if (noise_ > 0) {
        if (missing(random_)) continue;
        depth += noise_*(.00045 + .00055*depth*depth)*unit(random_);
      }
      if (depth >= near_ && depth <= far_) image.depth[i] = std::lround(depth*1000);
    }
    return image;
  }

 private:
  const mjModel& model_;
  mutable std::mt19937 random_;
  double noise_, focal_, near_, far_;
  int camera_;
  std::vector<double> local_;
};

class ObjectPerception {
  using Pose = haru27_navigation::Pose;
 public:
  explicit ObjectPerception(const mjModel& model, unsigned seed = 27, double noise = 1.)
      : main_(model, "rgbd", 232.5, .25, 2.5, seed, noise),
        hand_(model, "drop_rgbd", 52, .065, .55, seed ^ 0x342au, noise) {}

  auto hand(mjData& data) const { return hand_.capture(data); }

  std::vector<ObjectXY> balls(mjData& data, Pose estimate) const {
    const auto image = main_.capture(data);
    return detector_.balls(image.view(), estimate);
  }

  std::optional<ObjectXY> front(mjData& data, Pose estimate, double lane_y) const {
    const auto image = main_.capture(data);
    return detector_.front(image.view(), estimate, lane_y);
  }

 private:
  RgbdCamera<320,180> main_;
  RgbdCamera<104,80> hand_;
  RgbdDetector detector_;
};
}  // namespace haru27_sim
