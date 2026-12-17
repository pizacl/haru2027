#pragma once

#include <haru27_navigation/trajectory.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>

namespace haru27_perception {

// Rectified RGB8 and depth aligned to the same optical frame and timestamp.
// The caller owns both contiguous buffers. Depth is optical Z, not ray length.
struct RgbdImageView {
  int width, height;
  double fx, fy, cx, cy;
  const std::uint8_t* rgb;
  const std::uint16_t* depth;
  double depth_scale = .001;
};

struct RgbdMount {
  double x = -.2575, y = .2875, z = .515;  // relative to base_link, metres
  double yaw = -.174532925199433, down = .314159265358979;  // radians
};

struct ObjectXY {
  double x, y;
  int support;  // number of pixels in the fit
};

class RgbdDetector {
  using Pose = haru27_navigation::Pose;
  struct Point { double x, y, z; };

  struct Projection {
    const RgbdImageView& image;
    double x, y, z, c, s, cp, sp;
    Projection(const RgbdImageView& im, Pose pose, RgbdMount mount) : image(im) {
      if (im.width <= 0 || im.height <= 0 || !im.rgb || !im.depth ||
          im.width > std::numeric_limits<int>::max()/3/im.height ||
          !(im.fx > 0 && im.fy > 0 && im.depth_scale > 0) ||
          !std::isfinite(im.fx) || !std::isfinite(im.fy) || !std::isfinite(im.cx) ||
          !std::isfinite(im.cy) || !std::isfinite(im.depth_scale))
        throw std::invalid_argument("invalid registered RGB-D image");
      x = pose.x + std::cos(pose.yaw)*mount.x - std::sin(pose.yaw)*mount.y;
      y = pose.y + std::sin(pose.yaw)*mount.x + std::cos(pose.yaw)*mount.y;
      z = .160 + mount.z;
      c = std::cos(pose.yaw + mount.yaw);
      s = std::sin(pose.yaw + mount.yaw);
      cp = std::cos(mount.down);
      sp = std::sin(mount.down);
    }
    Point world(int i) const {
      const double depth = image.depth[i]*image.depth_scale;
      const double right = (i%image.width - image.cx)*depth/image.fx;
      const double down = (i/image.width - image.cy)*depth/image.fy;
      const double forward = cp*depth - sp*down;
      return {x + c*forward + s*right, y + s*forward - c*right, z - sp*depth - cp*down};
    }
  };

 public:
  explicit RgbdDetector(RgbdMount mount = {}) : mount_(mount) {}

  std::vector<ObjectXY> balls(const RgbdImageView& im, Pose pose) const {
    Projection project(im, pose, mount_);
    const int n = im.width*im.height;
    std::vector<std::uint8_t> mask(n);
    for (int i = 0; i < n; ++i) {
      const auto* rgb = im.rgb + 3*i;
      if (!im.depth[i] || rgb[0] < 90 || rgb[0] < 1.5*std::max(rgb[1],rgb[2])) continue;
      const double z = project.world(i).z;
      mask[i] = z > .008 && z < .071;  // reject red start tape and elevated balls
    }

    std::vector<ObjectXY> result;
    std::vector<int> pixels;
    std::vector<Point> cloud;
    for (int seed = 0; seed < n; ++seed) {
      if (!mask[seed]) continue;
      mask[seed] = 0;
      pixels.assign(1,seed);
      cloud.clear();
      for (std::size_t k = 0; k < pixels.size(); ++k) {
        const int i = pixels[k];
        cloud.push_back(project.world(i));
        for (int j : {i-1, i+1, i-im.width, i+im.width}) {
          if (j < 0 || j >= n || !mask[j] || std::abs(i%im.width-j%im.width) > 1) continue;
          mask[j] = 0;
          pixels.push_back(j);
        }
      }
      if (cloud.size() >= 10) {
        // The ball is resting on the floor, with its centre one radius up.
        auto radius = [](const Point&, double, double) { return .0325; };
        if (auto ball = fit(cloud, .0325, .0035, radius)) result.push_back(ball->center);
      }
    }
    return result;
  }

  std::optional<ObjectXY> front(const RgbdImageView& im, Pose pose, double lane_y) const {
    const Projection project(im,pose,mount_);
    std::vector<Point> rim;
    for (int i = 0; i < im.width*im.height; ++i) {
      const auto* rgb = im.rgb + 3*i;
      const auto lo = std::min({rgb[0],rgb[1],rgb[2]});
      const auto hi = std::max({rgb[0],rgb[1],rgb[2]});
      if (!im.depth[i] || lo < 65 || hi > 1.35*lo) continue;
      const Point p = project.world(i);
      if (std::abs(p.x) < .30 && std::abs(p.y-lane_y) < .30 &&
          p.z >= .3405 && p.z <= .3485) rim.push_back(p);
    }
    if (rim.size() < 10) return std::nullopt;
    // Effective circular radii of the 16- and 32-sided lips. Select the
    // thickness from the measured cloud without a field variant or object ID.
    struct Lip { double outer, inner; };
    std::optional<Fit> best;
    for (const Lip lip : {Lip{.1484,.1404}, Lip{.1470,.1357}}) {
      auto radius = [&](const Point& p, double x, double y) {
        // Only the outside of the near lip and inside of the far lip face the eye.
        const double facing = (project.x-p.x)*(p.x-x)+(project.y-p.y)*(p.y-y);
        return facing > 0 ? lip.outer : lip.inner;
      };
      auto ring = fit(rim, std::nullopt, .006, radius);
      if (ring && (!best || ring->loss < best->loss)) best = ring;
    }
    if (!best) return std::nullopt;
    return best->center;
  }

 private:
  // Robust Gauss-Newton fit of the exposed sphere or cylindrical lip.
  struct Fit { ObjectXY center; double loss; };
  template <class Radius>
  static std::optional<Fit> fit(const std::vector<Point>& cloud,
                                std::optional<double> center_z, double tolerance,
                                Radius radius) {
    double x = 0, y = 0;
    for (const auto& p : cloud) { x += p.x; y += p.y; }
    x /= cloud.size();
    y /= cloud.size();
    for (int iteration = 0; iteration < 12; ++iteration) {
      double a = 0, b = 0, c = 0, gx = 0, gy = 0;
      for (const auto& p : cloud) {
        const double dx = x-p.x, dy = y-p.y, dz = center_z.value_or(p.z)-p.z;
        const double r = std::sqrt(dx*dx+dy*dy+dz*dz);
        if (r < 1e-7) continue;
        const double error = r-radius(p,x,y);
        const double weight = std::min(1., .0025/std::max(1e-9, std::abs(error)));
        a += weight*dx*dx/(r*r);
        b += weight*dx*dy/(r*r);
        c += weight*dy*dy/(r*r);
        gx += weight*dx*error/r;
        gy += weight*dy*error/r;
      }
      const double det = a*c-b*b;
      if (det < .001*(a+c)*(a+c) || det <= 0) return std::nullopt;
      const double sx = (b*gy-c*gx)/det, sy = (b*gx-a*gy)/det;
      x += sx;
      y += sy;
      if (sx*sx+sy*sy < 1e-12) break;
    }
    int support = 0;
    double loss = 0;
    for (const auto& p : cloud) {
      const double distance = std::hypot(x-p.x,y-p.y,center_z.value_or(p.z)-p.z);
      const double error = std::abs(distance-radius(p,x,y));
      if (error < tolerance) ++support;
      loss += std::min(.005,error);
    }
    if (support < 10 || support < .75*cloud.size()) return std::nullopt;
    return Fit{{x, y, support}, loss};
  }

  RgbdMount mount_;
};
}  // namespace haru27_perception
