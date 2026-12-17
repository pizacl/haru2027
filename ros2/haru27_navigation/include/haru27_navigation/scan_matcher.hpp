#pragma once

#include "trajectory.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace haru27_navigation {

struct Segment2 { double x1, y1, x2, y2; };  // world coordinates [m]
struct ScanPoint {
  double x, y;            // measured endpoint in the end-of-scan body frame [m]
  double ox = 0, oy = 0;  // ray origin deskewed into the same frame [m]
};
struct ScanEquations {
  std::array<double, 9> hth{};  // row-major, additive world x, y, yaw
  std::array<double, 3> htr{};  // positive J^T W r, before sensor variance
  std::array<double, 3> htb{};  // pose / common range bias cross terms
  double btb{}, btr{};
  int inliers{};
  double rms{};  // weighted point-to-line distance [m]
};

class ScanMatcher {
 public:
  explicit ScanMatcher(std::vector<Segment2> walls) {
    walls_.reserve(walls.size());
    for (const auto& s : walls) {
      const double dx = s.x2 - s.x1, dy = s.y2 - s.y1;
      const double length = std::hypot(dx, dy);
      if (std::isfinite(length) && length > 1e-9) {
        walls_.push_back({s.x1, s.y1, dx / length, dy / length, length});
      }
    }
  }

  // Recast at each iEKF iterate. Leave the null space of a partial scan
  // untouched: the caller supplies the prior and measurement covariance.
  ScanEquations linearize(Pose iterate, const std::vector<ScanPoint>& points,
                          double range_bias = 0, std::vector<std::uint8_t>* inliers = nullptr) const {
    if (!inliers) return accumulate<false>(iterate, points, range_bias, nullptr);
    inliers->assign(points.size(), 0);
    return accumulate<true>(iterate, points, range_bias, inliers->data());
  }

 private:
  template <bool Record>
  ScanEquations accumulate(Pose iterate, const std::vector<ScanPoint>& points,
                           double range_bias, std::uint8_t* inliers) const {
    ScanEquations eq;
    if (!std::isfinite(iterate.x) || !std::isfinite(iterate.y) ||
        !std::isfinite(iterate.yaw)) return eq;
    const double c = std::cos(iterate.yaw), s = std::sin(iterate.yaw);
    double weight_sum = 0, square_error = 0;
    for (std::size_t i = 0; i < points.size(); ++i) {
      const auto& p = points[i];
      const double dx = p.x - p.ox, dy = p.y - p.oy;
      const double range = std::hypot(dx, dy);
      if (!std::isfinite(range) || range < 1e-6 || !(range > range_bias)) continue;
      const double ux = (c * dx - s * dy) / range;
      const double uy = (s * dx + c * dy) / range;
      const double ox = iterate.x + c * p.ox - s * p.oy;
      const double oy = iterate.y + s * p.ox + c * p.oy;
      const auto hit = first_hit(ox, oy, ux, uy);
      if (!hit.wall || std::abs(hit.incidence) < 0.10 ||
          std::abs(range - range_bias - hit.range) > 0.18) continue;

      // The segment normal is (-ty, tx). Freeze the correspondence for
      // this linearization. Rotation acts on the entire endpoint, including
      // the sensor offset, not just on the vector from the laser.
      const double nx = -hit.wall->ty, ny = hit.wall->tx;
      const double rx = c * p.x - s * p.y - range_bias * ux;
      const double ry = s * p.x + c * p.y - range_bias * uy;
      const double r = nx * (iterate.x + rx - hit.wall->x) +
                       ny * (iterate.y + ry - hit.wall->y);
      if (std::abs(r) > 0.035) continue;
      // Unit weight within 5 mm, then a Cauchy tail to suppress nearby
      // unmodelled objects without discarding a 20 mm odometry error.
      const double u = std::max(0.0, std::abs(r) - 0.005) / 0.010;
      const double weight = 1 / (1 + u * u);
      const std::array<double, 3> j{nx, ny, -nx * ry + ny * rx};
      const double jb = -hit.incidence;
      eq.btb += weight * jb * jb;
      eq.btr += weight * jb * r;
      for (int a = 0; a < 3; ++a) {
        eq.htb[a] += weight * j[a] * jb;
        eq.htr[a] += weight * j[a] * r;
        for (int b = 0; b < 3; ++b) eq.hth[3 * a + b] += weight * j[a] * j[b];
      }
      ++eq.inliers;
      if constexpr (Record) inliers[i] = 1;
      weight_sum += weight;
      square_error += weight * r * r;
    }
    if (weight_sum > 0) eq.rms = std::sqrt(square_error / weight_sum);
    return eq;
  }

  struct Wall { double x, y, tx, ty, length; };
  struct Hit {
    const Wall* wall = nullptr;
    double range = std::numeric_limits<double>::infinity();
    double incidence = 0;
  };

  Hit first_hit(double ox, double oy, double ux, double uy) const {
    Hit hit;
    for (const auto& wall : walls_) {
      const double incidence = wall.tx * uy - wall.ty * ux;
      const double dx = wall.x - ox, dy = wall.y - oy;
      const double offset = wall.tx * dy - wall.ty * dx;
      if (std::abs(incidence) < 1e-12) {
        // A collinear timber edge is an occluder even though it cannot
        // provide a stable normal-distance observation on this ray.
        if (std::abs(offset) > 1e-9) continue;
        const double a = dx * ux + dy * uy;
        const double b = a + wall.length * (wall.tx * ux + wall.ty * uy);
        const double near = std::max(0.0, std::min(a, b));
        if (std::max(a, b) > 1e-9 && near < hit.range) hit = {&wall, near, 0};
        continue;
      }
      const double t = offset / incidence;
      if (t <= 1e-9 || t > hit.range) continue;
      const double along = (dy * ux - dx * uy) / incidence;
      if (along < -1e-9 || along > wall.length + 1e-9) continue;
      if (t == hit.range && std::abs(incidence) <= std::abs(hit.incidence)) continue;
      hit = {&wall, t, incidence};
    }
    return hit;
  }

  std::vector<Wall> walls_;
};

}  // namespace haru27_navigation
