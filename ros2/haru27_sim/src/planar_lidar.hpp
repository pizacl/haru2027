#pragma once

#include <haru27_navigation/scan_matcher.hpp>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace haru27_sim {

// Rear-facing 270 degree scanner. Only ranges cross the sensor boundary.
// The independent map contains exposed fixed faces, never movable returns.
class PlanarLidar {
  using Segment = haru27_navigation::Segment2;
  static constexpr double pi = 3.14159265358979323846;
  static constexpr double height = .072, min_range = .100, max_range = 30.;
  static constexpr int count = 1081;

 public:
  explicit PlanarLidar(const mjModel& model, double x = -.320, double y = 0., double yaw = pi)
      : m_(model), x_(x), y_(y), yaw_(yaw) {
    base_ = mj_name2id(&m_, mjOBJ_BODY, "base_link");
    if (base_ < 0 || m_.body_jntnum[base_] != 1 ||
        m_.jnt_type[m_.body_jntadr[base_]] != mjJNT_FREE)
      throw std::invalid_argument("LiDAR needs a free base_link");
    qpos_ = m_.jnt_qposadr[m_.body_jntadr[base_]];
    for (int i = 0; i < count; ++i) beams_[i] = {std::cos(angle(i)), std::sin(angle(i))};
    for (int g = 0; g < m_.ngeom; ++g) {
      // The invisible contact sphere under each module is not a physical
      // tyre. Raycast its visible cylinder even though it has contype=0.
      const int mat = m_.geom_matid[g];
      if ((mat < 0 ? m_.geom_rgba[4*g+3] : m_.mat_rgba[4*mat+3]) == 0) continue;
      const int type = m_.geom_type[g];
      if (type == mjGEOM_PLANE) continue;  // studio background below the solid floor
      if (type != mjGEOM_BOX && type != mjGEOM_CYLINDER && type != mjGEOM_SPHERE &&
          type != mjGEOM_CAPSULE) throw std::invalid_argument("unsupported LiDAR geometry");
      geoms_.push_back(g);
    }
    make_map();
  }

  const std::vector<Segment>& walls() const { return walls_; }
  double x() const { return x_; }
  double y() const { return y_; }
  double angle(int i) const { return yaw_ + (i - 540) * (pi / 720.); }

  // After mj_step, xpos/xquat still describe the start of the physics step
  // and qpos its end. Interpolate the transmitter for each emission, retaining
  // the true roll and pitch. Other bodies are frozen for this one 2 ms step.
  void sample(const mjData& d, int first, int last, double* ranges,
              double first_offset_s = 0., double step_s = 0.) const {
    if (first < 0 || last > count || first > last || !ranges)
      throw std::invalid_argument("invalid LiDAR batch");
    if (first == last) return;
    const auto* pos = d.xpos + 3*base_;
    const auto* quat = d.xquat + 4*base_;
    const auto* next = d.qpos + qpos_;
    const double sign = mju_dot(quat, next+3, 4) < 0 ? -1. : 1.;
    const double offset[] = {x_, y_, height - .16};
    std::array<Ray, count> rays;
    double zmin = 1e9, zmax = -1e9;
    for (int i = first; i < last; ++i) {
      Ray& ray = rays[i];
      const double u = std::clamp((first_offset_s + (i-first)*step_s) / m_.opt.timestep, 0., 1.);
      double q[4], r[9];
      for (int j = 0; j < 4; ++j) q[j] = (1-u)*quat[j] + u*sign*next[j+3];
      mju_normalize4(q);
      mju_quat2Mat(r, q);
      for (int j = 0; j < 3; ++j) {
        ray.p[j] = pos[j] + u*(next[j]-pos[j]) + mju_dot3(r+3*j, offset);
        ray.v[j] = r[3*j]*beams_[i][0] + r[3*j+1]*beams_[i][1];
      }
      const double end_z = ray.p[2] + max_range*ray.v[2];
      zmin = std::min({zmin, ray.p[2], end_z});
      zmax = std::max({zmax, ray.p[2], end_z});
      ray.distance = max_range;
      ray.valid = false;
    }

    for (int g : geoms_) {
      const auto* p = d.geom_xpos + 3*g;
      const auto* r = d.geom_xmat + 9*g;
      const auto* half = m_.geom_aabb + 6*g + 3;
      // All supported primitives have centred local bounding boxes. Cull
      // only guaranteed misses; mju_rayGeom resolves the exact 3-D surface.
      const auto extent = [&](int i) {
        return std::abs(r[i])*half[0] + std::abs(r[i+1])*half[1] + std::abs(r[i+2])*half[2];
      };
      const double hz = extent(6);
      if (p[2]+hz < zmin || p[2]-hz > zmax) continue;
      const double hx = extent(0), hy = extent(3);
      const bool self = m_.body_rootid[m_.geom_bodyid[g]] == base_;
      for (int i = first; i < last; ++i) {
        Ray& ray = rays[i];
        const double dx = p[0]-ray.p[0], dy = p[1]-ray.p[1];
        const double vx = ray.v[0], vy = ray.v[1];
        if (std::abs(vx*dy - vy*dx) > std::abs(vx)*hy + std::abs(vy)*hx) continue;
        const double along = vx*dx + vy*dy, span = std::abs(vx)*hx + std::abs(vy)*hy;
        if (along + span < 0 || along - span > ray.distance) continue;
        const double hit = mju_rayGeom(p, r, m_.geom_size+3*g, ray.p, ray.v,
                                       m_.geom_type[g], nullptr);
        if (hit < 0 || hit > ray.distance) continue;
        ray.distance = hit;
        // Keep the nearest depth even for invalid/too-close returns. A later
        // wall intersection must never replace an occluding wheel or object.
        ray.valid = !self && hit >= min_range;
      }
    }
    for (int i = first; i < last; ++i)
      ranges[i] = rays[i].valid ? rays[i].distance : std::numeric_limits<double>::infinity();
  }

 private:
  struct Ray { double p[3], v[3], distance; bool valid; };

  void make_map() {
    // Both field variants use axis-aligned timber rectangles, some rotated
    // by a quarter turn. Cut the floor at every side and flood the connected
    // playing area. This discards the undersides, overlaps and inner seams.
    struct Rect { double x0, x1, y0, y1; };
    std::vector<Rect> boxes;
    std::vector<double> xs, ys;
    for (int g : geoms_) {
      if (m_.geom_bodyid[g] != 0 || m_.geom_type[g] != mjGEOM_BOX) continue;
      const auto* p = m_.geom_pos + 3*g;
      const auto* s = m_.geom_size + 3*g;
      if (std::abs(p[2]-height) > s[2]) continue;
      double r[9];
      mju_quat2Mat(r, m_.geom_quat + 4*g);
      if (std::abs(r[8]) < 1-1e-9 || std::abs(r[0]*r[1]) > 1e-9)
        throw std::invalid_argument("expected axis-aligned field rails");
      const double dx = std::abs(r[0])*s[0] + std::abs(r[1])*s[1];
      const double dy = std::abs(r[3])*s[0] + std::abs(r[4])*s[1];
      boxes.push_back({p[0]-dx, p[0]+dx, p[1]-dy, p[1]+dy});
      xs.insert(xs.end(), {p[0]-dx, p[0]+dx});
      ys.insert(ys.end(), {p[1]-dy, p[1]+dy});
    }
    if (boxes.empty()) return;
    auto cuts = [](std::vector<double>& v) {
      std::sort(v.begin(), v.end());
      v.erase(std::unique(v.begin(), v.end(),
                          [](double a, double b) { return b-a < 1e-9; }), v.end());
      v.insert(v.begin(), v.front()-100.);
      v.push_back(v.back()+100.);
    };
    cuts(xs);
    cuts(ys);
    const int nx = int(xs.size())-1, ny = int(ys.size())-1;
    std::vector<int> grid(nx*ny);  // 0 unseen, 1 solid, 2 reachable
    const auto* origin = m_.body_pos + 3*base_;
    std::vector<int> queue;
    for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
      const double x = (xs[i]+xs[i+1])/2, y = (ys[j]+ys[j+1])/2;
      for (const Rect& b : boxes)
        if (b.x0 < x && x < b.x1 && b.y0 < y && y < b.y1) grid[j*nx+i] = 1;
      if (xs[i] <= origin[0] && origin[0] < xs[i+1] &&
          ys[j] <= origin[1] && origin[1] < ys[j+1]) queue.push_back(j*nx+i);
    }
    if (queue.empty() || grid[queue.front()]) throw std::invalid_argument("invalid field origin");
    grid[queue.front()] = 2;
    for (size_t i = 0; i < queue.size(); ++i) {
      const int cell = queue[i];
      for (int k : {cell-1, cell+1, cell-nx, cell+nx}) {
        if (k < 0 || k >= nx*ny || grid[k] || std::abs(k%nx-cell%nx) > 1) continue;
        grid[k] = 2;
        queue.push_back(k);
      }
    }
    // Merge adjacent collinear faces, preserving the short ends of the rails.
    for (bool vertical : {true, false}) {
      const auto& a = vertical ? xs : ys;
      const auto& b = vertical ? ys : xs;
      for (int i = 1; i < int(a.size())-1; ++i) {
        int start = -1;
        for (int j = 0; j < int(b.size()); ++j) {
          const int k = vertical ? j*nx+i : i*nx+j;
          const bool face = j+1 < int(b.size()) && grid[k] + grid[k-(vertical ? 1 : nx)] == 3;
          if (face && start == -1) start = j;
          if (!face && start >= 0) {
            walls_.push_back(vertical ? Segment{a[i], b[start], a[i], b[j]}
                                      : Segment{b[start], a[i], b[j], a[i]});
            start = -1;
          }
        }
      }
    }
  }

  const mjModel& m_;
  double x_, y_, yaw_;
  int base_, qpos_;
  std::array<std::array<double, 2>, count> beams_;
  std::vector<int> geoms_;
  std::vector<Segment> walls_;
};
}  // namespace haru27_sim
