#pragma once

#include "field_layout.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace haru27_sim {

// Single red-team trial, no retries. Observe once per mj_step. Use the contact
// snapshot and its matching xpos/xmat, not the already integrated next qpos.
class Referee {
 public:
  explicit Referee(const mjModel *m)
      : m_(m), robot_(body("base_link")), contacts_(m->nbody), dt_(m->opt.timestep) {
    const char *names[] = {"front_6000", "front_4000", "front_2000", "front_0", "camp_red"};
    for (int i = 0; i <= camp; ++i) {
      auto &b = baskets_[i];
      b.id = body(names[i]);
      b.x = m->body_pos[3 * b.id];
      b.y = m->body_pos[3 * b.id + 1];
      b.lane_y = i == camp ? 0 : lane_center(m, i);  // Placement noise cannot move the trench.
      const int base = m->body_geomadr[b.id];
      b.bottom_radius = m->geom_size[3 * base];
      // Both models list the bottom disc first, followed by the tapered ribs.
      // Resolve the actual cylinder/capsule endpoints in the basket's local frame.
      const int rib = base + 1;
      const auto *p = m->geom_pos + 3 * rib;
      const auto *s = m->geom_size + 3 * rib;
      mjtNum r[9];
      mju_quat2Mat(r, m->geom_quat + 4 * rib);
      const double h = std::copysign(s[1], r[8]);
      b.low_z = p[2] - h * r[8];
      b.high_z = p[2] + h * r[8];
      b.low_r = std::hypot(p[0] - h * r[2], p[1] - h * r[5]) + s[0];
      b.high_r = std::hypot(p[0] + h * r[2], p[1] + h * r[5]) + s[0];
      if (b.high_z <= b.low_z) throw std::invalid_argument("Expected a vertical basket rib");
    }
    for (int i = 1; i < m->nbody; ++i) {
      const char *name = mj_id2name(m, mjOBJ_BODY, i);
      if (name && std::string_view(name).find("object_") == 0) {
        // The upstream supply names are numeric. Team colour is fixed by spawn side.
        balls_.push_back({i, m->body_pos[3 * i] < 0});
      }
    }
    if (balls_.size() != 30) throw std::invalid_argument("Expected 30 supplies");
    for (int g = 0; g < m->ngeom; ++g) {
      if (root(g) == robot_) robot_geoms_.push_back(g);
      // Include the actual inner tape edge when it extends further inward
      // than the drawing. Upstream marks are centred at 1.100 m.
      if (m->geom_group[g] != 2 || root(g) != 0 || m->geom_type[g] != mjGEOM_BOX) continue;
      const double x = std::abs(m->geom_pos[3 * g]);
      if (x < 1.0 || x > 1.25) continue;
      mjtNum r[9];
      mju_quat2Mat(r, m->geom_quat + 4 * g);
      const auto *s = m->geom_size + 3 * g;
      const double half = std::abs(r[0]) * s[0] + std::abs(r[1]) * s[1];
      head_start_ = std::min(head_start_, x - half);
    }
  }

  void observe(const mjData *d) {
    read_contacts(d);
    int carried = 0;
    for (int i = 0; i <= camp; ++i) {
      update_basket(d, i);
      if (baskets_[i].carried) ++carried;
    }
    if (carried > 1) fail("2.7.5: multiple fronts lifted");
    update_balls(d);
    completed_ = 0;
    for (int i = 0; i < camp; ++i) {
      const auto &b = baskets_[i];
      if (b.inside && b.stored && b.grounded && b.released >= debounce) ++completed_;
    }
    possession_ = completed_ == 4 && lifts_ >= 4 && violation_.empty() && clear_of_heads(d);
  }

  int camp_count() const { return camp_count_; }
  int lifts() const { return lifts_; }
  int completed() const { return completed_; }
  bool possession() const { return possession_; }
  bool inside(int index) const { return baskets_.at(index).inside; }
  bool stored(int index) const { return baskets_.at(index).stored; }
  bool grounded(int index) const { return baskets_.at(index).grounded; }
  bool touching(int index) const { return contacts_[baskets_.at(index).id].robot; }
  bool touching_body(int id) const { return contacts_.at(id).robot; }
  const std::string &violation() const { return violation_; }

  // Conservative for the fixed-heading route. Include all links and jaws,
  // also while the slides extend or settle past a target.
  bool fits_robot(const mjData *d, bool start) const {
    const double limit = start ? 0.7 : 1.0;
    for (int axis = 0; axis < 3; ++axis) {
      double lo = 1e6, hi = -1e6;
      for (int g : robot_geoms_) {
        const double p = d->geom_xpos[3 * g + axis];
        const double r = extent(d, g, axis);
        hi = std::max(hi, p + r);
        lo = std::min(lo, p - r);
      }
      if (hi - lo > limit + 1e-8) return false;
      if (start && axis < 2) {
        const double center = axis == 0 ? -3.112 : 0.0;
        if (lo < center - 0.35 || hi > center + 0.35) return false;
      }
    }
    return true;
  }

 private:
  static constexpr int camp = 4;
  // Numerical tolerances, not competition allowances. Debounce support loss
  // and recontact for 6 ms, ignore <1 mm of lift and <=5 mm of seating slip.
  static constexpr double debounce = 0.006;
  struct Contact {
    bool robot = false, floor = false, tipped = false, outside_base = false;
    bool loose_ball = false, supported = false;
  };
  struct Basket {
    int id = -1;
    double lane_y = 0, bottom_radius = 0, low_z = 0, high_z = 0, low_r = 0, high_r = 0;
    double x = 0, y = 0, airborne = 0, landed = 0, released = 0;
    bool grounded = true, carried = false, inside = false, stored = false;
  };
  struct Ball {
    int id;
    bool red;
    int stored_in = -1, candidate = -1;
    double entered = 0, missing = 0, lifted = 0;
  };

  const mjModel *m_;
  int robot_;
  std::vector<Contact> contacts_;
  double dt_;
  double head_start_ = 1.138;
  std::array<Basket, 5> baskets_{};
  std::vector<Ball> balls_;
  std::vector<int> robot_geoms_;
  int camp_count_ = 0, lifts_ = 0, completed_ = 0;
  bool possession_ = false;
  std::string violation_;

  int body(const char *name) const {
    const int id = mj_name2id(m_, mjOBJ_BODY, name);
    if (id < 0) throw std::invalid_argument(std::string("Missing body: ") + name);
    return id;
  }
  int root(int geom) const { return m_->body_rootid[m_->geom_bodyid[geom]]; }
  void fail(const char *reason) {
    if (violation_.empty()) violation_ = reason;
  }

  void read_contacts(const mjData *d) {
    std::fill(contacts_.begin(), contacts_.end(), Contact{});
    for (const auto &ball : balls_) contacts_[ball.id].loose_ball = ball.stored_in < 0;
    for (int i = 0; i < d->ncon; ++i) {
      const auto &c = d->contact[i];
      if (c.exclude || c.geom[0] < 0 || c.geom[1] < 0) continue;
      for (int side = 0; side < 2; ++side) {
        const int g = c.geom[side], other = root(c.geom[1 - side]);
        auto &contact = contacts_[root(g)];
        if (other == robot_) contact.robot = contact.supported = true;
        // A vertical timber face is not a supporting field surface (R1-614).
        if (other != 0 || std::abs(c.frame[2]) < 0.7) continue;
        contact.floor = true;
        if (g != m_->body_geomadr[m_->geom_bodyid[g]]) contact.tipped = true;
        if (std::abs(c.pos[0] + 1.713) > 0.176 || std::abs(c.pos[1]) > 0.176) {
          contact.outside_base = true;
        }
      }
    }
    // R2.5-584 also covers indirect support through other loose balls. A
    // grounded ball can transmit a push, but does not itself count as lifted.
    bool changed;
    do {
      changed = false;
      for (int i = 0; i < d->ncon; ++i) {
        const auto &c = d->contact[i];
        if (c.exclude || c.geom[0] < 0 || c.geom[1] < 0) continue;
        auto &a = contacts_[root(c.geom[0])];
        auto &b = contacts_[root(c.geom[1])];
        if (a.loose_ball && b.loose_ball && a.supported != b.supported) {
          a.supported = b.supported = true;
          changed = true;
        }
      }
    } while (changed);
  }

  // Projection of a rotated MuJoCo primitive onto a world axis. This includes
  // the actual corners of either polygonal rim, even when the basket tilts.
  double extent(const mjData *d, int g, int axis) const {
    const auto *s = m_->geom_size + 3 * g;
    const auto *r = d->geom_xmat + 9 * g + 3 * axis;
    switch (m_->geom_type[g]) {
      case mjGEOM_BOX:
        return std::abs(r[0]) * s[0] + std::abs(r[1]) * s[1] + std::abs(r[2]) * s[2];
      case mjGEOM_CYLINDER:
        return std::hypot(r[0], r[1]) * s[0] + std::abs(r[2]) * s[1];
      case mjGEOM_CAPSULE:
        return s[0] + std::abs(r[2]) * s[1];
      default:
        return m_->geom_rbound[g];
    }
  }

  void update_basket(const mjData *d, int i) {
    auto &b = baskets_[i];
    const auto &c = contacts_[b.id];
    const auto *p = d->xpos + 3 * b.id;
    const auto *r = d->xmat + 9 * b.id;
    const double clearance = p[2] - b.bottom_radius * std::hypot(r[2], r[5]);
    const bool on_floor = c.floor || clearance < 0.001;
    b.airborne = on_floor ? 0 : b.airborne + dt_;
    b.landed = on_floor ? b.landed + dt_ : 0;
    b.released = c.robot ? 0 : b.released + dt_;
    b.stored = false;
    if (c.tipped) fail(i == camp ? "2.6: camp tipped" : "2.7.10: front tipped");
    if (i == camp) {
      if (c.outside_base) fail("2.6.3: camp grounded outside base");
      if (b.airborne >= debounce) fail("2.6.5: camp lifted");
      return;
    }
    b.inside = true;
    const int first = m_->body_geomadr[b.id];
    for (int g = first; g < first + m_->body_geomnum[b.id]; ++g) {
      const auto *pos = d->geom_xpos + 3 * g;
      const double dx = extent(d, g, 0);
      const bool in_lane = std::abs(pos[1] - b.lane_y) + extent(d, g, 1) <= 0.481;
      if (!in_lane || std::abs(pos[0]) + dx > 1.538) fail("2.7.6: front outside trench");
      if (!in_lane || pos[0] - dx < 1.176 || pos[0] + dx > 1.500) b.inside = false;
    }

    if (b.airborne >= debounce) b.grounded = false;
    if (!b.grounded && b.landed >= debounce) {
      b.grounded = true;
      b.x = p[0];
      b.y = p[1];
    }
    if (b.grounded && on_floor && std::hypot(p[0] - b.x, p[1] - b.y) > 0.005) {
      fail("2.7.9: front dragged on floor");
    }
    // An episode ends on landing or loss of robot contact (R2.7-588).
    if (b.grounded || b.released >= debounce) b.carried = false;
    if (!b.carried && b.airborne >= debounce && c.robot) {
      b.carried = true;
      if (++lifts_ > camp_count_) fail("2.7.2: front lifted without camp credit");
    }
  }

  static bool enclosed(const mjData *d, int ball, const Basket &basket) {
    mjtNum delta[3], local[3];
    mju_sub3(delta, d->xpos + 3 * ball, d->xpos + 3 * basket.id);
    if (mju_dot3(delta, delta) > 0.16) return false;
    mju_mulMatTVec3(local, d->xmat + 9 * basket.id, delta);
    // Check the full 65 mm sphere against the basket envelope. Soft contacts
    // can briefly penetrate the 8-10 mm bottom by more than its thickness on
    // impact. Allow 4 mm past the bottom projection, never above the rim.
    if (local[2] < 0.0325 - 0.004 || local[2] + 0.0325 > 0.350) return false;
    const double t = (local[2] - basket.low_z) / (basket.high_z - basket.low_z);
    const double radius = basket.low_r + t * (basket.high_r - basket.low_r);
    return std::hypot(local[0], local[1]) + 0.0325 <= radius + 0.002;
  }

  void update_balls(const mjData *d) {
    int held = 0;
    for (auto &ball : balls_) {
      const auto &c = contacts_[ball.id];
      if (ball.stored_in >= 0) {
        auto &b = baskets_[ball.stored_in];
        const bool present = enclosed(d, ball.id, b);
        ball.missing = present && !c.robot ? 0 : ball.missing + dt_;
        if (ball.missing >= debounce) {
          fail(c.robot ? "2.5.6: touched stored supply" : "2.6/2.7: supply spilled");
        }
        if (present && !c.robot) b.stored = true;
        continue;
      }
      ball.lifted = c.supported && !c.floor ? ball.lifted + dt_ : 0;
      if (ball.lifted >= debounce) {
        if (!ball.red) fail("2.5.5: lifted blue supply");
        if (++held > 1) fail("2.5.2: multiple supplies lifted");
      }
      if (!ball.red) continue;
      int target = -1;
      if (!c.robot) {
        for (int i = 0; i <= camp; ++i) {
          if (enclosed(d, ball.id, baskets_[i])) {
            target = i;
            break;
          }
        }
      }
      if (target != ball.candidate) {
        ball.candidate = target;
        ball.entered = 0;
      }
      if (target < 0) continue;
      if (target != camp && !baskets_[target].inside) fail("2.7.8: stored outside head");
      ball.entered += dt_;
      if (ball.entered < debounce) continue;
      ball.stored_in = target;
      baskets_[target].stored = true;
      if (target == camp) ++camp_count_;
    }
  }

  bool clear_of_heads(const mjData *d) const {
    // Conservative per-geom projected boxes include jaws, boom and ball gripper.
    // Check all eight heads, including both boundary lines, during withdrawal.
    for (int g : robot_geoms_) {
      const auto *p = d->geom_xpos + 3 * g;
      const double x = std::abs(p[0]), dx = extent(d, g, 0);
      if (x + dx < head_start_ || x - dx > 1.538) continue;
      const double dy = extent(d, g, 1);
      for (int i = 0; i < camp; ++i) {
        if (std::abs(p[1] - baskets_[i].lane_y) <= 0.481 + dy) return false;
      }
    }
    return true;
  }
};

}  // namespace haru27_sim
