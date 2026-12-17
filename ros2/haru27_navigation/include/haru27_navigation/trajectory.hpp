#pragma once

#include "swerve.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <utility>
#include <stdexcept>
#include <vector>

namespace haru27_navigation {

struct Pose { double x{}, y{}, yaw{}; };
struct Velocity { double vx{}, vy{}, w{}; };

// Rest-to-rest S curve. The seven intervals have constant jerk +J, 0, -J,
// 0, -J, 0, +J. The cruise or constant-acceleration intervals may vanish.
class SCurve {
 public:
  struct State { double s{}, v{}, a{}; };

  SCurve(double speed, double acceleration, double jerk) {
    const auto ramp = [=](double v) {
      const double tj = std::min(acceleration / jerk, std::sqrt(v / jerk));
      return tj + v / (tj * jerk);
    };
    // Distance of two symmetric ramps is peak speed times one ramp's duration.
    double peak = speed;
    if (speed * ramp(speed) > 1) {
      double lo = 0;
      for (int i = 0; i < 48; ++i) {
        const double mid = (lo + peak) / 2;
        if (mid * ramp(mid) <= 1) lo = mid;
        else peak = mid;
      }
      peak = lo;
    }
    const double tj = std::min(acceleration / jerk, std::sqrt(peak / jerk));
    const double ta = std::max(0.0, ramp(peak) - 2 * tj);
    const double tv = std::max(0.0, 1 / peak - ramp(peak));
    const double lengths[] = {tj, ta, tj, tv, tj, ta, tj};
    const double jerks[] = {jerk, 0, -jerk, 0, -jerk, 0, jerk};
    State state{};
    for (int i = 0; i < 7; ++i) {
      segments_[i] = {duration_, state, jerks[i]};
      state = segments_[i].advance(lengths[i]);
      duration_ += lengths[i];
    }
  }

  State at(double time) const {
    if (time <= 0) return {};
    if (time >= duration_) return {1, 0, 0};
    for (int i = 6; i > 0; --i) {
      if (time >= segments_[i].start) return segments_[i].advance(time - segments_[i].start);
    }
    return segments_[0].advance(time);
  }

  double duration() const { return duration_; }

 private:
  struct Segment {
    double start;
    State initial;
    double jerk;
    State advance(double t) const {
      const auto& [s, v, a] = initial;
      return {s + t * (v + t * (a / 2 + t * jerk / 6)),
              v + t * (a + t * jerk / 2), a + t * jerk};
    }
  };
  std::array<Segment, 7> segments_{};
  double duration_{};
};

// Minimize transit time over overlapping S curves. Adjacent legs may
// overlap but three simultaneous legs are excluded. That makes feasibility
// local to a pair and the shortest schedule a small dynamic program.
class Trajectory {
 public:
  class Infeasible : public std::runtime_error {
   public:
    using std::runtime_error::runtime_error;
  };
  using Vec = std::array<double, 3>;
  using Corridor = std::function<bool(double, double, double, double)>;
  struct Sample { Vec p{}, v{}, a{}; };
  static constexpr double yaw_rate = 4, yaw_accel = 8, radius = kModuleRadius;
  static constexpr double wheel_speed = drive::kMaxSpeed;
  static constexpr double linear_jerk = 14.0;

  // Enumerate ordered subsets of the short approach/return route. Only
  // transit points can be skipped. Always preserve and check the goal.
  void fastest(Pose start, const std::vector<Pose>& points, double vmax, double amax,
               const Corridor& clear, double jmax = linear_jerk) {
    if (points.empty() || points.size() > 5 || !clear)
      throw std::invalid_argument("expected a corridor and 1 to 5 route points");
    const unsigned count = 1u << (points.size() - 1);
    bool found = false;
    for (unsigned mask = 0; mask < count; ++mask) {
      std::vector<Pose> candidate;
      for (std::size_t i = 0; i + 1 < points.size(); ++i) {
        if (mask & (1u << i)) candidate.push_back(points[i]);
      }
      candidate.push_back(points.back());
      // A tight turn can be steering-limited. Compare gentler schedules too.
      for (double scale : {1.0, 0.75, 0.5, 0.0}) {
        Trajectory path;
        const double a = std::min(amax, 4.0 + scale * (amax - 4.0));
        const double j = std::min(jmax, linear_jerk + scale * (jmax - linear_jerk));
        try {
          path.plan(start, candidate, vmax, a, clear, j);
          if (!found || path.duration() < duration()) {
            *this = std::move(path);
            found = true;
          }
        } catch (const Infeasible&) {
          // A reduced acceleration can make a longer blend fit.
        }
        if (candidate.size() == 1 || (a <= 4 && j <= linear_jerk)) break;
      }
    }
    if (!found) throw Infeasible("no clear trajectory to goal");
  }

  void plan(Pose start, const std::vector<Pose>& points, double vmax, double amax,
            const Corridor& clear = {}, double jmax = linear_jerk) {
    if (!(vmax > 0 && amax > 0 && jmax > 0 && std::isfinite(vmax + amax + jmax)) || points.empty())
      throw std::invalid_argument("invalid trajectory limits or missing goal");
    legs_.clear();
    duration_ = 0;
    start_ = start;
    Pose last = start;
    for (const auto& to : points) {
      const Vec d{to.x - last.x, to.y - last.y, std::remainder(to.yaw - last.yaw, 6.283185307179586)};
      last = to;
      const double length = std::hypot(d[0], d[1]), angle = std::abs(d[2]);
      if (!std::isfinite(length + angle)) throw std::invalid_argument("invalid waypoint");
      if (length + angle < 1e-9) continue;
      const double speed = 1 / std::max({length / vmax, angle / yaw_rate,
                                           (length + radius * angle) / wheel_speed});
      // Reserve acceleration for the second leg through each right angle.
      const double share = points.size() > 1 ? 0.70 : 1.0;
      const double accel = share / std::max(length / amax, angle / yaw_accel);
      const double jerk = 1 / std::max(length / jmax, angle / 60.0);
      legs_.push_back({0, d, SCurve(speed, accel, jerk)});
    }
    if (legs_.empty()) return;
    if (legs_.size() > 1) schedule(vmax, amax, clear);
    duration_ = legs_.back().start + legs_.back().curve.duration();
    if (clear) {
      for (int k = 0; k <= std::ceil(duration_ / kCheck); ++k) {
        const auto q = at(k * kCheck);
        if (!clear(start.x + q.p[0], start.y + q.p[1], q.v[0], q.v[1]))
          throw Infeasible("path outside corridor");
      }
    }
  }

  Sample at(double t) const {
    Sample state;
    for (const auto& leg : legs_) {
      if (leg.start >= t) break;
      add(state, leg, t - leg.start);
    }
    return state;
  }

  double duration() const { return duration_; }
  Pose reference(double t) const {
    const auto p = at(t).p;
    return {start_.x + p[0], start_.y + p[1], start_.yaw + p[2]};
  }

 private:
  struct Leg { double start; Vec d; SCurve curve; };
  static constexpr double kCheck = 0.005;
  static constexpr double kQuantum = 0.020;

  static void add(Sample& s, const Leg& leg, double t) {
    auto q = leg.curve.at(t);
    for (int j = 0; j < 3; ++j) {
      s.p[j] += leg.d[j] * q.s;
      s.v[j] += leg.d[j] * q.v;
      s.a[j] += leg.d[j] * q.a;
    }
  }

  static bool feasible(Pose origin, const Leg& first, const Leg& second, double overlap,
                       double vmax, double amax, const Corridor& clear) {
    const int n = static_cast<int>(std::ceil(overlap / kCheck));
    for (int k = 0; k <= n; ++k) {
      const double t = overlap * k / n;
      Sample q;
      add(q, first, first.curve.duration() - overlap + t);
      add(q, second, t);
      const auto& [vx, vy, w] = q.v;
      const auto& [ax, ay, alpha] = q.a;
      const double speed = std::hypot(vx, vy);
      if (speed > vmax + 1e-8 || speed + radius * std::abs(w) > wheel_speed + 1e-8 ||
          std::abs(w) > yaw_rate || std::hypot(ax, ay) > amax + 1e-8 ||
          std::abs(alpha) > yaw_accel + 1e-8) return false;
      // Check each wheel's steering rate in the rotating chassis frame.
      const double theta = origin.yaw + q.p[2];
      const double c = std::cos(theta), s = std::sin(theta);
      const double u = vx*c + vy*s, v = vy*c - vx*s;
      const double du = ax*c + ay*s + w*v, dv = ay*c - ax*s - w*u;
      for (const auto& [x, y] : kModulePositions) {
        const double a = u - w*y, b = v + w*x;
        if (std::abs(a*(dv + alpha*x) - b*(du - alpha*y)) > 6.0*(a*a + b*b) + 1e-8)
          return false;
      }
      if (clear && !clear(origin.x + q.p[0], origin.y + q.p[1], vx, vy)) return false;
    }
    return true;
  }

  void schedule(double vmax, double amax, const Corridor& clear) {
    struct Node { int ticks, saved, parent; };
    std::vector<std::vector<Node>> dp(legs_.size());
    dp[0].push_back({0, 0, -1});
    Pose origin = start_;
    for (std::size_t i = 1; i < legs_.size(); ++i) {
      const auto& prev = legs_[i-1];
      const auto& next = legs_[i];
      const double limit = std::min(prev.curve.duration(), next.curve.duration());
      for (int t = 1; t*kQuantum < limit; ++t) {
        int index = -1, best = -1;
        for (std::size_t j = 0; j < dp[i-1].size(); ++j) {
          const auto& parent = dp[i-1][j];
          if ((t + parent.ticks)*kQuantum <= prev.curve.duration() && parent.saved > best) {
            index = static_cast<int>(j);
            best = parent.saved;
          }
        }
        if (index >= 0 && feasible(origin, prev, next, t*kQuantum, vmax, amax, clear))
          dp[i].push_back({t, best + t, index});
      }
      if (dp[i].empty()) throw Infeasible("no feasible moving corner");
      origin.x += prev.d[0];
      origin.y += prev.d[1];
      origin.yaw += prev.d[2];
    }
    const auto& end = dp.back();
    auto index = std::max_element(end.begin(), end.end(),
        [](const Node& a, const Node& b) { return a.saved < b.saved; }) - end.begin();
    for (std::size_t i = legs_.size() - 1; i > 0; --i) {
      const auto& choice = dp[i][index];
      legs_[i].start = legs_[i-1].curve.duration() - choice.ticks * kQuantum;
      index = choice.parent;
    }
    for (std::size_t i = 1; i < legs_.size(); ++i) legs_[i].start += legs_[i-1].start;
  }

  std::vector<Leg> legs_;
  Pose start_{};
  double duration_{};
};

}  // namespace haru27_navigation
