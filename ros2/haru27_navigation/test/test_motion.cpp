#include <haru27_navigation/motion.hpp>

#include <cmath>
#include <stdexcept>

namespace {

using haru27_navigation::Motion;
using haru27_navigation::Trajectory;
using haru27_navigation::Pose;
using haru27_navigation::Velocity;
constexpr double kPi = 3.14159265358979323846;

void check(bool condition, const char* label) {
  if (!condition) throw std::runtime_error(label);
}

void profiles() {
  Motion motion;
  motion.plan({}, {0.5, 0, 0}, 2, 2);
  const double tj = 2.0 / Trajectory::linear_jerk;
  check(std::abs(motion.duration() - (tj + std::sqrt(tj*tj + 1))) < 1e-10,
        "S curve without cruise");
  check(std::abs(motion.reference(motion.duration()/2).x - 0.25) < 1e-10, "S curve midpoint");
  motion.plan({}, {3, 4, 0}, 2, 2);
  check(std::abs(motion.duration() - (3.5 + tj)) < 1e-10, "S curve with cruise");
  check(std::abs(motion.tangent(1.5).vy - 1.6) < 1e-10, "cruise speed");
  check(motion.reference(-0.1).x == 0 && motion.reference(10).x == 3, "endpoint clamp");

  motion.plan({0, 0, kPi - 0.1}, {0.3, 0, -kPi + 0.1}, 2, 2);
  const auto mid = motion.reference(motion.duration() / 2);
  check(std::abs(mid.x - 0.15) < 1e-10 && std::abs(mid.yaw - kPi) < 1e-10,
        "synchronized shortest yaw crossing");
  motion.plan({}, {0, 0, kPi}, 2, 2);
  check(std::abs(motion.duration() - (kPi / 4 + 0.5 + 8.0 / 60)) < 1e-10, "angular limits");
  motion.plan({}, {}, 2, 2);
  const auto stop = motion.update(0, {}, {});
  check(motion.duration() == 0 && stop.vx == 0 && stop.vy == 0 && stop.w == 0, "zero path");
}

void sprint() {
  Trajectory path;
  path.plan({}, {{20, 0, 0}}, 9.0, 7.0, {}, 70.0);
  check(std::abs(path.at(path.duration()/2).v[0] - 6.5) < 1e-8, "wheel speed cap");
  check(std::abs(path.at(0.05).a[0] - 3.5) < 1e-8, "configurable jerk");
  bool rejected = false;
  try {
    path.plan({}, {{1, 0, 0}}, 5, 4, {}, 0);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  check(rejected, "non-positive jerk");
}

void corners() {
  Trajectory path;
  // A diagonal crosses the forbidden square. The two-axis blend must fit
  // around it without a stop, reaching the exact final point at zero speed.
  auto clear = [](double x, double y, double, double) { return x > 0.7 || y < 0.3; };
  path.fastest({}, {{1,0,0}, {1,1,0}}, 2.0, 3.0, clear);
  const double middle = path.duration()/2;
  auto bend = path.at(middle);
  check(bend.p[0] < 0.999 && bend.p[1] > 0.001 && bend.v[0] > 0.1 && bend.v[1] > 0.1,
        "corner must bend and keep moving");
  auto prev = path.at(0);
  for (double t = 0.001; t < path.duration(); t += 0.001) {
    auto q = path.at(t);
    check(clear(q.p[0], q.p[1], 0, 0), "corridor");
    check(std::hypot(q.v[0], q.v[1]) < 2.0001 && std::hypot(q.a[0],q.a[1]) <= 3.0001,
          "corner speed and acceleration");
    for (int i : {0,1}) {
      check(std::abs(q.a[i] - prev.a[i]) <= Trajectory::linear_jerk * 0.001 + 1e-8,
            "bounded component jerk");
    }
    prev = q;
  }
  const auto end = path.at(path.duration());
  check(std::abs(end.p[0]-1) < 1e-10 && std::abs(end.p[1]-1) < 1e-10 &&
        std::hypot(end.v[0],end.v[1]) < 1e-10, "blend endpoint");
  const double detour = path.duration();
  path.fastest({}, {{1,0,0}, {1,1,0}}, 2.0, 3.0,
               [](double, double, double, double) { return true; });
  check(path.duration() < detour, "take a clear shortcut");
  bool rejected = false;
  try {
    path.fastest({}, {{1,0,0}}, 2.0, 3.0,
                 [](double x, double, double, double) { return x < 0.4 || x > 0.6; });
  } catch (const Trajectory::Infeasible&) {
    rejected = true;
  }
  check(rejected, "blocked path");
}

// 100 Hz measurements, with an optional blocked start, velocity lag and a
// transverse disturbance. Feed the plant velocity back, not the last command.
void track(bool disturbed) {
  Motion motion;
  Pose p{0, 0, kPi - 0.1};
  const Pose goal{1.8, -0.75, -kPi + 0.4};
  Velocity v{}, previous{};
  motion.plan(p, goal, 1.5, 2.0);
  const double alpha = disturbed ? 1.0 - std::exp(-0.01 / 0.025) : 1.0;
  for (int tick = 0; tick < 400; ++tick) {
    if (disturbed && tick == 100) p.y += 0.04;
    const auto cmd = motion.update(tick * 0.01, p, v);
    check(std::hypot(cmd.vx, cmd.vy) <= 1.5 + 1e-10 && std::abs(cmd.w) <= 4.0,
          "command speed limits");
    check(std::hypot(cmd.vx - previous.vx, cmd.vy - previous.vy) <= 0.02 + 1e-10 &&
              std::abs(cmd.w - previous.w) <= 0.08 + 1e-10,
          "command acceleration limits");
    previous = cmd;
    if (disturbed && tick < 15) continue;
    const Velocity old = v;
    v.vx += alpha * (cmd.vx - v.vx);
    v.vy += alpha * (cmd.vy - v.vy);
    v.w += alpha * (cmd.w - v.w);
    p.x += 0.005 * (old.vx + v.vx);
    p.y += 0.005 * (old.vy + v.vy);
    p.yaw = std::remainder(p.yaw + 0.005 * (old.w + v.w), 2 * kPi);
  }
  check(std::hypot(p.x - goal.x, p.y - goal.y) < 0.002, "terminal position");
  check(std::abs(std::remainder(p.yaw - goal.yaw, 2 * kPi)) < 0.003, "terminal yaw");
  check(std::hypot(v.vx, v.vy) < 0.005 && std::abs(v.w) < 0.01, "terminal velocity");
}

void replan() {
  Motion motion;
  motion.plan({}, {1, 0, 0}, 1.0, 2.0);
  const auto first = motion.update(0, {}, {});
  check(first.vx > 0 && first.vx <= 0.02000001, "initial acceleration bound");
  motion.plan({}, {0, -1, 0}, 1.0, 2.0);
  const auto changed = motion.update(0, {}, {});
  check(std::abs(changed.vx) < 1e-10 && changed.vy < 0, "discard old warm start");
}

}  // namespace

int main() {
  profiles();
  sprint();
  corners();
  track(false);
  track(true);
  replan();
}
