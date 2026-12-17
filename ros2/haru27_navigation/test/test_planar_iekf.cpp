#include <haru27_navigation/planar_iekf.hpp>
#include <haru27_navigation/deskew.hpp>

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {
using haru27_navigation::PlanarIekf;
using haru27_navigation::Pose;
using haru27_navigation::ScanPoint;
using haru27_navigation::Velocity;

void require(bool ok, const char* label) {
  if (!ok) throw std::runtime_error(label);
}

void check(double value, double expected, double tolerance, const char* label) {
  if (!std::isfinite(value) || std::abs(value - expected) > tolerance) {
    std::cerr << label << ": expected " << expected << ", got " << value << '\n';
    throw std::runtime_error("planar iEKF check failed");
  }
}

void test_single_wall_information() {
  PlanarIekf filter({{2, -2, 2, 2}});
  constexpr double x0 = 0.004, y0 = -0.013;
  filter.reset({x0, y0, 0});
  const auto prior = filter.variances();
  for (int i = 0; i < 3; ++i) check(prior[i], 0.004 * 0.004, 1e-13, "initial variance");
  // Symmetric beams cancel the x/yaw cross term. Every residual stays below
  // 5 mm, so all weights are one and a scalar Bayesian update is exact.
  std::vector<ScanPoint> points;
  double sum_y2 = 0;
  for (int i = 1; i <= 40; ++i) {
    const double y = 0.03 * i;
    points.push_back({2, y, 0, y});
    points.push_back({2, -y, 0, -y});
    sum_y2 += 2 * y * y;
  }
  const auto update = filter.correct(points);
  require(update.accepted && update.iterations > 1, "expected iterated correction");
  require(update.inliers == static_cast<int>(points.size()), "single wall inlier count");
  const auto posterior = filter.variances();
  constexpr double noise2 = 0.010 * 0.010;
  // A common range offset cannot be averaged away on one normal wall.
  const double var_x = 1 / (1 / prior[0] + 1 / (prior[8] + noise2 / points.size()));
  const double var_yaw = 1 / (1 / prior[2] + sum_y2 / noise2);
  check(posterior[0], var_x, 1e-12, "each beam counted once in x");
  check(posterior[2], var_yaw, 1e-12, "each beam counted once in yaw");
  check(filter.pose().x, x0 * var_x / prior[0], 1e-9, "prior retained in iterated mean");
  check(posterior[1], prior[1], 1e-12, "wall tangent variance unchanged");
  check(filter.pose().y, y0, 1e-10, "wall tangent position unchanged");
  for (int i = 3; i < 8; ++i) check(posterior[i], prior[i], 1e-12, "uncoupled state variance");
}

void test_room_and_rejected_scan() {
  PlanarIekf filter({{-2, -2, 2, -2}, {2, -2, 2, 2}, {2, 2, -2, 2}, {-2, 2, -2, -2}});
  const Pose truth{0.38, -0.27, 0.41};
  const double c = std::cos(truth.yaw), s = std::sin(truth.yaw);
  std::vector<ScanPoint> points;
  for (int i = 0; i < 50; ++i) {
    const auto add = [&](double x, double y) {
      const double dx = x - truth.x, dy = y - truth.y;
      points.push_back({c * dx + s * dy, c * dy - s * dx, 0.12, -0.06});
    };
    const double f = (i - 24.5) * 0.060, noise = 0.0015 * std::sin(1.7 * i);
    add(2 + noise, f);
    add(-2 - noise, f);
    add(f, 2 - noise);
    add(f, -2 + noise);
    points.push_back({0.5, 0.2 * f});  // unknown foreground object
  }
  filter.reset({truth.x + 0.012, truth.y - 0.009, truth.yaw + 0.004});
  const auto result = filter.correct(points);
  require(result.accepted && result.iterations > 1, "room correction");
  require(result.inliers == 200 && result.rms < 0.002, "reject foreground and fit noisy walls");
  const auto p = filter.pose();
  check(p.x, truth.x, 0.001, "corrected map x");
  check(p.y, truth.y, 0.001, "corrected map y");
  check(p.yaw, truth.yaw, 0.0005, "corrected yaw");
  const auto before = filter.variances();
  require(!filter.correct({}).accepted, "empty scan rejected");
  require(!filter.correct(std::vector<ScanPoint>(50, {0.2, 0.1})).accepted,
          "foreground-only scan rejected");
  check(filter.pose().x, p.x, 1e-12, "rejection preserves pose");
  require(filter.variances() == before, "rejection preserves covariance");
}

void test_moving_scan_and_range_offset() {
  // Observe the facing walls during 70 mm of travel and simultaneous yaw.
  // Every beam originates at the rear-offset lens at a different time.
  haru27_navigation::Sweep sweep;
  constexpr double bias = .008;
  for (int i = 0; i < 240; ++i) {
    const double t = i / 239.;
    const Pose p{.070*t, .020*t, .075*t};
    const double ox = p.x - .32*std::cos(p.yaw), oy = p.y - .32*std::sin(p.yaw);
    const double dx = (i < 120 ? -2. : 2.) - ox, dy = (i % 120 - 60)*.025 - oy;
    sweep.add(p, -.32, 0, std::atan2(dy, dx) - p.yaw, std::hypot(dx, dy) + bias);
  }
  const Pose end{.070, .020, .075};
  const auto& points = sweep.finish(end);
  require(std::hypot(points.front().ox - points.back().ox,
                     points.front().oy - points.back().oy) > .06, "ray origins preserved");
  PlanarIekf filter({{-2, -2, -2, 2}, {2, -2, 2, 2}});
  filter.reset({end.x + .008, end.y, end.yaw + .002});
  const auto update = filter.correct(points);
  require(update.accepted && update.inliers == 240, "both walls visible");
  check(filter.pose().x, end.x, .0004, "deskewed position");
  check(filter.pose().yaw, end.yaw, .0003, "deskewed yaw");
  check(filter.range_bias(), bias, .0002, "estimated common range bias");
  filter.reset(end);
  check(filter.range_bias(), 0, 1e-12, "reset range bias");
}

void test_closing_scan_mask() {
  const std::vector<haru27_navigation::Segment2> walls{{-2, -2, -2, 2}, {2, -2, 2, 2}};
  PlanarIekf recorded(walls), plain(walls);
  const Pose prior{0.012, 0, 0};
  recorded.reset(prior);
  plain.reset(prior);
  std::vector<ScanPoint> points{{0.3, 0}, {2.030, 0}};
  for (int i = -30; i <= 30; ++i) {
    points.push_back({-2, 0.04 * i});
    points.push_back({2, 0.04 * i});
  }
  std::vector<std::uint8_t> mask;
  haru27_navigation::ScanMatcher(walls).linearize(prior, points, 0, &mask);
  require(mask[1] == 0, "42 mm initial residual must be rejected");
  const auto update = recorded.correct(points, &mask);
  const auto baseline = plain.correct(points);
  require(update.accepted && update.iterations > 1 && mask.size() == points.size(),
          "one flag per return in an iterated scan");
  require(mask[0] == 0 && mask[1] == 1, "mask reflects the closing associations");
  int count = 0;
  for (const auto flag : mask) count += flag;
  require(count == update.inliers && count == baseline.inliers, "mask matches scan report");
  require(plain.variances() == recorded.variances() && plain.pose().x == recorded.pose().x &&
          plain.range_bias() == recorded.range_bias(), "recording leaves posterior unchanged");
  recorded.correct({}, &mask);
  require(mask.empty(), "a new scan clears previous flags");
}

void test_prediction_and_reset() {
  PlanarIekf filter({});
  const Pose start{0.13, -0.8, std::acos(-1.0) / 2};
  filter.reset(start, 10);
  const auto initial = filter.variances();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  filter.predict(9, 2, 3, 4);
  filter.predict(10, 2, 3, 4);
  filter.predict(nan, 2, 3, 4);
  filter.predict(10.001, nan, 0, 0);
  require(filter.variances() == initial, "invalid IMU samples ignored");
  for (int i = 1; i <= 100; ++i) filter.predict(10 + 0.002 * i, 0.5, 0, 0);
  check(filter.body_velocity().vx, 0.10, 1e-9, "integrated body acceleration");
  check(filter.pose().x, start.x, 1e-10, "body acceleration rotated to map");
  check(filter.pose().y, start.y + 0.01, 1e-8, "integrated position");
  check(filter.pose(0.005).y, start.y + 0.0105, 1e-8, "constant velocity extrapolation");
  const auto p = filter.pose();
  const auto cov = filter.variances();
  filter.predict(10.199, 3, -2, 1);
  check(filter.pose().y, p.y, 1e-12, "stale timestamp ignored");
  require(filter.variances() == cov, "stale prediction preserves covariance");
  filter.predict(10.202, 0, 0, 0.7);
  check(filter.pose().yaw, start.yaw + 0.0014, 1e-9, "integrated yaw rate");
  filter.reset({}, 0);
  require(filter.variances() == initial, "reset covariance");
  check(filter.pose().yaw, 0, 1e-12, "reset heading");
  check(filter.body_velocity().vx, 0, 1e-12, "reset velocity");
  check(filter.body_velocity().w, 0, 1e-12, "reset gyro");
  filter.predict(0.002, 1, 0, 0);
  check(filter.body_velocity().vx, 0.002, 1e-10, "reset clock");
}

void test_wheel_feedback() {
  PlanarIekf clean({}), slipping({});
  const Pose start{0, 0, std::acos(-1.0) / 2};
  clean.reset(start);
  slipping.reset(start);
  const auto prior = clean.variances();
  const Velocity encoder{0.5, -0.2, 0};
  clean.wheels(encoder, 0.0);
  slipping.wheels(encoder, 0.4);
  const auto v = clean.body_velocity();
  require(v.vx > 0 && v.vx <= 0.5 && v.vy < 0 && v.vy >= -0.2, "wheel feedback direction");
  require(clean.variances()[3] < prior[3] && clean.variances()[4] < prior[4],
          "wheel observation reduces velocity uncertainty");
  require(slipping.body_velocity().vx < v.vx && slipping.variances()[4] > clean.variances()[4],
          "slipping encoders have lower influence");
  clean.predict(0.002, 0, 0, 0);
  check(clean.pose().x, -0.002 * v.vy, 1e-9, "wheel velocity in map x");
  check(clean.pose().y, 0.002 * v.vx, 1e-9, "wheel velocity in map y");
}

}  // namespace

int main() {
  test_single_wall_information();
  test_room_and_rejected_scan();
  test_moving_scan_and_range_offset();
  test_closing_scan_mask();
  test_prediction_and_reset();
  test_wheel_feedback();
}
