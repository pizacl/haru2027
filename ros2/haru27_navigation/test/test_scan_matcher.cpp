#include <haru27_navigation/scan_matcher.hpp>

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
using haru27_navigation::Pose;
using haru27_navigation::ScanMatcher;
using haru27_navigation::ScanPoint;

void check(double actual, double expected, const char* label, double tolerance = 1e-10) {
  if (!std::isfinite(actual) || std::abs(actual - expected) > tolerance) {
    std::cerr << label << ": expected " << expected << ", got " << actual << '\n';
    throw std::runtime_error("scan matcher check failed");
  }
}

void test_jacobian() {
  // World point (1, 0.2) is 2 mm past the wall. Yaw lever arm is 0.4 m
  // from the chassis center, not 0.3 m from the translated beam origin.
  const ScanMatcher matcher({{0.998, 1, 0.998, -1}});
  const auto eq = matcher.linearize({0.3, -0.2, std::acos(-1.0) / 2},
                                    {{0.4, -0.7, 0.1, -0.25}});
  check(eq.inliers, 1, "single tilted ray");
  check(eq.rms, 0.002, "normal residual");
  const double j[] = {1, 0, -0.4};
  for (int a = 0; a < 3; ++a) {
    check(eq.htr[a], 0.002 * j[a], "positive J^T r");
    for (int b = 0; b < 3; ++b) check(eq.hth[3 * a + b], j[a] * j[b], "J^T J");
  }
  const ScanMatcher diagonal({{0, 2, 2, 0}});
  const auto tilted = diagonal.linearize({}, {{1.5, 0.5}});
  check(tilted.hth[1], 0.5, "non-axis-aligned line xy");
  check(tilted.hth[5], 0.5, "non-axis-aligned line yaw");
}

void test_visibility() {
  // Deliberately list the hidden face first. The return from behind the
  // blocker cannot match that face, even with zero point-to-line residual.
  const ScanMatcher matcher({{2, -2, 2, 2}, {0.5, 0.3, 0.5, -0.3}, {-1, -2, -1, 2}});
  check(matcher.linearize({}, {{2, 0}}).inliers, 0, "occluded rear wall");
  check(matcher.linearize({}, {{0.5, 0}}).inliers, 1, "front wall");
  check(matcher.linearize({}, {{2, 0, 0, 0.7}}).inliers, 1, "deskewed origin clears blocker");
  check(matcher.linearize({}, {{2, 0, 0.8, 0}}).inliers, 1, "blocker behind origin");
  const ScanMatcher grazing({{0.4, 0.005, 0.6, 0.005}, {2, -1, 2, 1}});
  check(grazing.linearize({}, {{2, 0.02}}).inliers, 0, "grazing wall still occludes");
  const ScanMatcher collinear({{2, -1, 2, 1}, {0.6, 0, 0.4, 0}});
  check(collinear.linearize({}, {{2, 0}}).inliers, 0, "collinear occluder");
  const ScanMatcher timber({{1.038, 1, 1.038, -1}, {1, -1, 1, 1}});
  check(timber.linearize({}, {{1.038, 0}}).inliers, 0, "hidden side of 38 mm timber");
  check(timber.linearize({}, {{0.65, 0}, {0, 0}, {0.9, 0},
                              {std::numeric_limits<double>::quiet_NaN(), 0}}).inliers,
        0, "occluding objects and malformed returns");
}

void test_degenerate_scan() {
  const ScanMatcher corridor({{2, -3, 2, 3}, {-2, 3, -2, -3}, {0, 0, 0, 0}});
  const auto eq = corridor.linearize({0.015, 0.02, 0}, {{2, 1}, {2, -1}, {-2, 1}, {-2, -1}});
  check(eq.inliers, 4, "prior with 15 mm drift");
  check(eq.hth[0], 2, "robust weighting");
  check(eq.htr[0] / eq.hth[0], 0.015, "normal translation error");
  check(eq.hth[4], 0, "no information along corridor");
  check(eq.htr[1], 0, "no correction along corridor");
  check(eq.hth[8], 2, "observable yaw");
  const auto empty = ScanMatcher({}).linearize({}, {{1, 0}});
  check(empty.inliers, 0, "empty map");
  check(empty.rms, 0, "empty scan error");
  for (double entry : empty.hth) check(entry, 0, "empty information");
}

void test_iterated_room() {
  const ScanMatcher room({{-2, -1.5, 2, -1.5}, {2, -1.5, 2, 1.5},
                          {2, 1.5, -2, 1.5}, {-2, 1.5, -2, -1.5}});
  const Pose truth{0.24, -0.52, 0.37};
  const double c = std::cos(truth.yaw), s = std::sin(truth.yaw);
  std::vector<ScanPoint> points;
  for (int i = 0; i < 50; ++i) {
    const double f = (i - 24.5) / 25.0;
    const auto add = [&](double x, double y) {
      const double dx = x - truth.x, dy = y - truth.y;
      points.push_back({c * dx + s * dy, c * dy - s * dx, 0.07 + i * 0.001, -0.09});
    };
    const double noise = 0.002 * std::sin(1.7 * i);
    add(-2 + noise, f);
    add(2 - noise, f);
    add(1.5 * f, 1.5 + noise);
    add(1.5 * f, -1.5 - noise);
    points.push_back({0.4, f * 0.5});  // foreground object
  }
  Pose pose{truth.x + 0.020, truth.y - 0.012, truth.yaw + 0.004};
  for (int i = 0; i < 5; ++i) {
    const auto eq = room.linearize(pose, points);
    check(eq.inliers, 200, "room inlier count");
    const auto& a = eq.hth;
    const auto& b = eq.htr;
    // Eliminate the two translation variables for this axis-aligned test map.
    const double dz = (b[2] - a[2] * b[0] / a[0] - a[5] * b[1] / a[4]) /
                      (a[8] - a[2] * a[2] / a[0] - a[5] * a[5] / a[4]);
    pose.x -= (b[0] - a[2] * dz) / a[0];
    pose.y -= (b[1] - a[5] * dz) / a[4];
    pose.yaw -= dz;
  }
  check(pose.x, truth.x, "room x", 0.0003);
  check(pose.y, truth.y, "room y", 0.0003);
  check(pose.yaw, truth.yaw, "room yaw", 0.0003);
  check(room.linearize(pose, points).rms, 0.0014, "room noise RMS", 0.0002);
}

}  // namespace

int main() {
  test_jacobian();
  test_visibility();
  test_degenerate_scan();
  test_iterated_room();
}
