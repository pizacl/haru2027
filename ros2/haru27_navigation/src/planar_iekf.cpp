#include <haru27_navigation/planar_iekf.hpp>

#include <Eigen/Cholesky>
#include <Eigen/Core>

#include <cmath>
#include <utility>

namespace haru27_navigation {
namespace {
using Matrix = Eigen::Matrix<double, 9, 9>;
using State = Eigen::Matrix<double, 9, 1>;
using Eigen::Vector2d;
using Eigen::Matrix2d;
Matrix2d rotation(double angle) {
  const double c = std::cos(angle), s = std::sin(angle);
  Matrix2d r;
  r << c, -s, s, c;
  return r;
}
Matrix symmetric(const Matrix& p) { return 0.5 * (p + p.transpose()); }
}  // namespace

struct PlanarIekf::Impl {
  explicit Impl(std::vector<Segment2> walls) : matcher(std::move(walls)) {}
  ScanMatcher matcher;
  State x;
  Matrix p;
  double time{}, gyro{}, acceleration{};
};

PlanarIekf::PlanarIekf(std::vector<Segment2> walls)
    : impl_(std::make_unique<Impl>(std::move(walls))) { reset({}); }
PlanarIekf::~PlanarIekf() = default;

void PlanarIekf::reset(Pose start, double time) {
  auto& f = *impl_;
  f.time = time;
  f.gyro = 0;
  f.acceleration = 0;
  f.x << start.x, start.y, start.yaw, 0, 0, 0, 0, 0, 0;
  State sd;
  sd << .004, .004, .004, .003, .003, .04, .04, .003, .010;
  f.p = sd.cwiseAbs2().asDiagonal();
}

void PlanarIekf::predict(double time, double ax, double ay, double wz) {
  auto& f = *impl_;
  const double dt = time - f.time;
  if (!(dt > 0) || !std::isfinite(dt) || !std::isfinite(ax) ||
      !std::isfinite(ay) || !std::isfinite(wz)) return;
  f.time = time;
  f.gyro = wz;
  auto& x = f.x;
  const double angle = (wz - x[7]) * dt;
  const Matrix2d r = rotation(x[2] + .5 * angle);
  const Vector2d a = r * (Vector2d(ax, ay) - x.segment<2>(5));
  f.acceleration = a.norm();
  const Vector2d da(-a.y(), a.x());
  const double half_dt2 = .5 * dt * dt;
  x.head<2>() += dt * x.segment<2>(3) + half_dt2 * a;
  x[2] += angle;
  x.segment<2>(3) += dt * a;

  Matrix F = Matrix::Identity();
  F.block<2, 2>(0, 3) = dt * Matrix2d::Identity();
  F.block<2, 1>(0, 2) = half_dt2 * da;
  F.block<2, 1>(3, 2) = dt * da;
  F.block<2, 2>(0, 5) = -half_dt2 * r;
  F.block<2, 2>(3, 5) = -dt * r;
  F(2, 7) = -dt;
  F.block<2, 1>(0, 7) = -.5 * dt * half_dt2 * da;
  F.block<2, 1>(3, 7) = -half_dt2 * da;

  // Continuous white acceleration, gyro noise and bias random walks.
  // Small independent position noise covers residual planar model errors.
  constexpr double qa = .007 * .007;
  Matrix p = F * f.p * F.transpose();
  for (int i : {0, 1}) {
    p(i, i) += dt * (1e-6 + qa * dt * dt / 3.);
    p(i + 3, i) += qa * half_dt2;
    p(i, i + 3) += qa * half_dt2;
    p(i + 3, i + 3) += qa * dt;
    p(i + 5, i + 5) += 4e-6 * dt;
  }
  p(2, 2) += 1e-6 * dt;
  p(7, 7) += 1e-8 * dt;
  p(8, 8) += 1e-10 * dt;
  f.p = symmetric(p);
}

void PlanarIekf::wheels(Velocity body, double residual_mps) {
  if (!std::isfinite(body.vx) || !std::isfinite(body.vy) ||
      !std::isfinite(residual_mps) || residual_mps < 0) return;
  auto& f = *impl_;
  const Matrix2d rt = rotation(-f.x[2]);
  const Vector2d predicted = rt * f.x.segment<2>(3);
  const Vector2d innovation = Vector2d(body.vx, body.vy) - predicted;
  Eigen::Matrix<double, 2, 9> h = Eigen::Matrix<double, 2, 9>::Zero();
  h.col(2) << predicted.y(), -predicted.x();
  h.block<2, 2>(0, 3) = rt;
  // Wheel disagreement indicates local slip. A large common-mode deviation
  // from inertial prediction can also indicate slip on all four wheels.
  // The biggest longitudinal slip is during acceleration and braking.
  const double sd = .006 + .010 * f.acceleration + .015 * predicted.norm() +
                    4 * residual_mps + innovation.norm();
  const Matrix2d noise = Matrix2d::Identity() * (sd * sd);
  const Matrix2d s = h * f.p * h.transpose() + noise;
  const Eigen::Matrix<double, 9, 2> gain = s.ldlt().solve(h * f.p).transpose();
  f.x += gain * innovation;
  const Matrix m = Matrix::Identity() - gain * h;
  f.p = symmetric(m * f.p * m.transpose() + gain * noise * gain.transpose());
}

ScanUpdate PlanarIekf::correct(const std::vector<ScanPoint>& points,
                               std::vector<std::uint8_t>* inliers) {
  auto& f = *impl_;
  ScanUpdate update;
  const State prior = f.x;
  const Eigen::LDLT<Matrix> decomposition(f.p);
  if (decomposition.info() != Eigen::Success || !decomposition.isPositive()) {
    if (inliers) inliers->assign(points.size(), 0);
    return update;
  }
  const Matrix precision = decomposition.solve(Matrix::Identity());
  constexpr double weight = 1 / (.010 * .010);
  State iterate = prior;
  // Solve in the 9-dimensional state space. Never count one scan multiple
  // times by feeding a posterior back as the prior while relinearizing.
  for (int i = 1; i <= 6; ++i) {
    const auto eq = f.matcher.linearize({iterate[0], iterate[1], iterate[2]}, points, iterate[8],
                                        inliers);
    update = {false, i, eq.inliers, eq.rms};
    if (eq.inliers < 10) return update;
    Matrix information = precision;
    State gradient = precision * (iterate - prior);
    gradient[8] += weight * eq.btr;
    information(8, 8) += weight * eq.btb;
    for (int row = 0; row < 3; ++row) {
      information(row, 8) += weight * eq.htb[row];
      information(8, row) += weight * eq.htb[row];
      gradient[row] += weight * eq.htr[row];
      for (int col = 0; col < 3; ++col)
        information(row, col) += weight * eq.hth[3 * row + col];
    }
    const Eigen::LDLT<Matrix> ldlt(information);
    if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) return update;
    const State correction = ldlt.solve(gradient);
    iterate -= correction;
    if (!iterate.allFinite() || (iterate - prior).head<2>().norm() > .08 ||
        std::abs(iterate[2] - prior[2]) > .06) return update;
    if ((correction.head<3>().lpNorm<Eigen::Infinity>() < 1e-6 &&
         std::abs(correction[8]) < 1e-6) || i == 6) {
      const Matrix posterior = ldlt.solve(Matrix::Identity());
      if (!posterior.allFinite()) return update;
      f.p = symmetric(posterior);
      f.x = iterate;
      update.accepted = true;
      return update;
    }
  }
  return update;
}

Pose PlanarIekf::pose(double dt) const {
  const auto& x = impl_->x;
  return {x[0] + dt*x[3], x[1] + dt*x[4], x[2] + dt*(impl_->gyro - x[7])};
}

Velocity PlanarIekf::body_velocity() const {
  const auto& x = impl_->x;
  const Vector2d v = rotation(-x[2]) * x.segment<2>(3);
  return {v.x(), v.y(), impl_->gyro - x[7]};
}

double PlanarIekf::time() const { return impl_->time; }

double PlanarIekf::range_bias() const { return impl_->x[8]; }

std::array<double, 9> PlanarIekf::variances() const {
  std::array<double, 9> out;
  for (int i = 0; i < 9; ++i) out[i] = impl_->p(i, i);
  return out;
}

}  // namespace haru27_navigation
