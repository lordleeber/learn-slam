// geometry.cpp — error measures, DLT triangulation, normalized 8-point (step-9).
#include "learn_slam/geometry.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace learn_slam::vision {

double rotation_error_deg(const Mat3& R, const Mat3& R_true) {
  const double c = std::clamp(((R.transpose() * R_true).trace() - 1) / 2, -1.0, 1.0);
  // acos loses precision near 0: use atan2 with the axis part (as step-6 does)
  const Mat3 D = R.transpose() * R_true;
  const double s = 0.5 * Vec3(D(2, 1) - D(1, 2), D(0, 2) - D(2, 0), D(1, 0) - D(0, 1)).norm();
  return std::atan2(s, c) * 180 / M_PI;
}

double direction_error_deg(const Vec3& t, const Vec3& t_true) {
  const double n = t.norm() * t_true.norm();
  if (!(n > 0)) return std::nan("");
  return std::atan2(t.cross(t_true).norm(), t.dot(t_true)) * 180 / M_PI;
}

Vec3 triangulate_dlt(const Mat34& P1, const Mat34& P2, const Vec2& x1, const Vec2& x2) {
  // x cross (P X) = 0: two rows per view
  Eigen::Matrix4d A;
  A.row(0) = x1.x() * P1.row(2) - P1.row(0);
  A.row(1) = x1.y() * P1.row(2) - P1.row(1);
  A.row(2) = x2.x() * P2.row(2) - P2.row(0);
  A.row(3) = x2.y() * P2.row(2) - P2.row(1);
  // scale each row: with exact data the solution does not change; with noise
  // this is a slightly different least-squares problem from the unscaled one
  // (cv::triangulatePoints), so the two differ most for far, low-parallax points
  for (int i = 0; i < 4; ++i) A.row(i) /= A.row(i).norm();
  const Eigen::JacobiSVD<Eigen::Matrix4d> svd(A, Eigen::ComputeFullV);
  const Eigen::Vector4d X = svd.matrixV().col(3);
  return X.head<3>() / X(3);
}

namespace {
// Hartley normalisation: centroid to 0, mean distance sqrt(2)
Mat3 normaliser(const std::vector<Vec2>& x) {
  Vec2 m = Vec2::Zero();
  for (const Vec2& p : x) m += p;
  m /= x.size();
  double d = 0;
  for (const Vec2& p : x) d += (p - m).norm();
  d /= x.size();
  const double s = std::sqrt(2.0) / d;
  Mat3 T;
  T << s, 0, -s * m.x(), 0, s, -s * m.y(), 0, 0, 1;
  return T;
}
}  // namespace

EightPoint eight_point(const std::vector<Vec2>& x1, const std::vector<Vec2>& x2) {
  if (x1.size() != x2.size()) throw std::invalid_argument("eight_point: x1 and x2 differ in size");
  if (x1.size() < 8) throw std::invalid_argument("eight_point: needs at least 8 correspondences");
  const Mat3 T1 = normaliser(x1), T2 = normaliser(x2);
  const int n = static_cast<int>(x1.size());
  Eigen::MatrixXd A(n, 9);
  for (int i = 0; i < n; ++i) {
    const Vec3 a = T1 * x1[i].homogeneous(), b = T2 * x2[i].homogeneous();
    // x2^T F x1 = sum_jk b_j F_jk a_k: row-major F
    for (int j = 0; j < 3; ++j)
      for (int k = 0; k < 3; ++k) A(i, 3 * j + k) = b(j) * a(k);
  }
  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeFullV);
  EightPoint r;
  r.singular_values.setZero();
  const Eigen::VectorXd sv = svd.singularValues();
  for (int i = 0; i < std::min<int>(9, sv.size()); ++i) r.singular_values(i) = sv(i);
  const Eigen::Matrix<double, 9, 1> f = svd.matrixV().col(8);
  Mat3 F;
  F << f(0), f(1), f(2), f(3), f(4), f(5), f(6), f(7), f(8);
  // the closest rank-2 matrix
  // dynamic size: GCC 13 warns (maybe-uninitialized, a false positive) on the fixed 3x3 SVD here
  Eigen::JacobiSVD<Eigen::MatrixXd> s2(Eigen::MatrixXd(F), Eigen::ComputeFullU | Eigen::ComputeFullV);
  Vec3 d = s2.singularValues();
  d(2) = 0;
  F = s2.matrixU() * d.asDiagonal() * s2.matrixV().transpose();
  F = T2.transpose() * F * T1;  // undo the normalisation
  r.F = F / F.norm();
  return r;
}

namespace {
Mat3 skew(const Vec3& v) {
  Mat3 m;
  m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return m;
}
Mat3 exp_so3(const Vec3& w) {
  const double th = w.norm();
  if (th < 1e-12) return Mat3::Identity() + skew(w);
  return Eigen::AngleAxisd(th, w / th).toRotationMatrix();
}
}  // namespace

double sampson_error(const Mat3& R, const Vec3& t, const Vec2& x1, const Vec2& x2) {
  const Mat3 E = skew(t.normalized()) * R;
  const Vec3 a = x1.homogeneous(), b = x2.homogeneous();
  const Vec3 Ea = E * a, Etb = E.transpose() * b;
  const double d = Ea.head<2>().squaredNorm() + Etb.head<2>().squaredNorm();
  return d > 0 ? b.dot(Ea) / std::sqrt(d) : 0.0;
}

double refine_relative_pose(Mat3* R, Vec3* t, const std::vector<Vec2>& x1, const std::vector<Vec2>& x2,
                            int max_iterations) {
  if (x1.size() != x2.size()) throw std::invalid_argument("refine_relative_pose: x1 and x2 differ in size");
  if (x1.size() < 5) throw std::invalid_argument("refine_relative_pose: needs at least 5 correspondences");
  *t = t->normalized();
  const size_t n = x1.size();
  // R <- exp(w) R, t <- normalize(t + a u + b v) with u, v spanning the tangent plane
  auto residuals = [&](const Mat3& Rc, const Vec3& tc) {
    Eigen::VectorXd r(n);
    for (size_t i = 0; i < n; ++i) r(i) = sampson_error(Rc, tc, x1[i], x2[i]);
    return r;
  };
  Eigen::VectorXd r = residuals(*R, *t);
  double cost = r.squaredNorm();
  double lambda = 1e-6;
  for (int it = 0; it < max_iterations; ++it) {
    const Vec3 u = t->unitOrthogonal(), v = t->cross(u);
    auto apply = [&](const Eigen::Matrix<double, 5, 1>& d, Mat3* Rn, Vec3* tn) {
      *Rn = exp_so3(d.head<3>()) * *R;
      *tn = (*t + d(3) * u + d(4) * v).normalized();
    };
    // central differences: the residuals are smooth and cheap
    Eigen::MatrixXd J(n, 5);
    for (int k = 0; k < 5; ++k) {
      Eigen::Matrix<double, 5, 1> d = Eigen::Matrix<double, 5, 1>::Zero();
      const double h = 1e-6;
      Mat3 Rp, Rm;
      Vec3 tp, tm;
      d(k) = h;
      apply(d, &Rp, &tp);
      d(k) = -h;
      apply(d, &Rm, &tm);
      J.col(k) = (residuals(Rp, tp) - residuals(Rm, tm)) / (2 * h);
    }
    const Eigen::Matrix<double, 5, 5> H = J.transpose() * J;
    const Eigen::Matrix<double, 5, 1> g = J.transpose() * r;
    bool stepped = false;
    for (int tries = 0; tries < 10 && !stepped; ++tries) {  // Levenberg-Marquardt damping
      Eigen::Matrix<double, 5, 5> A = H;
      // additive as well as multiplicative, so a zero diagonal (a direction
      // the points do not observe) is damped too
      A.diagonal() = A.diagonal() * (1 + lambda) + Eigen::Matrix<double, 5, 1>::Constant(lambda * std::max(H.diagonal().maxCoeff(), 1e-30));
      const Eigen::Matrix<double, 5, 1> dx = -A.ldlt().solve(g);
      Mat3 Rn;
      Vec3 tn;
      apply(dx, &Rn, &tn);
      const Eigen::VectorXd rn = residuals(Rn, tn);
      if (rn.squaredNorm() <= cost) {
        const double drop = cost - rn.squaredNorm();
        *R = Rn, *t = tn, r = rn, cost = rn.squaredNorm(), lambda = std::max(lambda / 10, 1e-12);
        stepped = true;
        if (dx.norm() < 1e-12 || drop <= 1e-15 * cost) return cost;
      } else {
        lambda *= 10;
      }
    }
    if (!stepped) break;
  }
  return cost;
}

}  // namespace learn_slam::vision
