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
  // scale each row: the solution does not change and the SVD is better conditioned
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
  Eigen::JacobiSVD<Mat3> s2(F, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Vec3 d = s2.singularValues();
  d(2) = 0;
  F = s2.matrixU() * d.asDiagonal() * s2.matrixV().transpose();
  F = T2.transpose() * F * T1;  // undo the normalisation
  r.F = F / F.norm();
  return r;
}

}  // namespace learn_slam::vision
