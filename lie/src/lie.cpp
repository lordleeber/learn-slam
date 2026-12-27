// lie.cpp — SO(3) and SE(3) by hand (ROADMAP step-6). See lie.hpp for the
// conventions. theta = |phi| throughout.
//
// Numerics. The closed forms all have the shape (something that vanishes
// like theta^k) / theta^k, so they lose digits as theta -> 0: e.g.
// (theta - sin theta) / theta^3 at theta = 1e-3 keeps only ~7 digits. Below a
// threshold each coefficient comes from its Taylor series instead (summed
// until the next term is below 1e-17). Near theta = pi, Log cannot read the
// axis from the antisymmetric part R - R^T (it is sin(theta) * axis, ~0); it
// reads it from the symmetric part instead, which is (1 - cos theta) a a^T.
#include "learn_slam/lie.hpp"

#include <cmath>

namespace learn_slam {
namespace {

// sum_k (-1)^k x^(2k) * num(k) / (2k + m)!   for x small (|x| < 0.5)
template <class Num>
double series(double x2, int m, Num num) {
  double fact = 1.0;
  for (int i = 2; i <= m; ++i) fact *= i;   // m!
  double term_pow = 1.0, sum = 0.0;
  for (int k = 0; k < 12; ++k) {
    const double t = (k % 2 ? -1.0 : 1.0) * term_pow * num(k) / fact;
    sum += t;
    if (std::abs(t) < 1e-17 * std::abs(sum)) break;
    term_pow *= x2;
    fact *= (2 * k + m + 1) * (2 * k + m + 2);
  }
  return sum;
}
auto one = [](int) { return 1.0; };

constexpr double kSmall = 0.25;   // below: Taylor series

// A = sin(t)/t, B = (1 - cos t)/t^2, C = (t - sin t)/t^3
double coefA(double t) { return t < kSmall ? series(t * t, 1, one) : std::sin(t) / t; }
double coefB(double t) { return t < kSmall ? series(t * t, 2, one) : (1 - std::cos(t)) / (t * t); }
double coefC(double t) { return t < kSmall ? series(t * t, 3, one) : (t - std::sin(t)) / (t * t * t); }
// D = 1/t^2 - (1 + cos t)/(2 t sin t) = 1/t^2 - cot(t/2)/(2t): the inverse
// Jacobian's coefficient. Series from x cot x (Bernoulli numbers):
// 1/12 + t^2/720 + t^4/30240 + t^6/1209600 + t^8/47900160.
double coefD(double t) {
  if (t < kSmall) {
    const double x = t * t;
    return 1.0 / 12 + x * (1.0 / 720 + x * (1.0 / 30240 + x * (1.0 / 1209600 + x / 47900160.0)));
  }
  return 1 / (t * t) - 1 / (2 * t * std::tan(t / 2));
}
// SE(3) Q matrix coefficients (Barfoot):
//   E = (t^2 + 2 cos t - 2) / (2 t^4) = sum (-1)^k t^2k / (2k+4)!
//   F = (2t - 3 sin t + t cos t) / (2 t^5) = sum (-1)^k (k+1) t^2k / (2k+5)!
double coefE(double t) {
  return t < kSmall ? series(t * t, 4, one) : (t * t + 2 * std::cos(t) - 2) / (2 * t * t * t * t);
}
double coefF(double t) {
  return t < kSmall ? series(t * t, 5, [](int k) { return k + 1.0; })
                    : (2 * t - 3 * std::sin(t) + t * std::cos(t)) / (2 * std::pow(t, 5));
}

}  // namespace

namespace so3 {

Mat3 hat(const Vec3& v) {
  Mat3 m;
  m << 0, -v(2), v(1),
       v(2), 0, -v(0),
       -v(1), v(0), 0;
  return m;
}

Vec3 vee(const Mat3& m) {
  return Vec3(m(2, 1) - m(1, 2), m(0, 2) - m(2, 0), m(1, 0) - m(0, 1)) / 2;
}

Mat3 Exp(const Vec3& phi) {
  const double t = phi.norm();
  const Mat3 K = hat(phi);
  return Mat3::Identity() + coefA(t) * K + coefB(t) * K * K;
}

Vec3 Log(const Mat3& R) {
  // w = vee of the antisymmetric part = sin(theta) * axis
  const Vec3 w = vee(R);
  const double s = w.norm();
  const double c = (R.trace() - 1) / 2;
  const double t = std::atan2(s, c);   // in [0, pi], accurate for every theta
  if (t < kSmall) return w / coefA(t);         // theta / sin(theta) by series near 0
  if (t < M_PI - 0.25) return w * (t / s);
  // Near pi: (R + R^T)/2 = cos(t) I + (1 - cos t) a a^T. Take the column of
  // B = (R + R^T)/2 - cos(t) I with the largest diagonal (well away from 0),
  // normalise it, and give it the sign of w (w = sin(t) a, sin(t) > 0).
  const Mat3 B = (R + R.transpose()) / 2 - c * Mat3::Identity();
  int i;
  B.diagonal().maxCoeff(&i);
  Vec3 a = B.col(i) / std::sqrt(B(i, i) * (1 - c));
  a.normalize();
  if (a.dot(w) < 0) a = -a;
  return t * a;
}

Mat3 Adj(const Mat3& R) { return R; }

Mat3 Jr(const Vec3& phi) {
  const double t = phi.norm();
  const Mat3 K = hat(phi);
  return Mat3::Identity() - coefB(t) * K + coefC(t) * K * K;
}

Mat3 Jl(const Vec3& phi) { return Jr(-phi); }

Mat3 JrInv(const Vec3& phi) {
  const double t = phi.norm();
  const Mat3 K = hat(phi);
  return Mat3::Identity() + K / 2 + coefD(t) * K * K;
}

Mat3 JlInv(const Vec3& phi) { return JrInv(-phi); }

}  // namespace so3

namespace se3 {
namespace {
// Barfoot's Q(rho, phi): the upper-right block of the SE(3) left Jacobian
Mat3 Q(const Vec3& rho, const Vec3& phi) {
  const double t = phi.norm();
  const Mat3 P = so3::hat(phi), Rh = so3::hat(rho);
  const Mat3 PR = P * Rh, RP = Rh * P, PRP = P * Rh * P;
  return Rh / 2 + coefC(t) * (PR + RP + PRP) + coefE(t) * (P * PR + RP * P - 3 * PRP) +
         coefF(t) * (PRP * P + P * PRP);
}
}  // namespace

Mat4 hat(const Vec6& xi) {
  Mat4 m = Mat4::Zero();
  m.topLeftCorner<3, 3>() = so3::hat(xi.tail<3>());
  m.topRightCorner<3, 1>() = xi.head<3>();
  return m;
}

Vec6 vee(const Mat4& m) {
  Vec6 xi;
  xi << m.topRightCorner<3, 1>(), so3::vee(m.topLeftCorner<3, 3>());
  return xi;
}

Mat4 Exp(const Vec6& xi) {
  const Vec3 rho = xi.head<3>(), phi = xi.tail<3>();
  Mat4 T = Mat4::Identity();
  T.topLeftCorner<3, 3>() = so3::Exp(phi);
  T.topRightCorner<3, 1>() = so3::Jl(phi) * rho;   // V = Jl(phi)
  return T;
}

Vec6 Log(const Mat4& T) {
  const Vec3 phi = so3::Log(T.topLeftCorner<3, 3>());
  Vec6 xi;
  xi << so3::JlInv(phi) * T.topRightCorner<3, 1>(), phi;
  return xi;
}

Mat4 Inverse(const Mat4& T) {
  Mat4 Ti = Mat4::Identity();
  const Mat3 Rt = T.topLeftCorner<3, 3>().transpose();
  Ti.topLeftCorner<3, 3>() = Rt;
  Ti.topRightCorner<3, 1>() = -Rt * T.topRightCorner<3, 1>();
  return Ti;
}

Mat6 Adj(const Mat4& T) {
  const Mat3 R = T.topLeftCorner<3, 3>();
  Mat6 A = Mat6::Zero();
  A.topLeftCorner<3, 3>() = R;
  A.topRightCorner<3, 3>() = so3::hat(T.topRightCorner<3, 1>()) * R;
  A.bottomRightCorner<3, 3>() = R;
  return A;
}

Mat6 Jl(const Vec6& xi) {
  const Vec3 rho = xi.head<3>(), phi = xi.tail<3>();
  const Mat3 J = so3::Jl(phi);
  Mat6 M = Mat6::Zero();
  M.topLeftCorner<3, 3>() = J;
  M.topRightCorner<3, 3>() = Q(rho, phi);
  M.bottomRightCorner<3, 3>() = J;
  return M;
}

Mat6 Jr(const Vec6& xi) { return Jl(-xi); }

Mat6 JlInv(const Vec6& xi) {
  const Vec3 rho = xi.head<3>(), phi = xi.tail<3>();
  const Mat3 Ji = so3::JlInv(phi);
  Mat6 M = Mat6::Zero();
  M.topLeftCorner<3, 3>() = Ji;
  M.topRightCorner<3, 3>() = -Ji * Q(rho, phi) * Ji;
  M.bottomRightCorner<3, 3>() = Ji;
  return M;
}

Mat6 JrInv(const Vec6& xi) { return JlInv(-xi); }

}  // namespace se3
}  // namespace learn_slam
