// samples.hpp — the step-6 test set and the numeric checks, shared by the
// GoogleTest suite (lie_tests) and the acceptance report (lie_check).
//
// The 10,000 rotation vectors (fixed seed, so every run sees the same set):
//   general 7000: direction uniform on the sphere, |phi| uniform in [0, pi)
//   near_0  1500: |phi| = 10^u, u uniform in [-12, -2]
//   near_pi 1500: |phi| = pi - 10^u, u uniform in [-12, -2]
// plus a few exact cases (0, and four axis vectors of length pi - 1e-12: +x, +y, +z, -x).
#pragma once

#include <cmath>
#include <random>
#include <string>
#include <vector>

#include "learn_slam/lie.hpp"

namespace learn_slam::check {

struct Sample {
  Vec3 phi;
  std::string group;
};

inline Vec3 unit(std::mt19937_64& g) {
  std::normal_distribution<double> n(0.0, 1.0);
  Vec3 v(n(g), n(g), n(g));
  return v / v.norm();
}

inline std::vector<Sample> rotation_vectors(unsigned seed = 20261227) {
  std::mt19937_64 g(seed);
  std::uniform_real_distribution<double> u01(0.0, 1.0), ue(-12.0, -2.0);
  std::vector<Sample> s;
  for (int i = 0; i < 7000; ++i) s.push_back({unit(g) * (M_PI * u01(g)), "general"});
  for (int i = 0; i < 1500; ++i) s.push_back({unit(g) * std::pow(10.0, ue(g)), "near_0"});
  for (int i = 0; i < 1500; ++i) s.push_back({unit(g) * (M_PI - std::pow(10.0, ue(g))), "near_pi"});
  return s;
}

inline std::vector<Sample> exact_cases() {
  const double a = M_PI - 1e-12;
  return {{Vec3::Zero(), "zero"}, {Vec3(a, 0, 0), "axis_pi"}, {Vec3(0, a, 0), "axis_pi"},
          {Vec3(0, 0, a), "axis_pi"}, {Vec3(-a, 0, 0), "axis_pi"}};
}

// translations for SE(3): uniform in a 20 m cube
inline std::vector<Vec3> translations(size_t n, unsigned seed = 7) {
  std::mt19937_64 g(seed);
  std::uniform_real_distribution<double> u(-10.0, 10.0);
  std::vector<Vec3> t;
  for (size_t i = 0; i < n; ++i) t.emplace_back(u(g), u(g), u(g));
  return t;
}

// Central differences of the right / left Jacobian definitions, column by
// column: Jr e_i ~= Log(Exp(x)^-1 Exp(x + h e_i)) / h (central form).
inline Mat3 numeric_jr_so3(const Vec3& phi, double h = 1e-5) {
  Mat3 J;
  const Mat3 Rt = so3::Exp(phi).transpose();
  for (int i = 0; i < 3; ++i) {
    Vec3 d = Vec3::Zero();
    d(i) = h;
    J.col(i) = (so3::Log(Rt * so3::Exp(phi + d)) - so3::Log(Rt * so3::Exp(phi - d))) / (2 * h);
  }
  return J;
}
inline Mat3 numeric_jl_so3(const Vec3& phi, double h = 1e-5) {
  Mat3 J;
  const Mat3 Rt = so3::Exp(phi).transpose();
  for (int i = 0; i < 3; ++i) {
    Vec3 d = Vec3::Zero();
    d(i) = h;
    J.col(i) = (so3::Log(so3::Exp(phi + d) * Rt) - so3::Log(so3::Exp(phi - d) * Rt)) / (2 * h);
  }
  return J;
}
inline Mat6 numeric_jr_se3(const Vec6& xi, double h = 1e-5) {
  Mat6 J;
  const Mat4 Ti = se3::Inverse(se3::Exp(xi));
  for (int i = 0; i < 6; ++i) {
    Vec6 d = Vec6::Zero();
    d(i) = h;
    J.col(i) = (se3::Log(Ti * se3::Exp(xi + d)) - se3::Log(Ti * se3::Exp(xi - d))) / (2 * h);
  }
  return J;
}
inline Mat6 numeric_jl_se3(const Vec6& xi, double h = 1e-5) {
  Mat6 J;
  const Mat4 Ti = se3::Inverse(se3::Exp(xi));
  for (int i = 0; i < 6; ++i) {
    Vec6 d = Vec6::Zero();
    d(i) = h;
    J.col(i) = (se3::Log(se3::Exp(xi + d) * Ti) - se3::Log(se3::Exp(xi - d) * Ti)) / (2 * h);
  }
  return J;
}

// The matrix exponential of a 4x4 twist by its power series, in long
// double: an independent reference for SE(3) Exp (Sophus itself is off by
// up to ~1e-7 near theta = 0, see test_lie.cpp).
inline Mat4 expm_series(const Mat4& A) {
  using M4L = Eigen::Matrix<long double, 4, 4>;
  const M4L a = A.cast<long double>();
  M4L sum = M4L::Identity(), term = M4L::Identity();
  for (int k = 1; k < 80; ++k) {
    term = term * a / static_cast<long double>(k);
    sum += term;
  }
  return sum.cast<double>();
}

// relative error |A - B|_F / |B|_F
template <class M>
double rel(const M& a, const M& b) {
  return (a - b).norm() / b.norm();
}

}  // namespace learn_slam::check
