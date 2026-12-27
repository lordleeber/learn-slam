// lie_naive — why lie.cpp has its near-0 and near-pi branches (step-6
// chapter). Prints, for the textbook formulas evaluated as written in
// double, the error against a long-double reference:
//   1. Log by theta = acos((tr R - 1)/2), phi = theta / sin(theta) * vee(R),
//      near pi, against lie.cpp's Log (the rotation vector put in is the truth);
//   2. the coefficients (1 - cos t)/t^2 and (t - sin t)/t^3 near 0, relative
//      error against the same expressions in long double with their series.
// Usage: lie_naive
#include <algorithm>
#include <cmath>
#include <cstdio>

#include "learn_slam/lie.hpp"

using namespace learn_slam;

static Vec3 naive_log(const Mat3& R) {
  const double c = std::max(-1.0, std::min(1.0, (R.trace() - 1) / 2));
  const double t = std::acos(c);
  const Vec3 w = so3::vee(R);
  return t < 1e-300 ? w : Vec3(w * (t / std::sin(t)));
}

// reference coefficients: long-double series (|t| <= 0.1 here)
static long double refB(long double t) {
  long double s = 0, term = 0.5L, x = t * t;
  for (int k = 0; k < 12; ++k) { s += term; term *= -x / ((2 * k + 3) * (2 * k + 4)); }
  return s;
}
static long double refC(long double t) {
  long double s = 0, term = 1.0L / 6, x = t * t;
  for (int k = 0; k < 12; ++k) { s += term; term *= -x / ((2 * k + 4) * (2 * k + 5)); }
  return s;
}

int main() {
  const Vec3 axis = Vec3(0.3, -0.4, 0.5).normalized();
  std::printf("Log near pi: |Log(Exp(phi)) - phi|, |phi| = pi - d\n");
  std::printf("  %-8s %-12s %-12s\n", "d", "acos formula", "lie.cpp");
  for (double d : {1e-2, 1e-4, 1e-6, 1e-8, 1e-10, 1e-12}) {
    const Vec3 phi = axis * (M_PI - d);
    const Mat3 R = so3::Exp(phi);
    std::printf("  %-8.0e %-12.2e %-12.2e\n", d, (naive_log(R) - phi).norm(), (so3::Log(R) - phi).norm());
  }
  std::printf("coefficients near 0, relative error of the formula as written in double\n");
  std::printf("  %-8s %-16s %-16s\n", "t", "(1-cos t)/t^2", "(t-sin t)/t^3");
  for (double t : {1e-1, 1e-2, 1e-3, 1e-4, 1e-6, 1e-8}) {
    const double b = (1 - std::cos(t)) / (t * t), c = (t - std::sin(t)) / (t * t * t);
    std::printf("  %-8.0e %-16.1e %-16.1e\n", t, (double)std::fabs((b - refB(t)) / refB(t)),
                (double)std::fabs((c - refC(t)) / refC(t)));
  }
  return 0;
}
