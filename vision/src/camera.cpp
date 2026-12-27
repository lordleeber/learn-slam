// camera.cpp — pinhole + radial-tangential, by hand (step-9).
#include "learn_slam/camera.hpp"

#include <Eigen/Dense>
#include <cmath>
#include <limits>

namespace learn_slam::vision {

Mat3 K(const Camera& c) {
  Mat3 k;
  k << c.fx, 0, c.cx, 0, c.fy, c.cy, 0, 0, 1;
  return k;
}

Vec2 distort(const Camera& c, const Vec2& xn) {
  const double x = xn.x(), y = xn.y(), r2 = x * x + y * y;
  const double radial = 1 + c.k1 * r2 + c.k2 * r2 * r2;
  return Vec2(x * radial + 2 * c.p1 * x * y + c.p2 * (r2 + 2 * x * x),
              y * radial + c.p1 * (r2 + 2 * y * y) + 2 * c.p2 * x * y);
}

Vec2 project(const Camera& c, const Vec3& X) {
  if (!(X.z() > 0)) return Vec2::Constant(std::numeric_limits<double>::quiet_NaN());
  const Vec2 d = distort(c, X.hnormalized());
  return Vec2(c.fx * d.x() + c.cx, c.fy * d.y() + c.cy);
}

Vec2 undistort(const Camera& c, const Vec2& px) {
  const Vec2 target((px.x() - c.cx) / c.fx, (px.y() - c.cy) / c.fy);
  Vec2 x = target;  // start from the distorted point
  for (int it = 0; it < 50; ++it) {
    // Jacobian of distort() at x, by hand
    const double u = x.x(), v = x.y(), r2 = u * u + v * v;
    const double radial = 1 + c.k1 * r2 + c.k2 * r2 * r2;
    const double dradial = c.k1 + 2 * c.k2 * r2;  // d radial / d r2
    Eigen::Matrix2d J;
    J(0, 0) = radial + u * dradial * 2 * u + 2 * c.p1 * v + c.p2 * 6 * u;
    J(0, 1) = u * dradial * 2 * v + 2 * c.p1 * u + c.p2 * 2 * v;
    J(1, 0) = v * dradial * 2 * u + c.p1 * 2 * u + 2 * c.p2 * v;
    J(1, 1) = radial + v * dradial * 2 * v + c.p1 * 6 * v + 2 * c.p2 * u;
    const Vec2 step = J.partialPivLu().solve(target - distort(c, x));
    x += step;
    if (!x.allFinite() || step.norm() < 1e-14) break;
  }
  // no undistorted point maps here (beyond the model's largest distorted
  // radius) or Gauss-Newton did not get there: say so
  if (!x.allFinite() || !((distort(c, x) - target).norm() < 1e-9)) return Vec2::Constant(std::numeric_limits<double>::quiet_NaN());
  return x;
}

}  // namespace learn_slam::vision
