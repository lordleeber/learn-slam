// camera.hpp — step-9: pinhole camera with radial-tangential distortion, by hand.
//
// The model EuRoC's sensor.yaml and OpenCV both use (coefficients k1, k2, p1, p2):
//   x_n = (X/Z, Y/Z), r^2 = |x_n|^2
//   x_d = x_n (1 + k1 r^2 + k2 r^4) + [2 p1 x y + p2 (r^2 + 2 x^2); p1 (r^2 + 2 y^2) + 2 p2 x y]
//   pixel = (fx x_d + cx, fy y_d + cy)
#pragma once
#include <Eigen/Core>

namespace learn_slam::vision {

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;

struct Camera {
  double fx = 1, fy = 1, cx = 0, cy = 0;
  double k1 = 0, k2 = 0, p1 = 0, p2 = 0;
};

Mat3 K(const Camera& c);
Vec2 distort(const Camera& c, const Vec2& xn);    // normalized -> distorted normalized
Vec2 project(const Camera& c, const Vec3& Xc);    // camera frame -> pixel; NaN when Z <= 0
// pixel -> undistorted normalized coordinates: Gauss-Newton on distort(),
// from the distorted point, until the step is below 1e-14 (at most 50 steps).
// NaN when it ends more than 1e-9 from the pixel (no inverse there, or no convergence).
Vec2 undistort(const Camera& c, const Vec2& pixel);

}  // namespace learn_slam::vision
