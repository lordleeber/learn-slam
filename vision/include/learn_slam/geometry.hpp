// geometry.hpp — step-9: two-view geometry pieces written by hand.
// Relative pose convention: X2 = R X1 + t (camera-2 coordinates of a point
// given in camera-1 coordinates), so E = [t]x R and x2^T E x1 = 0 for
// normalized coordinates.
#pragma once
#include <Eigen/Core>
#include <vector>

#include "learn_slam/camera.hpp"

namespace learn_slam::vision {

using Mat34 = Eigen::Matrix<double, 3, 4>;

double rotation_error_deg(const Mat3& R, const Mat3& R_true);   // angle of R^T R_true
double direction_error_deg(const Vec3& t, const Vec3& t_true);  // angle between the two directions

// Linear (DLT) triangulation of one point seen at x1, x2 (normalized coordinates
// when P1, P2 are [R|t] without K; pixels when they include K).
Vec3 triangulate_dlt(const Mat34& P1, const Mat34& P2, const Vec2& x1, const Vec2& x2);

struct EightPoint {
  Mat3 F;                                       // rank 2, |F|_F = 1, x2^T F x1 = 0
  Eigen::Matrix<double, 9, 1> singular_values;  // of the normalized 8-point system, descending
};
// Normalized 8-point (Hartley): needs >= 8 correspondences, throws std::invalid_argument otherwise.
EightPoint eight_point(const std::vector<Vec2>& x1, const std::vector<Vec2>& x2);

// Sampson error of the correspondence x1 <-> x2 (normalized coordinates) under
// E = [t]x R: the first-order distance to the nearest pair that satisfies
// x2^T E x1 = 0 (Hartley & Zisserman 11.4.3), signed.
double sampson_error(const Mat3& R, const Vec3& t, const Vec2& x1, const Vec2& x2);
// Gauss-Newton on the 5 degrees of freedom of (R, t/|t|) minimizing the sum of
// squared Sampson errors over the given correspondences (the inliers). t comes
// back with |t| = 1. Returns the final sum of squares. Needs >= 5
// correspondences (throws std::invalid_argument otherwise).
double refine_relative_pose(Mat3* R, Vec3* t, const std::vector<Vec2>& x1, const std::vector<Vec2>& x2,
                            int max_iterations = 30);

}  // namespace learn_slam::vision
