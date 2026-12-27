// two_view.hpp — step-9: two-view geometry on real images and on synthetic
// scenes built to be degenerate.
//
// Real images: ORB features, ratio-test matching, undistortion by hand,
// 5-point essential matrix with RANSAC (OpenCV), R, t (recoverPose),
// triangulation by hand (DLT, checked against OpenCV), then PnP of a third
// frame against the triangulated points. Convention X2 = R X1 + t, |t| = 1.
#pragma once
#include <Eigen/Core>
#include <cstdint>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

#include "learn_slam/camera.hpp"
#include "learn_slam/geometry.hpp"

namespace learn_slam::vision {

struct TwoView {
  int keypoints1 = 0, keypoints2 = 0, matches = 0, inliers = 0;
  Mat3 R = Mat3::Identity();   // after refine_relative_pose on the inliers
  Vec3 t = Vec3::Zero();
  Mat3 R_ransac = Mat3::Identity();  // straight from the essential matrix (MAGSAC) + recoverPose
  Vec3 t_ransac = Vec3::Zero();
  std::vector<Vec3> points;     // triangulated, camera-1 frame, units of |t|
  double dlt_vs_opencv = 0;     // max |DLT - cv::triangulatePoints| over the points (relative to depth)
  bool pnp_ok = false;
  int pnp_matches = 0, pnp_inliers = 0;
  Mat3 R13 = Mat3::Identity();  // frame 3 from frame 1: X3 = R13 X1 + t13 (t13 in units of |t|)
  Vec3 t13 = Vec3::Zero();
};
// Throws std::runtime_error when there are too few matches for the essential matrix.
TwoView two_view(const cv::Mat& gray1, const cv::Mat& gray2, const cv::Mat& gray3, const Camera& cam);

enum class Scene { General, PureRotation, Planar };
const char* scene_name(Scene s);

struct ModelResult {
  double rotation_error_deg = 0, direction_error_deg = 0;
  int inliers = 0;
};
struct Degeneracy {
  Scene scene;
  int points = 0;
  ModelResult essential5;   // cv::findEssentialMat (5-point, RANSAC) + recoverPose
  ModelResult eight;        // eight_point() on all points, normalized coordinates, + recoverPose
  Eigen::Matrix<double, 9, 1> eight_singular_values;
  double homography_rms_px = 0;           // transfer error of cv::findHomography (least squares)
  double homography_rotation_error_deg = 0;  // R from K^-1 H K (meaningful for pure rotation)
  // H decomposed into (R, t, n) (cv::decomposeHomographyMat), the candidates
  // that keep every point in front of both cameras, and the best of them
  int homography_candidates = 0;
  double homography_decomp_rotation_error_deg = 0, homography_decomp_direction_error_deg = 0;
};
// Synthetic scene: n points, 0.5 px-scale pixel noise (noise_px), cameras with
// the given intrinsics (no distortion). General: points in a box 4-8 m deep,
// camera 2 moved 0.5 m and turned 10 deg; PureRotation: turned only; Planar:
// points on one plane 6 m away, moved and turned as General.
Degeneracy degeneracy(Scene s, int n, double noise_px, std::uint32_t seed, const Camera& cam);

}  // namespace learn_slam::vision
