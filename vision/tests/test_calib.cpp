// Spec for calib (step-9): board geometry, detection on a rendered board,
// calibration recovering a known camera from synthetic corners, and the
// reprojection errors. Written first.
#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <random>

#include "learn_slam/calib.hpp"

using namespace learn_slam::vision;

namespace {
Checkerboard euroc_board() {
  Checkerboard b;
  b.rows = 7, b.cols = 6, b.row_spacing = b.col_spacing = 0.06;
  return b;
}
Camera truth_cam() {
  Camera c;
  c.fx = 458, c.fy = 457, c.cx = 367, c.cy = 248;
  c.k1 = -0.28, c.k2 = 0.074, c.p1 = 0.0002, c.p2 = 0.00002;
  return c;
}
// board poses that look at the board from different angles, 0.6-1.2 m away
std::vector<Eigen::Isometry3d> poses(int n, std::uint32_t seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(-1, 1);
  std::vector<Eigen::Isometry3d> T;
  for (int i = 0; i < n; ++i) {
    Eigen::Isometry3d P = Eigen::Isometry3d::Identity();
    P.linear() = (Eigen::AngleAxisd(0.4 * u(rng), Vec3::UnitX()) * Eigen::AngleAxisd(0.4 * u(rng), Vec3::UnitY()) *
                  Eigen::AngleAxisd(0.3 * u(rng), Vec3::UnitZ()))
                     .toRotationMatrix();
    P.translation() = Vec3(-0.15 + 0.15 * u(rng), -0.18 + 0.1 * u(rng), 0.9 + 0.3 * u(rng));
    T.push_back(P);
  }
  return T;
}
}  // namespace

TEST(Calib, BoardPointsAreRowMajorWithColsFastest) {
  const auto P = board_points(euroc_board());
  ASSERT_EQ(P.size(), 42u);
  EXPECT_LT((P[0] - Vec3(0, 0, 0)).norm(), 1e-15);
  EXPECT_LT((P[1] - Vec3(0.06, 0, 0)).norm(), 1e-15);
  EXPECT_LT((P[6] - Vec3(0, 0.06, 0)).norm(), 1e-15);
  EXPECT_LT((P[41] - Vec3(0.30, 0.36, 0)).norm(), 1e-12);
}

TEST(Calib, DetectsARenderedBoard) {
  // a 7 x 8 square board (6 x 7 internal corners), 40 px squares, on white
  const int s = 40, ox = 100, oy = 60;
  cv::Mat img(480, 752, CV_8UC1, cv::Scalar(255));
  for (int r = 0; r < 8; ++r)
    for (int c = 0; c < 7; ++c)
      if ((r + c) % 2 == 0) cv::rectangle(img, cv::Rect(ox + c * s, oy + r * s, s, s), cv::Scalar(0), cv::FILLED);
  cv::GaussianBlur(img, img, cv::Size(3, 3), 0.8);
  Corners corners;
  ASSERT_TRUE(detect_board(img, euroc_board(), &corners));
  ASSERT_EQ(corners.size(), 42u);
  // every corner is a square vertex, within 0.1 px. OpenCV puts pixel centres
  // on integers, so the edge between pixel columns 139 and 140 is at x = 139.5:
  // a vertex drawn at column ox + k s sits at ox + k s - 0.5.
  for (const Vec2& p : corners) {
    const double fx = (p.x() - ox + 0.5) / s, fy = (p.y() - oy + 0.5) / s;
    EXPECT_NEAR(fx, std::round(fx), 0.1 / s) << p.transpose();
    EXPECT_NEAR(fy, std::round(fy), 0.1 / s) << p.transpose();
  }
  cv::Mat blank(480, 752, CV_8UC1, cv::Scalar(128));
  EXPECT_FALSE(detect_board(blank, euroc_board(), &corners));
}

TEST(Calib, RecoversAKnownCameraFromSyntheticCorners) {
  const Checkerboard b = euroc_board();
  const Camera c = truth_cam();
  const auto T = poses(30, 1);
  std::mt19937 rng(2);
  std::normal_distribution<double> n(0, 0.1);  // 0.1 px corner noise
  std::vector<Corners> frames;
  for (const auto& P : T) {
    Corners f;
    for (const Vec3& X : board_points(b)) f.push_back(project(c, P * X) + Vec2(n(rng), n(rng)));
    frames.push_back(f);
  }
  const Calibration cal = calibrate(frames, b, 752, 480);
  EXPECT_NEAR(cal.camera.fx, c.fx, 2.0);
  EXPECT_NEAR(cal.camera.fy, c.fy, 2.0);
  EXPECT_NEAR(cal.camera.cx, c.cx, 2.0);
  EXPECT_NEAR(cal.camera.cy, c.cy, 2.0);
  EXPECT_NEAR(cal.camera.k1, c.k1, 0.02);
  ASSERT_EQ(cal.T_CB.size(), T.size());
  const std::vector<double> e = reprojection_errors(cal.camera, b, frames, cal.T_CB);
  ASSERT_EQ(e.size(), 30u * 42u);
  double mean = 0, sq = 0;
  for (double v : e) mean += v, sq += v * v;
  mean /= e.size();
  // 2D Gaussian noise of 0.1 px per axis: mean error ~ 0.1 sqrt(pi/2) = 0.125 (a little less after the fit)
  EXPECT_GT(mean, 0.08);
  EXPECT_LT(mean, 0.14);
  // the RMS OpenCV reports is the same quantity as ours, squared-mean
  EXPECT_NEAR(std::sqrt(sq / e.size()), cal.rms_opencv, 1e-6);
  // a frame left out: its pose from board_pose() reprojects as well
  const Eigen::Isometry3d P = board_pose(cal.camera, b, frames[0]);
  const auto e0 = reprojection_errors(cal.camera, b, {frames[0]}, {P});
  double m0 = 0;
  for (double v : e0) m0 += v;
  EXPECT_LT(m0 / e0.size(), 0.2);
}

TEST(Calib, ReprojectionErrorsUseThisCameraModel) {
  const Checkerboard b = euroc_board();
  const Camera c = truth_cam();
  const Eigen::Isometry3d P = poses(1, 3)[0];
  Corners f;
  for (const Vec3& X : board_points(b)) f.push_back(project(c, P * X));
  ASSERT_EQ(f.size(), 42u);
  f[5] += Vec2(3, 4);  // one 5-pixel error
  const auto e = reprojection_errors(c, b, {f}, {P});
  ASSERT_EQ(e.size(), 42u);
  EXPECT_NEAR(e[5], 5.0, 1e-9);
  EXPECT_LT(e[4], 1e-9);
  EXPECT_THROW(reprojection_errors(c, b, {f}, {}), std::invalid_argument);
}
