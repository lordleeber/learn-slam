// Spec for camera (step-9): the radial-tangential model against OpenCV's
// projectPoints / undistortPoints, which implement the same model. Written first.
#include <gtest/gtest.h>

#include <opencv2/calib3d.hpp>
#include <random>

#include "learn_slam/camera.hpp"

using namespace learn_slam::vision;

namespace {
// EuRoC MH_01 cam0 (sensor.yaml)
Camera euroc() {
  Camera c;
  c.fx = 458.654, c.fy = 457.296, c.cx = 367.215, c.cy = 248.375;
  c.k1 = -0.28340811, c.k2 = 0.07395907, c.p1 = 0.00019359, c.p2 = 1.76187114e-05;
  return c;
}
cv::Mat cvK(const Camera& c) { return (cv::Mat_<double>(3, 3) << c.fx, 0, c.cx, 0, c.fy, c.cy, 0, 0, 1); }
cv::Mat cvD(const Camera& c) { return (cv::Mat_<double>(1, 4) << c.k1, c.k2, c.p1, c.p2); }
}  // namespace

TEST(Camera, KMatrix) {
  const Mat3 k = K(euroc());
  EXPECT_DOUBLE_EQ(k(0, 0), 458.654);
  EXPECT_DOUBLE_EQ(k(1, 1), 457.296);
  EXPECT_DOUBLE_EQ(k(0, 2), 367.215);
  EXPECT_DOUBLE_EQ(k(1, 2), 248.375);
  EXPECT_DOUBLE_EQ(k(2, 2), 1.0);
  EXPECT_DOUBLE_EQ(k(0, 1), 0.0);
}

TEST(Camera, ProjectionMatchesOpenCV) {
  const Camera c = euroc();
  std::mt19937 rng(9);
  std::uniform_real_distribution<double> u(-1, 1);
  std::vector<cv::Point3d> X;
  std::vector<Vec3> mine;
  for (int i = 0; i < 500; ++i) {
    const Vec3 p(2.0 * u(rng), 1.3 * u(rng), 2.0 + 3.0 * (u(rng) + 1));  // inside the 752 x 480 image
    X.emplace_back(p.x(), p.y(), p.z());
    mine.push_back(p);
  }
  std::vector<cv::Point2d> ref;
  cv::projectPoints(X, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), cvK(c), cvD(c), ref);
  for (size_t i = 0; i < X.size(); ++i) {
    const Vec2 p = project(c, mine[i]);
    EXPECT_NEAR(p.x(), ref[i].x, 1e-9);
    EXPECT_NEAR(p.y(), ref[i].y, 1e-9);
  }
  EXPECT_TRUE(std::isnan(project(c, Vec3(0, 0, -1)).x()));
}

TEST(Camera, UndistortInvertsDistortion) {
  const Camera c = euroc();
  for (double x = -0.7; x <= 0.7; x += 0.07)
    for (double y = -0.5; y <= 0.5; y += 0.05) {
      const Vec2 xn(x, y);
      const Vec2 px = project(c, Vec3(x, y, 1.0));
      EXPECT_LT((undistort(c, px) - xn).norm(), 1e-12) << x << " " << y;
    }
}

TEST(Camera, UndistortMatchesOpenCV) {
  const Camera c = euroc();
  std::vector<cv::Point2d> px, ref;
  for (int u = 10; u < 752; u += 37)
    for (int v = 10; v < 480; v += 31) px.emplace_back(u, v);
  // OpenCV iterates a fixed number of times by default: ask for a tight criterion
  cv::undistortPoints(px, ref, cvK(c), cvD(c), cv::noArray(), cv::noArray(),
                      cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 100, 1e-15));
  for (size_t i = 0; i < px.size(); ++i) {
    const Vec2 m = undistort(c, Vec2(px[i].x, px[i].y));
    EXPECT_NEAR(m.x(), ref[i].x, 1e-9) << px[i];
    EXPECT_NEAR(m.y(), ref[i].y, 1e-9) << px[i];
  }
}

TEST(Camera, UndistortReportsAPixelWithNoInverse) {
  // self-review: with k1 = -0.5 the distorted radius r (1 - 0.5 r^2) never
  // exceeds 0.544, so a pixel at distorted radius 0.8 has no undistorted
  // point; undistort() says so with NaN instead of returning the last iterate
  Camera c;
  c.fx = c.fy = 400, c.cx = 320, c.cy = 240, c.k1 = -0.5;
  const Vec2 bad = undistort(c, Vec2(320 + 400 * 0.8, 240));
  EXPECT_TRUE(std::isnan(bad.x()) && std::isnan(bad.y())) << bad.transpose();
  const Vec2 ok = undistort(c, Vec2(320 + 400 * 0.3, 240));
  EXPECT_NEAR((distort(c, ok) - Vec2(0.3, 0)).norm(), 0.0, 1e-12);
}
