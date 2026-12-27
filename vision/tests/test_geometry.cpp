// Spec for geometry (step-9): error measures, DLT triangulation against
// cv::triangulatePoints, the normalized 8-point algorithm against the
// epipolar constraint and cv::findFundamentalMat, the Sampson error and the
// relative-pose refinement. Written first (the last two after the first
// EuRoC run, before their implementation).
#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>
#include <random>

#include "learn_slam/geometry.hpp"

using namespace learn_slam::vision;

namespace {
struct Pair {
  Mat3 R;
  Vec3 t;
  std::vector<Vec3> X;
  std::vector<Vec2> x1, x2;  // normalized
};
Pair scene(int n, bool planar, std::uint32_t seed) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(-1, 1);
  Pair p;
  p.R = Eigen::AngleAxisd(10 * M_PI / 180, Vec3(0.2, 1, 0.1).normalized()).toRotationMatrix();
  p.t = Vec3(0.5, 0.05, 0.1);
  for (int i = 0; i < n; ++i) {
    const Vec3 X = planar ? Vec3(3 * u(rng), 2 * u(rng), 6.0) : Vec3(3 * u(rng), 2 * u(rng), 6 + 2 * u(rng));
    const Vec3 X2 = p.R * X + p.t;
    p.X.push_back(X);
    p.x1.push_back(X.hnormalized());
    p.x2.push_back(X2.hnormalized());
  }
  return p;
}
}  // namespace

TEST(Geometry, ErrorMeasures) {
  const Mat3 R = Eigen::AngleAxisd(0.3, Vec3::UnitZ()).toRotationMatrix();
  EXPECT_NEAR(rotation_error_deg(R, Mat3::Identity()), 0.3 * 180 / M_PI, 1e-9);
  EXPECT_NEAR(rotation_error_deg(R, R), 0.0, 1e-6);
  EXPECT_NEAR(direction_error_deg(Vec3(1, 0, 0), Vec3(2, 0, 0)), 0.0, 1e-9);
  EXPECT_NEAR(direction_error_deg(Vec3(1, 0, 0), Vec3(0, 3, 0)), 90.0, 1e-9);
  EXPECT_NEAR(direction_error_deg(Vec3(1, 0, 0), Vec3(-1, 0, 0)), 180.0, 1e-9);  // the sign counts
}

TEST(Geometry, TriangulationMatchesTheTruthAndOpenCV) {
  const Pair p = scene(50, false, 1);
  Mat34 P1 = Mat34::Zero(), P2;
  P1.leftCols<3>().setIdentity();
  P2 << p.R, p.t;
  cv::Mat cP1, cP2;
  cv::eigen2cv(P1, cP1);
  cv::eigen2cv(P2, cP2);
  std::vector<cv::Point2d> a, b;
  for (int i = 0; i < 50; ++i) a.emplace_back(p.x1[i].x(), p.x1[i].y()), b.emplace_back(p.x2[i].x(), p.x2[i].y());
  cv::Mat X4;
  cv::triangulatePoints(cP1, cP2, a, b, X4);
  X4.convertTo(X4, CV_64F);
  for (int i = 0; i < 50; ++i) {
    const Vec3 X = triangulate_dlt(P1, P2, p.x1[i], p.x2[i]);
    EXPECT_LT((X - p.X[i]).norm(), 1e-9 * p.X[i].norm());
    const Vec3 ref(X4.at<double>(0, i) / X4.at<double>(3, i), X4.at<double>(1, i) / X4.at<double>(3, i),
                   X4.at<double>(2, i) / X4.at<double>(3, i));
    EXPECT_LT((X - ref).norm(), 1e-6 * ref.norm());
  }
}

TEST(Geometry, EightPointSatisfiesTheEpipolarConstraint) {
  const Pair p = scene(40, false, 2);
  const EightPoint e = eight_point(p.x1, p.x2);
  for (int i = 0; i < 40; ++i) EXPECT_LT(std::abs(p.x2[i].homogeneous().dot(e.F * p.x1[i].homogeneous())), 1e-12);
  EXPECT_NEAR(e.F.norm(), 1.0, 1e-12);
  Eigen::JacobiSVD<Mat3> svd(e.F);
  EXPECT_LT(svd.singularValues()(2), 1e-12);  // rank 2
  // noise-free calibrated points: F is the essential matrix [t]x R up to scale and sign
  Mat3 tx;
  tx << 0, -p.t.z(), p.t.y(), p.t.z(), 0, -p.t.x(), -p.t.y(), p.t.x(), 0;
  Mat3 E = tx * p.R;
  E /= E.norm();
  EXPECT_LT(std::min((e.F - E).norm(), (e.F + E).norm()), 1e-9);
  // one clear null direction: the 9th singular value is 0, the 8th is not
  EXPECT_LT(e.singular_values(8), 1e-12 * e.singular_values(0));
  EXPECT_GT(e.singular_values(7), 1e-6 * e.singular_values(0));
}

TEST(Geometry, EightPointMatchesOpenCV) {
  const Pair p = scene(60, false, 3);
  std::vector<cv::Point2d> a, b;
  for (int i = 0; i < 60; ++i) a.emplace_back(p.x1[i].x(), p.x1[i].y()), b.emplace_back(p.x2[i].x(), p.x2[i].y());
  cv::Mat Fcv = cv::findFundamentalMat(a, b, cv::FM_8POINT);
  Mat3 F;
  cv::cv2eigen(Fcv, F);
  F /= F.norm();
  const Mat3 mine = eight_point(p.x1, p.x2).F;
  EXPECT_LT(std::min((mine - F).norm(), (mine + F).norm()), 1e-6);
}

TEST(Geometry, EightPointOnAPlaneHasMoreThanOneNullDirection) {
  // coplanar points: the 8-point system loses rank (Hartley & Zisserman 11.9)
  const Pair p = scene(40, true, 4);
  const EightPoint e = eight_point(p.x1, p.x2);
  ASSERT_GT(e.singular_values(0), 0.1);  // the system itself is not zero
  EXPECT_LT(e.singular_values(8), 1e-10 * e.singular_values(0));
  EXPECT_LT(e.singular_values(7), 1e-10 * e.singular_values(0));
  EXPECT_LT(e.singular_values(6), 1e-10 * e.singular_values(0));
}

TEST(Geometry, EightPointNeedsEightPoints) {
  const Pair p = scene(7, false, 5);
  EXPECT_THROW(eight_point(p.x1, p.x2), std::invalid_argument);
  std::vector<Vec2> shorter(p.x2.begin(), p.x2.end() - 1);
  const Pair q = scene(9, false, 5);
  EXPECT_THROW(eight_point(q.x1, std::vector<Vec2>(q.x2.begin(), q.x2.end() - 1)), std::invalid_argument);
}

TEST(Geometry, SampsonErrorIsTheFirstOrderDistance) {
  const Pair p = scene(20, false, 7);
  for (size_t i = 0; i < p.x1.size(); ++i) EXPECT_NEAR(sampson_error(p.R, p.t, p.x1[i], p.x2[i]), 0.0, 1e-12);
  // move x2 by d along the normal of its epipolar line: the error is |d|
  // (exactly, to first order in d, since x1 sits on its own epipolar line)
  const Mat3 E = (Mat3() << 0, -p.t.z(), p.t.y(), p.t.z(), 0, -p.t.x(), -p.t.y(), p.t.x(), 0).finished() * p.R;
  const Vec3 l = E * p.x1[0].homogeneous();
  const Vec2 n = l.head<2>().normalized();
  for (double d : {1e-4, -1e-4, 1e-3}) {
    const double e = sampson_error(p.R, p.t, p.x1[0], p.x2[0] + d * n);
    const Vec3 l1 = E.transpose() * (p.x2[0] + d * n).homogeneous();
    // Sampson divides by the norm over both images' gradients
    const double expect = d * l.head<2>().norm() / std::sqrt(l.head<2>().squaredNorm() + l1.head<2>().squaredNorm());
    EXPECT_NEAR(std::abs(e), std::abs(expect), 1e-3 * std::abs(d));
  }
  // invariant to the scale of t
  EXPECT_NEAR(sampson_error(p.R, 3 * p.t, p.x1[0], p.x2[0] + 1e-3 * n), sampson_error(p.R, p.t, p.x1[0], p.x2[0] + 1e-3 * n),
              1e-12);
}

TEST(Geometry, RefineRelativePoseRecoversTheMotion) {
  const Pair p = scene(100, false, 8);
  // start 2 degrees and 10 degrees off
  Mat3 R = Eigen::AngleAxisd(2 * M_PI / 180, Vec3(1, 2, 3).normalized()).toRotationMatrix() * p.R;
  Vec3 t = (p.t.normalized() + 0.18 * p.t.normalized().unitOrthogonal()).normalized();
  const double ss = refine_relative_pose(&R, &t, p.x1, p.x2);
  EXPECT_LT(ss, 1e-20);
  EXPECT_LT(rotation_error_deg(R, p.R), 1e-6);
  EXPECT_LT(direction_error_deg(t, p.t), 1e-6);
  EXPECT_NEAR(t.norm(), 1.0, 1e-12);
}

TEST(Geometry, RefineRelativePoseLowersTheSampsonCost) {
  // 1 px of noise at f = 458: the refined cost is no higher than the true pose's
  Pair p = scene(200, false, 9);
  std::mt19937 rng(9);
  std::normal_distribution<double> noise(0, 1.0 / 458);
  for (auto& x : p.x2) x += Vec2(noise(rng), noise(rng));
  auto cost = [&](const Mat3& R, const Vec3& t) {
    double s = 0;
    for (size_t i = 0; i < p.x1.size(); ++i) s += std::pow(sampson_error(R, t, p.x1[i], p.x2[i]), 2);
    return s;
  };
  Mat3 R = p.R;
  Vec3 t = p.t.normalized();
  const double ss = refine_relative_pose(&R, &t, p.x1, p.x2);
  EXPECT_GT(cost(p.R, p.t), 0.0);
  EXPECT_LE(ss, cost(p.R, p.t));
  EXPECT_NEAR(ss, cost(R, t), 1e-15);
  EXPECT_LT(rotation_error_deg(R, p.R), 0.5);
  EXPECT_LT(direction_error_deg(t, p.t), 5.0);
}

TEST(Geometry, RefineRelativePoseNeedsFivePoints) {
  // self-review: fewer correspondences than the 5 degrees of freedom cannot
  // be refined; say so instead of returning the input unchanged
  const Pair p = scene(4, false, 10);
  Mat3 R = p.R;
  Vec3 t = p.t;
  EXPECT_THROW(refine_relative_pose(&R, &t, p.x1, p.x2), std::invalid_argument);
}
