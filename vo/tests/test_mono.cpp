// Spec for mono (step-12): two-view triangulation, then the monocular
// tracker on a rendered scene with depth (two textured planes) and a known
// motion: it initialises only once there is parallax, its trajectory has
// the right shape up to one scale, and it reports a lost frame. Written first.
#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <opencv2/core/eigen.hpp>
#include <opencv2/imgproc.hpp>

#include "learn_slam/mono.hpp"

using namespace learn_slam::vo;

namespace {
constexpr double kF = 400, kCx = 320, kCy = 240;
constexpr int kW = 640, kH = 480;

// two textured planes facing the camera: a far one (z = 8, everywhere) and a
// near one (z = 3, a 2.4 m square), the near one drawn over the far one
struct Scene {
  cv::Mat far_tex, near_tex;
  Scene() {
    far_tex = cv::Mat(2048, 2048, CV_8U), near_tex = cv::Mat(1024, 1024, CV_8U);
    cv::RNG rng(11);
    rng.fill(far_tex, cv::RNG::UNIFORM, 0, 256);
    rng.fill(near_tex, cv::RNG::UNIFORM, 0, 256);
    for (cv::Mat* t : {&far_tex, &near_tex}) {
      cv::GaussianBlur(*t, *t, cv::Size(0, 0), 2.0);
      cv::normalize(*t, *t, 0, 255, cv::NORM_MINMAX);
    }
  }
  static cv::Mat homography(const Eigen::Isometry3d& T_c_w, double Z, double px_per_m, int tex) {
    Eigen::Matrix3d K;
    K << kF, 0, kCx, 0, kF, kCy, 0, 0, 1;
    const Eigen::Matrix3d R = T_c_w.rotation();
    Eigen::Matrix3d M;
    M.col(0) = R.col(0), M.col(1) = R.col(1), M.col(2) = R.col(2) * Z + T_c_w.translation();
    Eigen::Matrix3d A;
    A << px_per_m, 0, tex / 2.0, 0, px_per_m, tex / 2.0, 0, 0, 1;
    cv::Mat H;
    const Eigen::Matrix3d He = K * M * A.inverse();
    cv::eigen2cv(He, H);
    return H;
  }
  cv::Mat render(const Eigen::Isometry3d& T_w_c) const {
    const Eigen::Isometry3d T_c_w = T_w_c.inverse();
    cv::Mat out, nearimg, mask;
    cv::warpPerspective(far_tex, out, homography(T_c_w, 8.0, 150, 2048), cv::Size(kW, kH), cv::INTER_LINEAR,
                        cv::BORDER_CONSTANT, 0);
    const cv::Mat H = homography(T_c_w, 3.0, 1024 / 2.4, 1024);
    cv::warpPerspective(near_tex, nearimg, H, cv::Size(kW, kH), cv::INTER_LINEAR, cv::BORDER_CONSTANT, 0);
    cv::warpPerspective(cv::Mat(1024, 1024, CV_8U, cv::Scalar(255)), mask, H, cv::Size(kW, kH), cv::INTER_NEAREST,
                        cv::BORDER_CONSTANT, 0);
    nearimg.copyTo(out, mask);
    return out;
  }
};

// sideways and forward, turning a little: parallax builds up over frames
Eigen::Isometry3d motion(int k) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(0.002 * k, Vec3::UnitY()).toRotationMatrix();
  T.translation() = Vec3(0.02 * k, 0.004 * k, 0.01 * k);
  return T;
}

StereoRig rig() { return rectified_rig(kF, kCx, kCy, 0.11, kW, kH); }
}  // namespace

TEST(Mono, TriangulateTwoViews) {
  Eigen::Isometry3d T1 = Eigen::Isometry3d::Identity(), T2 = Eigen::Isometry3d::Identity();
  T2.linear() = Eigen::AngleAxisd(0.1, Vec3(0.2, 1, 0).normalized()).toRotationMatrix();
  T2.translation() = Vec3(0.5, -0.1, 0.2);  // world -> camera 2
  const Vec3 X(0.4, -0.3, 5.0);
  auto norm = [](const Vec3& Xc) { return Vec2(Xc.x() / Xc.z(), Xc.y() / Xc.z()); };
  Vec3 Y;
  ASSERT_TRUE(triangulate_two_views(T1, T2, norm(T1 * X), norm(T2 * X), &Y));
  EXPECT_LT((Y - X).norm(), 1e-9);
  // behind the cameras: refused
  const Vec3 B(0.4, -0.3, -5.0);
  EXPECT_FALSE(triangulate_two_views(T1, T2, norm(T1 * B), norm(T2 * B), &Y));
  // parallax: from (0,0,0) and (1,0,0) a point 1 m in front of the middle sees 2 atan(0.5)
  EXPECT_NEAR(parallax_deg(Vec3(0.5, 0, 1), Vec3::Zero(), Vec3(1, 0, 0)), 2 * std::atan(0.5) * 180 / M_PI, 1e-9);
}

TEST(Mono, WaitsForParallaxThenFollowsTheMotionUpToScale) {
  const Scene s;
  MonoTracker tr(rig());
  // standing still: never initialises
  for (int k = 0; k < 5; ++k) {
    const MonoFrame f = tr.process(k, s.render(Eigen::Isometry3d::Identity()));
    EXPECT_FALSE(f.has_pose) << k;
  }
  std::vector<Eigen::Isometry3d> est, truth;
  int first = -1, lost = 0;
  for (int k = 0; k <= 60; ++k) {
    const MonoFrame f = tr.process(100 + k, s.render(motion(k)));
    lost += f.lost;
    if (f.initialised_here) first = k;
    if (f.has_pose) {
      EXPECT_EQ(f.segment, 0);
      est.push_back(f.T_w_c), truth.push_back(motion(k));
    }
  }
  ASSERT_GT(first, 0);   // needs some motion first
  ASSERT_LT(first, 20);  // but not much
  EXPECT_EQ(lost, 0);
  EXPECT_EQ(tr.segments(), 1);
  // the reference frame of the initialisation is the world: compare relative
  // motion from the first posed frame, with one scale fitted by least squares
  ASSERT_GT(est.size(), 30u);
  // est[0] is the initialisation frame; the world is the reference frame,
  // which is frame (first - something): use the motion between posed frames
  const Eigen::Isometry3d E0 = est[0].inverse(), G0 = truth[0].inverse();
  double num = 0, den = 0;
  std::vector<Vec3> e, g;
  for (size_t i = 0; i < est.size(); ++i) {
    e.push_back((E0 * est[i]).translation()), g.push_back((G0 * truth[i]).translation());
    num += e.back().dot(g.back()), den += e.back().squaredNorm();
  }
  const double scale = num / den;
  ASSERT_GT(scale, 0);
  double worst = 0;
  for (size_t i = 0; i < e.size(); ++i) worst = std::max(worst, (scale * e[i] - g[i]).norm());
  const double path = (g.back() - g.front()).norm();
  EXPECT_LT(worst, 0.03 * path) << "scale " << scale << " path " << path;
  EXPECT_LT(rotation_error_deg((E0 * est.back()).rotation(), (G0 * truth.back()).rotation()), 0.5);
}

TEST(Mono, ABlankFrameIsLostAndAnotherSegmentStarts) {
  const Scene s;
  MonoTracker tr(rig());
  int k = 0;
  bool init = false;
  for (; k < 30 && !init; ++k) init = tr.process(k, s.render(motion(k))).has_pose;
  ASSERT_TRUE(init);
  for (int j = 0; j < 3; ++j, ++k) tr.process(k, s.render(motion(k)));
  const MonoFrame x = tr.process(k, cv::Mat(kH, kW, CV_8U, cv::Scalar(0)));
  EXPECT_TRUE(x.lost);
  EXPECT_FALSE(x.has_pose);
  ++k;
  // tracking again needs a new initialisation, in a new segment; every frame
  // until then has no pose and counts as lost too
  int seg = -1, waited = 0;
  for (int j = 0; j < 40 && seg < 0; ++j, ++k) {
    const MonoFrame f = tr.process(k, s.render(motion(k)));
    if (f.has_pose) {
      seg = f.segment;
    } else {
      EXPECT_TRUE(f.lost) << j;
      ++waited;
    }
  }
  EXPECT_GT(waited, 0);
  EXPECT_EQ(seg, 1);
  EXPECT_EQ(tr.segments(), 2);
  EXPECT_GE(tr.segment_start(1), 0);
}

TEST(Mono, PureRotationNeverInitialises) {
  // turning on the spot: every pixel moves, but there is no parallax, so the
  // essential matrix is not determined (a homography explains all the motion)
  const Scene s;
  MonoTracker tr(rig());
  for (int k = 0; k < 25; ++k) {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = Eigen::AngleAxisd(0.006 * k, Vec3::UnitY()).toRotationMatrix() *
                 Eigen::AngleAxisd(0.003 * k, Vec3::UnitX()).toRotationMatrix();
    const MonoFrame f = tr.process(k, s.render(T));
    EXPECT_FALSE(f.has_pose) << k;
  }
}

TEST(Mono, OptionsThatCannotWorkAreRefused) {
  MonoOptions o;
  o.min_init_tracks = 1;  // the initialisation takes medians of at least min_init_tracks / 2 points
  EXPECT_THROW(MonoTracker(rig(), o), std::invalid_argument);
  o = MonoOptions();
  o.min_inliers = 3;  // EPnP needs more
  EXPECT_THROW(MonoTracker(rig(), o), std::invalid_argument);
}
