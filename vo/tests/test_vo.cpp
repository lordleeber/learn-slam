// Spec for vo (step-11): stereo rectification against the camera model by
// hand (vision::project) and OpenCV's undistortPoints, stereo points and
// tracking on rendered synthetic scenes with a known motion, and the lost
// case. Written first.
#include <gtest/gtest.h>

#include <algorithm>

#include <Eigen/Geometry>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/imgproc.hpp>
#include <random>

#include "learn_slam/vo.hpp"

using namespace learn_slam;
using namespace learn_slam::vo;

namespace {
// EuRoC MH_01 cam0 / cam1 (sensor.yaml) and cam0 -> cam1
vision::Camera cam0() {
  vision::Camera c;
  c.fx = 458.654, c.fy = 457.296, c.cx = 367.215, c.cy = 248.375;
  c.k1 = -0.28340811, c.k2 = 0.07395907, c.p1 = 0.00019359, c.p2 = 1.76187114e-05;
  return c;
}
vision::Camera cam1() {
  vision::Camera c;
  c.fx = 457.587, c.fy = 456.134, c.cx = 379.999, c.cy = 255.238;
  c.k1 = -0.28368365, c.k2 = 0.07451284, c.p1 = -0.00010473, c.p2 = -3.55590700e-05;
  return c;
}
Eigen::Isometry3d T_c1_c0() {
  // from the two T_BS of MH_01: about 11 cm along x, a fraction of a degree
  Eigen::Matrix4d B0, B1;
  B0 << 0.0148655429818, -0.999880929698, 0.00414029679422, -0.0216401454975, 0.999557249008, 0.0149672133247,
      0.025715529948, -0.064676986768, -0.0257744366974, 0.00375618835797, 0.999660727178, 0.00981073058949, 0, 0, 0, 1;
  B1 << 0.0125552670891, -0.999755099723, 0.0182237714554, -0.0198435579556, 0.999598781151, 0.0130119051815,
      0.0251588363115, 0.0453689425024, -0.0253898008918, 0.0179005838253, 0.999517347078, 0.00786212447038, 0, 0, 0, 1;
  Eigen::Isometry3d b0, b1;
  b0.matrix() = B0, b1.matrix() = B1;
  return b1.inverse() * b0;
}

// a textured plane z = Z0 in the world, rendered by a pinhole camera
struct Scene {
  cv::Mat texture;  // 2048 x 2048, 1 px = 4 mm on the plane, centred at x = y = 0
  double Z0 = 4.0;
  Scene() {
    texture = cv::Mat(2048, 2048, CV_8U);
    cv::RNG rng(7);
    rng.fill(texture, cv::RNG::UNIFORM, 0, 256);
    cv::GaussianBlur(texture, texture, cv::Size(0, 0), 2.0);
    cv::normalize(texture, texture, 0, 255, cv::NORM_MINMAX);
  }
  // T_c_w: world -> camera
  cv::Mat render(const Eigen::Isometry3d& T_c_w, double f, double cx, double cy, int w, int h) const {
    Eigen::Matrix3d K;
    K << f, 0, cx, 0, f, cy, 0, 0, 1;
    const Eigen::Matrix3d R = T_c_w.rotation();
    Eigen::Matrix3d M;  // plane (X, Y, 1) -> image
    M.col(0) = R.col(0), M.col(1) = R.col(1), M.col(2) = R.col(2) * Z0 + T_c_w.translation();
    Eigen::Matrix3d A;  // plane (X, Y, 1) -> texture pixel
    A << 250, 0, 1024, 0, 250, 1024, 0, 0, 1;
    const Eigen::Matrix3d H = K * M * A.inverse();
    cv::Mat Hc, out;
    cv::eigen2cv(H, Hc);
    cv::warpPerspective(texture, out, Hc, cv::Size(w, h), cv::INTER_LINEAR, cv::BORDER_CONSTANT, 0);
    return out;
  }
};
constexpr double kF = 400, kCx = 320, kCy = 240, kB = 0.11;
constexpr int kW = 640, kH = 480;
void stereo(const Scene& s, const Eigen::Isometry3d& T_w_c, cv::Mat* l, cv::Mat* r) {
  const Eigen::Isometry3d T_c_w = T_w_c.inverse();
  Eigen::Isometry3d T_r_c = Eigen::Isometry3d::Identity();
  T_r_c.translation() = Vec3(-kB, 0, 0);  // right camera b to the right
  *l = s.render(T_c_w, kF, kCx, kCy, kW, kH);
  *r = s.render(T_r_c * T_c_w, kF, kCx, kCy, kW, kH);
}
Eigen::Isometry3d motion(int k) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(0.003 * k, Vec3::UnitY()).toRotationMatrix() *
               Eigen::AngleAxisd(0.002 * k, Vec3::UnitX()).toRotationMatrix();
  T.translation() = Vec3(0.02 * k, -0.005 * k, 0.01 * k);
  return T;
}
}  // namespace

TEST(Rig, RectifiedRig) {
  const StereoRig rig = make_rig(cam0(), cam1(), T_c1_c0(), 752, 480);
  ASSERT_GT(rig.f, 300);
  EXPECT_NEAR(rig.baseline, T_c1_c0().translation().norm(), 1e-9);
  EXPECT_LT((rig.R_r0_c0.transpose() * rig.R_r0_c0 - Mat3::Identity()).norm(), 1e-12);
  EXPECT_NEAR(rig.R_r0_c0.determinant(), 1.0, 1e-12);
  EXPECT_EQ(rig.width, 752);
  EXPECT_EQ(rig.height, 480);
  ASSERT_FALSE(rig.map0x.empty());
  cv::Mat img(480, 752, CV_8U, cv::Scalar(100)), lr, rr;
  rectify(rig, img, img, &lr, &rr);
  EXPECT_EQ(lr.size(), img.size());
  EXPECT_EQ(rr.size(), img.size());
  // an already rectified rig passes images through
  const StereoRig id = rectified_rig(kF, kCx, kCy, kB, kW, kH);
  EXPECT_TRUE(id.map0x.empty());
  cv::Mat a(kH, kW, CV_8U, cv::Scalar(3)), b2, c2;
  rectify(id, a, a, &b2, &c2);
  EXPECT_EQ(cv::norm(b2, a, cv::NORM_INF), 0.0);
}

TEST(Rig, RightCameraPointsShareTheRow) {
  const StereoRig rig = make_rig(cam0(), cam1(), T_c1_c0(), 752, 480);
  // the rectified right camera is the rectified left one moved by the
  // baseline along x: x_r1 = R_r0_c0 X - (b, 0, 0) in the rectified frame
  for (const Vec3& X : {Vec3(0.3, -0.2, 3.0), Vec3(-1.0, 0.5, 6.0)}) {
    const Vec3 Xl = rig.R_r0_c0 * X, Xr = Xl - Vec3(rig.baseline, 0, 0);
    const double vl = rig.f * Xl.y() / Xl.z(), vr = rig.f * Xr.y() / Xr.z();
    EXPECT_NEAR(vl, vr, 1e-12);
    const double d = rig.f * Xl.x() / Xl.z() - rig.f * Xr.x() / Xr.z();
    EXPECT_NEAR(rig.f * rig.baseline / d, Xl.z(), 1e-9);
  }
  // and the raw right camera, rectified by OpenCV's R2 / P2, agrees
  cv::Mat K0, K1, D0, D1, Rm, T, R1, R2, P1, P2, Q;
  cv::eigen2cv(vision::K(cam0()), K0), cv::eigen2cv(vision::K(cam1()), K1);
  D0 = (cv::Mat_<double>(1, 4) << cam0().k1, cam0().k2, cam0().p1, cam0().p2);
  D1 = (cv::Mat_<double>(1, 4) << cam1().k1, cam1().k2, cam1().p1, cam1().p2);
  const Eigen::Matrix3d Re = T_c1_c0().rotation();
  const Vec3 te = T_c1_c0().translation();
  cv::eigen2cv(Re, Rm), cv::eigen2cv(te, T);
  cv::stereoRectify(K0, D0, K1, D1, cv::Size(752, 480), Rm, T, R1, R2, P1, P2, Q, cv::CALIB_ZERO_DISPARITY, 0);
  const Vec3 X(0.4, 0.3, 4.0);
  const vision::Vec2 pl = vision::project(cam0(), X), pr = vision::project(cam1(), T_c1_c0() * X);
  std::vector<cv::Point2d> in{{pl.x(), pl.y()}}, inr{{pr.x(), pr.y()}}, outl, outr;
  cv::undistortPoints(in, outl, K0, D0, R1, P1);
  cv::undistortPoints(inr, outr, K1, D1, R2, P2);
  EXPECT_NEAR(outl[0].y, outr[0].y, 1e-3);
  EXPECT_NEAR(rig.f * rig.baseline / (outl[0].x - outr[0].x), (rig.R_r0_c0 * X).z(), 1e-3);
  EXPECT_NEAR(outl[0].x, rig.f * (rig.R_r0_c0 * X).x() / (rig.R_r0_c0 * X).z() + rig.cx, 1e-3);
}

TEST(Stereo, PointsOnARenderedPlane) {
  const Scene s;
  const StereoRig rig = rectified_rig(kF, kCx, kCy, kB, kW, kH);
  cv::Mat l, r;
  stereo(s, Eigen::Isometry3d::Identity(), &l, &r);
  for (Frontend f : {Frontend::Orb, Frontend::Klt}) {
    const StereoFeatures sf = stereo_points(f, l, r, rig, Options());
    EXPECT_GT(sf.points.size(), 150u) << frontend_name(f);
    int good = 0;
    for (const auto& p : sf.points) good += std::abs(p.X.z() - s.Z0) < 0.05 * s.Z0;
    EXPECT_GT(good, 0.95 * sf.points.size()) << frontend_name(f);
    if (f == Frontend::Orb) EXPECT_EQ(sf.descriptors.rows, static_cast<int>(sf.points.size()));
    else EXPECT_TRUE(sf.descriptors.empty());
  }
}

TEST(Tracker, FollowsAKnownMotion) {
  const Scene s;
  const StereoRig rig = rectified_rig(kF, kCx, kCy, kB, kW, kH);
  for (Frontend f : {Frontend::Orb, Frontend::Klt}) {
    Tracker tr(f, rig);
    FrameResult last;
    int lost = 0;
    for (int k = 0; k <= 40; ++k) {
      cv::Mat l, r;
      stereo(s, motion(k), &l, &r);
      last = tr.process(1000LL * k, l, r);
      lost += last.lost;
      if (k == 0) EXPECT_TRUE(last.keyframe) << frontend_name(f);
    }
    EXPECT_EQ(lost, 0) << frontend_name(f);
    EXPECT_EQ(last.t, 40000);
    const Eigen::Isometry3d T = motion(40);
    EXPECT_LT((last.T_w_c.translation() - T.translation()).norm(), 0.02) << frontend_name(f);
    EXPECT_LT(rotation_error_deg(last.T_w_c.rotation(), T.rotation()), 0.3) << frontend_name(f);
    EXPECT_GE(tr.keyframes(), 1);
  }
}

TEST(Tracker, ABlankFrameIsLostAndRecovers) {
  const Scene s;
  const StereoRig rig = rectified_rig(kF, kCx, kCy, kB, kW, kH);
  for (Frontend f : {Frontend::Orb, Frontend::Klt}) {
    Tracker tr(f, rig);
    cv::Mat l, r;
    for (int k = 0; k < 5; ++k) stereo(s, motion(k), &l, &r), tr.process(k, l, r);
    const cv::Mat black(kH, kW, CV_8U, cv::Scalar(0));
    const FrameResult x = tr.process(5, black, black);
    EXPECT_TRUE(x.lost) << frontend_name(f);
    // predicted with constant velocity: close to frame 5 of the motion
    EXPECT_LT((x.T_w_c.translation() - motion(5).translation()).norm(), 0.01) << frontend_name(f);
    stereo(s, motion(6), &l, &r);
    const FrameResult y = tr.process(6, l, r);
    EXPECT_FALSE(y.lost) << frontend_name(f);
  }
}

TEST(Vo, NamesAndErrors) {
  Frontend f;
  EXPECT_TRUE(parse_frontend("orb", &f));
  EXPECT_EQ(f, Frontend::Orb);
  EXPECT_TRUE(parse_frontend("klt", &f));
  EXPECT_EQ(f, Frontend::Klt);
  EXPECT_FALSE(parse_frontend("sift", &f));
  EXPECT_STREQ(frontend_name(Frontend::Orb), "orb");
  EXPECT_STREQ(frontend_name(Frontend::Klt), "klt");
  EXPECT_NEAR(rotation_error_deg(Eigen::AngleAxisd(0.1, Vec3::UnitX()).toRotationMatrix(), Mat3::Identity()),
              0.1 * 180 / M_PI, 1e-9);
}

TEST(Vo, OneLandmarkPerKeypointKeepsTheClosest) {
  // two landmarks claim keypoint 50: the closer one (query 10, distance 12) wins
  // even though query 3 (distance 45) comes first
  std::vector<std::vector<cv::DMatch>> knn = {
      {}, {}, {}, {cv::DMatch(3, 50, 45.f), cv::DMatch(3, 7, 60.f)}, {}, {}, {}, {}, {}, {},
      {cv::DMatch(10, 50, 12.f), cv::DMatch(10, 8, 40.f)}, {cv::DMatch(11, 9, 20.f)}};
  const auto m = unique_matches(knn, 60, 50.f, 0.8f);
  ASSERT_EQ(m.size(), 2u);
  EXPECT_EQ(m[0], std::make_pair(10, 50));
  EXPECT_EQ(m[1], std::make_pair(11, 9));
  // the ratio test and the distance limit still apply
  std::vector<std::vector<cv::DMatch>> amb = {{cv::DMatch(0, 1, 30.f), cv::DMatch(0, 2, 31.f)},
                                               {cv::DMatch(1, 3, 51.f)}};
  EXPECT_TRUE(unique_matches(amb, 4, 50.f, 0.8f).empty());
}

TEST(Tracker, LocalBaRunsAtKeyframesAndKeepsTheTrackAccurate) {
  const Scene s;
  const StereoRig rig = rectified_rig(kF, kCx, kCy, kB, kW, kH);
  for (Frontend f : {Frontend::Orb, Frontend::Klt}) {
    Options o;
    o.ba_window = 3;
    o.keyframe_min_inliers = 300;  // keyframes more often, so BA runs a few times
    Tracker tr(f, rig, o);
    FrameResult last;
    int lost = 0, ba = 0;
    for (int k = 0; k <= 60; ++k) {
      cv::Mat l, r;
      stereo(s, motion(k), &l, &r);
      last = tr.process(1000LL * k, l, r);
      lost += last.lost;
      if (last.ba) {
        ++ba;
        EXPECT_TRUE(last.keyframe) << frontend_name(f) << " " << k;  // BA only where a keyframe is made
        EXPECT_GE(last.ba_frames, 2);
        EXPECT_GT(last.ba_points, 20);
        EXPECT_LE(last.ba_rms_after_px, last.ba_rms_before_px + 1e-9);
      }
    }
    EXPECT_EQ(lost, 0) << frontend_name(f);
    EXPECT_GT(ba, 0) << frontend_name(f);
    // a noise-free render: BA has little to win here and must not lose the
    // track (ORB ends about 2 cm off, KLT a few mm; without BA both are at
    // most about 1 cm); MH_01 is where BA has to show what it is for
    const Eigen::Isometry3d T = motion(60);
    EXPECT_LT((last.T_w_c.translation() - T.translation()).norm(), 0.03) << frontend_name(f);
    EXPECT_LT(rotation_error_deg(last.T_w_c.rotation(), T.rotation()), 0.5) << frontend_name(f);
  }
}

TEST(Tracker, SixtyFramesOnAPlaneStayOnTheRightPose) {
  // found by step-13: on this one plane, RANSAC + LM on its own lands in the
  // other planar PnP minimum (KLT at frame 60: 1.5 m off with 259 inliers;
  // ORB at frame 54: 1.3 m); refining from the prediction too fixes it
  const Scene s;
  const StereoRig rig = rectified_rig(kF, kCx, kCy, kB, kW, kH);
  for (Frontend f : {Frontend::Orb, Frontend::Klt}) {
    Tracker tr(f, rig);
    double worst = 0;
    for (int k = 0; k <= 60; ++k) {
      cv::Mat l, r;
      stereo(s, motion(k), &l, &r);
      const FrameResult x = tr.process(1000LL * k, l, r);
      worst = std::max(worst, (x.T_w_c.translation() - motion(k).translation()).norm());
    }
    EXPECT_LT(worst, 0.05) << frontend_name(f);
  }
}

TEST(Tracker, BaIsOffByDefault) {
  // ba_window = 0 (the default) must not change a single pose; note that BA
  // off is the step-13 tracker (with the planar PnP fix), not step-11's
  const Scene s;
  const StereoRig rig = rectified_rig(kF, kCx, kCy, kB, kW, kH);
  Options off;
  off.ba_window = 0;
  Tracker a(Frontend::Klt, rig), b(Frontend::Klt, rig, off);
  for (int k = 0; k <= 30; ++k) {
    cv::Mat l, r;
    stereo(s, motion(k), &l, &r);
    const FrameResult x = a.process(k, l, r), y = b.process(k, l, r);
    EXPECT_EQ((x.T_w_c.matrix() - y.T_w_c.matrix()).norm(), 0.0) << k;
    EXPECT_FALSE(x.ba || y.ba);
  }
}

TEST(BaFrameSubset, KeepsEveryFrameWithoutACap) {
  const std::vector<bool> kf{true, false, false, true, false, true};
  EXPECT_EQ(ba_frame_subset(kf, 0), (std::vector<int>{0, 1, 2, 3, 4, 5}));
  EXPECT_EQ(ba_frame_subset(kf, 6), (std::vector<int>{0, 1, 2, 3, 4, 5}));
  EXPECT_EQ(ba_frame_subset(kf, 99), (std::vector<int>{0, 1, 2, 3, 4, 5}));
}

TEST(BaFrameSubset, AlwaysKeepsTheKeyframesAndTheLastFrame) {
  const std::vector<bool> kf{true, false, false, false, true, false, false, false};
  EXPECT_EQ(ba_frame_subset(kf, 1), (std::vector<int>{0, 4, 7}));
  EXPECT_EQ(ba_frame_subset(kf, 3), (std::vector<int>{0, 4, 7}));
}

TEST(BaFrameSubset, SpreadsTheRestOfTheBudgetEvenly) {
  std::vector<bool> kf(501, false);
  kf[0] = kf[400] = true;  // a long hover: 399 frames between two keyframes, then 100 to now
  const std::vector<int> s = ba_frame_subset(kf, 13);
  ASSERT_EQ(s.size(), 13u);
  EXPECT_EQ(s.front(), 0);
  EXPECT_EQ(s.back(), 500);
  EXPECT_TRUE(std::is_sorted(s.begin(), s.end()));
  EXPECT_EQ(std::adjacent_find(s.begin(), s.end()), s.end());  // no frame twice
  EXPECT_NE(std::find(s.begin(), s.end(), 400), s.end());
  int gap = 0;
  for (size_t i = 1; i < s.size(); ++i) gap = std::max(gap, s[i] - s[i - 1]);
  EXPECT_LE(gap, 60);  // 10 frames spread over 500: no hole of 100+ left
}

TEST(Tracker, BaMovesThePoseNotTheVelocity) {
  // review of step-13: after a BA the next prediction must carry the PnP
  // frame-to-frame motion (previous frame -> this frame before the BA), not
  // that motion plus the BA's correction of this frame
  const Scene s;
  const StereoRig rig = rectified_rig(kF, kCx, kCy, kB, kW, kH);
  int checked = 0;
  for (Frontend f : {Frontend::Orb, Frontend::Klt}) {
    Options o;
    o.ba_window = 3;
    o.keyframe_min_inliers = 300;
    Tracker tr(f, rig, o);
    Eigen::Isometry3d before = Eigen::Isometry3d::Identity();
    for (int k = 0; k <= 60; ++k) {
      cv::Mat l, r;
      stereo(s, motion(k), &l, &r);
      const FrameResult fr = tr.process(1000LL * k, l, r);
      if (fr.ba && fr.ba_moved_m > 1e-4) {
        ++checked;
        const Eigen::Isometry3d step = fr.T_w_c.inverse() * tr.prediction();
        const Eigen::Isometry3d pnp_step = before.inverse() * fr.T_w_c_pnp;
        EXPECT_LT((step.translation() - pnp_step.translation()).norm(), 1e-6)
            << frontend_name(f) << " frame " << k << " BA moved " << fr.ba_moved_m;
        EXPECT_LT(rotation_error_deg(step.rotation(), pnp_step.rotation()), 1e-4) << frontend_name(f) << " " << k;
      }
      before = fr.T_w_c;
    }
  }
  EXPECT_GT(checked, 0);
}

TEST(Tracker, BaRunsOnlyWhereAKeyframeIsMade) {
  // review of step-13: a thin frame whose right image is blank has no stereo
  // points, so no keyframe is made there; the BA must not run there either
  const Scene s;
  const StereoRig rig = rectified_rig(kF, kCx, kCy, kB, kW, kH);
  for (Frontend f : {Frontend::Orb, Frontend::Klt}) {
    Options o;
    o.ba_window = 3;
    o.keyframe_min_inliers = 100000;  // every tracked frame asks for a keyframe
    Tracker tr(f, rig, o);
    for (int k = 0; k <= 8; ++k) {
      cv::Mat l, r;
      stereo(s, motion(k), &l, &r);
      if (k >= 3) r = cv::Mat::zeros(r.size(), r.type());
      const FrameResult fr = tr.process(1000LL * k, l, r);
      if (k >= 3) EXPECT_FALSE(fr.keyframe) << frontend_name(f) << " " << k;
      EXPECT_EQ(fr.ba, fr.keyframe && k > 0) << frontend_name(f) << " frame " << k;
    }
  }
}
