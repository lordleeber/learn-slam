// Spec for ba (step-13): local bundle adjustment on synthetic stereo
// observations: it recovers perturbed poses and points, leaves fixed frames
// alone, shrugs off outliers with the Huber loss, and refuses bad input.
// Written first.
#include <gtest/gtest.h>

#include <random>

#include "learn_slam/ba.hpp"

using namespace learn_slam::vo;
using Vec3 = Eigen::Vector3d;

namespace {
const BaCamera kCam{400, 320, 240, 0.11};

Eigen::Isometry3d pose(int k) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(0.02 * k, Vec3::UnitY()).toRotationMatrix();
  T.translation() = Vec3(0.1 * k, 0.01 * k, 0.05 * k);
  return T;
}

// frames 0..n-1 looking at points 3-8 m ahead; frame 0 sees every point in
// both images (it is the keyframe that triangulated them), the rest the left
// image only; noise_px of Gaussian pixel noise
BaProblem make(int frames, int npts, double noise_px, unsigned seed, std::vector<Vec3>* truth_pts,
               std::vector<Eigen::Isometry3d>* truth_T) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> ux(-2.5, 2.5), uy(-1.5, 1.5), uz(3, 8);
  std::normal_distribution<double> n(0, noise_px);
  BaProblem p;
  for (int k = 0; k < frames; ++k) p.T_w_c.push_back(pose(k)), p.fixed.push_back(k == 0);
  for (int i = 0; i < npts; ++i) p.points.push_back(Vec3(ux(rng), uy(rng), uz(rng)));
  *truth_pts = p.points;
  *truth_T = p.T_w_c;
  for (int k = 0; k < frames; ++k)
    for (int i = 0; i < npts; ++i) {
      const Vec3 X = p.T_w_c[k].inverse() * p.points[i];
      if (X.z() <= 0.5) continue;
      BaObservation o;
      o.frame = k, o.point = i;
      o.u = kCam.f * X.x() / X.z() + kCam.cx + n(rng);
      o.v = kCam.f * X.y() / X.z() + kCam.cy + n(rng);
      if (k == 0) o.u_right = kCam.f * (X.x() - kCam.baseline) / X.z() + kCam.cx + n(rng);
      p.obs.push_back(o);
    }
  return p;
}
void perturb(BaProblem* p, unsigned seed) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> t(0, 0.02), r(0, 0.005), x(0, 0.05);
  for (size_t k = 0; k < p->T_w_c.size(); ++k) {
    if (p->fixed[k]) continue;
    Eigen::Isometry3d d = Eigen::Isometry3d::Identity();
    d.linear() = Eigen::AngleAxisd(r(rng), Vec3(r(rng), 1, r(rng)).normalized()).toRotationMatrix();
    d.translation() = Vec3(t(rng), t(rng), t(rng));
    p->T_w_c[k] = p->T_w_c[k] * d;
  }
  for (auto& X : p->points) X += Vec3(x(rng), x(rng), x(rng));
}
double max_pose_err(const BaProblem& p, const std::vector<Eigen::Isometry3d>& T) {
  double e = 0;
  for (size_t k = 0; k < T.size(); ++k) e = std::max(e, (p.T_w_c[k].translation() - T[k].translation()).norm());
  return e;
}
}  // namespace

TEST(Ba, RecoversPerturbedPosesAndPoints) {
  std::vector<Vec3> pts;
  std::vector<Eigen::Isometry3d> T;
  BaProblem p = make(5, 200, 0.0, 1, &pts, &T);
  perturb(&p, 2);
  ASSERT_GT(max_pose_err(p, T), 0.01);
  BaOptions o;
  o.max_iterations = 50;
  const BaSummary s = bundle_adjust(kCam, &p, o);
  EXPECT_GT(s.initial_cost, 1.0);
  EXPECT_LT(s.final_cost, 1e-12);
  EXPECT_LT(s.final_rms_px, 1e-6);
  EXPECT_GT(s.initial_rms_px, 1.0);
  EXPECT_EQ(s.residuals, static_cast<int>(p.obs.size()));
  EXPECT_LT(max_pose_err(p, T), 1e-6);
  double ep = 0;
  for (size_t i = 0; i < pts.size(); ++i) ep = std::max(ep, (p.points[i] - pts[i]).norm());
  EXPECT_LT(ep, 1e-6);
  for (size_t k = 0; k < T.size(); ++k)
    EXPECT_LT(Eigen::AngleAxisd(p.T_w_c[k].rotation().transpose() * T[k].rotation()).angle(), 1e-7);
  EXPECT_TRUE(s.converged);
  EXPECT_EQ(s.outliers, 0);
}

TEST(Ba, FixedFramesDoNotMove) {
  std::vector<Vec3> pts;
  std::vector<Eigen::Isometry3d> T;
  BaProblem p = make(4, 100, 0.5, 3, &pts, &T);
  p.fixed[1] = true;
  perturb(&p, 4);
  const Eigen::Isometry3d f0 = p.T_w_c[0], f1 = p.T_w_c[1], f2 = p.T_w_c[2];
  bundle_adjust(kCam, &p);
  EXPECT_EQ((p.T_w_c[0].matrix() - f0.matrix()).norm(), 0.0);
  EXPECT_EQ((p.T_w_c[1].matrix() - f1.matrix()).norm(), 0.0);
  EXPECT_GT((p.T_w_c[2].matrix() - f2.matrix()).norm(), 1e-3);  // a free one moved
  EXPECT_LT(max_pose_err(p, T), 0.02);
}

TEST(Ba, NoisyObservationsGiveAccuratePoses) {
  std::vector<Vec3> pts;
  std::vector<Eigen::Isometry3d> T;
  BaProblem p = make(6, 300, 0.5, 5, &pts, &T);
  perturb(&p, 6);
  const BaSummary s = bundle_adjust(kCam, &p);
  EXPECT_LT(max_pose_err(p, T), 0.01);  // 0.5 px of noise, 300 points
  EXPECT_NEAR(s.final_rms_px, 0.5, 0.15);
}

TEST(Ba, HuberLossKeepsOutliersFromPullingThePoses) {
  std::vector<Vec3> pts;
  std::vector<Eigen::Isometry3d> T;
  BaProblem clean = make(6, 300, 0.5, 7, &pts, &T);
  // every 10th observation in the later frames is off by 30 px
  for (size_t i = 0; i < clean.obs.size(); i += 10)
    if (clean.obs[i].frame > 0) clean.obs[i].u += 30;
  perturb(&clean, 8);
  BaProblem plain = clean;
  BaOptions robust, ls;
  ls.huber_px = 0;
  const BaSummary sr = bundle_adjust(kCam, &clean, robust);
  bundle_adjust(kCam, &plain, ls);
  const double er = max_pose_err(clean, T), el = max_pose_err(plain, T);
  EXPECT_LT(er, 0.5 * el) << "robust " << er << " plain " << el;
  EXPECT_GT(sr.outliers, 0);
}

TEST(Ba, RefusesBadInput) {
  std::vector<Vec3> pts;
  std::vector<Eigen::Isometry3d> T;
  BaProblem p = make(3, 20, 0, 9, &pts, &T);
  BaProblem a = p;
  a.obs[0].point = 99;
  EXPECT_THROW(bundle_adjust(kCam, &a), std::invalid_argument);
  BaProblem b = p;
  b.obs[0].frame = -1;
  EXPECT_THROW(bundle_adjust(kCam, &b), std::invalid_argument);
  BaProblem c = p;
  c.fixed.pop_back();
  EXPECT_THROW(bundle_adjust(kCam, &c), std::invalid_argument);
  EXPECT_THROW(bundle_adjust(BaCamera{}, &p), std::invalid_argument);
}

TEST(Ba, StereoObservationsUseTheThreeDofThreshold) {
  // review of step-13: a stereo observation has 3 residuals; chi2 95% with
  // 3 dof is 7.815, so its Huber/outlier threshold is sqrt(7.815) = 2.80 px,
  // not the 2-dof 2.45 px; 2.6 px off in all three is an outlier only for 2 dof
  BaCamera cam{400, 320, 240, 0.1};
  BaProblem p;
  p.T_w_c = {Eigen::Isometry3d::Identity()};
  p.fixed = {true};
  p.points = {Eigen::Vector3d(0.2, -0.1, 4.0)};
  const double u = 400 * 0.2 / 4.0 + 320, v = 400 * -0.1 / 4.0 + 240, ur = 400 * (0.2 - 0.1) / 4.0 + 320;
  const double d = 2.6 / std::sqrt(3.0);  // a residual of norm 2.6 px
  p.obs = {BaObservation{0, 0, u + d, v + d, ur + d}};
  BaOptions o;
  o.max_iterations = 0;
  EXPECT_EQ(bundle_adjust(cam, &p, o).outliers, 0);
  p.obs = {BaObservation{0, 0, u + 2.6 / std::sqrt(2.0), v + 2.6 / std::sqrt(2.0)}};
  EXPECT_EQ(bundle_adjust(cam, &p, o).outliers, 1);  // the same norm on a mono observation
}
