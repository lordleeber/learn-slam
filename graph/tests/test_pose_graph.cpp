// Spec for pose_graph (step-8). The other side is GTSAM; its Marginals are
// checked against an independent first-order propagation along the chain and
// against Monte Carlo (NEES), and batch LM against iSAM2. Written first.
#include <gtest/gtest.h>
#include <gtsam/inference/Ordering.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>

#include <Eigen/Eigenvalues>
#include <cmath>

#include "learn_slam/pose_graph.hpp"

using namespace learn_slam::pose_graph;
using gtsam::Pose2;

namespace {
double pose_diff(const Pose2& a, const Pose2& b) { return Pose2::Logmap(a.between(b)).norm(); }
}  // namespace

TEST(PoseGraph, TruthIsOneClosedLap) {
  Config c;
  const auto t = truth(c);
  ASSERT_EQ(t.size(), size_t(c.steps + 1));
  EXPECT_LT(pose_diff(t.front(), t.back()), 1e-12);
  for (const Pose2& p : t) EXPECT_NEAR(std::hypot(p.x(), p.y() - c.radius), c.radius, 1e-12);
  // every step is the same: a chord of the circle, turning 2 pi / N
  const Pose2 step = t[0].between(t[1]);
  for (int k = 0; k < c.steps; ++k) EXPECT_LT(pose_diff(t[k].between(t[k + 1]), step), 1e-12) << k;
  EXPECT_NEAR(step.theta(), 2 * M_PI / c.steps, 1e-12);
}

TEST(PoseGraph, MeasurementsAreReproducibleAndNoisy) {
  Config c;
  const Measurements a = measure(c), b = measure(c);
  ASSERT_EQ(a.odometry.size(), size_t(c.steps));
  for (int k = 0; k < c.steps; ++k) EXPECT_TRUE(a.odometry[k].equals(b.odometry[k], 0));
  c.seed = 2;
  EXPECT_FALSE(measure(c).odometry[0].equals(a.odometry[0], 1e-9));
  c.noise_scale = 0;  // the noise models keep their sigmas; nothing is sampled
  const auto t = truth(c);
  const Measurements z = measure(c);
  for (int k = 0; k < c.steps; ++k) EXPECT_LT(pose_diff(z.odometry[k], t[k].between(t[k + 1])), 1e-12);
  EXPECT_LT(pose_diff(z.loop, Pose2()), 1e-12);
}

TEST(PoseGraph, NoiseFreeGraphRecoversTheTruth) {
  Config c;
  c.noise_scale = 0;  // perfect measurements, the usual noise models
  for (bool loop : {false, true}) {
    const Solution s = solve(c, loop);
    ASSERT_EQ(s.estimate.size(), size_t(c.steps + 1));
    EXPECT_LT(s.end_position_error, 1e-9) << loop;
    EXPECT_LT(s.end_heading_error, 1e-9) << loop;
  }
}

TEST(PoseGraph, RejectsANonPositiveSigma) {
  // self-review: a zero sigma used to be swapped silently for another value
  for (double Config::*f : {&Config::odom_sigma_xy, &Config::odom_sigma_theta, &Config::loop_sigma_xy,
                            &Config::loop_sigma_theta, &Config::prior_sigma_xy, &Config::prior_sigma_theta}) {
    Config c;
    c.*f = 0;
    EXPECT_THROW(solve(c, true), std::invalid_argument);
  }
  Config c;
  c.noise_scale = -1;
  EXPECT_THROW(measure(c), std::invalid_argument);
}

TEST(PoseGraph, WithoutLoopTheOptimumIsDeadReckoning) {
  // a chain is a tree: every edge can be satisfied exactly
  const Solution s = solve(Config{}, false);
  ASSERT_EQ(s.estimate.size(), size_t(Config{}.steps + 1));
  ASSERT_EQ(s.initial.size(), s.estimate.size());
  for (size_t k = 0; k < s.estimate.size(); ++k) EXPECT_LT(pose_diff(s.estimate[k], s.initial[k]), 1e-9) << k;
  EXPECT_LT(s.final_error, 1e-12);
}

TEST(PoseGraph, WithoutLoopTheCovarianceIsTheChainPropagation) {
  // independent of GTSAM's Marginals: right-perturbation propagation along
  // the chain, Sigma_{k+1} = Ad(u^-1) Sigma_k Ad(u^-1)^T + Q, u = x_k^-1 x_{k+1}
  Config c;
  const Solution s = solve(c, false);
  ASSERT_EQ(s.estimate.size(), size_t(c.steps + 1));
  Eigen::Matrix3d S = Eigen::Vector3d(c.prior_sigma_xy, c.prior_sigma_xy, c.prior_sigma_theta).array().square()
                          .matrix().asDiagonal();
  const Eigen::Matrix3d Q =
      Eigen::Vector3d(c.odom_sigma_xy, c.odom_sigma_xy, c.odom_sigma_theta).array().square().matrix().asDiagonal();
  EXPECT_LT((s.start_cov - S).norm(), 1e-9 * S.norm());
  for (int k = 0; k < c.steps; ++k) {
    const Eigen::Matrix3d A = s.estimate[k].between(s.estimate[k + 1]).inverse().AdjointMap();
    S = A * S * A.transpose() + Q;
  }
  EXPECT_LT((s.end_cov - S).norm(), 1e-9 * S.norm()) << "\n" << s.end_cov << "\n\n" << S;
}

TEST(PoseGraph, WithLoopTheCovarianceIsTheInverseHessianAtTheEstimate) {
  // the graph rebuilt here from the measurements, linearised at the estimate
  // and inverted densely: the marginal covariance is a block of H^-1 (and it
  // must be taken at the estimate, not at the dead-reckoning start)
  Config c;
  const Solution s = solve(c, true);
  ASSERT_EQ(s.estimate.size(), size_t(c.steps + 1));
  const Measurements z = measure(c);
  using gtsam::noiseModel::Diagonal;
  gtsam::NonlinearFactorGraph g;
  g.addPrior<Pose2>(0, truth(c)[0],
                    Diagonal::Sigmas(gtsam::Vector3(c.prior_sigma_xy, c.prior_sigma_xy, c.prior_sigma_theta)));
  auto odom = Diagonal::Sigmas(gtsam::Vector3(c.odom_sigma_xy, c.odom_sigma_xy, c.odom_sigma_theta));
  for (int k = 0; k < c.steps; ++k) g.emplace_shared<gtsam::BetweenFactor<Pose2>>(k, k + 1, z.odometry[k], odom);
  g.emplace_shared<gtsam::BetweenFactor<Pose2>>(
      c.steps, 0, z.loop, Diagonal::Sigmas(gtsam::Vector3(c.loop_sigma_xy, c.loop_sigma_xy, c.loop_sigma_theta)));
  gtsam::Values v;
  gtsam::Ordering order;
  for (int k = 0; k <= c.steps; ++k) v.insert(k, s.estimate[k]), order.push_back(k);
  const Eigen::MatrixXd H = g.linearize(v)->hessian(order).first;
  const Eigen::MatrixXd Hinv = H.inverse();
  const Eigen::Matrix3d ref = Hinv.block<3, 3>(3 * c.steps, 3 * c.steps);
  EXPECT_LT((s.end_cov - ref).norm(), 1e-9 * ref.norm()) << "\n" << s.end_cov << "\n\n" << ref;
  const int m = c.steps / 2;
  const Eigen::Matrix3d mid = Hinv.block<3, 3>(3 * m, 3 * m);
  EXPECT_LT((s.mid_cov - mid).norm(), 1e-9 * mid.norm());
}

TEST(PoseGraph, TheLoopEdgeShrinksErrorAndCovariance) {
  const Solution open = solve(Config{}, false), closed = solve(Config{}, true);
  EXPECT_LT(closed.end_position_error, open.end_position_error / 5);
  EXPECT_LT(closed.end_cov.determinant(), open.end_cov.determinant() / 1000);
  for (int i = 0; i < 3; ++i) EXPECT_LT(closed.end_cov(i, i), open.end_cov(i, i));
  for (const Solution* s : {&open, &closed}) {
    EXPECT_LT((s->end_cov - s->end_cov.transpose()).norm(), 1e-12 * s->end_cov.norm());
    EXPECT_GT(Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(s->end_cov).eigenvalues().minCoeff(), 0);
    EXPECT_GT(s->iterations, 0);
  }
}

TEST(PoseGraph, Isam2MatchesBatch) {
  for (bool loop : {false, true}) {
    const Solution s = solve(Config{}, loop);
    ASSERT_EQ(s.estimate.size(), size_t(Config{}.steps + 1));
    EXPECT_LT(s.isam2_vs_batch, 1e-6) << loop;
    // and it is a real comparison: the poses are not all the identity
    EXPECT_GT(s.estimate[Config{}.steps / 2].y(), 1.0);
  }
}

TEST(PoseGraph, CovarianceIsConsistentWithMonteCarlo) {
  // NEES = d^T Sigma^-1 d is chi-square with 3 degrees of freedom when the
  // covariance is right: mean 3, and the mean of 300 runs has sd sqrt(6/300)
  for (bool loop : {false, true}) {
    double sum = 0;
    const int n = 300;
    for (int k = 0; k < n; ++k) {
      Config c;
      c.seed = 1000 + k;
      sum += solve(c, loop).end_nees;
    }
    EXPECT_NEAR(sum / n, 3.0, 0.5) << "loop " << loop;
  }
}
