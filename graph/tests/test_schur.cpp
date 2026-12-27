// Spec for schur (step-8): marginal information by Schur complement, against
// the hand calculation of a 3-variable problem (docs/baseline.md step-8) and
// against GTSAM's Marginals of the same factor graph. Written first.
#include <gtest/gtest.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>

#include <Eigen/Dense>
#include <random>

#include "learn_slam/schur.hpp"

using learn_slam::schur::marginal_information;

namespace {
// x1, x2, x3 on a line: a prior on x1 (sigma 1), odometry x1-x2 and x2-x3
// (sigma 1), and a loop x1-x3 (sigma 0.5). Information = sum of J^T J / sigma^2:
//   [ 6 -1 -4 ]
//   [-1  2 -1 ]
//   [-4 -1  5 ]
gtsam::NonlinearFactorGraph three_variables() {
  gtsam::NonlinearFactorGraph g;
  auto one = gtsam::noiseModel::Isotropic::Sigma(1, 1.0), half = gtsam::noiseModel::Isotropic::Sigma(1, 0.5);
  g.addPrior<double>(1, 0.0, one);
  g.emplace_shared<gtsam::BetweenFactor<double>>(1, 2, 1.0, one);
  g.emplace_shared<gtsam::BetweenFactor<double>>(2, 3, 1.0, one);
  g.emplace_shared<gtsam::BetweenFactor<double>>(1, 3, 2.0, half);
  return g;
}
gtsam::Values zero_values() {
  gtsam::Values v;
  for (int k = 1; k <= 3; ++k) v.insert<double>(k, 0.0);
  return v;
}
Eigen::Matrix3d by_hand() {
  Eigen::Matrix3d L;
  L << 6, -1, -4, -1, 2, -1, -4, -1, 5;
  return L;
}
}  // namespace

TEST(Schur, TheGraphHasTheHandWrittenInformationMatrix) {
  const auto H = three_variables().linearize(zero_values())->hessian().first;
  ASSERT_EQ(H.rows(), 3);
  // GTSAM orders the variables by key: 1, 2, 3
  EXPECT_LT((H - by_hand()).cwiseAbs().maxCoeff(), 1e-12) << H;
}

TEST(Schur, MatchesTheHandCalculation) {
  const Eigen::Matrix3d L = by_hand();
  // eliminate x2 then x1 (docs): 4.5 - 4.5^2 / 5.5 = 9/11
  EXPECT_NEAR(marginal_information(L, {2})(0, 0), 9.0 / 11, 1e-12);
  EXPECT_NEAR(marginal_information(L, {0})(0, 0), 1.0, 1e-12);
  EXPECT_NEAR(marginal_information(L, {1})(0, 0), 9.0 / 14, 1e-12);
  Eigen::Matrix2d L13;
  L13 << 5.5, -4.5, -4.5, 4.5;
  EXPECT_LT((marginal_information(L, {0, 2}) - L13).cwiseAbs().maxCoeff(), 1e-12);
  // the order in keep is the order of the result
  Eigen::Matrix2d L31;
  L31 << 4.5, -4.5, -4.5, 5.5;
  EXPECT_LT((marginal_information(L, {2, 0}) - L31).cwiseAbs().maxCoeff(), 1e-12);
}

TEST(Schur, MatchesGtsamMarginals) {
  const gtsam::Marginals m(three_variables(), zero_values());
  const Eigen::Matrix3d L = by_hand();
  for (int k = 1; k <= 3; ++k) {
    EXPECT_NEAR(m.marginalInformation(k)(0, 0), marginal_information(L, {k - 1})(0, 0), 1e-9) << k;
    EXPECT_NEAR(m.marginalCovariance(k)(0, 0) * marginal_information(L, {k - 1})(0, 0), 1.0, 1e-9) << k;
  }
  const gtsam::JointMarginal j = m.jointMarginalInformation(gtsam::KeyVector{1, 3});
  EXPECT_LT((j.fullMatrix() - marginal_information(L, {0, 2})).cwiseAbs().maxCoeff(), 1e-9);
}

TEST(Schur, EqualsTheInverseOfTheCovarianceBlock) {
  std::mt19937 rng(8);
  std::normal_distribution<double> n(0, 1);
  for (int t = 0; t < 20; ++t) {
    Eigen::MatrixXd A(9, 6);
    for (int i = 0; i < A.size(); ++i) A.data()[i] = n(rng);
    const Eigen::MatrixXd L = A.transpose() * A + 0.1 * Eigen::MatrixXd::Identity(6, 6);
    const Eigen::MatrixXd S = L.inverse();
    const std::vector<int> keep = {4, 1};
    Eigen::Matrix2d Skk;
    Skk << S(4, 4), S(4, 1), S(1, 4), S(1, 1);
    EXPECT_LT((marginal_information(L, keep) - Skk.inverse()).cwiseAbs().maxCoeff(), 1e-9 * L.norm());
    // keeping everything changes nothing
    EXPECT_LT((marginal_information(L, {0, 1, 2, 3, 4, 5}) - L).cwiseAbs().maxCoeff(), 1e-15 * L.norm());
  }
}

TEST(Schur, RejectsBadInput) {
  const Eigen::Matrix3d L = by_hand();
  EXPECT_THROW(marginal_information(L, {3}), std::invalid_argument);
  EXPECT_THROW(marginal_information(L, {-1}), std::invalid_argument);
  EXPECT_THROW(marginal_information(L, {0, 0}), std::invalid_argument);
  EXPECT_THROW(marginal_information(Eigen::MatrixXd::Zero(2, 3), {0}), std::invalid_argument);
  Eigen::Matrix3d singular = Eigen::Matrix3d::Zero();
  singular(0, 0) = 1;
  EXPECT_THROW(marginal_information(singular, {0}), std::runtime_error);
}
