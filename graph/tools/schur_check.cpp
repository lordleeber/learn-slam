// schur_check — step-8 acceptance: the 3-variable Schur complement worked by
// hand (docs/baseline.md step-8), against schur::marginal_information on the
// information matrix GTSAM builds, and against GTSAM's own Marginals. JSON.
//
// The problem: x1, x2, x3 on a line; a prior on x1 (sigma 1), odometry x1-x2
// and x2-x3 (sigma 1), a loop x1-x3 (sigma 0.5). By hand:
//   Lambda = [6 -1 -4; -1 2 -1; -4 -1 5]
//   eliminate x2: [5.5 -4.5; -4.5 4.5] (x1, x3); then x1: 4.5 - 4.5^2/5.5 = 9/11
//   marginal information: x1 1, x2 9/14, x3 9/11; joint (x1, x3) the 2x2 above.
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>

#include <algorithm>
#include <cmath>
#include <iostream>

#include "json.hpp"
#include "learn_slam/schur.hpp"

using learn_slam::json::arr;
using learn_slam::json::num;
using learn_slam::schur::marginal_information;

int main() {
  gtsam::NonlinearFactorGraph g;
  auto one = gtsam::noiseModel::Isotropic::Sigma(1, 1.0), half = gtsam::noiseModel::Isotropic::Sigma(1, 0.5);
  g.addPrior<double>(1, 0.0, one);
  g.emplace_shared<gtsam::BetweenFactor<double>>(1, 2, 1.0, one);
  g.emplace_shared<gtsam::BetweenFactor<double>>(2, 3, 1.0, one);
  g.emplace_shared<gtsam::BetweenFactor<double>>(1, 3, 2.0, half);
  gtsam::Values v;
  for (int k = 1; k <= 3; ++k) v.insert<double>(k, 0.0);
  const Eigen::MatrixXd L = g.linearize(v)->hessian().first;
  const gtsam::Marginals m(g, v);

  const double hand[3] = {1.0, 9.0 / 14, 9.0 / 11};
  Eigen::Matrix2d hand13;
  hand13 << 5.5, -4.5, -4.5, 4.5;
  double worst_hand = 0, worst_gtsam = 0;
  std::cout << "{\"information_matrix\": [" << arr(std::vector<double>{L(0, 0), L(0, 1), L(0, 2)}) << ", "
            << arr(std::vector<double>{L(1, 0), L(1, 1), L(1, 2)}) << ", "
            << arr(std::vector<double>{L(2, 0), L(2, 1), L(2, 2)}) << "],\n \"single\": [";
  for (int k = 0; k < 3; ++k) {
    const double mine = marginal_information(L, {k})(0, 0), gt = m.marginalInformation(k + 1)(0, 0);
    worst_hand = std::max(worst_hand, std::abs(mine - hand[k]));
    worst_gtsam = std::max(worst_gtsam, std::abs(mine - gt));
    std::cout << (k ? ", " : "") << "{\"keep\": \"x" << k + 1 << "\", \"by_hand\": " << num(hand[k])
              << ", \"schur\": " << num(mine) << ", \"gtsam\": " << num(gt) << "}";
  }
  const Eigen::MatrixXd mine13 = marginal_information(L, {0, 2});
  const Eigen::MatrixXd gt13 = m.jointMarginalInformation(gtsam::KeyVector{1, 3}).fullMatrix();
  worst_hand = std::max(worst_hand, (mine13 - hand13).cwiseAbs().maxCoeff());
  worst_gtsam = std::max(worst_gtsam, (mine13 - gt13).cwiseAbs().maxCoeff());
  std::cout << "],\n \"joint_x1_x3\": {\"by_hand\": [[5.5, -4.5], [-4.5, 4.5]], \"schur\": ["
            << arr(std::vector<double>{mine13(0, 0), mine13(0, 1)}) << ", "
            << arr(std::vector<double>{mine13(1, 0), mine13(1, 1)}) << "], \"gtsam\": ["
            << arr(std::vector<double>{gt13(0, 0), gt13(0, 1)}) << ", " << arr(std::vector<double>{gt13(1, 0), gt13(1, 1)})
            << "]},\n \"max_abs_schur_minus_hand\": " << num(worst_hand)
            << ", \"max_abs_schur_minus_gtsam\": " << num(worst_gtsam) << "}\n";
  return 0;
}
