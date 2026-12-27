// pose_graph.hpp — step-8: a 2D pose graph in GTSAM, one lap of odometry with
// and without one loop-closure edge.
//
// Truth: N + 1 poses x_0..x_N evenly spaced on a circle of radius r, heading
// along the tangent, so x_N is back at x_0. Odometry z_k = (x_k^-1 x_{k+1})
// Exp(n_k), n_k ~ N(0, Q) in the tangent space (x, y, theta). The loop edge
// measures x_N^-1 x_0 (the identity in truth) the same way, with its own noise.
// x_0 has a tight prior. Noise comes from std::mt19937 and a hand-written
// Box-Muller, so every compiler gives the same numbers.
//
// Covariances are GTSAM's: in the tangent space of the estimate, right
// perturbation, x = est * Exp(d), ordering (x, y, theta).
#pragma once
#include <gtsam/geometry/Pose2.h>

#include <Eigen/Core>
#include <cmath>
#include <cstdint>
#include <vector>

namespace learn_slam::pose_graph {

struct Config {
  int steps = 36;                 // N: odometry edges in the lap
  double radius = 5.0;            // m
  double odom_sigma_xy = 0.05;    // m, per step
  double odom_sigma_theta = 0.5 * M_PI / 180;  // rad, per step
  double loop_sigma_xy = 0.02;
  double loop_sigma_theta = 0.2 * M_PI / 180;
  double prior_sigma_xy = 1e-3;
  double prior_sigma_theta = 1e-3 * M_PI / 180;
  std::uint32_t seed = 1;
  // scales the sampled noise only (0: perfect measurements); every sigma above
  // is also the noise model's and must be > 0 (solve() throws otherwise)
  double noise_scale = 1.0;
};

std::vector<gtsam::Pose2> truth(const Config& c);  // N + 1 poses

struct Measurements {
  std::vector<gtsam::Pose2> odometry;  // N, z_k between x_k and x_{k+1}
  gtsam::Pose2 loop;                   // between x_N and x_0
};
Measurements measure(const Config& c);

struct Solution {
  std::vector<gtsam::Pose2> estimate;  // N + 1
  std::vector<gtsam::Pose2> initial;   // dead reckoning: x_0 composed with every z_k
  Eigen::Matrix3d end_cov;             // marginal covariance of x_N
  Eigen::Matrix3d start_cov;           // marginal covariance of x_0
  Eigen::Matrix3d mid_cov;             // marginal covariance of x_{floor(N/2)}: across the circle for even N
  double end_position_error = 0;       // |t(x_N) - t(truth_N)|, m
  double end_heading_error = 0;        // |wrapped theta difference|, rad
  double end_nees = 0;                 // d^T end_cov^-1 d, d = Log(est_N^-1 truth_N)
  double initial_error = 0, final_error = 0;  // GTSAM graph error (0.5 sum of squared whitened residuals)
  int iterations = 0;
  double isam2_vs_batch = 0;           // max over poses of |Log(batch^-1 isam2)|
};

// Batch Levenberg-Marquardt from dead reckoning, Marginals for the covariances,
// and the same graph through iSAM2 one pose at a time (loop edge last).
Solution solve(const Config& c, bool with_loop);

}  // namespace learn_slam::pose_graph
