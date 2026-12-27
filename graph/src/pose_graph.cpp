// pose_graph.cpp — 2D pose graph in GTSAM, one lap with and without a loop edge (step-8).
#include "learn_slam/pose_graph.hpp"

#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/slam/BetweenFactor.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>

namespace learn_slam::pose_graph {

using gtsam::Pose2;

std::vector<Pose2> truth(const Config& c) {
  // centre (0, r): x_0 at the origin heading +x, counter-clockwise
  std::vector<Pose2> t;
  for (int k = 0; k <= c.steps; ++k) {
    const double a = 2 * M_PI * k / c.steps;
    t.emplace_back(c.radius * std::sin(a), c.radius * (1 - std::cos(a)), k == c.steps ? 0.0 : a);
  }
  return t;
}

namespace {
class Normal {
 public:
  explicit Normal(std::uint32_t seed) : rng_(seed) {}
  double operator()() {  // Box-Muller from mt19937: the same on every compiler
    const double u1 = (static_cast<double>(rng_()) + 0.5) / 4294967296.0;
    const double u2 = (static_cast<double>(rng_()) + 0.5) / 4294967296.0;
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * M_PI * u2);
  }

 private:
  std::mt19937 rng_;
};


// a noise model needs every sigma > 0 (self-review: a zero used to be swapped
// silently for another value); perfect measurements are noise_scale = 0
gtsam::Vector3 model_sigmas(double xy, double theta) {
  if (!(xy > 0) || !(theta > 0)) throw std::invalid_argument("pose_graph: every sigma must be > 0");
  return gtsam::Vector3(xy, xy, theta);
}
}  // namespace

Measurements measure(const Config& c) {
  if (!(c.noise_scale >= 0)) throw std::invalid_argument("pose_graph: noise_scale must be >= 0");
  const std::vector<Pose2> t = truth(c);
  Normal raw(c.seed);
  auto n = [&raw, &c] { return c.noise_scale * raw(); };
  Measurements m;
  for (int k = 0; k < c.steps; ++k) {
    const gtsam::Vector3 d(c.odom_sigma_xy * n(), c.odom_sigma_xy * n(), c.odom_sigma_theta * n());
    m.odometry.push_back(t[k].between(t[k + 1]) * Pose2::Expmap(d));
  }
  const gtsam::Vector3 d(c.loop_sigma_xy * n(), c.loop_sigma_xy * n(), c.loop_sigma_theta * n());
  m.loop = t[c.steps].between(t[0]) * Pose2::Expmap(d);
  return m;
}

Solution solve(const Config& c, bool with_loop) {
  const std::vector<Pose2> t = truth(c);
  const Measurements z = measure(c);
  auto prior = gtsam::noiseModel::Diagonal::Sigmas(model_sigmas(c.prior_sigma_xy, c.prior_sigma_theta));
  auto odom = gtsam::noiseModel::Diagonal::Sigmas(model_sigmas(c.odom_sigma_xy, c.odom_sigma_theta));
  auto loop = gtsam::noiseModel::Diagonal::Sigmas(model_sigmas(c.loop_sigma_xy, c.loop_sigma_theta));

  gtsam::NonlinearFactorGraph g;
  gtsam::Values init;
  Solution s;
  g.addPrior<Pose2>(0, t[0], prior);
  init.insert(0, t[0]);
  s.initial.push_back(t[0]);
  for (int k = 0; k < c.steps; ++k) {
    g.emplace_shared<gtsam::BetweenFactor<Pose2>>(k, k + 1, z.odometry[k], odom);
    s.initial.push_back(s.initial.back() * z.odometry[k]);  // dead reckoning
    init.insert(k + 1, s.initial.back());
  }
  if (with_loop) g.emplace_shared<gtsam::BetweenFactor<Pose2>>(c.steps, 0, z.loop, loop);

  gtsam::LevenbergMarquardtParams p;
  p.setRelativeErrorTol(1e-12);
  p.setAbsoluteErrorTol(1e-15);
  p.setMaxIterations(100);
  gtsam::LevenbergMarquardtOptimizer opt(g, init, p);
  const gtsam::Values est = opt.optimize();
  s.iterations = static_cast<int>(opt.iterations());
  s.initial_error = g.error(init);
  s.final_error = g.error(est);
  for (int k = 0; k <= c.steps; ++k) s.estimate.push_back(est.at<Pose2>(k));

  const gtsam::Marginals m(g, est);
  s.end_cov = m.marginalCovariance(c.steps);
  s.start_cov = m.marginalCovariance(0);
  s.mid_cov = m.marginalCovariance(c.steps / 2);
  const Pose2& e = s.estimate.back();
  s.end_position_error = (e.translation() - t.back().translation()).norm();
  s.end_heading_error = std::abs(Pose2::Logmap(e.between(t.back()))(2));
  const gtsam::Vector3 d = Pose2::Logmap(e.between(t.back()));
  s.end_nees = d.dot(s.end_cov.ldlt().solve(d));

  // iSAM2: the same factors, one pose per update, the loop edge with the last one
  gtsam::ISAM2Params ip;
  ip.relinearizeThreshold = 0.0;  // relinearise everything that changed
  ip.relinearizeSkip = 1;
  gtsam::ISAM2 isam(ip);
  {
    gtsam::NonlinearFactorGraph f;
    gtsam::Values v;
    f.addPrior<Pose2>(0, t[0], prior);
    v.insert(0, t[0]);
    isam.update(f, v);
  }
  for (int k = 0; k < c.steps; ++k) {
    gtsam::NonlinearFactorGraph f;
    gtsam::Values v;
    f.emplace_shared<gtsam::BetweenFactor<Pose2>>(k, k + 1, z.odometry[k], odom);
    if (with_loop && k == c.steps - 1) f.emplace_shared<gtsam::BetweenFactor<Pose2>>(c.steps, 0, z.loop, loop);
    v.insert(k + 1, s.initial[k + 1]);
    isam.update(f, v);
  }
  // a few extra updates let the last relinearisation settle
  for (int i = 0; i < 5; ++i) isam.update();
  const gtsam::Values inc = isam.calculateEstimate();
  for (int k = 0; k <= c.steps; ++k)
    s.isam2_vs_batch = std::max(s.isam2_vs_batch, Pose2::Logmap(s.estimate[k].between(inc.at<Pose2>(k))).norm());
  return s;
}

}  // namespace learn_slam::pose_graph
