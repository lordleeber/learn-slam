// curve_fit.cpp — Gauss-Newton and Levenberg-Marquardt by hand (step-7).
// References: Madsen, Nielsen & Tingleff, "Methods for non-linear least
// squares problems" (2004), Algorithm 3.16 for LM; slambook ch. 6 for the
// problem. See curve_fit.hpp for the conventions.
#include "learn_slam/curve_fit.hpp"

#include <Eigen/Cholesky>
#include <cmath>
#include <random>

namespace learn_slam::curve_fit {

double model(const Vec3& p, double x) { return std::exp(p[0] * x * x + p[1] * x + p[2]); }

Eigen::VectorXd residuals(const Data& d, const Vec3& p) {
  Eigen::VectorXd r(d.x.size());
  for (size_t i = 0; i < d.x.size(); ++i) r[i] = (model(p, d.x[i]) - d.y[i]) / d.sigma;
  return r;
}

Eigen::MatrixXd jacobian(const Data& d, const Vec3& p) {
  Eigen::MatrixXd J(d.x.size(), 3);
  for (size_t i = 0; i < d.x.size(); ++i) {
    const double x = d.x[i], f = model(p, x) / d.sigma;
    J.row(i) << f * x * x, f * x, f;
  }
  return J;
}

double cost(const Data& d, const Vec3& p) { return 0.5 * residuals(d, p).squaredNorm(); }

Data make_data(const Vec3& truth, int n, double sigma, std::uint32_t seed) {
  std::mt19937 rng(seed);
  // uniform in (0, 1), never 0: (k + 0.5) / 2^32
  auto uniform = [&rng] { return (static_cast<double>(rng()) + 0.5) / 4294967296.0; };
  Data d;
  d.sigma = sigma;
  for (int i = 0; i < n; ++i) {
    const double x = static_cast<double>(i) / n;
    // Box-Muller: one normal sample per pair of uniforms
    const double u1 = uniform(), u2 = uniform();
    const double z = std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * M_PI * u2);
    d.x.push_back(x);
    d.y.push_back(model(truth, x) + sigma * z);
  }
  // with sigma = 0 the data is used as-is (residuals divide by sigma only in
  // the solvers' cost, so a zero sigma would give Inf/NaN: use 1 there)
  if (sigma == 0.0) d.sigma = 1.0;
  return d;
}

namespace {
bool step_small(const Vec3& dp, const Vec3& p, double tol) { return dp.norm() <= tol * (p.norm() + tol); }
}  // namespace

Result gauss_newton(const Data& d, const Vec3& p0, const Options& opt) {
  Result res;
  res.p = p0;
  double F = cost(d, p0);
  res.history.push_back({0, F, 0.0, 0.0, true});
  if (!std::isfinite(F)) {
    res.stop = "nonfinite";
    return res;
  }
  for (int k = 1; k <= opt.max_iterations; ++k) {
    const Eigen::MatrixXd J = jacobian(d, res.p);
    const Eigen::VectorXd r = residuals(d, res.p);
    const Eigen::Matrix3d H = J.transpose() * J;  // Gauss-Newton Hessian
    const Vec3 g = J.transpose() * r;             // gradient of F
    if (g.cwiseAbs().maxCoeff() <= opt.gradient_tol) {
      res.converged = true;
      res.stop = "gradient";
      return res;
    }
    const Eigen::LDLT<Eigen::Matrix3d> ldlt(H);
    // positive definite: every pivot clearly above zero relative to the largest
    const Vec3 D = ldlt.vectorD();
    if (ldlt.info() != Eigen::Success || D.minCoeff() <= 1e-12 * D.cwiseAbs().maxCoeff()) {
      res.stop = "singular";
      return res;
    }
    const Vec3 dp = ldlt.solve(-g);  // H dp = -g
    const Vec3 p_new = res.p + dp;
    const double F_new = cost(d, p_new);
    if (!dp.allFinite() || !std::isfinite(F_new)) {
      res.stop = "nonfinite";  // res.p stays at the last finite point
      return res;
    }
    res.p = p_new;
    F = F_new;
    res.history.push_back({k, F, dp.norm(), 0.0, true});
    if (step_small(dp, res.p, opt.step_tol)) {
      res.converged = true;
      res.stop = "step";
      return res;
    }
  }
  res.stop = "max_iterations";
  return res;
}

Result levenberg_marquardt(const Data& d, const Vec3& p0, const Options& opt) {
  Result res;
  res.p = p0;
  double F = cost(d, p0);
  res.history.push_back({0, F, 0.0, 0.0, true});
  if (!std::isfinite(F)) {
    res.stop = "nonfinite";
    return res;
  }
  Eigen::MatrixXd J = jacobian(d, res.p);
  Eigen::VectorXd r = residuals(d, res.p);
  Eigen::Matrix3d H = J.transpose() * J;
  Vec3 g = J.transpose() * r;
  double mu = opt.tau * H.diagonal().maxCoeff(), nu = 2.0;
  for (int k = 1; k <= opt.max_iterations; ++k) {
    if (g.cwiseAbs().maxCoeff() <= opt.gradient_tol) {
      res.converged = true;
      res.stop = "gradient";
      // this iteration tried no step: drop the entry it would have added
      return res;
    }
    // damped normal equations (H + mu I) dp = -g: mu -> 0 is Gauss-Newton,
    // large mu is a short steepest-descent step of length |g| / mu
    const Eigen::Matrix3d A = H + mu * Eigen::Matrix3d::Identity();
    const Vec3 dp = A.ldlt().solve(-g);
    if (!dp.allFinite()) {
      res.stop = "nonfinite";
      return res;
    }
    if (step_small(dp, res.p, opt.step_tol)) {
      // a short step is convergence only when the damping is not what made it
      // short: with mu above the largest diagonal of J^T J the step is about
      // -g / mu, small because mu is huge (self-review)
      const bool damped = mu > H.diagonal().maxCoeff();
      res.converged = !damped;
      res.stop = damped ? "damping" : "step";
      return res;
    }
    const Vec3 p_new = res.p + dp;
    const double F_new = cost(d, p_new);
    // gain ratio: actual decrease / decrease predicted by the linear model,
    // L(0) - L(dp) = 0.5 dp^T (mu dp - g)
    const double predicted = 0.5 * dp.dot(mu * dp - g);
    const double rho = std::isfinite(F_new) ? (F - F_new) / predicted : -1.0;
    const bool accepted = rho > 0;
    const double mu_used = mu;
    if (accepted) {
      res.p = p_new;
      F = F_new;
      J = jacobian(d, res.p);
      r = residuals(d, res.p);
      H = J.transpose() * J;
      g = J.transpose() * r;
      mu *= std::max(1.0 / 3.0, 1.0 - std::pow(2.0 * rho - 1.0, 3));
      nu = 2.0;
    } else {
      mu *= nu;
      nu *= 2.0;
    }
    res.history.push_back({k, F, dp.norm(), mu_used, accepted});
  }
  res.stop = "max_iterations";
  return res;
}

}  // namespace learn_slam::curve_fit
