// curve_fit.hpp — step-7: Gauss-Newton and Levenberg-Marquardt by hand, on
// the textbook problem y = exp(a x^2 + b x + c) + noise (slambook ch. 6).
//
// Conventions (the same as Ceres, so the two can be compared number for number):
//   residual  r_i(p) = (f(x_i; p) - y_i) / sigma,  f = exp(a x^2 + b x + c)
//   cost      F(p)   = 0.5 * sum_i r_i^2
//   Jacobian  J_ij   = d r_i / d p_j = f(x_i; p) * [x_i^2, x_i, 1]_j / sigma
// Eigen is used for the 3x3 normal equations only; nothing comes from a solver library.
#pragma once
#include <Eigen/Core>
#include <cstdint>
#include <string>
#include <vector>

namespace learn_slam::curve_fit {

using Vec3 = Eigen::Vector3d;  // p = [a, b, c]

struct Data {
  std::vector<double> x, y;
  double sigma = 1.0;
};

double model(const Vec3& p, double x);
Eigen::VectorXd residuals(const Data& d, const Vec3& p);
Eigen::MatrixXd jacobian(const Data& d, const Vec3& p);  // n x 3
double cost(const Data& d, const Vec3& p);

// x_i = i / n (i = 0..n-1), y_i = f(x_i; truth) + N(0, sigma^2).
// The noise comes from std::mt19937 (its output is fixed by the standard) and
// a Box-Muller transform written here, so every compiler gives the same data
// (std::normal_distribution is not portable between standard libraries).
Data make_data(const Vec3& truth, int n, double sigma, std::uint32_t seed);

struct Options {
  int max_iterations = 100;
  // stop when |dp| <= step_tol * (|p| + step_tol)
  double step_tol = 1e-12;
  // stop when the largest gradient component is below this
  double gradient_tol = 1e-12;
  // LM only: initial damping mu0 = tau * max(diag(J^T J)) (Madsen-Nielsen-Tingleff)
  double tau = 1e-3;
};

struct Iteration {
  int iteration;      // 0 = the start point
  double cost;        // F(p) after this iteration (accepted steps only change it)
  double step_norm;   // |dp| tried in this iteration (0 for iteration 0)
  double lambda;      // LM damping used (0 for GN)
  bool accepted;      // GN: always true; LM: the step lowered the cost
};

struct Result {
  Vec3 p = Vec3::Zero();
  std::vector<Iteration> history;  // history.front() is the start point
  bool converged = false;
  // "step", "gradient", "max_iterations", "singular" (J^T J not positive
  // definite), "nonfinite" (cost or step became NaN/Inf), "damping" (LM
  // only: the step got short because mu grew, not converged)
  std::string stop;
};

Result gauss_newton(const Data& d, const Vec3& p0, const Options& opt = {});
Result levenberg_marquardt(const Data& d, const Vec3& p0, const Options& opt = {});

}  // namespace learn_slam::curve_fit
