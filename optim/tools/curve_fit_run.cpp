// curve_fit_run — step-7 acceptance numbers for the hand-written GN and LM.
// Fits y = exp(a x^2 + b x + c) to data from curve_fit::make_data and prints
// JSON: both results, their cost curves, the error of every parameter against
// the truth, Ceres' optimum of the same residuals, and the standard error of
// each parameter that the noise alone implies (from (J^T J)^-1 at the optimum).
//
// Usage: curve_fit_run [--n N] [--sigma S] [--seed K] [--truth a,b,c]
//                      [--start a,b,c] [--monte-carlo M]
// Defaults are slambook ch. 6: n 100, sigma 1, truth 1,2,1, start 2,-1,5; seed 1.
// --monte-carlo M repeats the GN fit for seeds K..K+M-1 and adds a summary.
// Exit 1 when the Ceres reference solve is not usable (the JSON says so too).
#include <ceres/ceres.h>

#include <Eigen/LU>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

#include "json.hpp"
#include "learn_slam/curve_fit.hpp"

using namespace learn_slam;
using namespace learn_slam::curve_fit;
using json::arr;
using json::num;
using json::str;

namespace {
struct CeresResidual {
  CeresResidual(double x, double y, double s) : x(x), y(y), s(s) {}
  template <typename T>
  bool operator()(const T* p, T* r) const {
    r[0] = (exp(p[0] * x * x + p[1] * x + p[2]) - y) / s;
    return true;
  }
  double x, y, s;
};

[[noreturn]] void usage(const std::string& why) {
  std::cerr << "curve_fit_run: " << why << "\n"
            << "usage: curve_fit_run [--n N] [--sigma S] [--seed K] [--truth a,b,c] [--start a,b,c] "
               "[--monte-carlo M]\n";
  std::exit(2);
}

double parse_double(const std::string& s) {
  size_t used = 0;
  double v = 0;
  try {
    v = std::stod(s, &used);
  } catch (const std::exception&) {
    usage("not a number: " + s);
  }
  if (used != s.size() || !std::isfinite(v)) usage("not a number: " + s);
  return v;
}

long parse_int(const std::string& s, long lo, long hi) {
  size_t used = 0;
  long v = 0;
  try {
    v = std::stol(s, &used);
  } catch (const std::exception&) {
    usage("not an integer: " + s);
  }
  if (used != s.size() || v < lo || v > hi) usage("out of range: " + s);
  return v;
}

Vec3 parse_vec3(const std::string& s) {
  Vec3 v;
  size_t a = 0;
  for (int i = 0; i < 3; ++i) {
    const size_t b = s.find(',', a);
    if ((i < 2) != (b != std::string::npos)) usage("expected a,b,c: " + s);
    v[i] = parse_double(s.substr(a, b == std::string::npos ? std::string::npos : b - a));
    a = b + 1;
  }
  return v;
}

std::string history_json(const Result& r) {
  std::string o = "[";
  for (size_t i = 0; i < r.history.size(); ++i) {
    const Iteration& it = r.history[i];
    o += std::string(i ? ", " : "") + "{\"iteration\": " + std::to_string(it.iteration) + ", \"cost\": " + num(it.cost) +
         ", \"step_norm\": " + num(it.step_norm) + ", \"lambda\": " + num(it.lambda) +
         ", \"accepted\": " + (it.accepted ? "true" : "false") + "}";
  }
  return o + "]";
}

std::string result_json(const Result& r, const Vec3& truth, const Data& d) {
  const Vec3 err = (r.p - truth).cwiseAbs();
  return "{\"p\": " + arr(r.p) + ", \"abs_error\": " + arr(err) + ", \"max_abs_error\": " + num(err.maxCoeff()) +
         ", \"cost\": " + num(cost(d, r.p)) + ", \"converged\": " + (r.converged ? "true" : "false") +
         ", \"stop\": " + str(r.stop) + ", \"iterations\": " + std::to_string(r.history.size() - 1) +
         ", \"history\": " + history_json(r) + "}";
}
}  // namespace

int main(int argc, char** argv) {
  int n = 100;
  double sigma = 1.0;
  long seed = 1, mc = 0;
  Vec3 truth(1, 2, 1), start(2, -1, 5);
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (i + 1 >= argc) usage("missing value for " + a);
    const std::string v = argv[++i];
    if (a == "--n") n = static_cast<int>(parse_int(v, 3, 10000000));
    else if (a == "--sigma") sigma = parse_double(v);
    else if (a == "--seed") seed = parse_int(v, 0, 4294967295L);
    else if (a == "--truth") truth = parse_vec3(v);
    else if (a == "--start") start = parse_vec3(v);
    else if (a == "--monte-carlo") mc = parse_int(v, 1, 100000);
    else usage("unknown option " + a);
  }
  if (sigma < 0) usage("--sigma must be >= 0");

  const Data d = make_data(truth, n, sigma, static_cast<std::uint32_t>(seed));
  const Result gn = gauss_newton(d, start), lm = levenberg_marquardt(d, start);

  Vec3 cp = start;
  ceres::Problem problem;
  for (size_t i = 0; i < d.x.size(); ++i)
    problem.AddResidualBlock(
        new ceres::AutoDiffCostFunction<CeresResidual, 1, 3>(new CeresResidual(d.x[i], d.y[i], d.sigma)), nullptr,
        cp.data());
  ceres::Solver::Options o;
  o.linear_solver_type = ceres::DENSE_QR;
  o.max_num_iterations = 500;
  o.function_tolerance = o.gradient_tolerance = o.parameter_tolerance = 1e-16;
  ceres::Solver::Summary s;
  ceres::Solve(o, &problem, &s);

  // standard error from the noise alone: Cov(p) ~ (J^T J)^-1 for residuals
  // already divided by sigma (needs sigma > 0)
  // only at a converged GN: (J^T J)^-1 anywhere else is not the noise's (self-review)
  Vec3 se = Vec3::Constant(std::nan(""));
  if (sigma > 0 && gn.converged) {
    const Eigen::MatrixXd J = jacobian(d, gn.p);
    const Eigen::Matrix3d cov = (J.transpose() * J).inverse();
    se = cov.diagonal().cwiseSqrt();
  }

  std::cout << "{\"data\": {\"n\": " << n << ", \"sigma\": " << num(sigma) << ", \"seed\": " << seed
            << ", \"model\": \"y = exp(a x^2 + b x + c) + N(0, sigma^2), x_i = i/n\"},\n"
            << " \"truth\": " << arr(truth) << ", \"start\": " << arr(start) << ",\n"
            << " \"gn\": " << result_json(gn, truth, d) << ",\n"
            << " \"lm\": " << result_json(lm, truth, d) << ",\n"
            << " \"ceres\": {\"p\": " << arr(cp) << ", \"cost\": " << num(cost(d, cp))
            << ", \"iterations\": " << s.iterations.size() - 1
            << ", \"termination\": " << str(ceres::TerminationTypeToString(s.termination_type))
            << ", \"usable\": " << (s.IsSolutionUsable() ? "true" : "false") << "},\n"
            << " \"gn_minus_ceres\": " << num((gn.p - cp).cwiseAbs().maxCoeff()) << ",\n"
            << " \"std_error\": " << arr(se);
  if (mc > 0) {
    // GN only, from the same start, for seeds seed .. seed+mc-1
    int all_within = 0, not_converged = 0;
    Vec3 worst = Vec3::Zero(), sum = Vec3::Zero();
    for (long k = 0; k < mc; ++k) {
      const Data dk = make_data(truth, n, sigma, static_cast<std::uint32_t>(seed + k));
      const Result r = gauss_newton(dk, start);
      if (!r.converged) {
        ++not_converged;
        continue;
      }
      const Vec3 e = (r.p - truth).cwiseAbs();
      sum += e;
      worst = worst.cwiseMax(e);
      if (e.maxCoeff() < 0.05) ++all_within;
    }
    const int ok = static_cast<int>(mc) - not_converged;
    std::cout << ",\n \"monte_carlo\": {\"runs\": " << mc << ", \"not_converged\": " << not_converged
              << ", \"all_within_0.05\": " << all_within << ", \"mean_abs_error\": " << arr(sum / std::max(ok, 1))
              << ", \"max_abs_error\": " << arr(worst) << "}";
  }
  std::cout << "}\n";
  // the comparison with Ceres means nothing when Ceres failed: say so in the exit code
  return s.IsSolutionUsable() ? 0 : 1;
}
