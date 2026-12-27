// bal.cpp — load BAL problems, measure reprojection error, solve with Ceres (step-7).
#include "learn_slam/bal.hpp"

#include <ceres/ceres.h>

#include <algorithm>
#include <chrono>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace learn_slam::bal {

namespace {
[[noreturn]] void fail(const std::string& path, const std::string& what) {
  throw std::runtime_error("BAL file " + path + ": " + what);
}
}  // namespace

Problem load(const std::string& path) {
  std::ifstream in(path);
  if (!in) fail(path, "cannot open");
  Problem p;
  long long nc, np, no;
  if (!(in >> nc >> np >> no) || nc <= 0 || np <= 0 || no <= 0 || nc > (1 << 24) || np > (1 << 28) ||
      no > (1LL << 31))
    fail(path, "bad header (expected three positive counts: cameras points observations)");
  p.num_cameras = static_cast<int>(nc);
  p.num_points = static_cast<int>(np);
  // grow while reading: the header alone must not decide how much memory is
  // taken (a corrupt count would otherwise allocate ~48 GB up front)
  p.observations.reserve(static_cast<size_t>(std::min<long long>(no, 1 << 20)));
  for (long long i = 0; i < no; ++i) {
    Observation o;
    if (!(in >> o.camera >> o.point >> o.x >> o.y))
      fail(path, "too few numbers in observation " + std::to_string(i));
    if (o.camera < 0 || o.camera >= p.num_cameras)
      fail(path, "camera index " + std::to_string(o.camera) + " out of range in observation " + std::to_string(i));
    if (o.point < 0 || o.point >= p.num_points)
      fail(path, "point index " + std::to_string(o.point) + " out of range in observation " + std::to_string(i));
    p.observations.push_back(o);
  }
  p.cameras.resize(9 * nc);
  for (double& v : p.cameras)
    if (!(in >> v)) fail(path, "too few numbers in the camera block");
  p.points.resize(3 * np);
  for (double& v : p.points)
    if (!(in >> v)) fail(path, "too few numbers in the point block");
  std::string rest;
  if (in >> rest) fail(path, "unexpected text after the last point: '" + rest + "'");
  return p;
}

std::vector<double> errors(const Problem& p) {
  std::vector<double> e;
  e.reserve(p.observations.size());
  for (const Observation& o : p.observations) {
    double uv[2];
    project(p.camera(o.camera), p.point(o.point), uv);
    e.push_back(std::hypot(uv[0] - o.x, uv[1] - o.y));
  }
  return e;
}

Reprojection reprojection(const Problem& p) {
  std::vector<double> e = errors(p);
  Reprojection r;
  if (e.empty()) return r;
  double sum = 0, sum2 = 0;
  for (double v : e) {
    if (!std::isfinite(v)) ++r.nonfinite;
    sum += v;
    sum2 += v * v;
    // a NaN is never hidden: once max is NaN it stays NaN (self-review: a
    // later finite error used to overwrite it)
    if (std::isnan(r.max)) continue;
    if (std::isnan(v) || v > r.max) r.max = v;
  }
  r.mean = sum / e.size();
  r.rms = std::sqrt(sum2 / e.size());
  r.cost = 0.5 * sum2;
  if (r.nonfinite) {
    r.median = std::nan("");
  } else {
    const size_t m = e.size() / 2;
    std::nth_element(e.begin(), e.begin() + m, e.end());
    r.median = e[m];
    if (e.size() % 2 == 0) r.median = 0.5 * (r.median + *std::max_element(e.begin(), e.begin() + m));
  }
  return r;
}

namespace {
struct Residual {
  Residual(double x, double y) : x(x), y(y) {}
  template <typename T>
  bool operator()(const T* camera, const T* point, T* r) const {
    T uv[2];
    project(camera, point, uv);
    r[0] = uv[0] - x;
    r[1] = uv[1] - y;
    return true;
  }
  double x, y;
};

class CostHistory : public ceres::IterationCallback {
 public:
  explicit CostHistory(std::vector<double>* out) : out_(out) {}
  ceres::CallbackReturnType operator()(const ceres::IterationSummary& s) override {
    out_->push_back(s.cost);  // iteration 0 is the start; later ones the accepted cost
    return ceres::SOLVER_CONTINUE;
  }

 private:
  std::vector<double>* out_;
};
}  // namespace

SolveReport solve(Problem& p, const SolveOptions& o) {
  ceres::Solver::Options opt;
  if (!ceres::StringToLinearSolverType(o.linear_solver, &opt.linear_solver_type))
    throw std::invalid_argument("unknown linear solver: " + o.linear_solver);
  opt.num_threads = o.threads;
  opt.max_num_iterations = o.max_iterations;
  opt.minimizer_progress_to_stdout = false;
  opt.logging_type = ceres::SILENT;

  SolveReport rep;
  rep.before = reprojection(p);
  ceres::Problem problem;
  for (const Observation& ob : p.observations)
    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<Residual, 2, 9, 3>(new Residual(ob.x, ob.y)),
                             nullptr, p.camera(ob.camera), p.point(ob.point));
  CostHistory history(&rep.cost_history);
  opt.callbacks.push_back(&history);
  opt.update_state_every_iteration = false;

  ceres::Solver::Summary s;
  const auto t0 = std::chrono::steady_clock::now();
  ceres::Solve(opt, &problem, &s);
  rep.wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  if (!s.IsSolutionUsable()) throw std::runtime_error("Ceres: " + s.message);
  rep.after = reprojection(p);
  rep.iterations = s.num_successful_steps + s.num_unsuccessful_steps;
  rep.termination = ceres::TerminationTypeToString(s.termination_type);
  rep.total_s = s.total_time_in_seconds;
  rep.linear_solver_s = s.linear_solver_time_in_seconds;
  // Ceres reports the cost of the last iteration only when it was accepted;
  // the history ends with the final cost either way
  if (rep.cost_history.empty() || rep.cost_history.back() != s.final_cost) rep.cost_history.push_back(s.final_cost);
  return rep;
}

}  // namespace learn_slam::bal
