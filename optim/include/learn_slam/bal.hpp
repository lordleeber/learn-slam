// bal.hpp — step-7: Bundle Adjustment in the Large (BAL) problems solved with Ceres.
//
// File format (https://grail.cs.washington.edu/projects/bal):
//   <num_cameras> <num_points> <num_observations>
//   <camera_index> <point_index> <x> <y>        (num_observations lines)
//   9 numbers per camera: angle-axis R (3), t (3), f, k1, k2
//   3 numbers per point
// Camera model (Bundler / Noah Snavely): P = R X + t; p = -P / P.z;
//   r = 1 + k1 |p|^2 + k2 |p|^4; projection = f * r * p.
// Observations are in pixels relative to the image centre.
#pragma once
#include <Eigen/Core>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace learn_slam::bal {

struct Observation {
  int camera = 0, point = 0;
  double x = 0, y = 0;
};

struct Problem {
  int num_cameras = 0, num_points = 0;
  std::vector<Observation> observations;
  std::vector<double> cameras;  // 9 * num_cameras
  std::vector<double> points;   // 3 * num_points
  double* camera(int i) { return cameras.data() + 9 * i; }
  double* point(int i) { return points.data() + 3 * i; }
  const double* camera(int i) const { return cameras.data() + 9 * i; }
  const double* point(int i) const { return points.data() + 3 * i; }
};

// Throws std::runtime_error naming the file and what was wrong: a missing or
// unreadable file, a bad header, an index out of range, too few numbers, or
// anything left after the last point.
Problem load(const std::string& path);

// Rotate by angle-axis w (Rodrigues), written for any scalar type (double,
// or ceres::Jet for automatic differentiation):
//   R X = X + A (w x X) + B w x (w x X),  A = sin(t)/t,  B = (1 - cos t)/t^2,  t = |w|.
// A and B are taken as functions of t^2: below t = 0.25 from their Taylor
// series (as lie/ does in step-6), above it in closed form. Dividing by t
// near 0 is what makes the closed form lose its derivative there: the test
// against a series reference found Ceres' AngleAxisRotatePoint off by
// ~1.2 t |X| for t below 1.5e-8 and up to ~3e-9 |X| just above it.
template <typename T>
void rotate(const T* w, const T* X, T* out) {
  using std::cos;
  using std::sin;
  using std::sqrt;
  const T t2 = w[0] * w[0] + w[1] * w[1] + w[2] * w[2];
  T A, B;
  if (t2 < T(0.0625)) {
    // sum_k (-t^2)^k / (2k+1)!  and  sum_k (-t^2)^k / (2k+2)!, Horner, 8 terms
    // (the next term is below 0.0625^8 / 17! ~ 4e-25)
    A = T(1), B = T(1);
    const double fa[8] = {1.0 / 6, 1.0 / 20, 1.0 / 42, 1.0 / 72, 1.0 / 110, 1.0 / 156, 1.0 / 210, 1.0 / 272};
    const double fb[8] = {1.0 / 12, 1.0 / 30, 1.0 / 56, 1.0 / 90, 1.0 / 132, 1.0 / 182, 1.0 / 240, 1.0 / 306};
    for (int k = 7; k >= 0; --k) {
      A = T(1) - t2 * fa[k] * A;
      B = T(1) - t2 * fb[k] * B;
    }
    B = B * T(0.5);
  } else {
    const T t = sqrt(t2);
    A = sin(t) / t;
    B = (T(1) - cos(t)) / t2;
  }
  const T wxX[3] = {w[1] * X[2] - w[2] * X[1], w[2] * X[0] - w[0] * X[2], w[0] * X[1] - w[1] * X[0]};
  const T wxwxX[3] = {w[1] * wxX[2] - w[2] * wxX[1], w[2] * wxX[0] - w[0] * wxX[2], w[0] * wxX[1] - w[1] * wxX[0]};
  for (int i = 0; i < 3; ++i) out[i] = X[i] + A * wxX[i] + B * wxwxX[i];
}

template <typename T>
void project(const T* camera, const T* point, T* uv) {
  T P[3];
  rotate(camera, point, P);
  P[0] += camera[3];
  P[1] += camera[4];
  P[2] += camera[5];
  const T xp = -P[0] / P[2], yp = -P[1] / P[2];
  const T r2 = xp * xp + yp * yp;
  const T d = T(1) + r2 * (camera[7] + camera[8] * r2);
  uv[0] = camera[6] * d * xp;
  uv[1] = camera[6] * d * yp;
}

struct Reprojection {
  double mean = 0, median = 0, rms = 0, max = 0;  // pixels, over observations
  double cost = 0;  // 0.5 * sum |projection - observation|^2 (Ceres' cost)
  int nonfinite = 0;
};
// Per-observation error |projection - observation| in pixels.
std::vector<double> errors(const Problem& p);
Reprojection reprojection(const Problem& p);

struct SolveOptions {
  std::string linear_solver = "SPARSE_SCHUR";  // a ceres::LinearSolverType name
  int threads = 1;
  int max_iterations = 100;
};

struct SolveReport {
  Reprojection before, after;
  int iterations = 0;        // successful + unsuccessful steps
  std::string termination;   // ceres::TerminationTypeToString
  double total_s = 0;        // Ceres' total_time_in_seconds
  double linear_solver_s = 0;
  double wall_s = 0;         // around Solve(), steady clock
  std::vector<double> cost_history;  // initial cost, then after every iteration
};

// Solve in place (cameras and points change). Every residual uses project<>
// above through ceres::AutoDiffCostFunction, with no robust loss.
SolveReport solve(Problem& p, const SolveOptions& o);

}  // namespace learn_slam::bal
