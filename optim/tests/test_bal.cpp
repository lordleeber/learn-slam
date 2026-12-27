// Spec for bal (step-7). The other side: Ceres' own angle-axis rotation
// (ceres/rotation.h) and the BAL residual that ships with Ceres
// (examples/snavely_reprojection_error.h), compiled from the pinned source.
#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <gtest/gtest.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <random>
#include <unistd.h>

#include "learn_slam/bal.hpp"
#include "learn_slam/lie.hpp"  // step-6, tested against Sophus
#include "snavely_reprojection_error.h"

using namespace learn_slam::bal;

namespace {
std::mt19937 rng(20261227);
double uni(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }

// A camera that sees points near the origin: BAL cameras look down -z.
void random_camera(double* c, double angle) {
  double axis[3] = {uni(-1, 1), uni(-1, 1), uni(-1, 1)};
  const double n = std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
  for (int i = 0; i < 3; ++i) c[i] = axis[i] / n * angle;
  c[3] = uni(-1, 1), c[4] = uni(-1, 1), c[5] = uni(-12, -8);
  c[6] = uni(400, 800), c[7] = uni(-0.3, 0.3), c[8] = uni(-0.05, 0.05);
}

std::string write(const std::string& name, const std::string& text) {
  // one name per process: two runs at once must not share fixtures (self-review)
  const auto p = std::filesystem::temp_directory_path() /
                 ("learn_slam_bal_" + std::to_string(::getpid()) + "_" + name);
  std::ofstream(p) << text;
  return p.string();
}

void expect_throw_mentioning(const std::string& path, const std::string& what) {
  try {
    load(path);
    ADD_FAILURE() << "no exception for " << what;
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find(what), std::string::npos) << e.what();
    EXPECT_NE(std::string(e.what()).find(path), std::string::npos) << e.what();
  }
}

// A small exact problem: every observation is the projection itself.
Problem synthetic(int nc, int np) {
  Problem p;
  p.num_cameras = nc, p.num_points = np;
  p.cameras.resize(9 * nc), p.points.resize(3 * np);
  for (int i = 0; i < nc; ++i) random_camera(p.camera(i), uni(0.0, 0.3));
  for (int j = 0; j < np; ++j)
    for (int k = 0; k < 3; ++k) p.point(j)[k] = uni(-2, 2);
  for (int i = 0; i < nc; ++i)
    for (int j = 0; j < np; ++j) {
      double uv[2];
      project(p.camera(i), p.point(j), uv);
      p.observations.push_back({i, j, uv[0], uv[1]});
    }
  return p;
}
}  // namespace

TEST(Bal, RotateMatchesCeres) {
  for (double angle : {0.0, 1e-12, 1e-8, 1e-4, 0.3, 1.5, 3.0, 3.14159}) {
    for (int k = 0; k < 50; ++k) {
      double c[9], X[3] = {uni(-5, 5), uni(-5, 5), uni(-5, 5)}, mine[3], ref[3];
      random_camera(c, angle);
      rotate(c, X, mine);
      ceres::AngleAxisRotatePoint(c, X, ref);
      for (int i = 0; i < 3; ++i) EXPECT_NEAR(mine[i], ref[i], 1e-12 * 5) << "angle " << angle;
    }
  }
}

TEST(Bal, ProjectionMatchesTheResidualThatShipsWithCeres) {
  for (double angle : {0.0, 1e-10, 0.2, 2.0}) {
    for (int k = 0; k < 50; ++k) {
      double c[9], X[3] = {uni(-2, 2), uni(-2, 2), uni(-2, 2)}, uv[2], r[2];
      random_camera(c, angle);
      project(c, X, uv);
      // observed = 0, so Ceres' residual (predicted - observed) is the projection
      ceres::examples::SnavelyReprojectionError(0.0, 0.0)(c, X, r);
      EXPECT_NEAR(uv[0], r[0], 1e-10 * (1 + std::abs(r[0])));
      EXPECT_NEAR(uv[1], r[1], 1e-10 * (1 + std::abs(r[1])));
    }
  }
}

namespace {
struct Mine {
  template <typename T>
  bool operator()(const T* c, const T* X, T* r) const {
    project(c, X, r);
    return true;
  }
};
}  // namespace

namespace {
struct Rot {
  template <typename T>
  bool operator()(const T* w, const T* X, T* r) const {
    rotate(w, X, r);
    return true;
  }
};
}  // namespace

// d(R(w) X)/dw = -R hat(X) Jr(w), with R and Jr from step-6's lie library.
TEST(Bal, RotationJacobianMatchesTheLieGroupFormula) {
  ceres::AutoDiffCostFunction<Rot, 3, 3, 3> f(new Rot);
  for (double angle : {0.0, 1e-12, 1e-10, 1e-8, 2e-8, 1e-7, 1e-6, 1e-4, 0.1, 0.2499, 0.2501, 1.0, 3.0}) {
    for (int k = 0; k < 50; ++k) {
      double c[9], X[3] = {uni(-5, 5), uni(-5, 5), uni(-5, 5)}, r[3], Jw[9], JX[9];
      random_camera(c, angle);
      const double* params[2] = {c, X};
      double* J[2] = {Jw, JX};
      ASSERT_TRUE(f.Evaluate(params, r, J));
      namespace so3 = learn_slam::so3;
      const learn_slam::Vec3 w(c[0], c[1], c[2]), x(X[0], X[1], X[2]);
      const learn_slam::Mat3 R = so3::Exp(w), ref = -R * so3::hat(x) * so3::Jr(w);
      const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> mine(Jw), dX(JX);
      EXPECT_LT((mine - ref).cwiseAbs().maxCoeff(), 1e-13 * (1 + x.norm())) << "angle " << angle;
      EXPECT_LT((dX - R).cwiseAbs().maxCoeff(), 1e-14) << "angle " << angle;
    }
  }
}

TEST(Bal, AutomaticDerivativesMatchCeresResidual) {
  ceres::AutoDiffCostFunction<Mine, 2, 9, 3> mine(new Mine);
  ceres::AutoDiffCostFunction<ceres::examples::SnavelyReprojectionError, 2, 9, 3> ref(
      new ceres::examples::SnavelyReprojectionError(0.0, 0.0));
  // Ceres' own rotation derivative is off by ~t |X| for tiny t != 0 (see
  // bal.hpp), so tiny angles are left to the Lie-group test above; at exactly
  // 0 Ceres switches to a branch that is exact.
  for (double angle : {0.0, 1e-3, 0.2, 2.0}) {
    for (int k = 0; k < 20; ++k) {
      double c[9], X[3] = {uni(-2, 2), uni(-2, 2), uni(-2, 2)};
      random_camera(c, angle);
      const double* params[2] = {c, X};
      double r1[2], r2[2], Jc1[18], Jc2[18], Jx1[6], Jx2[6];
      double* J1[2] = {Jc1, Jx1};
      double* J2[2] = {Jc2, Jx2};
      ASSERT_TRUE(mine.Evaluate(params, r1, J1));
      ASSERT_TRUE(ref.Evaluate(params, r2, J2));
      for (int i = 0; i < 18; ++i) EXPECT_NEAR(Jc1[i], Jc2[i], 1e-9 * (1 + std::abs(Jc2[i]))) << "angle " << angle;
      for (int i = 0; i < 6; ++i) EXPECT_NEAR(Jx1[i], Jx2[i], 1e-9 * (1 + std::abs(Jx2[i]))) << "angle " << angle;
    }
  }
}

TEST(Bal, LoadReadsEveryNumber) {
  std::string t = "2 2 3\n0 0 1.5 -2.5\n1 0 3e1 4\n1 1 -0.25 0.5\n";
  for (int i = 0; i < 18; ++i) t += std::to_string(i + 1) + "\n";
  for (int i = 0; i < 6; ++i) t += std::to_string(-(i + 1)) + ".5\n";
  const std::string f = write("ok.txt", t);
  const Problem p = load(f);
  EXPECT_EQ(p.num_cameras, 2);
  EXPECT_EQ(p.num_points, 2);
  ASSERT_EQ(p.observations.size(), 3u);
  EXPECT_EQ(p.observations[1].camera, 1);
  EXPECT_EQ(p.observations[1].point, 0);
  EXPECT_DOUBLE_EQ(p.observations[1].x, 30.0);
  EXPECT_DOUBLE_EQ(p.observations[0].y, -2.5);
  ASSERT_EQ(p.cameras.size(), 18u);
  ASSERT_EQ(p.points.size(), 6u);
  EXPECT_DOUBLE_EQ(p.camera(1)[8], 18.0);
  EXPECT_DOUBLE_EQ(p.point(1)[2], -6.5);
}

TEST(Bal, LoadRejectsBrokenFiles) {
  expect_throw_mentioning("/nonexistent/learn_slam.txt", "cannot open");
  expect_throw_mentioning(write("empty.txt", ""), "header");
  expect_throw_mentioning(write("neg.txt", "1 -1 0\n"), "header");
  expect_throw_mentioning(write("cam.txt", "1 1 1\n1 0 0 0\n0 0 0 0 0 0 0 0 0\n0 0 0\n"), "camera index");
  expect_throw_mentioning(write("pt.txt", "1 1 1\n0 3 0 0\n0 0 0 0 0 0 0 0 0\n0 0 0\n"), "point index");
  expect_throw_mentioning(write("short.txt", "1 1 1\n0 0 0 0\n0 0 0 0 0 0 0 0 0\n0 0\n"), "too few");
  expect_throw_mentioning(write("junk.txt", "1 1 1\n0 0 0 0\n0 0 0 0 0 0 0 0 0\n0 0 0\nx\n"), "after the last point");
  expect_throw_mentioning(write("nan.txt", "1 1 1\n0 0 abc 0\n0 0 0 0 0 0 0 0 0\n0 0 0\n"), "too few");
}

TEST(Bal, LoadFailsCleanlyWhenTheHeaderOverstatesTheObservations) {
  // self-review: the header used to size the observation array before any
  // data was read, so a corrupt count could take ~48 GB
  const std::string f = write("huge.txt", "1 1 2000000000\n0 0 1 2\n");
  expect_throw_mentioning(f, "too few");
}

TEST(Bal, ReprojectionStatistics) {
  Problem p = synthetic(2, 5);  // 10 observations, all exact
  Reprojection r = reprojection(p);
  EXPECT_LT(r.max, 1e-9);
  p.observations[3].x += 3, p.observations[3].y -= 4;  // one 5-pixel error
  const std::vector<double> e = errors(p);
  ASSERT_EQ(e.size(), 10u);
  EXPECT_NEAR(e[3], 5.0, 1e-9);
  r = reprojection(p);
  EXPECT_NEAR(r.mean, 0.5, 1e-9);
  EXPECT_NEAR(r.max, 5.0, 1e-9);
  EXPECT_NEAR(r.median, 0.0, 1e-9);
  EXPECT_NEAR(r.rms, std::sqrt(25.0 / 10), 1e-9);
  EXPECT_NEAR(r.cost, 12.5, 1e-9);
  EXPECT_EQ(r.nonfinite, 0);
  p.point(0)[2] = std::nan("");  // camera 0 and 1 both see point 0
  r = reprojection(p);
  EXPECT_EQ(r.nonfinite, 2);
  EXPECT_TRUE(std::isnan(r.mean));  // never hidden
  EXPECT_TRUE(std::isnan(r.max));   // not even by the finite errors after it (self-review)
}

TEST(Bal, SolveRecoversAPerturbedSyntheticProblem) {
  for (const char* solver : {"DENSE_SCHUR", "SPARSE_SCHUR"}) {
    Problem p = synthetic(4, 40);
    std::normal_distribution<double> n(0, 1);
    for (double& v : p.points) v += 0.05 * n(rng);
    for (int i = 0; i < p.num_cameras; ++i)
      for (int k = 0; k < 6; ++k) p.camera(i)[k] += 0.01 * n(rng);
    SolveOptions o;
    o.linear_solver = solver;
    const SolveReport s = solve(p, o);
    EXPECT_GT(s.before.mean, 1.0) << solver;
    EXPECT_LT(s.after.mean, 1e-6) << solver;
    EXPECT_GT(s.iterations, 0);
    EXPECT_GT(s.total_s, 0.0);
    EXPECT_GT(s.wall_s, 0.0);
    ASSERT_GE(s.cost_history.size(), 2u);
    EXPECT_NEAR(s.cost_history.front(), s.before.cost, 1e-9 * s.before.cost);
    EXPECT_NEAR(s.cost_history.back(), s.after.cost, 1e-9 * (1 + s.before.cost));
    // the problem itself was changed in place
    EXPECT_NEAR(reprojection(p).mean, s.after.mean, 1e-12);
  }
}

TEST(Bal, SolveRejectsAnUnknownLinearSolver) {
  Problem p = synthetic(2, 5);
  SolveOptions o;
  o.linear_solver = "NO_SUCH_SOLVER";
  EXPECT_THROW(solve(p, o), std::invalid_argument);
}
