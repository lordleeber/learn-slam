// Spec for curve_fit (step-7): Gauss-Newton and Levenberg-Marquardt by hand.
// The other side is Ceres: the same residuals solved by ceres::Solve must give
// the same optimum. Written before curve_fit.cpp.
#include <ceres/ceres.h>
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "learn_slam/curve_fit.hpp"

using namespace learn_slam::curve_fit;

namespace {
const Vec3 kTruth(1.0, 2.0, 1.0);   // slambook ch. 6
const Vec3 kStart(2.0, -1.0, 5.0);  // slambook's start point

struct CeresResidual {
  CeresResidual(double x, double y, double s) : x(x), y(y), s(s) {}
  template <typename T>
  bool operator()(const T* p, T* r) const {
    r[0] = (exp(p[0] * x * x + p[1] * x + p[2]) - y) / s;
    return true;
  }
  double x, y, s;
};

Vec3 ceres_optimum(const Data& d, Vec3 p) {
  ceres::Problem problem;
  for (size_t i = 0; i < d.x.size(); ++i)
    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<CeresResidual, 1, 3>(
                                 new CeresResidual(d.x[i], d.y[i], d.sigma)),
                             nullptr, p.data());
  ceres::Solver::Options o;
  o.linear_solver_type = ceres::DENSE_QR;
  o.max_num_iterations = 500;
  o.function_tolerance = o.gradient_tolerance = o.parameter_tolerance = 1e-16;
  ceres::Solver::Summary s;
  ceres::Solve(o, &problem, &s);
  EXPECT_TRUE(s.IsSolutionUsable()) << s.BriefReport();
  return p;
}
}  // namespace

TEST(CurveFit, ModelResidualCost) {
  const Vec3 p(0.5, -1.0, 0.25);
  EXPECT_DOUBLE_EQ(model(p, 2.0), std::exp(0.5 * 4 - 2.0 + 0.25));
  Data d{{0.0, 1.0, 2.0}, {1.0, 2.0, 3.0}, 0.5};
  const Eigen::VectorXd r = residuals(d, p);
  ASSERT_EQ(r.size(), 3);
  for (int i = 0; i < 3; ++i) EXPECT_DOUBLE_EQ(r[i], (model(p, d.x[i]) - d.y[i]) / 0.5);
  EXPECT_DOUBLE_EQ(cost(d, p), 0.5 * r.squaredNorm());
}

TEST(CurveFit, JacobianMatchesNumericDifferentiation) {
  const Data d = make_data(kTruth, 50, 1.0, 3);
  for (const Vec3& p : {kTruth, kStart, Vec3(-1.0, 0.5, -2.0)}) {
    const Eigen::MatrixXd J = jacobian(d, p);
    ASSERT_EQ(J.rows(), 50);
    ASSERT_EQ(J.cols(), 3);
    for (int j = 0; j < 3; ++j) {
      const double h = 1e-6;
      Vec3 pp = p, pm = p;
      pp[j] += h;
      pm[j] -= h;
      const Eigen::VectorXd num = (residuals(d, pp) - residuals(d, pm)) / (2 * h);
      EXPECT_LT((J.col(j) - num).norm() / num.norm(), 1e-6) << "column " << j;
    }
  }
}

TEST(CurveFit, DataIsReproducibleAndHasTheRequestedNoise) {
  const Data a = make_data(kTruth, 100, 1.0, 7), b = make_data(kTruth, 100, 1.0, 7);
  ASSERT_EQ(a.x.size(), 100u);
  EXPECT_EQ(a.x, b.x);
  EXPECT_EQ(a.y, b.y);
  EXPECT_NE(a.y, make_data(kTruth, 100, 1.0, 8).y);
  for (int i = 0; i < 100; ++i) EXPECT_DOUBLE_EQ(a.x[i], i / 100.0);
  EXPECT_DOUBLE_EQ(a.sigma, 1.0);
  // sigma 0: no noise at all
  const Data e = make_data(kTruth, 10, 0.0, 7);
  for (int i = 0; i < 10; ++i) EXPECT_DOUBLE_EQ(e.y[i], model(kTruth, e.x[i]));
  // the noise is N(0, sigma^2): mean and standard deviation over many samples
  const int n = 200000;
  const Data big = make_data(Vec3(0, 0, 0), n, 0.5, 11);  // f = 1 everywhere
  double s = 0, s2 = 0;
  for (double y : big.y) s += y - 1, s2 += (y - 1) * (y - 1);
  const double mean = s / n, sd = std::sqrt(s2 / n - mean * mean);
  EXPECT_LT(std::abs(mean), 5 * 0.5 / std::sqrt(n));
  EXPECT_NEAR(sd, 0.5, 0.005);
}

TEST(CurveFit, GaussNewtonRecoversNoiseFreeParameters) {
  const Data d = make_data(kTruth, 100, 0.0, 1);
  const Result r = gauss_newton(d, kStart);
  EXPECT_TRUE(r.converged) << r.stop;
  EXPECT_LT((r.p - kTruth).norm(), 1e-9) << r.p.transpose();
}

TEST(CurveFit, LevenbergMarquardtRecoversNoiseFreeParameters) {
  const Data d = make_data(kTruth, 100, 0.0, 1);
  const Result r = levenberg_marquardt(d, kStart);
  EXPECT_TRUE(r.converged) << r.stop;
  EXPECT_LT((r.p - kTruth).norm(), 1e-9) << r.p.transpose();
}

TEST(CurveFit, BothReachTheCeresOptimumOnNoisyData) {
  for (double sigma : {0.1, 1.0}) {
    for (std::uint32_t seed : {1u, 2u, 3u}) {
      const Data d = make_data(kTruth, 100, sigma, seed);
      const Vec3 ref = ceres_optimum(d, kStart);
      const Result gn = gauss_newton(d, kStart), lm = levenberg_marquardt(d, kStart);
      EXPECT_TRUE(gn.converged) << gn.stop;
      EXPECT_TRUE(lm.converged) << lm.stop;
      // Near the minimum the cost is flat to machine precision: a parameter
      // change dp moves it by ~0.5 dp^T H dp, so two solvers that stop where
      // the cost no longer changes in double can differ by ~sqrt(eps F / l_min)
      // ~ 1e-8 (measured: 2.9e-8 for sigma 1, seed 3; Ceres stops on
      // "|cost_change|/cost = 0" with a gradient of 1e-6, ours at 1e-11).
      EXPECT_LT((gn.p - ref).cwiseAbs().maxCoeff(), 1e-6) << "sigma " << sigma << " seed " << seed;
      EXPECT_LT((lm.p - ref).cwiseAbs().maxCoeff(), 1e-6) << "sigma " << sigma << " seed " << seed;
      // and the cost is no higher than Ceres' (up to rounding)
      EXPECT_LE(cost(d, gn.p), cost(d, ref) * (1 + 1e-12));
      EXPECT_LE(cost(d, lm.p), cost(d, ref) * (1 + 1e-12));
      EXPECT_LT((gn.p - lm.p).cwiseAbs().maxCoeff(), 1e-6);
    }
  }
}

TEST(CurveFit, HistoryStartsAtTheStartAndEndsAtTheResult) {
  const Data d = make_data(kTruth, 100, 1.0, 1);
  for (const Result& r : {gauss_newton(d, kStart), levenberg_marquardt(d, kStart)}) {
    ASSERT_GE(r.history.size(), 2u);
    EXPECT_EQ(r.history.front().iteration, 0);
    EXPECT_DOUBLE_EQ(r.history.front().cost, cost(d, kStart));
    EXPECT_DOUBLE_EQ(r.history.back().cost, cost(d, r.p));
    for (size_t i = 0; i < r.history.size(); ++i) EXPECT_EQ(r.history[i].iteration, int(i));
  }
}

TEST(CurveFit, LevenbergMarquardtNeverRaisesTheCost) {
  const Data d = make_data(kTruth, 100, 1.0, 1);
  const Result r = levenberg_marquardt(d, Vec3(0, 0, 0));
  ASSERT_GE(r.history.size(), 2u);
  for (size_t i = 1; i < r.history.size(); ++i) {
    EXPECT_LE(r.history[i].cost, r.history[i - 1].cost) << "iteration " << i;
    EXPECT_GT(r.history[i].lambda, 0.0);
  }
}

TEST(CurveFit, LevenbergMarquardtRecoversWhereGaussNewtonOverflows) {
  // measured: from a = -5 the first GN step jumps to where exp() overflows
  const Data d = make_data(kTruth, 100, 1.0, 1);
  const Vec3 far(-5.0, 0.0, 0.0);
  const Result gn = gauss_newton(d, far), lm = levenberg_marquardt(d, far);
  EXPECT_FALSE(gn.converged);
  EXPECT_EQ(gn.stop, "nonfinite");
  EXPECT_TRUE(lm.converged) << lm.stop;
  EXPECT_LT((lm.p - ceres_optimum(d, kStart)).cwiseAbs().maxCoeff(), 1e-6) << lm.p.transpose();
  // LM got there by refusing the steps that raised the cost
  int rejected = 0;
  for (const Iteration& it : lm.history) rejected += !it.accepted;
  EXPECT_GT(rejected, 0);
}

TEST(CurveFit, GaussNewtonStopsOnASingularSystem) {
  // every x = 0: a and b have no effect, so J^T J has rank 1
  Data d{std::vector<double>(10, 0.0), std::vector<double>(10, 2.0), 1.0};
  const Result r = gauss_newton(d, Vec3(1, 1, 0));
  EXPECT_FALSE(r.converged);
  EXPECT_EQ(r.stop, "singular");
  EXPECT_TRUE(r.p.allFinite());
}

TEST(CurveFit, GaussNewtonStopsWhenTheCostOverflows) {
  const Data d = make_data(kTruth, 100, 1.0, 1);
  const Result r = gauss_newton(d, Vec3(800, 0, 0));  // exp(800) overflows
  EXPECT_FALSE(r.converged);
  EXPECT_EQ(r.stop, "nonfinite");
  EXPECT_TRUE(r.p.allFinite());
  ASSERT_FALSE(r.history.empty());
  // the start point is recorded even though its cost is already Inf
  EXPECT_EQ(r.history.front().iteration, 0);
}

TEST(CurveFit, LevenbergMarquardtRecordsTheDampingItUsed) {
  // the first step is tried with mu0 = tau * max(diag(J^T J)) at the start
  const Data d = make_data(kTruth, 100, 1.0, 1);
  const Eigen::MatrixXd J = jacobian(d, kStart);
  const double mu0 = Options{}.tau * (J.transpose() * J).diagonal().maxCoeff();
  const Result r = levenberg_marquardt(d, kStart);
  ASSERT_GE(r.history.size(), 3u);
  EXPECT_DOUBLE_EQ(r.history[1].lambda, mu0);
  EXPECT_EQ(r.history[0].lambda, 0.0);
}

TEST(CurveFit, LevenbergMarquardtDoesNotCallAStalledStepConvergence) {
  // self-review: with huge damping the step is tiny because mu is huge, not
  // because the gradient vanished; that is not convergence
  const Data d = make_data(kTruth, 100, 1.0, 1);
  Options o;
  o.tau = 1e20;
  const Result r = levenberg_marquardt(d, kStart, o);
  EXPECT_FALSE(r.converged);
  EXPECT_EQ(r.stop, "damping");
}

TEST(CurveFit, MaxIterationsIsReported) {
  const Data d = make_data(kTruth, 100, 1.0, 1);
  Options o;
  o.max_iterations = 2;
  for (const Result& r : {gauss_newton(d, kStart, o), levenberg_marquardt(d, kStart, o)}) {
    EXPECT_FALSE(r.converged);
    EXPECT_EQ(r.stop, "max_iterations");
    EXPECT_EQ(r.history.size(), 3u);
  }
}
