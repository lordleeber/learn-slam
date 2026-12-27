// test_lie.cpp — step-6: hand-written SO(3)/SE(3) against Sophus 1.24.6
// (the other side's specification) and against numeric differentiation.
//
// ROADMAP step-6 acceptance:
//   - 10,000 random rotation vectors (including near 0 and near pi):
//     |Log(Exp(phi)) - phi| < 1e-9, and the same as Sophus;
//   - the right Jacobian against numeric differentiation: relative error < 1e-6.
#include <gtest/gtest.h>

#include <cmath>
#include <sophus/se3.hpp>
#include <sophus/so3.hpp>

#include "learn_slam/lie.hpp"
#include "samples.hpp"

using namespace learn_slam;
namespace ck = learn_slam::check;

static std::vector<ck::Sample> all_rotations() {
  auto s = ck::rotation_vectors();
  for (auto& e : ck::exact_cases()) s.push_back(e);
  return s;
}

TEST(SO3, HatIsTheCrossProductAndVeeUndoesIt) {
  const Vec3 a(0.3, -1.2, 2.5), b(-0.7, 0.4, 1.1);
  EXPECT_LT((so3::hat(a) * b - a.cross(b)).norm(), 1e-15);
  EXPECT_LT((so3::hat(a) + so3::hat(a).transpose()).norm(), 1e-15);
  EXPECT_LT((so3::vee(so3::hat(a)) - a).norm(), 1e-15);
  EXPECT_LT((so3::hat(a) - Sophus::SO3d::hat(a)).norm(), 1e-15);
}

TEST(SO3, ExpMatchesSophusAndIsARotation) {
  for (const auto& s : all_rotations()) {
    const Mat3 R = so3::Exp(s.phi);
    const Mat3 Rs = Sophus::SO3d::exp(s.phi).matrix();
    ASSERT_LT((R - Rs).norm(), 1e-12) << s.group << " |phi|=" << s.phi.norm();
    ASSERT_LT((R.transpose() * R - Mat3::Identity()).norm(), 1e-12) << s.group;
    ASSERT_NEAR(R.determinant(), 1.0, 1e-12) << s.group;
  }
}

TEST(SO3, LogOfExpGivesPhiBackTo1e9) {
  for (const auto& s : ck::rotation_vectors()) {
    const Vec3 back = so3::Log(so3::Exp(s.phi));
    ASSERT_LT((back - s.phi).norm(), 1e-9) << s.group << " |phi|=" << s.phi.norm();
  }
}

TEST(SO3, LogMatchesSophus) {
  for (const auto& s : ck::rotation_vectors()) {
    const Mat3 R = so3::Exp(s.phi);
    const Vec3 mine = so3::Log(R);
    const Vec3 theirs = Sophus::SO3d::fitToSO3(R).log();
    ASSERT_LT((mine - theirs).norm(), 1e-9) << s.group << " |phi|=" << s.phi.norm();
  }
}

TEST(SO3, LogAtExactlyPiGivesARotationVectorOfLengthPi) {
  // at exactly pi, phi and -phi are the same rotation: either is right
  const Mat3 R = so3::Exp(Vec3(M_PI, 0, 0));
  const Vec3 back = so3::Log(R);
  EXPECT_NEAR(back.norm(), M_PI, 1e-12);
  EXPECT_LT((so3::Exp(back) - R).norm(), 1e-12);
  const Vec3 diag = so3::Log(so3::Exp(Vec3(1, 1, 1).normalized() * M_PI));
  EXPECT_NEAR(diag.norm(), M_PI, 1e-9);
}

TEST(SO3, LogOfIdentityIsZero) {
  EXPECT_EQ(so3::Log(Mat3::Identity()).norm(), 0.0);
  EXPECT_LT((so3::Exp(Vec3::Zero()) - Mat3::Identity()).norm(), 1e-16);
}

TEST(SO3, AdjointIsRAndConjugates) {
  const Vec3 x(0.4, -0.2, 0.9), v(-1.0, 0.5, 0.25);
  const Mat3 R = so3::Exp(x);
  EXPECT_LT((so3::Adj(R) - R).norm(), 1e-15);
  EXPECT_LT((so3::Exp(so3::Adj(R) * v) - R * so3::Exp(v) * R.transpose()).norm(), 1e-12);
}

TEST(SO3, RightAndLeftJacobiansAgainstNumericDifferentiation) {
  for (const auto& s : ck::rotation_vectors()) {
    ASSERT_LT(ck::rel(so3::Jr(s.phi), ck::numeric_jr_so3(s.phi)), 1e-6) << s.group << " |phi|=" << s.phi.norm();
    ASSERT_LT(ck::rel(so3::Jl(s.phi), ck::numeric_jl_so3(s.phi)), 1e-6) << s.group << " |phi|=" << s.phi.norm();
  }
}

TEST(SO3, InverseJacobiansAreInverses) {
  for (const auto& s : ck::rotation_vectors()) {
    if (s.phi.norm() > M_PI - 1e-3) continue;  // Jr is singular at 2 pi only; near pi it is fine
    ASSERT_LT((so3::JrInv(s.phi) * so3::Jr(s.phi) - Mat3::Identity()).norm(), 1e-10) << s.group;
    ASSERT_LT((so3::JlInv(s.phi) * so3::Jl(s.phi) - Mat3::Identity()).norm(), 1e-10) << s.group;
  }
  const Vec3 near_pi = Vec3(0.3, -0.4, 0.5).normalized() * (M_PI - 1e-9);
  EXPECT_LT((so3::JrInv(near_pi) * so3::Jr(near_pi) - Mat3::Identity()).norm(), 1e-9);
}

TEST(SO3, LeftJacobianIsRightJacobianOfMinusPhiAndRotatedByR) {
  const Vec3 phi(1.1, -0.3, 0.8);
  EXPECT_LT((so3::Jl(phi) - so3::Jr(-phi)).norm(), 1e-15);
  EXPECT_LT((so3::Jl(phi) - so3::Exp(phi) * so3::Jr(phi)).norm(), 1e-12);
}

static std::vector<Vec6> twists() {
  const auto rot = ck::rotation_vectors();
  const auto tr = ck::translations(rot.size());
  std::vector<Vec6> xi;
  for (size_t i = 0; i < rot.size(); ++i) {
    Vec6 x;
    x << tr[i], rot[i].phi;
    xi.push_back(x);
  }
  return xi;
}

TEST(SE3, ExpMatchesTheSeriesReference) {
  // the matrix exponential of hat(xi) by its power series in long double
  for (const auto& xi : twists()) {
    const Mat4 T = se3::Exp(xi);
    ASSERT_LT((T - ck::expm_series(se3::hat(xi))).norm(), 1e-12 * (1 + xi.head<3>().norm())) << xi.transpose();
  }
}

TEST(SE3, HatVeeAndExpMatchSophus) {
  // Sophus 1.24.6 computes (1 - cos t) / t^2 as written down to t = 1e-10;
  // at t ~ 1e-8 cos t rounds to exactly 1 and the coefficient comes out 0
  // or ~1.1 instead of 0.5, so its translation is off by up to ~5e-9 * |rho|
  // (8e-8 at |rho| = 16 m in this set). Agreement with Sophus is therefore
  // checked to 1e-8 * (1 + |rho|); the series reference above is the exact one.
  for (const auto& xi : twists()) {
    ASSERT_LT((se3::hat(xi) - Sophus::SE3d::hat(xi)).norm(), 1e-15);
    ASSERT_LT((se3::vee(se3::hat(xi)) - xi).norm(), 1e-15);
    const Mat4 T = se3::Exp(xi);
    ASSERT_LT((T - Sophus::SE3d::exp(xi).matrix()).norm(), 1e-8 * (1 + xi.head<3>().norm())) << xi.transpose();
    ASSERT_TRUE((T.row(3).array() == Eigen::RowVector4d(0, 0, 0, 1).array()).all());
  }
}

TEST(SE3, LogOfExpAndLogMatchesSophus) {
  for (const auto& xi : twists()) {
    const Mat4 T = se3::Exp(xi);
    const Vec6 back = se3::Log(T);
    ASSERT_LT((back - xi).norm(), 1e-8 * (1 + xi.head<3>().norm())) << xi.transpose();
    const Sophus::SE3d Ts(Sophus::SO3d::fitToSO3(T.topLeftCorner<3, 3>()), T.topRightCorner<3, 1>());
    ASSERT_LT((back - Ts.log()).norm(), 1e-8 * (1 + xi.head<3>().norm())) << xi.transpose();
  }
}

TEST(SE3, AdjointMatchesSophusAndConjugates) {
  Vec6 x, v;
  x << 1.0, -2.0, 0.5, 0.4, -0.2, 0.9;
  v << -0.3, 0.7, 1.2, -1.0, 0.5, 0.25;
  const Mat4 T = se3::Exp(x);
  const Sophus::SE3d Ts = Sophus::SE3d::exp(x);
  EXPECT_LT((se3::Adj(T) - Ts.Adj()).norm(), 1e-12);
  EXPECT_LT((se3::Exp(se3::Adj(T) * v) - T * se3::Exp(v) * se3::Inverse(T)).norm(), 1e-10);
  EXPECT_LT((se3::Inverse(T) * T - Mat4::Identity()).norm(), 1e-12);
}

TEST(SE3, RightAndLeftJacobiansAgainstNumericDifferentiation) {
  for (const auto& xi : twists()) {
    ASSERT_LT(ck::rel(se3::Jr(xi), ck::numeric_jr_se3(xi)), 1e-6) << xi.transpose();
    ASSERT_LT(ck::rel(se3::Jl(xi), ck::numeric_jl_se3(xi)), 1e-6) << xi.transpose();
  }
}

TEST(SE3, InverseJacobiansAreInverses) {
  for (const auto& xi : twists()) {
    if (xi.tail<3>().norm() > M_PI - 1e-3) continue;
    ASSERT_LT((se3::JrInv(xi) * se3::Jr(xi) - Mat6::Identity()).norm(), 1e-9) << xi.transpose();
    ASSERT_LT((se3::JlInv(xi) * se3::Jl(xi) - Mat6::Identity()).norm(), 1e-9) << xi.transpose();
  }
}
