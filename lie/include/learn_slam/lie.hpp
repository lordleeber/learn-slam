// lie.hpp — SO(3) and SE(3) written by hand (ROADMAP step-6).
//
// Eigen is used only as a matrix type (no AngleAxis, no Quaternion, no
// matrix exponential): every formula below is in lie.cpp.
//
// Conventions (the same as Sophus 1.24, which the tests use as the other
// side's specification):
//   SO(3): R = Exp(phi), phi in R^3, theta = |phi|; Log returns |phi| <= pi.
//   SE(3): T = [R t; 0 1] as a 4x4 matrix; tangent xi = [rho; phi]
//          (translation part first, as Sophus::SE3::Tangent).
//   Right Jacobian: Exp(x + d) ~= Exp(x) * Exp(Jr(x) d)
//   Left  Jacobian: Exp(x + d) ~= Exp(Jl(x) d) * Exp(x)
//   Adjoint:        X * Exp(xi) * X^-1 = Exp(Adj(X) xi)
// References: J. Sola, J. Deray, D. Atchuthan, "A micro Lie theory for state
// estimation in robotics", arXiv:1812.01537 (SO(3)/SE(3) Exp, Log, Jacobians);
// T. Barfoot, "State Estimation for Robotics" (the Q matrix of the SE(3)
// Jacobian). Every formula is checked by lie_tests against Sophus or against
// numeric differentiation, not by equation numbers.
#pragma once

#include <Eigen/Core>

namespace learn_slam {

using Vec3 = Eigen::Vector3d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Mat3 = Eigen::Matrix3d;
using Mat4 = Eigen::Matrix4d;
using Mat6 = Eigen::Matrix<double, 6, 6>;

namespace so3 {
Mat3 hat(const Vec3& v);        // [v]x, so that hat(a) * b = a x b
Vec3 vee(const Mat3& m);        // inverse of hat (reads the antisymmetric part)
Mat3 Exp(const Vec3& phi);      // Rodrigues
Vec3 Log(const Mat3& R);        // |result| <= pi; stable near 0 and near pi
Mat3 Adj(const Mat3& R);        // = R
Mat3 Jr(const Vec3& phi);
Mat3 Jl(const Vec3& phi);
Mat3 JrInv(const Vec3& phi);
Mat3 JlInv(const Vec3& phi);
}  // namespace so3

namespace se3 {
Mat4 hat(const Vec6& xi);
Vec6 vee(const Mat4& m);
Mat4 Exp(const Vec6& xi);
Vec6 Log(const Mat4& T);
Mat4 Inverse(const Mat4& T);
Mat6 Adj(const Mat4& T);
Mat6 Jr(const Vec6& xi);
Mat6 Jl(const Vec6& xi);
Mat6 JrInv(const Vec6& xi);
Mat6 JlInv(const Vec6& xi);
}  // namespace se3

}  // namespace learn_slam
