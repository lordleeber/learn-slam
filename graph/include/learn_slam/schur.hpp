// schur.hpp — step-8: marginalisation by Schur complement, by hand.
//
// For an information matrix Lambda (symmetric positive definite) split into
// the variables to keep (k) and those to eliminate (e):
//   marginal information of k = L_kk - L_ke L_ee^-1 L_ek
// which equals the inverse of the k block of Lambda^-1 (the marginal covariance).
#pragma once
#include <Eigen/Core>
#include <vector>

namespace learn_slam::schur {

// keep: indices into Lambda's rows, in the order the result uses. Throws
// std::invalid_argument when Lambda is not square or an index is out of range
// or repeated, std::runtime_error when L_ee is not positive definite.
Eigen::MatrixXd marginal_information(const Eigen::MatrixXd& Lambda, const std::vector<int>& keep);

}  // namespace learn_slam::schur
