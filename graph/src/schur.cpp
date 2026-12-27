// schur.cpp — marginal information by Schur complement (step-8).
#include "learn_slam/schur.hpp"

#include <Eigen/Cholesky>
#include <stdexcept>
#include <string>

namespace learn_slam::schur {

Eigen::MatrixXd marginal_information(const Eigen::MatrixXd& L, const std::vector<int>& keep) {
  const int n = static_cast<int>(L.rows());
  if (L.cols() != n) throw std::invalid_argument("Lambda is not square");
  std::vector<bool> kept(n, false);
  for (int i : keep) {
    if (i < 0 || i >= n) throw std::invalid_argument("index " + std::to_string(i) + " out of range");
    if (kept[i]) throw std::invalid_argument("index " + std::to_string(i) + " repeated");
    kept[i] = true;
  }
  std::vector<int> elim;
  for (int i = 0; i < n; ++i)
    if (!kept[i]) elim.push_back(i);
  const int k = static_cast<int>(keep.size()), e = static_cast<int>(elim.size());
  Eigen::MatrixXd Lkk(k, k), Lke(k, e), Lee(e, e);
  for (int a = 0; a < k; ++a) {
    for (int b = 0; b < k; ++b) Lkk(a, b) = L(keep[a], keep[b]);
    for (int b = 0; b < e; ++b) Lke(a, b) = L(keep[a], elim[b]);
  }
  for (int a = 0; a < e; ++a)
    for (int b = 0; b < e; ++b) Lee(a, b) = L(elim[a], elim[b]);
  if (e == 0) return Lkk;
  // L_ee^-1 L_ek through a Cholesky factorisation: never an explicit inverse
  const Eigen::LLT<Eigen::MatrixXd> llt(Lee);
  if (llt.info() != Eigen::Success) throw std::runtime_error("L_ee is not positive definite");
  return Lkk - Lke * llt.solve(Lke.transpose());
}

}  // namespace learn_slam::schur
