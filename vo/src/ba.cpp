// ba.cpp — local bundle adjustment (step-13); see ba.hpp.
#include "learn_slam/ba.hpp"

#include <ceres/ceres.h>
#include <ceres/rotation.h>

#include <chrono>
#include <cmath>
#include <stdexcept>

namespace learn_slam::vo {

namespace {
// Each frame's parameters: the world -> camera rotation as a unit quaternion
// (Eigen order x, y, z, w; EigenQuaternionManifold) and translation.
// a 3-residual (stereo) observation's threshold over a 2-residual one's: sqrt(chi2_95(3) / chi2_95(2))
const double kDof3 = std::sqrt(7.815 / 5.991);

struct Pose {
  double q[4];
  double t[3];
};

struct Reprojection {
  Reprojection(const BaCamera& c, double u, double v, double ur) : c(c), u(u), v(v), ur(ur) {}
  template <class T>
  bool operator()(const T* q, const T* t, const T* X, T* r) const {
    const Eigen::Quaternion<T> Q(q[3], q[0], q[1], q[2]);
    const Eigen::Matrix<T, 3, 1> P = Q * Eigen::Matrix<T, 3, 1>(X[0], X[1], X[2]) +
                                     Eigen::Matrix<T, 3, 1>(t[0], t[1], t[2]);
    const T iz = T(1) / P.z();
    r[0] = T(c.f) * P.x() * iz + T(c.cx) - T(u);
    r[1] = T(c.f) * P.y() * iz + T(c.cy) - T(v);
    if (!std::isnan(ur)) r[2] = T(c.f) * (P.x() - T(c.baseline)) * iz + T(c.cx) - T(ur);
    return true;
  }
  BaCamera c;
  double u, v, ur;
};

Pose to_param(const Eigen::Isometry3d& T_w_c) {
  const Eigen::Isometry3d T_c_w = T_w_c.inverse();
  const Eigen::Quaterniond q(T_c_w.rotation());
  Pose p;
  p.q[0] = q.x(), p.q[1] = q.y(), p.q[2] = q.z(), p.q[3] = q.w();
  p.t[0] = T_c_w.translation().x(), p.t[1] = T_c_w.translation().y(), p.t[2] = T_c_w.translation().z();
  return p;
}
Eigen::Isometry3d from_param(const Pose& p) {
  Eigen::Isometry3d T_c_w = Eigen::Isometry3d::Identity();
  T_c_w.linear() = Eigen::Quaterniond(p.q[3], p.q[0], p.q[1], p.q[2]).normalized().toRotationMatrix();
  T_c_w.translation() = Eigen::Vector3d(p.t[0], p.t[1], p.t[2]);
  return T_c_w.inverse();
}
}  // namespace

BaSummary bundle_adjust(const BaCamera& cam, BaProblem* p, const BaOptions& o) {
  if (!(cam.f > 0)) throw std::invalid_argument("bundle_adjust: the camera has no focal length");
  if (p->fixed.size() != p->T_w_c.size()) throw std::invalid_argument("bundle_adjust: fixed and T_w_c differ in size");
  const int nf = static_cast<int>(p->T_w_c.size()), np = static_cast<int>(p->points.size());
  for (const auto& ob : p->obs)
    if (ob.frame < 0 || ob.frame >= nf || ob.point < 0 || ob.point >= np)
      throw std::invalid_argument("bundle_adjust: an observation names no frame or point");
  const auto t0 = std::chrono::steady_clock::now();
  BaSummary s;
  std::vector<Pose> poses(nf);
  for (int k = 0; k < nf; ++k) poses[k] = to_param(p->T_w_c[k]);
  ceres::Problem problem;
  std::vector<bool> added(nf, false);
  std::vector<ceres::ResidualBlockId> blocks;
  for (const auto& ob : p->obs) {
    const bool stereo = !std::isnan(ob.u_right);
    ceres::CostFunction* cf =
        stereo ? static_cast<ceres::CostFunction*>(new ceres::AutoDiffCostFunction<Reprojection, 3, 4, 3, 3>(
                     new Reprojection(cam, ob.u, ob.v, ob.u_right)))
               : new ceres::AutoDiffCostFunction<Reprojection, 2, 4, 3, 3>(
                     new Reprojection(cam, ob.u, ob.v, ob.u_right));
    ceres::LossFunction* loss = o.huber_px > 0 ? new ceres::HuberLoss(o.huber_px * (stereo ? kDof3 : 1.0)) : nullptr;
    Pose& P = poses[ob.frame];
    blocks.push_back(problem.AddResidualBlock(cf, loss, P.q, P.t, p->points[ob.point].data()));
    if (!added[ob.frame]) {
      added[ob.frame] = true;
      problem.SetManifold(P.q, new ceres::EigenQuaternionManifold);
      if (p->fixed[ob.frame]) problem.SetParameterBlockConstant(P.q), problem.SetParameterBlockConstant(P.t);
    }
  }
  s.residuals = static_cast<int>(blocks.size());
  // the RMS of the plain pixel errors, before and after
  auto rms = [&]() {
    double sum = 0;
    int n = 0;
    for (const auto& id : blocks) {
      double r[3];
      const auto* cf = problem.GetCostFunctionForResidualBlock(id);
      std::vector<double*> params;
      problem.GetParameterBlocksForResidualBlock(id, &params);
      cf->Evaluate(params.data(), r, nullptr);
      for (int i = 0; i < cf->num_residuals(); ++i) sum += r[i] * r[i], ++n;
    }
    return n ? std::sqrt(sum / n) : 0.0;
  };
  if (blocks.empty()) return s;
  s.initial_rms_px = rms();
  ceres::Solver::Options so;
  so.linear_solver_type = ceres::DENSE_SCHUR;
  so.max_num_iterations = o.max_iterations;
  so.num_threads = 1;
  so.minimizer_progress_to_stdout = false;
  so.logging_type = ceres::SILENT;
  ceres::Solver::Summary sum;
  ceres::Solve(so, &problem, &sum);
  s.initial_cost = sum.initial_cost, s.final_cost = sum.final_cost;
  s.iterations = static_cast<int>(sum.iterations.size()) - 1;
  s.converged = sum.termination_type == ceres::CONVERGENCE;
  s.final_rms_px = rms();
  for (const auto& id : blocks) {
    double r[3];
    const auto* cf = problem.GetCostFunctionForResidualBlock(id);
    std::vector<double*> params;
    problem.GetParameterBlocksForResidualBlock(id, &params);
    cf->Evaluate(params.data(), r, nullptr);
    double e = 0;
    for (int i = 0; i < cf->num_residuals(); ++i) e += r[i] * r[i];
    if (o.huber_px > 0 && std::sqrt(e) > o.huber_px * (cf->num_residuals() == 3 ? kDof3 : 1.0)) ++s.outliers;
  }
  for (int k = 0; k < nf; ++k)
    if (!p->fixed[k] && added[k]) p->T_w_c[k] = from_param(poses[k]);
  s.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return s;
}

}  // namespace learn_slam::vo
