// imu.hpp — IMU strapdown integration and preintegration by hand (ROADMAP step-10).
//
// Conventions (the same as GTSAM's PreintegrationParams::MakeSharedU):
//   world (nav) frame z up, gravity g = (0, 0, -9.81) unless given;
//   body frame = the IMU (EuRoC imu0, T_BS = identity);
//   measured omega = true + b_g + noise, measured acc = true specific force + b_a + noise;
//   state (R, v, p): R = R_WB, v and p in the world frame.
// Discrete model, one sample k held over [t_k, t_k+1) (zero-order hold):
//   w = omega_k - b_g,  a = acc_k - b_a,  dt = t_k+1 - t_k
//   R+ = R Exp(w dt),  v+ = v + g dt + R a dt,  p+ = p + v dt + (g dt^2 + R a dt^2) / 2
// Preintegration (Forster et al., "On-Manifold Preintegration", TRO 2017),
// two ways of carrying the rotation:
//   Manifold: dR+ = dR Exp(w dt)                       (Forster's eq. 35;
//             gtsam::ManifoldPreintegration)
//   Tangent:  theta+ = theta + Jr(theta)^-1 w dt, dR = Exp(theta)
//             (gtsam::TangentPreintegration, the PreintegratedImuMeasurements
//              of this repo's GTSAM build: GTSAM_TANGENT_PREINTEGRATION)
//   both: dv+ = dv + dR a dt,  dp+ = dp + dv dt + dR a dt^2 / 2 (dR before the update)
// Bias Jacobians are propagated alongside, so that a bias change db is applied
// to first order without integrating again.
#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <string>
#include <vector>

namespace learn_slam::imu {

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;

struct Sample {
  std::int64_t t = 0;  // ns
  Vec3 gyro = Vec3::Zero(), acc = Vec3::Zero();
};
// EuRoC mav0/imu0/data.csv: t, w_x, w_y, w_z, a_x, a_y, a_z. Throws on a bad
// row or non-increasing time.
std::vector<Sample> read_imu(const std::string& csv);

struct State {
  std::int64_t t = 0;
  Mat3 R = Mat3::Identity();
  Vec3 v = Vec3::Zero(), p = Vec3::Zero();
  Vec3 bg = Vec3::Zero(), ba = Vec3::Zero();  // from the ground truth, where known
};
// EuRoC mav0/state_groundtruth_estimate0/data.csv: t, p, q (w, x, y, z), v, b_g, b_a.
std::vector<State> read_groundtruth(const std::string& csv);
// The ground truth at t: p, v and the biases linear, R by slerp, between the
// two rows around t (sorted by t). Throws std::out_of_range outside it.
State interpolate(const std::vector<State>& gt, std::int64_t t);

struct Bias {
  Vec3 g = Vec3::Zero(), a = Vec3::Zero();
};

// Strapdown integration of samples [first, last) from x0 (x0.t must lie in
// [samples[first].t, samples[first+1].t); the first interval starts at x0.t).
// Returns the state after each sample, the last at samples[last].t.
std::vector<State> integrate(const State& x0, const std::vector<Sample>& samples, size_t first, size_t last,
                             const Bias& b, const Vec3& g = Vec3(0, 0, -9.81));

enum class Scheme { Manifold, Tangent };
const char* scheme_name(Scheme s);

class Preintegration {
 public:
  Preintegration(Scheme s, const Bias& b) : scheme_(s), bias_(b) {}
  // one measurement; throws std::invalid_argument for dt <= 0 and, for the
  // Tangent scheme, std::domain_error (state unchanged) once |theta| would pass pi
  void add(const Vec3& gyro, const Vec3& acc, double dt);
  double dt() const { return dt_; }
  Mat3 dR() const;
  Vec3 dv() const { return dv_; }
  Vec3 dp() const { return dp_; }
  // d(rotation increment)/d b_g: for Manifold the right-perturbation Jacobian
  // of dR (dR(b + db) ~= dR Exp(J db)); for Tangent the Jacobian of theta.
  const Mat3& dR_dbg() const { return dR_dbg_; }
  const Mat3& dv_dbg() const { return dv_dbg_; }
  const Mat3& dv_dba() const { return dv_dba_; }
  const Mat3& dp_dbg() const { return dp_dbg_; }
  const Mat3& dp_dba() const { return dp_dba_; }
  // the deltas for bias b + db, to first order
  struct Delta {
    Mat3 R;
    Vec3 v, p;
  };
  Delta corrected(const Bias& b) const;
  // state at the end of the interval from x_i (and the integration bias)
  State predict(const State& xi, const Vec3& g = Vec3(0, 0, -9.81)) const;

 private:
  Scheme scheme_;
  Bias bias_;
  double dt_ = 0;
  Mat3 dRm_ = Mat3::Identity();  // Manifold
  Vec3 theta_ = Vec3::Zero();    // Tangent
  Vec3 dv_ = Vec3::Zero(), dp_ = Vec3::Zero();
  Mat3 dR_dbg_ = Mat3::Zero(), dv_dbg_ = Mat3::Zero(), dv_dba_ = Mat3::Zero(), dp_dbg_ = Mat3::Zero(),
       dp_dba_ = Mat3::Zero();
};

// Angle of R^T R_true, degrees.
double rotation_error_deg(const Mat3& R, const Mat3& R_true);

}  // namespace learn_slam::imu
