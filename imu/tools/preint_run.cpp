// preint_run — step-10 acceptance: preintegration by hand against GTSAM on
// EuRoC windows, and the first-order bias correction against integrating
// again. JSON.
//
// Usage: preint_run --seq DIR [--every S] [--windows W1,W2,...] [--dbg R]
//   Windows of each length W (seconds; default 0.1,0.5,1,2,5) start every S
//   seconds (default 10) of the ground truth, integrated with the ground
//   truth's bias at the window start. For each window:
//   - both schemes by hand against GTSAM (PreintegratedImuMeasurements, which
//     is TangentPreintegration in this build, and ManifoldPreintegration):
//     dR (angle), dv, dp;
//   - the two schemes against each other;
//   - b_g changed by R rad/s (default 0.01) along x, y, z and (1,1,1)/sqrt(3):
//     the first-order correction against integrating again with the new bias;
//   - predict() from the ground truth at the start, against the ground truth at the end.
#include <algorithm>
#include <cstdlib>
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/navigation/ManifoldPreintegration.h>
#include <iostream>
#include <sstream>

#include "json.hpp"
#include "learn_slam/imu.hpp"

using namespace learn_slam;
using namespace learn_slam::imu;
using json::num;
using json::str;

namespace {
const char* kUsage = "preint_run --seq DIR [--every S] [--windows W1,W2,...] [--dbg R]";
[[noreturn]] void usage(const std::string& why) {
  std::cerr << "preint_run: " << why << "\nusage: " << kUsage << "\n";
  std::exit(2);
}
double positive(const std::string& s) {
  size_t used = 0;
  double v = 0;
  try {
    v = std::stod(s, &used);
  } catch (const std::exception&) {
    usage("not a number: " + s);
  }
  if (used != s.size() || !std::isfinite(v) || v <= 0) usage("not a positive number: " + s);
  return v;
}
struct Max {
  double v = 0;
  void add(double x) { v = std::isnan(x) || std::isnan(v) ? NAN : std::max(v, x); }
};
struct Gap {
  Max R, v, p;  // deg, m/s, m
  void add(const Mat3& Ra, const Vec3& va, const Vec3& pa, const Mat3& Rb, const Vec3& vb, const Vec3& pb) {
    R.add(rotation_error_deg(Ra, Rb)), v.add((va - vb).norm()), p.add((pa - pb).norm());
  }
  std::string json() const { return "{\"R_deg\": " + num(R.v) + ", \"v_mps\": " + num(v.v) + ", \"p_m\": " + num(p.v) + "}"; }
};
std::shared_ptr<gtsam::PreintegrationParams> params() {
  auto p = gtsam::PreintegrationParams::MakeSharedU(9.81);
  // EuRoC imu0 sensor.yaml densities at 200 Hz (only GTSAM's covariance uses them)
  p->setGyroscopeCovariance(std::pow(1.6968e-04, 2) * 200 * Mat3::Identity());
  p->setAccelerometerCovariance(std::pow(2.0e-3, 2) * 200 * Mat3::Identity());
  p->setIntegrationCovariance(1e-8 * Mat3::Identity());
  return p;
}
}  // namespace

int main(int argc, char** argv) {
  std::string seq;
  double every = 10, dbg = 0.01;
  std::vector<double> windows = {0.1, 0.5, 1, 2, 5};
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (i + 1 >= argc) usage("missing value for " + a);
    const std::string v = argv[++i];
    if (a == "--seq") seq = v;
    else if (a == "--every") {
      every = positive(v);
      if (std::llround(every * 1e9) < 1) usage("--every is below a nanosecond: " + v);
    }
    else if (a == "--dbg") dbg = positive(v);
    else if (a == "--windows") {
      windows.clear();
      std::stringstream ss(v);
      std::string c;
      while (std::getline(ss, c, ',')) windows.push_back(positive(c));
      if (windows.empty()) usage("--windows is empty");
    } else usage("unknown option " + a);
  }
  if (seq.empty()) usage("--seq is required");
  try {
    const auto imu = read_imu(seq + "/mav0/imu0/data.csv");
    const auto gt = read_groundtruth(seq + "/mav0/state_groundtruth_estimate0/data.csv");
    if (gt.empty() || imu.size() < 2) throw std::runtime_error("no data");
    const Vec3 dirs[4] = {Vec3::UnitX(), Vec3::UnitY(), Vec3::UnitZ(), Vec3(1, 1, 1).normalized()};
    const char* dir_names[4] = {"x", "y", "z", "xyz"};
    std::ostringstream out;
    out << "{\"sequence\": " << str(seq) << ", \"every_s\": " << num(every) << ", \"dbg_radps\": " << num(dbg)
        << ",\n \"windows\": [";
    for (size_t wi = 0; wi < windows.size(); ++wi) {
      const double W = windows[wi];
      Gap tangent_vs_gtsam, manifold_vs_gtsam, tangent_vs_manifold, predict_vs_gt[2];
      Gap first_order[2][4], gtsam_correction[2];
      int n = 0, samples = 0;
      for (std::int64_t t0 = gt.front().t; t0 + std::llround(W * 1e9) <= gt.back().t; t0 += std::llround(every * 1e9)) {
        // whole samples only: the window starts at the first sample at or after t0
        auto it = std::lower_bound(imu.begin(), imu.end(), t0, [](const Sample& s, std::int64_t t) { return s.t < t; });
        if (it == imu.end()) break;
        const size_t k0 = static_cast<size_t>(it - imu.begin());
        size_t k1 = k0;
        while (k1 + 1 < imu.size() && imu[k1 + 1].t <= imu[k0].t + std::llround(W * 1e9)) ++k1;
        if (k1 == k0 || imu[k1].t > gt.back().t) break;
        const State xi = interpolate(gt, imu[k0].t), xj = interpolate(gt, imu[k1].t);
        const Bias b{xi.bg, xi.ba};
        const gtsam::imuBias::ConstantBias gb(b.a, b.g);
        Preintegration mt(Scheme::Tangent, b), mm(Scheme::Manifold, b);
        gtsam::PreintegratedImuMeasurements rt(params(), gb);
        gtsam::ManifoldPreintegration rm(params(), gb);
        for (size_t k = k0; k < k1; ++k) {
          const double dt = (imu[k + 1].t - imu[k].t) * 1e-9;
          mt.add(imu[k].gyro, imu[k].acc, dt), mm.add(imu[k].gyro, imu[k].acc, dt);
          rt.integrateMeasurement(imu[k].acc, imu[k].gyro, dt), rm.integrateMeasurement(imu[k].acc, imu[k].gyro, dt);
        }
        samples += static_cast<int>(k1 - k0);
        tangent_vs_gtsam.add(mt.dR(), mt.dv(), mt.dp(), rt.deltaRij().matrix(), rt.deltaVij(), rt.deltaPij());
        manifold_vs_gtsam.add(mm.dR(), mm.dv(), mm.dp(), rm.deltaRij().matrix(), rm.deltaVij(), rm.deltaPij());
        tangent_vs_manifold.add(mt.dR(), mt.dv(), mt.dp(), mm.dR(), mm.dv(), mm.dp());
        int si = 0;
        for (const Preintegration* p : {&mt, &mm}) {
          const State x = p->predict(xi);
          predict_vs_gt[si].add(x.R, x.v, x.p, xj.R, xj.v, xj.p);
          for (int d = 0; d < 4; ++d) {
            const Bias nb{b.g + dbg * dirs[d], b.a};
            Preintegration again(si == 0 ? Scheme::Tangent : Scheme::Manifold, nb);
            for (size_t k = k0; k < k1; ++k) again.add(imu[k].gyro, imu[k].acc, (imu[k + 1].t - imu[k].t) * 1e-9);
            const Preintegration::Delta c = p->corrected(nb);
            first_order[si][d].add(c.R, c.v, c.p, again.dR(), again.dv(), again.dp());
            if (d == 3) {  // GTSAM's own correction of the same change
              const gtsam::imuBias::ConstantBias ngb(nb.a, nb.g);
              const gtsam::Vector9 g9 = si == 0 ? rt.biasCorrectedDelta(ngb) : rm.biasCorrectedDelta(ngb);
              gtsam_correction[si].add(c.R, c.v, c.p, gtsam::Rot3::Expmap(g9.head<3>()).matrix(), g9.tail<3>(), g9.segment<3>(3));
            }
          }
          ++si;
        }
        ++n;
      }
      if (n == 0) throw std::runtime_error("no window of " + num(W) + " s fits");
      out << (wi ? ",\n" : "\n") << "  {\"window_s\": " << num(W) << ", \"count\": " << n << ", \"samples\": " << samples
          << ",\n   \"tangent_vs_gtsam_preintegrated_imu_measurements\": " << tangent_vs_gtsam.json()
          << ",\n   \"manifold_vs_gtsam_manifold_preintegration\": " << manifold_vs_gtsam.json()
          << ",\n   \"tangent_vs_manifold\": " << tangent_vs_manifold.json()
          << ",\n   \"predict_vs_groundtruth\": {\"tangent\": " << predict_vs_gt[0].json() << ", \"manifold\": " << predict_vs_gt[1].json() << "}"
          << ",\n   \"first_order_vs_reintegration\": {";
      for (int si = 0; si < 2; ++si) {
        out << (si ? ", " : "") << "\"" << (si == 0 ? "tangent" : "manifold") << "\": {";
        for (int d = 0; d < 4; ++d) out << (d ? ", " : "") << "\"" << dir_names[d] << "\": " << first_order[si][d].json();
        out << "}";
      }
      out << "},\n   \"correction_vs_gtsam\": {\"tangent\": " << gtsam_correction[0].json() << ", \"manifold\": " << gtsam_correction[1].json()
          << "}}";
    }
    out << "\n ]}\n";
    std::cout << out.str();
  } catch (const std::exception& e) {
    std::cerr << "preint_run: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
