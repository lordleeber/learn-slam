// imu_integrate_run — step-10 acceptance: EuRoC IMU integrated alone from a
// ground-truth start state, and how far the position drifts with time. JSON.
//
// Usage: imu_integrate_run --seq DIR [--duration S] [--starts S1,S2,...]
//   DIR: an EuRoC sequence (mav0/imu0, mav0/state_groundtruth_estimate0)
//   Each start (seconds after the first ground-truth row; default 0,20,40,60,80)
//   takes R, v, p from the ground truth and integrates for --duration seconds
//   (default 60) with three choices of bias:
//     gt_start  the ground truth's bias at the start, held constant
//     gt_track  the ground truth's bias at every sample (the best case)
//     zero      no bias correction
//   The first start also gets the error curve (for the figure): the first
//   sample at or after each 0.5 s mark, at that sample's own time, so an IMU
//   gap gives one point for the marks inside it. The marks in
//   position_error_m are likewise the first sample at or after the mark.
#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <sstream>

#include "json.hpp"
#include "learn_slam/imu.hpp"

using namespace learn_slam;
using namespace learn_slam::imu;
using json::num;
using json::str;

namespace {
const char* kUsage = "imu_integrate_run --seq DIR [--duration S] [--starts S1,S2,...]";
[[noreturn]] void usage(const std::string& why) {
  std::cerr << "imu_integrate_run: " << why << "\nusage: " << kUsage << "\n";
  std::exit(2);
}
double number(const std::string& s) {
  size_t used = 0;
  double v = 0;
  try {
    v = std::stod(s, &used);
  } catch (const std::exception&) {
    usage("not a number: " + s);
  }
  if (used != s.size() || !std::isfinite(v) || v < 0) usage("not a non-negative number: " + s);
  return v;
}
const double kMarks[] = {0.5, 1, 2, 5, 10, 20, 30, 60};
}  // namespace

int main(int argc, char** argv) {
  std::string seq;
  double duration = 60;
  std::vector<double> starts = {0, 20, 40, 60, 80};
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (i + 1 >= argc) usage("missing value for " + a);
    const std::string v = argv[++i];
    if (a == "--seq") seq = v;
    else if (a == "--duration") {
      duration = number(v);
      if (duration <= 0) usage("--duration must be > 0");
    } else if (a == "--starts") {
      starts.clear();
      std::stringstream ss(v);
      std::string c;
      while (std::getline(ss, c, ',')) starts.push_back(number(c));
      if (starts.empty()) usage("--starts is empty");
    } else usage("unknown option " + a);
  }
  if (seq.empty()) usage("--seq is required");
  try {
    const auto imu = read_imu(seq + "/mav0/imu0/data.csv");
    const auto gt = read_groundtruth(seq + "/mav0/state_groundtruth_estimate0/data.csv");
    if (gt.empty() || imu.size() < 2) throw std::runtime_error("no data");
    std::ostringstream out;
    out << "{\"sequence\": " << str(seq) << ", \"duration_s\": " << num(duration) << ", \"gravity\": [0, 0, -9.81],\n \"runs\": [";
    bool first_run = true;
    for (size_t si = 0; si < starts.size(); ++si) {
      const std::int64_t t0 = gt.front().t + std::llround(starts[si] * 1e9);
      const std::int64_t t1 = t0 + std::llround(duration * 1e9);
      if (t1 > gt.back().t) throw std::runtime_error("start " + num(starts[si]) + " s + duration passes the end of the ground truth");
      // the sample interval that holds t0
      const auto it = std::upper_bound(imu.begin(), imu.end(), t0, [](std::int64_t t, const Sample& s) { return t < s.t; });
      if (it == imu.begin()) throw std::runtime_error("no IMU sample before the start");
      if (it == imu.end()) throw std::runtime_error("no IMU sample after the start");
      const size_t k0 = static_cast<size_t>(it - imu.begin()) - 1;
      // the first sample at or after t1, or the one before it where that one
      // would pass the last ground-truth row
      size_t k1 = k0 + 1;
      while (k1 + 1 < imu.size() && imu[k1].t < t1) ++k1;
      if (imu[k1].t > gt.back().t && k1 > k0 + 1) --k1;
      if (imu[k1].t > gt.back().t || imu[k1].t + 50'000'000 < t1)  // or more than 50 ms short of the end
        throw std::runtime_error("the IMU ends " + num((t1 - imu[k1].t) * 1e-9) + " s before start " + num(starts[si]) +
                                 " s + duration");
      const State x0 = interpolate(gt, t0);
      out << (first_run ? "\n" : ",\n") << "  {\"start_s\": " << num(starts[si]) << ", \"start_bias_g\": [" << num(x0.bg.x()) << ", "
          << num(x0.bg.y()) << ", " << num(x0.bg.z()) << "], \"start_bias_a\": [" << num(x0.ba.x()) << ", " << num(x0.ba.y()) << ", "
          << num(x0.ba.z()) << "]";
      first_run = false;
      for (const char* mode : {"gt_start", "gt_track", "zero"}) {
        const std::string m = mode;
        std::vector<State> xs;
        if (m == "gt_track") {
          // one interval at a time, each with the ground truth's bias at its start
          State x = x0;
          for (size_t k = k0; k < k1; ++k) {
            const State b = interpolate(gt, std::max(x.t, imu[k].t));
            x = integrate(x, imu, k, k + 1, Bias{b.bg, b.ba}).back();
            xs.push_back(x);
          }
        } else {
          xs = integrate(x0, imu, k0, k1, m == "zero" ? Bias{} : Bias{x0.bg, x0.ba});
        }
        out << ", \"" << m << "\": {\"position_error_m\": {";
        size_t mi = 0;
        bool firstm = true;
        std::ostringstream curve;
        double next_curve = 0.5;
        bool firstc = true;
        for (const State& x : xs) {
          const double el = (x.t - t0) * 1e-9;
          const double e = (x.p - interpolate(gt, x.t).p).norm();
          while (mi < std::size(kMarks) && el >= kMarks[mi] - 1e-9) {
            if (kMarks[mi] <= duration + 1e-9) out << (firstm ? "" : ", ") << "\"" << num(kMarks[mi]) << "\": " << num(e), firstm = false;
            ++mi;
          }
          if (si == 0 && el >= next_curve - 1e-9) {
            curve << (firstc ? "" : ", ") << "[" << num(el) << ", " << num(e) << "]";
            firstc = false;
            while (next_curve <= el + 1e-9) next_curve += 0.5;
          }
        }
        const State& xe = xs.back();
        const State ge = interpolate(gt, xe.t);
        out << "}, \"end_position_error_m\": " << num((xe.p - ge.p).norm())
            << ", \"end_velocity_error_mps\": " << num((xe.v - ge.v).norm())
            << ", \"end_rotation_error_deg\": " << num(rotation_error_deg(xe.R, ge.R));
        if (si == 0) out << ", \"curve\": [" << curve.str() << "]";
        out << "}";
      }
      out << "}";
    }
    out << "\n ]}\n";
    std::cout << out.str();
  } catch (const std::exception& e) {
    std::cerr << "imu_integrate_run: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
