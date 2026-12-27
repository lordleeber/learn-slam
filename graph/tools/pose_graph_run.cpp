// pose_graph_run — step-8 acceptance numbers: the end-pose error and the
// marginal covariance of the end pose, without and with the loop edge, as
// JSON (with the trajectories, for the chapter's figure).
//
// Usage: pose_graph_run [--seed K] [--steps N] [--monte-carlo M]
// --monte-carlo M adds, for seeds K..K+M-1, the mean and median end errors and
// the mean NEES (3 when the covariance is right) with and without the loop.
#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include "json.hpp"
#include "learn_slam/pose_graph.hpp"

using namespace learn_slam;
using namespace learn_slam::pose_graph;
using json::arr;
using json::num;

namespace {
[[noreturn]] void usage(const std::string& why) {
  std::cerr << "pose_graph_run: " << why << "\nusage: pose_graph_run [--seed K] [--steps N] [--monte-carlo M]\n";
  std::exit(2);
}

long parse_int(const std::string& s, long lo, long hi) {
  size_t used = 0;
  long v = 0;
  try {
    v = std::stol(s, &used);
  } catch (const std::exception&) {
    usage("not an integer: " + s);
  }
  if (used != s.size() || v < lo || v > hi) usage("out of range: " + s);
  return v;
}

std::string poses(const std::vector<gtsam::Pose2>& p) {
  std::string o = "[";
  for (size_t i = 0; i < p.size(); ++i) o += (i ? ", " : "") + arr(std::vector<double>{p[i].x(), p[i].y(), p[i].theta()});
  return o + "]";
}

std::string mat(const Eigen::Matrix3d& m) {
  std::string o = "[";
  for (int r = 0; r < 3; ++r) o += (r ? ", " : "") + arr(std::vector<double>{m(r, 0), m(r, 1), m(r, 2)});
  return o + "]";
}

std::string solution(const Solution& s) {
  const Eigen::Vector3d sd = s.end_cov.diagonal().cwiseSqrt(), md = s.mid_cov.diagonal().cwiseSqrt();
  return "{\"end_position_error_m\": " + num(s.end_position_error) +
         ", \"end_heading_error_deg\": " + num(s.end_heading_error * 180 / M_PI) +
         ", \"end_sigma\": [" + num(sd[0]) + ", " + num(sd[1]) + ", " + num(sd[2] * 180 / M_PI) + "]" +
         ", \"mid_index\": " + std::to_string((s.estimate.size() - 1) / 2) +
         ", \"mid_sigma\": [" + num(md[0]) + ", " + num(md[1]) + ", " + num(md[2] * 180 / M_PI) + "]" +
         ", \"end_sigma_units\": \"m, m, deg\", \"end_cov\": " + mat(s.end_cov) + ", \"mid_cov\": " + mat(s.mid_cov) +
         ", \"end_cov_det\": " + num(s.end_cov.determinant()) + ", \"end_nees\": " + num(s.end_nees) +
         ", \"iterations\": " + std::to_string(s.iterations) + ", \"initial_error\": " + num(s.initial_error) +
         ", \"final_error\": " + num(s.final_error) + ", \"isam2_vs_batch\": " + num(s.isam2_vs_batch) +
         ",\n   \"estimate\": " + poses(s.estimate) + "}";
}

double median(std::vector<double> v) {
  std::sort(v.begin(), v.end());
  const size_t n = v.size();
  return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}
}  // namespace

int main(int argc, char** argv) {
  Config c;
  long mc = 0;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (i + 1 >= argc) usage("missing value for " + a);
    const std::string v = argv[++i];
    if (a == "--seed") c.seed = static_cast<std::uint32_t>(parse_int(v, 0, 4294967295L));
    else if (a == "--steps") c.steps = static_cast<int>(parse_int(v, 3, 100000));
    else if (a == "--monte-carlo") mc = parse_int(v, 1, 100000);
    else usage("unknown option " + a);
  }
  const Solution open = solve(c, false), closed = solve(c, true);
  std::cout << "{\"config\": {\"steps\": " << c.steps << ", \"radius_m\": " << num(c.radius)
            << ", \"odom_sigma\": [" << num(c.odom_sigma_xy) << ", " << num(c.odom_sigma_theta * 180 / M_PI) << "]"
            << ", \"loop_sigma\": [" << num(c.loop_sigma_xy) << ", " << num(c.loop_sigma_theta * 180 / M_PI) << "]"
            << ", \"sigma_units\": \"m, deg\", \"seed\": " << c.seed << "},\n"
            << " \"truth\": " << poses(truth(c)) << ",\n"
            << " \"dead_reckoning\": " << poses(open.initial) << ",\n"
            << " \"without_loop\": " << solution(open) << ",\n"
            << " \"with_loop\": " << solution(closed);
  if (mc > 0) {
    std::vector<double> e0, e1, n0, n1;
    for (long k = 0; k < mc; ++k) {
      Config ck = c;
      ck.seed = static_cast<std::uint32_t>(c.seed + k);
      const Solution a = solve(ck, false), b = solve(ck, true);
      e0.push_back(a.end_position_error), e1.push_back(b.end_position_error);
      n0.push_back(a.end_nees), n1.push_back(b.end_nees);
    }
    auto mean = [](const std::vector<double>& v) {
      double s = 0;
      for (double x : v) s += x;
      return s / v.size();
    };
    std::cout << ",\n \"monte_carlo\": {\"runs\": " << mc
              << ", \"without_loop\": {\"mean_end_position_error_m\": " << num(mean(e0))
              << ", \"median_end_position_error_m\": " << num(median(e0)) << ", \"mean_nees\": " << num(mean(n0)) << "}"
              << ", \"with_loop\": {\"mean_end_position_error_m\": " << num(mean(e1))
              << ", \"median_end_position_error_m\": " << num(median(e1)) << ", \"mean_nees\": " << num(mean(n1)) << "}}";
  }
  std::cout << "}\n";
  return 0;
}
