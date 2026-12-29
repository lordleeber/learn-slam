#include "learn_slam/vio_euroc.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>

namespace learn_slam::vio {
namespace {
std::vector<std::string> split(const std::string& line) {
  std::vector<std::string> f;
  std::stringstream ss(line);
  std::string x;
  while (std::getline(ss, x, ',')) {
    while (!x.empty() && (x.back() == '\r' || x.back() == ' ')) x.pop_back();
    while (!x.empty() && x.front() == ' ') x.erase(x.begin());
    f.push_back(x);
  }
  return f;
}
std::int64_t to_ns(const std::string& s, const std::string& where) {
  size_t used = 0;
  long long v = 0;
  try {
    v = std::stoll(s, &used);
  } catch (const std::exception&) {
    used = 0;
  }
  if (used != s.size() || s.empty()) throw std::runtime_error(where + ": bad timestamp '" + s + "'");
  return v;
}
double to_d(const std::string& s, const std::string& where) {
  size_t used = 0;
  double v = 0;
  try {
    v = std::stod(s, &used);
  } catch (const std::exception&) {
    used = 0;
  }
  if (used != s.size() || s.empty() || !std::isfinite(v)) throw std::runtime_error(where + ": bad number '" + s + "'");
  return v;
}
template <class F>
void each_row(const std::string& path, F f) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot read " + path);
  std::string line;
  int n = 0;
  while (std::getline(in, line)) {
    ++n;
    if (line.empty() || line[0] == '#' || line == "\r") continue;
    f(split(line), path + ":" + std::to_string(n));
  }
}
}  // namespace

EurocSequence read_euroc(const std::string& mav0) {
  EurocSequence s;
  each_row(mav0 + "/imu0/data.csv", [&](const std::vector<std::string>& r, const std::string& w) {
    if (r.size() != 7) throw std::runtime_error(w + ": expected 7 columns");
    ImuSample m;
    m.t_ns = to_ns(r[0], w);
    m.w = {to_d(r[1], w), to_d(r[2], w), to_d(r[3], w)};
    m.a = {to_d(r[4], w), to_d(r[5], w), to_d(r[6], w)};
    s.imu.push_back(m);
  });
  std::map<std::int64_t, std::string> right;
  each_row(mav0 + "/cam1/data.csv", [&](const std::vector<std::string>& r, const std::string& w) {
    if (r.size() != 2) throw std::runtime_error(w + ": expected 2 columns");
    right[to_ns(r[0], w)] = mav0 + "/cam1/data/" + r[1];
  });
  each_row(mav0 + "/cam0/data.csv", [&](const std::vector<std::string>& r, const std::string& w) {
    if (r.size() != 2) throw std::runtime_error(w + ": expected 2 columns");
    const std::int64_t t = to_ns(r[0], w);
    const auto it = right.find(t);
    if (it == right.end()) {
      ++s.unpaired;
      return;
    }
    s.frames.push_back({t, mav0 + "/cam0/data/" + r[1], it->second});
  });
  auto by_t = [](const auto& a, const auto& b) { return a.t_ns < b.t_ns; };
  std::stable_sort(s.imu.begin(), s.imu.end(), by_t);
  std::stable_sort(s.frames.begin(), s.frames.end(), by_t);
  if (s.imu.empty()) throw std::runtime_error(mav0 + ": no IMU rows");
  if (s.frames.empty()) throw std::runtime_error(mav0 + ": no stereo frame (cam0 and cam1 share no timestamp)");
  return s;
}

bool frame_ready(std::int64_t t_frame_ns, std::int64_t t_imu_ns, double dt_cam_to_imu_s) {
  // compare in seconds relative to the frame, so 1e9-sized times lose nothing
  return static_cast<double>(t_imu_ns - t_frame_ns) * 1e-9 - dt_cam_to_imu_s > 0;
}

Eigen::Quaterniond imu_in_world(const Eigen::Vector4d& q) {
  // ov_core::quat_2_Rot (JPL, x y z w): R_GtoI = (2w^2-1) I - 2w [v]x + 2 v v^T
  const Eigen::Vector3d v = q.head<3>();
  const double w = q(3);
  Eigen::Matrix3d vx;
  vx << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  const Eigen::Matrix3d R_GtoI = (2 * w * w - 1) * Eigen::Matrix3d::Identity() - 2 * w * vx + 2 * v * v.transpose();
  Eigen::Quaterniond out(R_GtoI.transpose());
  out.normalize();
  return out;
}
}  // namespace learn_slam::vio
