// euroc.cpp — EuRoC ASL files (step-9). The yaml files are read line by line:
// the few keys needed here, not a general YAML parser.
#include "learn_slam/euroc.hpp"

#include <algorithm>
#include <fstream>
#include <regex>
#include <sstream>
#include <stdexcept>

namespace learn_slam::vision {

namespace {
[[noreturn]] void fail(const std::string& path, const std::string& what) {
  throw std::runtime_error(path + ": " + what);
}
std::string read_all(const std::string& path) {
  std::ifstream in(path);
  if (!in) fail(path, "cannot open");
  std::stringstream s;
  s << in.rdbuf();
  return s.str();
}
// the numbers in "key: [a, b, ...]", which may run over several lines
std::vector<double> list(const std::string& text, const std::string& key, const std::string& path) {
  const std::regex re("(^|\\n)\\s*" + key + ":\\s*\\[([^\\]]*)\\]");
  std::smatch m;
  if (!std::regex_search(text, m, re)) fail(path, "no '" + key + ": [...]'");
  std::vector<double> v;
  std::stringstream s(m[2].str());
  std::string item;
  while (std::getline(s, item, ',')) {
    size_t used = 0;
    try {
      v.push_back(std::stod(item, &used));
    } catch (const std::exception&) {
      fail(path, "bad number in " + key + ": '" + item + "'");
    }
  }
  return v;
}
double scalar(const std::string& text, const std::string& key, const std::string& path) {
  const std::regex re("(^|\\n)\\s*" + key + ":\\s*([-+0-9.eE]+)");
  std::smatch m;
  if (!std::regex_search(text, m, re)) fail(path, "no '" + key + ": <number>'");
  return std::stod(m[2].str());
}
std::vector<std::vector<std::string>> csv_rows(const std::string& path) {
  std::ifstream in(path);
  if (!in) fail(path, "cannot open");
  std::vector<std::vector<std::string>> rows;
  std::string line;
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty() || line[0] == '#') continue;
    std::vector<std::string> f;
    std::stringstream s(line);
    std::string item;
    while (std::getline(s, item, ',')) f.push_back(item);
    rows.push_back(f);
  }
  return rows;
}
std::int64_t stamp(const std::string& s, const std::string& path) {
  size_t used = 0;
  long long v = 0;
  try {
    v = std::stoll(s, &used);
  } catch (const std::exception&) {
    fail(path, "bad timestamp '" + s + "'");
  }
  if (used != s.size()) fail(path, "bad timestamp '" + s + "'");
  return v;
}
}  // namespace

std::vector<Stamped> read_image_list(const std::string& csv) {
  std::vector<Stamped> out;
  for (const auto& r : csv_rows(csv)) {
    if (r.size() != 2) fail(csv, "expected 'timestamp,filename'");
    out.push_back({stamp(r[0], csv), r[1]});
  }
  return out;
}

Sensor read_camera_yaml(const std::string& path) {
  const std::string t = read_all(path);
  Sensor s;
  const auto in = list(t, "intrinsics", path), d = list(t, "distortion_coefficients", path),
             T = list(t, "data", path), res = list(t, "resolution", path);
  if (in.size() != 4 || d.size() != 4 || T.size() != 16 || res.size() != 2) fail(path, "unexpected list sizes");
  s.camera.fx = in[0], s.camera.fy = in[1], s.camera.cx = in[2], s.camera.cy = in[3];
  s.camera.k1 = d[0], s.camera.k2 = d[1], s.camera.p1 = d[2], s.camera.p2 = d[3];
  for (int r = 0; r < 4; ++r)
    for (int c = 0; c < 4; ++c) s.T_BS.matrix()(r, c) = T[4 * r + c];
  s.width = static_cast<int>(res[0]), s.height = static_cast<int>(res[1]);
  return s;
}

std::vector<GtPose> read_groundtruth(const std::string& csv) {
  std::vector<GtPose> out;
  for (const auto& r : csv_rows(csv)) {
    if (r.size() < 8) fail(csv, "expected at least 8 columns (t, p, q)");
    GtPose g;
    g.t = stamp(r[0], csv);
    try {
      g.p = Eigen::Vector3d(std::stod(r[1]), std::stod(r[2]), std::stod(r[3]));
      g.q = Eigen::Quaterniond(std::stod(r[4]), std::stod(r[5]), std::stod(r[6]), std::stod(r[7])).normalized();
    } catch (const std::exception&) {
      fail(csv, "bad number in row at t = " + r[0]);
    }
    out.push_back(g);
  }
  std::sort(out.begin(), out.end(), [](const GtPose& a, const GtPose& b) { return a.t < b.t; });
  return out;
}

Eigen::Isometry3d interpolate(const std::vector<GtPose>& gt, std::int64_t t) {
  if (gt.empty() || t < gt.front().t || t > gt.back().t) throw std::out_of_range("time outside the ground truth");
  auto hi = std::lower_bound(gt.begin(), gt.end(), t, [](const GtPose& g, std::int64_t v) { return g.t < v; });
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  if (hi->t == t) {
    T.linear() = hi->q.toRotationMatrix();
    T.translation() = hi->p;
    return T;
  }
  const auto lo = hi - 1;
  const double a = static_cast<double>(t - lo->t) / static_cast<double>(hi->t - lo->t);
  T.linear() = lo->q.slerp(a, hi->q).toRotationMatrix();
  T.translation() = (1 - a) * lo->p + a * hi->p;
  return T;
}

Checkerboard read_checkerboard_yaml(const std::string& path) {
  const std::string t = read_all(path);
  if (t.find("checkerboard") == std::string::npos) fail(path, "not a checkerboard target");
  Checkerboard b;
  b.rows = static_cast<int>(scalar(t, "targetRows", path));
  b.cols = static_cast<int>(scalar(t, "targetCols", path));
  b.row_spacing = scalar(t, "rowSpacingMeters", path);
  b.col_spacing = scalar(t, "colSpacingMeters", path);
  return b;
}

}  // namespace learn_slam::vision
