// imu.cpp — strapdown integration and preintegration by hand (step-10).
// The model and the conventions are in imu.hpp. SO(3) comes from step-6's lie/.
#include "learn_slam/imu.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include "learn_slam/lie.hpp"

namespace learn_slam::imu {

namespace {
std::vector<double> fields(const std::string& line) {
  std::vector<double> f;
  std::stringstream ss(line);
  std::string cell;
  while (std::getline(ss, cell, ',')) {
    size_t used = 0;
    f.push_back(std::stod(cell, &used));
    while (used < cell.size() && std::isspace(static_cast<unsigned char>(cell[used]))) ++used;
    if (used != cell.size()) throw std::invalid_argument(cell);
  }
  return f;
}
template <class F>
void each_row(const std::string& csv, size_t columns, F f) {
  std::ifstream in(csv);
  if (!in) throw std::runtime_error(csv + ": cannot open");
  std::string line;
  int n = 0;
  while (std::getline(in, line)) {
    ++n;
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty() || line[0] == '#') continue;
    std::vector<double> v;
    try {
      v = fields(line);
    } catch (const std::exception&) {
      throw std::runtime_error(csv + ":" + std::to_string(n) + ": not numbers");
    }
    if (v.size() != columns)
      throw std::runtime_error(csv + ":" + std::to_string(n) + ": " + std::to_string(v.size()) + " columns, expected " +
                               std::to_string(columns));
    // the time stamp again as an integer: a double holds ns since 1970 only to ~256 ns;
    // the whole first field must be one (no "1.4e18", no ".0")
    const std::string first = line.substr(0, line.find(','));
    size_t used = 0;
    std::int64_t t = 0;
    try {
      t = std::stoll(first, &used);
    } catch (const std::exception&) {
      used = 0;
    }
    while (used < first.size() && std::isspace(static_cast<unsigned char>(first[used]))) ++used;
    if (used == 0 || used != first.size())
      throw std::runtime_error(csv + ":" + std::to_string(n) + ": the time stamp is not a whole number of ns");
    f(t, v, n);
  }
}
Mat3 skew(const Vec3& v) { return so3::hat(v); }
}  // namespace

std::vector<Sample> read_imu(const std::string& csv) {
  std::vector<Sample> out;
  each_row(csv, 7, [&](std::int64_t t, const std::vector<double>& v, int n) {
    if (!out.empty() && t <= out.back().t) throw std::runtime_error(csv + ":" + std::to_string(n) + ": time does not increase");
    Sample s;
    s.t = t, s.gyro = Vec3(v[1], v[2], v[3]), s.acc = Vec3(v[4], v[5], v[6]);
    out.push_back(s);
  });
  return out;
}

std::vector<State> read_groundtruth(const std::string& csv) {
  std::vector<State> out;
  each_row(csv, 17, [&](std::int64_t t, const std::vector<double>& v, int n) {
    if (!out.empty() && t <= out.back().t) throw std::runtime_error(csv + ":" + std::to_string(n) + ": time does not increase");
    State s;
    s.t = t;
    s.p = Vec3(v[1], v[2], v[3]);
    s.R = Eigen::Quaterniond(v[4], v[5], v[6], v[7]).normalized().toRotationMatrix();
    s.v = Vec3(v[8], v[9], v[10]);
    s.bg = Vec3(v[11], v[12], v[13]);
    s.ba = Vec3(v[14], v[15], v[16]);
    out.push_back(s);
  });
  return out;
}

State interpolate(const std::vector<State>& gt, std::int64_t t) {
  if (gt.empty() || t < gt.front().t || t > gt.back().t) throw std::out_of_range("interpolate: t outside the ground truth");
  auto it = std::lower_bound(gt.begin(), gt.end(), t, [](const State& s, std::int64_t x) { return s.t < x; });
  if (it->t == t) return *it;
  const State& b = *it;
  const State& a = *(it - 1);
  const double u = double(t - a.t) / double(b.t - a.t);
  State x;
  x.t = t;
  x.p = a.p + u * (b.p - a.p), x.v = a.v + u * (b.v - a.v);
  x.bg = a.bg + u * (b.bg - a.bg), x.ba = a.ba + u * (b.ba - a.ba);
  x.R = Eigen::Quaterniond(a.R).slerp(u, Eigen::Quaterniond(b.R)).toRotationMatrix();
  return x;
}

std::vector<State> integrate(const State& x0, const std::vector<Sample>& s, size_t first, size_t last, const Bias& b,
                             const Vec3& g) {
  if (!(first < last && last < s.size())) throw std::invalid_argument("integrate: need first < last < samples");
  if (x0.t < s[first].t || x0.t >= s[first + 1].t) throw std::invalid_argument("integrate: x0.t outside the first interval");
  std::vector<State> out;
  State x = x0;
  std::int64_t t = x0.t;
  for (size_t k = first; k < last; ++k) {
    const double dt = (s[k + 1].t - t) * 1e-9;
    const Vec3 w = s[k].gyro - b.g, a = s[k].acc - b.a;
    const Vec3 Ra = x.R * a;
    x.p += x.v * dt + 0.5 * (g + Ra) * dt * dt;
    x.v += (g + Ra) * dt;
    x.R = x.R * so3::Exp(w * dt);
    t = x.t = s[k + 1].t;
    out.push_back(x);
  }
  return out;
}

const char* scheme_name(Scheme s) { return s == Scheme::Manifold ? "manifold" : "tangent"; }

namespace {
// c(x) in Jr(theta)^-1 = I + [theta]x / 2 + c(|theta|) [theta]x^2, and dc/dx;
// series below 0.1, where the closed form cancels
void jrinv_coefficient(double x, double* c, double* dc) {
  if (x < 0.1) {
    const double x2 = x * x;
    *c = 1.0 / 12 + x2 / 720 + x2 * x2 / 30240 + x2 * x2 * x2 / 1209600;
    *dc = x / 360 + x * x2 / 7560 + x * x2 * x2 / 201600;
    return;
  }
  const double s = std::sin(x / 2), cot = std::cos(x / 2) / s;
  *c = 1 / (x * x) - cot / (2 * x);
  *dc = -2 / (x * x * x) + (x / (s * s) + 2 * cot) / (4 * x * x);
}
// d(Jr(theta)^-1 w) / d theta
Mat3 jrinv_apply_jacobian(const Vec3& th, const Vec3& w) {
  const double x = th.norm();
  double c, dc;
  jrinv_coefficient(x, &c, &dc);
  // f = w + theta x w / 2 + c (theta (theta . w) - w |theta|^2)
  const Vec3 q = th * th.dot(w) - w * th.squaredNorm();
  Mat3 J = -0.5 * skew(w) + c * (th * w.transpose() + th.dot(w) * Mat3::Identity() - 2 * w * th.transpose());
  if (x > 0) J += q * (dc / x) * th.transpose();
  return J;
}
}  // namespace

void Preintegration::add(const Vec3& gyro, const Vec3& acc, double dt) {
  if (!(dt > 0)) throw std::invalid_argument("Preintegration::add: dt must be > 0");
  const Vec3 w = gyro - bias_.g, a = acc - bias_.a;
  const double h = 0.5 * dt * dt;
  const Mat3 R = dR();  // before the update
  const Vec3 Ra = R * a;
  const Mat3 Ra_x = R * skew(a);  // d(R a)/d(right perturbation of R) = -R [a]x
  if (scheme_ == Scheme::Manifold) {
    const Mat3 a_H_bg = -Ra_x * dR_dbg_;
    dp_dba_ += dv_dba_ * dt - h * R;
    dp_dbg_ += dv_dbg_ * dt + h * a_H_bg;
    dv_dba_ -= R * dt;
    dv_dbg_ += a_H_bg * dt;
    const Mat3 E = so3::Exp(w * dt);
    dR_dbg_ = E.transpose() * dR_dbg_ - so3::Jr(w * dt) * dt;
    dp_ += dv_ * dt + Ra * h;
    dv_ += Ra * dt;
    dRm_ = dRm_ * E;
  } else {
    // GTSAM's TangentPreintegration: the state (theta, p, v) moves in R^9.
    // theta is never wrapped and Jr(theta)^-1 is singular at |theta| = 2 pi:
    // stop at pi (the Manifold scheme has no such limit)
    const Vec3 theta_next = theta_ + so3::JrInv(theta_) * w * dt;
    if (!(theta_next.norm() <= M_PI))
      throw std::domain_error("Preintegration (tangent): |theta| would pass pi; use a shorter window or the manifold scheme");
    const Mat3 a_H_theta = -Ra_x * so3::Jr(theta_);
    const Mat3 A00 = Mat3::Identity() + jrinv_apply_jacobian(theta_, w) * dt;
    const Mat3 th_bg = dR_dbg_;
    dp_dba_ += dv_dba_ * dt - h * R;
    dv_dba_ -= R * dt;
    dR_dbg_ = A00 * th_bg - so3::JrInv(theta_) * dt;
    dp_dbg_ += a_H_theta * h * th_bg + dt * dv_dbg_;
    dv_dbg_ += a_H_theta * dt * th_bg;
    dp_ += dv_ * dt + Ra * h;
    dv_ += Ra * dt;
    theta_ = theta_next;
  }
  dt_ += dt;
}

Mat3 Preintegration::dR() const { return scheme_ == Scheme::Manifold ? dRm_ : so3::Exp(theta_); }

Preintegration::Delta Preintegration::corrected(const Bias& b) const {
  const Vec3 dg = b.g - bias_.g, da = b.a - bias_.a;
  Delta d;
  d.R = scheme_ == Scheme::Manifold ? Mat3(dRm_ * so3::Exp(dR_dbg_ * dg)) : so3::Exp(theta_ + dR_dbg_ * dg);
  d.v = dv_ + dv_dbg_ * dg + dv_dba_ * da;
  d.p = dp_ + dp_dbg_ * dg + dp_dba_ * da;
  return d;
}

State Preintegration::predict(const State& xi, const Vec3& g) const {
  State x = xi;
  x.t = xi.t + std::llround(dt_ * 1e9);
  x.R = xi.R * dR();
  x.v = xi.v + g * dt_ + xi.R * dv_;
  x.p = xi.p + xi.v * dt_ + 0.5 * g * dt_ * dt_ + xi.R * dp_;
  return x;
}

double rotation_error_deg(const Mat3& R, const Mat3& R_true) {
  return so3::Log(R.transpose() * R_true).norm() * 180.0 / M_PI;
}

}  // namespace learn_slam::imu
