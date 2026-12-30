// fake_engine.cpp — learn_slam::Engine stand-in for the tests (no ORB-SLAM3).
//
// Every track() call appends one JSON line to $LEARN_SLAM_FAKE_ENGINE_LOG:
//   {"t": <frame t>, "left_rows": .., "right_rows": .., "imu": [t, ...]}
// so a test can check what the node handed over (stereo pairing, IMU
// windows) against what ORB-SLAM3's examples would hand over.
// Poses are a known function of the frame time s = t - t(first frame):
//   T_w_c = Rz(0.1 s) with translation (s, 0.5 sin s, 0.1)
//   T_c_b = Rx(90 deg) with translation (0.1, 0.2, 0.3)   (inertial modes)
// track() returns T_c_w = T_w_c^-1 and T_w_b = T_w_c T_c_b, exactly the
// directions ORB-SLAM3 returns (see engine.hpp).
// States: frames 0 and 1 NOT_INITIALIZED, then OK; frame indices listed in
// $LEARN_SLAM_FAKE_LOST (comma separated) are LOST.
// $LEARN_SLAM_FAKE_MAP_CHANGE=k: map_changed is true at frame k, and the
// frames BEFORE k are reported in an old world frame shifted by +1 m in x
// (as ORB-SLAM3 before its IMU initialisation); f_traj.txt is all in the
// final frame, as SaveTrajectoryEuRoC writes it after the change.
// $LEARN_SLAM_FAKE_THROW=k: track() throws std::runtime_error at frame k
// (after logging the call), as an engine can on a bad frame.
// shutdown() writes f_traj.txt like SaveTrajectoryEuRoC (t[ns] tx ty tz qx
// qy qz qw), the child pose of every OK frame.
// Copyright: MIT (learn-slam).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>

#include "learn_slam_orbslam3/engine.hpp"

namespace learn_slam {
namespace {

class FakeEngine : public Engine {
 public:
  explicit FakeEngine(Mode mode) : mode_(mode) {
    if (const char* p = std::getenv("LEARN_SLAM_FAKE_ENGINE_LOG")) log_.open(p, std::ios::app);
    if (const char* l = std::getenv("LEARN_SLAM_FAKE_LOST")) {
      std::stringstream ss(l);
      std::string tok;
      while (std::getline(ss, tok, ',')) if (!tok.empty()) lost_.insert(std::stoi(tok));
    }
    if (const char* c = std::getenv("LEARN_SLAM_FAKE_MAP_CHANGE")) change_at_ = std::stoi(c);
    if (const char* c = std::getenv("LEARN_SLAM_FAKE_THROW")) throw_at_ = std::stoi(c);
  }

  TrackOutput track(const cv::Mat& left, const cv::Mat& right, double t,
                    const std::vector<ImuSample>& imu) override {
    if (n_ == 0) t0_ = t;
    if (log_) {
      log_ << std::setprecision(17) << "{\"t\": " << t << ", \"left_rows\": " << left.rows
           << ", \"right_rows\": " << right.rows << ", \"left_px0\": "
           << (left.empty() ? -1 : int(left.at<unsigned char>(0, 0))) << ", \"imu\": [";
      for (std::size_t i = 0; i < imu.size(); ++i) log_ << (i ? ", " : "") << imu[i].t;
      log_ << "], \"imu_az\": [";
      for (std::size_t i = 0; i < imu.size(); ++i) log_ << (i ? ", " : "") << imu[i].az;
      log_ << "]}\n";
      log_.flush();
    }
    if (n_ == throw_at_) throw std::runtime_error("fake engine: throw at frame " + std::to_string(n_));
    const double s = t - t0_;
    Eigen::Isometry3d Twc = Eigen::Isometry3d::Identity();
    Twc.linear() = Eigen::AngleAxisd(0.1 * s, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    Twc.translation() = Eigen::Vector3d(s, 0.5 * std::sin(s), 0.1);
    Eigen::Isometry3d Tcb = Eigen::Isometry3d::Identity();
    Tcb.linear() = Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitX()).toRotationMatrix();
    Tcb.translation() = Eigen::Vector3d(0.1, 0.2, 0.3);
    TrackOutput out;
    out.state = (n_ < 2) ? kNotInitialized : (lost_.count(n_) ? kLost : kOk);
    out.map_changed = (n_ == change_at_);
    Eigen::Isometry3d old = Eigen::Isometry3d::Identity();  // old world <- final world
    if (change_at_ >= 0 && n_ < change_at_) old.translation() = Eigen::Vector3d(1.0, 0, 0);
    out.T_c_w = (old * Twc).inverse();
    out.T_w_b = old * Twc * Tcb;
    if (out.state == kOk) {
      const Eigen::Isometry3d child = is_inertial(mode_) ? Twc * Tcb : Twc;
      saved_.push_back({t, child});
    }
    ++n_;
    return out;
  }

  void shutdown(const std::string& out_dir) override {
    if (out_dir.empty()) return;
    std::ofstream f(out_dir + "/f_traj.txt");
    f << std::fixed;
    for (const auto& [t, T] : saved_) {
      Eigen::Quaterniond q(T.linear());
      f << std::setprecision(6) << 1e9 * t << std::setprecision(9) << " " << T.translation().x()
        << " " << T.translation().y() << " " << T.translation().z() << " " << q.x() << " "
        << q.y() << " " << q.z() << " " << q.w() << "\n";
    }
  }

 private:
  Mode mode_;
  std::ofstream log_;
  std::set<int> lost_;
  int n_ = 0;
  int change_at_ = -1;
  int throw_at_ = -1;
  double t0_ = 0.0;
  std::vector<std::pair<double, Eigen::Isometry3d>> saved_;
};

}  // namespace

std::unique_ptr<Engine> make_engine(Mode mode, const std::string&, const std::string&, bool, const std::string&) {
  return std::make_unique<FakeEngine>(mode);
}

}  // namespace learn_slam
