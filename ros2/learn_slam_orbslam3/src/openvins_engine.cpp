// openvins_engine.cpp — learn_slam::Engine on top of OpenVINS (ov_msckf),
// ROADMAP step-20: the same node and topics as orbslam3_node, another
// engine, so that the step-18 chain runs unchanged with it.
//
// OpenVINS is the step-15 build (third_party/opt/openvins, the upstream
// commit in scripts/third_party.lock, without ROS); GPLv3 applies to the
// linked binary. This source file: MIT (learn-slam).
//
// Only stereo inertial. Config: engine_config (the node parameter), default
// sim/openvins/x500_stereo/estimator_config.yaml (LEARN_SLAM_OPENVINS_CONFIG
// at build time, or, if that file is gone, the same path from the
// executable's place in build/ros2/learn_slam_orbslam3); ORB-SLAM3's
// vocabulary and settings are not used.
// Per frame, as OpenVINS's own ROS 1 wrapper and step-15's openvins_euroc:
// the frame's IMU window first (feed_measurement_imu), then the stereo pair
// (feed_measurement_camera). The node's IMU window (imu_window.hpp) holds the
// samples up to the frame's stamp; Gazebo stamps the 200 Hz IMU and the
// 20 Hz cameras on the same simulation steps, so the last one is AT the
// frame (OpenVINS would wait for one after it; the difference is the
// interpolation of one 5 ms step, see vio_euroc.hpp frame_ready).
// Output: tracking state OK once OpenVINS is initialised (its static
// initialiser waits for the take-off's jerk) AND its state is at this
// frame's time; NOT_INITIALIZED before; RECENTLY_LOST for a frame OpenVINS
// did not propagate to (out of order, no IMU up to it), so that an older
// state never goes out under a newer stamp; LOST while too few features are
// tracked while the IMU is at rest (feature_health.hpp, step-21: fewer than
// 12 MSCKF + SLAM features for 1 s with the accelerometer's sample std over
// the last 1 s under 0.3 m/s^2, as when it diverged by 2.4 m after a
// touchdown in step-20; standing 0.05, PX4's take-off 0.68-0.85):
// OpenVINS has no lost state of its own and gives a pose for every frame
// once initialised, also while it diverges.
// T_w_b = the IMU in OpenVINS's global frame (gravity aligned, z up, yaw
// where it initialised): R_ItoG = R_GtoI^T of its JPL quaternion (step-15,
// vio_euroc.hpp imu_in_world), p_IinG. OpenVINS never moves that frame (no
// loop closure, no map), so map_changed is false but on the first healthy
// frame after a LOST stretch (step-21: the pose may have diverged meanwhile). shutdown writes
// out_dir/f_traj.txt in ORB-SLAM3's EuRoC format (stamp in ns, then
// tx ty tz qx qy qz qw) with every pose it gave (an error on stderr if it
// cannot), so tools/eval_sim_slam.py
// reads it as it reads ORB-SLAM3's; kf_traj.txt is not written (no keyframes).
#include <cmath>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <iostream>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <vector>

#include "core/VioManager.h"
#include "core/VioManagerOptions.h"
#include "learn_slam_orbslam3/engine.hpp"
#include "learn_slam_orbslam3/feature_health.hpp"
#include "state/State.h"
#include "state/StateHelper.h"
#include "types/IMU.h"
#include "utils/opencv_yaml_parse.h"
#include "utils/print.h"

#ifndef LEARN_SLAM_OPENVINS_CONFIG
#define LEARN_SLAM_OPENVINS_CONFIG ""
#endif

namespace learn_slam {
namespace {

// ov_core::quat_2_Rot (JPL, x y z w): R_GtoI = (2w^2-1) I - 2w [v]x + 2 v v^T
Eigen::Matrix3d R_GtoI(const Eigen::Vector4d& q) {
  const Eigen::Vector3d v = q.head<3>();
  const double w = q(3);
  Eigen::Matrix3d vx;
  vx << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return (2 * w * w - 1) * Eigen::Matrix3d::Identity() - 2 * w * vx + 2 * v * v.transpose();
}

class OpenVinsEngine : public Engine {
 public:
  explicit OpenVinsEngine(const std::string& config) {
    if (!std::filesystem::is_regular_file(config)) {
      throw std::invalid_argument("OpenVINS config not found: " + config);
    }
    auto parser = std::make_shared<ov_core::YamlParser>(config);
    ov_msckf::VioManagerOptions p;
    p.print_and_load(parser);
    if (!parser->successful()) {
      throw std::invalid_argument("OpenVINS could not parse every parameter in " + config);
    }
    if (p.state_options.num_cameras != 2) {
      throw std::invalid_argument("the OpenVINS config must be stereo (max_cameras: 2): " + config);
    }
    p.use_multi_threading_subs = false;   // one frame at a time, on the node's worker thread
    sys_ = std::make_shared<ov_msckf::VioManager>(p);
  }

  TrackOutput track(const cv::Mat& left, const cv::Mat& right, double t,
                    const std::vector<ImuSample>& imu) override {
    for (const auto& s : imu) {
      acc_.push_back({s.t, Eigen::Vector3d(s.ax, s.ay, s.az)});
      ov_core::ImuData d;
      d.timestamp = s.t;
      d.wm << s.gx, s.gy, s.gz;
      d.am << s.ax, s.ay, s.az;
      sys_->feed_measurement_imu(d);
    }
    ov_core::CameraData c;
    c.timestamp = t;
    c.sensor_ids = {0, 1};
    c.images = {left, right};
    c.masks = {cv::Mat::zeros(left.rows, left.cols, CV_8UC1), cv::Mat::zeros(right.rows, right.cols, CV_8UC1)};
    sys_->feed_measurement_camera(c);
    TrackOutput out;
    if (!sys_->initialized()) {
      out.state = kNotInitialized;
      return out;
    }
    const auto st = sys_->get_state();
    // the state's clock is the IMU's: camera time + the camera-IMU offset
    if (std::abs(st->_timestamp - (t + st->_calib_dt_CAMtoIMU->value()(0))) > 1e-6) {
      out.state = kRecentlyLost;
      return out;
    }
    const size_t msckf = sys_->get_good_features_MSCKF().size(), slam = sys_->get_features_SLAM().size();
    while (!acc_.empty() && acc_.front().first < t - 1.0) acc_.pop_front();
    const bool healthy = health_check_.update(t, msckf + slam, at_rest());
    const Eigen::Matrix3d P = ov_msckf::StateHelper::get_marginal_covariance(st, {st->_imu->p()});
    health_.push_back({t, msckf, slam, std::sqrt(P.trace()), st->_imu->vel(), healthy});
    if (!healthy) {
      out.state = kLost;
      return out;
    }
    out.state = kOk;
    out.map_changed = health_check_.just_recovered();   // back from LOST: a new world for EKF2 (review)
    out.T_w_b.linear() = R_GtoI(st->_imu->quat()).transpose();
    out.T_w_b.translation() = st->_imu->pos();
    traj_.push_back({t, out.T_w_b});
    return out;
  }

  void shutdown(const std::string& out_dir) override {
    if (out_dir.empty()) return;
    const std::string path = out_dir + "/f_traj.txt";
    std::FILE* f = std::fopen(path.c_str(), "w");
    if (!f) {
      std::cerr << "openvins_engine: cannot write " << path << "\n";
      return;
    }
    for (const auto& [t, T] : traj_) {
      const Eigen::Quaterniond q(T.linear());
      std::fprintf(f, "%.6f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n", t * 1e9, T.translation().x(),
                   T.translation().y(), T.translation().z(), q.x(), q.y(), q.z(), q.w());
    }
    if (std::ferror(f) | std::fclose(f)) std::cerr << "openvins_engine: writing " << path << " failed\n";
    // per initialised frame at the state's time (healthy 0: reported LOST):
    // what OpenVINS itself knows about its health (step-21)
    const std::string hp = out_dir + "/openvins_health.csv";
    std::FILE* h = std::fopen(hp.c_str(), "w");
    if (!h) {
      std::cerr << "openvins_engine: cannot write " << hp << "\n";
      return;
    }
    std::fprintf(h, "t_ns,msckf_features,slam_features,pos_std_m,vx,vy,vz,healthy\n");
    for (const auto& r : health_) {
      std::fprintf(h, "%.0f,%zu,%zu,%.6f,%.6f,%.6f,%.6f,%d\n", r.t * 1e9, r.msckf, r.slam, r.pos_std, r.v.x(),
                   r.v.y(), r.v.z(), r.healthy ? 1 : 0);
    }
    if (std::ferror(h) | std::fclose(h)) std::cerr << "openvins_engine: writing " << hp << " failed\n";
  }

 private:
  std::shared_ptr<ov_msckf::VioManager> sys_;
  std::vector<std::pair<double, Eigen::Isometry3d>> traj_;
  struct Health {
    double t;
    size_t msckf, slam;
    double pos_std;
    Eigen::Vector3d v;
    bool healthy;
  };
  FeatureHealth health_check_{12, 1.0};
  std::deque<std::pair<double, Eigen::Vector3d>> acc_;   // the accelerometer over the last 1 s
  // its sample std over the last 1 s, sqrt(sum |a_i - mean|^2 / (n - 1)), as
  // OpenVINS's static initialiser measures a jerk, under 0.3 m/s^2
  bool at_rest() const {
    if (acc_.size() < 2) return false;
    Eigen::Vector3d m = Eigen::Vector3d::Zero();
    for (const auto& a : acc_) m += a.second;
    m /= double(acc_.size());
    double v = 0;
    for (const auto& a : acc_) v += (a.second - m).squaredNorm();
    return std::sqrt(v / double(acc_.size() - 1)) < 0.3;
  }
  std::vector<Health> health_;
};

// the build's path; if the repo moved, the same file from the executable's
// place (<repo>/build/ros2/learn_slam_orbslam3/openvins_node)
std::string default_config() {
  const std::string built = LEARN_SLAM_OPENVINS_CONFIG;
  if (std::filesystem::is_regular_file(built)) return built;
  std::error_code ec;
  const auto exe = std::filesystem::read_symlink("/proc/self/exe", ec);
  if (ec) return built;
  const auto here = exe.parent_path().parent_path().parent_path().parent_path() / "sim" / "openvins" /
                    "x500_stereo" / "estimator_config.yaml";
  return std::filesystem::is_regular_file(here) ? here.string() : built;
}

}  // namespace

std::unique_ptr<Engine> make_engine(Mode mode, const std::string& /*vocabulary*/,
                                    const std::string& /*settings*/, bool /*viewer*/,
                                    const std::string& engine_config) {
  if (mode != Mode::kStereoInertial) {
    throw std::invalid_argument("the OpenVINS engine runs only mode stereo_inertial (a VIO), got " +
                                std::string(mode == Mode::kStereo ? "stereo" : mode == Mode::kMono ? "mono" : "mono_inertial"));
  }
  return std::make_unique<OpenVinsEngine>(engine_config.empty() ? default_config() : engine_config);
}

}  // namespace learn_slam
