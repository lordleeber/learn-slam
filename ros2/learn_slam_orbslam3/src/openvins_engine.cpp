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
// at build time); ORB-SLAM3's vocabulary and settings are not used.
// Per frame, as OpenVINS's own ROS 1 wrapper and step-15's openvins_euroc:
// the frame's IMU window first (feed_measurement_imu), then the stereo pair
// (feed_measurement_camera). The node's IMU window (imu_window.hpp) holds the
// samples up to the frame's stamp; Gazebo stamps the 200 Hz IMU and the
// 20 Hz cameras on the same simulation steps, so the last one is AT the
// frame (OpenVINS would wait for one after it; the difference is the
// interpolation of one 5 ms step, see vio_euroc.hpp frame_ready).
// Output: tracking state OK once OpenVINS is initialised (its static
// initialiser waits for the take-off's jerk), NOT_INITIALIZED before;
// T_w_b = the IMU in OpenVINS's global frame (gravity aligned, z up, yaw
// where it initialised): R_ItoG = R_GtoI^T of its JPL quaternion (step-15,
// vio_euroc.hpp imu_in_world), p_IinG. OpenVINS never moves that frame (no
// loop closure, no map), so map_changed is always false. shutdown writes
// out_dir/f_traj.txt in ORB-SLAM3's EuRoC format (stamp in ns, then
// tx ty tz qx qy qz qw) with every pose it gave, so tools/eval_sim_slam.py
// reads it as it reads ORB-SLAM3's; kf_traj.txt is not written (no keyframes).
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <vector>

#include "core/VioManager.h"
#include "core/VioManagerOptions.h"
#include "learn_slam_orbslam3/engine.hpp"
#include "state/State.h"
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
    out.state = kOk;
    out.T_w_b.linear() = R_GtoI(st->_imu->quat()).transpose();
    out.T_w_b.translation() = st->_imu->pos();
    traj_.push_back({t, out.T_w_b});
    return out;
  }

  void shutdown(const std::string& out_dir) override {
    if (out_dir.empty()) return;
    std::FILE* f = std::fopen((out_dir + "/f_traj.txt").c_str(), "w");
    if (!f) return;
    for (const auto& [t, T] : traj_) {
      const Eigen::Quaterniond q(T.linear());
      std::fprintf(f, "%.6f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n", t * 1e9, T.translation().x(),
                   T.translation().y(), T.translation().z(), q.x(), q.y(), q.z(), q.w());
    }
    std::fclose(f);
  }

 private:
  std::shared_ptr<ov_msckf::VioManager> sys_;
  std::vector<std::pair<double, Eigen::Isometry3d>> traj_;
};

}  // namespace

std::unique_ptr<Engine> make_engine(Mode mode, const std::string& /*vocabulary*/,
                                    const std::string& /*settings*/, bool /*viewer*/,
                                    const std::string& engine_config) {
  if (mode != Mode::kStereoInertial) {
    throw std::invalid_argument("the OpenVINS engine runs only mode stereo_inertial (a VIO), got " +
                                std::string(mode == Mode::kStereo ? "stereo" : mode == Mode::kMono ? "mono" : "mono_inertial"));
  }
  return std::make_unique<OpenVinsEngine>(engine_config.empty() ? LEARN_SLAM_OPENVINS_CONFIG : engine_config);
}

}  // namespace learn_slam
