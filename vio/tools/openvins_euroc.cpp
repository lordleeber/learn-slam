// openvins_euroc — step-15: run OpenVINS (ov_msckf, no ROS) on one EuRoC
// sequence from disk, the way its ros1_serial_msckf replays a bag: IMU rows in
// order, and a stereo frame once an IMU row later than it (in the IMU clock)
// has been fed. Single-threaded subscribers, so a run does not depend on
// thread timing beyond OpenVINS's own internal parallelism.
//
// Writes into --out-dir: traj.tum (the IMU in the world, one line per frame
// once OpenVINS is initialised, stamped with its own state time, which is in
// the IMU clock like the EuRoC ground truth) and openvins.json, also printed
// as the last line on stdout, after OpenVINS's own output (frames, when it
// initialised, per-frame time, and the camera-IMU calibration it ended with;
// with --true-config also how far that is from the calibration in that file).
// The GPLv3 of OpenVINS applies to this binary.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>

#include <opencv2/imgcodecs.hpp>

#include "common.hpp"
#include "core/VioManager.h"
#include "core/VioManagerOptions.h"
#include "learn_slam/vio_euroc.hpp"
#include "state/State.h"
#include "types/IMU.h"
#include "types/PoseJPL.h"
#include "types/Vec.h"
#include "utils/opencv_yaml_parse.h"
#include "utils/print.h"
#include "utils/quat_ops.h"

using namespace learn_slam;
namespace fs = std::filesystem;

namespace {
const char* kUsage =
    "openvins_euroc --config estimator_config.yaml --seq DIR --out-dir DIR [--true-config estimator_config.yaml] "
    "[--max-seconds S] [--verbosity ALL|DEBUG|INFO|WARNING|ERROR|SILENT]";

ov_msckf::VioManagerOptions load(const std::string& path, const std::string& verbosity) {
  auto parser = std::make_shared<ov_core::YamlParser>(path);
  ov_core::Printer::setPrintLevel(verbosity);
  ov_msckf::VioManagerOptions p;
  p.print_and_load(parser);
  if (!parser->successful()) {
    std::cerr << "openvins_euroc: OpenVINS could not parse every parameter in " << path << "\n";
    std::exit(1);
  }
  return p;
}
double angle_deg(const Eigen::Vector4d& q1, const Eigen::Vector4d& q2) {  // JPL quaternions
  const Eigen::Matrix3d d = ov_core::quat_2_Rot(q1) * ov_core::quat_2_Rot(q2).transpose();
  return Eigen::AngleAxisd(d).angle() * 180 / M_PI;
}
}  // namespace

int main(int argc, char** argv) {
  std::string config, seq, out, true_config, verbosity = "WARNING";
  long max_seconds = 0;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (i + 1 >= argc) tool::usage("openvins_euroc", "missing value for " + a, kUsage);
    const std::string v = argv[++i];
    if (a == "--config") config = v;
    else if (a == "--seq") seq = v;
    else if (a == "--out-dir") out = v;
    else if (a == "--true-config") true_config = v;
    else if (a == "--max-seconds") max_seconds = tool::parse_int("openvins_euroc", kUsage, v, 1, 100000);
    else if (a == "--verbosity") {
      if (v != "ALL" && v != "DEBUG" && v != "INFO" && v != "WARNING" && v != "ERROR" && v != "SILENT")
        tool::usage("openvins_euroc", "unknown verbosity " + v, kUsage);
      verbosity = v;
    } else tool::usage("openvins_euroc", "unknown option " + a, kUsage);
  }
  if (config.empty() || seq.empty() || out.empty())
    tool::usage("openvins_euroc", "--config, --seq and --out-dir are required", kUsage);
  if (!fs::is_regular_file(config)) {
    std::cerr << "openvins_euroc: no such config " << config << "\n";
    return 1;
  }
  if (!true_config.empty() && !fs::is_regular_file(true_config)) {
    std::cerr << "openvins_euroc: no such config " << true_config << "\n";
    return 1;
  }
  vio::EurocSequence data;
  try {
    data = vio::read_euroc(seq + "/mav0");
  } catch (const std::exception& e) {
    std::cerr << "openvins_euroc: " << e.what() << "\n";
    return 1;
  }
  fs::create_directories(out);
  const auto t_start = std::chrono::steady_clock::now();

  ov_msckf::VioManagerOptions params = load(config, verbosity);
  // the true config is parsed now, not after the run: a bad one must not
  // cost a whole sequence (review)
  std::optional<ov_msckf::VioManagerOptions> truth;
  if (!true_config.empty()) truth = load(true_config, "SILENT");
  ov_core::Printer::setPrintLevel(verbosity);
  if (params.state_options.num_cameras != 2) {
    std::cerr << "openvins_euroc: the config must be stereo (max_cameras: 2), got " << params.state_options.num_cameras << "\n";
    return 1;
  }
  params.use_multi_threading_subs = false;
  params.use_multi_threading_pubs = false;
  const Eigen::VectorXd ext0_cfg = params.camera_extrinsics.at(0), ext1_cfg = params.camera_extrinsics.at(1);
  const double dt_cfg = params.calib_camimu_dt;
  auto sys = std::make_shared<ov_msckf::VioManager>(params);

  std::ofstream traj(out + "/traj.tum");
  traj << std::fixed;
  traj.precision(9);
  std::vector<double> ms_all, ms_init;
  int fed = 0, written = 0, unreadable = 0;
  double t_first_pose = -1, dt_at_first_pose = 0;
  const double t0 = data.frames.front().t_ns * 1e-9;
  size_t j = 0;
  for (const vio::ImuSample& m : data.imu) {
    if (max_seconds > 0 && m.t_ns * 1e-9 > t0 + static_cast<double>(max_seconds)) break;
    ov_core::ImuData imu;
    imu.timestamp = m.t_ns * 1e-9;
    imu.wm = m.w, imu.am = m.a;
    sys->feed_measurement_imu(imu);
    while (j < data.frames.size() &&
           vio::frame_ready(data.frames[j].t_ns, m.t_ns, sys->get_state()->_calib_dt_CAMtoIMU->value()(0))) {
      const vio::StereoFrame& f = data.frames[j++];
      const cv::Mat l = cv::imread(f.left, cv::IMREAD_GRAYSCALE), r = cv::imread(f.right, cv::IMREAD_GRAYSCALE);
      if (l.empty() || r.empty()) {
        ++unreadable;
        continue;
      }
      ov_core::CameraData c;
      c.timestamp = f.t_ns * 1e-9;
      c.sensor_ids = {0, 1};
      c.images = {l, r};
      c.masks = {cv::Mat::zeros(l.rows, l.cols, CV_8UC1), cv::Mat::zeros(r.rows, r.cols, CV_8UC1)};
      const auto a = std::chrono::steady_clock::now();
      sys->feed_measurement_camera(c);
      const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - a).count();
      ++fed;
      ms_all.push_back(ms);
      if (!sys->initialized()) continue;
      ms_init.push_back(ms);
      const auto st = sys->get_state();
      const Eigen::Quaterniond q = vio::imu_in_world(st->_imu->quat());
      const Eigen::Vector3d p = st->_imu->pos();
      if (t_first_pose < 0) t_first_pose = st->_timestamp, dt_at_first_pose = st->_calib_dt_CAMtoIMU->value()(0);
      traj << st->_timestamp << " " << p.x() << " " << p.y() << " " << p.z() << " " << q.x() << " " << q.y() << " " << q.z()
           << " " << q.w() << "\n";
      ++written;
    }
  }
  traj.close();
  const auto st = sys->get_state();
  const Eigen::VectorXd ext0 = st->_calib_IMUtoCAM.at(0)->value(), ext1 = st->_calib_IMUtoCAM.at(1)->value();
  const double dt_end = st->_calib_dt_CAMtoIMU->value()(0);

  std::ostringstream js;
  js << "{\"tool\": \"openvins_euroc\", \"config\": " << json::str(config) << ", \"seq\": " << json::str(seq)
     << ", \"frames\": " << data.frames.size() << ", \"unpaired\": " << data.unpaired << ", \"unreadable\": " << unreadable
     << ", \"fed\": " << fed << ", \"poses\": " << written << ", \"initialized\": " << (written > 0 ? "true" : "false")
     << ", \"init_after_s\": " << json::num(t_first_pose < 0 ? NAN : t_first_pose - t0 - dt_at_first_pose)
     << ", \"ms_per_frame\": " << tool::stats_json(tool::stats(ms_all))
     << ", \"ms_per_frame_initialized\": " << tool::stats_json(tool::stats(ms_init))
     << ", \"calib\": {\"dt_config_s\": " << json::num(dt_cfg) << ", \"dt_end_s\": " << json::num(dt_end)
     << ", \"cam0_rot_moved_deg\": " << json::num(angle_deg(ext0.head<4>(), ext0_cfg.head<4>()))
     << ", \"cam1_rot_moved_deg\": " << json::num(angle_deg(ext1.head<4>(), ext1_cfg.head<4>()))
     << ", \"cam0_pos_moved_m\": " << json::num((ext0.tail<3>() - ext0_cfg.tail<3>()).norm()) << "}";
  if (truth) {
    const ov_msckf::VioManagerOptions& t = *truth;
    const Eigen::VectorXd e0 = t.camera_extrinsics.at(0), e1 = t.camera_extrinsics.at(1);
    js << ", \"vs_true\": {\"dt_config_err_s\": " << json::num(dt_cfg - t.calib_camimu_dt)
       << ", \"dt_end_err_s\": " << json::num(dt_end - t.calib_camimu_dt)
       << ", \"cam0_rot_config_err_deg\": " << json::num(angle_deg(ext0_cfg.head<4>(), e0.head<4>()))
       << ", \"cam0_rot_end_err_deg\": " << json::num(angle_deg(ext0.head<4>(), e0.head<4>()))
       << ", \"cam1_rot_config_err_deg\": " << json::num(angle_deg(ext1_cfg.head<4>(), e1.head<4>()))
       << ", \"cam1_rot_end_err_deg\": " << json::num(angle_deg(ext1.head<4>(), e1.head<4>())) << "}";
  }
  js << ", \"total_s\": "
     << json::num(std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count()) << ", \"out_dir\": "
     << json::str(out) << "}\n";
  std::ofstream(out + "/openvins.json") << js.str();
  std::cout << js.str();
  return written > 0 ? 0 : 3;  // 3: ran but never initialised
}
