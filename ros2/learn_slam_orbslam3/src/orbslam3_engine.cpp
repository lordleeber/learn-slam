// orbslam3_engine.cpp — learn_slam::Engine on top of ORB-SLAM3 v1.0.
// Links the ORB-SLAM3 that scripts/setup_third_party.sh builds (the same
// library and patches the step-2 baseline used); GPLv3 applies to the
// linked binary (ROADMAP D1). This source file: MIT (learn-slam).
#include <System.h>

#include <stdexcept>

#include "learn_slam_orbslam3/engine.hpp"

namespace learn_slam {
namespace {

Eigen::Isometry3d to_iso(const Sophus::SE3f& T) {
  Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
  out.linear() = T.rotationMatrix().cast<double>();
  out.translation() = T.translation().cast<double>();
  return out;
}

class OrbSlam3Engine : public Engine {
 public:
  OrbSlam3Engine(Mode mode, const std::string& voc, const std::string& settings, bool viewer)
      : mode_(mode),
        slam_(voc, settings, sensor_of(mode), viewer) {}

  TrackOutput track(const cv::Mat& left, const cv::Mat& right, double t,
                    const std::vector<ImuSample>& imu) override {
    std::vector<ORB_SLAM3::IMU::Point> meas;
    meas.reserve(imu.size());
    for (const auto& s : imu) {  // IMU::Point(acc, gyro, t), as the examples
      meas.emplace_back(s.ax, s.ay, s.az, s.gx, s.gy, s.gz, s.t);
    }
    Sophus::SE3f Tcw = is_stereo(mode_) ? slam_.TrackStereo(left, right, t, meas)
                                        : slam_.TrackMonocular(left, t, meas);
    TrackOutput out;
    out.state = slam_.GetTrackingState();
    out.T_c_w = to_iso(Tcw);
    if (is_inertial(mode_)) out.T_w_b = to_iso(slam_.GetCurrentFrameImuPose());
    unsigned long map_id = 0, init_kf = 0;
    int big = 0, rot = 0;
    slam_.GetCurrentMapChange(map_id, init_kf, big, rot);   // patch 0005
    out.map_changed = have_map_ &&
        (map_id != map_id_ || init_kf != init_kf_ || big != big_ || rot != rot_);
    have_map_ = true;
    map_id_ = map_id;
    init_kf_ = init_kf;
    big_ = big;
    rot_ = rot;
    return out;
  }

  void shutdown(const std::string& out_dir) override {
    slam_.Shutdown();
    if (!out_dir.empty()) {  // same calls and names as the EuRoC examples
      slam_.SaveTrajectoryEuRoC(out_dir + "/f_traj.txt");
      slam_.SaveKeyFrameTrajectoryEuRoC(out_dir + "/kf_traj.txt");
    }
  }

 private:
  static ORB_SLAM3::System::eSensor sensor_of(Mode m) {
    switch (m) {
      case Mode::kMono: return ORB_SLAM3::System::MONOCULAR;
      case Mode::kStereo: return ORB_SLAM3::System::STEREO;
      case Mode::kMonoInertial: return ORB_SLAM3::System::IMU_MONOCULAR;
      case Mode::kStereoInertial: return ORB_SLAM3::System::IMU_STEREO;
    }
    throw std::invalid_argument("mode");
  }
  Mode mode_;
  ORB_SLAM3::System slam_;
  // after the previous frame: map id, its first keyframe (changes when the
  // active map is reset), Map::InformNewBigChange count,
  // Map::ApplyScaledRotation count (patch 0005)
  bool have_map_ = false;
  unsigned long map_id_ = 0;
  unsigned long init_kf_ = 0;
  int big_ = 0;
  int rot_ = 0;
};

}  // namespace

std::unique_ptr<Engine> make_engine(Mode mode, const std::string& vocabulary,
                                    const std::string& settings, bool viewer,
                                    const std::string& /*engine_config*/) {
  return std::make_unique<OrbSlam3Engine>(mode, vocabulary, settings, viewer);
}

}  // namespace learn_slam
