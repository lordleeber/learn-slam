// engine.hpp — what the ROS 2 node needs from a SLAM system.
//
// Three implementations:
//   orbslam3_engine.cpp  ORB-SLAM3 v1.0 (the real one, links libORB_SLAM3)
//   openvins_engine.cpp  OpenVINS (step-15's ov_msckf; step-20): stereo
//                        inertial only, its own config (engine_config);
//                        never LOST: once initialised every frame it
//                        propagated to is OK, also when it diverges
//   fake_engine.cpp      a scripted stand-in for the tests (no ORB-SLAM3):
//                        it logs every call and returns known poses
//
// Frames and directions (ROADMAP G6), from ORB-SLAM3 v1.0's sources:
//   System::TrackMonocular / TrackStereo return T_c_w: it maps a point from
//   the ORB-SLAM3 world frame into the CAMERA frame (System.h, Tracking.cc:
//   mCurrentFrame.GetPose() is mTcw). The camera is cam0 for mono and the
//   RECTIFIED left camera r1 for a rectified stereo pair (Settings.cc).
//   With IMU, System::GetCurrentFrameImuPose (patches/orbslam3/0004) gives
//   T_w_b = T_w_c * T_c_b of the IMU body, with ORB-SLAM3's own T_c_b.
//   The world frame: for visual-only modes the first keyframe's camera; for
//   the inertial modes it is re-defined (gravity-aligned) when the IMU is
//   initialised, so poses published before and after that are in different
//   frames (that is ORB-SLAM3's behaviour, recorded, not hidden here).
// Copyright: MIT (learn-slam).
#pragma once

#include <Eigen/Geometry>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "learn_slam_orbslam3/imu_window.hpp"

namespace learn_slam {

enum class Mode { kMono, kStereo, kMonoInertial, kStereoInertial };

inline bool is_stereo(Mode m) { return m == Mode::kStereo || m == Mode::kStereoInertial; }
inline bool is_inertial(Mode m) { return m == Mode::kMonoInertial || m == Mode::kStereoInertial; }

// ORB-SLAM3 Tracking::eTrackingState values (Tracking.h)
enum TrackingState {
  kSystemNotReady = -1, kNoImagesYet = 0, kNotInitialized = 1, kOk = 2,
  kRecentlyLost = 3, kLost = 4, kOkKlt = 5,
};

struct TrackOutput {
  int state = kSystemNotReady;
  Eigen::Isometry3d T_c_w = Eigen::Isometry3d::Identity();  // camera <- world
  Eigen::Isometry3d T_w_b = Eigen::Isometry3d::Identity();  // world <- IMU body (inertial)
  // True when the world frame changed since the previous frame (first frame:
  // false). ORB-SLAM3 moves it when it starts a new map (map id) or resets
  // the active map and initialises it again (its first keyframe), at a loop
  // correction and the end of a global BA (Map::InformNewBigChange), and at
  // IMU initialisation, its refinements, the monocular scale refinement and an
  // inertial map merge (Map::ApplyScaledRotation), and when the full
  // inertial BA ends LocalMapping::InitializeIMU (both counted by
  // patches/orbslam3/0005). Poses before and after are in different world
  // frames; the node records the frame (stats), it does not change what it
  // publishes. (Not System::MapChanged(): it misses the IMU initialisation;
  // not Map::GetMapChangeIndex(): every local BA bumps it. See 0005.)
  bool map_changed = false;
};

class Engine {
 public:
  virtual ~Engine() = default;
  // left, right (stereo only, else empty), t [s], IMU window (inertial only)
  virtual TrackOutput track(const cv::Mat& left, const cv::Mat& right, double t,
                            const std::vector<ImuSample>& imu) = 0;
  // stop threads; write f_<name>.txt / kf_<name>.txt into out_dir (may be "")
  virtual void shutdown(const std::string& out_dir) = 0;
};

// engine_config: the engine's own configuration file, for an engine that
// does not take ORB-SLAM3's vocabulary and settings (OpenVINS); "" = its
// default. ORB-SLAM3 and the fake ignore it.
std::unique_ptr<Engine> make_engine(Mode mode, const std::string& vocabulary,
                                    const std::string& settings, bool viewer,
                                    const std::string& engine_config);

}  // namespace learn_slam
