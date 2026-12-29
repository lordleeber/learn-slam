// vio_euroc.hpp — step-15: what learn-slam adds around OpenVINS to run it on
// EuRoC from disk, without ROS: reading a sequence, when a stereo frame may
// be given to the estimator, and turning its JPL quaternion into a pose.
#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <string>
#include <vector>

namespace learn_slam::vio {

struct ImuSample {
  std::int64_t t_ns;
  Eigen::Vector3d w;  // rad/s
  Eigen::Vector3d a;  // m/s^2
};

struct StereoFrame {
  std::int64_t t_ns;
  std::string left, right;  // image paths
};

struct EurocSequence {
  std::vector<ImuSample> imu;
  std::vector<StereoFrame> frames;
  int unpaired = 0;  // cam0 rows with no cam1 row of the same timestamp (dropped)
};

// Reads <mav0>/imu0/data.csv, cam0/data.csv, cam1/data.csv. A stereo frame is
// a cam0 and a cam1 row with the same timestamp. Throws std::runtime_error on
// a missing file or a malformed row, and when no frame or no IMU row is left.
EurocSequence read_euroc(const std::string& mav0);

// OpenVINS's own rule (ROS1Visualizer::callback_inertial): a camera message
// is processed once an IMU sample later than it, in the camera's clock, has
// arrived: t_frame < t_imu - dt, where t_imu = t_cam + dt.
bool frame_ready(std::int64_t t_frame_ns, std::int64_t t_imu_ns, double dt_cam_to_imu_s);

// OpenVINS keeps the IMU orientation as the JPL quaternion q_GtoI (x, y, z, w)
// with R_GtoI = ov_core::quat_2_Rot(q). The pose a trajectory file needs is
// the IMU in the world: R_ItoG = R_GtoI^T, as an Eigen (Hamilton) quaternion.
Eigen::Quaterniond imu_in_world(const Eigen::Vector4d& q_GtoI_jpl);

}  // namespace learn_slam::vio
