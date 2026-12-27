// euroc.hpp — step-9: the EuRoC ASL files this step reads.
//   mav0/cam0/data.csv            #timestamp [ns],filename
//   mav0/cam0/sensor.yaml         intrinsics, distortion, T_BS (camera in body)
//   mav0/state_groundtruth_estimate0/data.csv   t, p_RS_R (3), q_RS (w, x, y, z), ...
//   <target>.yaml                 Kalibr checkerboard: targetRows/Cols, spacing
// The ground truth is the body (IMU) frame in the world: T_WB. A camera's pose
// is T_WC = T_WB * T_BS.
#pragma once
#include <Eigen/Geometry>
#include <cstdint>
#include <string>
#include <vector>

#include "learn_slam/camera.hpp"

namespace learn_slam::vision {

struct Stamped {
  std::int64_t t = 0;  // ns
  std::string file;    // as listed, relative to data/
};
// Throws std::runtime_error naming the file and line on a bad row.
std::vector<Stamped> read_image_list(const std::string& csv);

struct Sensor {
  Camera camera;
  Eigen::Isometry3d T_BS = Eigen::Isometry3d::Identity();
  int width = 0, height = 0;
};
Sensor read_camera_yaml(const std::string& path);

struct GtPose {
  std::int64_t t = 0;
  Eigen::Vector3d p;
  Eigen::Quaterniond q;
};
std::vector<GtPose> read_groundtruth(const std::string& csv);  // sorted by t
// Linear in position, slerp in rotation; throws std::out_of_range outside the data.
Eigen::Isometry3d interpolate(const std::vector<GtPose>& gt, std::int64_t t);

struct Checkerboard {
  int rows = 0, cols = 0;  // internal corners
  double row_spacing = 0, col_spacing = 0;  // m
};
Checkerboard read_checkerboard_yaml(const std::string& path);

}  // namespace learn_slam::vision
