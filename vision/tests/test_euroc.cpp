// Spec for euroc (step-9): the ASL files, on small files written here, and on
// the real MH_01 sensor.yaml when it is there. Written first.
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <unistd.h>

#include "learn_slam/euroc.hpp"

using namespace learn_slam::vision;

namespace {
std::string write(const std::string& name, const std::string& text) {
  const auto p = std::filesystem::temp_directory_path() / ("learn_slam_euroc_" + std::to_string(::getpid()) + "_" + name);
  std::ofstream(p) << text;
  return p.string();
}
const char* kSensor = R"(# General sensor definitions.
sensor_type: camera
comment: VI-Sensor cam0 (MT9M034)
T_BS:
  cols: 4
  rows: 4
  data: [0.0148655429818, -0.999880929698, 0.00414029679422, -0.0216401454975,
         0.999557249008, 0.0149672133247, 0.025715529948, -0.064676986768,
        -0.0257744366974, 0.00375618835797, 0.999660727178, 0.00981073058949,
         0.0, 0.0, 0.0, 1.0]
rate_hz: 20
resolution: [752, 480]
camera_model: pinhole
intrinsics: [458.654, 457.296, 367.215, 248.375] #fu, fv, cu, cv
distortion_model: radial-tangential
distortion_coefficients: [-0.28340811, 0.07395907, 0.00019359, 1.76187114e-05]
)";
}  // namespace

TEST(Euroc, ImageList) {
  const auto l = read_image_list(write("cam.csv", "#timestamp [ns],filename\n1403636579763555584,1403636579763555584.png\n"
                                                  "1403636579813555456,1403636579813555456.png\n"));
  ASSERT_EQ(l.size(), 2u);
  EXPECT_EQ(l[1].t, 1403636579813555456LL);
  EXPECT_EQ(l[1].file, "1403636579813555456.png");
  EXPECT_THROW(read_image_list(write("bad.csv", "#h\n12x,1.png\n")), std::runtime_error);
  EXPECT_THROW(read_image_list("/nonexistent.csv"), std::runtime_error);
}

TEST(Euroc, CameraYaml) {
  const Sensor s = read_camera_yaml(write("sensor.yaml", kSensor));
  EXPECT_DOUBLE_EQ(s.camera.fx, 458.654);
  EXPECT_DOUBLE_EQ(s.camera.cy, 248.375);
  EXPECT_DOUBLE_EQ(s.camera.k1, -0.28340811);
  EXPECT_DOUBLE_EQ(s.camera.p2, 1.76187114e-05);
  EXPECT_EQ(s.width, 752);
  EXPECT_EQ(s.height, 480);
  EXPECT_DOUBLE_EQ(s.T_BS.matrix()(0, 1), -0.999880929698);
  EXPECT_DOUBLE_EQ(s.T_BS.matrix()(2, 3), 0.00981073058949);
  EXPECT_NEAR(s.T_BS.linear().determinant(), 1.0, 1e-6);
  EXPECT_THROW(read_camera_yaml(write("nointr.yaml", "sensor_type: camera\n")), std::runtime_error);
}

TEST(Euroc, GroundTruthInterpolation) {
  // two poses 1 s apart: x from 0 to 2 m, a 90 deg turn about z
  const auto gt = read_groundtruth(write("gt.csv", "#timestamp, p, q\n"
                                                   "1000000000,0,0,0,1,0,0,0,0,0,0,0,0,0,0,0,0\n"
                                                   "2000000000,2,0,0,0.70710678118654752,0,0,0.70710678118654752,0,0,0,0,0,0,0,0,0\n"));
  ASSERT_EQ(gt.size(), 2u);
  const Eigen::Isometry3d T = interpolate(gt, 1500000000);
  EXPECT_NEAR(T.translation().x(), 1.0, 1e-12);
  EXPECT_NEAR(Eigen::AngleAxisd(T.linear()).angle(), M_PI / 4, 1e-9);
  EXPECT_NEAR(Eigen::AngleAxisd(T.linear()).axis().z(), 1.0, 1e-9);
  EXPECT_NEAR(interpolate(gt, 1000000000).translation().x(), 0.0, 1e-15);
  EXPECT_THROW(interpolate(gt, 999999999), std::out_of_range);
  EXPECT_THROW(interpolate(gt, 2000000001), std::out_of_range);
}

TEST(Euroc, CheckerboardYaml) {
  const Checkerboard b = read_checkerboard_yaml(write("board.yaml",
      "target_type: 'checkerboard' #gridtype\ntargetCols: 6               #number of internal chessboard corners\n"
      "targetRows: 7               #number of internal chessboard corners\nrowSpacingMeters: 0.06      #size\n"
      "colSpacingMeters: 0.06      #size\n"));
  EXPECT_EQ(b.rows, 7);
  EXPECT_EQ(b.cols, 6);
  EXPECT_DOUBLE_EQ(b.row_spacing, 0.06);
  EXPECT_THROW(read_checkerboard_yaml(write("april.yaml", "target_type: 'aprilgrid'\ntagCols: 6\n")), std::runtime_error);
}
