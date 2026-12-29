// GoogleTest for vio_euroc (step-15). The conversion is checked against
// OpenVINS's own quat_2_Rot, so the convention is theirs, not a guess.
#include "learn_slam/vio_euroc.hpp"

#include <gtest/gtest.h>
#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <random>

#include "utils/quat_ops.h"

namespace fs = std::filesystem;
using namespace learn_slam::vio;

namespace {
fs::path make_seq(const std::string& name, const std::string& imu, const std::string& cam0, const std::string& cam1) {
  const fs::path d = fs::path(::testing::TempDir()) / name / "mav0";
  fs::remove_all(d.parent_path());
  for (const char* s : {"imu0", "cam0", "cam1"}) fs::create_directories(d / s);
  std::ofstream(d / "imu0" / "data.csv") << imu;
  std::ofstream(d / "cam0" / "data.csv") << cam0;
  std::ofstream(d / "cam1" / "data.csv") << cam1;
  return d;
}
const char* kImuHead = "#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n";
const char* kCamHead = "#timestamp [ns],filename\n";
}  // namespace

TEST(ReadEuroc, PairsStereoByTimestampAndReadsImu) {
  const fs::path d = make_seq("pairs", std::string(kImuHead) + "100,0.1,0.2,0.3,1,2,9.8\n200,0,0,0,0,0,9.81\n",
                              std::string(kCamHead) + "150,150.png\n250,250.png\n350,350.png\n",
                              std::string(kCamHead) + "150,150.png\n350,350.png\n");
  const EurocSequence s = read_euroc(d.string());
  ASSERT_EQ(s.imu.size(), 2u);
  EXPECT_EQ(s.imu[0].t_ns, 100);
  EXPECT_DOUBLE_EQ(s.imu[0].w.y(), 0.2);
  EXPECT_DOUBLE_EQ(s.imu[0].a.z(), 9.8);
  ASSERT_EQ(s.frames.size(), 2u);  // 250 has no right image
  EXPECT_EQ(s.unpaired, 1);
  EXPECT_EQ(s.frames[1].t_ns, 350);
  EXPECT_EQ(s.frames[1].left, (d / "cam0" / "data" / "350.png").string());
  EXPECT_EQ(s.frames[1].right, (d / "cam1" / "data" / "350.png").string());
}

TEST(ReadEuroc, RefusesMissingFilesAndBadRows) {
  EXPECT_THROW(read_euroc("/nonexistent/mav0"), std::runtime_error);
  const fs::path bad = make_seq("bad", std::string(kImuHead) + "100,x,0,0,0,0,9.8\n", std::string(kCamHead) + "150,150.png\n",
                                std::string(kCamHead) + "150,150.png\n");
  EXPECT_THROW(read_euroc(bad.string()), std::runtime_error);
  const fs::path short_row = make_seq("short", std::string(kImuHead) + "100,0,0,0\n", std::string(kCamHead) + "150,150.png\n",
                                      std::string(kCamHead) + "150,150.png\n");
  EXPECT_THROW(read_euroc(short_row.string()), std::runtime_error);
  const fs::path none = make_seq("none", std::string(kImuHead) + "100,0,0,0,0,0,9.8\n", std::string(kCamHead) + "150,150.png\n",
                                 std::string(kCamHead) + "160,160.png\n");
  EXPECT_THROW(read_euroc(none.string()), std::runtime_error);  // no stereo pair left
}

TEST(FrameReady, NeedsAnImuSampleLaterThanTheFrameInTheImuClock) {
  // t_imu = t_cam + dt; dt = +0.02 s: a frame at 1.000 s needs IMU after 1.020 s
  EXPECT_FALSE(frame_ready(1'000'000'000, 1'010'000'000, 0.02));
  EXPECT_FALSE(frame_ready(1'000'000'000, 1'020'000'000, 0.02));
  EXPECT_TRUE(frame_ready(1'000'000'000, 1'025'000'000, 0.02));
  EXPECT_TRUE(frame_ready(1'000'000'000, 1'000'000'001, 0.0));
  EXPECT_FALSE(frame_ready(1'000'000'000, 1'000'000'000, 0.0));
  EXPECT_TRUE(frame_ready(1'000'000'000, 990'000'000, -0.02));
}

TEST(ImuInWorld, IsTheTransposeOfOpenVinsRotation) {
  std::mt19937 rng(7);
  std::normal_distribution<double> n;
  for (int k = 0; k < 100; ++k) {
    Eigen::Vector4d q(n(rng), n(rng), n(rng), n(rng));
    q.normalize();
    const Eigen::Matrix3d R_GtoI = ov_core::quat_2_Rot(q);
    const Eigen::Matrix3d R_ItoG = imu_in_world(q).toRotationMatrix();
    EXPECT_LT((R_ItoG - R_GtoI.transpose()).norm(), 1e-12) << k;
  }
  // a turn of the IMU by +90 deg about world z: its x axis ends up along world y
  const Eigen::Matrix3d Rz = Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector4d q = ov_core::rot_2_quat(Rz.transpose());  // R_GtoI = Rz^T
  EXPECT_LT((imu_in_world(q) * Eigen::Vector3d::UnitX() - Eigen::Vector3d::UnitY()).norm(), 1e-12);
}
