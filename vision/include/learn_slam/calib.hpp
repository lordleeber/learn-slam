// calib.hpp — step-9: checkerboard calibration with OpenCV, errors measured by hand.
#pragma once
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <vector>

#include "learn_slam/camera.hpp"
#include "learn_slam/euroc.hpp"

namespace learn_slam::vision {

using Corners = std::vector<Vec2>;

// The board's corners in its own frame (z = 0), in the order OpenCV's
// findChessboardCorners returns them for patternSize (cols, rows): cols fastest.
std::vector<Vec3> board_points(const Checkerboard& b);

// Finds the rows x cols internal corners with sub-pixel refinement; false when
// the board is not (completely) visible.
bool detect_board(const cv::Mat& gray, const Checkerboard& b, Corners* corners);

struct Calibration {
  Camera camera;
  double rms_opencv = 0;                    // what cv::calibrateCamera returns
  std::vector<Eigen::Isometry3d> T_CB;      // board pose per frame (board -> camera)
};
// Pinhole + radial-tangential (k1, k2, p1, p2; k3 fixed at 0), the model EuRoC uses.
Calibration calibrate(const std::vector<Corners>& frames, const Checkerboard& b, int width, int height);

// Board pose for one frame with the intrinsics fixed (for frames left out of the fit).
Eigen::Isometry3d board_pose(const Camera& c, const Checkerboard& b, const Corners& corners);

// |project(T_CB * X) - corner| for every corner of every frame, in pixels,
// computed with this file's own camera model (not OpenCV's).
std::vector<double> reprojection_errors(const Camera& c, const Checkerboard& b, const std::vector<Corners>& frames,
                                        const std::vector<Eigen::Isometry3d>& T_CB);

}  // namespace learn_slam::vision
