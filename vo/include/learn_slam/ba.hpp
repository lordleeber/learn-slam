// ba.hpp — step-13: local bundle adjustment for the stereo VO (vo.hpp).
//
// A small window of frames (poses) and the landmarks they see (points),
// on the rectified stereo rig: a landmark is seen in the left image of
// some frames (u, v), and in the keyframe that triangulated it also in the
// right image (u_right on the same row). Minimises the sum of a robust
// (Huber) loss of the reprojection errors in pixels over every free pose
// and point, with Ceres (Levenberg-Marquardt, dense Schur). Frames marked
// fixed keep their pose: they fix the gauge (the world frame and, with no
// stereo observation, the scale).
#pragma once
#include <Eigen/Geometry>
#include <limits>
#include <vector>

namespace learn_slam::vo {

struct BaCamera {
  double f = 0, cx = 0, cy = 0, baseline = 0;  // rectified pinhole, baseline in metres
};

struct BaObservation {
  int frame = -1, point = -1;
  double u = 0, v = 0;                                          // left image, pixels
  double u_right = std::numeric_limits<double>::quiet_NaN();  // right image (same v); NaN: left only
};

struct BaProblem {
  std::vector<Eigen::Isometry3d> T_w_c;  // per frame: camera in the world
  std::vector<bool> fixed;               // per frame
  std::vector<Eigen::Vector3d> points;   // world
  std::vector<BaObservation> obs;
};

struct BaOptions {
  int max_iterations = 10;
  // sqrt(5.991): the 95% chi-square bound for 2 dof at 1 px, used for the 2-residual
  // (mono) observations; a stereo observation has 3 residuals and gets
  // huber_px * sqrt(7.815 / 5.991) (3 dof, 2.80 px); <= 0: plain least squares
  double huber_px = 2.4477;
};

struct BaSummary {
  int residuals = 0;                     // observations used (stereo ones count once)
  int iterations = 0;
  double initial_cost = 0, final_cost = 0;  // Ceres' cost: half the sum of the robust losses
  double initial_rms_px = 0, final_rms_px = 0;  // over all residual components, without the loss
  int outliers = 0;                      // observations above their threshold (huber_px, or its 3-dof value) after the solve
  double ms = 0;
  bool converged = false;
};

// Optimises p->T_w_c (the free ones) and p->points in place. Throws
// std::invalid_argument for an observation that names no frame or point,
// a size mismatch between T_w_c and fixed, or a camera without f.
BaSummary bundle_adjust(const BaCamera& cam, BaProblem* p, const BaOptions& o = BaOptions());

}  // namespace learn_slam::vo
