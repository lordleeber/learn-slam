// vo.hpp — a stereo visual odometry front end (ROADMAP step-11).
//
// Pipeline, per stereo frame (images already rectified with the StereoRig):
//   1. tracking: the current keyframe's landmarks are found in the new left
//      image, by ORB descriptor matching or by KLT optical flow from the
//      previous left image (Frontend);
//   2. PnP with RANSAC on (landmark in the world, pixel in the new image),
//      then Levenberg-Marquardt on the inliers: the camera pose T_w_c;
//   3. a new keyframe when too few landmarks are still tracked: stereo
//      points of the current frame (left-right matching along the rows of
//      the rectified pair, depth Z = f b / disparity) become the landmarks.
// The world frame is the rectified left camera of the first frame.
// "Lost" = PnP finds fewer than Options::min_inliers inliers: the pose is
// then predicted with constant velocity and a new keyframe is made there.
#pragma once

#include <Eigen/Geometry>
#include <cstdint>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

#include "learn_slam/camera.hpp"

namespace learn_slam::vo {

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;

// A rectified stereo pair (OpenCV's stereoRectify, CALIB_ZERO_DISPARITY, alpha 0).
struct StereoRig {
  double f = 1, cx = 0, cy = 0, baseline = 0;  // rectified pinhole, both cameras; baseline in m
  int width = 0, height = 0;
  Mat3 R_r0_c0 = Mat3::Identity();  // rectified left from raw left (R1)
  cv::Mat map0x, map0y, map1x, map1y;  // empty for an already rectified rig
};
// T_c1_c0: cam0 to cam1 (x_c1 = R x_c0 + t).
StereoRig make_rig(const vision::Camera& c0, const vision::Camera& c1, const Eigen::Isometry3d& T_c1_c0, int width,
                   int height);
// a rig whose images are rectified already (synthetic data, tests)
StereoRig rectified_rig(double f, double cx, double cy, double baseline, int width, int height);
void rectify(const StereoRig& rig, const cv::Mat& left, const cv::Mat& right, cv::Mat* left_r, cv::Mat* right_r);

enum class Frontend { Orb, Klt };
const char* frontend_name(Frontend f);
bool parse_frontend(const std::string& s, Frontend* f);

struct Options {
  int orb_features = 1500;         // ORB: features per image
  int klt_corners = 600;           // KLT: corners in the left image
  int min_inliers = 20;            // fewer PnP inliers: lost
  int keyframe_min_inliers = 120;  // fewer: a new keyframe after this frame
  double ransac_px = 2.0;          // PnP RANSAC threshold (rectified pixels)
  double min_disparity = 2.0;      // px: depth up to f b / 2 (about 24 m on EuRoC)
  unsigned seed = 0;               // shuffles the PnP correspondences: run-to-run variation
};

struct StereoPoint {
  cv::Point2f left;  // rectified left pixel
  float disparity = 0;
  Vec3 X = Vec3::Zero();  // rectified left camera frame
  int feature = -1;       // ORB: index of the left keypoint; KLT: -1
};
struct StereoFeatures {
  std::vector<StereoPoint> points;
  cv::Mat descriptors;  // ORB: one row per point; empty for KLT
};
StereoFeatures stereo_points(Frontend f, const cv::Mat& left, const cv::Mat& right, const StereoRig& rig, const Options& o);

struct FrameResult {
  std::int64_t t = 0;
  Eigen::Isometry3d T_w_c = Eigen::Isometry3d::Identity();  // rectified left camera in the world
  int tracked = 0, inliers = 0, landmarks = 0;
  bool keyframe = false, lost = false;
};

class Tracker {
 public:
  Tracker(Frontend f, const StereoRig& rig, const Options& o = Options());
  // rectified left and right images (8-bit grey)
  FrameResult process(std::int64_t t, const cv::Mat& left, const cv::Mat& right);
  int keyframes() const { return keyframes_; }

 private:
  struct Landmark {
    Vec3 Xw;
    cv::Point2f px;  // KLT: where it was in the previous left image
  };
  void make_keyframe(const cv::Mat& left, const cv::Mat& right, const Eigen::Isometry3d& T_w_c);

  Frontend frontend_;
  StereoRig rig_;
  Options opt_;
  std::vector<Landmark> landmarks_;
  cv::Mat descriptors_;  // ORB: of the landmarks
  cv::Mat prev_left_;
  Eigen::Isometry3d prev_ = Eigen::Isometry3d::Identity(), prev2_ = Eigen::Isometry3d::Identity();
  int frames_ = 0, keyframes_ = 0;
};

// angle of R^T R_true, degrees
// Frame-to-keyframe ORB association: from knn (k = 2) matches of landmark
// descriptors (query) to new keypoints (train), keep those under max_dist
// that pass the ratio test, at most one landmark per keypoint (the closest).
// Returns (query, train) pairs sorted by query. (Exposed for its test.)
std::vector<std::pair<int, int>> unique_matches(const std::vector<std::vector<cv::DMatch>>& knn, int n_train,
                                                float max_dist, float ratio);

double rotation_error_deg(const Mat3& R, const Mat3& R_true);

}  // namespace learn_slam::vo
