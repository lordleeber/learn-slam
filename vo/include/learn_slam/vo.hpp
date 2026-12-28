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
  // step-13: local bundle adjustment when a keyframe is made, over the frames
  // of the last ba_window keyframe spans (ba.hpp); 0: off (the PnP has
  // step-13's refine from the prediction either way, so BA off is not step-11)
  int ba_window = 0;
  int ba_iterations = 10;
  // at most this many poses in the problem (0: every frame of the window);
  // the window's keyframes and the current frame always go in, the rest of
  // the budget goes to frames between them, evenly spread
  int ba_max_frames = 0;
};

// step-13: which frames of a BA window go into the problem. is_keyframe[i]
// says whether frame i of the window is a keyframe (the last one is the
// current frame, about to become one); returns increasing indices: every
// keyframe, the last frame, and up to max_frames in all, the frames in
// between spread evenly; max_frames <= 0 keeps every frame.
std::vector<int> ba_frame_subset(const std::vector<bool>& is_keyframe, int max_frames);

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
  // step-13: the local BA run at this frame (only when a keyframe is made and ba_window > 0)
  bool ba = false;
  int ba_frames = 0, ba_points = 0, ba_iterations = 0, ba_outliers = 0;
  double ba_ms = 0, ba_rms_before_px = 0, ba_rms_after_px = 0;
  double ba_moved_m = 0;  // how far BA moved this frame's pose
  Eigen::Isometry3d T_w_c_pnp = Eigen::Isometry3d::Identity();  // this frame's pose from PnP, before BA
};

class Tracker {
 public:
  Tracker(Frontend f, const StereoRig& rig, const Options& o = Options());
  // rectified left and right images (8-bit grey)
  FrameResult process(std::int64_t t, const cv::Mat& left, const cv::Mat& right);
  int keyframes() const { return keyframes_; }

  // the constant-velocity guess for the next frame's pose (what a lost
  // frame is reported at, and where PnP is also refined from)
  Eigen::Isometry3d prediction() const;

 private:
  struct Landmark {
    Vec3 Xw;
    cv::Point2f px;  // KLT: where it was in the previous left image
    int id = -1;     // step-13: key into the BA bookkeeping
  };
  bool keyframe_possible(const StereoFeatures& sf) const;
  void make_keyframe(const StereoFeatures& sf, const cv::Mat& left, const Eigen::Isometry3d& T_w_c);
  // step-13: refine the window's poses and points; returns the current frame's refined pose
  Eigen::Isometry3d local_ba(FrameResult* r);

  // step-13 bookkeeping for the local BA: every frame since the oldest
  // keyframe of the window, with the landmarks it saw (PnP inliers), and
  // each landmark's stereo observation in the keyframe that made it
  struct WinFrame {
    int frame = 0;
    Eigen::Isometry3d T_w_c = Eigen::Isometry3d::Identity();
    bool keyframe = false;
    std::vector<std::pair<int, cv::Point2f>> obs;  // landmark id, left pixel
  };
  struct LandmarkInfo {
    Vec3 Xw;
    int kf_frame = 0;
    cv::Point2f left;
    float u_right = 0;
  };
  std::vector<WinFrame> win_;
  std::vector<std::pair<int, LandmarkInfo>> info_;  // id -> info, ids increasing
  int next_id_ = 0;

  Frontend frontend_;
  StereoRig rig_;
  Options opt_;
  std::vector<Landmark> landmarks_;
  cv::Mat descriptors_;  // ORB: of the landmarks
  cv::Mat prev_left_;
  Eigen::Isometry3d prev_ = Eigen::Isometry3d::Identity(), prev2_ = Eigen::Isometry3d::Identity();
  int frames_ = 0, keyframes_ = 0;
};

// Frame-to-keyframe ORB association: from knn (k = 2) matches of landmark
// descriptors (query) to new keypoints (train), keep those under max_dist
// that pass the ratio test, at most one landmark per keypoint (the closest).
// Returns (query, train) pairs sorted by query. (Exposed for its test.)
std::vector<std::pair<int, int>> unique_matches(const std::vector<std::vector<cv::DMatch>>& knn, int n_train,
                                                float max_dist, float ratio);

// angle of R^T R_true, degrees
double rotation_error_deg(const Mat3& R, const Mat3& R_true);

}  // namespace learn_slam::vo
