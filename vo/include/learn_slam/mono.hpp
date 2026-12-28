// mono.hpp — step-11/12: monocular visual odometry on the left camera alone.
//
// The same rectified images as the stereo VO (vo.hpp; only the left one is
// used, so the trajectory is in the same rectified left-camera frame), the
// KLT front end, and no depth from a second camera:
//   1. initialisation: corners in a reference frame are followed by KLT;
//      once enough of them are seen from far enough apart (median parallax
//      angle >= init_parallax_deg after the essential matrix), the relative
//      pose comes from the essential matrix (OpenCV, RANSAC on normalised
//      points) and the points are triangulated. The scale is arbitrary:
//      the median depth of the first points is set to 1.
//   2. tracking: landmarks followed by KLT from the previous frame, pose by
//      EPnP RANSAC + LM (as the stereo VO).
//   3. new landmarks: every corner remembers the frame and pose it was first
//      seen in; at each keyframe the ones with parallax >= min_parallax_deg
//      are triangulated (two views, positive depth, reprojection < 2 px).
//   4. lost (< min_inliers): tracking stops and the tracker starts a new
//      initialisation; its scale and world are new, so the frames after it
//      are reported as a separate segment (FrameResult::segment).
// The scale of the whole trajectory is not observable (ROADMAP G11); it
// drifts, because every new landmark inherits the scale of the poses it is
// triangulated from.
#pragma once
#include <Eigen/Geometry>
#include <cstdint>
#include <opencv2/core.hpp>
#include <vector>

#include "learn_slam/vo.hpp"

namespace learn_slam::vo {
using Vec2 = Eigen::Vector2d;

struct MonoOptions {
  int corners = 600;                // goodFeaturesToTrack, per new set
  int min_init_tracks = 100;        // tracks needed to try the essential matrix
  double init_parallax_deg = 3.0;   // median parallax of the triangulated points
  double min_parallax_deg = 1.0;    // per new landmark
  int min_inliers = 20;             // below this, the frame is lost
  int keyframe_min_inliers = 150;   // below this, a keyframe (triangulate, add corners)
  int keyframe_max_gap = 10;        // frames: a keyframe at least this often
  double ransac_px = 2.0;
  unsigned seed = 0;
};

struct MonoFrame {
  std::int64_t t = 0;
  bool has_pose = false;      // false before the first initialisation, while lost / re-initialising
  int segment = -1;           // which initialisation this pose belongs to (0, 1, ...)
  Eigen::Isometry3d T_w_c = Eigen::Isometry3d::Identity();  // in that segment's world and scale
  int tracked = 0, inliers = 0, landmarks = 0;
  // lost: PnP failed on this frame, or a re-initialisation after a loss is
  // still under way (frames before the very first initialisation are not lost)
  bool initialised_here = false, keyframe = false, lost = false;
};

class MonoTracker {
 public:
  // throws std::invalid_argument for min_init_tracks < 2 or min_inliers < 6
  MonoTracker(const StereoRig& rig, const MonoOptions& o = MonoOptions());
  // the rectified LEFT image (8-bit grey)
  MonoFrame process(std::int64_t t, const cv::Mat& left);
  int segments() const { return segment_ + 1; }

  // the reference frame of the initialisation that produced segment s, so a
  // caller can also write that frame's pose (identity in the segment's world)
  std::int64_t segment_start(int s) const { return s < static_cast<int>(starts_.size()) ? starts_[s] : -1; }

 private:
  struct Track {
    cv::Point2f px;              // in the previous image
    int landmark = -1;           // index into landmarks_, or -1: still a candidate
    cv::Point2f first_px;        // candidates: where and in which pose they were first seen
    Eigen::Isometry3d first_T = Eigen::Isometry3d::Identity();
  };
  bool try_initialise(std::int64_t t, const cv::Mat& left, MonoFrame* r);
  void add_corners(const cv::Mat& left, const Eigen::Isometry3d& T_w_c);
  int triangulate_candidates(const Eigen::Isometry3d& T_w_c);
  void follow(const cv::Mat& left);  // KLT on every track, forward-backward checked

  StereoRig rig_;
  MonoOptions opt_;
  cv::Mat K_;
  bool tracking_ = false;
  int segment_ = -1, since_kf_ = 0, frames_ = 0;
  std::vector<Track> tracks_;
  std::vector<Vec3> landmarks_;
  cv::Mat prev_;
  std::int64_t ref_t_ = 0;
  std::vector<std::int64_t> starts_;
};

// Triangulate one point from two views (world -> camera poses as T_c_w) and
// normalised image coordinates; DLT. Returns false for a point behind either
// camera. (Exposed for its test.)
bool triangulate_two_views(const Eigen::Isometry3d& T_c1_w, const Eigen::Isometry3d& T_c2_w, const Vec2& x1,
                           const Vec2& x2, Vec3* Xw);
// The angle between the two viewing rays of Xw from the two camera centres, degrees.
double parallax_deg(const Vec3& Xw, const Vec3& c1, const Vec3& c2);

}  // namespace learn_slam::vo
