// loop.hpp — bag-of-words loop closing and relocalisation (ROADMAP step-14).
//
// On top of step-11/13's stereo VO (vo.hpp):
//   1. every keyframe gets ORB features with stereo depth (vo::stereo_points)
//      and a bag-of-words vector from ORB-SLAM's vocabulary (DBoW2, ORBvoc.txt);
//   2. a query keyframe is scored against every keyframe at least
//      Options::min_gap_s older (a plain linear scan: a few hundred keyframes);
//      the best few candidates are checked geometrically: ORB matches between
//      the query's pixels and the candidate's stereo points, PnP RANSAC, at
//      least Options::min_inliers inliers; a loop is accepted only when
//      Options::consistency consecutive query keyframes agree (their matches
//      within Options::consistency_window keyframes of each other);
//   3. at the end, a pose graph over the keyframes (consecutive VO motions
//      and the loops, GTSAM Pose3) corrects the keyframes, and every frame
//      moves with the keyframe it was tracked from;
//   4. relocalisation: a saved map (keyframes with corrected poses, points,
//      descriptors) is queried with a new frame the same way; PnP against
//      the candidate's points in the map frame gives the pose directly.
#pragma once

#include <Eigen/Geometry>
#include <cstdint>
#include <memory>
#include <opencv2/core.hpp>
#include <optional>
#include <string>
#include <vector>

#include "learn_slam/vo.hpp"

namespace DBoW2 {
class BowVector;
class FeatureVector;
}  // namespace DBoW2

namespace learn_slam::loop {

class Vocabulary;  // ORB-SLAM's DBoW2 vocabulary (pimpl: the DBoW2 headers stay in loop.cpp)
std::shared_ptr<const Vocabulary> load_vocabulary(const std::string& orbvoc_txt);  // throws on a bad file
// the number of words; a vocabulary loaded from ORBvoc.txt has about a million
size_t vocabulary_size(const Vocabulary& v);

struct Keyframe {
  int id = -1;
  std::int64_t t = 0;
  Eigen::Isometry3d T_w_c = Eigen::Isometry3d::Identity();  // rectified left camera in the world
  std::vector<cv::Point2f> px;                              // rectified left pixels
  std::vector<Eigen::Vector3d> X_c;                         // their stereo points, this camera's frame
  cv::Mat desc;                                             // ORB, one row per pixel
  std::shared_ptr<const DBoW2::BowVector> bow;
};
// ORB stereo points of a rectified pair -> a keyframe with its bag of words
Keyframe make_keyframe(const Vocabulary& voc, const vo::StereoFeatures& orb, int id, std::int64_t t,
                       const Eigen::Isometry3d& T_w_c);
double bow_score(const Vocabulary& voc, const Keyframe& a, const Keyframe& b);  // DBoW2 L1 score, 0..1

struct Options {
  double min_gap_s = 20;          // candidates at least this much older than the query
  int top_k = 3;                  // best-scoring candidates checked geometrically
  double min_score_ratio = 0.3;   // candidate score >= this * score(query, previous keyframe)
  float max_hamming = 64;         // ORB match: at most this distance ...
  float match_ratio = 0.8f;       // ... and this much better than the second best
  double ransac_px = 2.0;         // PnP RANSAC threshold
  int min_inliers = 50;           // a geometrically verified match
  // points farther than this are not used for the PnP (they still vote in the
  // bag of words): at 10 m a 0.5 px disparity error is about 1 m of depth on
  // EuRoC (f 435 px, b 11 cm), enough to pull the translation; <= 0: all
  double max_depth_m = 8;
  // mutual check: the same matches the other way (candidate pixels -> query
  // points) must give the same relative pose within these; <= 0: off
  double mutual_trans_m = 0.10, mutual_rot_deg = 1.0;
  int consistency = 2;            // consecutive query keyframes that must verify a match ...
  int consistency_window = 5;     // ... to keyframes this close to each other (in keyframe ids)
};

struct Loop {
  int query = -1, match = -1;  // keyframe ids; match < query
  std::int64_t t_query = 0, t_match = 0;
  double score = 0;            // BoW score
  int matches = 0, inliers = 0;
  Eigen::Isometry3d T_match_query = Eigen::Isometry3d::Identity();  // the query camera in the match camera
};

// one candidate checked: ORB matches query pixels -> candidate points, PnP RANSAC
struct Verification {
  bool ok = false;
  int matches = 0, inliers = 0;
  bool mutual_failed = false;  // passed one way, not the other (or the two poses disagree)
  Eigen::Isometry3d T_c_q = Eigen::Isometry3d::Identity();  // query camera in the candidate camera
};
Verification verify(const Keyframe& query, const Keyframe& candidate, const vo::StereoRig& rig, const Options& o);

class LoopDetector {
 public:
  LoopDetector(std::shared_ptr<const Vocabulary> voc, const vo::StereoRig& rig, const Options& o = Options());
  // check the keyframe against the older ones, then add it; the accepted loop, if any
  std::optional<Loop> process(Keyframe kf);
  const std::vector<Keyframe>& keyframes() const { return kfs_; }
  // counters: queries with candidates, candidates checked, verified, verified but not yet consistent
  int queries = 0, checked = 0, verified = 0, inconsistent = 0;

 private:
  std::shared_ptr<const Vocabulary> voc_;
  vo::StereoRig rig_;
  Options opt_;
  std::vector<Keyframe> kfs_;
  std::vector<int> recent_;  // match ids verified by the last queries (-1: none), newest last
};

// ---- pose graph -----------------------------------------------------------------
struct GraphOptions {
  double odom_rot_sigma = 0.01, odom_trans_sigma = 0.02;  // rad, m per consecutive keyframe edge
  double loop_rot_sigma = 0.02, loop_trans_sigma = 0.05;  // rad, m per loop edge (Huber, k = 1.345)
  int max_iterations = 100;
};
struct GraphResult {
  std::vector<Eigen::Isometry3d> T_w_c;  // corrected keyframe poses
  double initial_error = 0, final_error = 0;
  int iterations = 0;
};
// keyframe poses (in order), loops between them; the first keyframe is fixed
GraphResult optimize_pose_graph(const std::vector<Eigen::Isometry3d>& T_w_c, const std::vector<Loop>& loops,
                                const GraphOptions& o = GraphOptions());
// every frame moves with its keyframe: T_new = K_new K_old^-1 T (keyframe_of[i] indexes the keyframes)
std::vector<Eigen::Isometry3d> correct_frames(const std::vector<Eigen::Isometry3d>& frames,
                                              const std::vector<int>& keyframe_of,
                                              const std::vector<Eigen::Isometry3d>& kf_old,
                                              const std::vector<Eigen::Isometry3d>& kf_new);

// ---- map and relocalisation ---------------------------------------------------------
void save_map(const std::string& path, const std::vector<Keyframe>& kfs);  // binary; throws
// keyframes with their bags of words recomputed from the vocabulary; throws on a bad file
std::vector<Keyframe> load_map(const std::string& path, const Vocabulary& voc);

struct Relocalisation {
  bool ok = false;
  int keyframe = -1, matches = 0, inliers = 0;
  double score = 0;
  Eigen::Isometry3d T_w_c = Eigen::Isometry3d::Identity();  // the query camera in the map's world
};
// the query needs px, desc and bow; the best top_k map keyframes are tried in score order
Relocalisation relocalise(const Vocabulary& voc, const std::vector<Keyframe>& map, const Keyframe& query,
                          const vo::StereoRig& rig, const Options& o = Options());

}  // namespace learn_slam::loop
