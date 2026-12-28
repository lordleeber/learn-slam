// loop.cpp — see loop.hpp (step-14).
#include "learn_slam/loop.hpp"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <algorithm>
#include <cstring>
#include <fstream>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/features2d.hpp>
#include <stdexcept>

#include "DBoW2/BowVector.h"
#include "DBoW2/FORB.h"
#include "DBoW2/FeatureVector.h"
#include "DBoW2/TemplatedVocabulary.h"

namespace learn_slam::loop {

using OrbVocabulary = DBoW2::TemplatedVocabulary<DBoW2::FORB::TDescriptor, DBoW2::FORB>;
class Vocabulary {
 public:
  OrbVocabulary v;
};

std::shared_ptr<const Vocabulary> load_vocabulary(const std::string& path) {
  auto voc = std::make_shared<Vocabulary>();
  std::ifstream probe(path);
  if (!probe) throw std::runtime_error("load_vocabulary: cannot read " + path);
  probe.close();
  if (!voc->v.loadFromTextFile(path) || voc->v.size() == 0)
    throw std::runtime_error("load_vocabulary: not a DBoW2 text vocabulary: " + path);
  return voc;
}
size_t vocabulary_size(const Vocabulary& v) { return v.v.size(); }

namespace {
std::shared_ptr<const DBoW2::BowVector> bow_of(const Vocabulary& voc, const cv::Mat& desc) {
  std::vector<cv::Mat> rows;
  rows.reserve(desc.rows);
  for (int i = 0; i < desc.rows; ++i) rows.push_back(desc.row(i));
  auto bow = std::make_shared<DBoW2::BowVector>();
  voc.v.transform(rows, *bow);
  return bow;
}
}  // namespace

Keyframe make_keyframe(const Vocabulary& voc, const vo::StereoFeatures& orb, int id, std::int64_t t,
                       const Eigen::Isometry3d& T_w_c) {
  if (orb.descriptors.rows != static_cast<int>(orb.points.size()))
    throw std::invalid_argument("make_keyframe: need ORB stereo points (one descriptor per point)");
  Keyframe k;
  k.id = id, k.t = t, k.T_w_c = T_w_c;
  for (const vo::StereoPoint& p : orb.points) k.px.push_back(p.left), k.X_c.push_back(p.X);
  k.desc = orb.descriptors.clone();
  k.bow = bow_of(voc, k.desc);
  return k;
}

double bow_score(const Vocabulary& voc, const Keyframe& a, const Keyframe& b) {
  if (!a.bow || !b.bow) return 0;
  return voc.v.score(*a.bow, *b.bow);
}

namespace {
// ORB matches query pixel i -> candidate point j: best within max_hamming and ratio
std::vector<std::pair<int, int>> match(const cv::Mat& q, const cv::Mat& c, const Options& o) {
  std::vector<std::pair<int, int>> out;
  if (q.empty() || c.rows < 2) return out;
  cv::BFMatcher bf(cv::NORM_HAMMING);
  std::vector<std::vector<cv::DMatch>> knn;
  bf.knnMatch(q, c, knn, 2);
  std::vector<int> used(c.rows, -1);
  for (const auto& m : knn) {
    if (m.size() < 2 || m[0].distance > o.max_hamming || m[0].distance > o.match_ratio * m[1].distance) continue;
    if (used[m[0].trainIdx] >= 0) {  // one point, two pixels: drop both
      used[m[0].trainIdx] = -2;
      continue;
    }
    if (used[m[0].trainIdx] == -1) used[m[0].trainIdx] = m[0].queryIdx;
  }
  for (int j = 0; j < c.rows; ++j)
    if (used[j] >= 0) out.push_back({used[j], j});
  return out;
}
// PnP: points (in some frame F) seen at query pixels -> the query camera in F
Verification pnp(const std::vector<cv::Point2f>& px, const std::vector<Eigen::Vector3d>& X,
                 const std::vector<std::pair<int, int>>& m_all, const std::vector<double>& depth,
                 const vo::StereoRig& rig, const Options& o) {
  Verification v;
  std::vector<std::pair<int, int>> m;
  for (const auto& p : m_all)
    if (o.max_depth_m <= 0 || depth[p.second] <= o.max_depth_m) m.push_back(p);
  v.matches = static_cast<int>(m.size());
  if (v.matches < std::max(o.min_inliers, 6)) return v;
  std::vector<cv::Point3f> obj;
  std::vector<cv::Point2f> img;
  for (const auto& [i, j] : m) obj.emplace_back(X[j].x(), X[j].y(), X[j].z()), img.push_back(px[i]);
  const cv::Mat K = (cv::Mat_<double>(3, 3) << rig.f, 0, rig.cx, 0, rig.f, rig.cy, 0, 0, 1);
  cv::Mat rvec, tvec;
  std::vector<int> inl;
  // OpenCV's PnP RANSAC draws from its own fixed-seed generator, so the same
  // check gives the same answer; cv::theRNG() is left alone (review)
  if (!cv::solvePnPRansac(obj, img, K, cv::noArray(), rvec, tvec, false, 300, o.ransac_px, 0.999, inl,
                          cv::SOLVEPNP_EPNP))
    return v;
  if (static_cast<int>(inl.size()) < o.min_inliers) {
    v.inliers = static_cast<int>(inl.size());
    return v;
  }
  std::vector<cv::Point3f> oi;
  std::vector<cv::Point2f> ii;
  for (int k : inl) oi.push_back(obj[k]), ii.push_back(img[k]);
  cv::solvePnPRefineLM(oi, ii, K, cv::noArray(), rvec, tvec);
  // count again after the refine, with the same threshold
  std::vector<cv::Point2f> pr;
  cv::projectPoints(obj, rvec, tvec, K, cv::noArray(), pr);
  // a point behind the refined camera projects to a mirrored pixel that can
  // land within the threshold; it is not an inlier (review)
  cv::Mat Rr;
  cv::Rodrigues(rvec, Rr);
  int n = 0;
  for (size_t k = 0; k < pr.size(); ++k) {
    const double z = Rr.at<double>(2, 0) * obj[k].x + Rr.at<double>(2, 1) * obj[k].y + Rr.at<double>(2, 2) * obj[k].z +
                     tvec.at<double>(2);
    n += z > 0 && cv::norm(pr[k] - img[k]) < o.ransac_px;
  }
  v.inliers = n;
  cv::Mat Rm;
  cv::Rodrigues(rvec, Rm);
  Eigen::Matrix3d R;
  Eigen::Vector3d t;
  cv::cv2eigen(Rm, R);
  cv::cv2eigen(tvec, t);
  Eigen::Isometry3d T_q_f = Eigen::Isometry3d::Identity();
  T_q_f.linear() = R, T_q_f.translation() = t;
  v.T_c_q = T_q_f.inverse();
  v.ok = n >= o.min_inliers;
  return v;
}
}  // namespace

Verification verify(const Keyframe& query, const Keyframe& candidate, const vo::StereoRig& rig, const Options& o) {
  std::vector<double> depth;
  for (const auto& X : candidate.X_c) depth.push_back(X.z());
  const auto m = match(query.desc, candidate.desc, o);
  Verification v = pnp(query.px, candidate.X_c, m, depth, rig, o);
  if (!v.ok || o.mutual_trans_m <= 0) return v;
  // the other way: candidate pixels -> query points, the same matches swapped
  std::vector<std::pair<int, int>> back;
  for (const auto& [i, j] : m) back.push_back({j, i});
  std::vector<double> qdepth;
  for (const auto& X : query.X_c) qdepth.push_back(X.z());
  const Verification w = pnp(candidate.px, query.X_c, back, qdepth, rig, o);
  const Eigen::Isometry3d d = v.T_c_q * w.T_c_q;  // T_c_q * T_q_c: identity when they agree
  const double rot = Eigen::AngleAxisd(d.rotation()).angle() * 180 / M_PI;
  if (!w.ok || d.translation().norm() > o.mutual_trans_m || rot > o.mutual_rot_deg) {
    v.ok = false;
    v.mutual_failed = true;
  }
  return v;
}

LoopDetector::LoopDetector(std::shared_ptr<const Vocabulary> voc, const vo::StereoRig& rig, const Options& o)
    : voc_(std::move(voc)), rig_(rig), opt_(o) {
  if (!voc_) throw std::invalid_argument("LoopDetector: no vocabulary");
  if (opt_.consistency < 1 || opt_.top_k < 1) throw std::invalid_argument("LoopDetector: consistency and top_k >= 1");
}

std::optional<Loop> LoopDetector::process(Keyframe kf) {
  kf.id = static_cast<int>(kfs_.size());
  std::optional<Loop> found;
  int verified_match = -1;
  Loop best;
  // candidates: old enough, scored against the query; the floor is relative to
  // how similar the query is to the previous keyframe (a busy view scores high everywhere)
  const double ref = kfs_.empty() ? 0 : bow_score(*voc_, kf, kfs_.back());
  std::vector<std::pair<double, int>> cand;
  for (const Keyframe& c : kfs_)
    if (static_cast<double>(kf.t - c.t) * 1e-9 >= opt_.min_gap_s) {
      const double s = bow_score(*voc_, kf, c);
      if (s >= opt_.min_score_ratio * ref && s > 0) cand.push_back({s, c.id});
    }
  if (!cand.empty()) {
    ++queries;
    std::sort(cand.begin(), cand.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    for (size_t k = 0; k < cand.size() && static_cast<int>(k) < opt_.top_k; ++k) {
      ++checked;
      const Keyframe& c = kfs_[cand[k].second];
      const Verification v = verify(kf, c, rig_, opt_);
      if (!v.ok) continue;
      ++verified;
      verified_match = c.id;
      best.query = kf.id, best.match = c.id, best.t_query = kf.t, best.t_match = c.t;
      best.score = cand[k].first, best.matches = v.matches, best.inliers = v.inliers, best.T_match_query = v.T_c_q;
      break;
    }
  }
  recent_.push_back(verified_match);
  if (static_cast<int>(recent_.size()) > opt_.consistency) recent_.erase(recent_.begin());
  if (verified_match >= 0) {
    bool consistent = static_cast<int>(recent_.size()) == opt_.consistency;
    for (int m : recent_) consistent = consistent && m >= 0 && std::abs(m - verified_match) <= opt_.consistency_window;
    if (consistent)
      found = best;
    else
      ++inconsistent;
  }
  kfs_.push_back(std::move(kf));
  return found;
}

// ---- pose graph -----------------------------------------------------------------
namespace {
gtsam::Pose3 to_gtsam(const Eigen::Isometry3d& T) { return gtsam::Pose3(T.matrix()); }
Eigen::Isometry3d from_gtsam(const gtsam::Pose3& P) {
  Eigen::Isometry3d T;
  T.matrix() = P.matrix();
  return T;
}
}  // namespace

GraphResult optimize_pose_graph(const std::vector<Eigen::Isometry3d>& T_w_c, const std::vector<Loop>& loops,
                                const GraphOptions& o) {
  const int n = static_cast<int>(T_w_c.size());
  for (const Loop& l : loops)
    if (l.query < 0 || l.match < 0 || l.query >= n || l.match >= n || l.query == l.match)
      throw std::invalid_argument("optimize_pose_graph: a loop names a keyframe outside the graph");
  GraphResult r;
  r.T_w_c = T_w_c;
  if (n == 0) return r;
  using gtsam::noiseModel::Diagonal;
  using gtsam::noiseModel::Robust;
  // GTSAM Pose3 tangent order: rotation, then translation
  const auto odom = Diagonal::Sigmas((gtsam::Vector6() << gtsam::Vector3::Constant(o.odom_rot_sigma),
                                      gtsam::Vector3::Constant(o.odom_trans_sigma))
                                         .finished());
  const auto loop = Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(1.345),
                                   Diagonal::Sigmas((gtsam::Vector6() << gtsam::Vector3::Constant(o.loop_rot_sigma),
                                                     gtsam::Vector3::Constant(o.loop_trans_sigma))
                                                        .finished()));
  gtsam::NonlinearFactorGraph g;
  gtsam::Values v;
  // the first keyframe is held exactly: a hard constraint, not a prior of
  // sigma 1e-9 (1e18 against the odometry's 1e4 made the system ill-conditioned; review)
  g.addPrior(0, to_gtsam(T_w_c[0]), gtsam::noiseModel::Constrained::All(6));
  for (int k = 0; k < n; ++k) v.insert(k, to_gtsam(T_w_c[k]));
  for (int k = 0; k + 1 < n; ++k)
    g.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(k, k + 1, to_gtsam(T_w_c[k].inverse() * T_w_c[k + 1]), odom);
  for (const Loop& l : loops)
    g.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(l.match, l.query, to_gtsam(l.T_match_query), loop);
  r.initial_error = g.error(v);
  if (loops.empty()) {
    r.final_error = r.initial_error;
    return r;
  }
  gtsam::LevenbergMarquardtParams p;
  p.maxIterations = o.max_iterations;
  gtsam::LevenbergMarquardtOptimizer opt(g, v, p);
  const gtsam::Values out = opt.optimize();
  r.final_error = g.error(out), r.iterations = static_cast<int>(opt.iterations());
  for (int k = 0; k < n; ++k) r.T_w_c[k] = from_gtsam(out.at<gtsam::Pose3>(k));
  return r;
}

std::vector<Eigen::Isometry3d> correct_frames(const std::vector<Eigen::Isometry3d>& frames,
                                              const std::vector<int>& keyframe_of,
                                              const std::vector<Eigen::Isometry3d>& kf_old,
                                              const std::vector<Eigen::Isometry3d>& kf_new) {
  if (keyframe_of.size() != frames.size() || kf_old.size() != kf_new.size())
    throw std::invalid_argument("correct_frames: sizes differ");
  std::vector<Eigen::Isometry3d> out(frames.size());
  for (size_t i = 0; i < frames.size(); ++i) {
    const int k = keyframe_of[i];
    if (k < 0 || k >= static_cast<int>(kf_old.size())) throw std::invalid_argument("correct_frames: no such keyframe");
    out[i] = kf_new[k] * kf_old[k].inverse() * frames[i];
  }
  return out;
}

// ---- map ------------------------------------------------------------------------
namespace {
constexpr char kMagic[8] = {'L', 'S', 'M', 'A', 'P', '1', '4', '\0'};
template <class T>
void put(std::ofstream& f, const T& v) {
  f.write(reinterpret_cast<const char*>(&v), sizeof v);
}
template <class T>
T get(std::ifstream& f) {
  T v;
  f.read(reinterpret_cast<char*>(&v), sizeof v);
  if (!f) throw std::runtime_error("load_map: file ends early");
  return v;
}
}  // namespace

void save_map(const std::string& path, const std::vector<Keyframe>& kfs) {
  std::ofstream f(path, std::ios::binary);
  if (!f) throw std::runtime_error("save_map: cannot write " + path);
  f.write(kMagic, sizeof kMagic);
  put<std::uint32_t>(f, static_cast<std::uint32_t>(kfs.size()));
  for (const Keyframe& k : kfs) {
    if (k.desc.rows != static_cast<int>(k.px.size()) || k.X_c.size() != k.px.size() ||
        (k.desc.rows > 0 && (k.desc.cols != 32 || k.desc.type() != CV_8U)))
      throw std::invalid_argument("save_map: keyframe " + std::to_string(k.id) + " is not a 32-byte ORB keyframe");
    put<std::int32_t>(f, k.id);
    put<std::int64_t>(f, k.t);
    const Eigen::Matrix4d M = k.T_w_c.matrix();
    for (int i = 0; i < 16; ++i) put<double>(f, M(i));
    put<std::uint32_t>(f, static_cast<std::uint32_t>(k.px.size()));
    for (size_t i = 0; i < k.px.size(); ++i) {
      put<float>(f, k.px[i].x), put<float>(f, k.px[i].y);
      for (int a = 0; a < 3; ++a) put<double>(f, k.X_c[i](a));
      f.write(reinterpret_cast<const char*>(k.desc.ptr<std::uint8_t>(static_cast<int>(i))), 32);
    }
  }
  f.close();
  if (!f) throw std::runtime_error("save_map: write failed: " + path);
}

std::vector<Keyframe> load_map(const std::string& path, const Vocabulary& voc) {
  std::ifstream f(path, std::ios::binary);
  if (!f) throw std::runtime_error("load_map: cannot read " + path);
  char magic[8];
  f.read(magic, sizeof magic);
  if (!f || std::memcmp(magic, kMagic, sizeof kMagic) != 0) throw std::runtime_error("load_map: not a map file: " + path);
  const auto n = get<std::uint32_t>(f);
  if (n > 1000000) throw std::runtime_error("load_map: implausible keyframe count");
  std::vector<Keyframe> out(n);
  for (Keyframe& k : out) {
    k.id = get<std::int32_t>(f);
    k.t = get<std::int64_t>(f);
    Eigen::Matrix4d M;
    for (int i = 0; i < 16; ++i) M(i) = get<double>(f);
    k.T_w_c.matrix() = M;
    const auto m = get<std::uint32_t>(f);
    if (m > 100000) throw std::runtime_error("load_map: implausible point count");
    k.desc = cv::Mat(static_cast<int>(m), 32, CV_8U);
    for (std::uint32_t i = 0; i < m; ++i) {
      const float x = get<float>(f), y = get<float>(f);
      k.px.emplace_back(x, y);
      Eigen::Vector3d X;
      for (int a = 0; a < 3; ++a) X(a) = get<double>(f);
      k.X_c.push_back(X);
      f.read(reinterpret_cast<char*>(k.desc.ptr<std::uint8_t>(static_cast<int>(i))), 32);
      if (!f) throw std::runtime_error("load_map: file ends early");
    }
    k.bow = bow_of(voc, k.desc);
  }
  f.peek();
  if (!f.eof()) throw std::runtime_error("load_map: trailing bytes after the last keyframe");
  return out;
}

Relocalisation relocalise(const Vocabulary& voc, const std::vector<Keyframe>& map, const Keyframe& query,
                          const vo::StereoRig& rig, const Options& o) {
  Relocalisation r;
  std::vector<std::pair<double, int>> cand;
  for (size_t k = 0; k < map.size(); ++k) cand.push_back({bow_score(voc, query, map[k]), static_cast<int>(k)});
  std::sort(cand.begin(), cand.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
  for (size_t k = 0; k < cand.size() && static_cast<int>(k) < o.top_k; ++k) {
    const Keyframe& c = map[cand[k].second];
    // the same check as a loop, both ways (review: one way let wrong depths
    // give confident poses), then from the candidate's camera into the map
    const Verification v = verify(query, c, rig, o);
    if (v.inliers > r.inliers || (!r.ok && k == 0)) {
      r.keyframe = cand[k].second, r.matches = v.matches, r.inliers = v.inliers, r.score = cand[k].first;
    }
    if (v.ok) {
      r.ok = true, r.keyframe = cand[k].second, r.matches = v.matches, r.inliers = v.inliers;
      r.score = cand[k].first, r.T_w_c = c.T_w_c * v.T_c_q;
      return r;
    }
  }
  return r;
}

}  // namespace learn_slam::loop
