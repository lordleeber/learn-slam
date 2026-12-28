// mono.cpp — monocular visual odometry (step-12); the pipeline is in mono.hpp.
#include "learn_slam/mono.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <random>
#include <stdexcept>

namespace learn_slam::vo {

namespace {
const cv::TermCriteria kLk(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.01);

Eigen::Isometry3d from_cv(const cv::Mat& R, const cv::Mat& t) {
  Mat3 Re;
  Vec3 te;
  cv::cv2eigen(R, Re);
  cv::cv2eigen(t, te);
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Re, T.translation() = te;
  return T;
}
double median(std::vector<double> v) {
  std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
  return v[v.size() / 2];
}
}  // namespace

bool triangulate_two_views(const Eigen::Isometry3d& T_c1_w, const Eigen::Isometry3d& T_c2_w, const Vec2& x1,
                           const Vec2& x2, Vec3* Xw) {
  // DLT: x ~ P X with P = [R | t] (normalised coordinates)
  Eigen::Matrix4d A;
  const Eigen::Matrix<double, 3, 4> P1 = T_c1_w.matrix().topRows<3>(), P2 = T_c2_w.matrix().topRows<3>();
  A.row(0) = x1.x() * P1.row(2) - P1.row(0);
  A.row(1) = x1.y() * P1.row(2) - P1.row(1);
  A.row(2) = x2.x() * P2.row(2) - P2.row(0);
  A.row(3) = x2.y() * P2.row(2) - P2.row(1);
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(Eigen::MatrixXd(A), Eigen::ComputeFullV);
  const Eigen::Vector4d h = svd.matrixV().col(3);
  if (std::abs(h(3)) < 1e-12) return false;
  const Vec3 X = h.head<3>() / h(3);
  if ((T_c1_w * X).z() <= 0 || (T_c2_w * X).z() <= 0) return false;
  *Xw = X;
  return true;
}

double parallax_deg(const Vec3& Xw, const Vec3& c1, const Vec3& c2) {
  const Vec3 a = Xw - c1, b = Xw - c2;
  const double c = std::clamp(a.dot(b) / (a.norm() * b.norm()), -1.0, 1.0);
  return std::acos(c) * 180.0 / M_PI;
}

MonoTracker::MonoTracker(const StereoRig& rig, const MonoOptions& o) : rig_(rig), opt_(o) {
  if (!(rig.f > 0)) throw std::invalid_argument("MonoTracker: the rig has no focal length");
  // the initialisation takes medians over min_init_tracks / 2 points; EPnP needs >= 6
  if (o.min_init_tracks < 2) throw std::invalid_argument("MonoTracker: min_init_tracks must be >= 2");
  if (o.min_inliers < 6) throw std::invalid_argument("MonoTracker: min_inliers must be >= 6");
  K_ = (cv::Mat_<double>(3, 3) << rig.f, 0, rig.cx, 0, rig.f, rig.cy, 0, 0, 1);
}

void MonoTracker::follow(const cv::Mat& left) {
  if (tracks_.empty() || prev_.empty()) {
    prev_ = left.clone();
    return;
  }
  std::vector<cv::Point2f> p0, p1, pb;
  for (const Track& k : tracks_) p0.push_back(k.px);
  std::vector<uchar> s1, s2;
  std::vector<float> e1, e2;
  cv::calcOpticalFlowPyrLK(prev_, left, p0, p1, s1, e1, cv::Size(21, 21), 3, kLk);
  pb = p0;
  cv::calcOpticalFlowPyrLK(left, prev_, p1, pb, s2, e2, cv::Size(21, 21), 3, kLk, cv::OPTFLOW_USE_INITIAL_FLOW);
  std::vector<Track> keep;
  for (size_t i = 0; i < tracks_.size(); ++i) {
    const cv::Point2f& q = p1[i];
    if (!s1[i] || !s2[i] || cv::norm(pb[i] - p0[i]) > 1.0) continue;
    if (q.x < 0 || q.y < 0 || q.x > rig_.width - 1 || q.y > rig_.height - 1) continue;
    Track k = tracks_[i];
    k.px = q;
    keep.push_back(k);
  }
  tracks_.swap(keep);
  prev_ = left.clone();
}

void MonoTracker::add_corners(const cv::Mat& left, const Eigen::Isometry3d& T_w_c) {
  const int room = 2 * opt_.corners - static_cast<int>(tracks_.size());
  if (room <= 0) return;
  cv::Mat mask(left.size(), CV_8U, cv::Scalar(255));
  for (const Track& k : tracks_) cv::circle(mask, k.px, 10, cv::Scalar(0), -1);
  std::vector<cv::Point2f> pts;
  cv::goodFeaturesToTrack(left, pts, std::min(room, opt_.corners), 0.01, 10, mask);
  if (pts.empty()) return;
  cv::cornerSubPix(left, pts, cv::Size(5, 5), cv::Size(-1, -1), kLk);
  for (const auto& p : pts) {
    Track k;
    k.px = k.first_px = p;
    k.first_T = T_w_c;
    tracks_.push_back(k);
  }
}

int MonoTracker::triangulate_candidates(const Eigen::Isometry3d& T_w_c) {
  const Eigen::Isometry3d T2 = T_w_c.inverse();
  int added = 0;
  for (Track& k : tracks_) {
    if (k.landmark >= 0) continue;
    const Eigen::Isometry3d T1 = k.first_T.inverse();
    const Vec2 x1((k.first_px.x - rig_.cx) / rig_.f, (k.first_px.y - rig_.cy) / rig_.f);
    const Vec2 x2((k.px.x - rig_.cx) / rig_.f, (k.px.y - rig_.cy) / rig_.f);
    Vec3 X;
    if (!triangulate_two_views(T1, T2, x1, x2, &X)) continue;
    if (parallax_deg(X, k.first_T.translation(), T_w_c.translation()) < opt_.min_parallax_deg) continue;
    const Vec3 a = T1 * X, b = T2 * X;
    const double e1 = rig_.f * (Vec2(a.x() / a.z(), a.y() / a.z()) - x1).norm();
    const double e2 = rig_.f * (Vec2(b.x() / b.z(), b.y() / b.z()) - x2).norm();
    if (e1 > 2.0 || e2 > 2.0) continue;
    k.landmark = static_cast<int>(landmarks_.size());
    landmarks_.push_back(X);
    ++added;
  }
  return added;
}

bool MonoTracker::try_initialise(std::int64_t, const cv::Mat& left, MonoFrame* r) {
  std::vector<cv::Point2f> a, b;
  for (const Track& k : tracks_) a.push_back(k.first_px), b.push_back(k.px);
  // not moved at all: the essential matrix would be noise
  std::vector<double> flow;
  for (size_t i = 0; i < a.size(); ++i) flow.push_back(cv::norm(a[i] - b[i]));
  if (median(flow) < 1.0) return false;
  cv::Mat inl;
  const cv::Mat E = cv::findEssentialMat(a, b, K_, cv::RANSAC, 0.999, 1.0, inl);
  if (E.rows != 3 || E.cols != 3) return false;  // several solutions or none
  cv::Mat R, t;
  if (cv::recoverPose(E, a, b, K_, R, t, inl) < opt_.min_init_tracks / 2) return false;
  const Eigen::Isometry3d T21 = from_cv(R, t);  // reference camera -> this camera, |t| = 1
  std::vector<int> good;
  std::vector<Vec3> X;
  std::vector<double> par, depth;
  for (size_t i = 0; i < tracks_.size(); ++i) {
    if (!inl.at<uchar>(static_cast<int>(i))) continue;
    const Vec2 x1((a[i].x - rig_.cx) / rig_.f, (a[i].y - rig_.cy) / rig_.f);
    const Vec2 x2((b[i].x - rig_.cx) / rig_.f, (b[i].y - rig_.cy) / rig_.f);
    Vec3 P;
    if (!triangulate_two_views(Eigen::Isometry3d::Identity(), T21, x1, x2, &P)) continue;
    const Vec3 q = T21 * P;
    if (rig_.f * (Vec2(P.x() / P.z(), P.y() / P.z()) - x1).norm() > 2.0 ||
        rig_.f * (Vec2(q.x() / q.z(), q.y() / q.z()) - x2).norm() > 2.0)
      continue;
    good.push_back(static_cast<int>(i)), X.push_back(P);
    par.push_back(parallax_deg(P, Vec3::Zero(), T21.inverse().translation())), depth.push_back(P.z());
  }
  if (good.empty() || static_cast<int>(good.size()) < opt_.min_init_tracks / 2 || median(par) < opt_.init_parallax_deg)
    return false;
  // the scale: median depth of the first points = 1
  const double s = 1.0 / median(depth);
  Eigen::Isometry3d T_w_c = T21.inverse();
  T_w_c.translation() *= s;
  landmarks_.clear();
  std::vector<Track> keep;
  for (size_t g = 0; g < good.size(); ++g) {
    Track k = tracks_[good[g]];
    k.landmark = static_cast<int>(landmarks_.size());
    landmarks_.push_back(X[g] * s);
    keep.push_back(k);
  }
  // the rest stay candidates, first seen in the reference frame (the world)
  for (size_t i = 0; i < tracks_.size(); ++i)
    if (std::find(good.begin(), good.end(), static_cast<int>(i)) == good.end()) keep.push_back(tracks_[i]);
  tracks_.swap(keep);
  add_corners(left, T_w_c);
  r->T_w_c = T_w_c;
  r->has_pose = r->initialised_here = r->keyframe = true;
  r->inliers = static_cast<int>(good.size());
  return true;
}

MonoFrame MonoTracker::process(std::int64_t t, const cv::Mat& left) {
  MonoFrame r;
  r.t = t;
  ++frames_;
  auto new_reference = [&]() {
    tracks_.clear();
    landmarks_.clear();
    prev_ = left.clone();
    ref_t_ = t;
    add_corners(left, Eigen::Isometry3d::Identity());
  };
  if (!tracking_) {
    // after a loss, every frame until the next initialisation is lost too
    r.lost = segment_ >= 0;
    if (tracks_.empty()) {
      new_reference();
      return r;
    }
    follow(left);
    r.tracked = static_cast<int>(tracks_.size());
    if (r.tracked < opt_.min_init_tracks) {
      new_reference();
      return r;
    }
    if (try_initialise(t, left, &r)) {
      tracking_ = true;
      ++segment_;
      starts_.push_back(ref_t_);
      since_kf_ = 0;
      r.lost = false;
      r.segment = segment_;
      r.landmarks = static_cast<int>(landmarks_.size());
    }
    return r;
  }
  follow(left);
  std::vector<int> idx;
  std::vector<cv::Point3f> obj;
  std::vector<cv::Point2f> img;
  for (int i = 0; i < static_cast<int>(tracks_.size()); ++i)
    if (tracks_[i].landmark >= 0) idx.push_back(i);
  std::mt19937 rng(opt_.seed * 1000003u + static_cast<unsigned>(frames_));
  std::shuffle(idx.begin(), idx.end(), rng);
  for (int i : idx) {
    const Vec3& X = landmarks_[tracks_[i].landmark];
    obj.emplace_back(static_cast<float>(X.x()), static_cast<float>(X.y()), static_cast<float>(X.z()));
    img.push_back(tracks_[i].px);
  }
  r.tracked = static_cast<int>(idx.size());
  std::vector<int> inl;
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  if (obj.size() >= 6) {
    cv::Mat rvec, tvec;
    if (cv::solvePnPRansac(obj, img, K_, cv::noArray(), rvec, tvec, false, 200, static_cast<float>(opt_.ransac_px), 0.999,
                           inl, cv::SOLVEPNP_EPNP) &&
        static_cast<int>(inl.size()) >= opt_.min_inliers) {
      std::vector<cv::Point3f> oi;
      std::vector<cv::Point2f> ii;
      for (int k : inl) oi.push_back(obj[k]), ii.push_back(img[k]);
      cv::solvePnPRefineLM(oi, ii, K_, cv::noArray(), rvec, tvec);
      cv::Mat Rm;
      cv::Rodrigues(rvec, Rm);
      T = from_cv(Rm, tvec).inverse();
    } else {
      inl.clear();
    }
  }
  r.inliers = static_cast<int>(inl.size());
  if (r.inliers < opt_.min_inliers) {
    // lost: the scale and the map are gone; start a new initialisation here
    r.lost = true;
    tracking_ = false;
    new_reference();
    return r;
  }
  // drop the landmark tracks PnP called outliers
  std::vector<char> ok(tracks_.size(), 1);
  for (int i : idx) ok[i] = 0;
  for (int k : inl) ok[idx[k]] = 1;
  std::vector<Track> keep;
  for (size_t i = 0; i < tracks_.size(); ++i)
    if (ok[i]) keep.push_back(tracks_[i]);
  tracks_.swap(keep);
  r.has_pose = true;
  r.segment = segment_;
  r.T_w_c = T;
  if (++since_kf_ >= opt_.keyframe_max_gap || r.inliers < opt_.keyframe_min_inliers) {
    triangulate_candidates(T);
    add_corners(left, T);
    since_kf_ = 0;
    r.keyframe = true;
  }
  r.landmarks = static_cast<int>(landmarks_.size());
  return r;
}

}  // namespace learn_slam::vo
