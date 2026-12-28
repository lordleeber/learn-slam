// vo.cpp — a stereo visual odometry front end (step-11); the pipeline is in vo.hpp.
#include "learn_slam/vo.hpp"

#include <map>

#include "learn_slam/ba.hpp"

#include <algorithm>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <random>
#include <stdexcept>

namespace learn_slam::vo {

StereoRig make_rig(const vision::Camera& c0, const vision::Camera& c1, const Eigen::Isometry3d& T_c1_c0, int width,
                   int height) {
  cv::Mat K0, K1, R, T, R1, R2, P1, P2, Q;
  cv::eigen2cv(vision::K(c0), K0);
  cv::eigen2cv(vision::K(c1), K1);
  const cv::Mat D0 = (cv::Mat_<double>(1, 4) << c0.k1, c0.k2, c0.p1, c0.p2);
  const cv::Mat D1 = (cv::Mat_<double>(1, 4) << c1.k1, c1.k2, c1.p1, c1.p2);
  const Mat3 Re = T_c1_c0.rotation();
  const Vec3 te = T_c1_c0.translation();
  cv::eigen2cv(Re, R);
  cv::eigen2cv(te, T);
  const cv::Size size(width, height);
  // alpha 0: only valid pixels; the same call as ORB-SLAM3 and tools/euroc_cam_gt.py
  cv::stereoRectify(K0, D0, K1, D1, size, R, T, R1, R2, P1, P2, Q, cv::CALIB_ZERO_DISPARITY, 0, size);
  StereoRig rig;
  rig.f = P1.at<double>(0, 0), rig.cx = P1.at<double>(0, 2), rig.cy = P1.at<double>(1, 2);
  rig.baseline = -P2.at<double>(0, 3) / P2.at<double>(0, 0);
  rig.width = width, rig.height = height;
  cv::cv2eigen(R1, rig.R_r0_c0);
  cv::initUndistortRectifyMap(K0, D0, R1, P1, size, CV_32FC1, rig.map0x, rig.map0y);
  cv::initUndistortRectifyMap(K1, D1, R2, P2, size, CV_32FC1, rig.map1x, rig.map1y);
  return rig;
}

StereoRig rectified_rig(double f, double cx, double cy, double baseline, int width, int height) {
  StereoRig r;
  r.f = f, r.cx = cx, r.cy = cy, r.baseline = baseline, r.width = width, r.height = height;
  return r;
}

void rectify(const StereoRig& rig, const cv::Mat& left, const cv::Mat& right, cv::Mat* left_r, cv::Mat* right_r) {
  if (rig.map0x.empty()) {
    *left_r = left.clone(), *right_r = right.clone();
    return;
  }
  cv::remap(left, *left_r, rig.map0x, rig.map0y, cv::INTER_LINEAR);
  cv::remap(right, *right_r, rig.map1x, rig.map1y, cv::INTER_LINEAR);
}

const char* frontend_name(Frontend f) { return f == Frontend::Orb ? "orb" : "klt"; }
bool parse_frontend(const std::string& s, Frontend* f) {
  if (s == "orb") return *f = Frontend::Orb, true;
  if (s == "klt") return *f = Frontend::Klt, true;
  return false;
}

namespace {
Vec3 backproject(const StereoRig& rig, const cv::Point2f& p, double d) {
  const double Z = rig.f * rig.baseline / d;
  return Vec3((p.x - rig.cx) * Z / rig.f, (p.y - rig.cy) * Z / rig.f, Z);
}
const cv::TermCriteria kLk(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.01);

// Sub-pixel disparity as in ORB-SLAM's stereo matching: slide an 11 x 11
// patch of the left image along the right image's row, +-3 px around the
// descriptor match, take the lowest sum of absolute differences and fit a
// parabola through it and its two neighbours. Returns false at the border,
// when the minimum sits at the edge of the search, or for a flat patch.
bool refine_disparity(const cv::Mat& left, const cv::Mat& right, const cv::Point2f& pl, float* xr) {
  constexpr int w = 5, L = 3;
  const int ul = static_cast<int>(std::lround(pl.x)), v = static_cast<int>(std::lround(pl.y));
  const int ur = static_cast<int>(std::lround(*xr));
  if (v - w < 0 || v + w >= left.rows || ul - w < 0 || ul + w >= left.cols) return false;
  if (ur - L - w < 0 || ur + L + w >= right.cols) return false;
  const cv::Mat pa = left(cv::Rect(ul - w, v - w, 2 * w + 1, 2 * w + 1));
  double cost[2 * L + 1];
  int best = -1;
  for (int k = -L; k <= L; ++k) {
    cost[k + L] = cv::norm(pa, right(cv::Rect(ur + k - w, v - w, 2 * w + 1, 2 * w + 1)), cv::NORM_L1);
    if (best < 0 || cost[k + L] < cost[best]) best = k + L;
  }
  if (best == 0 || best == 2 * L) return false;
  const double a = cost[best - 1], b = cost[best], c = cost[best + 1], den = a - 2 * b + c;
  if (den <= 0) return false;
  const double delta = 0.5 * (a - c) / den;
  if (std::abs(delta) > 1) return false;
  // the patch is centred on the rounded left pixel: carry its fraction over
  *xr = static_cast<float>(ur + (best - L) + delta + (pl.x - ul));
  return true;
}
}  // namespace

StereoFeatures stereo_points(Frontend f, const cv::Mat& left, const cv::Mat& right, const StereoRig& rig, const Options& o) {
  StereoFeatures out;
  const double max_d = rig.width / 2.0;
  if (f == Frontend::Orb) {
    cv::Ptr<cv::ORB> orb = cv::ORB::create(o.orb_features);
    std::vector<cv::KeyPoint> kl, kr;
    cv::Mat dl, dr;
    orb->detectAndCompute(left, cv::noArray(), kl, dl);
    orb->detectAndCompute(right, cv::noArray(), kr, dr);
    if (kl.empty() || kr.empty()) return out;
    // right keypoints by row, so each left keypoint only looks along its row (rectified: +-2 px)
    std::vector<std::vector<int>> rows(static_cast<size_t>(rig.height) + 1);
    for (int j = 0; j < static_cast<int>(kr.size()); ++j) {
      const int y = std::clamp(static_cast<int>(std::lround(kr[j].pt.y)), 0, rig.height);
      rows[y].push_back(j);
    }
    std::vector<int> best_left_of_right(kr.size(), -1);
    std::vector<int> dist_of_right(kr.size(), 1 << 30), match_of_left(kl.size(), -1);
    for (int i = 0; i < static_cast<int>(kl.size()); ++i) {
      const int y = static_cast<int>(std::lround(kl[i].pt.y));
      int best = 1 << 30, second = 1 << 30, bj = -1;
      for (int yy = std::max(0, y - 2); yy <= std::min(rig.height, y + 2); ++yy)
        for (int j : rows[yy]) {
          const double d = kl[i].pt.x - kr[j].pt.x;
          if (d < o.min_disparity || d > max_d || std::abs(kl[i].octave - kr[j].octave) > 1) continue;
          const int h = static_cast<int>(cv::norm(dl.row(i), dr.row(j), cv::NORM_HAMMING));
          if (h < best) second = best, best = h, bj = j;
          else if (h < second) second = h;
        }
      if (bj < 0 || best > 50 || best > 0.9 * second) continue;
      match_of_left[i] = bj;
      if (best < dist_of_right[bj]) dist_of_right[bj] = best, best_left_of_right[bj] = i;
    }
    std::vector<int> rows_out;
    for (int i = 0; i < static_cast<int>(kl.size()); ++i) {
      const int j = match_of_left[i];
      if (j < 0 || best_left_of_right[j] != i) continue;  // each right keypoint once
      float xr = kr[j].pt.x;
      if (!refine_disparity(left, right, kl[i].pt, &xr)) continue;
      const double d = kl[i].pt.x - xr;
      if (d < o.min_disparity || d > max_d) continue;
      StereoPoint p;
      p.left = kl[i].pt, p.disparity = static_cast<float>(d), p.X = backproject(rig, p.left, d), p.feature = i;
      out.points.push_back(p);
      rows_out.push_back(i);
    }
    out.descriptors = cv::Mat(static_cast<int>(rows_out.size()), dl.cols, dl.type());
    for (size_t k = 0; k < rows_out.size(); ++k) dl.row(rows_out[k]).copyTo(out.descriptors.row(static_cast<int>(k)));
    return out;
  }
  // KLT: corners in the left image, followed into the right one, and back
  std::vector<cv::Point2f> pl;
  cv::goodFeaturesToTrack(left, pl, o.klt_corners, 0.01, 10);
  if (pl.empty()) return out;
  cv::cornerSubPix(left, pl, cv::Size(5, 5), cv::Size(-1, -1), kLk);
  std::vector<cv::Point2f> pr = pl, back = pl;
  std::vector<uchar> s1, s2;
  std::vector<float> e1, e2;
  cv::calcOpticalFlowPyrLK(left, right, pl, pr, s1, e1, cv::Size(21, 21), 3, kLk, cv::OPTFLOW_USE_INITIAL_FLOW);
  cv::calcOpticalFlowPyrLK(right, left, pr, back, s2, e2, cv::Size(21, 21), 3, kLk, cv::OPTFLOW_USE_INITIAL_FLOW);
  for (size_t i = 0; i < pl.size(); ++i) {
    if (!s1[i] || !s2[i] || cv::norm(back[i] - pl[i]) > 1.0 || std::abs(pr[i].y - pl[i].y) > 1.5) continue;
    const double d = pl[i].x - pr[i].x;
    if (d < o.min_disparity || d > max_d) continue;
    StereoPoint p;
    p.left = pl[i], p.disparity = static_cast<float>(d), p.X = backproject(rig, p.left, d);
    out.points.push_back(p);
  }
  return out;
}

Tracker::Tracker(Frontend f, const StereoRig& rig, const Options& o) : frontend_(f), rig_(rig), opt_(o) {
  if (!(rig.f > 0 && rig.baseline > 0)) throw std::invalid_argument("Tracker: the rig has no focal length or baseline");
}

bool Tracker::keyframe_possible(const StereoFeatures& sf) const {
  // a frame with too few stereo points (blank, blurred) keeps the old keyframe
  return static_cast<int>(sf.points.size()) >= opt_.min_inliers || landmarks_.empty();
}

void Tracker::make_keyframe(const StereoFeatures& sf, const cv::Mat& left, const Eigen::Isometry3d& T_w_c) {
  landmarks_.clear();
  for (const StereoPoint& p : sf.points) {
    const int id = next_id_++;
    landmarks_.push_back({T_w_c * p.X, p.left, id});
    if (opt_.ba_window > 0) info_.push_back({id, {T_w_c * p.X, frames_, p.left, p.left.x - p.disparity}});
  }
  if (opt_.ba_window > 0 && !win_.empty() && win_.back().frame == frames_) win_.back().keyframe = true;
  descriptors_ = sf.descriptors;
  prev_left_ = left.clone();
  ++keyframes_;
}

Eigen::Isometry3d Tracker::prediction() const { return prev_ * (prev2_.inverse() * prev_); }

FrameResult Tracker::process(std::int64_t t, const cv::Mat& left, const cv::Mat& right) {
  FrameResult r;
  r.t = t;
  if (frames_ == 0) {
    if (opt_.ba_window > 0) win_.push_back(WinFrame{0, Eigen::Isometry3d::Identity(), false, {}});
    make_keyframe(stereo_points(frontend_, left, right, rig_, opt_), left, Eigen::Isometry3d::Identity());
    r.keyframe = true;
    prev_ = prev2_ = Eigen::Isometry3d::Identity();
    prev_left_ = left.clone();
    ++frames_;
    r.landmarks = static_cast<int>(landmarks_.size());
    return r;
  }
  const Eigen::Isometry3d pred = prev_ * (prev2_.inverse() * prev_);  // constant velocity
  // 1. associate landmarks with pixels of the new left image
  std::vector<int> idx;
  std::vector<cv::Point2f> px;
  if (!landmarks_.empty()) {
    if (frontend_ == Frontend::Klt) {
      std::vector<cv::Point2f> p0, p1, pb;
      for (const auto& l : landmarks_) p0.push_back(l.px);
      std::vector<uchar> s1, s2;
      std::vector<float> e1, e2;
      cv::calcOpticalFlowPyrLK(prev_left_, left, p0, p1, s1, e1, cv::Size(21, 21), 3, kLk);
      pb = p0;
      cv::calcOpticalFlowPyrLK(left, prev_left_, p1, pb, s2, e2, cv::Size(21, 21), 3, kLk, cv::OPTFLOW_USE_INITIAL_FLOW);
      for (size_t i = 0; i < p0.size(); ++i)
        if (s1[i] && s2[i] && cv::norm(pb[i] - p0[i]) < 1.0) idx.push_back(static_cast<int>(i)), px.push_back(p1[i]);
    } else {
      cv::Ptr<cv::ORB> orb = cv::ORB::create(opt_.orb_features);
      std::vector<cv::KeyPoint> kp;
      cv::Mat d;
      orb->detectAndCompute(left, cv::noArray(), kp, d);
      if (!kp.empty() && !descriptors_.empty()) {
        cv::BFMatcher m(cv::NORM_HAMMING);
        std::vector<std::vector<cv::DMatch>> knn;
        m.knnMatch(descriptors_, d, knn, 2);
        for (const auto& [q, t] : unique_matches(knn, static_cast<int>(kp.size()), 50.f, 0.8f))
          idx.push_back(q), px.push_back(kp[t].pt);
      }
    }
  }
  r.tracked = static_cast<int>(idx.size());
  // 2. PnP: RANSAC, then Levenberg-Marquardt on the inliers
  std::vector<size_t> order(idx.size());
  for (size_t i = 0; i < order.size(); ++i) order[i] = i;
  std::mt19937 rng(opt_.seed * 1000003u + static_cast<unsigned>(frames_));
  std::shuffle(order.begin(), order.end(), rng);
  std::vector<cv::Point3f> obj;
  std::vector<cv::Point2f> img;
  for (size_t o : order) {
    const Vec3& X = landmarks_[idx[o]].Xw;
    obj.emplace_back(static_cast<float>(X.x()), static_cast<float>(X.y()), static_cast<float>(X.z()));
    img.push_back(px[o]);
  }
  Eigen::Isometry3d T = pred;
  std::vector<int> inl;
  if (obj.size() >= 6) {
    const cv::Mat K = (cv::Mat_<double>(3, 3) << rig_.f, 0, rig_.cx, 0, rig_.f, rig_.cy, 0, 0, 1);
    cv::Mat rvec, tvec;
    if (cv::solvePnPRansac(obj, img, K, cv::noArray(), rvec, tvec, false, 200, static_cast<float>(opt_.ransac_px), 0.999,
                           inl, cv::SOLVEPNP_EPNP) &&
        static_cast<int>(inl.size()) >= opt_.min_inliers) {
      std::vector<cv::Point3f> oi;
      std::vector<cv::Point2f> ii;
      for (int k : inl) oi.push_back(obj[k]), ii.push_back(img[k]);
      cv::solvePnPRefineLM(oi, ii, K, cv::noArray(), rvec, tvec);
      // On a mostly planar scene PnP has two minima (the planar pose
      // ambiguity), and RANSAC's minimal solutions can land in the wrong one
      // while still matching most points within ransac_px (step-13 found it
      // on a 60-frame rendered sequence: 1.5 m off with 259 inliers). Refine
      // from the constant-velocity prediction too and keep the pose with the
      // smaller reprojection error over the same inliers.
      {
        const Eigen::Isometry3d P = pred.inverse();
        cv::Mat Rp, rp, tp;
        const Mat3 Re = P.rotation();
        const Vec3 te = P.translation();
        cv::eigen2cv(Re, Rp);
        cv::eigen2cv(te, tp);
        cv::Rodrigues(Rp, rp);
        cv::solvePnPRefineLM(oi, ii, K, cv::noArray(), rp, tp);
        auto sq = [&](const cv::Mat& rv, const cv::Mat& tv) {
          std::vector<cv::Point2f> pr;
          cv::projectPoints(oi, rv, tv, K, cv::noArray(), pr);
          double e = 0;
          for (size_t i = 0; i < pr.size(); ++i) e += cv::norm(pr[i] - ii[i]) * cv::norm(pr[i] - ii[i]);
          return e;
        };
        if (sq(rp, tp) < sq(rvec, tvec)) rvec = rp, tvec = tp;
      }
      cv::Mat Rm;
      cv::Rodrigues(rvec, Rm);
      Eigen::Isometry3d T_c_w = Eigen::Isometry3d::Identity();
      Mat3 Re;
      Vec3 te;
      cv::cv2eigen(Rm, Re);
      cv::cv2eigen(tvec, te);
      T_c_w.linear() = Re, T_c_w.translation() = te;
      T = T_c_w.inverse();
    } else {
      inl.clear();
    }
  }
  r.inliers = static_cast<int>(inl.size());
  r.lost = r.inliers < opt_.min_inliers;
  r.T_w_c = T;
  if (opt_.ba_window > 0) {
    WinFrame w;
    w.frame = frames_, w.T_w_c = T;
    if (!r.lost)
      for (int k : inl) w.obs.push_back({landmarks_[idx[order[k]]].id, img[k]});
    win_.push_back(std::move(w));
  }
  if (!r.lost && frontend_ == Frontend::Klt) {
    // keep the inlier landmarks, at their new pixels
    std::vector<Landmark> keep;
    for (int k : inl) {
      Landmark l = landmarks_[idx[order[k]]];
      l.px = img[k];
      keep.push_back(l);
    }
    landmarks_ = keep;
    prev_left_ = left.clone();
  }
  // 3. a new keyframe when tracking gets thin (or was lost)
  if (r.lost || r.inliers < opt_.keyframe_min_inliers) {
    const StereoFeatures sf = stereo_points(frontend_, left, right, rig_, opt_);
    if (keyframe_possible(sf)) {  // the BA runs only where a keyframe is made
      if (opt_.ba_window > 0 && !r.lost) {
        const Eigen::Isometry3d pnp = T;
        T = r.T_w_c = local_ba(&r);  // the new keyframe starts from the refined pose
        // the BA moves this frame, not the motion: move the previous pose
        // by the same correction so the next prediction keeps the PnP velocity
        prev_ = T * pnp.inverse() * prev_;
      }
      make_keyframe(sf, left, T);
      r.keyframe = true;
    }
  }
  r.landmarks = static_cast<int>(landmarks_.size());
  prev2_ = prev_, prev_ = T;
  ++frames_;
  return r;
}

std::vector<int> ba_frame_subset(const std::vector<bool>& is_keyframe, int max_frames) {
  const int n = static_cast<int>(is_keyframe.size());
  std::vector<int> keep, rest;
  for (int i = 0; i < n; ++i) (is_keyframe[i] || i == n - 1 ? keep : rest).push_back(i);
  if (max_frames <= 0 || max_frames >= n) {
    keep.insert(keep.end(), rest.begin(), rest.end());
  } else {
    const int budget = std::max(0, max_frames - static_cast<int>(keep.size()));
    const int m = static_cast<int>(rest.size());
    for (int j = 0; j < budget; ++j) keep.push_back(rest[static_cast<int>((j + 0.5) * m / budget)]);
  }
  std::sort(keep.begin(), keep.end());
  return keep;
}

Eigen::Isometry3d Tracker::local_ba(FrameResult* r) {
  // the window: from the ba_window-th last keyframe (the current frame is
  // about to become one) to now; that oldest keyframe is fixed (the gauge)
  int kfs = 1, start = static_cast<int>(win_.size()) - 1;
  for (int i = static_cast<int>(win_.size()) - 2; i >= 0; --i) {
    start = i;
    if (win_[i].keyframe && ++kfs > opt_.ba_window) break;
  }
  while (start > 0 && !win_[start].keyframe) --start;
  win_.erase(win_.begin(), win_.begin() + start);
  // landmarks whose keyframe left the window go too: they lose their stereo anchor
  const int first = win_.front().frame;
  info_.erase(std::remove_if(info_.begin(), info_.end(), [&](const auto& p) { return p.second.kf_frame < first; }),
              info_.end());
  std::vector<bool> is_kf;
  for (const auto& w : win_) is_kf.push_back(w.keyframe);
  const std::vector<int> used = ba_frame_subset(is_kf, opt_.ba_max_frames);  // used[0] = 0, the fixed keyframe
  BaProblem pb;
  std::map<int, int> slot_of_frame;
  for (size_t k = 0; k < used.size(); ++k) {
    // fixed: the oldest keyframe (the gauge), and any frame that saw none of
    // the older landmarks (a lost frame made a keyframe: the part from there
    // on would otherwise be tied to nothing fixed)
    pb.T_w_c.push_back(win_[used[k]].T_w_c), pb.fixed.push_back(k == 0 || win_[used[k]].obs.empty());
    slot_of_frame[win_[used[k]].frame] = static_cast<int>(k);
  }
  std::map<int, int> point_of_id;
  for (const auto& [id, li] : info_) {
    point_of_id[id] = static_cast<int>(pb.points.size());
    pb.points.push_back(li.Xw);
    const auto it = slot_of_frame.find(li.kf_frame);
    if (it == slot_of_frame.end()) continue;
    BaObservation o;
    o.frame = it->second, o.point = point_of_id[id];
    o.u = li.left.x, o.v = li.left.y, o.u_right = li.u_right;
    pb.obs.push_back(o);
  }
  for (size_t k = 0; k < used.size(); ++k)
    for (const auto& [id, px] : win_[used[k]].obs) {
      const auto it = point_of_id.find(id);
      if (it == point_of_id.end()) continue;
      BaObservation o;
      o.frame = static_cast<int>(k), o.point = it->second, o.u = px.x, o.v = px.y;
      pb.obs.push_back(o);
    }
  BaCamera cam{rig_.f, rig_.cx, rig_.cy, rig_.baseline};
  BaOptions bo;
  bo.max_iterations = opt_.ba_iterations;
  const Eigen::Isometry3d before = win_.back().T_w_c;
  r->T_w_c_pnp = before;
  const BaSummary s = bundle_adjust(cam, &pb, bo);
  for (size_t k = 0; k < used.size(); ++k) win_[used[k]].T_w_c = pb.T_w_c[k];
  for (auto& [id, li] : info_) li.Xw = pb.points[point_of_id[id]];
  // the landmarks still tracked take the refined positions
  for (auto& l : landmarks_) {
    const auto it = point_of_id.find(l.id);
    if (it != point_of_id.end()) l.Xw = pb.points[it->second];
  }
  r->ba = true;
  r->ba_frames = static_cast<int>(used.size()), r->ba_points = static_cast<int>(pb.points.size());
  r->ba_iterations = s.iterations, r->ba_outliers = s.outliers, r->ba_ms = s.ms;
  r->ba_rms_before_px = s.initial_rms_px, r->ba_rms_after_px = s.final_rms_px;
  r->ba_moved_m = (win_.back().T_w_c.translation() - before.translation()).norm();
  return win_.back().T_w_c;
}

double rotation_error_deg(const Mat3& R, const Mat3& R_true) {
  return Eigen::AngleAxisd(R.transpose() * R_true).angle() * 180.0 / M_PI;
}

std::vector<std::pair<int, int>> unique_matches(const std::vector<std::vector<cv::DMatch>>& knn, int n_train,
                                                float max_dist, float ratio) {
  std::vector<int> query_of(static_cast<size_t>(n_train), -1);
  std::vector<float> dist_of(static_cast<size_t>(n_train), 0.f);
  for (const auto& k : knn) {
    if (k.empty() || k[0].distance > max_dist || (k.size() > 1 && k[0].distance > ratio * k[1].distance)) continue;
    const int t = k[0].trainIdx;
    if (t < 0 || t >= n_train) continue;
    if (query_of[t] < 0 || k[0].distance < dist_of[t]) query_of[t] = k[0].queryIdx, dist_of[t] = k[0].distance;
  }
  std::vector<std::pair<int, int>> out;
  for (int t = 0; t < n_train; ++t)
    if (query_of[t] >= 0) out.emplace_back(query_of[t], t);
  std::sort(out.begin(), out.end());
  return out;
}

}  // namespace learn_slam::vo
