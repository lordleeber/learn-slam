// two_view.cpp — two-view geometry on real images and degenerate synthetic scenes (step-9).
#include "learn_slam/two_view.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/features2d.hpp>
#include <limits>
#include <random>
#include <stdexcept>

namespace learn_slam::vision {

namespace {
struct Features {
  std::vector<cv::KeyPoint> kp;
  cv::Mat desc;
};
Features orb(const cv::Mat& g) {
  Features f;
  cv::Ptr<cv::ORB> o = cv::ORB::create(2000);
  o->detectAndCompute(g, cv::noArray(), f.kp, f.desc);
  return f;
}
// Lowe's ratio test plus a mutual check: index pairs (query in a, train in b)
std::vector<std::pair<int, int>> match(const Features& a, const Features& b) {
  std::vector<std::pair<int, int>> out;
  if (a.desc.empty() || b.desc.empty()) return out;
  cv::BFMatcher m(cv::NORM_HAMMING);
  std::vector<std::vector<cv::DMatch>> ab, ba;
  m.knnMatch(a.desc, b.desc, ab, 2);
  m.knnMatch(b.desc, a.desc, ba, 1);
  for (const auto& k : ab) {
    if (k.size() < 2 || k[0].distance > 0.8f * k[1].distance) continue;
    const int qi = k[0].queryIdx, ti = k[0].trainIdx;
    if (ba[ti].empty() || ba[ti][0].trainIdx != qi) continue;
    out.emplace_back(qi, ti);
  }
  return out;
}
Mat3 to_eigen(const cv::Mat& m) {
  Mat3 r;
  cv::cv2eigen(m, r);
  return r;
}
Vec3 to_eigen3(const cv::Mat& m) {
  Vec3 r;
  cv::cv2eigen(m, r);
  return r;
}
}  // namespace

TwoView two_view(const cv::Mat& g1, const cv::Mat& g2, const cv::Mat& g3, const Camera& cam) {
  TwoView r;
  const Features f1 = orb(g1), f2 = orb(g2), f3 = orb(g3);
  r.keypoints1 = static_cast<int>(f1.kp.size()), r.keypoints2 = static_cast<int>(f2.kp.size());
  // undistorted normalized coordinates, by hand (camera.cpp); a keypoint
  // with no undistorted point (NaN) is dropped
  std::vector<std::pair<int, int>> m12;
  std::vector<cv::Point2d> a, b;
  for (const auto& [i, j] : match(f1, f2)) {
    const Vec2 p = undistort(cam, Vec2(f1.kp[i].pt.x, f1.kp[i].pt.y)), q = undistort(cam, Vec2(f2.kp[j].pt.x, f2.kp[j].pt.y));
    if (!p.allFinite() || !q.allFinite()) continue;
    m12.emplace_back(i, j);
    a.emplace_back(p.x(), p.y());
    b.emplace_back(q.x(), q.y());
  }
  r.matches = static_cast<int>(m12.size());
  if (r.matches < 15) throw std::runtime_error("two_view: only " + std::to_string(r.matches) + " matches");
  // RANSAC threshold 1 px, in normalized units
  const double thr = 1.0 / std::max(cam.fx, cam.fy);
  cv::Mat mask;
  // MAGSAC++ (OpenCV's USAC): on MH_01 it halves plain RANSAC's direction
  // error (docs/baseline.md step-9)
  const cv::Mat E = cv::findEssentialMat(a, b, 1.0, cv::Point2d(0, 0), cv::USAC_MAGSAC, 0.999, thr, mask);
  // several solutions come stacked (3k x 3); the first is the best
  if (E.rows < 3 || E.rows % 3 != 0) throw std::runtime_error("two_view: no essential matrix");
  cv::Mat R, t;
  cv::recoverPose(E.rowRange(0, 3), a, b, R, t, 1.0, cv::Point2d(0, 0), mask);  // mask: inliers in front of both
  r.R_ransac = to_eigen(R), r.t_ransac = to_eigen3(t).normalized();
  r.inliers = cv::countNonZero(mask);
  if (r.inliers < 5) throw std::runtime_error("two_view: only " + std::to_string(r.inliers) + " inliers");
  {  // the minimal-sample model, polished on all its inliers
    std::vector<Vec2> ia, ib;
    for (int k = 0; k < mask.rows; ++k)
      if (mask.at<uchar>(k)) ia.emplace_back(a[k].x, a[k].y), ib.emplace_back(b[k].x, b[k].y);
    r.R = r.R_ransac, r.t = r.t_ransac;
    refine_relative_pose(&r.R, &r.t, ia, ib);
  }

  // triangulate the inliers by hand, check against OpenCV, keep points in front of both
  Mat34 P1 = Mat34::Zero(), P2;
  P1.leftCols<3>().setIdentity();
  P2 << r.R, r.t;
  cv::Mat cP1, cP2;
  cv::eigen2cv(P1, cP1);
  cv::eigen2cv(P2, cP2);
  std::vector<cv::Point2d> ia, ib;
  std::vector<int> idx2;  // keypoint in frame 2 of every inlier
  for (int k = 0; k < mask.rows; ++k)
    if (mask.at<uchar>(k)) ia.push_back(a[k]), ib.push_back(b[k]), idx2.push_back(m12[k].second);
  cv::Mat X4;
  if (!ia.empty()) cv::triangulatePoints(cP1, cP2, ia, ib, X4);
  X4.convertTo(X4, CV_64F);
  std::vector<int> point_kp2;
  for (size_t k = 0; k < ia.size(); ++k) {
    const Vec3 X = triangulate_dlt(P1, P2, Vec2(ia[k].x, ia[k].y), Vec2(ib[k].x, ib[k].y));
    const Vec3 ref(X4.at<double>(0, k) / X4.at<double>(3, k), X4.at<double>(1, k) / X4.at<double>(3, k),
                   X4.at<double>(2, k) / X4.at<double>(3, k));
    if (X.z() > 0 && ref.z() > 0) r.dlt_vs_opencv = std::max(r.dlt_vs_opencv, (X - ref).norm() / X.z());
    const Vec3 X2 = r.R * X + r.t;
    if (X.z() > 0 && X2.z() > 0 && X.z() < 200) r.points.push_back(X), point_kp2.push_back(idx2[k]);
  }

  // PnP: frame 3 against the triangulated points, through frame 2's descriptors
  if (r.points.size() >= 6) {
    Features p2;
    for (int k : point_kp2) p2.kp.push_back(f2.kp[k]);
    p2.desc = cv::Mat(static_cast<int>(point_kp2.size()), f2.desc.cols, f2.desc.type());
    for (size_t k = 0; k < point_kp2.size(); ++k) f2.desc.row(point_kp2[k]).copyTo(p2.desc.row(static_cast<int>(k)));
    const auto m23 = match(p2, f3);
    r.pnp_matches = static_cast<int>(m23.size());
    std::vector<cv::Point3d> obj;
    std::vector<cv::Point2d> img;
    for (const auto& [i, j] : m23) {
      const Vec2 q = undistort(cam, Vec2(f3.kp[j].pt.x, f3.kp[j].pt.y));
      if (!q.allFinite()) continue;
      obj.emplace_back(r.points[i].x(), r.points[i].y(), r.points[i].z());
      img.emplace_back(q.x(), q.y());
    }
    if (obj.size() >= 6) {
      cv::Mat rvec, tvec, inl;
      const cv::Mat I = cv::Mat::eye(3, 3, CV_64F);
      if (cv::solvePnPRansac(obj, img, I, cv::noArray(), rvec, tvec, false, 200, static_cast<float>(2 * thr), 0.999,
                             inl, cv::SOLVEPNP_EPNP)) {
        cv::Mat Rm;
        cv::Rodrigues(rvec, Rm);
        r.R13 = to_eigen(Rm), r.t13 = to_eigen3(tvec);
        r.pnp_inliers = inl.rows;
        r.pnp_ok = true;
      }
    }
  }
  return r;
}

const char* scene_name(Scene s) {
  switch (s) {
    case Scene::General: return "general";
    case Scene::PureRotation: return "pure_rotation";
    case Scene::Planar: return "planar";
  }
  return "?";
}

Degeneracy degeneracy(Scene s, int n, double noise_px, std::uint32_t seed, const Camera& cam) {
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(-1, 1);
  std::normal_distribution<double> noise(0, noise_px);
  const Mat3 R = Eigen::AngleAxisd(10 * M_PI / 180, Vec3(0.2, 1, 0.1).normalized()).toRotationMatrix();
  const Vec3 t = s == Scene::PureRotation ? Vec3::Zero() : Vec3(0.5, 0.05, 0.1);
  const Mat3 Km = K(cam);
  Degeneracy d;
  d.scene = s;
  std::vector<cv::Point2d> px1, px2, n1, n2;
  std::vector<Vec2> e1, e2;
  while (static_cast<int>(px1.size()) < n) {
    const Vec3 X = s == Scene::Planar ? Vec3(3 * u(rng), 2 * u(rng), 6.0) : Vec3(3 * u(rng), 2 * u(rng), 6 + 2 * u(rng));
    const Vec3 X2 = R * X + t;
    const Vec2 a = (Km * X).hnormalized() + Vec2(noise(rng), noise(rng));
    const Vec2 b = (Km * X2).hnormalized() + Vec2(noise(rng), noise(rng));
    if (a.x() < 0 || a.x() > 2 * cam.cx || a.y() < 0 || a.y() > 2 * cam.cy) continue;
    if (b.x() < 0 || b.x() > 2 * cam.cx || b.y() < 0 || b.y() > 2 * cam.cy) continue;
    px1.emplace_back(a.x(), a.y()), px2.emplace_back(b.x(), b.y());
    const Vec2 na = (Km.inverse() * a.homogeneous()).hnormalized(), nb = (Km.inverse() * b.homogeneous()).hnormalized();
    n1.emplace_back(na.x(), na.y()), n2.emplace_back(nb.x(), nb.y());
    e1.push_back(na), e2.push_back(nb);
  }
  d.points = n;
  const double thr = 1.0 / cam.fx;
  auto evaluate = [&](const cv::Mat& E, cv::Mat mask, ModelResult* m) {
    if (E.rows < 3 || E.cols != 3) {  // the solver found no model: a failure, not an exception
      m->inliers = 0;
      m->rotation_error_deg = m->direction_error_deg = std::numeric_limits<double>::infinity();
      return;
    }
    cv::Mat Rr, tr;
    m->inliers = cv::recoverPose(E, n1, n2, Rr, tr, 1.0, cv::Point2d(0, 0), mask);
    m->rotation_error_deg = rotation_error_deg(to_eigen(Rr), R);
    m->direction_error_deg = direction_error_deg(to_eigen3(tr), t);  // NaN when t = 0
  };
  {
    cv::Mat mask;
    const cv::Mat E = cv::findEssentialMat(n1, n2, 1.0, cv::Point2d(0, 0), cv::RANSAC, 0.999, thr, mask);
    evaluate(E.rows >= 3 ? E.rowRange(0, 3) : E, mask, &d.essential5);
  }
  {
    const EightPoint e = eight_point(e1, e2);
    d.eight_singular_values = e.singular_values;
    cv::Mat E;
    cv::eigen2cv(e.F, E);
    evaluate(E, cv::Mat::ones(n, 1, CV_8U), &d.eight);
  }
  {
    const cv::Mat H = cv::findHomography(px1, px2, 0);  // least squares on every point
    Mat3 He;
    cv::cv2eigen(H, He);
    double sq = 0;
    for (int i = 0; i < n; ++i) {
      const Vec2 p = (He * Vec2(px1[i].x, px1[i].y).homogeneous()).hnormalized();
      sq += (p - Vec2(px2[i].x, px2[i].y)).squaredNorm();
    }
    d.homography_rms_px = std::sqrt(sq / n);
    // pure rotation: H = K R K^-1 up to scale; the nearest rotation to K^-1 H K
    Mat3 M = Km.inverse() * He * Km;
    M /= std::cbrt(M.determinant());
    Eigen::JacobiSVD<Mat3> svd(M, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Mat3 Rh = svd.matrixU() * svd.matrixV().transpose();
    if (Rh.determinant() < 0) Rh = -Rh;
    d.homography_rotation_error_deg = rotation_error_deg(Rh, R);
    // the plane case: H = K (R + t n^T / d) K^-1 has up to four (R, t, n);
    // keep those with every point in front (n . m > 0), report the closest
    std::vector<cv::Mat> Rs, ts, ns;
    cv::Mat Kc;
    cv::eigen2cv(Km, Kc);
    cv::decomposeHomographyMat(H, Kc, Rs, ts, ns);
    std::vector<int> keep;
    std::vector<cv::Point2f> f1(n1.begin(), n1.end()), f2(n2.begin(), n2.end());  // it wants CV_32FC2
    cv::filterHomographyDecompByVisibleRefpoints(Rs, ns, f1, f2, keep);
    d.homography_candidates = static_cast<int>(keep.size());
    d.homography_decomp_rotation_error_deg = d.homography_decomp_direction_error_deg = std::nan("");
    for (int k : keep) {
      const double re = rotation_error_deg(to_eigen(Rs[k]), R), te = direction_error_deg(to_eigen3(ts[k]), t);
      if (std::isnan(d.homography_decomp_rotation_error_deg) || re < d.homography_decomp_rotation_error_deg) {
        d.homography_decomp_rotation_error_deg = re;
        d.homography_decomp_direction_error_deg = te;
      }
    }
  }
  return d;
}

}  // namespace learn_slam::vision
