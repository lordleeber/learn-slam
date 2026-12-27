// calib.cpp — checkerboard detection and calibration with OpenCV; errors by hand (step-9).
#include "learn_slam/calib.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

namespace learn_slam::vision {

std::vector<Vec3> board_points(const Checkerboard& b) {
  std::vector<Vec3> P;
  for (int r = 0; r < b.rows; ++r)
    for (int c = 0; c < b.cols; ++c) P.emplace_back(c * b.col_spacing, r * b.row_spacing, 0.0);
  return P;
}

bool detect_board(const cv::Mat& gray, const Checkerboard& b, Corners* corners) {
  std::vector<cv::Point2f> pts;
  const cv::Size pattern(b.cols, b.rows);
  const bool found = cv::findChessboardCorners(
      gray, pattern, pts, cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE | cv::CALIB_CB_FAST_CHECK);
  if (!found || static_cast<int>(pts.size()) != b.rows * b.cols) return false;
  cv::cornerSubPix(gray, pts, cv::Size(5, 5), cv::Size(-1, -1),
                   cv::TermCriteria(cv::TermCriteria::EPS | cv::TermCriteria::COUNT, 50, 1e-3));
  corners->clear();
  for (const auto& p : pts) corners->emplace_back(p.x, p.y);
  return true;
}

namespace {
std::vector<cv::Point3f> object(const Checkerboard& b) {
  std::vector<cv::Point3f> o;
  for (const Vec3& p : board_points(b)) o.emplace_back(p.x(), p.y(), p.z());
  return o;
}
std::vector<cv::Point2f> image(const Corners& c) {
  std::vector<cv::Point2f> v;
  for (const Vec2& p : c) v.emplace_back(p.x(), p.y());
  return v;
}
Eigen::Isometry3d pose(const cv::Mat& rvec, const cv::Mat& tvec) {
  cv::Mat R;
  cv::Rodrigues(rvec, R);
  Eigen::Matrix3d Re;
  Eigen::Vector3d te;
  cv::cv2eigen(R, Re);
  cv::cv2eigen(tvec, te);
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = Re;
  T.translation() = te;
  return T;
}
cv::Mat cvK(const Camera& c) { return (cv::Mat_<double>(3, 3) << c.fx, 0, c.cx, 0, c.fy, c.cy, 0, 0, 1); }
cv::Mat cvD(const Camera& c) { return (cv::Mat_<double>(1, 4) << c.k1, c.k2, c.p1, c.p2); }
}  // namespace

Calibration calibrate(const std::vector<Corners>& frames, const Checkerboard& b, int width, int height) {
  if (frames.size() < 3) throw std::invalid_argument("calibrate: needs at least 3 frames");
  std::vector<std::vector<cv::Point3f>> obj(frames.size(), object(b));
  std::vector<std::vector<cv::Point2f>> img;
  for (const Corners& f : frames) img.push_back(image(f));
  cv::Mat Kc, D;
  std::vector<cv::Mat> rvecs, tvecs;
  // k1, k2, p1, p2 only: the 4-coefficient model in EuRoC's sensor.yaml
  const double rms = cv::calibrateCamera(obj, img, cv::Size(width, height), Kc, D, rvecs, tvecs, cv::CALIB_FIX_K3,
                                         cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 200, 1e-12));
  Calibration cal;
  cal.rms_opencv = rms;
  cal.camera.fx = Kc.at<double>(0, 0), cal.camera.fy = Kc.at<double>(1, 1);
  cal.camera.cx = Kc.at<double>(0, 2), cal.camera.cy = Kc.at<double>(1, 2);
  cal.camera.k1 = D.at<double>(0), cal.camera.k2 = D.at<double>(1);
  cal.camera.p1 = D.at<double>(2), cal.camera.p2 = D.at<double>(3);
  for (size_t i = 0; i < frames.size(); ++i) cal.T_CB.push_back(pose(rvecs[i], tvecs[i]));
  return cal;
}

Eigen::Isometry3d board_pose(const Camera& c, const Checkerboard& b, const Corners& corners) {
  cv::Mat rvec, tvec;
  if (!cv::solvePnP(object(b), image(corners), cvK(c), cvD(c), rvec, tvec, false, cv::SOLVEPNP_ITERATIVE))
    throw std::runtime_error("board_pose: solvePnP failed");
  return pose(rvec, tvec);
}

std::vector<double> reprojection_errors(const Camera& c, const Checkerboard& b, const std::vector<Corners>& frames,
                                        const std::vector<Eigen::Isometry3d>& T_CB) {
  if (frames.size() != T_CB.size()) throw std::invalid_argument("reprojection_errors: one pose per frame");
  const std::vector<Vec3> P = board_points(b);
  std::vector<double> e;
  for (size_t i = 0; i < frames.size(); ++i) {
    if (frames[i].size() != P.size()) throw std::invalid_argument("reprojection_errors: corner count");
    for (size_t k = 0; k < P.size(); ++k) e.push_back((project(c, T_CB[i] * P[k]) - frames[i][k]).norm());
  }
  return e;
}

}  // namespace learn_slam::vision
