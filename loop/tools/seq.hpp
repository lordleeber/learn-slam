// seq.hpp — an EuRoC stereo sequence for the step-14 tools: the rig and the
// image pairs with equal timestamps (as vo/tools/vo_run.cpp reads them).
#pragma once
#include <opencv2/imgcodecs.hpp>
#include <stdexcept>
#include <string>
#include <vector>

#include "learn_slam/euroc.hpp"
#include "learn_slam/vo.hpp"

namespace learn_slam::tool {

struct StereoSequence {
  vo::StereoRig rig;
  std::vector<std::int64_t> t;
  std::vector<std::string> left, right;  // full paths
  size_t unpaired = 0;
  // rectified images of pair i
  void read(size_t i, cv::Mat* l, cv::Mat* r) const {
    const cv::Mat a = cv::imread(left[i], cv::IMREAD_GRAYSCALE), b = cv::imread(right[i], cv::IMREAD_GRAYSCALE);
    if (a.empty() || b.empty()) throw std::runtime_error("cannot read the images of pair " + std::to_string(i));
    vo::rectify(rig, a, b, l, r);
  }
};

inline StereoSequence read_stereo_sequence(const std::string& seq, size_t max_frames) {
  using namespace vision;
  const std::string c0 = seq + "/mav0/cam0", c1 = seq + "/mav0/cam1";
  const Sensor s0 = read_camera_yaml(c0 + "/sensor.yaml"), s1 = read_camera_yaml(c1 + "/sensor.yaml");
  const auto l0 = read_image_list(c0 + "/data.csv"), l1 = read_image_list(c1 + "/data.csv");
  if (s0.width != s1.width || s0.height != s1.height) throw std::runtime_error("cam0 and cam1 differ in size");
  StereoSequence s;
  s.rig = vo::make_rig(s0.camera, s1.camera, s1.T_BS.inverse() * s0.T_BS, s0.width, s0.height);
  for (size_t i = 0, j = 0; i < l0.size() && j < l1.size();) {
    if (l0[i].t == l1[j].t) {
      s.t.push_back(l0[i].t), s.left.push_back(c0 + "/data/" + l0[i].file), s.right.push_back(c1 + "/data/" + l1[j].file);
      ++i, ++j;
    } else if (l0[i].t < l1[j].t) {
      ++i;
    } else {
      ++j;
    }
  }
  if (s.t.size() < 2) throw std::runtime_error("fewer than 2 stereo pairs with equal timestamps");
  s.unpaired = l0.size() + l1.size() - 2 * s.t.size();
  if (max_frames > 0 && s.t.size() > max_frames) s.t.resize(max_frames), s.left.resize(max_frames), s.right.resize(max_frames);
  return s;
}

inline std::string stamp(std::int64_t t) {
  char b[40];
  std::snprintf(b, sizeof b, "%lld.%09lld", static_cast<long long>(t / 1000000000), static_cast<long long>(t % 1000000000));
  return b;
}
inline std::string tum(std::int64_t t, const Eigen::Isometry3d& T) {
  const Eigen::Quaterniond q(T.rotation());
  const Eigen::Vector3d p = T.translation();
  char line[220];
  std::snprintf(line, sizeof line, "%s %.9f %.9f %.9f %.12f %.12f %.12f %.12f\n", stamp(t).c_str(), p.x(), p.y(), p.z(),
                q.x(), q.y(), q.z(), q.w());
  return line;
}

}  // namespace learn_slam::tool
