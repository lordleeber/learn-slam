// vo_run — step-11: run the stereo VO (vo.hpp) over one EuRoC sequence and
// write the trajectory of the RECTIFIED left camera (cam0's centre, axes
// rotated by cv::stereoRectify's R1, the frame ORB-SLAM3 stereo saves and
// tools/euroc_cam_gt.py --rectify-with cam1 writes) as TUM, plus a JSON
// summary on stdout.
//
// Usage: vo_run --seq DIR --frontend orb|klt --out TRAJ.tum [--seed S] [--max-frames N] [--ba-window W]
//   --ba-window W: step-13 local bundle adjustment over the last W keyframe
//   spans, run whenever a keyframe is made (default 0: off, the step-11 VO)
//   DIR: an EuRoC sequence (e.g. datasets/euroc/MH_01_easy), its mav0/cam0 and cam1
//   The world frame is the first frame's rectified left camera; the
//   evaluation aligns it to the ground truth (SE(3)).
// Exit: 0 ran (lost frames are data, counted in the summary), 1 bad input,
//       2 usage error.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <opencv2/imgcodecs.hpp>

#include "common.hpp"
#include "learn_slam/euroc.hpp"
#include "learn_slam/vo.hpp"

using namespace learn_slam;
using namespace learn_slam::vision;
using json::num;
using json::str;

namespace {
const char* kUsage = "vo_run --seq DIR --frontend orb|klt --out TRAJ.tum [--seed S] [--max-frames N] [--ba-window W]";
std::string stamp(std::int64_t t) {
  char b[40];
  std::snprintf(b, sizeof b, "%lld.%09lld", static_cast<long long>(t / 1000000000), static_cast<long long>(t % 1000000000));
  return b;
}
}  // namespace

int main(int argc, char** argv) {
  std::string seq, out, fe;
  long seed = 0, max_frames = 0, ba_window = 0;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (i + 1 >= argc) tool::usage("vo_run", "missing value for " + a, kUsage);
    const std::string v = argv[++i];
    if (a == "--seq") seq = v;
    else if (a == "--out") out = v;
    else if (a == "--frontend") fe = v;
    else if (a == "--seed") seed = tool::parse_int("vo_run", kUsage, v, 0, 1000000);
    else if (a == "--max-frames") max_frames = tool::parse_int("vo_run", kUsage, v, 1, 100000000);
    else if (a == "--ba-window") ba_window = tool::parse_int("vo_run", kUsage, v, 0, 100);
    else tool::usage("vo_run", "unknown option " + a, kUsage);
  }
  if (seq.empty() || out.empty() || fe.empty()) tool::usage("vo_run", "--seq, --frontend and --out are required", kUsage);
  vo::Frontend frontend;
  if (!vo::parse_frontend(fe, &frontend)) tool::usage("vo_run", "--frontend must be orb or klt: " + fe, kUsage);
  try {
    const std::string c0 = seq + "/mav0/cam0", c1 = seq + "/mav0/cam1";
    const Sensor s0 = read_camera_yaml(c0 + "/sensor.yaml"), s1 = read_camera_yaml(c1 + "/sensor.yaml");
    const auto l0 = read_image_list(c0 + "/data.csv"), l1 = read_image_list(c1 + "/data.csv");
    if (s0.width != s1.width || s0.height != s1.height) throw std::runtime_error("cam0 and cam1 differ in size");
    const vo::StereoRig rig = vo::make_rig(s0.camera, s1.camera, s1.T_BS.inverse() * s0.T_BS, s0.width, s0.height);
    // pair the two lists by timestamp; EuRoC triggers both cameras together
    std::vector<std::pair<size_t, size_t>> pairs;
    for (size_t i = 0, j = 0; i < l0.size() && j < l1.size();) {
      if (l0[i].t == l1[j].t) pairs.emplace_back(i++, j++);
      else if (l0[i].t < l1[j].t) ++i;
      else ++j;
    }
    if (pairs.size() < 2) throw std::runtime_error("fewer than 2 stereo pairs with equal timestamps");
    const size_t unpaired = l0.size() + l1.size() - 2 * pairs.size();
    if (max_frames > 0 && pairs.size() > static_cast<size_t>(max_frames)) pairs.resize(max_frames);
    vo::Options opt;
    opt.seed = static_cast<unsigned>(seed);
    opt.ba_window = static_cast<int>(ba_window);
    vo::Tracker tr(frontend, rig, opt);
    std::ofstream f(out);
    if (!f) throw std::runtime_error("cannot write " + out);
    size_t lost = 0, kf = 0, longest_lost = 0, run = 0;
    std::vector<double> inl, ms, ba_ms, ba_moved, ba_before, ba_after;
    size_t ba_runs = 0;
    std::int64_t first_lost = -1;
    size_t frame = 0;
    for (const auto& [i, j] : pairs) {
      const cv::Mat a = cv::imread(c0 + "/data/" + l0[i].file, cv::IMREAD_GRAYSCALE);
      const cv::Mat b = cv::imread(c1 + "/data/" + l1[j].file, cv::IMREAD_GRAYSCALE);
      if (a.empty() || b.empty()) throw std::runtime_error("cannot read the images at t = " + std::to_string(l0[i].t));
      const auto t0 = std::chrono::steady_clock::now();
      cv::Mat ar, br;
      vo::rectify(rig, a, b, &ar, &br);
      const vo::FrameResult r = tr.process(l0[i].t, ar, br);
      ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
      if (r.lost) {
        ++lost, ++run, longest_lost = std::max(longest_lost, run);
        if (first_lost < 0) first_lost = r.t;
      } else {
        run = 0;
      }
      kf += r.keyframe;
      if (r.ba) {
        ++ba_runs;
        ba_ms.push_back(r.ba_ms), ba_moved.push_back(r.ba_moved_m);
        ba_before.push_back(r.ba_rms_before_px), ba_after.push_back(r.ba_rms_after_px);
      }
      if (frame++ > 0) inl.push_back(r.inliers);  // the first frame has nothing to track
      const Eigen::Quaterniond q(r.T_w_c.rotation());
      const Vec3 p = r.T_w_c.translation();
      char line[200];
      std::snprintf(line, sizeof line, " %.9f %.9f %.9f %.12f %.12f %.12f %.12f\n", p.x(), p.y(), p.z(), q.x(), q.y(),
                    q.z(), q.w());
      f << stamp(r.t) << line;
    }
    f.close();
    if (!f) throw std::runtime_error("write failed: " + out);
    std::cout << "{\"tool\": \"vo_run\", \"seq\": " << str(seq) << ", \"frontend\": " << str(fe) << ", \"seed\": " << seed
              << ", \"frames\": " << pairs.size() << ", \"unpaired_images\": " << unpaired << ", \"lost\": " << lost
              << ", \"longest_lost_run\": " << longest_lost << ", \"first_lost_t\": " << first_lost
              << ", \"keyframes\": " << kf << ", \"inliers\": " << tool::stats_json(tool::stats(inl))
              << ", \"inliers_min\": " << (inl.empty() ? std::string("null") : num(*std::min_element(inl.begin(), inl.end())))
              << ", \"ms_per_frame\": " << tool::stats_json(tool::stats(ms)) << ", \"ba_window\": " << ba_window
              << ", \"ba\": {\"runs\": " << ba_runs << ", \"ms\": " << tool::stats_json(tool::stats(ba_ms))
              << ", \"moved_m\": " << tool::stats_json(tool::stats(ba_moved))
              << ", \"rms_before_px\": " << tool::stats_json(tool::stats(ba_before))
              << ", \"rms_after_px\": " << tool::stats_json(tool::stats(ba_after)) << "}"
              << ", \"rig\": {\"f\": " << num(rig.f)
              << ", \"cx\": " << num(rig.cx) << ", \"cy\": " << num(rig.cy) << ", \"baseline\": " << num(rig.baseline)
              << "}, \"out\": " << str(out) << "}\n";
  } catch (const std::exception& e) {
    std::cerr << "vo_run: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
