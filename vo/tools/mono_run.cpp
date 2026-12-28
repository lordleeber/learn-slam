// mono_run — step-12: run the monocular VO (mono.hpp) over one EuRoC
// sequence on the rectified LEFT camera alone and write its trajectory (the
// rectified left camera, the same frame as vo_run) as TUM, plus a JSON
// summary on stdout.
//
// Usage: mono_run --seq DIR --out TRAJ.tum [--seed S] [--max-frames N]
//   The scale is arbitrary (median depth of the first points = 1): evaluate
//   with Sim(3) alignment. When tracking is lost the tracker initialises
//   again with a new scale and world, a new segment: TRAJ.tum holds the
//   longest segment only (the others cannot share one Sim(3) alignment);
//   the summary lists every segment. A segment's poses start at its
//   initialisation frame; its reference frame (the world) is written too.
// Exit: 0 ran (lost frames and segments are data), 1 bad input, 2 usage error.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "common.hpp"
#include "learn_slam/euroc.hpp"
#include "learn_slam/mono.hpp"

using namespace learn_slam;
using namespace learn_slam::vision;
using json::num;
using json::str;

namespace {
const char* kUsage = "mono_run --seq DIR --out TRAJ.tum [--seed S] [--max-frames N]";
std::string stamp(std::int64_t t) {
  char b[40];
  std::snprintf(b, sizeof b, "%lld.%09lld", static_cast<long long>(t / 1000000000), static_cast<long long>(t % 1000000000));
  return b;
}
struct Pose {
  std::int64_t t;
  Eigen::Isometry3d T;
};
}  // namespace

int main(int argc, char** argv) {
  std::string seq, out;
  long seed = 0, max_frames = 0;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (i + 1 >= argc) tool::usage("mono_run", "missing value for " + a, kUsage);
    const std::string v = argv[++i];
    if (a == "--seq") seq = v;
    else if (a == "--out") out = v;
    else if (a == "--seed") seed = tool::parse_int("mono_run", kUsage, v, 0, 1000000);
    else if (a == "--max-frames") max_frames = tool::parse_int("mono_run", kUsage, v, 1, 100000000);
    else tool::usage("mono_run", "unknown option " + a, kUsage);
  }
  if (seq.empty() || out.empty()) tool::usage("mono_run", "--seq and --out are required", kUsage);
  try {
    const std::string c0 = seq + "/mav0/cam0", c1 = seq + "/mav0/cam1";
    const Sensor s0 = read_camera_yaml(c0 + "/sensor.yaml"), s1 = read_camera_yaml(c1 + "/sensor.yaml");
    if (s0.width != s1.width || s0.height != s1.height) throw std::runtime_error("cam0 and cam1 differ in size");
    auto l0 = read_image_list(c0 + "/data.csv");
    if (l0.size() < 2) throw std::runtime_error("fewer than 2 images in cam0");
    if (max_frames > 0 && l0.size() > static_cast<size_t>(max_frames)) l0.resize(max_frames);
    // cam1 only for the rectification, so the frame is the one vo_run and
    // the ORB-SLAM3 stereo baseline use
    const vo::StereoRig rig = vo::make_rig(s0.camera, s1.camera, s1.T_BS.inverse() * s0.T_BS, s0.width, s0.height);
    vo::MonoOptions opt;
    opt.seed = static_cast<unsigned>(seed);
    vo::MonoTracker tr(rig, opt);
    std::map<int, std::vector<Pose>> seg;
    size_t lost = 0, kf = 0, posed = 0, frame = 0;
    long first_pose_frame = -1;
    std::vector<double> inl, ms;
    const cv::Mat none;
    for (const auto& im : l0) {
      const cv::Mat a = cv::imread(c0 + "/data/" + im.file, cv::IMREAD_GRAYSCALE);
      if (a.empty()) throw std::runtime_error("cannot read the image at t = " + std::to_string(im.t));
      const auto t0 = std::chrono::steady_clock::now();
      cv::Mat ar;
      cv::remap(a, ar, rig.map0x, rig.map0y, cv::INTER_LINEAR);  // the left camera only
      const vo::MonoFrame r = tr.process(im.t, ar);
      ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
      lost += r.lost, kf += r.keyframe;  // lost FRAMES, as vo_run counts them
      if (r.has_pose || r.lost) {
        if (!r.initialised_here) inl.push_back(r.inliers);  // lost frames too: the fewest is then < 20
      }
      if (r.has_pose) {
        ++posed;
        if (first_pose_frame < 0) first_pose_frame = static_cast<long>(frame);
        if (r.initialised_here) seg[r.segment].push_back({tr.segment_start(r.segment), Eigen::Isometry3d::Identity()});
        seg[r.segment].push_back({r.t, r.T_w_c});
      }
      ++frame;
    }
    int best = -1;
    for (const auto& [k, v] : seg)
      if (best < 0 || v.size() > seg[best].size()) best = k;
    std::ofstream f(out);
    if (!f) throw std::runtime_error("cannot write " + out);
    if (best >= 0)
      for (const Pose& p : seg[best]) {
        const Eigen::Quaterniond q(p.T.rotation());
        const Vec3 x = p.T.translation();
        char line[200];
        std::snprintf(line, sizeof line, " %.9f %.9f %.9f %.12f %.12f %.12f %.12f\n", x.x(), x.y(), x.z(), q.x(), q.y(),
                      q.z(), q.w());
        f << stamp(p.t) << line;
      }
    f.close();
    if (!f) throw std::runtime_error("write failed: " + out);
    std::string segs = "[";
    for (const auto& [k, v] : seg)
      segs += std::string(segs.size() > 1 ? ", " : "") + "{\"segment\": " + std::to_string(k) +
              ", \"reference_t\": " + std::to_string(v.front().t) + ", \"poses\": " + std::to_string(v.size()) +
              ", \"last_t\": " + std::to_string(v.back().t) + "}";
    segs += "]";
    std::cout << "{\"tool\": \"mono_run\", \"seq\": " << str(seq) << ", \"frontend\": \"mono\", \"seed\": " << seed
              << ", \"frames\": " << l0.size() << ", \"posed_frames\": " << posed
              << ", \"first_pose_frame\": " << first_pose_frame << ", \"lost\": " << lost
              << ", \"segments\": " << segs << ", \"written_segment\": " << best
              << ", \"written_poses\": " << (best >= 0 ? seg[best].size() : 0) << ", \"keyframes\": " << kf
              << ", \"inliers\": " << tool::stats_json(tool::stats(inl))
              << ", \"inliers_min\": " << (inl.empty() ? std::string("null") : num(*std::min_element(inl.begin(), inl.end())))
              << ", \"ms_per_frame\": " << tool::stats_json(tool::stats(ms)) << ", \"out\": " << str(out) << "}\n";
  } catch (const std::exception& e) {
    std::cerr << "mono_run: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
