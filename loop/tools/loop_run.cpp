// loop_run — step-14: the stereo VO (vo.hpp, with step-13's local BA if
// asked) over one EuRoC sequence, bag-of-words loop detection at every
// keyframe (loop.hpp), then a pose graph over the keyframes and every frame
// moved with its keyframe. Writes into OUT_DIR:
//   traj_vo.tum, traj_loop.tum            every frame, before / after the pose graph
//   keyframes_vo.tum, keyframes_loop.tum  the keyframes, before / after
//   loops.csv                             one row per accepted loop
//   map.bin                               the keyframes with corrected poses (reloc_run)
// and a JSON summary on stdout. The loops are found online (each keyframe
// against the older ones); the correction is applied once, at the end.
//
// Usage: loop_run --seq DIR --frontend orb|klt --vocab ORBvoc.txt --out-dir DIR
//                 [--seed S] [--max-frames N] [--ba-window W] [--ba-max-frames N]
//                 [--min-gap-s S] [--min-inliers N] [--consistency N] [--max-depth-m M]
// Exit: 0 ran, 1 bad input, 2 usage error.
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>

#include "common.hpp"
#include "learn_slam/loop.hpp"
#include "seq.hpp"

using namespace learn_slam;
using json::num;
using json::str;

namespace {
const char* kUsage =
    "loop_run --seq DIR --frontend orb|klt --vocab ORBvoc.txt --out-dir DIR [--seed S] [--max-frames N] "
    "[--ba-window W] [--ba-max-frames N] [--min-gap-s S] [--min-inliers N] [--consistency N] [--max-depth-m M] "
    "(S and M whole numbers)";
double ms_since(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}
}  // namespace

int main(int argc, char** argv) {
  std::string seq, fe, vocab, out;
  long seed = 0, max_frames = 0, ba_window = 0, ba_max_frames = 0, min_gap = 20, min_inliers = 50, consistency = 2, max_depth = 8;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (i + 1 >= argc) tool::usage("loop_run", "missing value for " + a, kUsage);
    const std::string v = argv[++i];
    if (a == "--seq") seq = v;
    else if (a == "--frontend") fe = v;
    else if (a == "--vocab") vocab = v;
    else if (a == "--out-dir") out = v;
    else if (a == "--seed") seed = tool::parse_int("loop_run", kUsage, v, 0, 1000000);
    else if (a == "--max-frames") max_frames = tool::parse_int("loop_run", kUsage, v, 1, 100000000);
    else if (a == "--ba-window") ba_window = tool::parse_int("loop_run", kUsage, v, 0, 100);
    else if (a == "--ba-max-frames") ba_max_frames = tool::parse_int("loop_run", kUsage, v, 0, 100000);
    else if (a == "--min-gap-s") min_gap = tool::parse_int("loop_run", kUsage, v, 1, 100000);
    else if (a == "--min-inliers") min_inliers = tool::parse_int("loop_run", kUsage, v, 6, 100000);
    else if (a == "--max-depth-m") max_depth = tool::parse_int("loop_run", kUsage, v, 0, 1000);
    else if (a == "--consistency") consistency = tool::parse_int("loop_run", kUsage, v, 1, 100);
    else tool::usage("loop_run", "unknown option " + a, kUsage);
  }
  if (seq.empty() || fe.empty() || vocab.empty() || out.empty())
    tool::usage("loop_run", "--seq, --frontend, --vocab and --out-dir are required", kUsage);
  vo::Frontend frontend;
  if (!vo::parse_frontend(fe, &frontend)) tool::usage("loop_run", "--frontend must be orb or klt: " + fe, kUsage);
  try {
    const auto t_start = std::chrono::steady_clock::now();
    const tool::StereoSequence s = tool::read_stereo_sequence(seq, static_cast<size_t>(max_frames));
    std::filesystem::create_directories(out);
    auto t0 = std::chrono::steady_clock::now();
    const auto voc = loop::load_vocabulary(vocab);
    const double vocab_ms = ms_since(t0);
    vo::Options vopt;
    vopt.seed = static_cast<unsigned>(seed);
    vopt.ba_window = static_cast<int>(ba_window);
    vopt.ba_max_frames = static_cast<int>(ba_max_frames);
    vo::Tracker tr(frontend, s.rig, vopt);
    loop::Options lopt;
    lopt.min_gap_s = static_cast<double>(min_gap);
    lopt.min_inliers = static_cast<int>(min_inliers);
    lopt.consistency = static_cast<int>(consistency);
    lopt.max_depth_m = static_cast<double>(max_depth);
    loop::LoopDetector det(voc, s.rig, lopt);
    vo::Options orb_opt;  // the loop features: ORB, whatever the tracker uses
    std::vector<Eigen::Isometry3d> frames, kf_vo;
    std::vector<int> keyframe_of;
    std::vector<loop::Loop> loops;
    std::vector<double> loop_ms, vo_ms;
    size_t lost = 0;
    for (size_t i = 0; i < s.t.size(); ++i) {
      cv::Mat l, r;
      s.read(i, &l, &r);
      t0 = std::chrono::steady_clock::now();
      const vo::FrameResult fr = tr.process(s.t[i], l, r);
      vo_ms.push_back(ms_since(t0));
      lost += fr.lost;
      frames.push_back(fr.T_w_c);
      if (fr.keyframe) {
        t0 = std::chrono::steady_clock::now();
        const vo::StereoFeatures f = vo::stereo_points(vo::Frontend::Orb, l, r, s.rig, orb_opt);
        auto found = det.process(loop::make_keyframe(*voc, f, static_cast<int>(kf_vo.size()), s.t[i], fr.T_w_c));
        loop_ms.push_back(ms_since(t0));
        if (found) loops.push_back(*found);
        kf_vo.push_back(fr.T_w_c);
      }
      // a keyframe frame is its own keyframe; any other frame was tracked from the last one
      keyframe_of.push_back(static_cast<int>(kf_vo.size()) - 1);
    }
    t0 = std::chrono::steady_clock::now();
    const loop::GraphResult g = loop::optimize_pose_graph(kf_vo, loops);
    const double graph_ms = ms_since(t0);
    const std::vector<Eigen::Isometry3d> corrected = loop::correct_frames(frames, keyframe_of, kf_vo, g.T_w_c);
    auto write = [&](const std::string& name, const std::vector<std::int64_t>& t, const std::vector<Eigen::Isometry3d>& T) {
      std::ofstream f(out + "/" + name);
      for (size_t i = 0; i < T.size(); ++i) f << tool::tum(t[i], T[i]);
      if (!f) throw std::runtime_error("cannot write " + out + "/" + name);
    };
    std::vector<std::int64_t> t_kf;
    for (const auto& k : det.keyframes()) t_kf.push_back(k.t);
    write("traj_vo.tum", s.t, frames);
    write("traj_loop.tum", s.t, corrected);
    write("keyframes_vo.tum", t_kf, kf_vo);
    write("keyframes_loop.tum", t_kf, g.T_w_c);
    {
      std::ofstream f(out + "/loops.csv");
      f << "query,match,t_query,t_match,score,matches,inliers,tx,ty,tz,qx,qy,qz,qw\n";
      for (const auto& lp : loops) {
        const Eigen::Quaterniond q(lp.T_match_query.rotation());
        const Eigen::Vector3d p = lp.T_match_query.translation();
        f << lp.query << ',' << lp.match << ',' << tool::stamp(lp.t_query) << ',' << tool::stamp(lp.t_match) << ','
          << num(lp.score) << ',' << lp.matches << ',' << lp.inliers << ',' << num(p.x()) << ',' << num(p.y()) << ','
          << num(p.z()) << ',' << num(q.x()) << ',' << num(q.y()) << ',' << num(q.z()) << ',' << num(q.w()) << '\n';
      }
      if (!f) throw std::runtime_error("cannot write loops.csv");
    }
    std::vector<loop::Keyframe> map = det.keyframes();
    for (size_t k = 0; k < map.size(); ++k) map[k].T_w_c = g.T_w_c[k];
    loop::save_map(out + "/map.bin", map);
    std::cout << "{\"tool\": \"loop_run\", \"seq\": " << str(seq) << ", \"frontend\": " << str(fe) << ", \"seed\": " << seed
              << ", \"frames\": " << s.t.size() << ", \"lost\": " << lost << ", \"keyframes\": " << kf_vo.size()
              << ", \"ba_window\": " << ba_window << ", \"ba_max_frames\": " << ba_max_frames
              << ", \"min_gap_s\": " << min_gap << ", \"min_inliers\": " << min_inliers << ", \"consistency\": " << consistency << ", \"max_depth_m\": " << max_depth
              << ", \"loops\": " << loops.size() << ", \"queries\": " << det.queries << ", \"checked\": " << det.checked
              << ", \"verified\": " << det.verified << ", \"inconsistent\": " << det.inconsistent
              << ", \"graph\": {\"initial_error\": " << num(g.initial_error) << ", \"final_error\": " << num(g.final_error)
              << ", \"iterations\": " << g.iterations << ", \"ms\": " << num(graph_ms) << "}"
              << ", \"vocab_load_ms\": " << num(vocab_ms) << ", \"vo_ms_per_frame\": " << tool::stats_json(tool::stats(vo_ms))
              << ", \"loop_ms_per_keyframe\": " << tool::stats_json(tool::stats(loop_ms))
              << ", \"total_s\": " << num(ms_since(t_start) / 1000) << ", \"out_dir\": " << str(out) << "}\n";
  } catch (const std::exception& e) {
    std::cerr << "loop_run: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
