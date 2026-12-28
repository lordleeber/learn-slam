// reloc_run — step-14: relocalise the frames of one EuRoC sequence in a map
// saved by loop_run (another sequence of the same place). Every --every-th
// stereo pair: ORB stereo points, bag of words, the best map keyframes, PnP
// against their points in the map's world frame (loop.hpp relocalise).
// Writes OUT_DIR/reloc.csv (one row per tried frame) and OUT_DIR/reloc.tum
// (the frames that relocalised, the rectified left camera in the map's
// world), and a JSON summary on stdout: how long until the first success,
// counted from the first frame of the sequence (sequence time) and from the
// start of the program (wall time, the vocabulary and map loading included
// and also given apart), and the time per query.
//
// Usage: reloc_run --map map.bin --seq DIR --vocab ORBvoc.txt --out-dir DIR
//                  [--every N] [--max-frames N] [--min-inliers N]
// Exit: 0 ran (no success is data), 1 bad input, 2 usage error.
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
    "reloc_run --map map.bin --seq DIR --vocab ORBvoc.txt --out-dir DIR [--every N] [--max-frames N] [--min-inliers N]";
double ms_since(std::chrono::steady_clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}
}  // namespace

int main(int argc, char** argv) {
  std::string map_path, seq, vocab, out;
  long every = 1, max_frames = 0, min_inliers = 50;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (i + 1 >= argc) tool::usage("reloc_run", "missing value for " + a, kUsage);
    const std::string v = argv[++i];
    if (a == "--map") map_path = v;
    else if (a == "--seq") seq = v;
    else if (a == "--vocab") vocab = v;
    else if (a == "--out-dir") out = v;
    else if (a == "--every") every = tool::parse_int("reloc_run", kUsage, v, 1, 100000);
    else if (a == "--max-frames") max_frames = tool::parse_int("reloc_run", kUsage, v, 1, 100000000);
    else if (a == "--min-inliers") min_inliers = tool::parse_int("reloc_run", kUsage, v, 6, 100000);
    else tool::usage("reloc_run", "unknown option " + a, kUsage);
  }
  if (map_path.empty() || seq.empty() || vocab.empty() || out.empty())
    tool::usage("reloc_run", "--map, --seq, --vocab and --out-dir are required", kUsage);
  try {
    const auto t_start = std::chrono::steady_clock::now();
    const tool::StereoSequence s = tool::read_stereo_sequence(seq, static_cast<size_t>(max_frames));
    std::filesystem::create_directories(out);
    auto t0 = std::chrono::steady_clock::now();
    const auto voc = loop::load_vocabulary(vocab);
    const double vocab_ms = ms_since(t0);
    t0 = std::chrono::steady_clock::now();
    const std::vector<loop::Keyframe> map = loop::load_map(map_path, *voc);
    const double map_ms = ms_since(t0);
    if (map.empty()) throw std::runtime_error("the map has no keyframes: " + map_path);
    loop::Options o;
    o.min_inliers = static_cast<int>(min_inliers);
    vo::Options orb_opt;
    std::ofstream csv(out + "/reloc.csv"), tumf(out + "/reloc.tum");
    csv << "frame,t,ok,keyframe,score,matches,inliers,ms\n";
    std::vector<double> ms;
    size_t tried = 0, ok = 0;
    long first_frame = -1;
    double first_wall_s = NAN;
    for (size_t i = 0; i < s.t.size(); i += static_cast<size_t>(every)) {
      cv::Mat l, r;
      s.read(i, &l, &r);
      t0 = std::chrono::steady_clock::now();
      const vo::StereoFeatures f = vo::stereo_points(vo::Frontend::Orb, l, r, s.rig, orb_opt);
      const loop::Keyframe q = loop::make_keyframe(*voc, f, -1, s.t[i], Eigen::Isometry3d::Identity());
      const loop::Relocalisation rl = loop::relocalise(*voc, map, q, s.rig, o);
      ms.push_back(ms_since(t0));
      ++tried;
      csv << i << ',' << tool::stamp(s.t[i]) << ',' << rl.ok << ',' << rl.keyframe << ',' << num(rl.score) << ','
          << rl.matches << ',' << rl.inliers << ',' << num(ms.back()) << '\n';
      if (rl.ok) {
        ++ok;
        tumf << tool::tum(s.t[i], rl.T_w_c);
        if (first_frame < 0) first_frame = static_cast<long>(i), first_wall_s = ms_since(t_start) / 1000;
      }
    }
    csv.close(), tumf.close();
    if (!csv || !tumf) throw std::runtime_error("cannot write into " + out);
    const double first_t = first_frame < 0 ? NAN : static_cast<double>(s.t[first_frame] - s.t[0]) * 1e-9;
    std::cout << "{\"tool\": \"reloc_run\", \"map\": " << str(map_path) << ", \"seq\": " << str(seq)
              << ", \"map_keyframes\": " << map.size() << ", \"frames\": " << s.t.size() << ", \"every\": " << every
              << ", \"tried\": " << tried << ", \"ok\": " << ok << ", \"first_ok_frame\": " << first_frame
              << ", \"first_ok_seq_s\": " << num(first_t) << ", \"first_ok_wall_s\": " << num(first_wall_s)
              << ", \"vocab_load_ms\": " << num(vocab_ms) << ", \"map_load_ms\": " << num(map_ms)
              << ", \"ms_per_query\": " << tool::stats_json(tool::stats(ms)) << ", \"out_dir\": " << str(out) << "}\n";
  } catch (const std::exception& e) {
    std::cerr << "reloc_run: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
