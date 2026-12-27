// degeneracy_run — step-9 acceptance: the synthetic general, pure-rotation and
// planar scenes, each model's error, over several seeds. JSON.
//
// Usage: degeneracy_run [--points N] [--noise PX] [--seeds S]
//   Camera: EuRoC cam0's intrinsics (no distortion). Defaults: 200 points,
//   0.5 px noise, seeds 1..50. A model "fails" a seed when its rotation error
//   is >= 1 deg or its direction error >= 5 deg (direction is skipped where
//   the true translation is zero).
#include "common.hpp"
#include "learn_slam/two_view.hpp"

using namespace learn_slam;
using namespace learn_slam::vision;
using json::num;
using json::str;

namespace {
const char* kUsage = "degeneracy_run [--points N] [--noise PX] [--seeds S]";
bool fails(double rot, double dir) { return !(rot < 1.0) || (!std::isnan(dir) && !(dir < 5.0)); }
}  // namespace

int main(int argc, char** argv) {
  long points = 200, seeds = 50;
  double noise = 0.5;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (i + 1 >= argc) tool::usage("degeneracy_run", "missing value for " + a, kUsage);
    const std::string v = argv[++i];
    if (a == "--points") points = tool::parse_int("degeneracy_run", kUsage, v, 8, 100000);
    else if (a == "--seeds") seeds = tool::parse_int("degeneracy_run", kUsage, v, 1, 100000);
    else if (a == "--noise") {
      try {
        size_t used = 0;
        noise = std::stod(v, &used);
        if (used != v.size() || !(noise >= 0)) throw std::invalid_argument(v);
      } catch (const std::exception&) {
        tool::usage("degeneracy_run", "not a non-negative number: " + v, kUsage);
      }
    } else tool::usage("degeneracy_run", "unknown option " + a, kUsage);
  }
  Camera cam;
  cam.fx = 458.654, cam.fy = 457.296, cam.cx = 367.215, cam.cy = 248.375;
  std::cout << "{\"points\": " << points << ", \"noise_px\": " << num(noise) << ", \"seeds\": " << seeds
            << ", \"scenes\": [";
  bool first = true;
  for (Scene s : {Scene::General, Scene::PureRotation, Scene::Planar}) {
    int f5 = 0, f8 = 0, fh = 0;
    std::vector<double> r5, d5, r8, d8, hrms, hrot, hdr, hdd, sv7;
    for (long seed = 1; seed <= seeds; ++seed) {
      const Degeneracy d = degeneracy(s, static_cast<int>(points), noise, static_cast<std::uint32_t>(seed), cam);
      f5 += fails(d.essential5.rotation_error_deg, d.essential5.direction_error_deg);
      f8 += fails(d.eight.rotation_error_deg, d.eight.direction_error_deg);
      // the homography as a model: pure rotation -> K^-1 H K; otherwise its decomposition
      const double hr = s == Scene::PureRotation ? d.homography_rotation_error_deg : d.homography_decomp_rotation_error_deg;
      const double hd = s == Scene::PureRotation ? NAN : d.homography_decomp_direction_error_deg;
      fh += std::isnan(hr) || fails(hr, hd);
      r5.push_back(d.essential5.rotation_error_deg), d5.push_back(d.essential5.direction_error_deg);
      r8.push_back(d.eight.rotation_error_deg), d8.push_back(d.eight.direction_error_deg);
      hrms.push_back(d.homography_rms_px), hrot.push_back(d.homography_rotation_error_deg);
      hdr.push_back(d.homography_decomp_rotation_error_deg), hdd.push_back(d.homography_decomp_direction_error_deg);
      sv7.push_back(d.eight_singular_values(6) / d.eight_singular_values(0));
    }
    auto st = [](const std::vector<double>& v) { return tool::stats_json(tool::stats(v)); };
    std::cout << (first ? "\n" : ",\n") << " {\"scene\": " << str(scene_name(s)) << ",\n"
              << "  \"fails\": {\"essential5\": " << f5 << ", \"eight_point\": " << f8 << ", \"homography\": " << fh
              << "},\n"
              << "  \"essential5_rotation_deg\": " << st(r5) << ",\n  \"essential5_direction_deg\": " << st(d5) << ",\n"
              << "  \"eight_rotation_deg\": " << st(r8) << ",\n  \"eight_direction_deg\": " << st(d8) << ",\n"
              << "  \"eight_sv7_over_sv1\": " << st(sv7) << ",\n"
              << "  \"homography_rms_px\": " << st(hrms) << ",\n  \"homography_rotation_deg\": " << st(hrot) << ",\n"
              << "  \"homography_decomp_rotation_deg\": " << st(hdr) << ",\n"
              << "  \"homography_decomp_direction_deg\": " << st(hdd) << "}";
    first = false;
  }
  std::cout << "\n]}\n";
  return 0;
}
