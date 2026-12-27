// two_view_run — step-9 acceptance: two EuRoC frames -> ORB matches ->
// RANSAC essential matrix -> R, t -> triangulation -> PnP on a third frame,
// against the ground truth. JSON.
//
// Usage: two_view_run --seq DIR [--camera cam0] [--start S] [--step K] [--gap G] [--min-baseline B]
//   DIR: an EuRoC sequence with mav0/state_groundtruth_estimate0 (e.g. MH_01_easy)
//   The rule is fixed before running: frames i = S, S+K, ... (default S=800,
//   K=100), each paired with i+G (default G=10) and a third frame i+2G for
//   PnP, stopping where i+2G would pass 30 frames before the end. Pairs whose
//   true baseline is under B metres (default 0.1) are reported but kept out
//   of the summary: their direction is not observable at that noise.
#include <opencv2/imgcodecs.hpp>

#include "common.hpp"
#include "learn_slam/euroc.hpp"
#include "learn_slam/two_view.hpp"

using namespace learn_slam;
using namespace learn_slam::vision;
using json::num;
using json::str;

namespace {
const char* kUsage = "two_view_run --seq DIR [--camera cam0] [--start S] [--step K] [--gap G] [--min-baseline B]";
}

int main(int argc, char** argv) {
  std::string seq, camera = "cam0";
  long start = 800, step = 100, gap = 10;
  double min_baseline = 0.1;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (i + 1 >= argc) tool::usage("two_view_run", "missing value for " + a, kUsage);
    const std::string v = argv[++i];
    if (a == "--seq") seq = v;
    else if (a == "--camera") camera = v;
    else if (a == "--start") start = tool::parse_int("two_view_run", kUsage, v, 0, 10000000);
    else if (a == "--step") step = tool::parse_int("two_view_run", kUsage, v, 1, 10000000);
    else if (a == "--gap") gap = tool::parse_int("two_view_run", kUsage, v, 1, 10000);
    else if (a == "--min-baseline") {
      try {
        size_t used = 0;
        min_baseline = std::stod(v, &used);
        if (used != v.size() || !(min_baseline >= 0)) throw std::invalid_argument(v);
      } catch (const std::exception&) {
        tool::usage("two_view_run", "not a non-negative number: " + v, kUsage);
      }
    } else tool::usage("two_view_run", "unknown option " + a, kUsage);
  }
  if (seq.empty()) tool::usage("two_view_run", "--seq is required", kUsage);
  try {
    const std::string cam_dir = seq + "/mav0/" + camera;
    const Sensor s = read_camera_yaml(cam_dir + "/sensor.yaml");
    const auto images = read_image_list(cam_dir + "/data.csv");
    const auto gt = read_groundtruth(seq + "/mav0/state_groundtruth_estimate0/data.csv");
    auto T_WC = [&](size_t k) { return interpolate(gt, images[k].t) * s.T_BS; };
    auto load = [&](size_t k) {
      const cv::Mat g = cv::imread(cam_dir + "/data/" + images[k].file, cv::IMREAD_GRAYSCALE);
      if (g.empty()) throw std::runtime_error("cannot read " + images[k].file);
      return g;
    };
    std::vector<double> rot, dir, rot0, dir0, rot13, dir13, scale;
    int pairs = 0, skipped_baseline = 0, failed = 0, pnp_failed = 0;
    std::ostringstream rows;
    const size_t last = images.size() >= 30 ? images.size() - 30 : 0;
    for (size_t i = static_cast<size_t>(start); i + 2 * gap < last; i += static_cast<size_t>(step)) {
      const size_t j = i + gap, k = i + 2 * gap;
      Eigen::Isometry3d T21, T31;
      try {
        T21 = T_WC(j).inverse() * T_WC(i), T31 = T_WC(k).inverse() * T_WC(i);
      } catch (const std::out_of_range&) {
        continue;  // outside the ground truth
      }
      ++pairs;
      const double baseline = T21.translation().norm();
      const bool counted = baseline >= min_baseline;
      rows << (pairs > 1 ? ",\n  " : "  ") << "{\"frame1\": " << i << ", \"frame2\": " << j << ", \"frame3\": " << k
           << ", \"baseline_m\": " << num(baseline) << ", \"counted\": " << (counted ? "true" : "false");
      TwoView r;
      try {
        r = two_view(load(i), load(j), load(k), s.camera);
      } catch (const std::exception& e) {
        // a pair below the minimum baseline may fail (no motion to find); it is not counted either way
        if (counted) ++failed;
        else ++skipped_baseline;
        rows << ", \"error\": " << str(e.what()) << "}";
        continue;
      }
      const double re = rotation_error_deg(r.R, T21.rotation()), de = direction_error_deg(r.t, T21.translation());
      const double re0 = rotation_error_deg(r.R_ransac, T21.rotation()),
                   de0 = direction_error_deg(r.t_ransac, T21.translation());
      rows << ", \"matches\": " << r.matches
           << ", \"inliers\": " << r.inliers << ", \"points\": " << r.points.size()
           << ", \"rotation_error_deg\": " << num(re) << ", \"direction_error_deg\": " << num(de)
           << ", \"unrefined_rotation_error_deg\": " << num(re0) << ", \"unrefined_direction_error_deg\": " << num(de0)
           << ", \"dlt_vs_opencv\": " << num(r.dlt_vs_opencv) << ", \"pnp_ok\": " << (r.pnp_ok ? "true" : "false");
      if (!counted) ++skipped_baseline;
      else rot.push_back(re), dir.push_back(de), rot0.push_back(re0), dir0.push_back(de0);
      if (r.pnp_ok) {
        const double re3 = rotation_error_deg(r.R13, T31.rotation()), de3 = direction_error_deg(r.t13, T31.translation());
        // scale: |t13| is in units of |t12|, so compare with the true ratio
        const double ratio = r.t13.norm() / (T31.translation().norm() / baseline);
        rows << ", \"pnp_inliers\": " << r.pnp_inliers << ", \"pnp_rotation_error_deg\": " << num(re3)
             << ", \"pnp_direction_error_deg\": " << num(de3) << ", \"pnp_scale_ratio\": " << num(ratio);
        if (counted) rot13.push_back(re3), dir13.push_back(de3), scale.push_back(ratio);
      } else if (counted) {
        ++pnp_failed;
      }
      rows << "}";
    }
    if (rot.empty()) throw std::runtime_error("no pair counted");
    std::cout << "{\"sequence\": " << str(seq) << ", \"camera\": " << str(camera) << ", \"rule\": {\"start\": " << start
              << ", \"step\": " << step << ", \"gap\": " << gap << ", \"min_baseline_m\": " << num(min_baseline)
              << "},\n \"pairs\": " << pairs << ", \"counted\": " << rot.size()
              << ", \"below_min_baseline\": " << skipped_baseline << ", \"failed\": " << failed
              << ", \"pnp_failed\": " << pnp_failed << ",\n"
              << " \"rotation_error_deg\": " << tool::stats_json(tool::stats(rot)) << ",\n"
              << " \"direction_error_deg\": " << tool::stats_json(tool::stats(dir)) << ",\n"
              << " \"rotation_under_1deg\": " << std::count_if(rot.begin(), rot.end(), [](double x) { return x < 1; })
              << ", \"direction_under_5deg\": " << std::count_if(dir.begin(), dir.end(), [](double x) { return x < 5; })
              << ",\n \"unrefined_rotation_error_deg\": " << tool::stats_json(tool::stats(rot0)) << ",\n"
              << " \"unrefined_direction_error_deg\": " << tool::stats_json(tool::stats(dir0)) << ",\n"
              << " \"pnp_rotation_error_deg\": " << tool::stats_json(tool::stats(rot13)) << ",\n"
              << " \"pnp_direction_error_deg\": " << tool::stats_json(tool::stats(dir13)) << ",\n"
              << " \"pnp_scale_ratio\": " << tool::stats_json(tool::stats(scale)) << ",\n"
              << " \"rows\": [\n" << rows.str() << "\n ]}\n";
  } catch (const std::exception& e) {
    std::cerr << "two_view_run: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
