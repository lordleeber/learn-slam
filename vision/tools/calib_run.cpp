// calib_run — step-9 acceptance: calibrate EuRoC cam0 from the checkerboard
// sequence and report the reprojection error, on the frames used for the fit
// and on frames left out of it, against EuRoC's own calibration. JSON.
//
// Usage: calib_run --seq DIR --euroc-yaml FILE [--camera cam0] [--every N] [--max-frames M]
//   DIR: datasets/euroc/calibration/cam_checkerboard (scripts/fetch_euroc_calib.sh)
//   FILE: EuRoC's calibrated sensor.yaml for the same camera (the calibration
//         sequence's own sensor.yaml has no intrinsics), e.g.
//         datasets/euroc/MH_01_easy/mav0/cam0/sensor.yaml
//   every N-th image is searched for the board (default 5); of the frames
//   where it is found, M spread evenly over the sequence are fitted (default
//   60) and M others, also spread evenly, are held out.
#include <filesystem>
#include <fstream>
#include <opencv2/imgcodecs.hpp>

#include "common.hpp"
#include "learn_slam/calib.hpp"
#include "learn_slam/euroc.hpp"

using namespace learn_slam;
using namespace learn_slam::vision;
using json::num;
using json::str;
namespace fs = std::filesystem;

namespace {
const char* kUsage = "calib_run --seq DIR --euroc-yaml FILE [--camera cam0] [--every N] [--max-frames M]";
std::string camera_json(const Camera& c) {
  return "{\"fx\": " + num(c.fx) + ", \"fy\": " + num(c.fy) + ", \"cx\": " + num(c.cx) + ", \"cy\": " + num(c.cy) +
         ", \"k1\": " + num(c.k1) + ", \"k2\": " + num(c.k2) + ", \"p1\": " + num(c.p1) + ", \"p2\": " + num(c.p2) + "}";
}
// n indices spread evenly over [0, total), skipping those in `taken`
std::vector<size_t> spread(size_t total, size_t n, const std::vector<bool>& taken) {
  std::vector<size_t> free;
  for (size_t i = 0; i < total; ++i)
    if (!taken[i]) free.push_back(i);
  std::vector<size_t> out;
  if (free.empty() || n == 0) return out;
  n = std::min(n, free.size());
  for (size_t k = 0; k < n; ++k) out.push_back(free[(k * free.size()) / n]);
  return out;
}
}  // namespace

int main(int argc, char** argv) {
  std::string seq, euroc_yaml, camera = "cam0";
  long every = 5, max_frames = 60;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (i + 1 >= argc) tool::usage("calib_run", "missing value for " + a, kUsage);
    const std::string v = argv[++i];
    if (a == "--seq") seq = v;
    else if (a == "--euroc-yaml") euroc_yaml = v;
    else if (a == "--camera") camera = v;
    else if (a == "--every") every = tool::parse_int("calib_run", kUsage, v, 1, 100000);
    else if (a == "--max-frames") max_frames = tool::parse_int("calib_run", kUsage, v, 3, 100000);
    else tool::usage("calib_run", "unknown option " + a, kUsage);
  }
  if (seq.empty() || euroc_yaml.empty()) tool::usage("calib_run", "--seq and --euroc-yaml are required", kUsage);
  try {
    // the one checkerboard target yaml in the sequence folder
    std::vector<std::string> boards;
    for (const auto& e : fs::directory_iterator(seq)) {
      if (e.path().extension() != ".yaml") continue;
      std::ifstream in(e.path());
      const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
      if (text.find("checkerboard") != std::string::npos) boards.push_back(e.path().string());
    }
    if (boards.size() != 1)
      throw std::runtime_error(seq + ": expected one checkerboard target yaml, found " + std::to_string(boards.size()));
    const std::string yaml = boards[0];
    const Checkerboard board = read_checkerboard_yaml(yaml);
    const std::string cam_dir = seq + "/mav0/" + camera;
    const Sensor euroc = read_camera_yaml(euroc_yaml);
    const auto images = read_image_list(cam_dir + "/data.csv");

    std::vector<Corners> found;
    std::vector<std::int64_t> stamps;
    int tried = 0, width = 0, height = 0;
    for (size_t k = 0; k < images.size(); k += static_cast<size_t>(every)) {
      const cv::Mat g = cv::imread(cam_dir + "/data/" + images[k].file, cv::IMREAD_GRAYSCALE);
      if (g.empty()) throw std::runtime_error("cannot read " + images[k].file);
      width = g.cols, height = g.rows;
      ++tried;
      Corners c;
      if (detect_board(g, board, &c)) found.push_back(c), stamps.push_back(images[k].t);
    }
    if (found.size() < 6) throw std::runtime_error("board found in only " + std::to_string(found.size()) + " frames");
    std::vector<bool> taken(found.size(), false);
    const auto fit_idx = spread(found.size(), static_cast<size_t>(max_frames), taken);
    for (size_t i : fit_idx) taken[i] = true;
    const auto hold_idx = spread(found.size(), static_cast<size_t>(max_frames), taken);
    if (hold_idx.empty())
      throw std::runtime_error("no frame held out: the board was found in " + std::to_string(found.size()) +
                               " frames, all used for the fit (lower --max-frames)");
    std::vector<Corners> fit, hold;
    for (size_t i : fit_idx) fit.push_back(found[i]);
    for (size_t i : hold_idx) hold.push_back(found[i]);

    const Calibration cal = calibrate(fit, board, width, height);
    const auto e_fit = reprojection_errors(cal.camera, board, fit, cal.T_CB);
    std::vector<Eigen::Isometry3d> T_hold, T_hold_euroc;
    for (const Corners& c : hold) T_hold.push_back(board_pose(cal.camera, board, c));
    const auto e_hold = reprojection_errors(cal.camera, board, hold, T_hold);
    // EuRoC's own intrinsics, on the same held-out frames (poses refitted with them)
    for (const Corners& c : hold) T_hold_euroc.push_back(board_pose(euroc.camera, board, c));
    const auto e_euroc = reprojection_errors(euroc.camera, board, hold, T_hold_euroc);

    std::cout << "{\"sequence\": " << str(seq) << ", \"euroc_yaml\": " << str(euroc_yaml) << ", \"camera\": " << str(camera) << ", \"board\": {\"rows\": " << board.rows
              << ", \"cols\": " << board.cols << ", \"spacing_m\": " << num(board.row_spacing) << "},\n"
              << " \"images\": " << images.size() << ", \"every\": " << every << ", \"frames_tried\": " << tried
              << ", \"frames_found\": " << found.size() << ", \"frames_fit\": " << fit.size()
              << ", \"frames_held_out\": " << hold.size() << ",\n"
              << " \"calibrated\": " << camera_json(cal.camera) << ",\n"
              << " \"euroc\": " << camera_json(euroc.camera) << ",\n"
              << " \"rms_opencv\": " << num(cal.rms_opencv) << ",\n"
              << " \"fit_px\": " << tool::stats_json(tool::stats(e_fit)) << ",\n"
              << " \"held_out_px\": " << tool::stats_json(tool::stats(e_hold)) << ",\n"
              << " \"held_out_with_euroc_intrinsics_px\": " << tool::stats_json(tool::stats(e_euroc)) << "}\n";
  } catch (const std::exception& e) {
    std::cerr << "calib_run: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
