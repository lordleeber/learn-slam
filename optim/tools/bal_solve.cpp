// bal_solve — step-7: solve a BAL problem with Ceres and print JSON with the
// mean reprojection error before and after, and the time of every run, for
// each linear solver asked for (each run starts again from the file).
//
// Usage: bal_solve --input FILE [--solver NAME]... [--threads N] [--repeat R]
//                  [--max-iterations M]
// Defaults: --solver DENSE_SCHUR --solver SPARSE_SCHUR, threads 1, repeat 1,
// max-iterations 100.
#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "json.hpp"
#include "learn_slam/bal.hpp"

using namespace learn_slam;
using json::arr;
using json::num;
using json::str;

namespace {
[[noreturn]] void usage(const std::string& why) {
  std::cerr << "bal_solve: " << why << "\n"
            << "usage: bal_solve --input FILE [--solver NAME]... [--threads N] [--repeat R] "
               "[--max-iterations M]\n";
  std::exit(2);
}

int parse_int(const std::string& s, int lo, int hi) {
  size_t used = 0;
  long v = 0;
  try {
    v = std::stol(s, &used);
  } catch (const std::exception&) {
    usage("not an integer: " + s);
  }
  if (used != s.size() || v < lo || v > hi) usage("out of range: " + s);
  return static_cast<int>(v);
}

std::string reproj(const bal::Reprojection& r) {
  return "{\"mean\": " + num(r.mean) + ", \"median\": " + num(r.median) + ", \"rms\": " + num(r.rms) +
         ", \"max\": " + num(r.max) + ", \"cost\": " + num(r.cost) + ", \"nonfinite\": " + std::to_string(r.nonfinite) +
         "}";
}

double median(std::vector<double> v) {
  std::sort(v.begin(), v.end());
  const size_t n = v.size();
  return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}
}  // namespace

int main(int argc, char** argv) {
  std::string input;
  std::vector<std::string> solvers;
  bal::SolveOptions o;
  int repeat = 1;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (i + 1 >= argc) usage("missing value for " + a);
    const std::string v = argv[++i];
    if (a == "--input") input = v;
    else if (a == "--solver") solvers.push_back(v);
    else if (a == "--threads") o.threads = parse_int(v, 1, 256);
    else if (a == "--repeat") repeat = parse_int(v, 1, 1000);
    else if (a == "--max-iterations") o.max_iterations = parse_int(v, 1, 100000);
    else usage("unknown option " + a);
  }
  if (input.empty()) usage("--input is required");
  if (solvers.empty()) solvers = {"DENSE_SCHUR", "SPARSE_SCHUR"};

  try {
    const bal::Problem original = bal::load(input);
    std::cout << "{\"input\": " << str(input) << ", \"num_cameras\": " << original.num_cameras
              << ", \"num_points\": " << original.num_points
              << ", \"num_observations\": " << original.observations.size() << ", \"threads\": " << o.threads
              << ", \"max_iterations\": " << o.max_iterations << ", \"repeat\": " << repeat << ",\n \"solvers\": {";
    for (size_t k = 0; k < solvers.size(); ++k) {
      o.linear_solver = solvers[k];
      std::vector<double> total, wall, lin;
      std::string runs;
      for (int r = 0; r < repeat; ++r) {
        bal::Problem p = original;
        const bal::SolveReport s = bal::solve(p, o);
        total.push_back(s.total_s);
        wall.push_back(s.wall_s);
        lin.push_back(s.linear_solver_s);
        runs += std::string(r ? ",\n    " : "\n    ") + "{\"before\": " + reproj(s.before) +
                ", \"after\": " + reproj(s.after) + ", \"iterations\": " + std::to_string(s.iterations) +
                ", \"termination\": " + str(s.termination) + ", \"total_s\": " + num(s.total_s) +
                ", \"linear_solver_s\": " + num(s.linear_solver_s) + ", \"wall_s\": " + num(s.wall_s) +
                ", \"cost_history\": " + arr(s.cost_history) + "}";
      }
      std::cout << (k ? ",\n  " : "\n  ") << str(solvers[k]) << ": {\"median_total_s\": " << num(median(total))
                << ", \"min_total_s\": " << num(*std::min_element(total.begin(), total.end()))
                << ", \"max_total_s\": " << num(*std::max_element(total.begin(), total.end()))
                << ", \"median_linear_solver_s\": " << num(median(lin)) << ", \"median_wall_s\": " << num(median(wall))
                << ",\n   \"runs\": [" << runs << "]}";
    }
    std::cout << "}}\n";
  } catch (const std::invalid_argument& e) {
    std::cout.flush();
    std::cerr << "bal_solve: " << e.what() << "\n";
    return 2;
  } catch (const std::exception& e) {
    std::cout.flush();
    std::cerr << "bal_solve: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
