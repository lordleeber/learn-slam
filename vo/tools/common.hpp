// common.hpp — argument parsing and statistics shared by the step-9 and step-11 tools (copied per project).
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include "json.hpp"

namespace learn_slam::tool {

[[noreturn]] inline void usage(const std::string& prog, const std::string& why, const std::string& text) {
  std::cerr << prog << ": " << why << "\nusage: " << text << "\n";
  std::exit(2);
}

inline long parse_int(const std::string& prog, const std::string& text, const std::string& s, long lo, long hi) {
  size_t used = 0;
  long v = 0;
  try {
    v = std::stol(s, &used);
  } catch (const std::exception&) {
    usage(prog, "not an integer: " + s, text);
  }
  if (used != s.size() || v < lo || v > hi) usage(prog, "out of range: " + s, text);
  return v;
}

struct Stats {
  double mean = 0, median = 0, rms = 0, max = 0;
  size_t n = 0;
};
inline Stats stats(std::vector<double> v) {
  Stats s;
  s.n = v.size();
  if (v.empty()) {  // nothing measured is not a perfect result
    s.mean = s.median = s.rms = s.max = NAN;
    return s;
  }
  // a NaN anywhere (a direction where the true translation is zero) makes
  // every statistic NaN; it must not reach std::sort, which needs an ordering
  if (std::any_of(v.begin(), v.end(), [](double x) { return std::isnan(x); })) {
    s.mean = s.median = s.rms = s.max = NAN;
    return s;
  }
  double sum = 0, sq = 0;
  s.max = v[0];
  for (double x : v) sum += x, sq += x * x, s.max = std::max(s.max, x);
  s.mean = sum / v.size(), s.rms = std::sqrt(sq / v.size());
  std::sort(v.begin(), v.end());
  s.median = v.size() % 2 ? v[v.size() / 2] : 0.5 * (v[v.size() / 2 - 1] + v[v.size() / 2]);
  return s;
}
inline std::string stats_json(const Stats& s) {
  return "{\"n\": " + std::to_string(s.n) + ", \"mean\": " + json::num(s.mean) + ", \"median\": " + json::num(s.median) +
         ", \"rms\": " + json::num(s.rms) + ", \"max\": " + json::num(s.max) + "}";
}

}  // namespace learn_slam::tool
