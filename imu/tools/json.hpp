// json.hpp — the few JSON writers the step-10 tools need (no library); the
// same as optim/tools/json.hpp (step-7), kept per project so each builds alone.
#pragma once
#include <cmath>
#include <cstdio>
#include <sstream>
#include <string>
#include <vector>

namespace learn_slam::json {
// NaN and Inf are not JSON numbers: written as the bare tokens NaN, Infinity
// and -Infinity, which Python's json module (the only reader here: tests and
// scripts) reads back as floats, so a bad value is never hidden. Strict
// parsers such as jq reject them.
inline std::string num(double v) {
  if (std::isnan(v)) return "NaN";
  if (std::isinf(v)) return v > 0 ? "Infinity" : "-Infinity";
  char b[32];
  std::snprintf(b, sizeof b, "%.17g", v);
  return b;
}
inline std::string str(const std::string& s) {
  std::string o = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') o += '\\';
    if (static_cast<unsigned char>(c) < 0x20) {
      char b[8];
      std::snprintf(b, sizeof b, "\\u%04x", c);
      o += b;
      continue;
    }
    o += c;
  }
  return o + "\"";
}
template <class V>
std::string arr(const V& v) {
  std::string o = "[";
  for (size_t i = 0; i < size_t(v.size()); ++i) o += (i ? ", " : "") + num(v[i]);
  return o + "]";
}
}  // namespace learn_slam::json
