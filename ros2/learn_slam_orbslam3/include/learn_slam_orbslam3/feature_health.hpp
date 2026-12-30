// feature_health.hpp — when to stop trusting OpenVINS (ROADMAP step-21).
//
// OpenVINS has no "lost" state: once initialised it gives a pose for every
// frame, also while it diverges. In step-20/21's flights it diverged once
// at touchdown (2.4 m in 4 s): the tracked features (MSCKF + SLAM) fell from
// about 36 to 6 within 0.7 s and stayed there, the velocity kept the
// descent's 0.7 m/s while the IMU said the vehicle stood still. In the air
// the count stayed under 10 for 0.65 s right after the initialisation, and
// on step-16's square for 1.2 s in a 10 m/s corner (3-8 features, the error
// still 0.08-0.15 m: the IMU carries the filter through the turn).
// At rest includes a steady hover (the step-16 bag's hover: 0.05-0.06 m/s^2,
// as standing), deliberately: with neither features nor motion nothing
// corrects the filter, in the air as on the ground. The flights after the
// initialisation never had fewer than 27 features in the air.
// So: fewer than min_features for low_s seconds (frame time) WHILE THE IMU
// IS AT REST (at_rest: the engine's call, no acceleration to carry the
// filter) makes the pose unhealthy; low_s seconds with enough features make
// it healthy again. update() returns whether the frame's pose is healthy;
// just_recovered() is true for the one frame that turned healthy again: the
// engine reports a new world there (review: the pose may have diverged
// meanwhile, and EKF2 must take it as a reset, not as motion).
// Copyright: MIT (learn-slam).
#pragma once

#include <cmath>
#include <cstddef>
#include <deque>

namespace learn_slam {

class FeatureHealth {
 public:
  FeatureHealth(std::size_t min_features, double low_s) : min_(min_features), low_s_(low_s) {}

  bool update(double t, std::size_t features, bool at_rest) {
    const bool enough = features >= min_;
    recovered_ = false;
    if (healthy_) {
      if (enough || !at_rest) {
        have_low_ = false;
      } else {
        if (!have_low_) have_low_ = true, low_since_ = t;
        if (t - low_since_ >= low_s_ - 1e-9) healthy_ = false, have_good_ = false, ++spans_;
      }
    } else {
      if (!enough) {
        have_good_ = false;
      } else {
        if (!have_good_) have_good_ = true, good_since_ = t;
        if (t - good_since_ >= low_s_ - 1e-9) healthy_ = true, have_low_ = false, recovered_ = true;
      }
    }
    return healthy_;
  }

  bool healthy() const { return healthy_; }
  bool just_recovered() const { return recovered_; }
  std::size_t unhealthy_spans() const { return spans_; }

 private:
  std::size_t min_;
  double low_s_;
  bool healthy_ = true, have_low_ = false, have_good_ = false, recovered_ = false;
  double low_since_ = 0.0, good_since_ = 0.0;
  std::size_t spans_ = 0;
};

// The accelerometer over the last window_s seconds up to a frame's IMU time:
// at rest while its sample std, sqrt(sum |a_i - mean|^2 / (n - 1)) over the
// samples in [t_end - window_s, t_end], is under a threshold, as OpenVINS's
// static initialiser measures a jerk (standing 0.05 m/s^2, PX4's take-off
// 0.68-0.85, step-20). Samples newer than t_end (the IMU batch of a frame
// can run past it) do not count; trim() drops those older than the window
// (review: the engine kept them all before its initialisation).
class AccelWindow {
 public:
  explicit AccelWindow(double window_s) : window_s_(window_s) {}

  void add(double t, double ax, double ay, double az) { s_.push_back({t, ax, ay, az}); }
  void trim(double t_end) {
    while (!s_.empty() && s_.front().t < t_end - window_s_) s_.pop_front();
  }
  std::size_t size() const { return s_.size(); }

  bool at_rest(double t_end, double threshold) const {
    double m[3] = {0, 0, 0};
    std::size_t n = 0;
    for (const auto& a : s_)
      if (in(a.t, t_end)) m[0] += a.x, m[1] += a.y, m[2] += a.z, ++n;
    if (n < 2) return false;
    for (double& v : m) v /= double(n);
    double var = 0;
    for (const auto& a : s_)
      if (in(a.t, t_end))
        var += (a.x - m[0]) * (a.x - m[0]) + (a.y - m[1]) * (a.y - m[1]) + (a.z - m[2]) * (a.z - m[2]);
    return std::sqrt(var / double(n - 1)) < threshold;
  }

 private:
  struct S {
    double t, x, y, z;
  };
  bool in(double t, double t_end) const { return t >= t_end - window_s_ && t <= t_end; }
  double window_s_;
  std::deque<S> s_;
};

}  // namespace learn_slam
