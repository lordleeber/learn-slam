// imu_window.hpp — which IMU samples go with which camera frame.
//
// Reproduces ORB-SLAM3 v1.0's own EuRoC examples
// (Examples/Stereo-Inertial/stereo_inertial_euroc.cc, lines 111-113 and
// 168-176; mono_inertial_euroc.cc is the same):
//   - "first_imu" starts at the LAST sample with t <= t(frame 0);
//   - frame 0 gets no IMU samples;
//   - frame k >= 1 gets every not-yet-used sample with t <= t(frame k),
//     beginning at first_imu.
// So frame 1 gets [last sample <= t0 .. t1], frame k >= 2 gets (t(k-1), t(k)].
// A sample whose stamp equals a frame's stamp belongs to THAT frame (<=).
//
// In a live stream the samples up to t(frame k) may not have arrived yet:
// ready(t) says whether the window can be cut (a sample newer than or equal
// to t has arrived, or the stream has ended).
//
// Time: seconds as double, as ORB-SLAM3 takes them (ROS stamp sec + 1e-9 nsec).
// Copyright: MIT (learn-slam).
#pragma once

#include <deque>
#include <vector>

namespace learn_slam {

struct ImuSample {
  double t;          // [s], header.stamp of sensor_msgs/Imu
  double ax, ay, az; // linear_acceleration [m/s^2], IMU frame
  double gx, gy, gz; // angular_velocity [rad/s], IMU frame
};

class ImuWindow {
 public:
  // Samples must be pushed in time order; an out-of-order or duplicate
  // sample is rejected (returns false) and counted.
  bool push(const ImuSample& s) {
    if (!buf_.empty() && s.t <= buf_.back().t) {
      ++rejected_;
      return false;
    }
    if (have_last_used_ && s.t <= last_used_t_) {
      ++rejected_;
      return false;
    }
    buf_.push_back(s);
    return true;
  }

  // Can the window for a frame at t_frame be cut now?
  bool ready(double t_frame, bool end_of_stream) const {
    if (end_of_stream) return true;
    return !buf_.empty() && buf_.back().t >= t_frame;
  }

  // The samples for the next frame (call in frame order).
  std::vector<ImuSample> take(double t_frame) {
    std::vector<ImuSample> out;
    if (!started_) {
      // frame 0: keep only the last sample <= t0 (the example's first_imu)
      started_ = true;
      // (if no sample is <= t0 at all, the example would index -1; here
      // frame 1 simply starts with the first sample there is)
      while (buf_.size() >= 2 && buf_[1].t <= t_frame) buf_.pop_front();
      return out;
    }
    while (!buf_.empty() && buf_.front().t <= t_frame) {
      out.push_back(buf_.front());
      last_used_t_ = buf_.front().t;
      have_last_used_ = true;
      buf_.pop_front();
    }
    return out;
  }

  std::size_t pending() const { return buf_.size(); }
  std::size_t rejected() const { return rejected_; }

 private:
  std::deque<ImuSample> buf_;
  bool started_ = false;
  bool have_last_used_ = false;
  double last_used_t_ = 0.0;
  std::size_t rejected_ = 0;
};

}  // namespace learn_slam
