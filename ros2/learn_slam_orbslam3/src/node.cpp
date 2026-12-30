// node.cpp — thin ROS 2 (Jazzy) wrapper around a SLAM engine for EuRoC
// (ROADMAP step-3, decision 3, third option: images + IMU in, odometry out).
//
// In (all RELIABLE, VOLATILE, KEEP_LAST; compatible with what `ros2 bag
// play` offers for a bag without recorded QoS, and with sensor drivers
// that publish reliable):
//   cam0_topic  sensor_msgs/Image mono8   (default /cam0/image_raw)
//   cam1_topic  sensor_msgs/Image mono8   (stereo modes; /cam1/image_raw)
//   imu_topic   sensor_msgs/Imu           (inertial modes; /imu0)
// Out:
//   odom_topic  nav_msgs/Odometry (default /learn_slam/orbslam3/odom),
//               RELIABLE, VOLATILE, KEEP_LAST 100. One message per frame
//               whose tracking state is OK (Tracking::OK = 2), nothing for
//               the others (not initialised, lost, ...).
//     header.stamp     = header.stamp of the cam0 image the pose is for
//                        (EuRoC: mid-exposure, sensor clock), NOT the time
//                        it was computed;
//     header.frame_id  = world_frame (default "orbslam3_world"): ORB-SLAM3's
//                        map frame, see engine.hpp for how it is defined;
//                        with world_frame_epochs true (step-17)
//                        world_frame + "/<n>", n counting the world changes
//                        below (0 until the first), so that a consumer such
//                        as tools/slam_to_px4.py can tell a jump from motion;
//     child_frame_id   = the frame whose pose it is:
//                        mono "cam0" (T_w_c0), stereo "cam0_rect" (T_w_r1,
//                        rectified left camera), inertial "imu0" (T_w_b);
//     pose.pose        = T_world_child (inverse of what Track* returns for
//                        the camera modes); twist and both covariances are
//                        all zero: NOT ESTIMATED (a consumer must set its
//                        own noise, ROADMAP step-17).
//   ORB-SLAM3 re-defines its world frame at IMU initialisation (and its two
//   refinements), loop correction, map merge, after a global BA and when it
//   starts a new map, so the stream JUMPS there (measured on EuRoC: metres).
//   The node publishes the poses as ORB-SLAM3 gives them and lists those
//   frames in stats_file "map_changes" (engine.hpp, map_changed); a consumer
//   has to handle the jumps (ROADMAP G16, step-17).
// Frame handling copies ORB-SLAM3's EuRoC examples: frames in stamp order,
// none dropped; stereo pairs matched by equal header.stamp; IMU windows as
// imu_window.hpp. Callbacks only queue; one worker thread runs the engine,
// so a slow frame delays the next instead of dropping it.
// engine_config (step-20): the engine's own configuration file, for the
// OpenVINS engine (openvins_node), which ignores vocabulary and settings;
// "" = its default (sim/openvins/x500_stereo/estimator_config.yaml).
// Lifecycle: ready_file is written once the engine is up and the topics
// exist; with idle_exit_s > 0 the node ends by itself that many seconds
// after the last message, AFTER processing everything queued; on SIGINT it
// stops without processing the queue. Either way it then shuts the engine
// down (ORB-SLAM3 writes out_dir/f_traj.txt and kf_traj.txt) and writes
// stats_file (JSON).
// Copyright: MIT (learn-slam).
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <fstream>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "learn_slam_orbslam3/engine.hpp"

namespace learn_slam {
namespace {
std::string json_escape(const std::string& in) {
  std::string out;
  for (char c : in) {
    if (c == '"' || c == '\\') {
      out += '\\';
      out += c;
    } else if (static_cast<unsigned char>(c) < 0x20) {
      char b[8];
      std::snprintf(b, sizeof b, "\\u%04x", c);
      out += b;
    } else {
      out += c;
    }
  }
  return out;
}
}  // namespace

using Clock = std::chrono::steady_clock;

static double to_sec(const builtin_interfaces::msg::Time& t) {
  return static_cast<double>(t.sec) + 1e-9 * static_cast<double>(t.nanosec);
}
static int64_t to_ns(const builtin_interfaces::msg::Time& t) {
  return static_cast<int64_t>(t.sec) * 1000000000LL + static_cast<int64_t>(t.nanosec);
}

struct Frame {
  builtin_interfaces::msg::Time stamp;
  cv::Mat left, right;
};

class EurocSlamNode : public rclcpp::Node {
 public:
  EurocSlamNode() : rclcpp::Node("learn_slam_orbslam3") {
    const std::string mode = declare_parameter<std::string>("mode", "stereo_inertial");
    const std::string voc = declare_parameter<std::string>("vocabulary", "");
    const std::string settings = declare_parameter<std::string>("settings", "");
    const bool viewer = declare_parameter<bool>("viewer", false);
    const std::string engine_config = declare_parameter<std::string>("engine_config", "");
    out_dir_ = declare_parameter<std::string>("out_dir", "");
    stats_file_ = declare_parameter<std::string>("stats_file", "");
    const std::string ready_file = declare_parameter<std::string>("ready_file", "");
    idle_exit_s_ = declare_parameter<double>("idle_exit_s", 0.0);
    world_frame_ = declare_parameter<std::string>("world_frame", "orbslam3_world");
    world_frame_epochs_ = declare_parameter<bool>("world_frame_epochs", false);
    const std::string cam0 = declare_parameter<std::string>("cam0_topic", "/cam0/image_raw");
    const std::string cam1 = declare_parameter<std::string>("cam1_topic", "/cam1/image_raw");
    const std::string imu = declare_parameter<std::string>("imu_topic", "/imu0");
    const std::string odom = declare_parameter<std::string>("odom_topic", "/learn_slam/orbslam3/odom");

    if (mode == "mono") mode_ = Mode::kMono;
    else if (mode == "stereo") mode_ = Mode::kStereo;
    else if (mode == "mono_inertial") mode_ = Mode::kMonoInertial;
    else if (mode == "stereo_inertial") mode_ = Mode::kStereoInertial;
    else throw std::invalid_argument("mode must be mono|stereo|mono_inertial|stereo_inertial, got " + mode);
    mode_name_ = mode;
    child_frame_ = is_inertial(mode_) ? "imu0" : (is_stereo(mode_) ? "cam0_rect" : "cam0");

    RCLCPP_INFO(get_logger(), "mode %s, vocabulary %s, settings %s", mode.c_str(), voc.c_str(),
                settings.c_str());
    engine_ = make_engine(mode_, voc, settings, viewer, engine_config);

    auto qos_img = rclcpp::QoS(rclcpp::KeepLast(100)).reliable().durability_volatile();
    auto qos_imu = rclcpp::QoS(rclcpp::KeepLast(2000)).reliable().durability_volatile();
    auto qos_out = rclcpp::QoS(rclcpp::KeepLast(100)).reliable().durability_volatile();
    pub_ = create_publisher<nav_msgs::msg::Odometry>(odom, qos_out);
    sub0_ = create_subscription<sensor_msgs::msg::Image>(
        cam0, qos_img, [this](sensor_msgs::msg::Image::ConstSharedPtr m) { on_image(m, 0); });
    if (is_stereo(mode_)) {
      sub1_ = create_subscription<sensor_msgs::msg::Image>(
          cam1, qos_img, [this](sensor_msgs::msg::Image::ConstSharedPtr m) { on_image(m, 1); });
    }
    if (is_inertial(mode_)) {
      subi_ = create_subscription<sensor_msgs::msg::Imu>(
          imu, qos_imu, [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { on_imu(m); });
    }
    worker_ = std::thread([this] { run(); });
    if (idle_exit_s_ > 0) {
      timer_ = create_wall_timer(std::chrono::milliseconds(200), [this] { check_idle(); });
    }
    if (!ready_file.empty()) std::ofstream(ready_file) << "ready\n";
    RCLCPP_INFO(get_logger(), "ready: publishing %s (child %s) on %s", world_frame_.c_str(),
                child_frame_.c_str(), odom.c_str());
  }

  // Stop the worker (drain=true: after the queue is empty), shut the
  // engine down, write the stats. Called once, after spinning ended.
  void finish(bool drain) {
    {
      std::lock_guard<std::mutex> lk(mu_);
      eos_ = true;
      if (!drain) stop_ = true;
    }
    cv_.notify_all();
    if (worker_.joinable()) worker_.join();
    engine_->shutdown(out_dir_);
    write_stats(drain);
  }

  bool idle_done() const { return idle_done_.load(); }
  std::string engine_error() {
    std::lock_guard<std::mutex> lk(mu_);
    return engine_error_;
  }

 private:
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr& m, int cam) {
    last_rx_ = Clock::now();
    got_any_ = true;
    if (m->encoding != "mono8") {
      std::lock_guard<std::mutex> lk(mu_);
      ++bad_encoding_;
      return;
    }
    cv::Mat im = cv::Mat(m->height, m->width, CV_8UC1, const_cast<uint8_t*>(m->data.data()),
                         m->step).clone();
    std::lock_guard<std::mutex> lk(mu_);
    ++rx_img_[cam];
    if (!is_stereo(mode_)) {
      if (cam == 0) push_frame({m->header.stamp, im, cv::Mat()});
    } else {
      auto& mine = cam == 0 ? pend0_ : pend1_;
      auto& other = cam == 0 ? pend1_ : pend0_;
      const int64_t t = to_ns(m->header.stamp);
      auto it = other.find(t);
      if (it == other.end()) {
        mine[t] = {m->header.stamp, im};
      } else {
        Frame f{m->header.stamp, cam == 0 ? im : it->second.second,
                cam == 0 ? it->second.second : im};
        // anything older than this pair can no longer be matched
        unpaired_ += std::distance(other.begin(), it);
        other.erase(other.begin(), std::next(it));
        auto old = mine.lower_bound(t);
        unpaired_ += std::distance(mine.begin(), old);
        mine.erase(mine.begin(), old);
        push_frame(std::move(f));
      }
    }
    cv_.notify_all();
  }

  void push_frame(Frame f) {  // mu_ held
    if (have_last_frame_ && to_ns(f.stamp) <= last_frame_ns_) {
      ++out_of_order_frames_;
      return;
    }
    have_last_frame_ = true;
    last_frame_ns_ = to_ns(f.stamp);
    frames_.push_back(std::move(f));
    max_queue_ = std::max(max_queue_, frames_.size());
  }

  void on_imu(const sensor_msgs::msg::Imu::ConstSharedPtr& m) {
    last_rx_ = Clock::now();
    got_any_ = true;
    ImuSample s{to_sec(m->header.stamp), m->linear_acceleration.x, m->linear_acceleration.y,
                m->linear_acceleration.z, m->angular_velocity.x, m->angular_velocity.y,
                m->angular_velocity.z};
    std::lock_guard<std::mutex> lk(mu_);
    ++rx_imu_;
    imu_.push(s);
    cv_.notify_all();
  }

  void check_idle() {
    if (!got_any_ || idle_done_) return;
    if (worker_done_) {  // drained: everything queued has been processed
      idle_done_ = true;
      rclcpp::shutdown();
      return;
    }
    const double idle = std::chrono::duration<double>(Clock::now() - last_rx_.load()).count();
    if (idle < idle_exit_s_) return;
    std::lock_guard<std::mutex> lk(mu_);
    if (!eos_) {
      RCLCPP_INFO(get_logger(), "no message for %.1f s: processing the %zu queued frames, then exiting",
                  idle, frames_.size());
      eos_ = true;
      cv_.notify_all();
    }
  }

  void run() {
    for (;;) {
      Frame f;
      std::vector<ImuSample> window;
      {
        std::unique_lock<std::mutex> lk(mu_);
        cv_.wait(lk, [this] {
          if (stop_) return true;
          if (frames_.empty()) return eos_;
          return !is_inertial(mode_) || imu_.ready(to_sec(frames_.front().stamp), eos_);
        });
        if (stop_ || frames_.empty()) {
          worker_done_ = true;
          return;
        }
        f = std::move(frames_.front());
        frames_.pop_front();
        if (is_inertial(mode_)) window = imu_.take(to_sec(f.stamp));
      }
      const auto t0 = Clock::now();
      TrackOutput o;
      try {
        o = engine_->track(f.left, f.right, to_sec(f.stamp), window);
      } catch (const std::exception& e) {
        // an uncaught exception here would std::terminate the process: no
        // stats, no trajectory. Record it, stop, and let main() exit 1.
        RCLCPP_ERROR(get_logger(), "engine failed on the frame at %.6f s: %s", to_sec(f.stamp), e.what());
        {
          std::lock_guard<std::mutex> lk(mu_);
          engine_error_ = e.what();
          worker_done_ = true;
        }
        if (rclcpp::ok()) rclcpp::shutdown();   // ends spin(); main() then calls finish()
        return;
      }
      const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
      {
        std::lock_guard<std::mutex> lk(mu_);
        ++processed_;
        ++states_[o.state];
        track_ms_.push_back(ms);
        imu_per_frame_.push_back(window.size());
        if (o.map_changed) map_changes_.push_back({processed_ - 1, to_ns(f.stamp)});
      }
      // counted for every frame, OK or not: the next published pose is in the new world
      if (o.map_changed) ++world_epoch_;
      if (o.state != kOk) continue;
      const Eigen::Isometry3d T = is_inertial(mode_) ? o.T_w_b : o.T_c_w.inverse();
      nav_msgs::msg::Odometry msg;
      msg.header.stamp = f.stamp;
      msg.header.frame_id =
          world_frame_epochs_ ? world_frame_ + "/" + std::to_string(world_epoch_) : world_frame_;
      msg.child_frame_id = child_frame_;
      const Eigen::Quaterniond q(T.linear());
      msg.pose.pose.position.x = T.translation().x();
      msg.pose.pose.position.y = T.translation().y();
      msg.pose.pose.position.z = T.translation().z();
      msg.pose.pose.orientation.x = q.x();
      msg.pose.pose.orientation.y = q.y();
      msg.pose.pose.orientation.z = q.z();
      msg.pose.pose.orientation.w = q.w();
      try {
        pub_->publish(msg);
        ++published_;
      } catch (const std::exception& e) {  // context already shut down (SIGINT)
        RCLCPP_WARN(get_logger(), "publish failed: %s", e.what());
      }
    }
  }

  void write_stats(bool drained) {
    if (stats_file_.empty()) return;
    std::lock_guard<std::mutex> lk(mu_);
    std::vector<double> t = track_ms_;
    std::sort(t.begin(), t.end());
    auto pct = [&](double p) { return t.empty() ? 0.0 : t[std::min(t.size() - 1, size_t(p * (t.size() - 1) + 0.5))]; };
    std::ofstream f(stats_file_);
    f << "{\n  \"mode\": \"" << mode_name_ << "\",\n  \"drained\": " << (drained ? "true" : "false")
      << ",\n  \"rx_cam0\": " << rx_img_[0] << ",\n  \"rx_cam1\": " << rx_img_[1]
      << ",\n  \"rx_imu\": " << rx_imu_ << ",\n  \"imu_rejected\": " << imu_.rejected()
      << ",\n  \"unpaired_dropped\": " << unpaired_ + pend0_.size() + pend1_.size()
      << ",\n  \"bad_encoding\": " << bad_encoding_
      << ",\n  \"out_of_order_frames\": " << out_of_order_frames_
      << ",\n  \"frames_processed\": " << processed_ << ",\n  \"frames_left_in_queue\": "
      << frames_.size() << ",\n  \"max_queue\": " << max_queue_
      << ",\n  \"odom_published\": " << published_;
    if (!engine_error_.empty()) f << ",\n  \"engine_error\": \"" << json_escape(engine_error_) << "\"";
    f << ",\n  \"map_changes\": [";
    for (size_t i = 0; i < map_changes_.size(); ++i) {
      f << (i ? ", " : "") << "{\"frame\": " << map_changes_[i].first << ", \"stamp_ns\": "
        << map_changes_[i].second << "}";
    }
    f << "],\n  \"states\": {";
    bool first = true;
    for (const auto& [k, v] : states_) {
      f << (first ? "" : ", ") << "\"" << k << "\": " << v;
      first = false;
    }
    f << "},\n  \"track_ms\": {\"median\": " << pct(0.5) << ", \"p95\": " << pct(0.95)
      << ", \"max\": " << (t.empty() ? 0.0 : t.back()) << "},\n  \"imu_per_frame\": [";
    for (size_t i = 0; i < imu_per_frame_.size(); ++i) f << (i ? "," : "") << imu_per_frame_[i];
    f << "]\n}\n";
  }

  Mode mode_;
  std::string mode_name_, out_dir_, stats_file_, world_frame_, child_frame_, engine_error_;
  bool world_frame_epochs_ = false;
  unsigned long world_epoch_ = 0;   // worker thread only
  double idle_exit_s_ = 0.0;
  std::unique_ptr<Engine> engine_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub0_, sub1_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subi_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::thread worker_;
  std::mutex mu_;
  std::condition_variable cv_;
  std::deque<Frame> frames_;
  std::map<int64_t, std::pair<builtin_interfaces::msg::Time, cv::Mat>> pend0_, pend1_;
  ImuWindow imu_;
  bool eos_ = false, stop_ = false, have_last_frame_ = false;
  int64_t last_frame_ns_ = 0;
  std::atomic<bool> got_any_{false}, idle_done_{false}, worker_done_{false};
  std::atomic<Clock::time_point> last_rx_{Clock::now()};
  size_t rx_img_[2] = {0, 0}, rx_imu_ = 0, unpaired_ = 0, bad_encoding_ = 0,
         out_of_order_frames_ = 0, processed_ = 0, max_queue_ = 0;
  std::atomic<size_t> published_{0};
  std::map<int, size_t> states_;
  std::vector<double> track_ms_;
  std::vector<size_t> imu_per_frame_;
  std::vector<std::pair<size_t, int64_t>> map_changes_;  // (frame index, stamp)
};

}  // namespace learn_slam

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    auto node = std::make_shared<learn_slam::EurocSlamNode>();
    rclcpp::spin(node);  // until SIGINT or the idle exit
    node->finish(node->idle_done());
    if (!node->engine_error().empty()) rc = 1;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "learn_slam_orbslam3: %s\n", e.what());
    rc = 1;
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return rc;
}
