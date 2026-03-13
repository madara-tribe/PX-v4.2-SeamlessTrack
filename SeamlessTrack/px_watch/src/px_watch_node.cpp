#include "px_watch_node.h"
#include <chrono>
#include <functional>
#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;

namespace px_watch {
PxWatchNode::PxWatchNode() : Node("px_watch") {
  declare_parameter<std::string>("device_path", "/dev/video0");
  declare_parameter<int>("watch_width", 320);
  declare_parameter<int>("watch_height", 240);
  declare_parameter<double>("watch_fps", 2.0);
  declare_parameter<int>("motion_diff_thresh", 25);
  declare_parameter<double>("motion_ratio_thresh", 0.01);
  declare_parameter<int>("motion_min_frames", 2);

  device_path_ = get_parameter("device_path").as_string();
  width_ = get_parameter("watch_width").as_int();
  height_ = get_parameter("watch_height").as_int();
  fps_ = get_parameter("watch_fps").as_double();
  diff_thresh_ = get_parameter("motion_diff_thresh").as_int();
  ratio_thresh_ = get_parameter("motion_ratio_thresh").as_double();
  min_frames_ = get_parameter("motion_min_frames").as_int();

  // latched wakeup topic
  auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  wakeup_pub_ = create_publisher<std_msgs::msg::Bool>("px_wakeup", qos);
  wakeup_sub_ = create_subscription<std_msgs::msg::Bool>(
      "px_wakeup", qos, std::bind(&PxWatchNode::onWakeupMsg, this, std::placeholders::_1));

  // Start in WATCH. Publish initial false (latched) so late joiners see the state.
  publishWakeup(false);
  watch_enabled_ = true;
  wakeup_state_ = false;

  // Try to open camera for WATCH. If px2 currently owns it, we keep running and retry in tick().
  if (!openCameraIfNeeded()) {
    RCLCPP_WARN(get_logger(), "px_watch: camera open failed at startup (will retry): %s",
                device_path_.c_str());
  }

  // run tick at a small interval; we control effective fps by throttling
  timer_ = create_wall_timer(50ms, std::bind(&PxWatchNode::tick, this));

  RCLCPP_INFO(get_logger(),
              "px_watch: started (%dx%d @ %.2ffps) diff_th=%d ratio_th=%.4f min_frames=%d", width_,
              height_, fps_, diff_thresh_, ratio_thresh_, min_frames_);
}

void PxWatchNode::onWakeupMsg(const std_msgs::msg::Bool::SharedPtr msg) {
  // /px_wakeup=true  -> px2 active, WATCH should release camera
  // /px_wakeup=false -> WATCH resumes and can open camera again
  const bool incoming = msg->data;
  wakeup_state_ = incoming;

  if (wakeup_state_) {
    watch_enabled_ = false;
    closeCamera();
  } else {
    watch_enabled_ = true;
    resetMotionState();
    // Try to re-open camera immediately; if it fails (px2 not released yet), tick() will retry.
    (void)openCameraIfNeeded();
  }
}

bool PxWatchNode::openCameraIfNeeded() {
  std::lock_guard<std::mutex> lk(cam_mtx_);
  if (cap_.isOpened())
    return true;

  cap_.open(device_path_);
  if (!cap_.isOpened()) {
    return false;
  }
  cap_.set(cv::CAP_PROP_FRAME_WIDTH, width_);
  cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
  if (fps_ > 0.0)
    cap_.set(cv::CAP_PROP_FPS, fps_);
  return true;
}

void PxWatchNode::closeCamera() {
  std::lock_guard<std::mutex> lk(cam_mtx_);
  if (cap_.isOpened())
    cap_.release();
}

void PxWatchNode::resetMotionState() {
  motion_streak_ = 0;
  prev_gray_.release();
}

bool PxWatchNode::detectMotion(const cv::Mat &bgr) {
  cv::Mat gray;
  cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  if (gray.cols != width_ || gray.rows != height_) {
    cv::resize(gray, gray, cv::Size(width_, height_), 0, 0, cv::INTER_AREA);
  }

  if (prev_gray_.empty()) {
    gray.copyTo(prev_gray_);
    motion_streak_ = 0;
    return false;
  }

  cv::Mat diff, thr;
  cv::absdiff(gray, prev_gray_, diff);
  cv::threshold(diff, thr, diff_thresh_, 255, cv::THRESH_BINARY);

  const int motion_pixels = cv::countNonZero(thr);
  const double ratio = static_cast<double>(motion_pixels) /
                       (static_cast<double>(width_) * static_cast<double>(height_));

  prev_gray_ = gray;

  if (ratio > ratio_thresh_)
    motion_streak_++;
  else
    motion_streak_ = 0;

  return (motion_streak_ >= min_frames_);
}

void PxWatchNode::publishWakeup(bool on) {
  // Publish at least once even if initial state is false.
  if (published_once_ && wakeup_state_ == on)
    return;
  wakeup_state_ = on;
  published_once_ = true;

  std_msgs::msg::Bool m;
  m.data = on;
  wakeup_pub_->publish(m);

  RCLCPP_INFO(get_logger(), "px_watch: px_wakeup=%s", on ? "true" : "false");
}

void PxWatchNode::tick() {
  // If px2 is active, WATCH is disabled and should not access the camera.
  if (!watch_enabled_)
    return;

  // If camera is not available yet, keep retrying.
  if (!openCameraIfNeeded())
    return;

  // throttle loop to target watch fps even if CAP_PROP_FPS ignored
  const double fps = (fps_ > 0.0 ? fps_ : 2.0);
  static auto last = std::chrono::steady_clock::now();
  auto nowt = std::chrono::steady_clock::now();
  auto period = std::chrono::duration<double>(1.0 / fps);
  if (nowt - last < period)
    return;
  last = nowt;

  cv::Mat frame;
  {
    std::lock_guard<std::mutex> lk(cam_mtx_);
    if (!cap_.isOpened())
      return;
    if (!cap_.read(frame) || frame.empty())
      return;
  }

  const bool motion = detectMotion(frame);
  if (motion) {
    watch_enabled_ = false;
    closeCamera();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    publishWakeup(true);
  }
  // OFF is handled by px2 (COOLDOWN): px2 publishes /px_wakeup=false on lost.
}
} // namespace px_watch

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<px_watch::PxWatchNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}