#include "px_watch_node.h"
#include <chrono>
#include <thread>

using namespace std::chrono_literals;

namespace px_watch
{
PxWatchNode::PxWatchNode() : Node("px_watch")
{
  declare_parameter<std::string>("device_path", "/dev/video0");
  declare_parameter<int>("watch_width", 320);
  declare_parameter<int>("watch_height", 240);
  declare_parameter<double>("watch_fps", 2.0);
  declare_parameter<int>("motion_diff_thresh", 25);
  declare_parameter<double>("motion_ratio_thresh", 0.01);
  declare_parameter<int>("motion_min_frames", 2);

  device_path_   = get_parameter("device_path").as_string();
  width_         = get_parameter("watch_width").as_int();
  height_        = get_parameter("watch_height").as_int();
  fps_           = get_parameter("watch_fps").as_double();
  diff_thresh_   = get_parameter("motion_diff_thresh").as_int();
  ratio_thresh_  = get_parameter("motion_ratio_thresh").as_double();
  min_frames_    = get_parameter("motion_min_frames").as_int();

  // latched wakeup topic
  auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  wakeup_pub_ = create_publisher<std_msgs::msg::Bool>("px_wakeup", qos);

  // allow other nodes to force wakeup (optional)
  wakeup_sub_ = create_subscription<std_msgs::msg::Bool>(
    "px_wakeup", qos,
    [this](const std_msgs::msg::Bool::SharedPtr msg){
      if (msg->data) external_force_wakeup_.store(true);
    });

  cap_.open(device_path_);
  if (!cap_.isOpened()) {
    RCLCPP_ERROR(get_logger(), "px_watch: Failed to open camera: %s", device_path_.c_str());
    rclcpp::shutdown();
    return;
  }
  cap_.set(cv::CAP_PROP_FRAME_WIDTH, width_);
  cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
  if (fps_ > 0.0) cap_.set(cv::CAP_PROP_FPS, fps_);

  publishWakeup(false);
  last_publish_time_ = now();

  // run tick at a small interval; we control effective fps by sleeping
  timer_ = create_wall_timer(50ms, std::bind(&PxWatchNode::tick, this));

  RCLCPP_INFO(get_logger(),
    "px_watch: started (%dx%d @ %.2ffps) diff_th=%d ratio_th=%.4f min_frames=%d",
    width_, height_, fps_, diff_thresh_, ratio_thresh_, min_frames_);
}

bool PxWatchNode::detectMotion(const cv::Mat& bgr)
{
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
  const double ratio = static_cast<double>(motion_pixels) / (static_cast<double>(width_) * height_);

  prev_gray_ = gray;

  if (ratio > ratio_thresh_) motion_streak_++;
  else motion_streak_ = 0;

  return (motion_streak_ >= min_frames_);
}

void PxWatchNode::publishWakeup(bool on)
{
  if (wakeup_state_ == on) return;
  wakeup_state_ = on;

  std_msgs::msg::Bool m;
  m.data = on;
  wakeup_pub_->publish(m);

  RCLCPP_INFO(get_logger(), "px_watch: px_wakeup=%s", on ? "true" : "false");
}

void PxWatchNode::tick()
{
  // throttle loop to target watch fps even if CAP_PROP_FPS ignored
  const double fps = (fps_ > 0.0 ? fps_ : 2.0);
  static auto last = std::chrono::steady_clock::now();
  auto nowt = std::chrono::steady_clock::now();
  auto period = std::chrono::duration<double>(1.0 / fps);
  if (nowt - last < period) return;
  last = nowt;

  cv::Mat frame;
  if (!cap_.read(frame) || frame.empty()) return;

  const bool force = external_force_wakeup_.exchange(false);
  const bool motion = detectMotion(frame);

  if (force || motion) {
    publishWakeup(true);
  }
  // NOTE: OFFに戻すのは px2（COOLDOWN）側に任せる設計にしている
  // もし watch だけで戻したいなら「一定時間動きなし」タイマーを追加する
}
} // namespace px_watch

