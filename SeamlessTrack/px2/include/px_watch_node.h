#pragma once
#include <atomic>
#include <mutex>
#include <string>
#include <opencv2/opencv.hpp>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

namespace px_watch
{
class PxWatchNode : public rclcpp::Node
{
public:
  explicit PxWatchNode();

private:
  // camera (WATCH owns camera only when /px_wakeup==false)
  std::string device_path_;
  cv::VideoCapture cap_;
  std::mutex cam_mtx_;
  int width_ = 320;
  int height_ = 240;
  double fps_ = 2.0;

  // motion detection
  int diff_thresh_ = 25;
  double ratio_thresh_ = 0.01;     // 0-1
  int min_frames_ = 2;             // consecutive motion frames
  int motion_streak_ = 0;
  cv::Mat prev_gray_;

  // timing
  rclcpp::TimerBase::SharedPtr timer_;

  // pub/sub
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr wakeup_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr wakeup_sub_;

  // state
  bool watch_enabled_ = true;      // true when /px_wakeup==false
  bool wakeup_state_ = false;      // last seen /px_wakeup
  bool published_once_ = false;

  // helpers
  void onWakeupMsg(const std_msgs::msg::Bool::SharedPtr msg);
  bool openCameraIfNeeded();
  void closeCamera();
  void resetMotionState();

  bool detectMotion(const cv::Mat& bgr);
  void publishWakeup(bool on);
  void tick();
};
} // namespace px_watch
