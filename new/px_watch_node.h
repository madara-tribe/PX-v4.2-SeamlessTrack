#pragma once
#include <atomic>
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
  // camera
  std::string device_path_;
  cv::VideoCapture cap_;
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
  std::atomic<bool> external_force_wakeup_{false};

  bool wakeup_state_ = false;
  rclcpp::Time last_publish_time_;

  // helpers
  bool detectMotion(const cv::Mat& bgr);
  void publishWakeup(bool on);
  void tick();
};
} // namespace px_watch

