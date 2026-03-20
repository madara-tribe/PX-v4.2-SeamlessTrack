#ifndef ONNX_INFERENCE_HPP_
#define ONNX_INFERENCE_HPP_

// --- Standard library ---
#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <filesystem>

// --- OpenCV ---
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>

// --- ROS2 ---
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "sensor_msgs/msg/image.hpp"   // /image_raw 受信用
#include "custom_msgs/msg/abs_result.hpp"
#include <cv_bridge/cv_bridge.h>        // ROS Image → cv::Mat 変換用

// --- Project ---
#include "yolo_inference.h"
#include "vision/camera_calibration.hpp"
#include "vision/thirds_target.hpp"
#include "control/axis_pd_controller.hpp"
#include "vision/bbox_geometry.hpp"
// ★ capture_settings.hpp は不要（カメラ操作は camera_node に移管）

namespace onnx_inference
{

static constexpr const char* kPkgPath = "/ros2_ws/work/src/px2/";

class OnnxInferenceNode : public rclcpp::Node
{
public:
  explicit OnnxInferenceNode();
  ~OnnxInferenceNode()
  {
    if (pipeline_thread_.joinable()) pipeline_thread_.join();
  }

private:
  enum class Mode { WATCH, DETECT_TRACK };

  // ===== ROS I/O =====
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<custom_msgs::msg::AbsResult>::SharedPtr pub_abs_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr px3_ready_sub_;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr wakeup_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr wakeup_sub_;
  std::atomic<bool> wakeup_requested_{false};

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr px3_ack_sub_;
  rclcpp::CallbackGroup::SharedPtr ack_group_;
  std::mutex ack_mtx_;
  std::condition_variable ack_cv_;
  bool ack_ready_ = false;

  // /image_raw subscription（camera_node からフレームを受け取る）
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::CallbackGroup::SharedPtr image_cb_group_;
  std::mutex frame_mtx_;
  cv::Mat latest_frame_;
  std::atomic<bool> frame_ready_{false};

  // ===== Config / resources =====
  std::string pkg_path = kPkgPath;
  // ★ device_path, cv::VideoCapture cap_ は削除（camera_node が管理）
  std::unique_ptr<YoloDetect> yolo_;

  // ===== Flow / state =====
  std::atomic<bool> px3_ready_{false};
  bool started_ = false;
  std::thread pipeline_thread_;
  Mode mode_{Mode::WATCH};

  // Camera settings
  int watch_width_   = 320;
  int watch_height_  = 240;
  double watch_fps_  = 2.0;

  // ★ Fix: camera_pub の実出力解像度 640x480 に合わせたデフォルト値
  int active_width_  = 640;
  int active_height_ = 480;
  double active_fps_ = 30.0;

  // WATCH motion detection
  int motion_diff_thresh_     = 25;
  double motion_ratio_thresh_ = 0.01;
  int motion_min_frames_      = 2;
  cv::Mat prev_watch_gray_;
  int motion_streak_          = 0;

  int no_det_frames_ = 0;

  // Servo state
  double servo_x_deg_  = 90.0;
  double servo_y_deg_  = 90.0;
  double x_center_deg_ = 90.0;
  double y_center_deg_ = 60.0;
  double y_max_ = 90.0;
  double y_min_ = 20.0;
  double x_max_ = 90.0;
  double x_min_ = 20.0;

  control::AxisPdController yaw_axis_;
  control::AxisPdController pitch_axis_;
  vision::CameraCalib calib_;

  // ===== Control params =====
  int    lost_max_frames_ = 15;
  bool   save_frames_     = false;
  vision::thirds::ThirdsTarget thirds_target_ = vision::thirds::ThirdsTarget::CENTER;
  bool   preproc_enable_{false};
  double target_x = -1.0;
  double target_y = -1.0;

  static constexpr double kMinBoxArea   = 1.0;
  static constexpr double kTargetYRatio = 0.5;
  static constexpr int    kAckTimeoutMs = 10;
  const double MAX_STEP = 5.0;
  double kp_yaw_   = 0.6;
  double kd_yaw_   = 0.6;
  double kp_pitch_ = 0.6;
  double kd_pitch_ = 0.6;

  // ===== Main pipeline =====
  void callbackInference();
  void runPipelineLoop();
  void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg);

  // helpers（applyCameraSettings は削除）
  bool detectMotionByFrameDiff(const cv::Mat& frame_bgr);
  void enterWatchMode();
  void enterDetectTrackMode();
  void publishWakeup(bool on);
  bool wait_for_ack_ms(int timeout_ms);
  void computeYawDeg(const cv::Rect2d& box);
  void computePitchDeg(const cv::Rect2d& box);
  void publishState(float yaw_deg, float pitch_deg);
  void saveThirdsOverlayIfNeeded(const cv::Mat& frame,
                                 const cv::Rect2d& roi_img,
                                 int frame_id,
                                 const std::string& name_prefix);
};

}  // namespace onnx_inference
#endif  // ONNX_INFERENCE_HPP_
