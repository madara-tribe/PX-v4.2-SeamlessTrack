#ifndef ONNX_INFERENCE_HPP_
#define ONNX_INFERENCE_HPP_

#include <chrono>
#include <memory>
#include <string>
#include <atomic>
#include <cmath>  // std::lround, std::abs
#include <std_msgs/msg/bool.hpp>
#include <mutex>
#include <algorithm>
#include <vector>

#include <opencv2/opencv.hpp>
#include "rclcpp/rclcpp.hpp"
#include "custom_msgs/msg/abs_result.hpp"

// Root of your package on disk. Adjust if different.
#define PKG_PATH "/ros2_ws/work/src/px2/"

#include "yolo_inference.h"
#include "sort_tracker.h" 
#include "composition_tool.h"
#include "utils.h"

// Exact pixel->yaw mapping: theta = atan( 2*tan(HFOV/2) * (dx/W) )
static inline double pixelErrorToAngleDeg(double dx_px, double WH_px, double fov_deg)
{
    const double PI   = 3.14159265358979323846;
    const double fov = fov_deg * PI / 180.0;
    const double yaw_rad = std::atan( (2.0 * std::tan(0.5 * fov)) * (dx_px / WH_px) );
    return yaw_rad * 180.0 / PI;
}


// Convenience wrappers (use these to avoid mixing width/height by mistake)
static inline double pixelDxToYawDeg(double dx_px, double image_width_px, double hfov_deg)
{
    return pixelErrorToAngleDeg(dx_px, image_width_px, hfov_deg);
}

static inline double pixelDyToPitchDeg(double dy_px, double image_height_px, double vfov_deg)
{
    // Note: image Y usually grows downward; negate if "up" should be +pitch.
    return pixelErrorToAngleDeg(dy_px, image_height_px, vfov_deg);
}


namespace onnx_inference
{
class OnnxInferenceNode : public rclcpp::Node
{
public:
  explicit OnnxInferenceNode();

private:
  // ===== ROS I/O =====
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<custom_msgs::msg::AbsResult>::SharedPtr pub_abs_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr px3_ready_sub_;

  // --- ACK from px3 ---
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr px3_ack_sub_;
  rclcpp::CallbackGroup::SharedPtr ack_group_;
  std::mutex ack_mtx_;
  std::condition_variable ack_cv_;
  bool ack_ready_ = false;

  // ===== Config / resources =====
  std::string pkg_path = PKG_PATH;
  std::string device_path;
  cv::VideoCapture cap_;
  std::unique_ptr<YoloDetect> yolo_;

  // ===== Flow / state =====
  std::atomic<bool> px3_ready_{false};
  bool started_ = false;               // ensure the long loop runs once
  double  servo_x_deg_ = 90;                // last commanded servo angle
  double  servo_y_deg_ = 90; 
  double hfov_deg = 70.4;
  double vfov_deg = 43.3;
  double Xcenter_deg = 90.0;
  double Ycenter_deg = 60.0;
  double y_max_ = 90.0;
  double y_min_ = 20.0;
  // ===== Tracking / control params =====
  int    lost_max_frames_ = 15;
  bool   save_frames_ = false;
  ThirdsTarget thirds_target_ = ::ThirdsTarget::CENTER;
  bool preproc_enable_{false};
  double target_x = -1;
  double target_y = -1;
  int detected_count = 0;
  // ===== Main pipeline (DETECT ↔ TRACK) =====
  void callbackInference();
  bool wait_for_ack_ms(int timeout_ms);
  
  // ===== Utilities =====
  void ComputeYawDeg(const cv::Rect2d& box);
  void ComputePicthDeg(const cv::Rect2d& box);
  void Yaw_publishState(float yaw_deg);
  void Picth_publishState(float pitch_deg);
  void saveThirdsOverlayIfNeeded(const cv::Mat& frame,
                                 const cv::Rect2d& roi_img, 
                                 int frame_id,
                                 const std::string& name_prefix);
};

}  // namespace onnx_inference
#endif  // ONNX_INFERENCE_HPP_
