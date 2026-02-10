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
#include "composition_tool.h"
#include "utils.h"
// Compute yaw error [rad] from two image points using calibration
static inline double yawErrFromPixels(const cv::Point2f& pt_meas,
                                      const cv::Point2f& pt_tgt,
                                      const cv::Mat& K, const cv::Mat& D)
{
  std::vector<cv::Point2f> src{pt_meas, pt_tgt}, und;
  cv::undistortPoints(src, und, K, D, cv::noArray(), cv::noArray()); // -> normalized coords
  // Delta on normalized plane (z=1). X diff maps to yaw for small angles.
  const float dx = und[1].x - und[0].x; // target - meas (positive = need to yaw +)
  return std::atan2(dx, 1.0);           // yaw error (rad)
}

static inline double pitchErrFromPixels(const cv::Point2f& pt_meas,
                                        const cv::Point2f& pt_tgt,
                                        const cv::Mat& K, const cv::Mat& D)
{
  // 1) undistort to normalized camera plane (z = 1)
  std::vector<cv::Point2f> src{pt_meas, pt_tgt}, und;
  cv::undistortPoints(src, und, K, D, cv::noArray(), cv::noArray());

  // 2) vertical delta on normalized plane.
  //    target - meas:
  //    dy > 0 means target is "below" meas in normalized coords.
  const float dy = und[1].y - und[0].y;

  // 3) small-angle approximation: pitch ≈ dy when z=1 -> atan2(dy, 1)
  return std::atan2(dy, 1.0);   // pitch error (rad)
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
  bool center_sent_ = true;

  // ===== Config / resources =====
  std::string pkg_path = PKG_PATH;
  std::string device_path;
  cv::VideoCapture cap_;
  std::unique_ptr<YoloDetect> yolo_;

  // ===== Flow / state =====
  std::atomic<bool> px3_ready_{false};
  bool started_ = false;               // ensure the long loop runs once
  double  servo_x_deg_ = 90;                
  double  servo_y_deg_ = 90; 
  double Xcenter_deg = 90.0;
  double Ycenter_deg = 60.0;
  double y_max_ = 90.0;
  double y_min_ = 20.0;
  double x_max_ = 90.0;
  double x_min_ = 20.0;
  // ===== Tracking / control params =====
  int    lost_max_frames_ = 15;
  bool   save_frames_ = false;
  ThirdsTarget thirds_target_ = ::ThirdsTarget::CENTER;
  bool preproc_enable_{false};
  double target_x = -1;
  double target_y = -1;
  
  // yaw pitch deg
  double yaw_deg_ = 0.0;
  double prev_yawerr_deg_ = 0.0;
  double pitch_deg_ = 0.0;
  double prev_pitch_err_deg_ = 0.0;
  const double MAX_STEP = 5.0;
  double Ke_gain = 0.6;
  double Kd_gain = 0.6;
  double Ke_picth_gain = 0.6;
  double Kd_pitch_gain = 0.6;
  
  // ===== Main pipeline =====
  void callbackInference();
  bool wait_for_ack_ms(int timeout_ms);
  void ComputeYawDeg(const cv::Rect2d& box);
  void ComputePicthDeg(const cv::Rect2d& box);
  void publishState(float yaw_deg, float pitch_deg);
  void saveThirdsOverlayIfNeeded(const cv::Mat& frame,
                                 const cv::Rect2d& roi_img, 
                                 int frame_id,
                                 const std::string& name_prefix);
};

}  // namespace onnx_inference
#endif  // ONNX_INFERENCE_HPP_