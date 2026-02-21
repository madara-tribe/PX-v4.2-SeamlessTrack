#ifndef ONNX_INFERENCE_HPP_
#define ONNX_INFERENCE_HPP_

#include <chrono>
#include <condition_variable>
#include <memory>
#include <string>
#include <atomic>
#include <cmath>
#include <mutex>
#include <algorithm>
#include <vector>
#include <thread>

#include <opencv2/opencv.hpp>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "custom_msgs/msg/abs_result.hpp"

#define PKG_PATH "/ros2_ws/work/src/px2/"

#include "yolo_inference.h"
#include "vision/camera_calibration.hpp"
#include "vision/thirds_target.hpp"
#include "control/axis_pd_controller.hpp"
#include "vision/bbox_geometry.hpp"
#include "vision/capture_settings.hpp"
//#include "vision/preprocess_global.hpp"

// Compute yaw error [rad] from two image points using calibration
static inline double yawErrFromPixels(const cv::Point2f& pt_meas,
                                      const cv::Point2f& pt_tgt,
                                      const cv::Mat& K, const cv::Mat& D)
{
  std::vector<cv::Point2f> src{pt_meas, pt_tgt}, und;
  cv::undistortPoints(src, und, K, D, cv::noArray(), cv::noArray());
  const float dx = und[1].x - und[0].x; // target - meas
  return std::atan2(dx, 1.0);
}

static inline double pitchErrFromPixels(const cv::Point2f& pt_meas,
                                        const cv::Point2f& pt_tgt,
                                        const cv::Mat& K, const cv::Mat& D)
{
  std::vector<cv::Point2f> src{pt_meas, pt_tgt}, und;
  cv::undistortPoints(src, und, K, D, cv::noArray(), cv::noArray());
  const float dy = und[1].y - und[0].y; // target - meas
  return std::atan2(dy, 1.0);
}

namespace onnx_inference
{
class OnnxInferenceNode : public rclcpp::Node
{
public:
  explicit OnnxInferenceNode();

private:
  enum class Mode { WATCH, DETECT_TRACK };

  // ===== ROS I/O =====
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<custom_msgs::msg::AbsResult>::SharedPtr pub_abs_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr px3_ready_sub_;

  // Wakeup event (latched)
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr wakeup_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr wakeup_sub_;
  std::atomic<bool> wakeup_requested_{false};

  // --- ACK from px3 ---
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr px3_ack_sub_;
  rclcpp::CallbackGroup::SharedPtr ack_group_;
  std::mutex ack_mtx_;
  std::condition_variable ack_cv_;
  bool ack_ready_ = false;
  bool center_sent_ = false;

  // ===== Config / resources =====
  std::string pkg_path = PKG_PATH;
  std::string device_path;
  cv::VideoCapture cap_;
  std::unique_ptr<YoloDetect> yolo_;

  // ===== Flow / state =====
  std::atomic<bool> px3_ready_{false};
  bool started_ = false;
  Mode mode_{Mode::WATCH};

  // Camera settings
  int watch_width_  = 320;
  int watch_height_ = 240;
  double watch_fps_ = 2.0;

  int active_width_  = 1920;
  int active_height_ = 1080;
  double active_fps_ = 30.0;

  // WATCH motion detection (frame differencing)
  int motion_diff_thresh_ = 25;
  double motion_ratio_thresh_ = 0.01;
  int motion_min_frames_ = 2;
  cv::Mat prev_watch_gray_;
  int motion_streak_ = 0;

  // COOLDOWN (no detection frames)
  int no_det_frames_ = 0;

  // Servo state
  double  servo_x_deg_ = 90;
  double  servo_y_deg_ = 90;
  double Xcenter_deg = 90.0;
  double Ycenter_deg = 60.0;
  double y_max_ = 90.0;
  double y_min_ = 20.0;
  double x_max_ = 90.0;
  double x_min_ = 20.0;

  // Axis PD controllers (Plan 4)
  control::AxisPdController yaw_axis_;
  control::AxisPdController pitch_axis_;
  vision::CameraCalib calib_;

  // ===== Control params =====
  int    lost_max_frames_ = 15;
  bool   save_frames_ = false;
  vision::thirds::ThirdsTarget thirds_target_ = vision::thirds::ThirdsTarget::CENTER;
  bool preproc_enable_{false};
  double target_x = -1;
  double target_y = -1;

  // yaw pitch deg
  const double MAX_STEP = 5.0;
  double Ke_gain = 0.6;
  double Kd_gain = 0.6;
  double Ke_picth_gain = 0.6;
  double Kd_pitch_gain = 0.6;

  // ===== Main pipeline =====
  void callbackInference();

  // helpers
  bool applyCameraSettings(int width, int height, double fps);
  bool detectMotionByFrameDiff(const cv::Mat& frame_bgr);
  void enterWatchMode();
  void enterDetectTrackMode();
  void publishWakeup(bool on);

  // servo publish / ack
  bool wait_for_ack_ms(int timeout_ms);
  void ComputeYawDeg(const cv::Rect2d& box);
  void ComputePicthDeg(const cv::Rect2d& box);
  void publishState(float yaw_deg, float pitch_deg);

  // debug
  void saveThirdsOverlayIfNeeded(const cv::Mat& frame,
                                 const cv::Rect2d& roi_img,
                                 int frame_id,
                                 const std::string& name_prefix);
};

}  // namespace onnx_inference
#endif  // ONNX_INFERENCE_HPP_
