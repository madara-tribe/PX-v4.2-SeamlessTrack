#ifndef ONNX_INFERENCE_HPP_
#define ONNX_INFERENCE_HPP_

// --- Standard library (only what this header directly needs) ---
#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>   // kept: will be needed when pipeline_thread_ is added (item 1)
#include <vector>
#include <filesystem>
#include <fstream> 

// --- OpenCV (minimal: only types used in member declarations / method signatures) ---
#include <opencv2/core.hpp>     // cv::Mat, cv::Rect2d, cv::Point2f
#include <opencv2/videoio.hpp>  // cv::VideoCaptur#ifndef ONNX_INFERENCE_HPP_
#define ONNX_INFERENCE_HPP_

// --- Standard library (only what this header directly needs) ---
#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>   // kept: will be needed when pipeline_thread_ is added (item 1)
#include <vector>

// --- OpenCV (minimal: only types used in member declarations / method signatures) ---
#include <opencv2/core.hpp>     // cv::Mat, cv::Rect2d, cv::Point2f
#include <opencv2/videoio.hpp>  // cv::VideoCapture
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>

// --- ROS2 ---
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "custom_msgs/msg/abs_result.hpp"

// --- Project ---
#include "yolo_inference.h"
#include "vision/camera_calibration.hpp"
#include "vision/thirds_target.hpp"
#include "control/axis_pd_controller.hpp"
#include "vision/bbox_geometry.hpp"
#include "vision/capture_settings.hpp"
//#include "vision/preprocess_global.hpp"

namespace onnx_inference
{
  // instruction 10: constexpr in namespace scope — no macro pollution, type-safe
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
  //bool center_sent_ = false;

  // ===== Config / resources =====
  std::string pkg_path = kPkgPath;
  std::string device_path;
  cv::VideoCapture cap_;
  std::unique_ptr<YoloDetect> yolo_;

  // ===== Flow / state =====
  std::atomic<bool> px3_ready_{false};
  bool started_ = false;
  std::thread pipeline_thread_;  // dedicated pipeline thread (item 1)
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
  double x_center_deg_ = 90.0;
  double y_center_deg_ = 60.0;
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
  static constexpr double kMinBoxArea   = 1.0;   // minimum valid detection area (px^2)
  static constexpr double kTargetYRatio = 0.5;   // vertical target position ratio (center)
  static constexpr int    kAckTimeoutMs = 10;     // px3 ACK wait timeout [ms]
  const double MAX_STEP = 5.0;
  double kp_yaw_   = 0.6;
  double kd_yaw_   = 0.6;
  double kp_pitch_ = 0.6;
  double kd_pitch_ = 0.6;

  // add new
  bool   record_video_ = false;   // ★ 追加: 動画録画フラグ
  // ★ 追加: VideoWriter 関連メンバ
  cv::VideoWriter video_writer_;
  bool        video_open_        = false;
  std::filesystem::path current_video_path_;
  // ★ 追加: CSV評価ログ
  std::ofstream         csv_writer_;
  bool                  csv_open_  = false;
  std::filesystem::path current_csv_path_;
  int64_t               detect_start_time_ms_ = 0;  // detect mode開始時刻

  // ===== Main pipeline =====
  void callbackInference();   // timer cb: fires once, spawns pipeline_thread_
  void runPipelineLoop();     // blocking loop running in pipeline_thread_

  // helpers
  bool applyCameraSettings(int width, int height, double fps);
  bool detectMotionByFrameDiff(const cv::Mat& frame_bgr);
  void enterWatchMode();
  void enterDetectTrackMode();
  void publishWakeup(bool on);

  // servo publish / ack
  bool wait_for_ack_ms(int timeout_ms);
  void computeYawDeg(const cv::Rect2d& box);
  void computePitchDeg(const cv::Rect2d& box);
  void publishState(float yaw_deg, float pitch_deg);

  // debug
  void saveThirdsOverlayIfNeeded(const cv::Mat& frame,
                                 const cv::Rect2d& roi_img,
                                 int frame_id,
                                 const std::string& name_prefix);
  // helpers に追加
  void recordVideoFrameIfNeeded(const cv::Mat& frame,
                              const cv::Rect2d& roi_img);
  void writeEvalLog(int frame_id, bool detected,          // ★ 追加
                  double bbox_cx, double bbox_cy);
};

}  // namespace onnx_inference
#endif  // ONNX_INFERENCE_HPP_