#include "inference.h"
#include "px3_servo_node.h"  
#include "px_watch_node.h"  

// Headers used in this .cpp but no longer in inference.h
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <string>
#include <filesystem>

#define YOLO_INPUT_H 640
#define YOLO_INPUT_W 640
#define ONNX_YOLO_PATH  "weights/yolov7Tiny_640_640.onnx"
#define CALIB_YAML_PATH "weights/calib_result.yaml"

using namespace std::chrono_literals;

namespace onnx_inference
{

OnnxInferenceNode::OnnxInferenceNode()
: Node("px2")
{
  // -------------------- parameters --------------------
  device_path          = declare_parameter<std::string>("device_path", "/dev/video0");

  // mode parameters
  watch_width_         = declare_parameter<int>   ("watch_width",  320);
  watch_height_        = declare_parameter<int>   ("watch_height", 240);
  watch_fps_           = declare_parameter<double>("watch_fps",    2.0);

  active_width_        = declare_parameter<int>   ("active_width",  1920);
  active_height_       = declare_parameter<int>   ("active_height", 1080);
  active_fps_          = declare_parameter<double>("active_fps",    30.0);

  // motion detection
  motion_diff_thresh_  = declare_parameter<int>   ("motion_diff_thresh",  25);
  motion_ratio_thresh_ = declare_parameter<double>("motion_ratio_thresh", 0.01);
  motion_min_frames_   = declare_parameter<int>   ("motion_min_frames",   2);

  // cooldown
  lost_max_frames_     = declare_parameter<int>("lost_max_frames", 15);

  // misc
  save_frames_         = declare_parameter<bool>       ("save_frames",       false);
  record_video_ = declare_parameter<bool>("record_video",  false); // ★ 追加

  thirds_target_       = vision::thirds::parseThirdsTarget(
                           declare_parameter<std::string>("thirds_target", "center"));
  preproc_enable_      = declare_parameter<bool>       ("preprocess_enable", true);

  x_max_               = declare_parameter<double>("xmax",        180.0);
  x_min_               = declare_parameter<double>("xmin",          0.0);
  y_max_               = declare_parameter<double>("ymax",         90.0);
  y_min_               = declare_parameter<double>("ymin",         20.0);
  x_center_deg_        = declare_parameter<double>("x_center_deg",  90.0);
  y_center_deg_        = declare_parameter<double>("y_center_deg",  60.0);
  
  // -------------------- axis controller init --------------------
  yaw_axis_.Kp           = kp_yaw_;
  yaw_axis_.Kd           = kd_yaw_;
  yaw_axis_.max_step_deg = MAX_STEP;
  yaw_axis_.center_deg   = x_center_deg_;
  yaw_axis_.min_deg      = x_min_;
  yaw_axis_.max_deg      = x_max_;
  yaw_axis_.validate("yaw_axis");   // ← パラメータ検証
  yaw_axis_.reset(0.0);

  pitch_axis_.Kp           = kp_pitch_;
  pitch_axis_.Kd           = kd_pitch_;
  pitch_axis_.max_step_deg = MAX_STEP;
  pitch_axis_.center_deg   = y_center_deg_;
  pitch_axis_.min_deg      = y_min_;
  pitch_axis_.max_deg      = y_max_;
  pitch_axis_.validate("pitch_axis");  // ← パラメータ検証
  pitch_axis_.reset(0.0);

  // -------------------- publishers/subscribers --------------------
  {
    rclcpp::QoS qos(10);
    qos.reliable().durability_volatile();
    pub_abs_ = create_publisher<custom_msgs::msg::AbsResult>("inference", qos);
  }

  // /px_wakeup is a latched signal describing current mode (WATCH=false, ACTIVE=true)
  {
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    wakeup_pub_ = create_publisher<std_msgs::msg::Bool>("px_wakeup", qos);
    // Allow external wakeup requests by subscribing to the same topic.
    wakeup_sub_ = create_subscription<std_msgs::msg::Bool>(
      "px_wakeup", qos,
      [this](const std_msgs::msg::Bool::SharedPtr msg){
        if (msg->data) wakeup_requested_.store(true);
      });
    publishWakeup(false);
  }

  // ACK from px3
  ack_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  rclcpp::SubscriptionOptions opts;
  opts.callback_group = ack_group_;
  px3_ack_sub_ = create_subscription<std_msgs::msg::Bool>(
      "px3_ack", rclcpp::QoS(10),
      [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        if (!m->data) return;
        {
          std::lock_guard<std::mutex> lk(ack_mtx_);
          ack_ready_ = true;
        }
        ack_cv_.notify_one();
      },
      opts);

  // px3_ready (latched)
  {
    auto ready_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    px3_ready_sub_ = create_subscription<std_msgs::msg::Bool>(
      "px3_ready", ready_qos,
      [this](const std_msgs::msg::Bool::SharedPtr msg){
        if (msg->data) {
          px3_ready_ = true;
          RCLCPP_INFO(get_logger(), "px2: received px3_ready=True");
        }
      });
  }

  // -------------------- camera --------------------
  RCLCPP_INFO(get_logger(), "Opening camera at: %s", device_path.c_str());
  cap_.open(device_path);
  if (!cap_.isOpened()) {
    RCLCPP_ERROR(get_logger(), "Failed to open camera device: %s", device_path.c_str());
    throw std::runtime_error("camera open failed");
  }

  // start in WATCH settings
  applyCameraSettings(watch_width_, watch_height_, watch_fps_);
  mode_ = Mode::WATCH;

  // -------------------- calibration + model --------------------
  if (vision::loadCalibrationFile(pkg_path + CALIB_YAML_PATH, active_width_, active_height_, calib_)) {
    RCLCPP_INFO(get_logger(),
      "Loaded calibration: (calib %dx%d -> active %dx%d)",
      calib_.calib_w, calib_.calib_h, active_width_, active_height_);
  } else {
    RCLCPP_WARN(get_logger(), "Calibration not loaded.");
    throw std::runtime_error("Calibration not loaded");
  }

  yolo_ = std::make_unique<YoloDetect>(pkg_path + std::string(ONNX_YOLO_PATH));

  // kick off the state machine loop once
  timer_ = create_wall_timer(50ms, std::bind(&OnnxInferenceNode::callbackInference, this));
}

bool OnnxInferenceNode::applyCameraSettings(int width, int height, double fps)
{
  return vision::capture::applyCameraSettingsToCap(cap_, get_logger(), width, height, fps);
}

bool OnnxInferenceNode::detectMotionByFrameDiff(const cv::Mat& frame_bgr)
{
  cv::Mat gray;
  cv::cvtColor(frame_bgr, gray, cv::COLOR_BGR2GRAY);

  if (gray.cols != watch_width_ || gray.rows != watch_height_) {
    cv::resize(gray, gray, cv::Size(watch_width_, watch_height_), 0, 0, cv::INTER_AREA);
  }

  if (prev_watch_gray_.empty()) {
    gray.copyTo(prev_watch_gray_);
    motion_streak_ = 0;
    return false;
  }

  cv::Mat diff, thr;
  cv::absdiff(gray, prev_watch_gray_, diff);
  cv::threshold(diff, thr, motion_diff_thresh_, 255, cv::THRESH_BINARY);

  const int motion_pixels = cv::countNonZero(thr);
  const double ratio = static_cast<double>(motion_pixels) / (static_cast<double>(watch_width_) * watch_height_);

  prev_watch_gray_ = gray;

  if (ratio > motion_ratio_thresh_) motion_streak_++;
  else motion_streak_ = 0;

  return (motion_streak_ >= motion_min_frames_);
}

void OnnxInferenceNode::publishWakeup(bool on)
{
  std_msgs::msg::Bool m;
  m.data = on;
  wakeup_pub_->publish(m);
}

void OnnxInferenceNode::enterWatchMode()
{
  mode_ = Mode::WATCH;
  no_det_frames_ = 0;
  motion_streak_ = 0;
  prev_watch_gray_.release();

  // ★ 追加: 録画中なら VideoWriter を閉じる
  if (video_open_) {
    video_writer_.release();
    video_open_ = false;
    RCLCPP_INFO(get_logger(), "Recording saved: %s", current_video_path_.c_str());
  }

  applyCameraSettings(watch_width_, watch_height_, watch_fps_);
  publishWakeup(false);

  RCLCPP_INFO(get_logger(), "px2: enter WATCH mode");
}

void OnnxInferenceNode::enterDetectTrackMode()
{
  mode_ = Mode::DETECT_TRACK;
  no_det_frames_ = 0;
  
  yaw_axis_.reset(0.0);
  pitch_axis_.reset(0.0);

  applyCameraSettings(active_width_, active_height_, active_fps_);
  publishWakeup(true);
  // ★ 追加: record_video_ が有効な場合、VideoWriter を開く
  if (record_video_) {
    auto now = std::chrono::system_clock::now();
    auto t   = std::chrono::system_clock::to_time_t(now);
    std::ostringstream ss;
    ss << std::put_time(std::localtime(&t), "%Y%m%d_%H%M%S");

    current_video_path_ =
      (std::filesystem::path(pkg_path) / "data" / ("detect_" + ss.str() + ".mp4")).string();

    const int fourcc = cv::VideoWriter::fourcc('m','p','4','v');
    video_writer_.open(current_video_path_, fourcc, active_fps_,
                       cv::Size(active_width_, active_height_));
    video_open_ = video_writer_.isOpened();

    if (!video_open_)
      RCLCPP_WARN(get_logger(), "VideoWriter open failed: %s", current_video_path_.c_str());
    else
      RCLCPP_INFO(get_logger(), "Recording started: %s", current_video_path_.c_str());
  }
  RCLCPP_INFO(get_logger(), "px2: enter DETECT+TRACK mode");
}

bool OnnxInferenceNode::wait_for_ack_ms(int timeout_ms)
{
  std::unique_lock<std::mutex> lk(ack_mtx_);
  return ack_cv_.wait_for(
      lk, std::chrono::milliseconds(timeout_ms),
      [this]{ return ack_ready_; });
}

void OnnxInferenceNode::computeYawDeg(const cv::Rect2d& box){
  
  const cv::Point2f p_meas = vision::bbox::bboxCenter(box);
  target_x = vision::thirds::thirdsX(active_width_, thirds_target_, p_meas.x);
  const cv::Point2f p_tgt((float)target_x, p_meas.y);

  const double yaw_rad = control::yawErrFromPixels(p_meas, p_tgt, calib_.K, calib_.D);
  servo_x_deg_ = yaw_axis_.updateFromErrorRad(yaw_rad);

  RCLCPP_INFO(get_logger(),
    "yaw_rad=%.3f | err_deg=%.2f | servo_x_deg_=%.2f",
    yaw_rad, yaw_axis_.prev_err_deg, servo_x_deg_);
}

void OnnxInferenceNode::computePitchDeg(const cv::Rect2d& box)
{
  const cv::Point2f p_meas = vision::bbox::bboxCenter(box);
  const double target_y_local = active_height_ * kTargetYRatio;
  target_y = target_y_local;

  const cv::Point2f p_tgt(p_meas.x, (float)target_y_local);

  const double pitch_rad = control::pitchErrFromPixels(p_meas, p_tgt, calib_.K, calib_.D);
  servo_y_deg_ = pitch_axis_.updateFromErrorRad(pitch_rad);

  RCLCPP_INFO(get_logger(),
    "pitch_rad=%.3f | err_deg=%.2f | servo_y_deg_=%.2f",
    pitch_rad, pitch_axis_.prev_err_deg, servo_y_deg_);
}

void OnnxInferenceNode::saveThirdsOverlayIfNeeded(const cv::Mat& frame,
                                                  const cv::Rect2d& roi_img,
                                                  int frame_id,
                                                  const std::string& name_prefix)
{
  if (save_frames_) {
    // --- 従来の画像保存 ---
    if (roi_img.area() < kMinBoxArea) return;

    cv::Mat vis = frame.clone();
    vision::thirds::drawThirdsOverlayXY(vis,
        (target_x >= 0 ? static_cast<int>(std::lround(target_x)) : -1),
        (target_y >= 0 ? static_cast<int>(std::lround(target_y)) : -1),
        {0,255,255}, {0,0,255}, {255,0,255});
    cv::rectangle(vis, roi_img, {0,255,0}, 2);

    const std::filesystem::path out =
    std::filesystem::path(pkg_path) / "data" / (name_prefix + std::to_string(frame_id) + ".png");
    cv::imwrite(out.string(), vis);
  } else if (record_video_) {
    // --- ★ 新規: 動画録画専用関数に委譲 ---
    recordVideoFrameIfNeeded(frame, roi_img);
  }
}

void OnnxInferenceNode::recordVideoFrameIfNeeded(const cv::Mat& frame,
                                                 const cv::Rect2d& roi_img)
{
  if (!video_open_) return;

  cv::Mat vis = frame.clone();
  vision::thirds::drawThirdsOverlayXY(vis,
      (target_x >= 0 ? static_cast<int>(std::lround(target_x)) : -1),
      (target_y >= 0 ? static_cast<int>(std::lround(target_y)) : -1),
      {0,255,255}, {0,0,255}, {255,0,255});

  // roi_img が有効な場合のみ矩形を描画 (kMinBoxArea 未満でも録画は継続)
  if (roi_img.area() >= kMinBoxArea) {
    cv::rectangle(vis, roi_img, {0,255,0}, 2);
  }

  video_writer_.write(vis);
}

void OnnxInferenceNode::publishState(float yaw_deg, float pitch_deg)
{
  // reset ACK flag before publishing to avoid races
  {
    std::lock_guard<std::mutex> lk(ack_mtx_);
    ack_ready_ = false;
  }

  custom_msgs::msg::AbsResult m;
  m.x_angle = yaw_deg;
  m.y_angle = pitch_deg;
  RCLCPP_INFO(this->get_logger(),
      "px2: sent angle in publishState(): X=%.2f Y=%.2f",
      m.x_angle, m.y_angle);
  pub_abs_->publish(m);

  // do not block forever; treat ACK as flow control / health check
  if (!wait_for_ack_ms(kAckTimeoutMs)) {
    RCLCPP_WARN(get_logger(), "px3 ACK timeout; continuing");
  }
}

void OnnxInferenceNode::callbackInference()
{
  if (started_) return;
  started_ = true;

  // Spawn dedicated thread so the executor thread is not blocked
  pipeline_thread_ = std::thread(&OnnxInferenceNode::runPipelineLoop, this);
}


void OnnxInferenceNode::runPipelineLoop()
{
  RCLCPP_INFO(get_logger(), "[px2] Starting WATCH→DETECT+TRACK→COOLDOWN state machine.");

  int frame_id = 0;
  cv::Mat frame;

  while (rclcpp::ok() && cap_.read(frame)) {
    if (frame.empty()) continue;

    if (mode_ == Mode::WATCH) {
      const auto t0 = std::chrono::steady_clock::now();

      const bool motion = detectMotionByFrameDiff(frame);
      const bool ext_wakeup = wakeup_requested_.exchange(false);
      if ((motion || ext_wakeup) && px3_ready_.load()) {
        enterDetectTrackMode();
        continue;
      }

      // throttle loop to requested watch_fps
      const double fps = (watch_fps_ > 0.0 ? watch_fps_ : 2.0);
      const auto period = std::chrono::duration<double>(1.0 / fps);
      const auto dt = std::chrono::steady_clock::now() - t0;
      if (dt < period) {
        std::this_thread::sleep_for(period - dt);
      }

      ++frame_id;
      continue;
    }

    // ===== DETECT+TRACK =====
    //if (preproc_enable_) {
    //  vision::preproc::applyGlobalPreproc(frame, gamma_all, clahe_all, sharp_all, frame);
    //}

    const cv::Size imsz = frame.size();
    cv::Mat inputImage = yolo_->preprocess(frame, YOLO_INPUT_H, YOLO_INPUT_W);
    std::vector<Ort::Value> outputTensors = yolo_->RunInference(inputImage);
    std::vector<Result> results = yolo_->postprocess(imsz, outputTensors);

    cv::Rect2d box = vision::bbox::findBiggestBBox(results);

    if (box.area() >= kMinBoxArea) {
      no_det_frames_ = 0;
      
      computeYawDeg(box);
      computePitchDeg(box);
      publishState(static_cast<float>(servo_x_deg_), static_cast<float>(servo_y_deg_));
      saveThirdsOverlayIfNeeded(frame, box, frame_id, "detect_thirds_");
    } else {
      no_det_frames_++;
      if (no_det_frames_ >= lost_max_frames_) {
        enterWatchMode();
      }
    }

    ++frame_id;
  }
}

} // namespace onnx_inference

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    auto px3_node = std::make_shared<px3_embedded::Px3ServoNode>();
    auto px2_node = std::make_shared<onnx_inference::OnnxInferenceNode>();

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
    exec.add_node(px3_node);
    exec.add_node(px2_node);
    exec.spin();
  } catch (const std::exception& e) {
    std::cerr << "Fatal: " << e.what() << std::endl;
  }
  rclcpp::shutdown();
  return 0;
}