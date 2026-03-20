#include "inference.h"
#include "px3_servo_node.h"
#include "px_watch_node.h"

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
  // ★ device_path パラメータは不要（カメラは camera_node が管理）

  watch_width_         = declare_parameter<int>   ("watch_width",  320);
  watch_height_        = declare_parameter<int>   ("watch_height", 240);
  watch_fps_           = declare_parameter<double>("watch_fps",    2.0);

  // ★ Fix: active_width/height のデフォルトを camera_pub の実出力 640x480 に変更
  // 修正前: 1920x1080 → YOLO bbox (640x480 座標系) との不整合で servo が誤動作
  // 修正後: 640x480   → bbox 座標系・calibration・servo 計算が全て一致
  active_width_        = declare_parameter<int>   ("active_width",   640);
  active_height_       = declare_parameter<int>   ("active_height",  480);
  active_fps_          = declare_parameter<double>("active_fps",    30.0);

  motion_diff_thresh_  = declare_parameter<int>   ("motion_diff_thresh",  25);
  motion_ratio_thresh_ = declare_parameter<double>("motion_ratio_thresh", 0.01);
  motion_min_frames_   = declare_parameter<int>   ("motion_min_frames",   2);

  lost_max_frames_     = declare_parameter<int>("lost_max_frames", 15);
  save_frames_         = declare_parameter<bool>("save_frames", false);

  thirds_target_       = vision::thirds::parseThirdsTarget(
                           declare_parameter<std::string>("thirds_target", "center"));
  preproc_enable_      = declare_parameter<bool>("preprocess_enable", true);

  x_max_               = declare_parameter<double>("xmax",         180.0);
  x_min_               = declare_parameter<double>("xmin",           0.0);
  y_max_               = declare_parameter<double>("ymax",          90.0);
  y_min_               = declare_parameter<double>("ymin",          20.0);
  x_center_deg_        = declare_parameter<double>("x_center_deg",  90.0);
  y_center_deg_        = declare_parameter<double>("y_center_deg",  60.0);

  // -------------------- axis controller --------------------
  yaw_axis_.Kp           = kp_yaw_;
  yaw_axis_.Kd           = kd_yaw_;
  yaw_axis_.max_step_deg = MAX_STEP;
  yaw_axis_.center_deg   = x_center_deg_;
  yaw_axis_.min_deg      = x_min_;
  yaw_axis_.max_deg      = x_max_;
  yaw_axis_.validate("yaw_axis");
  yaw_axis_.reset(0.0);

  pitch_axis_.Kp           = kp_pitch_;
  pitch_axis_.Kd           = kd_pitch_;
  pitch_axis_.max_step_deg = MAX_STEP;
  pitch_axis_.center_deg   = y_center_deg_;
  pitch_axis_.min_deg      = y_min_;
  pitch_axis_.max_deg      = y_max_;
  pitch_axis_.validate("pitch_axis");
  pitch_axis_.reset(0.0);

  // -------------------- publishers/subscribers --------------------
  {
    rclcpp::QoS qos(10);
    qos.reliable().durability_volatile();
    pub_abs_ = create_publisher<custom_msgs::msg::AbsResult>("inference", qos);
  }

  {
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    wakeup_pub_ = create_publisher<std_msgs::msg::Bool>("px_wakeup", qos);
    wakeup_sub_ = create_subscription<std_msgs::msg::Bool>(
      "px_wakeup", qos,
      [this](const std_msgs::msg::Bool::SharedPtr msg){
        if (msg->data) wakeup_requested_.store(true);
      });
    publishWakeup(false);
  }

  ack_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  rclcpp::SubscriptionOptions ack_opts;
  ack_opts.callback_group = ack_group_;
  px3_ack_sub_ = create_subscription<std_msgs::msg::Bool>(
      "px3_ack", rclcpp::QoS(10),
      [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        if (!m->data) return;
        { std::lock_guard<std::mutex> lk(ack_mtx_); ack_ready_ = true; }
        ack_cv_.notify_one();
      }, ack_opts);

  {
    // transient_local (latched): px3_node は exec.spin() 前にコンストラクタ内で
    // px3_ready=True を publish する。この QoS により spin() 開始後に
    // px2_node がサブスクライブした時点で latched メッセージが自動配信される。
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

  // /image_raw subscription
  // camera_node が publish したフレームを latest_frame_ に格納する。
  // Reentrant callback group により pipeline_thread_ と並行して受信できる。
  image_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  rclcpp::SubscriptionOptions img_opts;
  img_opts.callback_group = image_cb_group_;
  image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/image_raw", rclcpp::SensorDataQoS(),
      std::bind(&OnnxInferenceNode::imageCallback, this, std::placeholders::_1),
      img_opts);

  RCLCPP_INFO(get_logger(), "px2: waiting for images on /image_raw ...");

  // ★ camera open / applyCameraSettings() は削除（camera_node が管理）

  // -------------------- calibration --------------------
  // active_width/height が 640x480 になったことで calib_ が正しいスケールで読まれる
  if (vision::loadCalibrationFile(pkg_path + CALIB_YAML_PATH, active_width_, active_height_, calib_)) {
    RCLCPP_INFO(get_logger(), "Loaded calibration: (calib %dx%d -> active %dx%d)",
      calib_.calib_w, calib_.calib_h, active_width_, active_height_);
  } else {
    RCLCPP_WARN(get_logger(), "Calibration not loaded.");
    throw std::runtime_error("Calibration not loaded");
  }

  // YOLO ロードは runPipelineLoop() 内で最初フレーム受信後に実行する。
  // 理由: コンストラクタ内での YOLO ロードは大量 CPU/メモリを消費し、
  //       camera_pub の V4L2 warm-up と競合して "s >= 0" crash を引き起こす。

  timer_ = create_wall_timer(50ms, std::bind(&OnnxInferenceNode::callbackInference, this));
}

// /image_raw コールバック: フレームを latest_frame_ に格納するだけ
void OnnxInferenceNode::imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
{
  try {
    cv::Mat frame = cv_bridge::toCvCopy(msg, "bgr8")->image;
    {
      std::lock_guard<std::mutex> lk(frame_mtx_);
      latest_frame_ = frame;
    }
    frame_ready_.store(true);
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_ERROR(get_logger(), "cv_bridge exception: %s", e.what());
  }
}

bool OnnxInferenceNode::detectMotionByFrameDiff(const cv::Mat& frame_bgr)
{
  cv::Mat gray;
  cv::cvtColor(frame_bgr, gray, cv::COLOR_BGR2GRAY);

  if (gray.cols != watch_width_ || gray.rows != watch_height_)
    cv::resize(gray, gray, cv::Size(watch_width_, watch_height_), 0, 0, cv::INTER_AREA);

  if (prev_watch_gray_.empty()) {
    gray.copyTo(prev_watch_gray_);
    motion_streak_ = 0;
    return false;
  }

  cv::Mat diff, thr;
  cv::absdiff(gray, prev_watch_gray_, diff);
  cv::threshold(diff, thr, motion_diff_thresh_, 255, cv::THRESH_BINARY);

  const int motion_pixels = cv::countNonZero(thr);
  const double ratio = static_cast<double>(motion_pixels)
                     / (static_cast<double>(watch_width_) * watch_height_);
  prev_watch_gray_ = gray;

  if (ratio > motion_ratio_thresh_) motion_streak_++;
  else                              motion_streak_ = 0;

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
  // applyCameraSettings() は削除（camera_node 管轄）
  publishWakeup(false);
  RCLCPP_INFO(get_logger(), "px2: enter WATCH mode");
}

void OnnxInferenceNode::enterDetectTrackMode()
{
  mode_ = Mode::DETECT_TRACK;
  no_det_frames_ = 0;
  yaw_axis_.reset(0.0);
  pitch_axis_.reset(0.0);
  // applyCameraSettings() は削除（camera_node 管轄）
  publishWakeup(true);
  RCLCPP_INFO(get_logger(), "px2: enter DETECT+TRACK mode");
}

bool OnnxInferenceNode::wait_for_ack_ms(int timeout_ms)
{
  std::unique_lock<std::mutex> lk(ack_mtx_);
  return ack_cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms),
                          [this]{ return ack_ready_; });
}

void OnnxInferenceNode::computeYawDeg(const cv::Rect2d& box)
{
  const cv::Point2f p_meas = vision::bbox::bboxCenter(box);
  target_x = vision::thirds::thirdsX(active_width_, thirds_target_, p_meas.x);
  const cv::Point2f p_tgt((float)target_x, p_meas.y);

  const double yaw_rad = control::yawErrFromPixels(p_meas, p_tgt, calib_.K, calib_.D);
  servo_x_deg_ = yaw_axis_.updateFromErrorRad(yaw_rad);

  RCLCPP_INFO(get_logger(), "yaw_rad=%.3f | err_deg=%.2f | servo_x_deg_=%.2f",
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

  RCLCPP_INFO(get_logger(), "pitch_rad=%.3f | err_deg=%.2f | servo_y_deg_=%.2f",
    pitch_rad, pitch_axis_.prev_err_deg, servo_y_deg_);
}

void OnnxInferenceNode::publishState(float yaw_deg, float pitch_deg)
{
  { std::lock_guard<std::mutex> lk(ack_mtx_); ack_ready_ = false; }

  custom_msgs::msg::AbsResult m;
  m.x_angle = yaw_deg;
  m.y_angle = pitch_deg;
  RCLCPP_INFO(get_logger(), "px2: publishState X=%.2f Y=%.2f", m.x_angle, m.y_angle);
  pub_abs_->publish(m);

  if (!wait_for_ack_ms(kAckTimeoutMs))
    RCLCPP_WARN(get_logger(), "px3 ACK timeout; continuing");
}

void OnnxInferenceNode::saveThirdsOverlayIfNeeded(const cv::Mat& frame,
                                                  const cv::Rect2d& roi_img,
                                                  int frame_id,
                                                  const std::string& name_prefix)
{
  if (!save_frames_) return;
  if (roi_img.area() < kMinBoxArea) return;

  cv::Mat vis = frame.clone();
  vision::thirds::drawThirdsOverlayXY(vis,
      (target_x >= 0 ? static_cast<int>(std::lround(target_x)) : -1),
      (target_y >= 0 ? static_cast<int>(std::lround(target_y)) : -1),
      {0,255,255}, {0,0,255}, {255,0,255});
  cv::rectangle(vis, roi_img, {0,255,0}, 2);

  const std::filesystem::path out =
    std::filesystem::path(pkg_path) / "data"
    / (name_prefix + std::to_string(frame_id) + ".png");
  cv::imwrite(out.string(), vis);
}

void OnnxInferenceNode::callbackInference()
{
  if (started_) return;
  started_ = true;
  pipeline_thread_ = std::thread(&OnnxInferenceNode::runPipelineLoop, this);
}

void OnnxInferenceNode::runPipelineLoop()
{
  RCLCPP_INFO(get_logger(), "[px2] Starting WATCH->DETECT+TRACK state machine.");

  // Step1: 最初のフレームが届くまで待機
  // camera_node の warm-up（~5-15s）が完了してフレームが流れてくるまでブロックする。
  // TimerAction で px2 起動を 20s 遅延させているため、
  // 通常この時点で既に /image_raw が流れている。
  RCLCPP_INFO(get_logger(), "[px2] Waiting for first frame from /image_raw ...");
  while (rclcpp::ok() && !frame_ready_.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  if (!rclcpp::ok()) return;
  RCLCPP_INFO(get_logger(), "[px2] First frame received.");

  // Step2: フレーム受信確認後に YOLO をロード
  // camera_node の warm-up 完了後なので V4L2 バッファは既に安定しており競合しない。
  RCLCPP_INFO(get_logger(), "[px2] Loading YOLO model...");
  try {
    yolo_ = std::make_unique<YoloDetect>(pkg_path + std::string(ONNX_YOLO_PATH));
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "[px2] YOLO load failed: %s", e.what());
    return;
  }
  RCLCPP_INFO(get_logger(), "[px2] YOLO model loaded. Starting pipeline.");

  int frame_id = 0;
  cv::Mat frame;

  while (rclcpp::ok()) {
    // latest_frame_ を取得
    // empty() のとき即 continue すると CPU 100% busy-wait になるため sleep を挟む
    {
      std::lock_guard<std::mutex> lk(frame_mtx_);
      if (!latest_frame_.empty()) {
        frame = latest_frame_.clone();
      }
    }
    if (frame.empty()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      continue;
    }

    // ===== WATCH mode =====
    if (mode_ == Mode::WATCH) {
      const auto t0 = std::chrono::steady_clock::now();

      const bool motion     = detectMotionByFrameDiff(frame);
      const bool ext_wakeup = wakeup_requested_.exchange(false);

      // WATCH → DETECT+TRACK: モーション検知 or 外部 wakeup & px3 準備完了
      if ((motion || ext_wakeup) && px3_ready_.load()) {
        enterDetectTrackMode();
        continue;
      }

      const double fps  = (watch_fps_ > 0.0 ? watch_fps_ : 2.0);
      const auto period = std::chrono::duration<double>(1.0 / fps);
      const auto dt     = std::chrono::steady_clock::now() - t0;
      if (dt < period) std::this_thread::sleep_for(period - dt);

      ++frame_id;
      continue;
    }

    // ===== DETECT+TRACK mode =====
    const cv::Size imsz = frame.size();
    cv::Mat inputImage            = yolo_->preprocess(frame, YOLO_INPUT_H, YOLO_INPUT_W);
    std::vector<Ort::Value> outputTensors = yolo_->RunInference(inputImage);
    std::vector<r> results        = yolo_->postprocess(imsz, outputTensors);

    cv::Rect2d box = vision::bbox::findBiggestBBox(results);

    if (box.area() >= kMinBoxArea) {
      no_det_frames_ = 0;
      computeYawDeg(box);
      computePitchDeg(box);
      publishState(static_cast<float>(servo_x_deg_), static_cast<float>(servo_y_deg_));
      saveThirdsOverlayIfNeeded(frame, box, frame_id, "detect_thirds_");
    } else {
      no_det_frames_++;
      // DETECT+TRACK → WATCH: 検出が lost_max_frames_ フレーム連続で失敗
      if (no_det_frames_ >= lost_max_frames_)
        enterWatchMode();
    }

    ++frame_id;
  }
}

} // namespace onnx_inference

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    // px3_node (Px3ServoNode) と px2_node (OnnxInferenceNode) を
    // 同一プロセス内の MultiThreadedExecutor で並列実行する。
    // px3_node コンストラクタ内: Arduino reset 待ち (4s) + servo 初期化
    // px2_node コンストラクタ内: calibration ロード (軽量)
    // → 両方合わせても camera_node の warm-up (~5-15s) より短い。
    //   launch の TimerAction (20s delay) により、
    //   このプロセスが起動する頃には camera_node が既にフレームを publish している。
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
