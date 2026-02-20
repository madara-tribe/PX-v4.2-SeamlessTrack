#include "inference.h"
#include "px3_servo_node.h"  
#include "px_watch_node.h"  

#define ONNX_YOLO_PATH "/weights/yolov7Tiny_640_640.onnx"
#define YOLO_INPUT_H 640
#define YOLO_INPUT_W 640
#define ARK_TIME 10
#define CALIB_YAML_PATH "/weights/calib_result.yaml"

using namespace std::chrono_literals;

// ========================= Calibration state (file-scope) ======================
static cv::Mat gK, gD;
static bool g_calib_loaded = false;
static int  g_calib_w = 0, g_calib_h = 0;

static bool loadCalibrationFile(const std::string& yaml_path, int runtime_w, int runtime_h)
{
  cv::FileStorage fs(yaml_path, cv::FileStorage::READ);
  if (!fs.isOpened()) return false;

  cv::Mat K, D;
  fs["camera_matrix"] >> K;
  fs["dist_coeffs"]   >> D;
  fs["image_width"]   >> g_calib_w;
  fs["image_height"]  >> g_calib_h;
  fs.release();

  if (K.empty() || D.empty() || g_calib_w <= 0 || g_calib_h <= 0) return false;

  // scale intrinsics to runtime size
  const double sx = double(runtime_w) / double(g_calib_w);
  const double sy = double(runtime_h) / double(g_calib_h);
  cv::Mat Ks = K.clone();
  Ks.at<double>(0,0) *= sx;   // fx
  Ks.at<double>(1,1) *= sy;   // fy
  Ks.at<double>(0,2) *= sx;   // cx
  Ks.at<double>(1,2) *= sy;   // cy

  gK = Ks;
  gD = D.clone();
  g_calib_loaded = true;
  return true;
}

namespace onnx_inference
{

OnnxInferenceNode::OnnxInferenceNode()
: Node("px2")
{
  // -------------------- parameters --------------------
  declare_parameter<std::string>("device_path", "/dev/video0");

  // mode parameters
  declare_parameter<int>("watch_width", 320);
  declare_parameter<int>("watch_height", 240);
  declare_parameter<double>("watch_fps", 2.0);

  declare_parameter<int>("active_width", 1920);
  declare_parameter<int>("active_height", 1080);
  declare_parameter<double>("active_fps", 30.0);

  // motion detection
  declare_parameter<int>("motion_diff_thresh", 25);
  declare_parameter<double>("motion_ratio_thresh", 0.01);
  declare_parameter<int>("motion_min_frames", 2);

  // cooldown
  declare_parameter<int>("lost_max_frames", 15);

  // misc
  declare_parameter<bool>("save_frames", false);
  declare_parameter<std::string>("thirds_target_", "center");
  declare_parameter<bool>("preprocess_enable", true);
  declare_parameter<double>("xmax", 180.0);
  declare_parameter<double>("xmin", 0.0);
  declare_parameter<double>("ymax", 90.0);
  declare_parameter<double>("ymin", 20.0);
  declare_parameter<double>("Xcenter_deg", 90.0);
  declare_parameter<double>("Ycenter_deg", 60.0);

  device_path       = get_parameter("device_path").as_string();

  watch_width_      = get_parameter("watch_width").as_int();
  watch_height_     = get_parameter("watch_height").as_int();
  watch_fps_        = get_parameter("watch_fps").as_double();

  active_width_     = get_parameter("active_width").as_int();
  active_height_    = get_parameter("active_height").as_int();
  active_fps_       = get_parameter("active_fps").as_double();

  motion_diff_thresh_  = get_parameter("motion_diff_thresh").as_int();
  motion_ratio_thresh_ = get_parameter("motion_ratio_thresh").as_double();
  motion_min_frames_   = get_parameter("motion_min_frames").as_int();

  lost_max_frames_  = get_parameter("lost_max_frames").as_int();

  save_frames_      = get_parameter("save_frames").as_bool();
  thirds_target_    = parseThirdsTarget(get_parameter("thirds_target_").as_string());
  preproc_enable_   = get_parameter("preprocess_enable").as_bool();

  x_max_            = get_parameter("xmax").as_double();
  x_min_            = get_parameter("xmin").as_double();
  y_max_            = get_parameter("ymax").as_double();
  y_min_            = get_parameter("ymin").as_double();
  Xcenter_deg       = get_parameter("Xcenter_deg").as_double();
  Ycenter_deg       = get_parameter("Ycenter_deg").as_double();

  // -------------------- axis controller init (Plan 4) --------------------
  yaw_axis_.Kp = Ke_gain;
  yaw_axis_.Kd = Kd_gain;
  yaw_axis_.max_step_deg = MAX_STEP;
  yaw_axis_.center_deg = Xcenter_deg;
  yaw_axis_.min_deg = x_min_;
  yaw_axis_.max_deg = x_max_;
  yaw_axis_.reset(0.0);

  pitch_axis_.Kp = Ke_picth_gain;   // keep your current variable name
  pitch_axis_.Kd = Kd_pitch_gain;
  pitch_axis_.max_step_deg = MAX_STEP;
  pitch_axis_.center_deg = Ycenter_deg;
  pitch_axis_.min_deg = y_min_;
  pitch_axis_.max_deg = y_max_;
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
  if (loadCalibrationFile(pkg_path + CALIB_YAML_PATH, active_width_, active_height_)) {
    RCLCPP_INFO(get_logger(),
      "Loaded calibration: (calib %dx%d -> active %dx%d)",
      g_calib_w, g_calib_h, active_width_, active_height_);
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
  return applyCameraSettingsToCap(cap_, get_logger(), width, height, fps);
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

  RCLCPP_INFO(get_logger(), "px2: enter DETECT+TRACK mode");
}

bool OnnxInferenceNode::wait_for_ack_ms(int timeout_ms)
{
  std::unique_lock<std::mutex> lk(ack_mtx_);
  return ack_cv_.wait_for(
      lk, std::chrono::milliseconds(timeout_ms),
      [this]{ return ack_ready_; });
}

void OnnxInferenceNode::ComputeYawDeg(const cv::Rect2d& box){
  /*
  - Using past data (prev_err_deg_) helps avoid servo jitter and sudden jumps.
  - ke_gain : gain parameter for err_deg
  - Kd_gain : gain parameter for d_err_deg
  */
  const cv::Point2f p_meas = bboxCenter(box);

  target_x = thirdsX(active_width_, thirds_target_, p_meas.x);
  const cv::Point2f p_tgt((float)target_x, p_meas.y);

  const double yaw_rad = yawErrFromPixels(p_meas, p_tgt, gK, gD);
  servo_x_deg_ = yaw_axis_.updateFromErrorRad(yaw_rad);

  RCLCPP_INFO(get_logger(),
    "yaw_rad=%.3f | err_deg=%.2f | servo_x_deg_=%.2f",
    yaw_rad, yaw_axis_.prev_err_deg, servo_x_deg_);
}

void OnnxInferenceNode::ComputePicthDeg(const cv::Rect2d& box)
{
  const cv::Point2f p_meas = bboxCenter(box);

  const double target_y_local = active_height_ * 0.5;
  target_y = target_y_local;

  const cv::Point2f p_tgt(p_meas.x, (float)target_y_local);

  const double pitch_rad = pitchErrFromPixels(p_meas, p_tgt, gK, gD);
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
  if (!save_frames_) return;
  if (roi_img.area() < 1.0) return; // avoid disk spam

  cv::Mat vis = frame.clone();
  drawThirdsOverlayXY(vis,
                      (target_x >= 0 ? static_cast<int>(std::lround(target_x)) : -1),
                      (target_y >= 0 ? static_cast<int>(std::lround(target_y)) : -1),
                      /*grid*/ {0,255,255}, /*x_color*/ {0,0,255}, /*y_color*/ {255,0,255});
  cv::rectangle(vis, roi_img, {0,255,0}, 2);

  const std::string out = pkg_path + "data/" + name_prefix + std::to_string(frame_id) + ".png";
  cv::imwrite(out, vis);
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
  pub_abs_->publish(m);

  // do not block forever; treat ACK as flow control / health check
  if (!wait_for_ack_ms(ARK_TIME)) {
    RCLCPP_WARN(get_logger(), "px3 ACK timeout; continuing");
  }
}

void OnnxInferenceNode::callbackInference()
{
  if (started_) return;
  started_ = true;

  if (!center_sent_) {
    publishState(static_cast<float>(Xcenter_deg), static_cast<float>(Ycenter_deg));
    center_sent_ = true;
    RCLCPP_INFO(this->get_logger(),
      "px2: initial center sent via publishState(): X=%.2f Y=%.2f",
      Xcenter_deg, Ycenter_deg);
  }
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
    if (preproc_enable_) {
      applyGlobalPreproc(frame, gamma_all, clahe_all, sharp_all, frame);
    }

    const cv::Size imsz = frame.size();
    cv::Mat inputImage = yolo_->preprocess(frame, YOLO_INPUT_H, YOLO_INPUT_W);
    std::vector<Ort::Value> outputTensors = yolo_->RunInference(inputImage);
    std::vector<Result> results = yolo_->postprocess(imsz, outputTensors);

    cv::Rect2d box = findBiggestBBox(results);

    if (box.area() >= 1.0) {
      no_det_frames_ = 0;

      ComputeYawDeg(box);
      ComputePicthDeg(box);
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
