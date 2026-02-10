#include "inference.h"
#include "px3_servo_node.h"  
#define ONNX_YOLO_PATH "/weights/yolov7Tiny_640_640.onnx"
#define YOLO_INPUT_H 640
#define YOLO_INPUT_W 640
#define IMG_WIDTH 1920
#define IMG_HEIGHT 1080
#define ARK_TIME 10
#define CALIB_YAML_PATH "/weights/calib_result.yaml" 

using namespace std::chrono_literals;

// ========================= New: Calibration state (file-scope) ======================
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
  // ----- Params -----
  this->declare_parameter<std::string>("device_path", "/dev/video0");
  this->declare_parameter<int>("lost_max_frames", 15);
  this->declare_parameter<bool>("save_frames", false);
  this->declare_parameter<std::string>("thirds_target_", "center");
  this->declare_parameter<bool>("preprocess_enable", true);
  this->declare_parameter<double>("xmax", 180.0);
  this->declare_parameter<double>("xmin", 0.0);
  this->declare_parameter<double>("ymax", 90.0);
  this->declare_parameter<double>("ymin", 20.0);
  this->declare_parameter<double>("Xcenter_deg", 90.0);
  this->declare_parameter<double>("Ycenter_deg", 60.0);
  
  device_path       = this->get_parameter("device_path").as_string();
  lost_max_frames_  = this->get_parameter("lost_max_frames").as_int();
  save_frames_      = this->get_parameter("save_frames").as_bool();
  thirds_target_     = parseThirdsTarget(this->get_parameter("thirds_target_").as_string());
  preproc_enable_ = this->get_parameter("preprocess_enable").as_bool();  
  x_max_ = this->get_parameter("xmax").as_double();  
  x_min_ = this->get_parameter("xmin").as_double();  
  y_max_ = this->get_parameter("ymax").as_double();  
  y_min_ = this->get_parameter("ymin").as_double();  
  Xcenter_deg = this->get_parameter("Xcenter_deg").as_double();  
  Ycenter_deg = this->get_parameter("Ycenter_deg").as_double();  
  // ----- Publisher for servo setpoints -----
  rclcpp::QoS qos(10);
  qos.reliable().durability_volatile(); // stream; don"t latch servo commands
  pub_abs_ = this->create_publisher<custom_msgs::msg::AbsResult>("inference", qos);
  
  // Create a reentrant group so ACK callback can run while we wait
  ack_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  rclcpp::SubscriptionOptions opts;
  opts.callback_group = ack_group_;
  
  px3_ack_sub_ = this->create_subscription<std_msgs::msg::Bool>(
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

  // ----- px3_ready (latched) -----
  rclcpp::QoS ready_qos(1);
  ready_qos.reliable().transient_local();  // receive latched True
  px3_ready_sub_ = this->create_subscription<std_msgs::msg::Bool>(
    "px3_ready", ready_qos,
    [this](const std_msgs::msg::Bool::SharedPtr msg){
      if (msg->data) {
        px3_ready_ = true;
        RCLCPP_INFO(this->get_logger(), "px2: received px3_ready=True");
      }
    });
  
  // ----- Open camera -----
  RCLCPP_INFO(this->get_logger(), "Opening camera at: %s", device_path.c_str());
  cap_.open(device_path); // optionally: cap_.open(device_path, cv::CAP_V4L2);
  if (!cap_.isOpened()) {
    RCLCPP_ERROR(this->get_logger(), "Failed to open camera device: %s", device_path.c_str());
    rclcpp::shutdown();
    return;
  }
  cap_.set(cv::CAP_PROP_FPS, 30);
  cap_.set(cv::CAP_PROP_FRAME_WIDTH, IMG_WIDTH);
  cap_.set(cv::CAP_PROP_FRAME_HEIGHT, IMG_HEIGHT);
  
  // ---- Load calibration (scale to runtime size) ----
  if (loadCalibrationFile(pkg_path + CALIB_YAML_PATH, IMG_WIDTH, IMG_HEIGHT)) {
      RCLCPP_INFO(this->get_logger(),
        "Loaded calibration: (calib %dx%d -> runtime %dx%d)",
        g_calib_w, g_calib_h, IMG_WIDTH, IMG_HEIGHT);
  } else {
    RCLCPP_WARN(this->get_logger(), "Calibration not loaded; fallback to HFOV.");
  }
  
  // ---- Load YOLO once ----
  yolo_ = std::make_unique<YoloDetect>(pkg_path + std::string(ONNX_YOLO_PATH));

  // Run the pipeline once when allowed
  timer_ = this->create_wall_timer(50ms, std::bind(&OnnxInferenceNode::callbackInference, this));
}

// Block until ACK or timeout
bool OnnxInferenceNode::wait_for_ack_ms(int timeout_ms)
{
  std::unique_lock<std::mutex> lk(ack_mtx_);
  ack_ready_ = false;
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
  const double cx = box.x + 0.5 * box.width;
  const double cy = box.y + 0.5 * box.height;
  target_x = thirdsX(IMG_WIDTH, thirds_target_, cx);
  const cv::Point2f p_meas((float)cx,       (float)cy);
  const cv::Point2f p_tgt ((float)target_x, (float)cy);
  const double yaw_rad = yawErrFromPixels(p_meas, p_tgt, gK, gD);
  double err = yaw_rad;
  double err_deg = err * 180.0 / M_PI;  
  double d_err_deg = err_deg - prev_yawerr_deg_; 
  double delta_deg = Ke_gain * err_deg + Kd_gain * d_err_deg;
  delta_deg = std::clamp(delta_deg, -MAX_STEP, MAX_STEP);
  yaw_deg_ += delta_deg;
  double servo = Xcenter_deg + yaw_deg_;
  servo_x_deg_ = std::clamp(servo, x_min_, x_max_);
  prev_yawerr_deg_ = err_deg;
  RCLCPP_INFO(this->get_logger(),
    "yaw_rad=%.3f | err_deg=%.2f | prev_err_deg_=%.2f | servo_x_deg_=%.2f",
    yaw_rad, err_deg, prev_yawerr_deg_, servo_x_deg_);
}
void OnnxInferenceNode::ComputePicthDeg(const cv::Rect2d& box){
  const double cx = box.x + 0.5 * box.width;
  const double cy = box.y + 0.5 * box.height;
  const double target_y = IMG_HEIGHT / 2.0;

  const cv::Point2f p_meas((float)cx,       (float)cy);
  const cv::Point2f p_tgt ((float)cx, (float)target_y);
  const double pitch_rad = pitchErrFromPixels(p_meas, p_tgt, gK, gD);

  double err      = pitch_rad;
  double err_deg  = err * 180.0 / M_PI;
  double d_err_deg = err_deg - prev_pitch_err_deg_;
  double delta_deg = Ke_picth_gain * err_deg + Kd_pitch_gain * d_err_deg;
  delta_deg = std::clamp(delta_deg, -MAX_STEP, MAX_STEP);

  pitch_deg_ += delta_deg;
  double servo = Ycenter_deg + pitch_deg_;
  servo_y_deg_ = std::clamp(servo, y_min_, y_max_);
  prev_pitch_err_deg_ = err_deg;
  RCLCPP_INFO(this->get_logger(),
    "pitch_rad=%.3f | err_deg=%.2f | prev_pitch_err_deg_=%.2f | servo_y_deg_=%.2f",
    pitch_rad, err_deg, prev_pitch_err_deg_, servo_y_deg_);
}

void OnnxInferenceNode::saveThirdsOverlayIfNeeded(const cv::Mat& frame,
                                                  const cv::Rect2d& roi_img,
                                                  int frame_id,
                                                  const std::string& name_prefix)
{
  if (!this->save_frames_) return;
  cv::Mat vis = frame.clone();
  //   X: (target_x, H/2), color red
  //   Y: (W/2, target_y), color magenta
  drawThirdsOverlayXY(vis,
                      (target_x >= 0 ? static_cast<int>(std::lround(target_x)) : -1),
                      (target_y >= 0 ? static_cast<int>(std::lround(target_y)) : -1),
                      /*grid*/ {0,255,255}, /*x_color*/ {0,0,255}, /*y_color*/ {255,0,255});
  cv::rectangle(vis, roi_img, {0,255,0}, 2);
  const std::string out = this->pkg_path + "data/" + name_prefix
                        + std::to_string(frame_id) + ".png";
  std::cout << "image saved!: " << out << std::endl;
  cv::imwrite(out, vis);
}

void OnnxInferenceNode::callbackInference()
{
  // ensure we start only once, and only after px3_ready flips us on
  if (started_ || !px3_ready_) return;
  started_ = true;
  
  // [ADD] Send initial center from px2 via publishState() (only once).
  // NOTE: Do this AFTER spin starts (timer callback), so px3 subscriber + ACK can run.
  if (center_sent_) {
    publishState(static_cast<float>(Xcenter_deg), static_cast<float>(Ycenter_deg));
    center_sent_ = true;
    RCLCPP_INFO(this->get_logger(),
      "px2: initial center sent via publishState(): X=%.2f Y=%.2f",
      Xcenter_deg, Ycenter_deg);
  }

  RCLCPP_INFO(this->get_logger(), "[px2] Starting DETECT→TRACK pipeline.");
  int frame_id = 0;
  cv::Mat frame;
  
  while (rclcpp::ok() && cap_.read(frame)) {
    if (frame.empty()) continue;
    const cv::Size imsz = frame.size();
    
    if (preproc_enable_) {
      applyGlobalPreproc(frame, gamma_all, clahe_all, sharp_all, frame);
    }
    // YOLO until target appears
    cv::Mat inputImage = yolo_->preprocess(frame, YOLO_INPUT_H, YOLO_INPUT_W);
    std::vector<Ort::Value> outputTensors = yolo_->RunInference(inputImage);
    std::vector<Result> results = yolo_->postprocess(imsz, outputTensors);
    
    cv::Rect2d box = findBiggestBBox(results);
    
    if (box.area()>=1.f){
      // X angle
      ComputeYawDeg(box);
      //publishState(static_cast<float>(servo_x_deg_));
      
      // y angle
      ComputePicthDeg(box);
      publishState(static_cast<float>(servo_x_deg_), static_cast<float>(servo_y_deg_));
 
      saveThirdsOverlayIfNeeded(frame, box, frame_id, "detect_thirds_"); 
    } else {
      RCLCPP_INFO(this->get_logger(), "No detection");
      saveThirdsOverlayIfNeeded(frame, box, frame_id, "detect_thirds_"); 
    }
    ++frame_id; 
  } 
}

void OnnxInferenceNode::publishState(float yaw_deg, float pitch_deg)
{
  custom_msgs::msg::AbsResult m;
  m.x_angle = yaw_deg;
  m.y_angle = pitch_deg;
  RCLCPP_INFO(this->get_logger(), "Publishing servo x: %.2f° servo y: %.2f°", m.x_angle, m.y_angle);
  pub_abs_->publish(m);
  if (!wait_for_ack_ms(ARK_TIME)) {   // tune timeout
    RCLCPP_WARN(get_logger(), "px3 ACK timeout; continuing");
  }
}

}  // namespace onnx_inference

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  // ★px3 を同一プロセスで生成（先に作るのが安全）
  auto px3_node = std::make_shared<px3_embedded::Px3ServoNode>();

  // px2
  auto px2_node = std::make_shared<onnx_inference::OnnxInferenceNode>();

  rclcpp::ExecutorOptions opts;
  rclcpp::executors::MultiThreadedExecutor exec(opts, /*threads=*/4);

  exec.add_node(px3_node);
  exec.add_node(px2_node);

  exec.spin();

  rclcpp::shutdown();
  return 0;
}

